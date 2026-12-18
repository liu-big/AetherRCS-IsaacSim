/**
 * AetherRCS PRO — Main Application Controller
 * Manages WebSocket telemetry, REST control plane, interactive canvas events,
 * Map Studio, VDA 5050 Inspector, and real-time Analytics.
 */

import { TwinRenderer } from "./renderer.js";
import { drawFleetDonut, drawThroughputChart } from "./charts.js";
import { PhysicsStudio } from "./physics_view.js";

const STATE_LABELS = {
  idle: ["空闲待命", "st-idle"],
  moving_to_pickup: ["前往取货", "st-moving"],
  loading: ["顶升装载", "st-load"],
  moving_to_dropoff: ["载货配送", "st-moving"],
  unloading: ["卸载交付", "st-load"],
  moving_to_charge: ["前往充电", "st-charge"],
  charging: ["快充中", "st-charge"],
  returning_parking: ["回位待命", "st-idle"],
  manual_move: ["人工指派", "st-moving"],
  yielding: ["交通避让", "st-moving"],
  waiting_traffic: ["等待路权", "st-paused"],
  paused: ["已暂停", "st-paused"],
  fault: ["故障停机", "st-fault"],
};

const TASK_STATUS_CN = {
  pending: "待派单",
  assigned: "前往取货",
  picking: "装货中",
  carrying: "运送中",
  unloading: "卸货中",
  completed: "已完成",
  cancelled: "已取消",
};

const CELL_TYPE_CN = {
  empty: "通行地面",
  wall: "结构墙体",
  rack: "立体货架",
  inbound: "入库月台",
  outbound: "出库月台",
  workstation: "拣选/作业工位",
  charger: "自动快充桩",
  parking: "待命缓冲位",
  slow_zone: "安全限速区",
  no_go: "禁行管控区",
  door: "PLC 联动自动门",
  temp_obstacle: "临时动态障碍物",
};

class AetherApp {
  constructor() {
    this.canvas = document.getElementById("twin-canvas");
    this.viewport = document.getElementById("viewport");
    this.renderer = new TwinRenderer(this.canvas);
    this.physicsStudio = new PhysicsStudio(this);

    this.ws = null;
    this.state = null;
    this.mapData = null;

    this.selectedAgvId = null;
    this.selectedCell = null;
    this.fleetFilter = "all";
    this.eventFilter = "ALL";

    // Interactive modes: "normal" | "paint" | "obstacle" | "dispatch_target"
    this.interactMode = "normal";
    this.activeBrush = { type: "empty", one_way: "none" };
    this.isPanning = false;
    this.isPainting = false;
    this.panStart = { x: 0, y: 0, camX: 0, camY: 0 };
    this.lastPaintedKey = null;

    this.vdaCache = null;
    this.lastVdaFetch = 0;
    this.lastUiSync = 0;
    this.lastListSync = 0;
    this._inspRenderedKey = null;
    this._wsFrameCount = 0;
    this._wsHzTimer = performance.now();
    this._wsHz = 30;

    this._bindUI();
    this._bindCanvasEvents();
    this._loadPresets();
    this._connectWS();
    this._startRenderLoop();
  }

  // ------------------------------------------------------------------
  // API & WebSocket
  // ------------------------------------------------------------------
  async api(path, method = "GET", body = null) {
    const opts = { method, headers: {} };
    if (body !== null) {
      opts.headers["Content-Type"] = "application/json";
      opts.body = JSON.stringify(body);
    }
    const res = await fetch(path, opts);
    return res.json();
  }

  _connectWS() {
    const proto = location.protocol === "https:" ? "wss" : "ws";
    const url = `${proto}://${location.host}/ws`;
    const pill = document.getElementById("conn-status");
    const label = document.getElementById("conn-label");

    this.ws = new WebSocket(url);
    this.ws.onopen = () => {
      pill.classList.remove("disconnected");
      label.textContent = "RCS 在线 · 实时";
    };
    this.ws.onclose = () => {
      pill.classList.add("disconnected");
      label.textContent = "重连中...";
      setTimeout(() => this._connectWS(), 1500);
    };
    this.ws.onmessage = (ev) => {
      const msg = JSON.parse(ev.data);
      if (msg.type === "map_update") {
        this.mapData = msg.map;
        this.renderer.mapData = msg.map;
        this._populateEndpointSelects();
        return;
      }
      if (msg.type === "state") {
        if (msg.map) {
          this.mapData = msg.map;
          this.renderer.setMap(msg.map);
          this._populateEndpointSelects();
        }
        this.state = msg;
        this.renderer.setState(msg);
        this._syncUI(true);
        return;
      }
      if (msg.type === "tick" && this.state) {
        // Ultra-fast 30Hz frame: immediately update canvas & KPIs
        this._wsFrameCount++;
        const now = performance.now();
        if (now - this._wsHzTimer >= 1000) {
          this._wsHz = Math.round((this._wsFrameCount * 1000) / (now - this._wsHzTimer));
          this._wsFrameCount = 0;
          this._wsHzTimer = now;
          label.textContent =
            msg.kpis && msg.kpis.isaac_synced
              ? `Isaac 1:1 同步 · ${this._wsHz}Hz`
              : `RCS 在线 · ${this._wsHz}Hz`;
        }
        this.state.running = msg.running;
        this.state.e_stop = msg.e_stop;
        this.state.sim_speed = msg.sim_speed;
        this.state.sim_time = msg.sim_time;
        this.state.auto_orders = msg.auto_orders;
        this.state.algorithm = msg.algorithm;
        this.state.strategy = msg.strategy;
        this.state.agvs = msg.agvs;
        this.state.doors = msg.doors;
        this.state.kpis = msg.kpis;
        this.renderer.setState(this.state);
        if (now - this.lastUiSync > 90) {
          this.lastUiSync = now;
          this._syncUI(false);
        }
        return;
      }
      if (msg.type === "aux" && this.state) {
        // 4Hz auxiliary frame: tasks, heatmap, chargers, charts & events
        this.state.tasks = msg.tasks;
        this.state.chargers = msg.chargers;
        this.state.heatmap = msg.heatmap;
        this.state.kpi_history = msg.kpi_history;
        this.state.events = msg.events;
        this.renderer.stateData = this.state;
        this._renderFleetList();
        this._renderTaskList();
        this._renderAnalytics();
        this._renderEvents();
      }
    };
  }

  async _loadPresets() {
    try {
      const data = await this.api("/api/presets");
      const sel = document.getElementById("preset-select");
      sel.innerHTML = "";
      for (const p of data.presets || []) {
        const opt = document.createElement("option");
        opt.value = p.map_id;
        opt.textContent = p.name;
        sel.appendChild(opt);
      }
      if (data.custom_maps && data.custom_maps.length) {
        const grp = document.createElement("optgroup");
        grp.label = "已保存的自定义地图";
        for (const c of data.custom_maps) {
          const opt = document.createElement("option");
          opt.value = c.map_id;
          opt.textContent = `★ ${c.name}`;
          grp.appendChild(opt);
        }
        sel.appendChild(grp);
      }
      if (this.mapData && this.mapData.map_id) {
        sel.value = this.mapData.map_id;
      }
    } catch (e) {
      console.error(e);
    }
  }

  _populateEndpointSelects() {
    if (!this.mapData) return;
    const pickupSel = document.getElementById("task-pickup");
    const dropoffSel = document.getElementById("task-dropoff");
    const points = [];
    for (const row of this.mapData.cells) {
      for (const c of row) {
        if (["inbound", "outbound", "workstation"].includes(c.type)) {
          points.push({ x: c.x, y: c.y, label: c.label || `${CELL_TYPE_CN[c.type]}(${c.x},${c.y})`, type: c.type });
        }
      }
    }
    const buildOpts = (sel, preferType) => {
      sel.innerHTML = "";
      points.forEach((p, idx) => {
        const opt = document.createElement("option");
        opt.value = `${p.x},${p.y}`;
        opt.textContent = p.label;
        if (p.type === preferType && sel.selectedIndex <= 0) opt.selected = true;
        sel.appendChild(opt);
      });
      if (preferType === "outbound" && points.length > 1 && sel.value === pickupSel.value) {
        sel.selectedIndex = points.length - 1;
      }
    };
    buildOpts(pickupSel, "inbound");
    buildOpts(dropoffSel, "outbound");
  }

  // ------------------------------------------------------------------
  // Render Loop (60FPS)
  // ------------------------------------------------------------------
  _startRenderLoop() {
    let last = performance.now();
    const tick = (now) => {
      const dt = Math.min(0.05, (now - last) / 1000);
      last = now;
      this.renderer.render(dt);
      requestAnimationFrame(tick);
    };
    requestAnimationFrame(tick);
  }

  // ------------------------------------------------------------------
  // UI Bindings
  // ------------------------------------------------------------------
  _bindUI() {
    // Dock tabs (Left)
    document.querySelectorAll(".dock-tab[data-panel]").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".dock-tab[data-panel]").forEach((b) => b.classList.remove("active"));
        document.querySelectorAll("#left-dock .dock-body").forEach((p) => p.classList.remove("active"));
        btn.classList.add("active");
        document.getElementById(`panel-${btn.dataset.panel}`).classList.add("active");
      });
    });

    // Dock tabs (Right)
    document.querySelectorAll(".dock-tab[data-rpanel]").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".dock-tab[data-rpanel]").forEach((b) => b.classList.remove("active"));
        document.querySelectorAll("#right-dock .dock-body").forEach((p) => p.classList.remove("active"));
        btn.classList.add("active");
        document.getElementById(`rpanel-${btn.dataset.rpanel}`).classList.add("active");
        if (btn.dataset.rpanel === "analytics" && this.state) {
          drawThroughputChart(document.getElementById("chart-throughput"), this.state.kpi_history);
          drawFleetDonut(document.getElementById("chart-donut"), document.getElementById("donut-legend"), this.state.kpis);
        }
      });
    });

    // Topbar selects
    document.getElementById("preset-select").addEventListener("change", async (e) => {
      await this.api("/api/map/preset", "POST", { map_id: e.target.value });
      this.selectedAgvId = null;
      this.renderer.selectedAgvId = null;
      this.renderer.followAgvId = null;
      this.toast(`已切换场景：${e.target.options[e.target.selectedIndex].text}`, "success");
    });

    document.getElementById("algo-select").addEventListener("change", async (e) => {
      await this.api("/api/sim/control", "POST", { algorithm: e.target.value });
      this.toast(`路径引擎切换为：${e.target.options[e.target.selectedIndex].text}`, "success");
    });

    document.getElementById("strategy-select").addEventListener("change", async (e) => {
      await this.api("/api/sim/control", "POST", { strategy: e.target.value });
      this.toast(`派单策略已更新`, "success");
    });

    // View mode switch (2D / 2.5D Iso / 3D Real PyBullet Physics)
    document.querySelectorAll(".view-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".view-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        const mode = btn.dataset.view;
        if (mode === "physics") {
          this.physicsStudio.setActive(true);
        } else {
          this.physicsStudio.setActive(false);
          this.renderer.setViewMode(mode);
        }
      });
    });

    // Playback controls
    document.getElementById("btn-play").addEventListener("click", async () => {
      if (!this.state) return;
      await this.api("/api/sim/control", "POST", { running: !this.state.running });
    });

    document.getElementById("speed-select").addEventListener("change", async (e) => {
      await this.api("/api/sim/control", "POST", { sim_speed: parseFloat(e.target.value) });
    });

    document.getElementById("btn-auto-orders").addEventListener("click", async () => {
      if (!this.state) return;
      await this.api("/api/sim/control", "POST", { auto_orders: !this.state.auto_orders });
    });

    document.getElementById("btn-reset").addEventListener("click", async () => {
      await this.api("/api/sim/control", "POST", { reset: true });
      this.toast("当前调度场景已重置", "success");
    });

    document.getElementById("btn-estop").addEventListener("click", async () => {
      if (!this.state) return;
      const next = !this.state.e_stop;
      await this.api("/api/sim/control", "POST", { e_stop: next });
      this.toast(next ? "全局急停已触发！" : "全局急停已解除", next ? "error" : "success");
    });

    // Add AGV
    document.getElementById("btn-add-agv").addEventListener("click", async () => {
      const vtype = document.getElementById("add-agv-type").value;
      const res = await this.api("/api/agv/add", "POST", { vehicle_type: vtype });
      if (res.ok) this.toast(`已上线新车辆 ${res.agv.agv_id}`, "success");
      else this.toast(res.error || "无空闲部署位置", "error");
    });

    // Fleet filter
    document.querySelectorAll("#fleet-filter .chip").forEach((c) => {
      c.addEventListener("click", () => {
        document.querySelectorAll("#fleet-filter .chip").forEach((x) => x.classList.remove("active"));
        c.classList.add("active");
        this.fleetFilter = c.dataset.filter;
        this._renderFleetList();
      });
    });

    // Event filter
    document.querySelectorAll("#event-filter .chip").forEach((c) => {
      c.addEventListener("click", () => {
        document.querySelectorAll("#event-filter .chip").forEach((x) => x.classList.remove("active"));
        c.classList.add("active");
        this.eventFilter = c.dataset.efilter;
        this._renderEvents();
      });
    });

    // Tasks
    document.getElementById("btn-create-task").addEventListener("click", async () => {
      const pVal = document.getElementById("task-pickup").value.split(",").map(Number);
      const dVal = document.getElementById("task-dropoff").value.split(",").map(Number);
      const priority = parseInt(document.getElementById("task-priority").value, 10);
      const required_vehicle = document.getElementById("task-vehicle").value || null;
      const res = await this.api("/api/tasks", "POST", { pickup: pVal, dropoff: dVal, priority, required_vehicle });
      if (res.ok) this.toast(`已下发任务 ${res.task.task_id}`, "success");
      else this.toast(res.error || "起点或终点不可通行", "error");
    });

    document.getElementById("btn-random-task").addEventListener("click", async () => {
      const res = await this.api("/api/tasks", "POST", { random: true, source_system: "WMS" });
      if (res.ok) this.toast(`已生成随机订单 ${res.task.task_id}`, "success");
    });

    document.getElementById("btn-batch-task").addEventListener("click", async () => {
      const res = await this.api("/api/tasks/batch", "POST", { count: 8 });
      if (res.ok) this.toast(`压力测试：批量下发 ${res.count} 笔搬运订单`, "success");
    });

    // Layer toolbar
    document.querySelectorAll(".layer-btn[data-layer]").forEach((btn) => {
      btn.addEventListener("click", () => {
        const key = btn.dataset.layer;
        this.renderer.layers[key] = !this.renderer.layers[key];
        btn.classList.toggle("active", this.renderer.layers[key]);
      });
    });

    document.getElementById("btn-fit-view").addEventListener("click", () => {
      this.renderer.followAgvId = null;
      this.renderer.fitView();
    });

    document.getElementById("btn-quick-obstacle").addEventListener("click", (e) => {
      if (this.interactMode === "obstacle") {
        this._setInteractMode("normal");
      } else {
        this._setInteractMode("obstacle");
      }
    });

    // Map Editor controls
    const edToggle = document.getElementById("editor-enable-toggle");
    edToggle.addEventListener("change", () => {
      this._setInteractMode(edToggle.checked ? "paint" : "normal");
    });

    document.querySelectorAll(".brush-btn").forEach((btn) => {
      btn.addEventListener("click", () => {
        document.querySelectorAll(".brush-btn").forEach((b) => b.classList.remove("active"));
        btn.classList.add("active");
        this.activeBrush = { type: btn.dataset.type, one_way: btn.dataset.dir || "none" };
        if (!edToggle.checked) {
          edToggle.checked = true;
          this._setInteractMode("paint");
        }
      });
    });

    document.getElementById("btn-save-map").addEventListener("click", async () => {
      const name = document.getElementById("save-map-name").value.trim();
      const res = await this.api("/api/map/save", "POST", { name: name || undefined });
      if (res.ok) {
        this.toast("地图已保存到本地 SQLite 数据库", "success");
        this._loadPresets();
      }
    });

    document.getElementById("btn-export-map").addEventListener("click", async () => {
      const data = await this.api("/api/map/export");
      const blob = new Blob([JSON.stringify(data, null, 2)], { type: "application/json" });
      const url = URL.createObjectURL(blob);
      const a = document.createElement("a");
      a.href = url;
      a.download = `${data.map_id || "aether_map"}.json`;
      a.click();
      URL.revokeObjectURL(url);
      this.toast("地图 JSON 已导出", "success");
    });

    document.getElementById("input-import-map").addEventListener("change", async (e) => {
      const file = e.target.files?.[0];
      if (!file) return;
      try {
        const text = await file.text();
        const json = JSON.parse(text);
        const res = await this.api("/api/map/import", "POST", json);
        if (res.ok) this.toast("自定义地图已成功导入并运行", "success");
        else this.toast(res.error || "地图格式错误", "error");
      } catch (err) {
        this.toast("JSON 解析失败", "error");
      }
      e.target.value = "";
    });
  }

  _setInteractMode(mode) {
    this.interactMode = mode;
    const banner = document.getElementById("mode-banner");
    const obsBtn = document.getElementById("btn-quick-obstacle");
    const edToggle = document.getElementById("editor-enable-toggle");

    obsBtn.classList.toggle("active", mode === "obstacle");
    if (mode !== "paint") edToggle.checked = false;
    this.viewport.classList.toggle("mode-paint", mode !== "normal");

    if (mode === "paint") {
      banner.textContent = "🎨 地图编辑模式：左键点击/拖拽绘制单元格，右键拖拽平移画布";
      banner.classList.remove("hidden");
    } else if (mode === "obstacle") {
      banner.textContent = "🚧 动态障碍测试：点击任意空通道放置/移除临时障碍，观察 AGV 实时绕行";
      banner.classList.remove("hidden");
    } else if (mode === "dispatch_target") {
      banner.textContent = `🎯 人工调度：点击地图任意通行网格，立即指派 ${this.selectedAgvId} 前往`;
      banner.classList.remove("hidden");
    } else {
      banner.classList.add("hidden");
    }
  }

  // ------------------------------------------------------------------
  // Canvas Pointer / Pan / Zoom / Hit-Test
  // ------------------------------------------------------------------
  _bindCanvasEvents() {
    const cv = this.canvas;
    const tooltip = document.getElementById("canvas-tooltip");

    cv.addEventListener("contextmenu", (e) => e.preventDefault());

    cv.addEventListener("wheel", (e) => {
      e.preventDefault();
      const rect = cv.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;
      const oldZoom = this.renderer.cam.zoom;
      const factor = e.deltaY < 0 ? 1.12 : 0.89;
      const newZoom = Math.max(0.38, Math.min(2.6, oldZoom * factor));
      this.renderer.cam.x = mx - ((mx - this.renderer.cam.x) * newZoom) / oldZoom;
      this.renderer.cam.y = my - ((my - this.renderer.cam.y) * newZoom) / oldZoom;
      this.renderer.cam.zoom = newZoom;
    }, { passive: false });

    cv.addEventListener("mousedown", async (e) => {
      const rect = cv.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;

      // Right or Middle drag always pans
      if (e.button === 1 || e.button === 2) {
        this.isPanning = true;
        this.renderer.followAgvId = null;
        this.panStart = { x: e.clientX, y: e.clientY, camX: this.renderer.cam.x, camY: this.renderer.cam.y };
        return;
      }

      const cell = this.renderer.screenToGrid(mx, my);

      if (this.interactMode === "paint" && cell) {
        this.isPainting = true;
        this.lastPaintedKey = null;
        this._paintCell(cell.x, cell.y);
        return;
      }

      if (this.interactMode === "obstacle" && cell) {
        const res = await this.api("/api/map/obstacle", "POST", cell);
        if (res.ok) this.toast(`已切换 (${cell.x},${cell.y}) 动态障碍物状态`, "success");
        return;
      }

      if (this.interactMode === "dispatch_target" && cell && this.selectedAgvId) {
        const res = await this.api(`/api/agv/${this.selectedAgvId}/command`, "POST", {
          action: "move_to",
          x: cell.x,
          y: cell.y,
        });
        this._setInteractMode("normal");
        this.toast(res.ok ? `已指派 ${this.selectedAgvId} 前往 (${cell.x},${cell.y})` : res.message, res.ok ? "success" : "error");
        return;
      }

      // Check AGV hit first
      const hitAgv = this.renderer.hitTestAgv(mx, my);
      if (hitAgv) {
        this.selectAgv(hitAgv);
        return;
      }

      // Otherwise start panning (or select cell on clean click)
      this.isPanning = true;
      this.renderer.followAgvId = null;
      this.panStart = { x: e.clientX, y: e.clientY, camX: this.renderer.cam.x, camY: this.renderer.cam.y, cell };
    });

    window.addEventListener("mousemove", (e) => {
      const rect = cv.getBoundingClientRect();
      const mx = e.clientX - rect.left;
      const my = e.clientY - rect.top;

      if (this.isPanning) {
        this.renderer.cam.x = this.panStart.camX + (e.clientX - this.panStart.x);
        this.renderer.cam.y = this.panStart.camY + (e.clientY - this.panStart.y);
        tooltip.classList.add("hidden");
        return;
      }

      const inside = mx >= 0 && my >= 0 && mx <= rect.width && my <= rect.height;
      if (!inside) {
        this.renderer.hoverCell = null;
        tooltip.classList.add("hidden");
        return;
      }

      const cell = this.renderer.screenToGrid(mx, my);
      this.renderer.hoverCell = cell;

      if (this.isPainting && cell) {
        this._paintCell(cell.x, cell.y);
        return;
      }

      // Hover tooltip
      const hitAgv = this.renderer.hitTestAgv(mx, my);
      if (hitAgv && this.state) {
        const a = this.state.agvs.find((x) => x.agv_id === hitAgv);
        if (a) {
          const [stLabel] = STATE_LABELS[a.state] || [a.state];
          tooltip.innerHTML = `
            <div style="font-family:var(--font-mono);font-weight:700;color:#38bdf8">${a.agv_id}</div>
            <div>${a.vehicle_label} · <b>${stLabel}</b></div>
            <div style="color:#94a3b8;font-family:var(--font-mono);font-size:10.5px;">电量 ${a.battery}% · 速度 ${(a.speed * 1.5).toFixed(2)} m/s</div>
            ${a.carrying_cargo ? `<div style="color:#34d399">载货: ${a.carrying_cargo.sku} (${a.carrying_cargo.weight_kg}kg)</div>` : ""}
          `;
          tooltip.style.left = `${mx + 14}px`;
          tooltip.style.top = `${my + 14}px`;
          tooltip.classList.remove("hidden");
          return;
        }
      }

      if (cell && this.mapData) {
        const c = this.mapData.cells[cell.y][cell.x];
        if (c.type !== "empty" || c.one_way !== "none" || c.label) {
          tooltip.innerHTML = `
            <div style="font-weight:600;color:#e2e8f0">${c.label || CELL_TYPE_CN[c.type]}</div>
            <div style="color:#94a3b8;font-family:var(--font-mono);font-size:10.5px;">坐标 (${c.x}, ${c.y})${c.one_way !== "none" ? ` · 单行 ${c.one_way}` : ""}</div>
            ${c.zone ? `<div style="color:#38bdf8;font-size:10.5px;">区域: ${c.zone}</div>` : ""}
          `;
          tooltip.style.left = `${mx + 14}px`;
          tooltip.style.top = `${my + 14}px`;
          tooltip.classList.remove("hidden");
          return;
        }
      }
      tooltip.classList.add("hidden");
    });

    window.addEventListener("mouseup", (e) => {
      if (this.isPanning) {
        const moved = Math.hypot(e.clientX - this.panStart.x, e.clientY - this.panStart.y);
        if (moved < 4 && this.panStart.cell) {
          this.selectedCell = this.panStart.cell;
          this.selectedAgvId = null;
          this.renderer.selectedAgvId = null;
          this._renderInspector();
        }
      }
      this.isPanning = false;
      this.isPainting = false;
      this.lastPaintedKey = null;
    });
  }

  async _paintCell(x, y) {
    const key = `${x},${y}`;
    if (key === this.lastPaintedKey) return;
    this.lastPaintedKey = key;
    await this.api("/api/map/cell", "POST", {
      x,
      y,
      type: this.activeBrush.type,
      one_way: this.activeBrush.one_way,
    });
  }

  selectAgv(agvId) {
    this.selectedAgvId = agvId;
    this.selectedCell = null;
    this.renderer.selectedAgvId = agvId;
    this.vdaCache = null;
    this.lastVdaFetch = 0;
    this._renderInspector();
    this._renderFleetList();
  }

  // ------------------------------------------------------------------
  // Live UI Synchronization
  // ------------------------------------------------------------------
  _syncUI(forceAll = false) {
    if (!this.state) return;
    const s = this.state;
    const k = s.kpis;

    // Topbar state sync
    const algoSel = document.getElementById("algo-select");
    if (algoSel.value !== s.algorithm) algoSel.value = s.algorithm;
    const stratSel = document.getElementById("strategy-select");
    if (stratSel.value !== s.strategy) stratSel.value = s.strategy;

    document.getElementById("btn-auto-orders").classList.toggle("active", s.auto_orders);
    document.getElementById("btn-estop").classList.toggle("active", s.e_stop);
    document.getElementById("estop-banner").classList.toggle("hidden", !s.e_stop);

    const playSvg = document.getElementById("icon-play-svg");
    playSvg.innerHTML = s.running
      ? '<rect x="5" y="4" width="3.5" height="12" rx="1"/><rect x="11.5" y="4" width="3.5" height="12" rx="1"/>'
      : '<polygon points="6,4 16,10 6,16"/>';

    // KPI Ribbon
    document.getElementById("kpi-active").textContent = k.active_agvs;
    document.getElementById("kpi-total").textContent = k.total_agvs;
    document.getElementById("kpi-throughput").textContent = Math.round(k.throughput_per_hr);
    document.getElementById("kpi-util").textContent = k.utilization_pct.toFixed(0);
    document.getElementById("kpi-done").textContent = k.completed_tasks;
    document.getElementById("kpi-conflicts").textContent = k.conflicts_resolved;
    document.getElementById("kpi-deadlocks").textContent = k.deadlocks_resolved;
    document.getElementById("kpi-planms").textContent = k.plan_ms.toFixed(2);

    document.getElementById("count-fleet").textContent = s.agvs.length;
    document.getElementById("count-tasks").textContent = k.pending_tasks + k.running_tasks;
    document.getElementById("task-summary-text").textContent = `待派 ${k.pending_tasks} · 进行 ${k.running_tasks}`;

    if (forceAll) {
      this._renderFleetList();
      this._renderTaskList();
      this._renderAnalytics();
      this._renderEvents();
    }
    this._renderInspector();
  }

  _renderFleetList() {
    if (!this.state) return;
    const el = document.getElementById("fleet-list");
    const list = this.state.agvs.filter((a) => {
      if (this.fleetFilter === "all") return true;
      if (this.fleetFilter === "active") return ["moving_to_pickup", "loading", "moving_to_dropoff", "unloading", "manual_move"].includes(a.state);
      if (this.fleetFilter === "idle") return ["idle", "returning_parking"].includes(a.state);
      if (this.fleetFilter === "charging") return ["charging", "moving_to_charge"].includes(a.state);
      if (this.fleetFilter === "fault") return a.state === "fault" || a.state === "paused";
      return true;
    });

    el.innerHTML = list
      .map((a) => {
        const [stLabel, stCls] = STATE_LABELS[a.state] || [a.state, "st-idle"];
        const batCol = a.battery > 45 ? "#10b981" : a.battery > 22 ? "#f59e0b" : "#f43f5e";
        const sel = a.agv_id === this.selectedAgvId ? "selected" : "";
        return `
          <div class="agv-card ${sel}" data-agv="${a.agv_id}">
            <div class="agv-card-head">
              <div class="agv-id-wrap">
                <span class="type-dot" style="background:${a.color}"></span>
                <span class="agv-id">${a.agv_id}</span>
              </div>
              <span class="state-pill ${stCls}">${stLabel}</span>
            </div>
            <div class="agv-card-meta">
              <span>${a.vehicle_label}</span>
              <span>⚡ ${a.battery.toFixed(0)}% · ${(a.speed * 1.5).toFixed(1)}m/s</span>
            </div>
            <div class="bat-track"><div class="bat-fill" style="width:${a.battery}%;background:${batCol}"></div></div>
          </div>`;
      })
      .join("");

    el.querySelectorAll(".agv-card").forEach((card) => {
      card.addEventListener("click", () => this.selectAgv(card.dataset.agv));
    });
  }

  _renderTaskList() {
    if (!this.state) return;
    const el = document.getElementById("task-list");
    el.innerHTML = this.state.tasks
      .map((t) => {
        const canCancel = !["completed", "cancelled"].includes(t.status);
        return `
          <div class="task-card prio-${t.priority} status-${t.status}">
            <div class="task-top">
              <span><b>${t.task_id}</b> <span style="color:#64748b">[${t.source_system}]</span></span>
              <span>
                <span class="state-pill ${t.status === "completed" ? "st-moving" : t.status === "pending" ? "st-charge" : "st-load"}">${TASK_STATUS_CN[t.status] || t.status}</span>
                ${canCancel ? `<button class="btn-x" data-cancel="${t.task_id}" title="取消任务">✕</button>` : ""}
              </span>
            </div>
            <div class="task-route">
              <span>${t.pickup_label}</span>
              <span style="color:#38bdf8">→</span>
              <span>${t.dropoff_label}</span>
            </div>
            <div class="task-bottom">
              <span>${t.assigned_agv ? `执行车: ${t.assigned_agv}` : "等待算法匹配..."}</span>
              <span>${t.cargo ? `${t.cargo.sku} · ${t.cargo.weight_kg}kg` : ""}</span>
            </div>
          </div>`;
      })
      .join("");

    el.querySelectorAll(".btn-x").forEach((btn) => {
      btn.addEventListener("click", async (e) => {
        e.stopPropagation();
        await this.api(`/api/tasks/${btn.dataset.cancel}`, "DELETE");
      });
    });
  }

  async _renderInspector() {
    const el = document.getElementById("inspector-content");
    if (!this.state) return;

    if (this.selectedAgvId) {
      const a = this.state.agvs.find((x) => x.agv_id === this.selectedAgvId);
      if (!a) {
        this.selectedAgvId = null;
      } else {
        // Refresh VDA 5050 JSON every 1.2s
        const now = performance.now();
        if (!this.vdaCache || now - this.lastVdaFetch > 1200) {
          this.lastVdaFetch = now;
          this.api(`/api/agv/${a.agv_id}/vda5050`).then((d) => {
            this.vdaCache = JSON.stringify(d, null, 2);
            const pre = document.getElementById("vda-json-pre");
            if (pre) pre.textContent = this.vdaCache;
          });
        }

        const [stLabel, stCls] = STATE_LABELS[a.state] || [a.state, "st-idle"];
        const isFollowing = this.renderer.followAgvId === a.agv_id;
        const inspKey = `${a.agv_id}|${a.state}|${a.fault}|${isFollowing}|${a.carrying_cargo ? a.carrying_cargo.cargo_id : ""}`;

        // Fast in-place telemetry update without destroying clickable buttons
        if (this._inspRenderedKey === inspKey && document.getElementById("insp-bat")) {
          document.getElementById("insp-sub").textContent = `${a.vehicle_label} · 额定载重 ${a.max_load_kg} kg · 坐标 (${a.grid_x}, ${a.grid_y})`;
          const batEl = document.getElementById("insp-bat");
          batEl.textContent = `${a.battery.toFixed(1)}%`;
          batEl.style.color = a.battery > 30 ? "#34d399" : "#fb7185";
          document.getElementById("insp-spd").textContent = `${(a.speed * 1.5).toFixed(2)} m/s`;
          document.getElementById("insp-dist").textContent = `${a.total_distance.toFixed(1)} m`;
          document.getElementById("insp-done").textContent = `${a.tasks_completed} 单`;
          return;
        }
        this._inspRenderedKey = inspKey;

        el.innerHTML = `
          <div class="insp-hero">
            <div class="insp-title-row">
              <span class="insp-id" style="color:${a.color}">${a.agv_id}</span>
              <span class="state-pill ${stCls}">${stLabel}</span>
            </div>
            <div class="insp-sub" id="insp-sub">${a.vehicle_label} · 额定载重 ${a.max_load_kg} kg · 坐标 (${a.grid_x}, ${a.grid_y})</div>
            <div class="gauge-grid">
              <div class="gauge-box">
                <div class="gauge-k">电池电量 SOC</div>
                <div class="gauge-v" id="insp-bat" style="color:${a.battery > 30 ? "#34d399" : "#fb7185"}">${a.battery.toFixed(1)}%</div>
              </div>
              <div class="gauge-box">
                <div class="gauge-k">当前线速度</div>
                <div class="gauge-v text-cyan" id="insp-spd">${(a.speed * 1.5).toFixed(2)} m/s</div>
              </div>
              <div class="gauge-box">
                <div class="gauge-k">累计行驶里程</div>
                <div class="gauge-v" id="insp-dist">${a.total_distance.toFixed(1)} m</div>
              </div>
              <div class="gauge-box">
                <div class="gauge-k">已完成单数</div>
                <div class="gauge-v text-emerald" id="insp-done">${a.tasks_completed} 单</div>
              </div>
            </div>

            ${a.carrying_cargo ? `
              <div class="gauge-box" style="margin-bottom:10px;border-color:rgba(56,189,248,0.35);">
                <div class="gauge-k">当前承载物料</div>
                <div style="font-family:var(--font-mono);font-size:12px;margin-top:2px;color:#7dd3fc;">
                  ${a.carrying_cargo.cargo_id} · ${a.carrying_cargo.sku} (${a.carrying_cargo.weight_kg} kg)
                </div>
              </div>` : ""}

            ${a.fault !== "none" ? `
              <div class="gauge-box" style="margin-bottom:10px;border-color:rgba(244,63,94,0.6);background:rgba(244,63,94,0.12);">
                <div class="gauge-k" style="color:#fda4af">活动故障告警</div>
                <div style="font-size:12px;font-weight:600;color:#fff;margin-top:2px;">⚠ ${a.fault_label}</div>
              </div>` : ""}

            <div class="section-mini-title">单车远程调度指令</div>
            <div class="cmd-grid">
              <button class="btn-primary btn-sm" id="cmd-follow">${isFollowing ? "✓ 取消追踪" : "◎ 视角追踪"}</button>
              <button class="btn-secondary btn-sm" id="cmd-moveto">🎯 指派目标点</button>
              <button class="btn-secondary btn-sm" id="cmd-charge">⚡ 强制去充电</button>
              <button class="btn-secondary btn-sm" id="cmd-pause">${a.state === "paused" ? "▶ 恢复运行" : "⏸ 暂停车辆"}</button>
              ${a.fault === "none"
                ? `<button class="btn-danger btn-sm" id="cmd-fault">⚠ 注入雷达故障</button>`
                : `<button class="btn-primary btn-sm" id="cmd-clear-fault">✓ 故障复位</button>`}
              <button class="btn-danger btn-sm" id="cmd-remove">✕ 下线移除</button>
            </div>
          </div>

          <div class="chart-card">
            <div class="chart-header">
              <span>VDA 5050 v2.0 实时状态报文</span>
              <span class="badge-algo">LIVE JSON</span>
            </div>
            <pre class="vda-box" id="vda-json-pre">${this.vdaCache || "加载中..."}</pre>
          </div>
        `;

        document.getElementById("cmd-follow")?.addEventListener("click", () => {
          this.renderer.followAgvId = isFollowing ? null : a.agv_id;
          this._renderInspector();
        });
        document.getElementById("cmd-moveto")?.addEventListener("click", () => {
          this._setInteractMode("dispatch_target");
        });
        document.getElementById("cmd-charge")?.addEventListener("click", async () => {
          const r = await this.api(`/api/agv/${a.agv_id}/command`, "POST", { action: "charge" });
          this.toast(r.ok ? `${a.agv_id} 已前往充电桩` : r.message, r.ok ? "success" : "error");
        });
        document.getElementById("cmd-pause")?.addEventListener("click", async () => {
          const act = a.state === "paused" ? "resume" : "pause";
          await this.api(`/api/agv/${a.agv_id}/command`, "POST", { action: act });
        });
        document.getElementById("cmd-fault")?.addEventListener("click", async () => {
          await this.api(`/api/agv/${a.agv_id}/command`, "POST", { action: "inject_fault", fault_type: "lidar_obstacle" });
          this.toast(`已对 ${a.agv_id} 注入激光安全急停故障`, "error");
        });
        document.getElementById("cmd-clear-fault")?.addEventListener("click", async () => {
          await this.api(`/api/agv/${a.agv_id}/command`, "POST", { action: "clear_fault" });
          this.toast(`${a.agv_id} 故障已复位`, "success");
        });
        document.getElementById("cmd-remove")?.addEventListener("click", async () => {
          await this.api(`/api/agv/${a.agv_id}`, "DELETE");
          this.selectedAgvId = null;
          this.renderer.selectedAgvId = null;
          this.renderer.followAgvId = null;
          this.toast(`${a.agv_id} 已移除`, "success");
        });
        return;
      }
    }

    // Selected Map Cell view or default overview
    if (this.selectedCell && this.mapData) {
      this._inspRenderedKey = `cell:${this.selectedCell.x},${this.selectedCell.y}`;
      const c = this.mapData.cells[this.selectedCell.y][this.selectedCell.x];
      const heat = this.state.heatmap?.[c.y]?.[c.x] || 0;
      el.innerHTML = `
        <div class="insp-hero">
          <div class="insp-title-row">
            <span class="insp-id">${c.label || CELL_TYPE_CN[c.type]}</span>
            <span class="badge-algo">(${c.x}, ${c.y})</span>
          </div>
          <div class="insp-sub">类型：${CELL_TYPE_CN[c.type]} · 区域：${c.zone || "公共区"}</div>
          <div class="gauge-grid">
            <div class="gauge-box"><div class="gauge-k">限速倍率</div><div class="gauge-v">${(c.speed_limit * 100).toFixed(0)}%</div></div>
            <div class="gauge-box"><div class="gauge-k">通行热度</div><div class="gauge-v text-amber">${heat.toFixed(1)}</div></div>
          </div>
          <button class="btn-secondary full-width" id="btn-cell-obs">🚧 在此格切换临时障碍物</button>
        </div>
      `;
      document.getElementById("btn-cell-obs")?.addEventListener("click", async () => {
        await this.api("/api/map/obstacle", "POST", { x: c.x, y: c.y });
      });
      return;
    }

    if (this._inspRenderedKey === "empty") return;
    this._inspRenderedKey = "empty";
    el.innerHTML = `
      <div class="empty-placeholder">
        <div style="font-size:26px;margin-bottom:8px;opacity:0.6;">◈</div>
        <b>点击画布或左侧列表中的任意 AGV</b><br/>
        查看实时运动学遥测、VDA 5050 协议报文、<br/>
        执行单车人工指派、强制充电或故障注入测试。<br/><br/>
        <span style="color:#38bdf8">提示：</span>滚轮缩放地图，拖拽平移视角，<br/>
        右上角可一键切换 <b>2D 战术 / 2.5D 孪生</b> 视图。
      </div>
    `;
  }

  _renderAnalytics() {
    const panel = document.getElementById("rpanel-analytics");
    if (!panel.classList.contains("active") || !this.state) return;
    const k = this.state.kpis;
    document.getElementById("chart-avg-bat").textContent = `均电 ${k.avg_battery}%`;
    document.getElementById("analytics-algo-badge").textContent = k.algorithm.toUpperCase();
    document.getElementById("m-cycle").textContent = `${k.avg_cycle_sec} s`;
    document.getElementById("m-wait").textContent = `${k.avg_wait_sec} s`;
    document.getElementById("m-dist").textContent = `${k.total_distance_m} m`;
    document.getElementById("m-plan").textContent = `${k.plan_ms.toFixed(2)} ms`;

    drawThroughputChart(document.getElementById("chart-throughput"), this.state.kpi_history);
    drawFleetDonut(document.getElementById("chart-donut"), document.getElementById("donut-legend"), k);

    const pEl = document.getElementById("peripherals-summary");
    const doorRows = (this.state.doors || []).map(
      (d) => `<div class="periph-row"><span>🚪 ${d.label}</span><span style="color:${d.is_open ? "#34d399" : "#64748b"};font-family:var(--font-mono)">${d.is_open ? `开启 (${d.triggered_by})` : "关闭"} · ${d.open_count}次</span></div>`
    );
    const chgRows = (this.state.chargers || []).map(
      (c) => `<div class="periph-row"><span>⚡ ${c.label}</span><span style="color:${c.occupied_by ? "#fbbf24" : "#64748b"};font-family:var(--font-mono)">${c.occupied_by ? `${c.occupied_by} · ${c.power_kw}kW` : "空闲"}</span></div>`
    );
    pEl.innerHTML = [...doorRows, ...chgRows].join("") || '<div class="muted-text">当前场景无外设</div>';
  }

  _renderEvents() {
    const panel = document.getElementById("rpanel-events");
    if (!panel.classList.contains("active") || !this.state) return;
    const el = document.getElementById("event-list");
    const filtered = (this.state.events || []).filter((e) => {
      if (this.eventFilter === "ALL") return true;
      if (this.eventFilter === "DEADLOCK") return e.category === "DEADLOCK" || e.category === "TRAFFIC";
      return e.category === this.eventFilter;
    });
    el.innerHTML = filtered
      .map(
        (e) => `
        <div class="event-item lv-${e.level}">
          <div class="event-meta"><span>[${e.category}]</span><span>${e.time_str}</span></div>
          <div>${e.message}</div>
        </div>`
      )
      .join("");
  }

  toast(msg, kind = "info") {
    const wrap = document.getElementById("toast-container");
    const node = document.createElement("div");
    node.className = `toast ${kind}`;
    node.textContent = msg;
    wrap.appendChild(node);
    setTimeout(() => node.remove(), 3200);
  }
}

window.addEventListener("DOMContentLoaded", () => {
  window.aetherApp = new AetherApp();
});
