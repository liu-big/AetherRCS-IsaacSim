/**
 * Interactive 60FPS Global Multi-Robot 3D Point-Cloud, Online SLAM Occupancy Map
 * & 3D Euclidean Obstacle Clustering Viewer for NVIDIA Isaac Sim 5.1.0.
 */

const PHY_STATE_CN = {
  idle: "待命",
  moving_to_pickup: "前往取货",
  loading: "液压顶升",
  moving_to_dropoff: "载货配送",
  unloading: "卸载放货",
};

export class PhysicsStudio {
  constructor(app) {
    this.app = app;
    this.active = false;
    this.running = true;
    this.viewMode = "global"; // "global" | "single"
    this.showSlam = true;
    this.showClusters = true;

    this.pollTimer = null;
    this.telemetry = null;
    this.cloud = [];
    this.clusters = [];
    this.slam = null;

    // 3D Orbit Camera (default overlooking full 56m x 36m smart_warehouse)
    this.yaw = -0.68;
    this.pitch = 0.62;
    this.dist = 44.0;
    this.dragging = false;
    this.dragLast = { x: 0, y: 0 };

    this.root = document.getElementById("physics-studio");
    this.canvas = document.getElementById("phy-pc-canvas");
    this._bindControls();
    this._bindOrbit();
    this._startRenderLoop();
  }

  _bindControls() {
    const btnGlobal = document.getElementById("phy-mode-global");
    const btnSingle = document.getElementById("phy-mode-single");
    btnGlobal?.addEventListener("click", () => {
      this.viewMode = "global";
      this.dist = 44.0;
      btnGlobal.className = "btn-primary btn-sm";
      btnSingle.className = "btn-secondary btn-sm";
      document.getElementById("phy-pc-title").textContent =
        "全局多机融合 32线 3D 体素点云 + 实时 SLAM 占据栅格 + 3D 欧氏聚类框 (56m×36m)";
      this._poll();
    });
    btnSingle?.addEventListener("click", () => {
      this.viewMode = "single";
      this.dist = 16.0;
      btnSingle.className = "btn-primary btn-sm";
      btnGlobal.className = "btn-secondary btn-sm";
      document.getElementById("phy-pc-title").textContent =
        "单机 360° 累积 32线 3D 激光点云 + 3D 聚类框（跟车中心视角）";
      this._poll();
    });

    const btnSlam = document.getElementById("phy-toggle-slam");
    btnSlam?.addEventListener("click", () => {
      this.showSlam = !this.showSlam;
      btnSlam.textContent = this.showSlam ? "SLAM 栅格 ✓" : "SLAM 栅格";
    });

    const btnCl = document.getElementById("phy-toggle-clusters");
    btnCl?.addEventListener("click", () => {
      this.showClusters = !this.showClusters;
      btnCl.textContent = this.showClusters ? "3D 聚类框 ✓" : "3D 聚类框";
    });

    document.getElementById("phy-pc-persp")?.addEventListener("click", () => {
      this.yaw = -0.68;
      this.pitch = 0.62;
      this.dist = this.viewMode === "global" ? 44.0 : 16.0;
    });
    document.getElementById("phy-pc-top")?.addEventListener("click", () => {
      this.yaw = -Math.PI / 2;
      this.pitch = 1.50;
      this.dist = this.viewMode === "global" ? 50.0 : 20.0;
    });
    document.getElementById("phy-isaac-follow")?.addEventListener("click", () => {
      this.app.api("/api/physics/camera", "POST", { preset: "follow" });
      this.app.toast("Isaac Sim 3D 桌面镜头已切换为跟车视角", "success");
    });
    document.getElementById("phy-isaac-overview")?.addEventListener("click", () => {
      this.app.api("/api/physics/camera", "POST", { preset: "overview" });
      this.app.toast("Isaac Sim 3D 桌面镜头已切换为仓库总览", "success");
    });
    document.getElementById("phy-drop-crate")?.addEventListener("click", async () => {
      const res = await this.app.api("/api/physics/drop_crate", "POST", {});
      if (res.ok) this.app.toast("已在 Isaac Sim 仓库投放 30kg PhysX 实体箱（3D 聚类将自动识别标注）", "success");
      else this.app.toast("Isaac Sim 未连接", "error");
    });
    document.getElementById("phy-toggle-run")?.addEventListener("click", async () => {
      this.running = !this.running;
      await this.app.api("/api/physics/control", "POST", { running: this.running });
      const btn = document.getElementById("phy-toggle-run");
      if (btn) btn.textContent = this.running ? "⏸ 暂停" : "▶ 继续";
    });
  }

  _bindOrbit() {
    const cv = this.canvas;
    if (!cv) return;
    cv.addEventListener("mousedown", (e) => {
      this.dragging = true;
      this.dragLast = { x: e.clientX, y: e.clientY };
    });
    window.addEventListener("mousemove", (e) => {
      if (!this.dragging) return;
      const dx = e.clientX - this.dragLast.x;
      const dy = e.clientY - this.dragLast.y;
      this.dragLast = { x: e.clientX, y: e.clientY };
      this.yaw -= dx * 0.008;
      this.pitch = Math.max(0.10, Math.min(1.54, this.pitch + dy * 0.008));
    });
    window.addEventListener("mouseup", () => {
      this.dragging = false;
    });
    cv.addEventListener(
      "wheel",
      (e) => {
        e.preventDefault();
        this.dist = Math.max(8.0, Math.min(85.0, this.dist * (e.deltaY > 0 ? 1.1 : 0.91)));
      },
      { passive: false }
    );
  }

  setActive(on) {
    this.active = on;
    this.root.classList.toggle("hidden", !on);
    if (on) {
      this._poll();
      if (!this.pollTimer) {
        this.pollTimer = setInterval(() => this._poll(), 180);
      }
    } else if (this.pollTimer) {
      clearInterval(this.pollTimer);
      this.pollTimer = null;
    }
  }

  async _poll() {
    if (!this.active) return;
    try {
      const data = await this.app.api(`/api/physics/telemetry?mode=${this.viewMode}`);
      if (!data || !data.robots) {
        document.getElementById("phy-status-badge").textContent =
          "Isaac Sim 5.1.0 未启动 — 请运行 ./start_isaac_sim.sh";
        return;
      }
      this.telemetry = data;
      this.cloud = data.point_cloud_3d || [];
      this.clusters = data.clusters_3d || [];
      this.slam = data.slam_map || null;
      this.running = data.running;
      this._renderTelemetry(data);
    } catch {
      document.getElementById("phy-status-badge").textContent = "等待 Isaac Sim 5.1.0 遥测桥接 (端口 8766)...";
    }
  }

  _renderTelemetry(data) {
    const slamPct = data.slam_map?.explored_pct ?? 0;
    const nCl = (data.clusters_3d || []).length;
    document.getElementById("phy-status-badge").textContent =
      `${data.engine} · ${data.fps} FPS · ${data.robots.length} 台 4WD 真机 · 已搬运 ${data.total_completed} 托 · t=${data.sim_time}s`;
    document.getElementById("phy-slam-badge").textContent = `SLAM ${slamPct}% · ${nCl} 个3D聚类`;

    const pillsEl = document.getElementById("phy-robot-pills");
    pillsEl.innerHTML = data.robots
      .map((r) => {
        const active = r.agv_id === data.selected_robot ? "active" : "";
        const zCls =
          r.lidar.safety_zone === "PROTECTIVE_STOP"
            ? "zone-stop"
            : r.lidar.safety_zone === "WARNING_SLOW"
            ? "zone-warn"
            : "zone-ok";
        const stTxt = PHY_STATE_CN[r.state] || r.state;
        return `
          <button class="phy-pill ${active}" data-rid="${r.agv_id}">
            <span class="phy-zdot ${zCls}"></span>
            <span>${r.agv_id}</span>
            <span style="opacity:0.75;font-size:10px;">${stTxt}</span>
            ${r.carrying_pallet ? `<span title="承载 ${r.carrying_pallet}">📦</span>` : ""}
          </button>`;
      })
      .join("");

    pillsEl.querySelectorAll(".phy-pill").forEach((b) => {
      b.addEventListener("click", async () => {
        await this.app.api("/api/physics/select", "POST", { agv_id: b.dataset.rid });
        this._poll();
      });
    });

    const sel = data.robots.find((r) => r.agv_id === data.selected_robot) || data.robots[0];
    if (!sel) return;

    const zBadge = document.getElementById("phy-lidar-zone");
    const zoneText = {
      CLEAR: "安全通畅",
      WARNING_SLOW: "减速预警",
      PROTECTIVE_STOP: "3D急停避障",
    }[sel.lidar.safety_zone] || sel.lidar.safety_zone;
    zBadge.textContent = `${sel.agv_id} ${zoneText} · ${sel.lidar.min_front_dist}m · 体素 ${this.cloud.length}pt`;
    zBadge.className = `phy-zone-badge ${sel.lidar.safety_zone.toLowerCase()}`;

    document.getElementById("phy-sensor-grid").innerHTML = `
      <div class="phy-metric"><div class="gauge-k">4WD 车型 / 状态</div><div class="phy-mv text-cyan">${sel.model} · ${PHY_STATE_CN[sel.state] || sel.state}</div></div>
      <div class="phy-metric"><div class="gauge-k">实体托盘搬运 / 液压高度</div><div class="phy-mv ${sel.carrying_pallet ? "text-emerald" : ""}">${sel.carrying_pallet ? `📦 ${sel.carrying_pallet}` : "空载"} · 举升 ${sel.lift_m}m</div></div>
      <div class="phy-metric"><div class="gauge-k">实时线速度 / 4轮编码器</div><div class="phy-mv">${sel.lin_speed} m/s · L${sel.wheel_l_rad_s}/R${sel.wheel_r_rad_s}</div></div>
      <div class="phy-metric"><div class="gauge-k">坐标 / WHCA* 冲突消解</div><div class="phy-mv">(${sel.world_pos[0]}, ${sel.world_pos[1]}) · ${data.conflicts_resolved}次</div></div>
      <div class="phy-metric"><div class="gauge-k">在线 SLAM 建图覆盖率</div><div class="phy-mv text-emerald">${slamPct}% (${data.slam_map?.occupied_cells?.length || 0} 障碍格)</div></div>
      <div class="phy-metric"><div class="gauge-k">3D 欧氏聚类检出目标</div><div class="phy-mv text-violet">${nCl} 个 3D 障碍集群</div></div>
      <div class="phy-metric"><div class="gauge-k">累计真实搬运交付</div><div class="phy-mv text-amber">本车 ${sel.tasks_completed} 托 · 全场 ${data.total_completed} 托</div></div>
      <div class="phy-metric"><div class="gauge-k">单车物理里程 / 雷达点</div><div class="phy-mv">${sel.odometry_m} m · ${sel.lidar.point_count}pt</div></div>
    `;

    const evEl = document.getElementById("phy-events");
    evEl.innerHTML = (data.events || [])
      .slice(0, 8)
      .map(
        (ev) =>
          `<div class="phy-ev-line"><span class="phy-ev-t">${ev.time}</span><span class="phy-ev-cat">[${ev.category}]</span> ${ev.message}</div>`
      )
      .join("");
  }

  _startRenderLoop() {
    const loop = () => {
      if (this.active) this._draw3DScene();
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  _zColor(z) {
    const t = Math.max(0, Math.min(1, z / 3.3));
    if (t < 0.08) return "rgba(59, 130, 246, 0.35)";
    if (t < 0.32) return "#06b6d4";
    if (t < 0.58) return "#10b981";
    if (t < 0.80) return "#f59e0b";
    return "#f43f5e";
  }

  _draw3DScene() {
    const cv = this.canvas;
    if (!cv) return;
    const dpr = window.devicePixelRatio || 1;
    const rect = cv.parentElement.getBoundingClientRect();
    const w = Math.max(300, rect.width || 640);
    const h = Math.max(240, rect.height || 460);
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) {
      cv.width = Math.round(w * dpr);
      cv.height = Math.round(h * dpr);
    }
    const ctx = cv.getContext("2d");
    ctx.save();
    ctx.scale(dpr, dpr);
    ctx.fillStyle = "#050912";
    ctx.fillRect(0, 0, w, h);

    // Camera target: (0,0,0.5) in Global Mode, or selected robot's world pose in Single Mode!
    let tgtX = 0, tgtY = 0, tgtZ = 0.6;
    const sel = this.telemetry?.robots?.find((r) => r.agv_id === this.telemetry.selected_robot);
    if (this.viewMode === "single" && sel) {
      tgtX = sel.world_pos[0];
      tgtY = sel.world_pos[1];
      tgtZ = 0.6;
    }

    const cy = Math.cos(this.yaw), sy = Math.sin(this.yaw);
    const cp = Math.cos(this.pitch), sp = Math.sin(this.pitch);
    const camX = tgtX - this.dist * cp * cy;
    const camY = tgtY - this.dist * cp * sy;
    const camZ = tgtZ + this.dist * sp;

    const fx = tgtX - camX, fy = tgtY - camY, fz = tgtZ - camZ;
    const fl = Math.hypot(fx, fy, fz) || 1;
    const F = [fx / fl, fy / fl, fz / fl];
    let rx = F[1], ry = -F[0];
    const rl = Math.hypot(rx, ry) || 1;
    const R = [rx / rl, ry / rl, 0];
    const U = [
      R[1] * F[2] - R[2] * F[1],
      R[2] * F[0] - R[0] * F[2],
      R[0] * F[1] - R[1] * F[0],
    ];

    const focal = Math.min(w, h) * 0.95;
    const project = (x, y, z) => {
      const vx = x - camX, vy = y - camY, vz = z - camZ;
      const cz = vx * F[0] + vy * F[1] + vz * F[2];
      if (cz < 0.3) return null;
      const cx = vx * R[0] + vy * R[1] + vz * R[2];
      const cy2 = vx * U[0] + vy * U[1] + vz * U[2];
      return [w * 0.5 + (cx / cz) * focal, h * 0.52 - (cy2 / cz) * focal, cz];
    };

    const drawLine = (a, b, stroke, lw = 1) => {
      const pa = project(a[0], a[1], a[2]);
      const pb = project(b[0], b[1], b[2]);
      if (!pa || !pb) return;
      ctx.beginPath();
      ctx.moveTo(pa[0], pa[1]);
      ctx.lineTo(pb[0], pb[1]);
      ctx.strokeStyle = stroke;
      ctx.lineWidth = lw;
      ctx.stroke();
    };

    const drawBox3D = (cx, cy, cz, sx, sy, sz, stroke, lw = 1.2, yaw = 0) => {
      const hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
      const c = Math.cos(yaw), s = Math.sin(yaw);
      const local = [
        [-hx, -hy, -hz], [hx, -hy, -hz], [hx, hy, -hz], [-hx, hy, -hz],
        [-hx, -hy, hz], [hx, -hy, hz], [hx, hy, hz], [-hx, hy, hz],
      ];
      const world = local.map(([lx, ly, lz]) => [cx + lx * c - ly * s, cy + lx * s + ly * c, cz + lz]);
      const edges = [[0,1],[1,2],[2,3],[3,0],[4,5],[5,6],[6,7],[7,4],[0,4],[1,5],[2,6],[3,7]];
      for (const [i, j] of edges) drawLine(world[i], world[j], stroke, lw);
    };

    // 1. Dynamic Full-Scale Warehouse Metric Grid (56m x 36m for 28x18 smart_warehouse!)
    const halfW = Math.round((this.telemetry?.map_width_m || 56) / 2);
    const halfH = Math.round((this.telemetry?.map_height_m || 36) / 2);
    for (let x = -halfW; x <= halfW; x += 2) {
      drawLine([x, -halfH, 0], [x, halfH, 0], x === 0 ? "rgba(56,189,248,0.22)" : "rgba(148,163,184,0.08)", 1);
    }
    for (let y = -halfH; y <= halfH; y += 2) {
      drawLine([-halfW, y, 0], [halfW, y, 0], y === 0 ? "rgba(56,189,248,0.22)" : "rgba(148,163,184,0.08)", 1);
    }

    // 2. Online 2D Occupancy Grid SLAM Map on Floor!
    if (this.showSlam && this.slam) {
      ctx.fillStyle = "rgba(16, 185, 129, 0.14)";
      for (const [fx2, fy2] of this.slam.free_cells || []) {
        const p = project(fx2, fy2, 0.02);
        if (p) ctx.fillRect(p[0] - 2.5, p[1] - 2.5, 5, 5);
      }
      ctx.fillStyle = "rgba(244, 63, 94, 0.42)";
      for (const [ox, oy] of this.slam.occupied_cells || []) {
        const p = project(ox, oy, 0.05);
        if (p) ctx.fillRect(p[0] - 2.2, p[1] - 2.2, 4.4, 4.4);
      }
    }

    // 3. Rock-Solid Globally Fused 3D Voxel Point Cloud!
    if (this.cloud && this.cloud.length > 0) {
      for (let i = 0; i < this.cloud.length; i++) {
        const pt = this.cloud[i];
        const p2 = project(pt[0], pt[1], pt[2]);
        if (!p2) continue;
        const szPt = Math.max(1.6, Math.min(3.5, 32 / p2[2]));
        ctx.fillStyle = this._zColor(pt[2]);
        ctx.fillRect(p2[0] - szPt * 0.5, p2[1] - szPt * 0.5, szPt, szPt);
      }
    } else {
      ctx.fillStyle = "#94a3b8";
      ctx.font = "13px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("等待 NVIDIA Isaac Sim 5.1.0 6机融合 3D 点云与 SLAM 数据...", w / 2, h / 2);
    }

    // 4. Real 3D Euclidean Obstacle Cluster Bounding Boxes!
    if (this.showClusters && this.clusters && this.clusters.length > 0) {
      ctx.font = "600 9px ui-monospace, monospace";
      ctx.textAlign = "center";
      for (const cl of this.clusters) {
        const [cx, cy2, cz] = cl.center;
        const [sx, sy2, sz] = cl.size;
        drawBox3D(cx, cy2, cz, sx, sy2, sz, cl.color + "bb", 1.15);
        if (cl.label === "OBSTACLE_CRATE" || cl.label.startsWith("AGV:")) {
          const topP = project(cx, cy2, cz + sz * 0.5 + 0.35);
          if (topP) {
            ctx.fillStyle = cl.color;
            ctx.fillText(`${cl.label} (${cl.points}pt)`, topP[0], topP[1]);
          }
        }
      }
    }

    // 5. All 6 Real 4WD Robots & 6 Physical Euro Pallets!
    for (const pal of this.telemetry?.pallets || []) {
      const [px, py, pz] = pal.world_pos;
      drawBox3D(px, py, pz + 0.22, 0.65, 0.52, 0.42, pal.color, 1.5);
    }

    ctx.font = "700 10px ui-monospace, monospace";
    ctx.textAlign = "center";
    for (const r of this.telemetry?.robots || []) {
      const [rx2, ry2, rz2] = r.world_pos;
      const yawRad = (r.yaw_deg * Math.PI) / 180;
      const isSel = r.agv_id === this.telemetry.selected_robot;
      const col = isSel ? "#38bdf8" : r.variant === "forklift" ? "#f59e0b" : "#10b981";
      drawBox3D(rx2, ry2, rz2 + 0.30, 1.05, 0.68, 0.52, col, isSel ? 2.2 : 1.5, yawRad);
      // Forward heading arrow
      drawLine(
        [rx2, ry2, rz2 + 0.35],
        [rx2 + 1.15 * Math.cos(yawRad), ry2 + 1.15 * Math.sin(yawRad), rz2 + 0.35],
        "#ffffff",
        2.0
      );
      const lblP = project(rx2, ry2, rz2 + 1.15);
      if (lblP) {
        ctx.fillStyle = isSel ? "#38bdf8" : "#e2e8f0";
        ctx.fillText(r.carrying_pallet ? `${r.agv_id} 📦` : r.agv_id, lblP[0], lblP[1]);
      }
    }

    ctx.restore();
  }
}
