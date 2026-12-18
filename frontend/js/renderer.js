/**
 * AetherRCS 60FPS High-DPI 2D Tactical + 2.5D Isometric Digital Twin Renderer.
 * Supports pan/zoom, client-side smooth kinematics interpolation, LiDAR cones,
 * time-space traffic locks, thermal congestion heatmap, PLC doors & 3D racks.
 */

export class TwinRenderer {
  constructor(canvas) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.viewMode = "2d"; // "2d" | "iso"

    // Camera state
    this.cam = { x: 0, y: 0, zoom: 1.0 };
    this.tileSize = 36;
    this.isoTileW = 46;
    this.isoTileH = 23;

    // Layer toggles
    this.layers = {
      paths: true,
      locks: true,
      lidar: true,
      heatmap: false,
      zones: true,
    };

    // Interpolated AGV poses for buttery 60fps
    this.visualAgvs = new Map();
    this.selectedAgvId = null;
    this.followAgvId = null;
    this.hoverCell = null;

    this.mapData = null;
    this.stateData = null;
    this.animTime = 0;

    this._resize();
    window.addEventListener("resize", () => this._resize());
  }

  _resize() {
    const dpr = window.devicePixelRatio || 1;
    const rect = this.canvas.parentElement.getBoundingClientRect();
    this.width = Math.max(300, rect.width);
    this.height = Math.max(200, rect.height);
    this.canvas.width = Math.round(this.width * dpr);
    this.canvas.height = Math.round(this.height * dpr);
    this.ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    if (this.mapData && !this.followAgvId) {
      this.fitView();
    }
  }

  setMap(mapData) {
    this.mapData = mapData;
    this.fitView();
  }

  setState(state) {
    this.stateData = state;
    const seen = new Set();
    for (const a of state.agvs || []) {
      seen.add(a.agv_id);
      let vis = this.visualAgvs.get(a.agv_id);
      if (!vis) {
        vis = { x: a.x, y: a.y, heading: a.heading };
        this.visualAgvs.set(a.agv_id, vis);
      }
      vis.targetX = a.x;
      vis.targetY = a.y;
      vis.targetHeading = a.heading;
      vis.data = a;
    }
    for (const k of this.visualAgvs.keys()) {
      if (!seen.has(k)) this.visualAgvs.delete(k);
    }
  }

  setViewMode(mode) {
    this.viewMode = mode;
    this.fitView();
  }

  fitView() {
    if (!this.mapData) return;
    const mw = this.mapData.width;
    const mh = this.mapData.height;
    const usableW = this.width - 64;
    const usableH = this.height - 140;

    if (this.viewMode === "2d") {
      const worldW = mw * this.tileSize;
      const worldH = mh * this.tileSize;
      const zoom = Math.min(usableW / worldW, usableH / worldH, 1.55);
      this.cam.zoom = Math.max(0.45, zoom);
      this.cam.x = (this.width - worldW * this.cam.zoom) / 2;
      this.cam.y = (this.height - worldH * this.cam.zoom) / 2 + 12;
    } else {
      const isoW = (mw + mh) * (this.isoTileW / 2);
      const isoH = (mw + mh) * (this.isoTileH / 2) + 40;
      const zoom = Math.min(usableW / isoW, usableH / isoH, 1.35);
      this.cam.zoom = Math.max(0.4, zoom);
      // Center of map in iso local coords
      const cx = ((mw - mh) / 2) * (this.isoTileW / 2);
      const cy = ((mw + mh) / 2) * (this.isoTileH / 2);
      this.cam.x = this.width / 2 - cx * this.cam.zoom;
      this.cam.y = this.height / 2 - cy * this.cam.zoom + 18;
    }
  }

  // Coordinate conversions
  gridToScreen(gx, gy) {
    if (this.viewMode === "2d") {
      return {
        x: this.cam.x + (gx + 0.5) * this.tileSize * this.cam.zoom,
        y: this.cam.y + (gy + 0.5) * this.tileSize * this.cam.zoom,
      };
    }
    const ix = (gx - gy) * (this.isoTileW / 2);
    const iy = (gx + gy) * (this.isoTileH / 2);
    return {
      x: this.cam.x + ix * this.cam.zoom,
      y: this.cam.y + iy * this.cam.zoom,
    };
  }

  screenToGrid(sx, sy) {
    if (!this.mapData) return null;
    let gx, gy;
    if (this.viewMode === "2d") {
      gx = Math.floor((sx - this.cam.x) / (this.tileSize * this.cam.zoom));
      gy = Math.floor((sy - this.cam.y) / (this.tileSize * this.cam.zoom));
    } else {
      const lx = (sx - this.cam.x) / this.cam.zoom;
      const ly = (sy - this.cam.y) / this.cam.zoom;
      const hw = this.isoTileW / 2;
      const hh = this.isoTileH / 2;
      const fx = (lx / hw + ly / hh) / 2;
      const fy = (ly / hh - lx / hw) / 2;
      gx = Math.floor(fx + 0.5);
      gy = Math.floor(fy + 0.5);
    }
    if (gx < 0 || gy < 0 || gx >= this.mapData.width || gy >= this.mapData.height) {
      return null;
    }
    return { x: gx, y: gy };
  }

  hitTestAgv(sx, sy) {
    let best = null;
    let bestDist = 24 * Math.max(0.8, this.cam.zoom);
    for (const [id, vis] of this.visualAgvs.entries()) {
      const p = this.gridToScreen(vis.x, vis.y);
      const d = Math.hypot(sx - p.x, sy - p.y);
      if (d < bestDist) {
        bestDist = d;
        best = id;
      }
    }
    return best;
  }

  // Smooth, low-latency 60FPS interpolation over 30Hz server telemetry
  _stepInterpolation(dt) {
    const alpha = 1 - Math.exp(-26 * dt);
    const rotAlpha = 1 - Math.exp(-20 * dt);
    for (const vis of this.visualAgvs.values()) {
      const dx = vis.targetX - vis.x;
      const dy = vis.targetY - vis.y;
      if (Math.abs(dx) + Math.abs(dy) > 3.0) {
        // Snap on teleport / map reset
        vis.x = vis.targetX;
        vis.y = vis.targetY;
      } else {
        vis.x += dx * alpha;
        vis.y += dy * alpha;
      }
      const diff = Math.atan2(
        Math.sin(vis.targetHeading - vis.heading),
        Math.cos(vis.targetHeading - vis.heading)
      );
      vis.heading += diff * rotAlpha;
    }

    // Smooth camera follow
    if (this.followAgvId && this.visualAgvs.has(this.followAgvId)) {
      const v = this.visualAgvs.get(this.followAgvId);
      const curScreen = this.gridToScreen(v.x, v.y);
      this.cam.x += (this.width / 2 - curScreen.x) * Math.min(1, dt * 6);
      this.cam.y += (this.height / 2 - curScreen.y) * Math.min(1, dt * 6);
    }
  }

  render(dt) {
    this.animTime += dt;
    this._stepInterpolation(dt);

    const ctx = this.ctx;
    ctx.clearRect(0, 0, this.width, this.height);

    // Subtle dot backdrop
    this._drawBackdrop(ctx);

    if (!this.mapData) return;

    if (this.viewMode === "2d") {
      this._render2D(ctx);
    } else {
      this._renderIso(ctx);
    }
  }

  _drawBackdrop(ctx) {
    const step = 28;
    ctx.fillStyle = "rgba(148, 163, 184, 0.08)";
    for (let x = (this.cam.x % step + step) % step; x < this.width; x += step) {
      for (let y = (this.cam.y % step + step) % step; y < this.height; y += step) {
        ctx.fillRect(x, y, 1.2, 1.2);
      }
    }
  }

  // =====================================================================
  // 2D TACTICAL VIEW
  // =====================================================================
  _render2D(ctx) {
    const ts = this.tileSize;
    const mw = this.mapData.width;
    const mh = this.mapData.height;

    ctx.save();
    ctx.translate(this.cam.x, this.cam.y);
    ctx.scale(this.cam.zoom, this.cam.zoom);

    // Outer map floor plate
    ctx.fillStyle = "rgba(10, 16, 29, 0.94)";
    ctx.strokeStyle = "rgba(56, 189, 248, 0.25)";
    ctx.lineWidth = 1.5;
    this._roundRect(ctx, -4, -4, mw * ts + 8, mh * ts + 8, 8);
    ctx.fill();
    ctx.stroke();

    // Door & Charger lookup
    const doorsMap = new Map();
    for (const d of this.stateData?.doors || []) doorsMap.set(`${d.x},${d.y}`, d);
    const chargersMap = new Map();
    for (const c of this.stateData?.chargers || []) chargersMap.set(`${c.x},${c.y}`, c);

    // 1. Cells
    for (let y = 0; y < mh; y++) {
      const row = this.mapData.cells[y];
      for (let x = 0; x < mw; x++) {
        this._draw2DCell(ctx, row[x], x * ts, y * ts, ts, doorsMap, chargersMap);
      }
    }

    // 2. Zone overlays
    if (this.layers.zones && this.mapData.zones_meta) {
      for (const z of this.mapData.zones_meta) {
        const zx = z.x * ts;
        const zy = z.y * ts;
        const zw = z.w * ts;
        const zh = z.h * ts;
        ctx.save();
        ctx.strokeStyle = z.color + "55";
        ctx.lineWidth = 1.2;
        ctx.setLineDash([5, 4]);
        ctx.strokeRect(zx + 1, zy + 1, zw - 2, zh - 2);
        ctx.setLineDash([]);
        ctx.fillStyle = z.color + "cc";
        ctx.font = "600 10px sans-serif";
        ctx.fillText(z.name, zx + 5, zy + 12);
        ctx.restore();
      }
    }

    // 3. Thermal Heatmap
    if (this.layers.heatmap && this.stateData?.heatmap) {
      const hm = this.stateData.heatmap;
      for (let y = 0; y < mh; y++) {
        for (let x = 0; x < mw; x++) {
          const val = hm[y]?.[x] || 0;
          if (val < 1.2) continue;
          const norm = Math.min(1, val / 35);
          const cx = (x + 0.5) * ts;
          const cy = (y + 0.5) * ts;
          const grad = ctx.createRadialGradient(cx, cy, 2, cx, cy, ts * 0.9);
          const color =
            norm > 0.65
              ? `rgba(244, 63, 94, ${0.42 * norm})`
              : norm > 0.3
              ? `rgba(245, 158, 11, ${0.38 * norm})`
              : `rgba(6, 182, 212, ${0.32 * norm})`;
          grad.addColorStop(0, color);
          grad.addColorStop(1, "rgba(0,0,0,0)");
          ctx.fillStyle = grad;
          ctx.fillRect(x * ts - ts * 0.4, y * ts - ts * 0.4, ts * 1.8, ts * 1.8);
        }
      }
    }

    // 4. Traffic Reservation Locks
    if (this.layers.locks) {
      for (const vis of this.visualAgvs.values()) {
        const a = vis.data;
        if (!a || !a.locked_cells) continue;
        const isSel = a.agv_id === this.selectedAgvId;
        ctx.strokeStyle = isSel ? "#38bdf8" : "rgba(56, 189, 248, 0.35)";
        ctx.fillStyle = isSel ? "rgba(56, 189, 248, 0.14)" : "rgba(56, 189, 248, 0.05)";
        ctx.lineWidth = isSel ? 1.6 : 1;
        for (const [lx, ly] of a.locked_cells) {
          ctx.fillRect(lx * ts + 2, ly * ts + 2, ts - 4, ts - 4);
          ctx.strokeRect(lx * ts + 2.5, ly * ts + 2.5, ts - 5, ts - 5);
        }
      }
    }

    // 5. Planned Paths & Motion Trails
    if (this.layers.paths) {
      for (const vis of this.visualAgvs.values()) {
        const a = vis.data;
        if (!a) continue;
        const isSel = a.agv_id === this.selectedAgvId;

        // Motion trail
        if (a.trail && a.trail.length > 2) {
          ctx.beginPath();
          a.trail.forEach(([tx, ty], i) => {
            const px = (tx + 0.5) * ts;
            const py = (ty + 0.5) * ts;
            i === 0 ? ctx.moveTo(px, py) : ctx.lineTo(px, py);
          });
          ctx.strokeStyle = a.color + (isSel ? "66" : "28");
          ctx.lineWidth = isSel ? 3 : 2;
          ctx.lineCap = "round";
          ctx.stroke();
        }

        // Future path
        if (a.path && a.path.length > 1) {
          ctx.save();
          ctx.beginPath();
          ctx.moveTo((vis.x + 0.5) * ts, (vis.y + 0.5) * ts);
          for (let i = 1; i < a.path.length; i++) {
            ctx.lineTo((a.path[i][0] + 0.5) * ts, (a.path[i][1] + 0.5) * ts);
          }
          ctx.strokeStyle = isSel ? "#38bdf8" : a.color + "99";
          ctx.lineWidth = isSel ? 2.6 : 1.6;
          ctx.setLineDash([6, 4]);
          ctx.lineDashOffset = -this.animTime * 22;
          ctx.stroke();
          ctx.restore();

          // Target bullseye
          const last = a.path[a.path.length - 1];
          const gx = (last[0] + 0.5) * ts;
          const gy = (last[1] + 0.5) * ts;
          const pulse = 4 + Math.sin(this.animTime * 5) * 1.8;
          ctx.beginPath();
          ctx.arc(gx, gy, pulse, 0, Math.PI * 2);
          ctx.strokeStyle = a.color;
          ctx.lineWidth = 1.5;
          ctx.stroke();
        }
      }
    }

    // 6. Hover cell highlight
    if (this.hoverCell) {
      ctx.strokeStyle = "rgba(56, 189, 248, 0.75)";
      ctx.lineWidth = 1.5;
      ctx.strokeRect(this.hoverCell.x * ts + 1, this.hoverCell.y * ts + 1, ts - 2, ts - 2);
    }

    // 7. AGVs (LiDAR cones + Chassis + Cargo + Labels)
    for (const vis of this.visualAgvs.values()) {
      this._draw2DAGV(ctx, vis, ts);
    }

    // Axis Coordinate Ticks
    ctx.fillStyle = "rgba(100, 116, 139, 0.65)";
    ctx.font = "9px ui-monospace, monospace";
    ctx.textAlign = "center";
    for (let x = 0; x < mw; x += 2) {
      ctx.fillText(String(x), (x + 0.5) * ts, -8);
    }
    ctx.textAlign = "right";
    for (let y = 0; y < mh; y += 2) {
      ctx.fillText(String(y), -8, (y + 0.5) * ts + 3);
    }

    ctx.restore();
  }

  _draw2DCell(ctx, cell, px, py, ts, doorsMap, chargersMap) {
    // Base grid hairline
    ctx.strokeStyle = "rgba(148, 163, 184, 0.065)";
    ctx.lineWidth = 1;
    ctx.strokeRect(px, py, ts, ts);

    const t = cell.type;
    if (t === "wall") {
      ctx.fillStyle = "#1e293b";
      ctx.fillRect(px + 0.5, py + 0.5, ts - 1, ts - 1);
      ctx.strokeStyle = "#334155";
      ctx.strokeRect(px + 2, py + 2, ts - 4, ts - 4);
    } else if (t === "rack") {
      ctx.fillStyle = "rgba(49, 46, 129, 0.58)";
      ctx.fillRect(px + 2, py + 2, ts - 4, ts - 4);
      ctx.strokeStyle = "#6366f1";
      ctx.lineWidth = 1.2;
      ctx.strokeRect(px + 2.5, py + 2.5, ts - 5, ts - 5);
      // Rack shelf bars + crate silhouette
      ctx.fillStyle = "rgba(129, 140, 248, 0.35)";
      ctx.fillRect(px + 6, py + 6, ts - 12, ts * 0.28);
      ctx.fillRect(px + 6, py + ts * 0.52, ts - 12, ts * 0.28);
    } else if (t === "inbound") {
      ctx.fillStyle = "rgba(6, 182, 212, 0.18)";
      ctx.fillRect(px + 1, py + 1, ts - 2, ts - 2);
      ctx.strokeStyle = "#06b6d4";
      ctx.lineWidth = 1.4;
      ctx.strokeRect(px + 2, py + 2, ts - 4, ts - 4);
      ctx.fillStyle = "#67e8f9";
      ctx.font = "700 9px ui-monospace, monospace";
      ctx.textAlign = "center";
      ctx.fillText("IN", px + ts / 2, py + ts / 2 + 3);
    } else if (t === "outbound") {
      ctx.fillStyle = "rgba(16, 185, 129, 0.18)";
      ctx.fillRect(px + 1, py + 1, ts - 2, ts - 2);
      ctx.strokeStyle = "#10b981";
      ctx.lineWidth = 1.4;
      ctx.strokeRect(px + 2, py + 2, ts - 4, ts - 4);
      ctx.fillStyle = "#6ee7b7";
      ctx.font = "700 8.5px ui-monospace, monospace";
      ctx.textAlign = "center";
      ctx.fillText("OUT", px + ts / 2, py + ts / 2 + 3);
    } else if (t === "workstation") {
      ctx.fillStyle = "rgba(236, 72, 153, 0.16)";
      ctx.fillRect(px + 1, py + 1, ts - 2, ts - 2);
      ctx.strokeStyle = "#ec4899";
      ctx.lineWidth = 1.3;
      ctx.strokeRect(px + 2, py + 2, ts - 4, ts - 4);
      ctx.fillStyle = "#f9a8d4";
      ctx.font = "700 9px ui-monospace, monospace";
      ctx.textAlign = "center";
      ctx.fillText("WS", px + ts / 2, py + ts / 2 + 3);
    } else if (t === "charger") {
      const ch = chargersMap.get(`${cell.x},${cell.y}`);
      const active = ch && ch.occupied_by;
      ctx.fillStyle = active ? "rgba(16, 185, 129, 0.24)" : "rgba(245, 158, 11, 0.15)";
      ctx.fillRect(px + 2, py + 2, ts - 4, ts - 4);
      ctx.strokeStyle = active ? "#10b981" : "#f59e0b";
      ctx.lineWidth = 1.4;
      ctx.strokeRect(px + 2, py + 2, ts - 4, ts - 4);
      if (active) {
        const r = 6 + ((this.animTime * 10) % 10);
        ctx.beginPath();
        ctx.arc(px + ts / 2, py + ts / 2, r, 0, Math.PI * 2);
        ctx.strokeStyle = `rgba(16, 185, 129, ${1 - (r - 6) / 10})`;
        ctx.stroke();
      }
      ctx.fillStyle = active ? "#34d399" : "#fbbf24";
      ctx.font = "700 12px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("⚡", px + ts / 2, py + ts / 2 + 4);
    } else if (t === "parking") {
      ctx.fillStyle = "rgba(100, 116, 139, 0.1)";
      ctx.fillRect(px + 2, py + 2, ts - 4, ts - 4);
      ctx.strokeStyle = "rgba(148, 163, 184, 0.3)";
      ctx.setLineDash([3, 3]);
      ctx.strokeRect(px + 3, py + 3, ts - 6, ts - 6);
      ctx.setLineDash([]);
      ctx.fillStyle = "rgba(148, 163, 184, 0.45)";
      ctx.font = "700 10px ui-monospace, monospace";
      ctx.textAlign = "center";
      ctx.fillText("P", px + ts / 2, py + ts / 2 + 4);
    } else if (t === "slow_zone") {
      ctx.fillStyle = "rgba(234, 179, 8, 0.12)";
      ctx.fillRect(px + 1, py + 1, ts - 2, ts - 2);
      ctx.strokeStyle = "rgba(234, 179, 8, 0.4)";
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(px + 4, py + ts - 4);
      ctx.lineTo(px + ts - 4, py + 4);
      ctx.stroke();
    } else if (t === "no_go") {
      ctx.fillStyle = "rgba(244, 63, 94, 0.16)";
      ctx.fillRect(px + 1, py + 1, ts - 2, ts - 2);
      ctx.strokeStyle = "rgba(244, 63, 94, 0.55)";
      ctx.beginPath();
      ctx.moveTo(px + 4, py + 4);
      ctx.lineTo(px + ts - 4, py + ts - 4);
      ctx.moveTo(px + ts - 4, py + 4);
      ctx.lineTo(px + 4, py + ts - 4);
      ctx.stroke();
    } else if (t === "door") {
      const door = doorsMap.get(`${cell.x},${cell.y}`);
      const prog = door ? door.open_progress : 0;
      ctx.fillStyle = prog > 0.3 ? "rgba(16, 185, 129, 0.15)" : "rgba(56, 189, 248, 0.15)";
      ctx.fillRect(px + 1, py + 1, ts - 2, ts - 2);
      // Animated sliding door leaves
      const leafW = ((ts - 4) / 2) * (1 - prog * 0.85);
      ctx.fillStyle = prog > 0.3 ? "#10b981" : "#38bdf8";
      ctx.fillRect(px + 2, py + ts / 2 - 3, leafW, 6);
      ctx.fillRect(px + ts - 2 - leafW, py + ts / 2 - 3, leafW, 6);
    } else if (t === "temp_obstacle") {
      ctx.fillStyle = "rgba(249, 115, 22, 0.25)";
      ctx.fillRect(px + 2, py + 2, ts - 4, ts - 4);
      ctx.strokeStyle = "#f97316";
      ctx.lineWidth = 1.6;
      ctx.strokeRect(px + 3, py + 3, ts - 6, ts - 6);
      ctx.fillStyle = "#fdba74";
      ctx.font = "700 12px sans-serif";
      ctx.textAlign = "center";
      ctx.fillText("▲", px + ts / 2, py + ts / 2 + 4);
    }

    // One-way lane chevron
    if (cell.one_way && cell.one_way !== "none") {
      ctx.save();
      ctx.translate(px + ts / 2, py + ts / 2);
      const ang = { E: 0, S: Math.PI / 2, W: Math.PI, N: -Math.PI / 2 }[cell.one_way] || 0;
      ctx.rotate(ang);
      ctx.strokeStyle = "rgba(56, 189, 248, 0.32)";
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(-4, -4);
      ctx.lineTo(3, 0);
      ctx.lineTo(-4, 4);
      ctx.stroke();
      ctx.restore();
    }
  }

  _draw2DAGV(ctx, vis, ts) {
    const a = vis.data;
    if (!a) return;
    const cx = (vis.x + 0.5) * ts;
    const cy = (vis.y + 0.5) * ts;
    const isSel = a.agv_id === this.selectedAgvId;
    const isFault = a.state === "fault";

    ctx.save();
    ctx.translate(cx, cy);

    // 1. LiDAR Safety Scan Fan
    if (this.layers.lidar && (a.speed > 0.05 || isFault || isSel)) {
      ctx.save();
      ctx.rotate(vis.heading);
      const coneLen = isFault ? ts * 1.15 : ts * 1.45;
      const grad = ctx.createRadialGradient(0, 0, 4, 0, 0, coneLen);
      if (isFault) {
        grad.addColorStop(0, "rgba(244, 63, 94, 0.42)");
        grad.addColorStop(1, "rgba(244, 63, 94, 0)");
      } else {
        grad.addColorStop(0, "rgba(56, 189, 248, 0.28)");
        grad.addColorStop(1, "rgba(56, 189, 248, 0)");
      }
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.arc(0, 0, coneLen, -0.52, 0.52);
      ctx.closePath();
      ctx.fillStyle = grad;
      ctx.fill();
      ctx.restore();
    }

    // 2. Selection Halo
    if (isSel) {
      const r = ts * 0.56 + Math.sin(this.animTime * 6) * 2;
      ctx.beginPath();
      ctx.arc(0, 0, r, 0, Math.PI * 2);
      ctx.strokeStyle = "#38bdf8";
      ctx.lineWidth = 2;
      ctx.stroke();
    }

    // 3. Loading / Unloading Radial Progress Arc
    if (a.state === "loading" || a.state === "unloading") {
      ctx.beginPath();
      ctx.arc(0, 0, ts * 0.46, -Math.PI / 2, -Math.PI / 2 + Math.PI * 2 * a.action_progress);
      ctx.strokeStyle = a.state === "loading" ? "#a78bfa" : "#34d399";
      ctx.lineWidth = 3;
      ctx.stroke();
    }

    // 4. Vehicle Body (Rotated along heading)
    ctx.save();
    ctx.rotate(vis.heading);

    // Shadow
    ctx.fillStyle = "rgba(0, 0, 0, 0.45)";
    this._roundRect(ctx, -12, -10, 26, 22, 5);
    ctx.fill();

    const bodyColor = isFault ? "#e11d48" : a.color;
    if (a.vehicle_type === "forklift") {
      // Fork prongs in front
      ctx.fillStyle = "#cbd5e1";
      ctx.fillRect(9, -6, 7, 2.5);
      ctx.fillRect(9, 3.5, 7, 2.5);
      ctx.fillStyle = "#0f172a";
      ctx.strokeStyle = bodyColor;
      ctx.lineWidth = 2;
      this._roundRect(ctx, -12, -9, 22, 18, 4);
      ctx.fill();
      ctx.stroke();
    } else if (a.vehicle_type === "heavy") {
      ctx.fillStyle = "#0f172a";
      ctx.strokeStyle = bodyColor;
      ctx.lineWidth = 2.2;
      this._roundRect(ctx, -13, -11, 26, 22, 4);
      ctx.fill();
      ctx.stroke();
      ctx.fillStyle = bodyColor;
      ctx.fillRect(-10, -12, 5, 2);
      ctx.fillRect(5, -12, 5, 2);
      ctx.fillRect(-10, 10, 5, 2);
      ctx.fillRect(5, 10, 5, 2);
    } else if (a.vehicle_type === "sorting") {
      ctx.beginPath();
      ctx.arc(0, 0, 11, 0, Math.PI * 2);
      ctx.fillStyle = "#0f172a";
      ctx.fill();
      ctx.strokeStyle = bodyColor;
      ctx.lineWidth = 2;
      ctx.stroke();
    } else {
      // Latent stealth chassis
      ctx.fillStyle = "#0f172a";
      ctx.strokeStyle = bodyColor;
      ctx.lineWidth = 2;
      this._roundRect(ctx, -12, -10, 24, 20, 6);
      ctx.fill();
      ctx.stroke();
    }

    // Front headlights
    ctx.fillStyle = isFault ? "#fda4af" : "#e0f2fe";
    ctx.fillRect(9, -5.5, 2.5, 3);
    ctx.fillRect(9, 2.5, 2.5, 3);

    // Carried Cargo Box
    if (a.carrying_cargo) {
      ctx.fillStyle = a.carrying_cargo.color || "#38bdf8";
      this._roundRect(ctx, -6, -6, 12, 12, 2.5);
      ctx.fill();
      ctx.strokeStyle = "rgba(255,255,255,0.6)";
      ctx.lineWidth = 1;
      ctx.stroke();
    } else {
      // Center status LED
      ctx.beginPath();
      ctx.arc(0, 0, 3.2, 0, Math.PI * 2);
      ctx.fillStyle = isFault ? "#fb7185" : a.state === "charging" ? "#fbbf24" : bodyColor;
      ctx.fill();
    }
    ctx.restore();

    // 5. Floating ID & Battery Mini-bar
    const shortId = a.agv_id.replace("AGV-", "");
    ctx.font = "600 8.5px ui-monospace, monospace";
    ctx.textAlign = "center";
    const tagW = 36;
    ctx.fillStyle = "rgba(6, 10, 20, 0.82)";
    this._roundRect(ctx, -tagW / 2, -25, tagW, 11, 3);
    ctx.fill();
    ctx.fillStyle = isSel ? "#38bdf8" : "#e2e8f0";
    ctx.fillText(shortId, 0, -16.8);

    // Battery bar
    const bw = 24;
    const batPct = Math.max(0, Math.min(1, a.battery / 100));
    ctx.fillStyle = "rgba(15, 23, 42, 0.9)";
    ctx.fillRect(-bw / 2, 14, bw, 3);
    ctx.fillStyle = a.battery > 45 ? "#10b981" : a.battery > 22 ? "#f59e0b" : "#f43f5e";
    ctx.fillRect(-bw / 2, 14, bw * batPct, 3);

    ctx.restore();
  }

  // =====================================================================
  // 2.5D ISOMETRIC DIGITAL TWIN VIEW
  // =====================================================================
  _renderIso(ctx) {
    const mw = this.mapData.width;
    const mh = this.mapData.height;
    const hw = this.isoTileW / 2;
    const hh = this.isoTileH / 2;

    const doorsMap = new Map();
    for (const d of this.stateData?.doors || []) doorsMap.set(`${d.x},${d.y}`, d);
    const chargersMap = new Map();
    for (const c of this.stateData?.chargers || []) chargersMap.set(`${c.x},${c.y}`, c);

    ctx.save();
    ctx.translate(this.cam.x, this.cam.y);
    ctx.scale(this.cam.zoom, this.cam.zoom);

    const toIso = (gx, gy) => ({ x: (gx - gy) * hw, y: (gx + gy) * hh });

    // 1. Floor tiles pass
    for (let y = 0; y < mh; y++) {
      for (let x = 0; x < mw; x++) {
        const cell = this.mapData.cells[y][x];
        const p = toIso(x, y);
        let fill = "#0c1322";
        let stroke = "rgba(148, 163, 184, 0.08)";
        if (cell.type === "inbound") { fill = "rgba(6, 182, 212, 0.24)"; stroke = "#06b6d4"; }
        else if (cell.type === "outbound") { fill = "rgba(16, 185, 129, 0.24)"; stroke = "#10b981"; }
        else if (cell.type === "workstation") { fill = "rgba(236, 72, 153, 0.22)"; stroke = "#ec4899"; }
        else if (cell.type === "charger") { fill = "rgba(245, 158, 11, 0.22)"; stroke = "#f59e0b"; }
        else if (cell.type === "parking") { fill = "rgba(100, 116, 139, 0.16)"; stroke = "rgba(148,163,184,0.3)"; }
        else if (cell.type === "slow_zone") { fill = "rgba(234, 179, 8, 0.18)"; stroke = "rgba(234,179,8,0.4)"; }
        else if (cell.type === "no_go") { fill = "rgba(244, 63, 94, 0.2)"; stroke = "rgba(244,63,94,0.5)"; }

        // Heatmap tint on floor
        if (this.layers.heatmap && this.stateData?.heatmap) {
          const hv = this.stateData.heatmap[y]?.[x] || 0;
          if (hv > 2) {
            const norm = Math.min(1, hv / 30);
            fill = norm > 0.6 ? `rgba(244, 63, 94, ${0.4 * norm})` : `rgba(245, 158, 11, ${0.35 * norm})`;
          }
        }

        this._drawIsoDiamond(ctx, p.x, p.y, hw, hh, fill, stroke);

        if (this.hoverCell && this.hoverCell.x === x && this.hoverCell.y === y) {
          this._drawIsoDiamond(ctx, p.x, p.y, hw, hh, "rgba(56,189,248,0.22)", "#38bdf8");
        }
      }
    }

    // 2. Floor glowing paths & locks
    if (this.layers.paths) {
      for (const vis of this.visualAgvs.values()) {
        const a = vis.data;
        if (!a || !a.path || a.path.length < 2) continue;
        ctx.save();
        ctx.beginPath();
        const startP = toIso(vis.x, vis.y);
        ctx.moveTo(startP.x, startP.y);
        for (let i = 1; i < a.path.length; i++) {
          const pt = toIso(a.path[i][0], a.path[i][1]);
          ctx.lineTo(pt.x, pt.y);
        }
        ctx.strokeStyle = a.agv_id === this.selectedAgvId ? "#38bdf8" : a.color + "aa";
        ctx.lineWidth = a.agv_id === this.selectedAgvId ? 3 : 1.8;
        ctx.setLineDash([5, 4]);
        ctx.lineDashOffset = -this.animTime * 20;
        ctx.stroke();
        ctx.restore();
      }
    }

    // 3. Depth-sorted 3D Objects (walls, racks, doors, chargers, obstacles, AGVs)
    const renderables = [];
    for (let y = 0; y < mh; y++) {
      for (let x = 0; x < mw; x++) {
        const cell = this.mapData.cells[y][x];
        if (["wall", "rack", "door", "temp_obstacle", "charger"].includes(cell.type)) {
          renderables.push({ kind: "cell", depth: x + y, x, y, cell });
        }
      }
    }
    for (const vis of this.visualAgvs.values()) {
      renderables.push({ kind: "agv", depth: vis.x + vis.y + 0.15, vis });
    }
    renderables.sort((a, b) => a.depth - b.depth);

    for (const item of renderables) {
      if (item.kind === "cell") {
        const p = toIso(item.x, item.y);
        const t = item.cell.type;
        if (t === "wall") {
          this._drawIsoBox(ctx, p.x, p.y, hw * 0.94, hh * 0.94, 18, "#334155", "#1e293b", "#0f172a");
        } else if (t === "rack") {
          // 2-tier 3D industrial warehouse rack!
          this._drawIsoBox(ctx, p.x, p.y, hw * 0.84, hh * 0.84, 24, "#4f46e5", "#3730a3", "#1e1b4b");
          this._drawIsoBox(ctx, p.x, p.y - 24, hw * 0.65, hh * 0.65, 8, "#38bdf8", "#0284c7", "#0369a1");
        } else if (t === "temp_obstacle") {
          this._drawIsoBox(ctx, p.x, p.y, hw * 0.6, hh * 0.6, 14, "#fb923c", "#ea580c", "#9a3412");
        } else if (t === "door") {
          const d = doorsMap.get(`${item.x},${item.y}`);
          const prog = d ? d.open_progress : 0;
          const h = 22 * (1 - prog * 0.85);
          if (h > 2) {
            this._drawIsoBox(ctx, p.x, p.y, hw * 0.8, hh * 0.25, h, "#38bdf8", "#0284c7", "#0369a1");
          }
        } else if (t === "charger") {
          const ch = chargersMap.get(`${item.x},${item.y}`);
          const active = ch && ch.occupied_by;
          this._drawIsoBox(
            ctx,
            p.x - hw * 0.4,
            p.y - hh * 0.4,
            hw * 0.28,
            hh * 0.28,
            16,
            active ? "#34d399" : "#fbbf24",
            active ? "#059669" : "#d97706",
            "#0f172a"
          );
        }
      } else {
        const vis = item.vis;
        const a = vis.data;
        if (!a) continue;
        const p = toIso(vis.x, vis.y);
        const isSel = a.agv_id === this.selectedAgvId;
        const isFault = a.state === "fault";
        const topC = isFault ? "#f43f5e" : a.color;

        // Soft floor shadow
        this._drawIsoDiamond(ctx, p.x, p.y + 2, hw * 0.68, hh * 0.68, "rgba(0,0,0,0.45)", "transparent");

        // Selection ring on floor
        if (isSel) {
          this._drawIsoDiamond(ctx, p.x, p.y, hw * 0.85, hh * 0.85, "rgba(56,189,248,0.18)", "#38bdf8");
        }

        // 3D AGV Chassis
        const chHeight = a.vehicle_type === "forklift" ? 13 : a.vehicle_type === "heavy" ? 11 : 8;
        this._drawIsoBox(ctx, p.x, p.y, hw * 0.62, hh * 0.62, chHeight, topC, "#1e293b", "#0f172a");

        // 3D Carried Cargo Box on top!
        if (a.carrying_cargo) {
          const cCol = a.carrying_cargo.color || "#38bdf8";
          this._drawIsoBox(ctx, p.x, p.y - chHeight, hw * 0.46, hh * 0.46, 11, cCol, "#1e293b", "#0f172a");
        }

        // Floating HUD tag
        const tagY = p.y - chHeight - (a.carrying_cargo ? 21 : 10);
        ctx.font = "600 8.5px ui-monospace, monospace";
        ctx.textAlign = "center";
        ctx.fillStyle = "rgba(6,10,20,0.84)";
        this._roundRect(ctx, p.x - 19, tagY - 9, 38, 12, 3);
        ctx.fill();
        ctx.fillStyle = isSel ? "#38bdf8" : "#f1f5f9";
        ctx.fillText(a.agv_id.replace("AGV-", ""), p.x, tagY);
      }
    }

    ctx.restore();
  }

  _drawIsoDiamond(ctx, cx, cy, hw, hh, fill, stroke) {
    ctx.beginPath();
    ctx.moveTo(cx, cy - hh);
    ctx.lineTo(cx + hw, cy);
    ctx.lineTo(cx, cy + hh);
    ctx.lineTo(cx - hw, cy);
    ctx.closePath();
    if (fill !== "transparent") {
      ctx.fillStyle = fill;
      ctx.fill();
    }
    if (stroke !== "transparent") {
      ctx.strokeStyle = stroke;
      ctx.lineWidth = 1;
      ctx.stroke();
    }
  }

  _drawIsoBox(ctx, cx, cy, hw, hh, h, topColor, leftColor, rightColor) {
    // Left face
    ctx.beginPath();
    ctx.moveTo(cx - hw, cy);
    ctx.lineTo(cx, cy + hh);
    ctx.lineTo(cx, cy + hh - h);
    ctx.lineTo(cx - hw, cy - h);
    ctx.closePath();
    ctx.fillStyle = leftColor;
    ctx.fill();

    // Right face
    ctx.beginPath();
    ctx.moveTo(cx + hw, cy);
    ctx.lineTo(cx, cy + hh);
    ctx.lineTo(cx, cy + hh - h);
    ctx.lineTo(cx + hw, cy - h);
    ctx.closePath();
    ctx.fillStyle = rightColor;
    ctx.fill();

    // Top face
    ctx.beginPath();
    ctx.moveTo(cx, cy - hh - h);
    ctx.lineTo(cx + hw, cy - h);
    ctx.lineTo(cx, cy + hh - h);
    ctx.lineTo(cx - hw, cy - h);
    ctx.closePath();
    ctx.fillStyle = topColor;
    ctx.fill();
    ctx.strokeStyle = "rgba(255,255,255,0.16)";
    ctx.lineWidth = 0.8;
    ctx.stroke();
  }

  _roundRect(ctx, x, y, w, h, r) {
    ctx.beginPath();
    ctx.moveTo(x + r, y);
    ctx.arcTo(x + w, y, x + w, y + h, r);
    ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r);
    ctx.arcTo(x, y, x + w, y, r);
    ctx.closePath();
  }
}
