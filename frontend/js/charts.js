/**
 * High-DPI custom Canvas charts for AetherRCS real-time analytics.
 * Zero external dependencies — crisp rendering offline at any DPR.
 */

export function drawThroughputChart(canvas, history) {
  if (!canvas) return;
  const dpr = window.devicePixelRatio || 1;
  const rect = canvas.getBoundingClientRect();
  const w = Math.max(240, rect.width || 290);
  const h = 135;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, w, h);

  const pad = { l: 30, r: 10, t: 12, b: 20 };
  const plotW = w - pad.l - pad.r;
  const plotH = h - pad.t - pad.b;

  // Background horizontal grid lines
  ctx.strokeStyle = "rgba(148, 163, 184, 0.1)";
  ctx.lineWidth = 1;
  ctx.font = "10px ui-monospace, monospace";
  ctx.fillStyle = "#64748b";
  for (let i = 0; i <= 4; i++) {
    const y = pad.t + (plotH * i) / 4;
    ctx.beginPath();
    ctx.moveTo(pad.l, y);
    ctx.lineTo(w - pad.r, y);
    ctx.stroke();
    const pct = 100 - i * 25;
    ctx.fillText(`${pct}`, 4, y + 3);
  }

  if (!history || history.length < 2) {
    ctx.fillStyle = "#64748b";
    ctx.font = "11px sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("采集实时遥测数据中...", w / 2, h / 2);
    ctx.restore();
    return;
  }

  const maxThr = Math.max(60, ...history.map((d) => d.throughput_per_hr || 0)) * 1.15;

  const drawSeries = (getter, maxVal, stroke, fillTop) => {
    const pts = history.map((d, i) => {
      const x = pad.l + (plotW * i) / Math.max(1, history.length - 1);
      const val = Math.max(0, Math.min(maxVal, getter(d)));
      const y = pad.t + plotH - (val / maxVal) * plotH;
      return [x, y];
    });

    // Area fill
    const grad = ctx.createLinearGradient(0, pad.t, 0, pad.t + plotH);
    grad.addColorStop(0, fillTop);
    grad.addColorStop(1, "rgba(0,0,0,0)");
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pad.t + plotH);
    for (const [x, y] of pts) ctx.lineTo(x, y);
    ctx.lineTo(pts[pts.length - 1][0], pad.t + plotH);
    ctx.closePath();
    ctx.fillStyle = grad;
    ctx.fill();

    // Line
    ctx.beginPath();
    pts.forEach(([x, y], idx) => (idx === 0 ? ctx.moveTo(x, y) : ctx.lineTo(x, y)));
    ctx.strokeStyle = stroke;
    ctx.lineWidth = 1.8;
    ctx.stroke();

    // Last point dot
    const last = pts[pts.length - 1];
    ctx.beginPath();
    ctx.arc(last[0], last[1], 3, 0, Math.PI * 2);
    ctx.fillStyle = stroke;
    ctx.fill();
  };

  drawSeries((d) => d.utilization_pct || 0, 100, "#10b981", "rgba(16, 185, 129, 0.2)");
  drawSeries((d) => d.throughput_per_hr || 0, maxThr, "#38bdf8", "rgba(56, 189, 248, 0.24)");

  // Time labels
  ctx.fillStyle = "#64748b";
  ctx.font = "9.5px ui-monospace, monospace";
  ctx.textAlign = "left";
  ctx.fillText(history[0].time_str || "", pad.l, h - 4);
  ctx.textAlign = "right";
  ctx.fillText(history[history.length - 1].time_str || "", w - pad.r, h - 4);

  ctx.restore();
}

export function drawFleetDonut(canvas, legendEl, kpis) {
  if (!canvas || !kpis) return;
  const dpr = window.devicePixelRatio || 1;
  const size = 128;
  if (canvas.width !== size * dpr) {
    canvas.width = size * dpr;
    canvas.height = size * dpr;
  }
  const ctx = canvas.getContext("2d");
  ctx.save();
  ctx.scale(dpr, dpr);
  ctx.clearRect(0, 0, size, size);

  const segments = [
    { label: "作业中", val: kpis.active_agvs || 0, color: "#06b6d4" },
    { label: "空闲待命", val: kpis.idle_agvs || 0, color: "#64748b" },
    { label: "充电中", val: kpis.charging_agvs || 0, color: "#f59e0b" },
    { label: "故障/异常", val: kpis.faulted_agvs || 0, color: "#f43f5e" },
  ];

  const total = Math.max(1, segments.reduce((s, x) => s + x.val, 0));
  const cx = size / 2;
  const cy = size / 2;
  const r = 46;
  const thick = 13;

  let startAngle = -Math.PI / 2;
  for (const seg of segments) {
    if (seg.val <= 0) continue;
    const sweep = (seg.val / total) * Math.PI * 2;
    ctx.beginPath();
    ctx.arc(cx, cy, r, startAngle, startAngle + sweep - 0.03);
    ctx.strokeStyle = seg.color;
    ctx.lineWidth = thick;
    ctx.lineCap = "butt";
    ctx.stroke();
    startAngle += sweep;
  }

  // Center text
  ctx.fillStyle = "#f1f5f9";
  ctx.font = "700 20px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(`${kpis.total_agvs || 0}`, cx, cy - 5);
  ctx.fillStyle = "#64748b";
  ctx.font = "10px sans-serif";
  ctx.fillText("在线车辆", cx, cy + 12);

  ctx.restore();

  if (legendEl) {
    legendEl.innerHTML = segments
      .map(
        (s) => `
      <div class="donut-row">
        <span class="donut-left"><i class="donut-dot" style="background:${s.color}"></i>${s.label}</span>
        <span style="font-family:var(--font-mono);font-weight:600;">${s.val}</span>
      </div>`
      )
      .join("");
  }
}
