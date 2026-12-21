// 2D FLU Map tab: live SLAM state badge, map points, flight trail, planned_path, hazards, drone pose & heading arrow.
import { $, on, h, fmt, fitCanvas, selId, store } from '../core.js';

const HAZARD_COLORS = {
  HUMAN: '#38bdf8',
  FALL_RISK: '#f59e0b',
  FIRE: '#ef4444',
  SMOKE: '#94a3b8',
  CRACK: '#a78bfa',
  HAZARD_SIGN: '#facc15',
};

const MAX_SCALE_RADIUS_M = 25.0;
const trailOffset = {};

const slamPillEl = h('span', { class: 'ros-pill muted' }, 'SLAM: NO SLAM');
const readoutEl = h('span', { class: 'mono small' }, 'x=–  y=–  z=–  yaw=–');
const mapMetaEl = h('span', { class: 'muted small mono' }, '0 pts');
const scaleEl = h('span', { class: 'muted small mono' }, 'FLU (+X up, +Y left)');
const btnClearTrailEl = h('button', {
  class: 'chip',
  type: 'button',
  title: 'Clear displayed flight trail',
  onclick: () => {
    const id = selId();
    if (!id) return;
    const rawTrail = store.rosState?.[id]?.trail;
    trailOffset[id] = Array.isArray(rawTrail) ? rawTrail.length : 0;
    draw();
  },
}, 'Clear trail');
const canvas = h('canvas', { class: 'map-canvas' });
const stage = h('div', { class: 'map-stage' }, canvas);

$('#pane-map').replaceChildren(
  h('div', { class: 'ros-pane' },
    h('div', { class: 'ros-bar' },
      slamPillEl,
      readoutEl,
      h('span', { class: 'grow' }),
      mapMetaEl,
      scaleEl,
      btnClearTrailEl,
    ),
    stage,
  ),
);

function slamStatusMeta(rawState, pose) {
  const s = String(rawState || '').trim().toUpperCase();
  if (s === 'TRACKING_OK') return { text: 'SLAM: TRACKING_OK', cls: 'ok' };
  if (s === 'INITIALIZING' || s === 'WAITING') return { text: `SLAM: ${s}`, cls: 'warn' };
  if (s === 'LOST') return { text: 'SLAM: LOST', cls: 'danger' };
  if (s) return { text: `SLAM: ${s}`, cls: 'info' };
  if (pose && pose.source === 'scaled') return { text: 'SLAM: POSE OK', cls: 'ok' };
  if (pose && pose.source === 'raw_slam') return { text: 'SLAM: RAW POSE', cls: 'warn' };
  return { text: 'SLAM: NO SLAM', cls: 'muted' };
}

function pickGridStep(pxPerMeter) {
  const targetPx = 60;
  const raw = targetPx / Math.max(1e-3, pxPerMeter);
  const steps = [0.25, 0.5, 1, 2, 5, 10, 20, 50];
  for (const s of steps) if (s >= raw) return s;
  return 50;
}

function draw() {
  const rect = canvas.getBoundingClientRect();
  if (rect.width < 4 || rect.height < 4) return;

  const { w, h: ch, dpr } = fitCanvas(canvas);
  const ctx = canvas.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

  const cw = w / dpr;
  const chCss = ch / dpr;
  ctx.clearRect(0, 0, cw, chCss);
  ctx.fillStyle = '#0f1115';
  ctx.fillRect(0, 0, cw, chCss);

  const id = selId();
  const st = (id && store.rosState?.[id]) || {};
  const pose = st.pose && typeof st.pose === 'object' ? st.pose : null;
  const hasPose = !!(pose && Number.isFinite(Number(pose.x)) && Number.isFinite(Number(pose.y)));
  const path = Array.isArray(st.planned_path) ? st.planned_path : [];
  const hazards = Array.isArray(st.hazards) ? st.hazards : [];
  const rawTrail = Array.isArray(st.trail) ? st.trail : [];
  if (id && trailOffset[id] != null && rawTrail.length < trailOffset[id]) {
    trailOffset[id] = 0;
  }
  const offset = (id && trailOffset[id]) || 0;
  const trail = offset > 0 ? rawTrail.slice(offset) : rawTrail;
  const mapPoints = Array.isArray(st.map_points) ? st.map_points : [];

  const slam = slamStatusMeta(st.slam_state, hasPose ? pose : null);
  slamPillEl.className = `ros-pill ${slam.cls}`;
  slamPillEl.textContent = slam.text;

  const srcTag = hasPose && pose.source ? ` · ${pose.source === 'scaled' ? 'scaled' : 'raw'}` : '';
  const ptCount = st.map_points_count ?? mapPoints.length;
  mapMetaEl.textContent = `${ptCount} pts${srcTag}`;

  if (hasPose) {
    const yawDeg = pose.yaw != null ? (Number(pose.yaw) * 180 / Math.PI) : null;
    readoutEl.textContent = `x=${fmt(pose.x, 2)} m  y=${fmt(pose.y, 2)} m  z=${fmt(pose.z, 2)} m  yaw=${fmt(yawDeg, 1)}°`;
  } else {
    readoutEl.textContent = 'x=–  y=–  z=–  yaw=–';
  }

  // Reference center for outlier-safe map_points auto-scaling.
  const refX = hasPose ? Number(pose.x) : 0;
  const refY = hasPose ? Number(pose.y) : 0;

  // Collect world points (FLU: x forward, y left) for auto-scaling.
  const pts = [[0, 0]];
  if (hasPose) pts.push([Number(pose.x), Number(pose.y)]);
  for (const tp of trail) {
    if (Array.isArray(tp) && Number.isFinite(Number(tp[0])) && Number.isFinite(Number(tp[1]))) {
      pts.push([Number(tp[0]), Number(tp[1])]);
    }
  }
  for (const p of path) {
    if (p && Number.isFinite(Number(p.x)) && Number.isFinite(Number(p.y))) {
      pts.push([Number(p.x), Number(p.y)]);
    }
  }
  for (const hz of hazards) {
    if (hz && Number.isFinite(Number(hz.x)) && Number.isFinite(Number(hz.y))) {
      pts.push([Number(hz.x), Number(hz.y)]);
    }
  }
  for (const mp of mapPoints) {
    if (!Array.isArray(mp)) continue;
    const mx = Number(mp[0]);
    const my = Number(mp[1]);
    if (Number.isFinite(mx) && Number.isFinite(my) && Math.hypot(mx - refX, my - refY) <= MAX_SCALE_RADIUS_M) {
      pts.push([mx, my]);
    }
  }

  let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
  for (const [x, y] of pts) {
    if (x < minX) minX = x;
    if (x > maxX) maxX = x;
    if (y < minY) minY = y;
    if (y > maxY) maxY = y;
  }
  const midX = (minX + maxX) / 2;
  const midY = (minY + maxY) / 2;
  const spanX = Math.max(4.0, (maxX - minX) * 1.3);
  const spanY = Math.max(4.0, (maxY - minY) * 1.3);
  const pxPerM = Math.min(cw / spanY, chCss / spanX);
  const step = pickGridStep(pxPerM);

  scaleEl.textContent = `grid ${step} m · FLU (+X ↑, +Y ←)`;

  // FLU -> canvas: +X is UP (-canvasY), +Y is LEFT (-canvasX)
  const toPx = (wx, wy) => [cw / 2 - (wy - midY) * pxPerM, chCss / 2 - (wx - midX) * pxPerM];

  const visHalfX = (chCss / 2) / pxPerM;
  const visHalfY = (cw / 2) / pxPerM;
  const xStart = Math.floor((midX - visHalfX) / step) * step;
  const xEnd = Math.ceil((midX + visHalfX) / step) * step;
  const yStart = Math.floor((midY - visHalfY) / step) * step;
  const yEnd = Math.ceil((midY + visHalfY) / step) * step;

  // 1. Grid lines
  ctx.lineWidth = 1;
  ctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
  for (let gx = xStart; gx <= xEnd + 1e-6; gx += step) {
    const [, py] = toPx(gx, midY);
    const isZero = Math.abs(gx) < 1e-6;
    ctx.strokeStyle = isZero ? '#2b303a' : '#1b1e25';
    ctx.beginPath();
    ctx.moveTo(0, py);
    ctx.lineTo(cw, py);
    ctx.stroke();
    if (!isZero) {
      ctx.fillStyle = '#6b7280';
      ctx.fillText(`${Number(gx.toFixed(2))}m`, 6, py - 3);
    }
  }
  for (let gy = yStart; gy <= yEnd + 1e-6; gy += step) {
    const [px] = toPx(midX, gy);
    const isZero = Math.abs(gy) < 1e-6;
    ctx.strokeStyle = isZero ? '#2b303a' : '#1b1e25';
    ctx.beginPath();
    ctx.moveTo(px, 0);
    ctx.lineTo(px, chCss);
    ctx.stroke();
  }

  // Origin crosshair
  const [ox, oy] = toPx(0, 0);
  ctx.strokeStyle = '#4b5563';
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(ox - 6, oy); ctx.lineTo(ox + 6, oy);
  ctx.moveTo(ox, oy - 6); ctx.lineTo(ox, oy + 6);
  ctx.stroke();

  // 2. Decimated 2D SLAM/OctoMap pointcloud
  if (mapPoints.length > 0) {
    ctx.fillStyle = 'rgba(212, 216, 224, 0.48)';
    for (const mp of mapPoints) {
      if (!Array.isArray(mp)) continue;
      const mx = Number(mp[0]);
      const my = Number(mp[1]);
      if (!Number.isFinite(mx) || !Number.isFinite(my)) continue;
      const [px, py] = toPx(mx, my);
      if (px < -2 || px > cw + 2 || py < -2 || py > chCss + 2) continue;
      ctx.fillRect(px - 1.25, py - 1.25, 2.5, 2.5);
    }
  }

  // 3. Drone flight trail (null entries break segments across SLAM jumps/source switches)
  if (trail.length >= 2) {
    ctx.strokeStyle = 'rgba(47, 182, 100, 0.78)';
    ctx.lineWidth = 1.75;
    ctx.beginPath();
    let started = false;
    for (const tp of trail) {
      if (tp == null) {
        if (started) {
          ctx.stroke();
          ctx.beginPath();
          started = false;
        }
        continue;
      }
      if (!Array.isArray(tp)) continue;
      const tx = Number(tp[0]);
      const ty = Number(tp[1]);
      if (!Number.isFinite(tx) || !Number.isFinite(ty)) continue;
      const [px, py] = toPx(tx, ty);
      if (!started) { ctx.moveTo(px, py); started = true; }
      else ctx.lineTo(px, py);
    }
    if (started) ctx.stroke();
  }

  // 4. Planned path polyline
  if (path.length >= 1) {
    ctx.strokeStyle = '#e5a93c';
    ctx.lineWidth = 2;
    ctx.setLineDash([5, 4]);
    ctx.beginPath();
    path.forEach((p, idx) => {
      const [px, py] = toPx(Number(p.x || 0), Number(p.y || 0));
      if (idx === 0) ctx.moveTo(px, py);
      else ctx.lineTo(px, py);
    });
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = '#f3c46b';
    for (const p of path) {
      const [px, py] = toPx(Number(p.x || 0), Number(p.y || 0));
      ctx.beginPath();
      ctx.arc(px, py, 2.5, 0, Math.PI * 2);
      ctx.fill();
    }
  }

  // 5. Hazards
  ctx.font = '11px ui-monospace, Menlo, Consolas, monospace';
  for (const hz of hazards) {
    if (!hz || !Number.isFinite(Number(hz.x)) || !Number.isFinite(Number(hz.y))) continue;
    const type = String(hz.type ?? hz.label ?? 'HAZARD').toUpperCase();
    const color = HAZARD_COLORS[type] || '#fb923c';
    const [px, py] = toPx(Number(hz.x), Number(hz.y));

    ctx.fillStyle = color;
    ctx.beginPath();
    ctx.arc(px, py, 6, 0, Math.PI * 2);
    ctx.fill();
    ctx.strokeStyle = '#060a0f';
    ctx.lineWidth = 1.5;
    ctx.stroke();

    ctx.fillStyle = color;
    ctx.fillText(type, px + 9, py + 4);
  }

  // 6. Drone pose + heading arrow (rotated in FLU world space so +X=fwd, +Y=left)
  if (hasPose) {
    const wx = Number(pose.x);
    const wy = Number(pose.y);
    const yaw = Number(pose.yaw || 0);
    const cos = Math.cos(yaw);
    const sin = Math.sin(yaw);
    const [dx, dy] = toPx(wx, wy);

    const rM = Math.max(12 / pxPerM, 0.16);
    const localToPx = (lx, ly) => toPx(wx + lx * cos - ly * sin, wy + lx * sin + ly * cos);
    const tip = localToPx(rM * 1.4, 0);
    const leftWing = localToPx(-rM * 0.85, rM * 0.8);
    const tail = localToPx(-rM * 0.35, 0);
    const rightWing = localToPx(-rM * 0.85, -rM * 0.8);

    const isRaw = pose.source === 'raw_slam';
    ctx.fillStyle = isRaw ? '#f59e0b' : '#22c55e';
    ctx.strokeStyle = '#ecfdf5';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(tip[0], tip[1]);
    ctx.lineTo(leftWing[0], leftWing[1]);
    ctx.lineTo(tail[0], tail[1]);
    ctx.lineTo(rightWing[0], rightWing[1]);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    // Small beacon ring around drone
    ctx.strokeStyle = isRaw ? 'rgba(245, 158, 11, 0.45)' : 'rgba(34, 197, 94, 0.35)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.arc(dx, dy, 16, 0, Math.PI * 2);
    ctx.stroke();
  }

  // 7. FLU axis indicator (top-right corner)
  const axX = cw - 34;
  const axY = 36;
  ctx.strokeStyle = '#d4d8e0';
  ctx.fillStyle = '#8b929c';
  ctx.lineWidth = 1.5;
  ctx.font = '10px ui-monospace, Menlo, Consolas, monospace';
  ctx.beginPath(); ctx.moveTo(axX, axY); ctx.lineTo(axX, axY - 18); ctx.stroke();
  ctx.fillText('+X', axX - 6, axY - 22);
  ctx.strokeStyle = '#8b929c';
  ctx.beginPath(); ctx.moveTo(axX, axY); ctx.lineTo(axX - 18, axY); ctx.stroke();
  ctx.fillText('+Y', axX - 36, axY + 3);

  // Empty-state overlay when neither pose nor map points have arrived yet
  if (!hasPose && mapPoints.length === 0) {
    const rawState = String(st.slam_state || '').trim().toUpperCase();
    const note = rawState === 'WAITING' || rawState === 'INITIALIZING'
      ? `SLAM: ${rawState} — move Tello gently with parallax to initialize`
      : rawState === 'LOST'
        ? 'SLAM: LOST — slowly return to a textured area to relocalize'
        : 'Waiting for ROS SLAM / OctoMap stream...';
    ctx.font = '12px ui-monospace, Menlo, Consolas, monospace';
    ctx.fillStyle = 'rgba(148, 163, 184, 0.85)';
    ctx.textAlign = 'center';
    ctx.fillText(note, cw / 2, chCss / 2 + 28);
    ctx.textAlign = 'left';
  }
}

new ResizeObserver(draw).observe(stage);

on('hello', (d) => {
  if (d?.ros_state) {
    store.rosState ||= {};
    Object.assign(store.rosState, d.ros_state);
  }
  draw();
});
on('select', draw);
on('tab', (t) => { if (t === 'map') requestAnimationFrame(draw); });
on('ros_state', (d) => {
  if (!d?.drone) return;
  store.rosState ||= {};
  store.rosState[d.drone] = d;
  if (d.drone === selId()) draw();
});
