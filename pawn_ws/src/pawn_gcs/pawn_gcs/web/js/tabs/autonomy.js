// Autonomy tab: pre-flight readiness gate, safety-locked autonomy triggers, real Trigger responses, pose & waypoint summary.
import { $, api, on, h, fmt, hhmmss, selId, store, toast } from '../core.js';

const POSE_FRESH_MAX_SEC = 3.0;

const statePillEl = h('span', { class: 'ros-pill muted' }, 'Autopilot: –');
const updatedEl = h('span', { class: 'muted small mono' }, '–');
const slamReadyEl = h('span', { class: 'ros-pill muted' }, 'SLAM: NO DATA');
const poseReadyEl = h('span', { class: 'ros-pill muted' }, 'Pose: None');
const frontiersReadyEl = h('span', { class: 'ros-pill muted' }, 'Frontiers: 0');
const batteryReadyEl = h('span', { class: 'ros-pill muted' }, 'Battery: –');
const feedbackEl = h('div', { class: 'autonomy-feedback hidden', 'aria-live': 'polite' });

const poseValEl = h('span', { class: 'mono' }, '–');
const wpCountEl = h('span', { class: 'mono' }, '0');
const hazardCountEl = h('span', { class: 'mono' }, '0');

let busy = false;
const buttonsByAction = {};
const actionButtons = [];

async function triggerAutonomy(action, label) {
  const id = selId();
  if (!id) {
    toast('No drone selected', 'warn');
    return;
  }
  busy = true;
  render();
  try {
    await api('/drones/' + encodeURIComponent(id) + '/autonomy/' + action, {});
    toast(`${id}: ${label} sent — awaiting autopilot...`, 'info', 2500);
  } catch (e) {
    toast(`${label}: ${e.message}`, 'error');
  } finally {
    busy = false;
    render();
  }
}

const ACTIONS = [
  { action: 'start_explore', label: 'Start Explore', cls: 'btn ok' },
  { action: 'rth', label: 'Return to Home (RTH)', cls: 'btn warn' },
  { action: 'manual_override', label: 'Manual Override', cls: 'btn danger' },
];

for (const { action, label, cls } of ACTIONS) {
  const btn = h('button', { class: cls, type: 'button', onclick: () => triggerAutonomy(action, label) }, label);
  buttonsByAction[action] = btn;
  actionButtons.push(btn);
}

$('#pane-autonomy').replaceChildren(
  h('div', { class: 'ros-pane' },
    h('div', { class: 'card' },
      h('div', { class: 'card-h' },
        h('h2', {}, 'Autopilot Control'),
        statePillEl,
        updatedEl,
      ),
      h('div', { class: 'preflight-row' },
        slamReadyEl,
        poseReadyEl,
        frontiersReadyEl,
        batteryReadyEl,
      ),
      h('div', { class: 'row gap wrap autonomy-actions' }, ...actionButtons),
      feedbackEl,
    ),
    h('div', { class: 'card' },
      h('div', { class: 'card-h' }, h('h2', {}, 'Navigation Summary')),
      h('div', { class: 'kv' },
        h('span', {}, 'pose (FLU)'), poseValEl,
        h('span', {}, 'planned waypoints'), wpCountEl,
        h('span', {}, 'confirmed hazards'), hazardCountEl,
      ),
    ),
  ),
);

function stateClass(stateText) {
  const s = String(stateText || '').toUpperCase();
  if (!s || s === '–') return 'muted';
  if (s.includes('ERROR') || s.includes('FAIL') || s.includes('ABORT') || s.includes('EMERGENCY') || s.includes('LOST')) return 'danger';
  if (s.includes('RTH') || s.includes('MANUAL') || s.includes('OVERRIDE') || s.includes('WAIT')) return 'warn';
  if (s.includes('EXPLORE') || s.includes('ACTIVE') || s.includes('FLY') || s.includes('INSPECT')) return 'ok';
  return 'info';
}

function renderFeedback(res) {
  if (!res || !res.action) {
    feedbackEl.className = 'autonomy-feedback hidden';
    feedbackEl.textContent = '';
    return;
  }
  const stamp = res.t ? `[${hhmmss(res.t)}] ` : '';
  const status = res.success ? 'OK' : 'REJECTED';
  const detail = res.message ? `: ${res.message}` : '';
  feedbackEl.className = `autonomy-feedback ${res.success ? 'ok' : 'danger'}`;
  feedbackEl.textContent = `${stamp}${res.action} — ${status}${detail}`;
}

function render() {
  const id = selId();
  const st = (id && store.rosState?.[id]) || {};
  const apState = st.autopilot_state || '–';
  statePillEl.className = `ros-pill ${stateClass(apState)}`;
  statePillEl.textContent = `Autopilot: ${apState}`;

  updatedEl.textContent = st.updated_at ? hhmmss(st.updated_at) : 'no ROS state';

  const nowSec = Date.now() / 1000;
  const p = st.pose && typeof st.pose === 'object' ? st.pose : null;
  const hasPose = !!(p && p.x != null && p.y != null);
  const poseTs = p ? (p.t ?? st.pose_updated_at ?? st.updated_at ?? null) : null;
  const poseFresh = hasPose && poseTs != null && (nowSec - Number(poseTs)) <= POSE_FRESH_MAX_SEC;

  // SLAM pill
  const slamState = String(st.slam_state || '').trim().toUpperCase();
  if (slamState === 'TRACKING_OK') {
    slamReadyEl.className = 'ros-pill ok';
    slamReadyEl.textContent = 'SLAM: OK';
  } else if (slamState === 'INITIALIZING' || slamState === 'WAITING') {
    slamReadyEl.className = 'ros-pill warn';
    slamReadyEl.textContent = `SLAM: ${slamState}`;
  } else if (slamState === 'LOST') {
    slamReadyEl.className = 'ros-pill danger';
    slamReadyEl.textContent = 'SLAM: LOST';
  } else if (slamState) {
    slamReadyEl.className = 'ros-pill info';
    slamReadyEl.textContent = `SLAM: ${slamState}`;
  } else if (poseFresh && p.source === 'scaled') {
    slamReadyEl.className = 'ros-pill ok';
    slamReadyEl.textContent = 'SLAM: POSE OK';
  } else {
    slamReadyEl.className = 'ros-pill muted';
    slamReadyEl.textContent = 'SLAM: NO DATA';
  }

  const slamReady = slamState === 'TRACKING_OK' || (!slamState && poseFresh && p?.source === 'scaled');

  // Pose Fresh pill
  if (poseFresh) {
    poseReadyEl.className = 'ros-pill ok';
    poseReadyEl.textContent = 'Pose: Fresh';
  } else if (hasPose) {
    poseReadyEl.className = 'ros-pill danger';
    poseReadyEl.textContent = 'Pose: Stale';
  } else {
    poseReadyEl.className = 'ros-pill muted';
    poseReadyEl.textContent = 'Pose: None';
  }

  // Frontiers pill
  const fCount = st.frontiers_count;
  if (fCount != null && Number(fCount) > 0) {
    frontiersReadyEl.className = 'ros-pill ok';
    frontiersReadyEl.textContent = `Frontiers: ${Number(fCount)}`;
  } else {
    frontiersReadyEl.className = 'ros-pill warn';
    frontiersReadyEl.textContent = `Frontiers: ${fCount != null ? Number(fCount) : 0}`;
  }

  // Battery pill
  const rawBat = id ? store.tel?.[id]?.state?.bat : null;
  const bat = rawBat != null && Number.isFinite(Number(rawBat)) ? Number(rawBat) : null;
  if (bat == null) {
    batteryReadyEl.className = 'ros-pill muted';
    batteryReadyEl.textContent = 'Battery: –';
  } else if (bat > 20) {
    batteryReadyEl.className = 'ros-pill ok';
    batteryReadyEl.textContent = `Battery: ${Math.round(bat)}%`;
  } else if (bat > 15) {
    batteryReadyEl.className = 'ros-pill warn';
    batteryReadyEl.textContent = `Battery: ${Math.round(bat)}%`;
  } else {
    batteryReadyEl.className = 'ros-pill danger';
    batteryReadyEl.textContent = `Battery: ${Math.round(bat)}%`;
  }
  const batteryCritical = bat != null && bat <= 15;

  // Safety locking (Manual Override is NEVER locked by pre-flight checks)
  const exploreBtn = buttonsByAction.start_explore;
  const rthBtn = buttonsByAction.rth;
  const overrideBtn = buttonsByAction.manual_override;

  const exploreBlockReason = !id
    ? 'No drone selected'
    : !slamReady
      ? 'Locked: SLAM tracking is not ready'
      : !poseFresh
        ? 'Locked: pose is missing or stale'
        : batteryCritical
          ? 'Locked: battery critically low (<= 15%)'
          : '';
  exploreBtn.disabled = busy || !!exploreBlockReason;
  exploreBtn.title = exploreBlockReason || 'Start autonomous frontier exploration';

  const rthBlockReason = !id
    ? 'No drone selected'
    : !slamReady
      ? 'Locked: SLAM tracking is not ready'
      : !poseFresh
        ? 'Locked: pose is missing or stale'
        : '';
  rthBtn.disabled = busy || !!rthBlockReason;
  rthBtn.title = rthBlockReason || 'Return to home position';

  overrideBtn.disabled = !id || busy;
  overrideBtn.title = 'Always available: suspend autonomy and return control to operator';

  renderFeedback(st.last_autonomy_result);

  if (hasPose) {
    const yawDeg = p.yaw != null ? (Number(p.yaw) * 180 / Math.PI) : null;
    poseValEl.textContent = `x=${fmt(p.x, 2)} m, y=${fmt(p.y, 2)} m, z=${fmt(p.z, 2)} m, yaw=${fmt(yawDeg, 1)}°`;
  } else {
    poseValEl.textContent = '–';
  }

  const wps = Array.isArray(st.planned_path) ? st.planned_path : [];
  wpCountEl.textContent = String(wps.length);

  const haz = Array.isArray(st.hazards) ? st.hazards : [];
  hazardCountEl.textContent = String(haz.length);
}

setInterval(render, 1000);

on('hello', (d) => {
  if (d?.ros_state) {
    store.rosState ||= {};
    Object.assign(store.rosState, d.ros_state);
  }
  render();
});
on('select', render);
on('tab', (t) => { if (t === 'autonomy') render(); });
on('telemetry', (d) => { if (d?.drone === selId()) render(); });
on('ros_state', (d) => {
  if (!d?.drone) return;
  store.rosState ||= {};
  store.rosState[d.drone] = d;
  if (d.drone === selId()) render();
});
on('autonomy_result', (d) => {
  if (!d?.drone) return;
  store.rosState ||= {};
  store.rosState[d.drone] = {
    ...(store.rosState[d.drone] || {}),
    last_autonomy_result: d,
  };
  if (d.drone === selId()) {
    renderFeedback(d);
    const label = d.success ? 'OK' : 'REJECTED';
    const msg = d.message ? `${d.drone} ${d.action} (${label}): ${d.message}` : `${d.drone} ${d.action}: ${label}`;
    toast(msg, d.success ? 'success' : 'error', d.success ? 3500 : 5000);
  }
});
