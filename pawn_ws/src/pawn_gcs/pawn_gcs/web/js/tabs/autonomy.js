// Autonomy tab: live autopilot state, exploration/RTH/manual override triggers, pose & waypoint summary.
import { $, api, on, h, fmt, hhmmss, selId, store, toast } from '../core.js';

const statePillEl = h('span', { class: 'ros-pill muted' }, 'Autopilot: –');
const updatedEl = h('span', { class: 'muted small mono' }, '–');
const poseValEl = h('span', { class: 'mono' }, '–');
const wpCountEl = h('span', { class: 'mono' }, '0');
const hazardCountEl = h('span', { class: 'mono' }, '0');

let busy = false;
const actionButtons = [];

async function triggerAutonomy(action, label) {
  const id = selId();
  if (!id) {
    toast('No drone selected', 'warn');
    return;
  }
  busy = true;
  actionButtons.forEach(b => b.disabled = true);
  try {
    await api('/drones/' + encodeURIComponent(id) + '/autonomy/' + action, {});
    toast(`${id}: ${label} requested`, 'success');
  } catch (e) {
    toast(`${label}: ${e.message}`, 'error');
  } finally {
    busy = false;
    actionButtons.forEach(b => b.disabled = !selId());
  }
}

const ACTIONS = [
  { action: 'start_explore', label: 'Start Explore', cls: 'btn ok' },
  { action: 'rth', label: 'Return to Home (RTH)', cls: 'btn warn' },
  { action: 'manual_override', label: 'Manual Override', cls: 'btn danger' },
];

for (const { action, label, cls } of ACTIONS) {
  const btn = h('button', { class: cls, onclick: () => triggerAutonomy(action, label) }, label);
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
      h('div', { class: 'row gap wrap autonomy-actions' }, ...actionButtons),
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
  if (s.includes('ERROR') || s.includes('FAIL') || s.includes('ABORT') || s.includes('EMERGENCY')) return 'danger';
  if (s.includes('RTH') || s.includes('MANUAL') || s.includes('OVERRIDE') || s.includes('WAIT')) return 'warn';
  if (s.includes('EXPLORE') || s.includes('ACTIVE') || s.includes('FLY') || s.includes('INSPECT')) return 'ok';
  return 'info';
}

function render() {
  const id = selId();
  if (!busy) actionButtons.forEach(b => b.disabled = !id);
  const st = (id && store.rosState?.[id]) || {};
  const apState = st.autopilot_state || '–';
  statePillEl.className = `ros-pill ${stateClass(apState)}`;
  statePillEl.textContent = `Autopilot: ${apState}`;

  updatedEl.textContent = st.updated_at ? hhmmss(st.updated_at) : 'no ROS state';

  const p = st.pose;
  if (p && p.x != null && p.y != null) {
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

on('hello', (d) => {
  if (d?.ros_state) {
    store.rosState ||= {};
    Object.assign(store.rosState, d.ros_state);
  }
  render();
});
on('select', render);
on('tab', (t) => { if (t === 'autonomy') render(); });
on('ros_state', (d) => {
  if (!d?.drone) return;
  store.rosState ||= {};
  store.rosState[d.drone] = d;
  if (d.drone === selId()) render();
});
