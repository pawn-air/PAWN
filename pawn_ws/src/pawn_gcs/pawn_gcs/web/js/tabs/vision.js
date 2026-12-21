// Vision & Triage tab: live annotated HUD frame, risk report badge, active perception banner, hazard count.
import { $, on, h, hhmmss, selId, store } from '../core.js';

const latestSeq = {};
let loading = false;
let pending = null;
let loadedForDrone = null;

const imgEl = h('img', { class: 'vision-hud-img hidden', alt: 'ROS Vision HUD' });
const fallbackEl = h('div', { class: 'vision-fallback' }, 'Waiting for ROS Vision HUD... (no frames yet: check that ./pawn.sh printed "vision ON")');
const riskBadgeEl = h('span', { class: 'ros-pill muted' }, 'Risk: –');
const hazardCountEl = h('span', { class: 'ros-pill' }, 'Hazards: 0');
const metaEl = h('span', { class: 'muted small mono' }, '–');
const activeBannerEl = h('div', { class: 'active-perception hidden' });
const stageEl = h('div', { class: 'vision-stage' }, imgEl, fallbackEl);
const btnFullEl = h('button', {
  class: 'chip',
  type: 'button',
  title: 'Toggle Vision HUD fullscreen',
  onclick: () => {
    if (document.fullscreenElement === stageEl) document.exitFullscreen?.();
    else stageEl.requestFullscreen?.();
  },
}, '⛶ Fullscreen');

document.addEventListener('fullscreenchange', () => {
  btnFullEl.textContent = document.fullscreenElement === stageEl ? '⛶ Exit' : '⛶ Fullscreen';
});

$('#pane-vision').replaceChildren(
  h('div', { class: 'ros-pane' },
    h('div', { class: 'ros-bar' },
      riskBadgeEl,
      hazardCountEl,
      h('span', { class: 'grow' }),
      metaEl,
      btnFullEl,
    ),
    activeBannerEl,
    stageEl,
  ),
);

function parseMaybeJson(val) {
  if (typeof val !== 'string') return val;
  const trimmed = val.trim();
  if (!trimmed) return '';
  if ((trimmed.startsWith('{') && trimmed.endsWith('}')) || (trimmed.startsWith('[') && trimmed.endsWith(']'))) {
    try { return JSON.parse(trimmed); } catch { return val; }
  }
  return val;
}

function classifySeverity(text) {
  const s = String(text || '').toUpperCase();
  if (
    s.includes('CRITICAL') || s.includes('HIGH') || s.includes('DANGER') || s.includes('SEVERE') ||
    s.includes('KIRMIZI') || s.includes('P1') || s.includes('SEVIYE_5') || s.includes('SEVIYE_4') ||
    s.includes('EKSTREM') || s.includes('KRITIK')
  ) return 'danger';
  if (
    s.includes('MEDIUM') || s.includes('MODERATE') || s.includes('WARN') || s.includes('ELEVATED') ||
    s.includes('TURUNCU') || s.includes('SARI') || s.includes('P2') || s.includes('P3') ||
    s.includes('SEVIYE_3') || s.includes('YUKSEK')
  ) return 'warn';
  if (
    s.includes('LOW') || s.includes('OK') || s.includes('SAFE') || s.includes('CLEAR') || s.includes('NONE') ||
    s.includes('YESIL') || s.includes('P5') || s.includes('SEVIYE_1') || s.includes('GUVENLI')
  ) return 'ok';
  if (s.includes('MAVI') || s.includes('P4') || s.includes('SEVIYE_2')) return 'info';
  return 'info';
}

function formatRisk(raw) {
  const parsed = parseMaybeJson(raw);
  if (parsed == null || parsed === '') return { text: 'Risk: –', cls: 'muted' };
  if (typeof parsed === 'object' && !Array.isArray(parsed)) {
    const ra = (parsed.risk_assessment && typeof parsed.risk_assessment === 'object')
      ? parsed.risk_assessment
      : parsed;
    const level = ra.triage_code ?? ra.overall_risk_level ?? ra.level ?? ra.risk_level ?? ra.severity ?? ra.triage ?? ra.status;
    const summary = ra.triage_summary ?? ra.summary ?? ra.message ?? ra.reason ?? ra.detail;
    const score = ra.overall_risk_score_100 ?? ra.score ?? ra.risk_score;
    const parts = [];
    if (level != null) parts.push(String(level).toUpperCase());
    if (score != null) parts.push(`score ${score}`);
    if (summary) parts.push(String(summary));
    const label = parts.length ? `Risk: ${parts.join(' · ')}` : `Risk: ${JSON.stringify(parsed)}`;
    return { text: label, cls: classifySeverity(label) };
  }
  const text = `Risk: ${String(parsed)}`;
  return { text, cls: classifySeverity(text) };
}

function formatActivePerception(raw) {
  const parsed = parseMaybeJson(raw);
  if (parsed == null || parsed === '') return null;
  if (typeof parsed === 'object') {
    const g0 = Array.isArray(parsed.goals)
      ? parsed.goals[0]
      : (Array.isArray(parsed) ? parsed[0] : parsed);
    if (!g0 || (Array.isArray(parsed.goals) && parsed.goals.length === 0)) return null;
    if (typeof g0 === 'object') {
      if (g0.active === false) return null;
      const id = g0.target_track_id ?? g0.track_id ?? g0.id ?? g0.hazard_id;
      const label = g0.action
        ? (g0.reason ? `${g0.action} — ${g0.reason}` : g0.action)
        : (g0.goal ?? g0.target ?? g0.label ?? g0.reason ?? JSON.stringify(g0));
      return id != null ? `Active Perception [${id}]: ${label}` : `Active Perception: ${label}`;
    }
    return `Active Perception: ${String(g0)}`;
  }
  const txt = String(parsed).trim();
  if (!txt || txt.toLowerCase() === 'idle' || txt.toLowerCase() === 'none') return null;
  return `Active Perception: ${txt}`;
}

function showFallback(msg = 'Waiting for ROS Vision HUD... (no frames yet: check that ./pawn.sh printed "vision ON")') {
  imgEl.classList.add('hidden');
  fallbackEl.textContent = msg;
  fallbackEl.classList.remove('hidden');
}

function showHudImage() {
  fallbackEl.classList.add('hidden');
  imgEl.classList.remove('hidden');
}

function renderMeta() {
  const id = selId();
  const st = (id && store.rosState?.[id]) || {};
  const risk = formatRisk(st.risk_report);
  riskBadgeEl.className = `ros-pill ${risk.cls}`;
  riskBadgeEl.textContent = risk.text;

  const hazards = Array.isArray(st.hazards) ? st.hazards : [];
  hazardCountEl.className = `ros-pill ${hazards.length ? 'warn' : ''}`;
  hazardCountEl.textContent = `Hazards: ${hazards.length}`;

  const banner = formatActivePerception(st.active_perception);
  if (banner) {
    activeBannerEl.textContent = banner;
    activeBannerEl.classList.remove('hidden');
  } else {
    activeBannerEl.classList.add('hidden');
  }

  const seq = id && latestSeq[id] ? `HUD #${latestSeq[id]}` : 'no HUD';
  const upd = st.updated_at ? ` · ${hhmmss(st.updated_at)}` : '';
  metaEl.textContent = `${seq}${upd}`;
}

function loadHud(id, seq) {
  if (!id) {
    showFallback();
    return;
  }
  if (loading) {
    pending = { id, seq };
    return;
  }
  loading = true;
  pending = null;
  const token = seq ?? Date.now();
  imgEl.src = `/api/drones/${encodeURIComponent(id)}/vision/hud.jpg?seq=${encodeURIComponent(token)}`;
}

imgEl.addEventListener('load', () => {
  loading = false;
  const cur = selId();
  if (cur && imgEl.src.includes(`/drones/${encodeURIComponent(cur)}/`)) {
    loadedForDrone = cur;
    showHudImage();
  }
  if (pending && pending.id === cur) {
    const next = pending;
    pending = null;
    loadHud(next.id, next.seq);
  } else {
    pending = null;
  }
});

imgEl.addEventListener('error', () => {
  loading = false;
  const cur = selId();
  if (loadedForDrone !== cur) showFallback('Waiting for ROS Vision HUD... (no frames yet: check that ./pawn.sh printed "vision ON")');
  if (pending && pending.id === cur) {
    const next = pending;
    pending = null;
    if (next.seq !== latestSeq[cur] || loadedForDrone !== cur) {
      loadHud(next.id, next.seq);
    }
  } else {
    pending = null;
  }
});

function refreshForSelection() {
  const id = selId();
  loadedForDrone = null;
  pending = null;
  showFallback('Waiting for ROS Vision HUD... (no frames yet: check that ./pawn.sh printed "vision ON")');
  renderMeta();
  if (id) loadHud(id, latestSeq[id] ?? Date.now());
}

on('hello', (d) => {
  if (d?.ros_state) {
    store.rosState ||= {};
    Object.assign(store.rosState, d.ros_state);
  }
  refreshForSelection();
});

on('select', () => refreshForSelection());

on('tab', (t) => {
  if (t === 'vision') {
    renderMeta();
    const id = selId();
    if (id) loadHud(id, latestSeq[id] ?? Date.now());
  }
});

on('vision_hud', (d) => {
  if (!d?.drone) return;
  latestSeq[d.drone] = d.seq;
  if (d.drone === selId()) {
    renderMeta();
    loadHud(d.drone, d.seq);
  }
});

on('ros_state', (d) => {
  if (!d?.drone) return;
  store.rosState ||= {};
  store.rosState[d.drone] = d;
  if (d.drone === selId()) renderMeta();
});
