// Resizable multi-panel layout controller (left, right, and center video <-> tabs splitters).
// Persists panel sizes in localStorage; supports pointer drag, keyboard arrows, and double-click reset.
import { $ } from './core.js';

const STORAGE_KEY = 'pawn.layout';
const DEFAULT_LEFT = 260;
const DEFAULT_RIGHT = 310;
const DEFAULT_VIDEO_RATIO = 0.44;

const MIN_LEFT = 190;
const MAX_LEFT = 440;
const MIN_RIGHT = 220;
const MAX_RIGHT = 520;
const MIN_CENTER = 320;
const MIN_VIDEO = 90;
const MIN_BOTTOM = 150;
const SPLIT_SIZE = 8;

const layoutEl = $('#mainLayout');
const centerCol = $('#centerCol');
const centerTop = $('#centerTop');
const splitLeft = $('#splitLeft');
const splitRight = $('#splitRight');
const splitCenter = $('#splitCenter');

function loadState() {
  try {
    const raw = localStorage.getItem(STORAGE_KEY);
    if (!raw) return { left: DEFAULT_LEFT, right: DEFAULT_RIGHT, videoH: null };
    const parsed = JSON.parse(raw);
    return {
      left: Number.isFinite(Number(parsed.left)) ? Number(parsed.left) : DEFAULT_LEFT,
      right: Number.isFinite(Number(parsed.right)) ? Number(parsed.right) : DEFAULT_RIGHT,
      videoH: parsed.videoH != null && Number.isFinite(Number(parsed.videoH)) ? Number(parsed.videoH) : null,
    };
  } catch {
    return { left: DEFAULT_LEFT, right: DEFAULT_RIGHT, videoH: null };
  }
}

const state = loadState();

function saveState() {
  try {
    localStorage.setItem(STORAGE_KEY, JSON.stringify(state));
  } catch {}
}

function clamp(v, lo, hi) {
  return Math.max(lo, Math.min(hi, v));
}

function apply() {
  if (!layoutEl) return;

  const totalW = layoutEl.clientWidth || window.innerWidth;
  let left = clamp(state.left, MIN_LEFT, MAX_LEFT);
  let right = clamp(state.right, MIN_RIGHT, MAX_RIGHT);
  const availW = totalW - 16 - SPLIT_SIZE * 2 - MIN_CENTER;
  if (availW > 0 && left + right > availW) {
    const overflow = left + right - availW;
    const shrinkR = Math.min(overflow, Math.max(0, right - MIN_RIGHT));
    right -= shrinkR;
    const shrinkL = Math.min(overflow - shrinkR, Math.max(0, left - MIN_LEFT));
    left -= shrinkL;
  }
  layoutEl.style.setProperty('--col-left', `${Math.round(left)}px`);
  layoutEl.style.setProperty('--col-right', `${Math.round(right)}px`);

  if (centerCol && centerTop) {
    const colH = centerCol.clientHeight;
    if (colH > MIN_VIDEO + MIN_BOTTOM + SPLIT_SIZE) {
      const targetH = state.videoH != null ? state.videoH : Math.round(colH * DEFAULT_VIDEO_RATIO);
      const maxVideo = Math.max(MIN_VIDEO, colH - MIN_BOTTOM - SPLIT_SIZE - 2);
      const clampedH = Math.round(clamp(targetH, MIN_VIDEO, maxVideo));
      centerTop.style.flex = `0 0 ${clampedH}px`;
    }
  }
}

function bindSplitter(el, axis, { onStart, onMove, onStep, onReset }) {
  if (!el) return;
  let drag = null;

  el.addEventListener('pointerdown', (ev) => {
    if (ev.button !== 0) return;
    ev.preventDefault();
    drag = {
      id: ev.pointerId,
      startX: ev.clientX,
      startY: ev.clientY,
      origin: onStart(),
    };
    el.setPointerCapture?.(ev.pointerId);
    el.classList.add('dragging');
    document.body.classList.add(axis === 'x' ? 'resizing-col' : 'resizing-row');
  });

  el.addEventListener('pointermove', (ev) => {
    if (!drag || ev.pointerId !== drag.id) return;
    onMove(ev.clientX - drag.startX, ev.clientY - drag.startY, drag.origin);
    apply();
  });

  const endDrag = (ev) => {
    if (!drag || ev.pointerId !== drag.id) return;
    try { el.releasePointerCapture?.(ev.pointerId); } catch {}
    drag = null;
    el.classList.remove('dragging');
    document.body.classList.remove('resizing-col', 'resizing-row');
    saveState();
  };

  el.addEventListener('pointerup', endDrag);
  el.addEventListener('pointercancel', endDrag);

  el.addEventListener('dblclick', () => {
    onReset();
    apply();
    saveState();
  });

  el.addEventListener('keydown', (ev) => {
    const step = 16;
    let handled = true;
    if (axis === 'x' && ev.key === 'ArrowLeft') onStep(-step);
    else if (axis === 'x' && ev.key === 'ArrowRight') onStep(step);
    else if (axis === 'y' && ev.key === 'ArrowUp') onStep(-step);
    else if (axis === 'y' && ev.key === 'ArrowDown') onStep(step);
    else if (ev.key === 'Enter' || ev.key === '0') onReset();
    else handled = false;
    if (handled) {
      ev.preventDefault();
      apply();
      saveState();
    }
  });
}

bindSplitter(splitLeft, 'x', {
  onStart: () => state.left,
  onMove: (dx, _dy, origin) => { state.left = clamp(origin + dx, MIN_LEFT, MAX_LEFT); },
  onStep: (delta) => { state.left = clamp(state.left + delta, MIN_LEFT, MAX_LEFT); },
  onReset: () => { state.left = DEFAULT_LEFT; },
});

bindSplitter(splitRight, 'x', {
  onStart: () => state.right,
  onMove: (dx, _dy, origin) => { state.right = clamp(origin - dx, MIN_RIGHT, MAX_RIGHT); },
  onStep: (delta) => { state.right = clamp(state.right - delta, MIN_RIGHT, MAX_RIGHT); },
  onReset: () => { state.right = DEFAULT_RIGHT; },
});

bindSplitter(splitCenter, 'y', {
  onStart: () => (centerTop ? centerTop.getBoundingClientRect().height : 300),
  onMove: (_dx, dy, origin) => {
    const colH = centerCol ? centerCol.clientHeight : 700;
    const maxVideo = Math.max(MIN_VIDEO, colH - MIN_BOTTOM - SPLIT_SIZE - 2);
    state.videoH = clamp(origin + dy, MIN_VIDEO, maxVideo);
  },
  onStep: (delta) => {
    const cur = state.videoH != null ? state.videoH : (centerTop ? centerTop.getBoundingClientRect().height : 300);
    const colH = centerCol ? centerCol.clientHeight : 700;
    const maxVideo = Math.max(MIN_VIDEO, colH - MIN_BOTTOM - SPLIT_SIZE - 2);
    state.videoH = clamp(cur + delta, MIN_VIDEO, maxVideo);
  },
  onReset: () => { state.videoH = null; },
});

apply();
requestAnimationFrame(apply);
window.addEventListener('resize', apply);
