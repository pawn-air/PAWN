// Mission tab: a drag & drop list of Tello SDK commands, sent one after another when the pilot presses Run.
// Runs in the browser, so a closed tab sends nothing more. Each step waits for the drone's reply (motion
// commands reply when the motion is done). The list stops at once on any pilot action: stick input, Takeoff,
// Hover, Land, Emergency, a console command, another drone selected, the link lost, the tab hidden, or a
// step the drone refused / did not answer. Stop does not interrupt the step in flight (Tello runs one
// command at a time); Land and Emergency do, they bypass the command queue.
import { $, api, on, h, store, selId, toast } from '../core.js';

const MOVE = { unit: 'cm', min: 20, max: 500, def: 50, step: 10 };
const TURN = { unit: '°', min: 1, max: 360, def: 90, step: 15 };
const OPS = {
  takeoff: { label: 'takeoff' },
  land: { label: 'land' },
  up: { label: 'up', ...MOVE }, down: { label: 'down', ...MOVE },
  forward: { label: 'forward', ...MOVE }, back: { label: 'back', ...MOVE },
  left: { label: 'left', ...MOVE }, right: { label: 'right', ...MOVE },
  cw: { label: 'cw', ...TURN }, ccw: { label: 'ccw', ...TURN },
  flip: { label: 'flip', choices: ['f', 'b', 'l', 'r'], def: 'f' },
  speed: { label: 'speed', unit: 'cm/s', min: 10, max: 100, def: 50, step: 10 },
  wait: { label: 'wait', unit: 's', min: 0.1, max: 60, def: 2, step: 0.5, local: true },
  raw: { label: 'SDK', text: true, def: '' },
};
const STORE_KEY = 'pawn.mission';

let steps = load();            // [{op, arg}]
let results = [];              // per step: {state: 'run'|'ok'|'fail'|'skip', text}
let run = null;                // {drone, cur, abort: reason|null, wake: fn|null, t0}
let status = '';

function load() {
  try { const s = JSON.parse(localStorage.getItem(STORE_KEY)); if (Array.isArray(s)) return s.filter(x => OPS[x?.op]); } catch {}
  return [];
}
const save = () => { try { localStorage.setItem(STORE_KEY, JSON.stringify(steps)); } catch {} };
const newStep = (op) => ({ op, arg: OPS[op].def ?? null });

function toCmd(s) {
  const o = OPS[s.op];
  if (o.local) return null;
  if (o.text) return String(s.arg || '').trim().replace(/\s+/g, ' ');
  return s.arg == null ? s.op : `${s.op} ${s.arg}`;
}
function invalid(s) {
  const o = OPS[s.op];
  if (o.text) {
    const c = toCmd(s), head = c.split(' ')[0].toLowerCase();
    if (!c) return 'empty SDK command';
    if (head === 'rc') return 'rc is not allowed here (it would skip the stick limit) — use the sticks';
    return '';
  }
  if (o.choices) return o.choices.includes(s.arg) ? '' : 'pick a direction';
  if (o.min != null) { const v = Number(s.arg); if (!Number.isFinite(v) || v < o.min || v > o.max) return `${o.min}–${o.max} ${o.unit}`; }
  return '';
}

// -------------------------------------------------------------- abort hooks (emitted by control.js / console.js)
function abort(reason) {
  if (!run || run.abort) return;
  run.abort = reason;
  run.wake?.();
  render();
}
on('pilot-input', () => abort('stick input'));
on('pilot-override', (what) => abort(what));
on('select', (id) => { if (run && id !== run.drone) abort('another drone selected'); });
on('link', (d) => { if (run && d.drone === run.drone && !d.connected) abort('link lost'); });
document.addEventListener('visibilitychange', () => { if (document.hidden) abort('GCS tab hidden'); });

// -------------------------------------------------------------- run
const sleep = (s) => new Promise((res) => { const t = setTimeout(res, s * 1000); run.wake = () => { clearTimeout(t); res(); }; });

async function start() {
  if (run) return;
  const drone = selId();
  if (!drone) return toast('No drone selected', 'warn');
  if (!store.drones[drone]?.connected) return toast('Not connected', 'warn');
  if (!steps.length) return toast('The list is empty — drag commands into it', 'warn');
  const bad = steps.findIndex(invalid);
  if (bad >= 0) return toast(`Step ${bad + 1}: ${invalid(steps[bad])}`, 'warn');

  run = { drone, cur: -1, abort: null, wake: null, t0: performance.now() };
  results = steps.map(() => ({ state: 'skip', text: '' }));
  for (let i = 0; i < steps.length && !run.abort; i++) {
    run.cur = i;
    results[i] = { state: 'run', text: '…' };
    render();
    const s = steps[i], cmd = toCmd(s);
    if (cmd === null) {                        // wait: the GCS keeps the drone hovering (rc 0 keepalive)
      await sleep(Number(s.arg));
      results[i] = run.abort ? { state: 'fail', text: `cut short: ${run.abort}` } : { state: 'ok', text: `${s.arg} s` };
      continue;
    }
    let r;
    try { r = await api(`/drones/${encodeURIComponent(drone)}/command`, { text: cmd, source: 'mission' }); }
    catch (e) { r = { ok: false, resp: e.message }; }
    const ms = r.dt != null ? ` · ${Math.round(r.dt * 1000)} ms` : '';
    results[i] = { state: r.ok ? 'ok' : 'fail', text: `${r.resp ?? 'no reply (timeout)'}${ms}` };
    if (!r.ok && !run.abort) run.abort = `step ${i + 1} (${cmd}) → ${r.resp ?? 'no reply'}`;
  }
  const secs = ((performance.now() - run.t0) / 1000).toFixed(1);
  status = run.abort ? `Stopped: ${run.abort}` : `Done · ${steps.length} steps · ${secs} s`;
  toast(status, run.abort ? 'warn' : 'success', run.abort ? 6000 : 3500);
  run = null;
  render();
}

// -------------------------------------------------------------- drag & drop
// payload: "new:<op>" from the palette, "move:<index>" from the list. A list item dropped on the palette is deleted.
let dropAt = -1;
function indexFromY(list, y) {
  const rows = [...list.querySelectorAll('.ms-step')];
  const i = rows.findIndex((r) => { const b = r.getBoundingClientRect(); return y < b.top + b.height / 2; });
  return i < 0 ? rows.length : i;
}
function showDrop(list, i) {
  if (i === dropAt) return;
  dropAt = i;
  list.querySelectorAll('.ms-step').forEach((r, k) => {
    r.classList.toggle('drop-before', k === i);
    r.classList.toggle('drop-after', i === steps.length && k === steps.length - 1);
  });
  list.classList.toggle('drop-empty', i >= 0 && !steps.length);
}
function drop(payload, i) {
  const [kind, v] = payload.split(':');
  if (kind === 'new' && OPS[v]) steps.splice(i, 0, newStep(v));
  else if (kind === 'move') {
    const from = Number(v);
    if (!(from >= 0 && from < steps.length)) return;
    const [s] = steps.splice(from, 1);
    steps.splice(from < i ? i - 1 : i, 0, s);
  }
  results = []; status = '';
  save(); render();
}

// -------------------------------------------------------------- render
const pane = $('#pane-mission');
const palette = h('div', { class: 'ms-palette' });
const list = h('div', { class: 'ms-list' });
const btnRun = h('button', { class: 'btn ok xs', onclick: start, title: 'Send the list to the selected drone, one step after another' }, '▶ Run');
const btnStop = h('button', { class: 'btn warn xs', onclick: () => abort('Stop pressed'), title: 'No further step is sent. The step in flight still finishes — use Land / Emergency to cut it.' }, '■ Stop');
const btnClear = h('button', { class: 'btn ghost xs', onclick: () => { steps = []; results = []; status = ''; save(); render(); } }, 'Clear');
const statusEl = h('span', { class: 'small mono grow ms-status' });

pane.replaceChildren(
  h('div', { class: 'row gap ms-bar' }, btnRun, btnStop, btnClear, statusEl),
  h('div', { class: 'ms-grid' },
    h('div', {}, h('div', { class: 'sub' }, 'Commands — drag into the list (or click)'), palette),
    h('div', {}, h('div', { class: 'sub' }, 'Sequence'), list)),
  h('div', { class: 'small muted ms-note' },
    'Run sends the steps one after another; each waits for the drone\'s reply. Stick input, Takeoff, Hover, Land, Emergency, a console command, ',
    'switching drone, a lost link or a refused step stops the list. Stop lets the running step finish — Land and Emergency act at once.'));

palette.replaceChildren(...Object.entries(OPS).map(([op, o]) => h('div', {
  class: 'ms-op', draggable: 'true', title: o.local ? 'Wait on the GCS; the drone hovers' : o.text ? 'Any Tello SDK command' : `${op}${o.unit ? ` x (${o.min}–${o.max} ${o.unit})` : ''}`,
  ondragstart: (e) => { e.dataTransfer.setData('text/plain', `new:${op}`); e.dataTransfer.effectAllowed = 'copy'; },
  onclick: () => { if (run) return; steps.push(newStep(op)); results = []; status = ''; save(); render(); },
}, o.label)));

palette.addEventListener('dragover', (e) => { if (!run) e.preventDefault(); });
palette.addEventListener('drop', (e) => {
  e.preventDefault();
  const [kind, v] = e.dataTransfer.getData('text/plain').split(':');
  if (kind === 'move' && !run) { steps.splice(Number(v), 1); results = []; save(); render(); }
});
list.addEventListener('dragover', (e) => { if (run) return; e.preventDefault(); showDrop(list, indexFromY(list, e.clientY)); });
list.addEventListener('dragleave', (e) => { if (!list.contains(e.relatedTarget)) showDrop(list, -1); });
list.addEventListener('drop', (e) => {
  e.preventDefault();
  const i = indexFromY(list, e.clientY);
  showDrop(list, -1);
  if (!run) drop(e.dataTransfer.getData('text/plain'), i);
});

function argInput(s, i) {
  const o = OPS[s.op], dis = !!run;
  const set = (v) => { s.arg = v; save(); row(i)?.classList.toggle('bad', !!invalid(s)); };
  if (o.text) return h('input', { class: 'mono grow', value: s.arg || '', placeholder: 'e.g. go 50 0 30 40', disabled: dis, oninput: (e) => set(e.target.value) });
  if (o.choices) return h('select', { disabled: dis, onchange: (e) => set(e.target.value) }, ...o.choices.map(c => h('option', { value: c, selected: c === s.arg }, c)));
  if (o.min != null) return h('span', { class: 'row gap' },
    h('input', { type: 'number', class: 'ms-num', min: o.min, max: o.max, step: o.step, value: s.arg, disabled: dis, oninput: (e) => set(e.target.value === '' ? null : Number(e.target.value)) }),
    h('span', { class: 'muted small' }, o.unit));
  return null;
}
const row = (i) => list.querySelectorAll('.ms-step')[i];

function render() {
  const running = !!run;
  btnRun.disabled = running; btnStop.disabled = !running; btnClear.disabled = running;
  palette.classList.toggle('locked', running);
  statusEl.textContent = running
    ? (run.abort ? `Stopping (${run.abort}) — waiting for step ${run.cur + 1} to answer …` : `Running step ${run.cur + 1}/${steps.length} on ${run.drone}`)
    : status || `${steps.length} step${steps.length === 1 ? '' : 's'}`;
  statusEl.classList.toggle('warn-t', !!(run?.abort || status.startsWith('Stopped')));
  dropAt = -1;
  if (!steps.length) { list.replaceChildren(h('div', { class: 'ms-empty muted small' }, 'Drag commands here')); return; }
  list.replaceChildren(...steps.map((s, i) => {
    const res = results[i];
    const handle = h('span', { class: 'ms-handle', draggable: running ? 'false' : 'true', title: 'Drag to reorder · drop on the palette to delete' }, '⋮⋮');
    const el = h('div', { class: `ms-step${invalid(s) ? ' bad' : ''}${res ? ` ${res.state}` : ''}` },
      handle,
      h('span', { class: 'ms-idx mono muted' }, i + 1),
      h('span', { class: 'ms-name mono' }, OPS[s.op].label),
      argInput(s, i),
      h('span', { class: 'ms-res small mono grow', title: res?.text || '' }, res && res.state !== 'skip' ? res.text : ''),
      h('button', { class: 'btn ghost xs', disabled: running, title: 'Remove', onclick: () => { steps.splice(i, 1); results = []; status = ''; save(); render(); } }, '×'));
    handle.addEventListener('dragstart', (e) => {
      e.dataTransfer.setData('text/plain', `move:${i}`); e.dataTransfer.effectAllowed = 'move';
      e.dataTransfer.setDragImage(el, 12, 12); el.classList.add('dragging');
    });
    handle.addEventListener('dragend', () => el.classList.remove('dragging'));
    return el;
  }));
}
render();
