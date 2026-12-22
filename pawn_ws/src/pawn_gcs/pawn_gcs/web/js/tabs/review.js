// Flight review: recorded sessions - files to download, video, snapshots, and the logged commands / drone messages / events.
import { $, api, on, h, fmt, hhmmss, toast } from '../core.js';

let cur = null;
const running = (s) => Object.values(s.jobs || {}).some(j => j.state === 'running');

async function load() {
  const sessions = await api('/recordings');
  $('#sessions').replaceChildren(...(sessions.length ? sessions.map(s => h('button', {
    class: `sess${cur?.id === s.id ? ' active' : ''}`, onclick: () => open(s),
  }, h('b', {}, s.id), `${s.open ? 'recording…' : fmt(s.meta.duration_s, 0) + ' s'} · ${s.files.includes('video.mp4') ? '🎞 ' : ''}${s.snapshots.length ? '📷' + s.snapshots.length + ' ' : ''}· ${(s.size / 1e6).toFixed(1)} MB${running(s) ? ' · processing…' : ''}`))
    : [h('div', { class: 'small muted' }, 'No sessions yet. A log runs while a drone is connected.')]));
}

function evText(e) {
  if (e.type === 'command') return `> ${e.cmd}  <  ${e.resp ?? 'no reply (timeout)'}  ${Math.round((e.dt || 0) * 1000)} ms`;
  if (e.type === 'tello') return `drone: ${e.msg}`;
  return e.msg ?? JSON.stringify(e);
}

async function open(s) {
  cur = s; load();
  const base = `/api/recordings/${encodeURIComponent(s.id)}/`;
  const body = $('#reviewBody'); body.classList.remove('muted');
  let events = [];
  try { events = (await (await fetch(base + 'events.jsonl')).text()).trim().split('\n').filter(Boolean).map(l => JSON.parse(l)); } catch {}
  const t0 = s.meta.start || events[0]?.t || 0;
  const title = h('b', {}, s.id);
  const hasVideo = s.files.includes('video.mp4'), busy = running(s);
  body.replaceChildren(...[
    h('div', { class: 'row gap wrap small', style: { marginBottom: '6px' } },
      title, h('span', { class: 'muted' }, `start ${s.meta.start ? hhmmss(s.meta.start) : '?'} · ${s.open ? 'recording…' : s.meta.duration_s + ' s'} · sdk ${s.meta.info?.sdk ?? '?'} · sn ${s.meta.info?.sn ?? '?'}`),
      h('span', { class: 'grow' }),
      ...s.files.map(f => h('a', { class: 'btn xs ghost', href: base + f, download: f }, '⇩ ' + f)),
      h('button', { class: 'btn xs ghost', disabled: s.open || busy, title: s.open ? 'Still recording — stop the log first' : busy ? 'Cloud / vision still running' : 'Rename the session folder',
        onclick: (e) => startRename(s, title, e.currentTarget) }, 'rename'),
      h('button', { class: 'btn xs ghost', onclick: async () => { if (confirm(`Delete ${s.id}?`)) { await api('/recordings/' + encodeURIComponent(s.id), undefined, 'DELETE'); cur = null; body.replaceChildren(); load(); } } }, 'delete')),
    processRow(s, hasVideo),
    jobsLine(s),
    s.files.includes('video.mp4') ? h('video', { class: 'rev-video', src: base + 'video.mp4', controls: true, muted: true, preload: 'metadata' }) : null,
    s.snapshots.length ? h('div', { class: 'snaps' }, ...s.snapshots.map(f => h('a', { href: base + 'snapshots/' + f, target: '_blank' }, h('img', { src: base + 'snapshots/' + f, loading: 'lazy', title: f })))) : null,
    h('div', { class: 'sub' }, `Log (${events.length} entries)`),
    h('div', { class: 'events rev-events' }, ...events.map(e => h('div', { class: `ev ${e.type === 'command' ? (e.ok ? 'cmd' : 'cmd bad') : e.type === 'tello' ? 'tello' : e.level || ''}` },
      h('span', { class: 't' }, `+${fmt(e.t - t0, 1)}s`), evText(e))))].filter(Boolean));
}

// Cloud / Vision: the GCS starts `pawn.sh --no-build cloud <session> [flight]` and `pawn.sh --no-build vision <session>`
// as processes of their own (their windows open on this computer); output in <job>.log of the session.
// The flight picker lists the session's flights as pawn.sh sees them; "auto" = the last flight the video covers.
const flightsCache = {};      // session id -> [{n, start, end, frames, video}] (a closed session's flights don't change)
const flightChoice = {};      // session id -> 'auto' | n
function processRow(s, hasVideo) {
  const off = s.open || !hasVideo;
  const why = s.open ? 'Still recording — stop the log first' : 'No video.mp4 in this session';
  const pick = h('select', { class: 'xs', disabled: off, title: 'Flight for the point cloud',
    onchange: (e) => { flightChoice[s.id] = e.target.value; } }, h('option', { value: 'auto' }, 'flight: auto'));
  const fill = (fl) => {
    const withVideo = fl.filter(f => f.video).map(f => f.n);
    pick.firstChild.textContent = withVideo.length ? `flight: auto (${withVideo.at(-1)})` : 'flight: auto (hand-carried, no flight with video)';
    pick.append(...fl.map(f => h('option', { value: f.n, disabled: !f.video, selected: String(flightChoice[s.id]) === String(f.n) },
      `flight ${f.n} · ${fmt(f.end - f.start, 0)} s · ${f.video ? f.frames + ' frames' : 'no video'}`)));
  };
  if (!off) {
    if (flightsCache[s.id]) fill(flightsCache[s.id]);
    else api(`/recordings/${encodeURIComponent(s.id)}/flights`).then(fl => { flightsCache[s.id] = fl; fill(fl); })
      .catch(e => { pick.firstChild.textContent = 'flight: auto'; pick.title = e.message; });
  }
  const btn = (label, what, title) => h('button', { class: 'btn xs', disabled: off, title: off ? why : title,
    onclick: (e) => startProcessing(s, e.currentTarget, what) }, label);
  return h('div', { class: 'row gap wrap small', style: { marginBottom: '6px' } },
    h('span', { class: 'muted' }, 'Offline:'), pick,
    btn('☁ Cloud + Vision', ['cloud', 'vision'], 'Both below at once'),
    btn('☁ Cloud', ['cloud'], 'pawn.sh cloud: dense point cloud of the chosen flight, opened in Rerun'),
    btn('▶ Vision', ['vision'], 'pawn.sh vision: the whole video through the vision modules, shown in a window (q stops), saved as vision.mp4'));
}

async function startProcessing(s, btn, what) {
  btn.disabled = true;
  const choice = flightChoice[s.id] ?? 'auto';
  try {
    const r = await api(`/recordings/${encodeURIComponent(s.id)}/process`, { what, flight: choice === 'auto' ? null : Number(choice) });
    const notes = Object.entries(r.jobs).map(([k, j]) => `${k}: ${j.note || j.state}`).join(' · ');
    toast(notes, 'info', 5000);
  } catch (e) { toast(e.message, 'error', 6000); }
  btn.disabled = false;
}

const JOB_LABEL = { running: 'running…', ok: 'done', failed: 'failed' };
function jobsLine(s) {
  const js = Object.entries(s.jobs || {});
  if (!js.length) return null;
  const base = `/api/recordings/${encodeURIComponent(s.id)}/`;
  return h('div', { class: 'row gap wrap small mono', style: { marginBottom: '6px' } },
    ...js.map(([k, j]) => h('span', { class: j.state === 'failed' ? 'danger-t' : j.state === 'running' ? 'warn-t' : 'muted' },
      `${k}: ${JOB_LABEL[j.state] || j.state}${j.code ? ` (exit ${j.code})` : ''} since ${hhmmss(j.start)}${j.end ? `–${hhmmss(j.end)}` : ''} `,
      h('a', { href: base + j.log, target: '_blank' }, j.log))));
}

// a job started or ended: refresh the list, and the open session (new files: vision.mp4, the logs)
on('jobs', async (d) => {
  if (!$('#pane-review').classList.contains('active')) return;
  if (cur?.id !== d.session) return load();
  const fresh = (await api('/recordings')).find(x => x.id === d.session);
  if (fresh) open(fresh);
});

// Rename = the session folder in recordings/ is renamed on disk (the files inside keep their names).
function startRename(s, title, btn) {
  const input = h('input', { class: 'mono', value: s.id, size: Math.max(20, s.id.length + 4), maxlength: 120, 'aria-label': 'New session name' });
  let busy = false, closed = false;
  // removing the input fires its blur, which calls done() again: only the first call counts
  const done = () => { if (closed) return; closed = true; input.replaceWith(title); btn.disabled = false; };
  const save = async () => {
    const name = input.value.trim();
    if (busy) return;
    if (!name || name === s.id) return done();
    busy = true;
    try {
      const r = await api(`/recordings/${encodeURIComponent(s.id)}/rename`, { name });
      toast(`Renamed to ${r.id}`, 'success');
      const fresh = (await api('/recordings')).find(x => x.id === r.id);
      if (fresh) open(fresh); else { cur = null; load(); }
    } catch (e) { toast(e.message, 'error', 6000); busy = false; input.focus(); input.select(); }
  };
  input.addEventListener('keydown', (e) => {
    if (e.key === 'Enter') { e.preventDefault(); save(); }
    else if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); done(); }
  });
  input.addEventListener('blur', () => { if (!busy) done(); });
  btn.disabled = true;
  title.replaceWith(input);
  input.focus(); input.select();
}

on('tab', (t) => { if (t === 'review') load().catch(e => toast(e.message, 'error')); });
on('recording', () => { if ($('#pane-review').classList.contains('active')) load(); });
