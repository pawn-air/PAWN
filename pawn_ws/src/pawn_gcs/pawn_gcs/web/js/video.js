// Live FPV video (JPEG over WebSocket) with Raw <-> Vision HUD viewport toggle.
import { $, on, selId } from './core.js';

const vcv = $('#video'), hudImg = $('#videoHud'), msg = $('#videoMsg'), modeBtn = $('#btnVideoMode');
const vctx = vcv.getContext('2d');
const RAW_MSG = 'No video — connect to a Tello';
const HUD_MSG = 'Waiting for ROS Vision HUD... (no frames yet: check that ./pawn.sh printed "vision ON")';

let vws = null, vid = null, lastFrameT = 0, frames = [], latency = null;
let mode = 'raw'; // 'raw' | 'hud'
const latestHudSeq = {};
let hudLoading = false, hudPending = null, hudLoadedFor = null;

export const videoStats = () => ({ fps: frames.length, latency });

function applyMode() {
  const isHud = mode === 'hud';
  if (modeBtn) {
    modeBtn.textContent = isHud ? 'HUD' : 'RAW';
    modeBtn.setAttribute('aria-pressed', String(isHud));
    modeBtn.classList.toggle('active', isHud);
  }
  if (isHud) {
    vcv.classList.add('hidden');
    const cur = selId();
    if (cur && hudLoadedFor === cur) {
      hudImg?.classList.remove('hidden');
      msg.classList.add('hidden');
    } else {
      hudImg?.classList.add('hidden');
      msg.textContent = HUD_MSG;
      msg.classList.remove('hidden');
      if (cur) loadViewportHud(cur, latestHudSeq[cur] ?? Date.now());
    }
  } else {
    hudImg?.classList.add('hidden');
    vcv.classList.remove('hidden');
    msg.textContent = RAW_MSG;
    if (performance.now() - lastFrameT > 2000) msg.classList.remove('hidden');
    else msg.classList.add('hidden');
  }
}

function loadViewportHud(id, seq) {
  if (!hudImg || !id) return;
  if (hudLoading) {
    hudPending = { id, seq };
    return;
  }
  hudLoading = true;
  hudPending = null;
  const token = seq ?? Date.now();
  hudImg.src = `/api/drones/${encodeURIComponent(id)}/vision/hud.jpg?seq=${encodeURIComponent(token)}`;
}

if (hudImg) {
  hudImg.addEventListener('load', () => {
    hudLoading = false;
    const cur = selId();
    if (cur && hudImg.src.includes(`/drones/${encodeURIComponent(cur)}/`)) {
      hudLoadedFor = cur;
      if (mode === 'hud') {
        hudImg.classList.remove('hidden');
        msg.classList.add('hidden');
      }
    }
    if (hudPending && hudPending.id === cur && mode === 'hud') {
      const next = hudPending;
      hudPending = null;
      loadViewportHud(next.id, next.seq);
    } else {
      hudPending = null;
    }
  });
  hudImg.addEventListener('error', () => {
    hudLoading = false;
    const cur = selId();
    if (mode === 'hud' && hudLoadedFor !== cur) {
      hudImg.classList.add('hidden');
      msg.textContent = HUD_MSG;
      msg.classList.remove('hidden');
    }
    if (hudPending && hudPending.id === cur && mode === 'hud') {
      const next = hudPending;
      hudPending = null;
      if (next.seq !== latestHudSeq[cur] || hudLoadedFor !== cur) {
        loadViewportHud(next.id, next.seq);
      }
    } else {
      hudPending = null;
    }
  });
}

if (modeBtn) {
  modeBtn.onclick = () => {
    mode = mode === 'raw' ? 'hud' : 'raw';
    applyMode();
  };
}

function connect(id) {
  if (vws) { vws.onclose = null; vws.close(); }
  vid = id;
  hudLoadedFor = null;
  hudPending = null;
  applyMode();
  if (!id) return;
  const url = (location.protocol === 'https:' ? 'wss://' : 'ws://') + location.host + '/ws/video/' + id;
  vws = new WebSocket(url);
  vws.binaryType = 'arraybuffer';
  vws.onmessage = async (ev) => {
    const buf = ev.data;
    const tMs = new DataView(buf).getFloat64(4, true);
    const bmp = await createImageBitmap(new Blob([buf.slice(12)], { type: 'image/jpeg' }));
    if (vcv.width !== bmp.width || vcv.height !== bmp.height) { vcv.width = bmp.width; vcv.height = bmp.height; }
    vctx.drawImage(bmp, 0, 0);
    bmp.close?.();
    const now = performance.now();
    lastFrameT = now;
    frames.push(now); while (frames.length && now - frames[0] > 1000) frames.shift();
    latency = Date.now() - tMs;
    if (mode === 'raw') msg.classList.add('hidden');
  };
  vws.onclose = () => setTimeout(() => { if (vid === id) connect(id); }, 1000);
}

on('select', connect);
on('vision_hud', (d) => {
  if (!d?.drone) return;
  latestHudSeq[d.drone] = d.seq;
  if (mode === 'hud' && d.drone === selId()) loadViewportHud(d.drone, d.seq);
});
setInterval(() => {
  const now = performance.now();
  while (frames.length && now - frames[0] > 1000) frames.shift();
  if (mode === 'raw' && now - lastFrameT > 2000) {
    msg.textContent = RAW_MSG;
    msg.classList.remove('hidden');
  }
}, 500);

$('#btnFull').onclick = () => {
  const el = $('#videoWrap');
  if (document.fullscreenElement) document.exitFullscreen(); else el.requestFullscreen?.();
};
