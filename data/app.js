// Rotato web UI. Talks to the device over a WebSocket at /ws (protocol documented in src/web.h).
'use strict';

const $ = (id) => document.getElementById(id);

let ws = null;
let lastManualInput = 0;   // ms timestamp of the last local slider movement
let pendingManual = null;  // slider value waiting to be sent (throttled)
let currentCycles = null;  // configured cycle count, from the last settings message
const SETTINGS_FIELDS = ['spin_delay', 'spin_duration', 'spin_speed', 'cycles'];

// ------------------------------------------------------------ connection

function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onopen = () => setLink(true);
  ws.onclose = () => {
    setLink(false);
    setTimeout(connect, 2000);
  };
  ws.onerror = () => ws.close();
  ws.onmessage = (ev) => {
    let msg;
    try { msg = JSON.parse(ev.data); } catch { return; }
    if (msg.type === 'status') renderStatus(msg);
    else if (msg.type === 'settings') renderSettings(msg);
  };
}

function send(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
}

function setLink(up) {
  $('link').textContent = up ? 'online' : 'offline';
  $('link').className = 'pill' + (up ? '' : ' pill-bad');
}

// Keep-alive for the manual-mode watchdog.
setInterval(() => send({ type: 'ping' }), 1000);

// Throttle slider messages to ~10/s, always delivering the final value.
setInterval(() => {
  if (pendingManual !== null) {
    send({ type: 'manual_speed', value: pendingManual });
    pendingManual = null;
  }
}, 100);

// ------------------------------------------------------------ rendering

function fmtDuration(totalSeconds) {
  const s = Math.max(0, Math.floor(totalSeconds));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const sec = s % 60;
  if (h > 0) return `${h}h ${String(m).padStart(2, '0')}m`;
  if (m > 0) return `${m}m ${String(sec).padStart(2, '0')}s`;
  return `${sec}s`;
}

function renderStatus(st) {
  const auto = st.mode === 'auto';
  $('mode').textContent = st.mode;
  $('phase').textContent = auto ? st.phase : '–';
  $('remaining').textContent = auto && st.phase !== 'done' ? fmtDuration(st.remaining_s) : '–';
  $('cycles').textContent = st.cycles_done + ' / ' + (currentCycles === 0 ? '∞' : currentCycles ?? '?');
  $('target').textContent = st.target;
  $('output').textContent = st.output;
  $('wifi').textContent = st.wifi + (st.rssi ? ` (${st.rssi} dBm)` : '');
  $('uptime').textContent = fmtDuration(st.uptime_s);

  $('mode-auto').classList.toggle('active', auto);
  $('mode-manual').classList.toggle('active', !auto);
  $('manual-card').classList.toggle('disabled', auto);
  $('auto-card').classList.toggle('disabled', !auto);
  $('manual').disabled = auto;

  // Don't fight the user while they're dragging the slider.
  if (Date.now() - lastManualInput > 1500) {
    $('manual').value = st.manual_slider;
    $('manual-value').textContent = st.manual_slider;
  }

  $('boards').innerHTML = st.boards.map((b) => `
    <div class="board ${b.connected ? 'ok' : 'bad'}">
      <div class="name">${b.name} · ${b.connected ? 'connected' : 'no link'}</div>
      <div>${b.voltage.toFixed(1)} V · ${b.temp.toFixed(1)} °C</div>
      <div>speed L ${b.speed_l} / R ${b.speed_r}</div>
    </div>`).join('');
}

function renderSettings(s) {
  currentCycles = s.cycles;
  $('manual').max = s.manual_slider_max;
  $('spin_speed').max = s.max_speed;
  for (const f of SETTINGS_FIELDS) {
    const el = $(f);
    if (document.activeElement === el) continue;
    el.value = s[f];
    el.classList.remove('dirty');
  }
  updateHumanDurations();
}

function updateHumanDurations() {
  document.querySelectorAll('.human').forEach((span) => {
    const v = Number($(span.dataset.for).value);
    span.textContent = Number.isFinite(v) && v >= 60 ? '= ' + fmtDuration(v) : '';
  });
}

// ------------------------------------------------------------ controls

$('stop').addEventListener('click', () => {
  send({ type: 'stop' });
  $('manual').value = 0;
  $('manual-value').textContent = 0;
  pendingManual = null;
});

document.querySelectorAll('.segmented button').forEach((btn) =>
  btn.addEventListener('click', () => send({ type: 'mode', mode: btn.dataset.mode })));

$('manual').addEventListener('input', (e) => {
  lastManualInput = Date.now();
  pendingManual = Number(e.target.value);
  $('manual-value').textContent = e.target.value;
});

for (const f of SETTINGS_FIELDS) {
  $(f).addEventListener('input', (e) => {
    e.target.classList.add('dirty');
    updateHumanDurations();
  });
}

$('settings').addEventListener('submit', (e) => {
  e.preventDefault();
  const msg = { type: 'settings' };
  for (const f of SETTINGS_FIELDS) msg[f] = Math.round(Number($(f).value));
  send(msg);
  document.activeElement.blur();
});

$('start-now').addEventListener('click', () => send({ type: 'start_now' }));
$('restart').addEventListener('click', () => {
  if (confirm('Restart the program? The platform stops and waits for the delay again.')) {
    send({ type: 'restart' });
  }
});

connect();
