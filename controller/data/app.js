// Rotato web UI. Talks to the device over a WebSocket at /ws (protocol in src/web.h).
'use strict';

const $ = (id) => document.getElementById(id);

let ws = null;
let settings = null;      // last "settings" message
let status = null;        // last "status" message
let last = null;          // last telemetry sample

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
    if (msg.type === 't') onTelemetry(msg);
    else if (msg.type === 'status') renderStatus(msg);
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

// Keep-alive for the watchdog of speed and torque mode.
setInterval(() => send({ type: 'ping' }), 1000);

// Send at most every `ms`, always delivering the last value.
function throttled(ms, fn) {
  let pending = null;
  let timer = null;
  return (value) => {
    pending = value;
    if (timer) return;
    fn(pending);
    pending = null;
    timer = setInterval(() => {
      if (pending === null) { clearInterval(timer); timer = null; return; }
      fn(pending);
      pending = null;
    }, ms);
  };
}

// ------------------------------------------------------------ helpers

const fmt = (v, d = 1) => (v === null || v === undefined || Number.isNaN(v) ? '–' : Number(v).toFixed(d));

function fmtDuration(totalSeconds) {
  const s = Math.max(0, Math.floor(totalSeconds));
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  const sec = s % 60;
  if (h > 0) return `${h}h ${String(m).padStart(2, '0')}m`;
  if (m > 0) return `${m}m ${String(sec).padStart(2, '0')}s`;
  return `${sec}s`;
}

// Is the user interacting with this element right now? Then don't overwrite it.
const recentlyTouched = new WeakMap();
function touch(el) { recentlyTouched.set(el, Date.now()); }
function busy(el) {
  return document.activeElement === el || Date.now() - (recentlyTouched.get(el) || 0) < 1500;
}

// ------------------------------------------------------------ dial

(function buildDial() {
  const g = $('dial-ticks');
  for (let a = 0; a < 360; a += 15) {
    const major = a % 90 === 0;
    const rad = (a * Math.PI) / 180;
    const r1 = major ? 80 : 88;
    const line = document.createElementNS('http://www.w3.org/2000/svg', 'line');
    line.setAttribute('x1', Math.sin(rad) * r1);
    line.setAttribute('y1', -Math.cos(rad) * r1);
    line.setAttribute('x2', Math.sin(rad) * 96);
    line.setAttribute('y2', -Math.cos(rad) * 96);
    line.setAttribute('class', major ? 'tick major' : 'tick');
    g.appendChild(line);
    if (major) {
      const t = document.createElementNS('http://www.w3.org/2000/svg', 'text');
      t.setAttribute('x', Math.sin(rad) * 66);
      t.setAttribute('y', -Math.cos(rad) * 66 + 4);
      t.setAttribute('class', 'tick-label');
      t.textContent = a + '°';
      g.appendChild(t);
    }
  }
})();

function setDial(angle, target) {
  $('dial-needle').setAttribute('transform', `rotate(${angle})`);
  const tgt = $('dial-target');
  if (target === null || target === undefined) {
    tgt.setAttribute('visibility', 'hidden');
  } else {
    const t = ((target % 360) + 360) % 360;
    tgt.setAttribute('visibility', 'visible');
    tgt.setAttribute('transform', `rotate(${t})`);
  }
}

// ------------------------------------------------------------ telemetry + charts

const WINDOW_MS = 20000;
const samples = [];  // telemetry messages, oldest first
let paused = false;

function onTelemetry(t) {
  last = t;
  $('angle').textContent = fmt(t.angle, 1) + '°';
  $('speed').textContent = fmt(t.vel, 1);
  $('rpm').textContent = `deg/s · ${fmt(t.vel / 6, 2)} rpm`;
  $('torque').textContent = t.torque;
  setDial(t.angle, t.target);
  $('terms').textContent =
    `torque terms: ff ${fmt(t.ff)} · p ${fmt(t.p)} · i ${fmt(t.i)} · d ${fmt(t.d)}` +
    (t.target !== null ? ` · angle error ${fmt(t.target - t.pos, 2)}°` : '');

  if (paused) return;
  samples.push(t);
  while (samples.length && t.ms - samples[0].ms > WINDOW_MS) samples.shift();
  scheduleDraw();
}

let drawPending = false;
function scheduleDraw() {
  if (drawPending) return;
  drawPending = true;
  requestAnimationFrame(() => { drawPending = false; drawCharts(); });
}

const css = getComputedStyle(document.documentElement);
const C = {
  measured: css.getPropertyValue('--series-1').trim(),
  setpoint: css.getPropertyValue('--series-2').trim(),
  grid: css.getPropertyValue('--grid').trim(),
  axis: css.getPropertyValue('--axis').trim(),
  ink2: css.getPropertyValue('--ink-2').trim(),
};

const charts = [
  {
    canvas: $('chart-speed'),
    series: [
      { key: 'vref', name: 'setpoint', color: C.setpoint, dash: [6, 4] },
      { key: 'vel', name: 'measured', color: C.measured, dash: [] },
    ],
    unit: 'deg/s',
    hover: null,
  },
  {
    canvas: $('chart-torque'),
    series: [{ key: 'torque', name: 'torque', color: C.measured, dash: [] }],
    unit: '',
    hover: null,
  },
];

const PAD = { l: 44, r: 70, t: 8, b: 20 };

function niceStep(range, ticks) {
  const raw = range / ticks;
  const mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const n = raw / mag;
  return (n < 1.5 ? 1 : n < 3 ? 2 : n < 7 ? 5 : 10) * mag;
}

function drawChart(ch) {
  const cv = ch.canvas;
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth;
  const h = cv.clientHeight;
  if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  if (!samples.length) return;

  const tEnd = samples[samples.length - 1].ms;
  const tStart = tEnd - WINDOW_MS;
  let lo = 0, hi = 0;
  for (const s of samples) for (const se of ch.series) { lo = Math.min(lo, s[se.key]); hi = Math.max(hi, s[se.key]); }
  if (hi - lo < 1) { hi += 0.5; lo -= 0.5; }
  const step = niceStep(hi - lo, 4);
  lo = Math.floor(lo / step) * step;
  hi = Math.ceil(hi / step) * step;

  const pw = w - PAD.l - PAD.r;
  const ph = h - PAD.t - PAD.b;
  const x = (ms) => PAD.l + ((ms - tStart) / WINDOW_MS) * pw;
  const y = (v) => PAD.t + (1 - (v - lo) / (hi - lo)) * ph;
  ch.geom = { x, y, tStart, pw };

  // Grid and axis labels.
  ctx.font = '11px Helvetica, Arial, sans-serif';
  ctx.fillStyle = C.ink2;
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  ctx.lineWidth = 1;
  for (let v = lo; v <= hi + step / 2; v += step) {
    ctx.strokeStyle = Math.abs(v) < step / 1000 ? C.axis : C.grid;
    ctx.beginPath(); ctx.moveTo(PAD.l, Math.round(y(v)) + 0.5); ctx.lineTo(PAD.l + pw, Math.round(y(v)) + 0.5); ctx.stroke();
    ctx.fillText(+v.toFixed(3), PAD.l - 6, y(v));
  }
  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';
  for (let s = 0; s <= 20; s += 5) ctx.fillText(s === 0 ? 'now' : `−${s}s`, x(tEnd - s * 1000), PAD.t + ph + 6);

  // Series.
  ctx.lineWidth = 2;
  ctx.lineJoin = 'round';
  for (const se of ch.series) {
    ctx.strokeStyle = se.color;
    ctx.setLineDash(se.dash);
    ctx.beginPath();
    samples.forEach((s, i) => (i ? ctx.lineTo(x(s.ms), y(s[se.key])) : ctx.moveTo(x(s.ms), y(s[se.key]))));
    ctx.stroke();
  }
  ctx.setLineDash([]);

  // Direct labels at the right end (only for charts with more than one series).
  if (ch.series.length > 1) {
    const lastS = samples[samples.length - 1];
    const ends = ch.series.map((se) => ({ se, yy: y(lastS[se.key]) })).sort((a, b) => a.yy - b.yy);
    for (let i = 1; i < ends.length; i++) ends[i].yy = Math.max(ends[i].yy, ends[i - 1].yy + 13);
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = C.ink2;
    for (const e of ends) ctx.fillText(e.se.name, PAD.l + pw + 6, e.yy);
  }

  // Hover crosshair.
  if (ch.hover !== null) {
    const hx = ch.hover;
    ctx.strokeStyle = C.axis;
    ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(hx + 0.5, PAD.t); ctx.lineTo(hx + 0.5, PAD.t + ph); ctx.stroke();
    const s = nearestSample(ch, hx);
    if (s) {
      for (const se of ch.series) {
        ctx.fillStyle = se.color;
        ctx.strokeStyle = '#fff';
        ctx.lineWidth = 2;
        ctx.beginPath(); ctx.arc(x(s.ms), y(s[se.key]), 4, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
      }
    }
  }
}

function nearestSample(ch, px) {
  if (!ch.geom || !samples.length) return null;
  const ms = ch.geom.tStart + ((px - PAD.l) / ch.geom.pw) * WINDOW_MS;
  let best = null;
  for (const s of samples) if (!best || Math.abs(s.ms - ms) < Math.abs(best.ms - ms)) best = s;
  return best;
}

function drawCharts() {
  charts.forEach(drawChart);
  for (const ch of charts) updateTooltip(ch);
}

function updateTooltip(ch) {
  const tip = ch.canvas.nextElementSibling;
  if (ch.hover === null) { tip.hidden = true; return; }
  const s = nearestSample(ch, ch.hover);
  if (!s) { tip.hidden = true; return; }
  const ago = ((samples[samples.length - 1].ms - s.ms) / 1000).toFixed(2);
  tip.innerHTML = `<div class="tip-time">−${ago} s</div>` +
    ch.series.map((se) => `<div><span class="key" style="background:${se.color}"></span>${se.name} <b>${fmt(s[se.key], 2)}</b> ${ch.unit}</div>`).join('');
  tip.hidden = false;
  const left = ch.hover + 12 + tip.offsetWidth > ch.canvas.clientWidth ? ch.hover - 12 - tip.offsetWidth : ch.hover + 12;
  tip.style.left = left + 'px';
}

for (const ch of charts) {
  const move = (ev) => {
    const r = ch.canvas.getBoundingClientRect();
    const px = (ev.touches ? ev.touches[0].clientX : ev.clientX) - r.left;
    // Hover on one chart shows the same moment on all of them.
    for (const c of charts) c.hover = px >= PAD.l && px <= r.width - PAD.r ? px : null;
    drawCharts();
  };
  ch.canvas.addEventListener('mousemove', move);
  ch.canvas.addEventListener('touchstart', move, { passive: true });
  ch.canvas.addEventListener('touchmove', move, { passive: true });
  ch.canvas.addEventListener('mouseleave', () => { for (const c of charts) c.hover = null; drawCharts(); });
}
window.addEventListener('resize', scheduleDraw);

$('pause').addEventListener('click', () => {
  paused = !paused;
  $('pause').textContent = paused ? 'resume' : 'pause';
  $('pause').classList.toggle('active', paused);
});

$('csv').addEventListener('click', () => {
  const cols = ['ms', 'angle', 'pos', 'target', 'vel', 'vref', 'torque', 'ff', 'p', 'i', 'd'];
  const rows = [cols.join(',')].concat(samples.map((s) => cols.map((c) => (s[c] ?? '')).join(',')));
  const a = document.createElement('a');
  a.href = URL.createObjectURL(new Blob([rows.join('\n')], { type: 'text/csv' }));
  a.download = `rotato-${new Date().toISOString().replace(/[:.]/g, '-')}.csv`;
  a.click();
  URL.revokeObjectURL(a.href);
});

// ------------------------------------------------------------ status

function renderStatus(st) {
  status = st;
  const faultEl = $('fault');
  faultEl.hidden = !st.fault;
  faultEl.textContent = st.fault ? '⚠ Stopped: ' + st.fault : '';

  $('mode').textContent = st.mode;
  let sub = '';
  if (st.mode === 'angle') sub = st.at_target ? `at ${fmt(st.target_angle, 1)}°` : `→ ${fmt(st.target_angle, 1)}°`;
  else if (st.mode === 'speed' || st.mode === 'program') sub = `target ${fmt(st.speed_target, 1)} deg/s`;
  if (st.released && st.mode !== 'idle') sub += (sub ? ' · ' : '') + 'released';
  if (st.paused) sub += (sub ? ' · ' : '') + 'PAUSED: no hoverboard connected';
  $('mode-sub').textContent = sub;

  for (const btn of document.querySelectorAll('.tabs button')) {
    btn.classList.toggle('running', btn.dataset.tab === st.mode);
  }

  if (!busy($('speed-slider')) && !busy($('speed-input')) && st.mode === 'speed') setSpeedUi(st.manual_speed);
  if (!busy($('torque-slider')) && !busy($('torque-input')) && st.mode === 'torque') setTorqueUi(st.manual_torque);

  const p = st.program;
  const total = settings ? settings.program.cycles : null;
  $('program-status').textContent = p.active
    ? `${p.phase}${p.phase !== 'done' ? ', ' + fmtDuration(p.remaining_s) + ' left' : ''} · cycle ${p.cycles_done} / ${total === 0 ? '∞' : total ?? '?'}`
    : 'not running';

  renderPosition(st.position);

  const s = st.sensor;
  $('sensor').className = 'board ' + (s.ok ? (s.magnet === 'ok' ? 'ok' : 'warn') : 'bad');
  $('sensor').innerHTML = `
    <div class="name">Angle sensor · ${s.ok ? 'ok' : 'NO READING'}</div>
    <div>magnet ${s.magnet} · raw ${s.raw}</div>
    <div>read errors ${s.read_errors} · glitches ${s.glitches} · bus resets ${s.bus_resets}</div>`;

  $('boards').innerHTML = st.boards.map(renderBoard).join('');

  $('wifi').textContent = st.wifi + (st.rssi ? ` (${st.rssi} dBm)` : '');
  $('uptime').textContent = fmtDuration(st.uptime_s);
  $('reset-reason').innerHTML = st.crash
    ? `${st.reset_reason} · <a href="/crash" target="_blank">crash details</a>`
    : st.reset_reason;
  // Control steps should come every 5 ms; a slow main loop shows up here first.
  $('loop-timing').textContent = `max ${fmt(st.loop.max_gap_ms, 1)} ms` +
    (st.loop.late_steps ? ` · ${st.loop.late_steps} late` : '');
}

// Motor error codes of the hoverboard firmware (z_errCode bits).
function motorError(code) {
  const parts = [];
  if (code & 1) parts.push('hall sensors not connected');
  if (code & 2) parts.push('hall sensors shorted');
  if (code & 4) parts.push("motor can't turn");
  return parts.join(', ') || `error ${code}`;
}

function renderBoard(b) {
  const problems = [];
  if (b.connected && b.extended) {
    if (b.err_l) problems.push('left motor: ' + motorError(b.err_l));
    if (b.err_r) problems.push('right motor: ' + motorError(b.err_r));
    if (b.cmd_timeout) problems.push('hears no commands (check the controller → board wire)');
    else if (!b.enabled) problems.push('motors disabled');
  }
  const cls = !b.connected ? 'bad' : problems.length ? 'warn' : 'ok';
  const extra = b.extended
    ? `<div>current L ${fmt(b.current_l, 2)} / R ${fmt(b.current_r, 2)} A · hall errors ${b.hall_errors}</div>
       <div>${b.edge_times
         ? `hall edges timed${b.tick_hz ? ` · board clock ${(b.tick_hz / 1000).toFixed(2)} kHz` : ''}`
         : 'hall edges not timed (older hoverboard-firmware/)'}</div>`
    : (b.connected ? '<div>upstream firmware: no wheel counts (flash hoverboard-firmware/)</div>' : '');
  return `
    <div class="board ${cls}">
      <div class="name">${b.name} · ${b.connected ? 'connected' : 'no link'} · ${b.baud} baud</div>
      <div>${b.voltage.toFixed(1)} V · ${b.temp.toFixed(1)} °C</div>
      <div>wheels L ${b.speed_l} / R ${b.speed_r} rpm · bad frames ${b.bad_frames}${b.rx_resets ? ` · rx resets ${b.rx_resets}` : ''}</div>
      ${extra}
      ${problems.map((p) => `<div><b>${p}</b></div>`).join('')}
    </div>`;
}

const WHEEL_NAMES = ['HB1 L', 'HB1 R', 'HB2 L', 'HB2 R'];

function renderPosition(p) {
  const warn = $('warning');
  const warnings = [];
  if (p.source === 'wheels') warnings.push(`Running on wheel odometry: ${p.reason}.`);
  if (p.relative) {
    warnings.push('Angles are relative: 0° is where the platform was at power-on, or where the zero was last set.');
  }
  if (p.wheels.some((w) => w.nominal)) {
    warnings.push('Wheel ratios not learned yet (needs the angle sensor): angles from the nominal wheel size, a few % off.');
  }
  if (p.heading_uncertain) warnings.push('Heading may be off by a few degrees: set the zero again when convenient.');
  warn.hidden = warnings.length === 0;
  warn.textContent = warnings.join(' ');

  const learning = p.wheels.some((w) => !w.calibrated);
  const el = $('odometry');
  el.className = 'board ' + (p.source === 'sensor' ? (p.heading_uncertain ? 'warn' : 'ok') : p.source === 'wheels' ? 'warn' : 'bad');
  const rows = p.wheels.map((w, i) => `
    <tr><td>${WHEEL_NAMES[i]}</td>
      <td>${w.calibrated ? w.ratio.toFixed(4) : w.nominal ? 'nominal' : (w.learned > 0 ? `learning ${Math.round(w.learned * 100)}%` : '–')}</td>
      <td>${w.active ? fmt(w.deviation, 1) + '°' : '–'}</td>
      <td>${w.slips}</td></tr>`).join('');
  el.innerHTML = `
    <div class="name">Position from ${p.source === 'none' ? 'NOTHING' : p.source === 'sensor' ? 'the angle sensor' : 'the wheels'}
      ${p.blocked ? ' · BLOCKED' : ''}</div>
    <div>belt slips ${p.belt_slips}${p.belt_slips ? ` (last ${fmt(p.last_correction, 1)}°)` : ''} ·
      blocked ${p.blocked_events}× · wheel speed ${fmt(p.wheel_speed, 1)} deg/s${p.wheels_timed ? ' (timed)' : ''}</div>
    ${p.event ? `<div>last: ${p.event} (${fmtDuration(p.event_age_s)} ago)</div>` : ''}
    <table class="wheels">
      <tr><th>wheel</th><th>deg/count</th><th>off by</th><th>slips</th></tr>
      ${rows}
    </table>
    ${learning ? '<div class="sub">Wheels are learned while the platform turns on the sensor (half a turn each).</div>' : ''}`;
}

$('wheels-relearn').addEventListener('click', () => {
  if (confirm('Forget the learned wheel ratios? They are learned again over the next half turn.')) {
    send({ type: 'wheels_relearn' });
  }
});

// ------------------------------------------------------------ tabs

document.querySelectorAll('.tabs button').forEach((btn) => btn.addEventListener('click', () => {
  document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('active', b === btn));
  document.querySelectorAll('.tab').forEach((t) => { t.hidden = t.id !== 'tab-' + btn.dataset.tab; });
}));

// ------------------------------------------------------------ speed

const sendSpeed = throttled(100, (v) => send({ type: 'speed', value: v }));

function setSpeedUi(v) {
  $('speed-slider').value = v;
  $('speed-input').value = v;
}

function speedFromUi(v) {
  const max = settings ? settings.tuning.max_speed : 45;
  v = Math.max(-max, Math.min(max, Number(v) || 0));
  setSpeedUi(v);
  sendSpeed(v);
}

$('speed-slider').addEventListener('input', (e) => { touch(e.target); speedFromUi(e.target.value); });
$('speed-input').addEventListener('change', (e) => { touch(e.target); speedFromUi(e.target.value); });
document.querySelectorAll('[data-speed-step]').forEach((b) => b.addEventListener('click', () => {
  touch($('speed-slider'));
  speedFromUi(Number($('speed-input').value) + Number(b.dataset.speedStep));
}));
document.querySelector('[data-speed-zero]').addEventListener('click', () => { touch($('speed-slider')); speedFromUi(0); });

// ------------------------------------------------------------ torque

const sendTorque = throttled(100, (v) => send({ type: 'torque', value: v }));

function setTorqueUi(v) {
  $('torque-slider').value = v;
  $('torque-input').value = v;
}

function torqueFromUi(v) {
  const max = settings ? settings.tuning.torque_max : 50;
  v = Math.max(-max, Math.min(max, Math.round(Number(v) || 0)));
  setTorqueUi(v);
  sendTorque(v);
}

$('torque-slider').addEventListener('input', (e) => { touch(e.target); torqueFromUi(e.target.value); });
$('torque-input').addEventListener('change', (e) => { touch(e.target); torqueFromUi(e.target.value); });
document.querySelector('[data-torque-zero]').addEventListener('click', () => { touch($('torque-slider')); torqueFromUi(0); });

// ------------------------------------------------------------ angle

let gotoDir = 'shortest';
document.querySelectorAll('#goto-dir button').forEach((b) => b.addEventListener('click', () => {
  gotoDir = b.dataset.dir;
  document.querySelectorAll('#goto-dir button').forEach((x) => x.classList.toggle('active', x === b));
}));

$('goto').addEventListener('submit', (e) => {
  e.preventDefault();
  send({ type: 'goto', angle: Number($('goto-angle').value), dir: gotoDir });
});

document.querySelectorAll('[data-move]').forEach((b) =>
  b.addEventListener('click', () => send({ type: 'move', by: Number(b.dataset.move) })));

$('zero').addEventListener('click', () => {
  const at = last ? ` (now ${fmt(last.angle, 1)}°)` : '';
  if (confirm(`Make the current position 0°${at}? This is saved.`)) send({ type: 'zero' });
});

// ------------------------------------------------------------ stop

$('stop').addEventListener('click', () => {
  send({ type: 'stop' });
  setSpeedUi(0);
  setTorqueUi(0);
});
$('release').addEventListener('click', () => {
  send({ type: 'release' });
  setSpeedUi(0);
  setTorqueUi(0);
});

// ------------------------------------------------------------ tuning

// key, label, unit, slider min, slider max (null = from limits), step, hint
const TUNING = [
  ['Speed loop'],
  ['kp', 'kp', 'per deg/s', 0, 30, 0.05, 'reaction to speed error'],
  ['ki', 'ki', 'per deg', 0, 30, 0.05, 'removes steady error, overcomes friction over time'],
  ['kd', 'kd', 'per deg/s²', 0, 2, 0.01, 'damping; noisy, keep small'],
  ['ks', 'ks', 'torque', 0, 'torque', 1, 'static friction: torque that just gets it moving'],
  ['kv', 'kv', 'per deg/s', 0, 5, 0.01, 'torque per deg/s needed to keep moving'],
  ['ka', 'ka', 'per deg/s²', 0, 2, 0.01, 'torque per deg/s² to speed up / slow down the platform'],
  ['ks_blend', 'ks fade-in', 'deg/s', 0.1, 10, 0.1, 'ks builds up from standstill to this speed: higher = softer start'],
  ['torque_max', 'torque max', 'torque', 0, 'torque', 1, 'output limit'],
  ['Speed measurement'],
  ['vel_bw', 'bandwidth', 'Hz', 0.5, 'vel_bw', 0.5, 'higher = less lag, more noise'],
  ['Motion'],
  ['max_speed', 'max speed', 'deg/s', 1, 'speed', 1, 'cap for all modes'],
  ['accel', 'accel', 'deg/s²', 1, 'accel', 1, 'speed changes and angle moves'],
  ['brake_decel', 'brake', 'deg/s²', 1, 'accel', 1, 'for STOP'],
  ['trip_speed', 'trip speed', 'deg/s', 5, 'trip', 5, 'motors cut above this'],
  ['Angle'],
  ['pos_kp', 'angle kp', '(deg/s)/deg', 0.1, 10, 0.1, 'how hard it homes in on the target'],
  ['pos_tol', 'tolerance', 'deg', 0.05, 5, 0.05, 'counts as arrived within this'],
];

const sendTuning = throttled(150, (t) => send(Object.assign({ type: 'tuning' }, t)));
let tuningLocal = null;  // what the UI currently shows

function sliderMax(spec, limits) {
  const m = spec[4];
  if (typeof m === 'number') return m;
  if (m === 'trip') return limits.speed * 1.5;
  return limits[m];
}

function buildTuning(limits) {
  const root = $('tuning');
  root.innerHTML = '';
  for (const spec of TUNING) {
    if (spec.length === 1) {
      const h = document.createElement('h3');
      h.textContent = spec[0];
      root.appendChild(h);
      continue;
    }
    const [key, label, unit, min, , step, hint] = spec;
    const row = document.createElement('div');
    row.className = 'tune-row';
    row.innerHTML = `
      <label for="t-${key}-n"><b>${label}</b> <span class="unit">${unit}</span><br><span class="hint">${hint}</span></label>
      <input type="range" class="slider small" id="t-${key}-r" min="${min}" max="${sliderMax(spec, limits)}" step="${step}">
      <input type="number" id="t-${key}-n" step="any">`;
    root.appendChild(row);
    const r = row.querySelector('input[type=range]');
    const n = row.querySelector('input[type=number]');
    const apply = (v) => {
      if (!tuningLocal || !Number.isFinite(v)) return;
      tuningLocal[key] = v;
      r.value = v;
      n.value = v;
      sendTuning(Object.assign({}, tuningLocal));
    };
    r.addEventListener('input', () => { touch(r); touch(n); apply(Number(r.value)); });
    n.addEventListener('change', () => { touch(r); touch(n); apply(Number(n.value)); });
  }
}

$('tuning-defaults').addEventListener('click', () => {
  if (confirm('Reset all tuning values to the firmware defaults?')) send({ type: 'tuning_defaults' });
});

// ------------------------------------------------------------ program

const PROGRAM_FIELDS = { delay_s: 'delay_s', duration_s: 'duration_s', speed: 'prog_speed', cycles: 'cycles' };

function updateHumanDurations() {
  document.querySelectorAll('.human').forEach((span) => {
    const v = Number($(span.dataset.for).value);
    span.textContent = Number.isFinite(v) && v >= 60 ? '= ' + fmtDuration(v) : '';
  });
}

for (const id of Object.values(PROGRAM_FIELDS).concat(['autostart'])) {
  $(id).addEventListener('input', (e) => { e.target.classList.add('dirty'); updateHumanDurations(); });
}

$('program').addEventListener('submit', (e) => {
  e.preventDefault();
  const msg = { type: 'program', autostart: $('autostart').checked };
  for (const [k, id] of Object.entries(PROGRAM_FIELDS)) msg[k] = Number($(id).value);
  send(msg);
  document.activeElement.blur();
});

$('program-start').addEventListener('click', () => {
  if (confirm('Start the program from the beginning (wait the delay, then spin)?')) send({ type: 'program_start' });
});
$('spin-now').addEventListener('click', () => send({ type: 'spin_now' }));

// ------------------------------------------------------------ settings

function renderSettings(s) {
  const first = settings === null;
  settings = s;
  if (first) buildTuning(s.limits);

  tuningLocal = Object.assign({}, s.tuning);
  for (const [key, v] of Object.entries(s.tuning)) {
    const r = $(`t-${key}-r`);
    const n = $(`t-${key}-n`);
    if (!r || busy(r) || busy(n)) continue;
    r.value = v;
    n.value = v;
  }

  const t = s.tuning;
  for (const id of ['speed-slider', 'speed-input']) { $(id).min = -t.max_speed; $(id).max = t.max_speed; }
  for (const id of ['torque-slider', 'torque-input']) { $(id).min = -t.torque_max; $(id).max = t.torque_max; }

  for (const [k, id] of Object.entries(PROGRAM_FIELDS)) {
    const el = $(id);
    if (document.activeElement === el) continue;
    el.value = s.program[k];
    el.classList.remove('dirty');
  }
  $('autostart').checked = s.program.autostart;
  $('autostart').classList.remove('dirty');
  updateHumanDurations();
}

connect();
