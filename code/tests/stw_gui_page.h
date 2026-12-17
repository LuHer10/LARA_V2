// Web page served by stw_gui.cpp
#ifndef STW_GUI_PAGE_H
#define STW_GUI_PAGE_H

static const char* STW_GUI_PAGE = R"STWPAGE(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>SteadyWin tuner</title>
<style>
  :root {
    color-scheme: light dark;
    --bg: #f5f6f8; --card: #ffffff; --fg: #1b2130; --muted: #667085; --line: #e2e5ea;
    --accent: #2563eb; --accent-fg: #ffffff; --ok: #15803d; --bad: #c62828; --warn: #b45309;
    --pos: #2563eb; --tgt: #d97706; --input: #ffffff;
  }
  @media (prefers-color-scheme: dark) {
    :root {
      --bg: #0e1116; --card: #161a22; --fg: #e5e7eb; --muted: #9aa3b2; --line: #2a303b;
      --accent: #5b8def; --accent-fg: #0b0e13; --ok: #4ade80; --bad: #f87171; --warn: #fbbf24;
      --pos: #6ea0ff; --tgt: #f5a524; --input: #0f131a;
    }
  }
  * { box-sizing: border-box; }
  body { margin: 0; background: var(--bg); color: var(--fg);
         font: 14px/1.45 system-ui, -apple-system, "Segoe UI", Roboto, sans-serif; }
  header { display: flex; align-items: center; gap: 12px; padding: 14px 20px;
           border-bottom: 1px solid var(--line); background: var(--card); }
  header h1 { font-size: 16px; margin: 0; font-weight: 600; }
  .pill { padding: 3px 10px; border-radius: 999px; font-size: 12px; font-weight: 600;
          border: 1px solid currentColor; color: var(--muted); }
  .pill.ok { color: var(--ok); } .pill.bad { color: var(--bad); } .pill.warn { color: var(--warn); }
  main { display: grid; grid-template-columns: minmax(0, 1.25fr) minmax(0, 1fr); gap: 16px;
         padding: 16px 20px; max-width: 1280px; margin: 0 auto; }
  @media (max-width: 900px) { main { grid-template-columns: 1fr; } }
  .col { display: flex; flex-direction: column; gap: 16px; min-width: 0; }
  section { background: var(--card); border: 1px solid var(--line); border-radius: 10px; padding: 16px; }
  h2 { font-size: 13px; text-transform: uppercase; letter-spacing: .04em; color: var(--muted);
       margin: 0 0 12px; font-weight: 600; }
  .row { display: flex; flex-wrap: wrap; align-items: end; gap: 10px; }
  label { display: flex; flex-direction: column; gap: 4px; font-size: 12px; color: var(--muted); }
  input, select { font: inherit; color: var(--fg); background: var(--input); border: 1px solid var(--line);
                  border-radius: 6px; padding: 6px 8px; }
  input[type=number] { width: 110px; font-variant-numeric: tabular-nums; }
  button { font: inherit; font-weight: 600; border-radius: 6px; padding: 7px 14px; cursor: pointer;
           border: 1px solid var(--line); background: var(--card); color: var(--fg); }
  button:hover:not(:disabled) { border-color: var(--accent); }
  button.primary { background: var(--accent); border-color: var(--accent); color: var(--accent-fg); }
  button.danger { background: var(--bad); border-color: var(--bad); color: #fff; }
  button:disabled { opacity: .4; cursor: not-allowed; }
  button.chip { padding: 4px 10px; font-weight: 500; font-size: 13px; }
  button.chip.sel { border-color: var(--accent); color: var(--accent); }
  .stats { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 10px; margin-top: 14px; }
  .stat { border: 1px solid var(--line); border-radius: 8px; padding: 8px 10px; }
  .stat .k { font-size: 12px; color: var(--muted); }
  .stat .v { font-size: 18px; font-weight: 600; font-variant-numeric: tabular-nums; }
  .big { display: grid; grid-template-columns: repeat(3, minmax(0, 1fr)); gap: 10px; margin-bottom: 14px; }
  .big .v { font-size: 26px; }
  .jog { display: grid; grid-template-columns: 1fr auto 1fr; gap: 10px; align-items: center; margin: 12px 0 4px; }
  .jog > button { padding: 14px; font-size: 18px; }
  .stepbox { display: flex; flex-direction: column; align-items: center; gap: 6px; }
  .chips { display: flex; flex-wrap: wrap; gap: 6px; justify-content: center; }
  .hint { font-size: 12px; color: var(--muted); margin: 8px 0 0; }
  .legend { display: flex; gap: 14px; font-size: 12px; color: var(--muted); margin: 10px 0 6px; }
  .legend i { display: inline-block; width: 14px; height: 3px; vertical-align: middle; margin-right: 5px; border-radius: 2px; }
  canvas { width: 100%; height: 220px; display: block; }
  table { width: 100%; border-collapse: collapse; }
  th, td { text-align: left; padding: 7px 6px; border-bottom: 1px solid var(--line); }
  th { font-size: 12px; color: var(--muted); font-weight: 600; }
  td.num { font-variant-numeric: tabular-nums; font-weight: 600; }
  td input { width: 100%; min-width: 80px; }
  tr.changed input { border-color: var(--warn); }
  #log { list-style: none; margin: 0; padding: 0; font-size: 13px; max-height: 180px; overflow: auto; }
  #log li { padding: 4px 0; border-bottom: 1px solid var(--line); display: flex; gap: 10px; }
  #log time { color: var(--muted); font-variant-numeric: tabular-nums; }
  #log .bad { color: var(--bad); }
</style>
</head>
<body>
<header>
  <h1>SteadyWin tuner</h1>
  <span id="status" class="pill">Not connected</span>
</header>

<main>
  <div class="col">
    <section>
      <h2>Motor</h2>
      <div class="row">
        <label>CAN ID <input id="motorId" type="number" min="1" max="127" step="1" value="1"></label>
        <label>Type
          <select id="motorType">
            <option value="0">GIM3505-8</option>
            <option value="1">GIM4310-36</option>
          </select>
        </label>
        <button id="connect" class="primary">Connect</button>
        <span style="flex:1"></span>
        <button id="start" disabled>Start</button>
        <button id="stop" class="danger" disabled>Stop</button>
      </div>
      <p class="hint">Start holds the current position. Stop releases the motor (an arm joint may drop).</p>
      <div class="stats">
        <div class="stat"><div class="k">Communication</div><div class="v" id="comm">–</div></div>
        <div class="stat"><div class="k">Bus voltage</div><div class="v" id="voltage">–</div></div>
        <div class="stat"><div class="k">Motor temperature</div><div class="v" id="temp">–</div></div>
      </div>
    </section>

    <section>
      <h2>Position</h2>
      <div class="big">
        <div class="stat"><div class="k">Position</div><div class="v" id="position">–</div></div>
        <div class="stat"><div class="k">Target</div><div class="v" id="target">–</div></div>
        <div class="stat"><div class="k">Error (target − position)</div><div class="v" id="error">–</div></div>
      </div>
      <div class="jog">
        <button id="minus" disabled>− step</button>
        <div class="stepbox">
          <label style="align-items:center">Step size (°)
            <input id="step" type="number" min="0.01" max="45" step="0.1" value="1">
          </label>
          <div class="chips" id="chips"></div>
        </div>
        <button id="plus" disabled>+ step</button>
      </div>
      <div class="row" style="justify-content:space-between">
        <p class="hint" id="stepHint">Each click moves the target by one step.</p>
        <button id="sync" class="chip" disabled>Set target to current position</button>
      </div>
      <div class="legend">
        <span><i style="background:var(--pos)"></i>Position</span>
        <span><i style="background:var(--tgt)"></i>Target</span>
        <span>Last 20 s</span>
      </div>
      <canvas id="chart"></canvas>
    </section>
  </div>

  <div class="col">
    <section>
      <h2>PID gains</h2>
      <table>
        <thead><tr><th>Gain</th><th>On motor</th><th>New value</th><th></th></tr></thead>
        <tbody id="gains"><tr><td colspan="4" class="hint">Connect to a motor to read its gains.</td></tr></tbody>
      </table>
      <div class="row" style="margin-top:12px">
        <button id="readGains" disabled>Read from motor</button>
        <button id="refresh" disabled>Refresh config (0x82)</button>
        <span style="flex:1"></span>
        <button id="reset" class="danger" disabled>Reset to factory defaults</button>
      </div>
      <p class="hint">Values are raw integers, written with Modify Config (0x83) and read back.
        If a new gain has no effect, try Refresh config: check the SteadyWin manual for whether it
        applies or saves the configuration.
        Reset to factory defaults sends Reset Config (0x81) and only works while the motor is stopped.</p>
    </section>

    <section>
      <h2>Messages</h2>
      <ul id="log"></ul>
    </section>
  </div>
</main>

<script>
const $ = id => document.getElementById(id);
const PRESETS = [0.1, 0.5, 1, 5, 10, 45];
const HISTORY_MS = 20000;
let state = { connected: false, maxStep: 45 };
let history = [];
let busy = false;
let shownMotor = null;  // motor whose ID, type and gains are on screen

function log(message, ok = true) {
  const li = document.createElement('li');
  const t = document.createElement('time');
  t.textContent = new Date().toLocaleTimeString();
  const span = document.createElement('span');
  span.textContent = message;
  if (!ok) span.className = 'bad';
  li.append(t, span);
  $('log').prepend(li);
  while ($('log').children.length > 50) $('log').lastChild.remove();
}

async function get(path) {
  const r = await fetch(path, { cache: 'no-store' });
  return r.json();
}

async function post(path, params = {}) {
  busy = true;
  try {
    const r = await fetch(path + '?' + new URLSearchParams(params), { method: 'POST', headers: { 'X-STW': '1' } });
    const j = await r.json();
    log(j.message, j.ok);
    return j;
  } catch (e) {
    log('Server not reachable', false);
    return { ok: false };
  } finally {
    busy = false;
  }
}

const fmt = (v, digits = 2, unit = '') => v == null ? '–' : v.toFixed(digits) + unit;

function render() {
  const s = state, c = s.connected;
  const pill = $('status');
  if (!c) { pill.textContent = 'Not connected'; pill.className = 'pill'; }
  else if (!s.comm) { pill.textContent = `Motor ${s.id} · no reply`; pill.className = 'pill bad'; }
  else if (s.started) { pill.textContent = `Motor ${s.id} · running`; pill.className = 'pill ok'; }
  else { pill.textContent = `Motor ${s.id} · stopped`; pill.className = 'pill warn'; }

  $('comm').textContent = !c ? '–' : s.comm ? 'OK' : 'No reply';
  $('comm').style.color = !c ? '' : s.comm ? 'var(--ok)' : 'var(--bad)';
  $('voltage').textContent = c ? fmt(s.voltage, 1, ' V') : '–';
  $('temp').textContent = c ? fmt(s.temp, 0, ' °C') : '–';
  $('position').textContent = c ? fmt(s.position, 2, '°') : '–';
  $('target').textContent = c ? fmt(s.target, 2, '°') : '–';
  $('error').textContent = c && s.position != null && s.target != null ? fmt(s.target - s.position, 2, '°') : '–';

  const running = c && s.started;
  $('start').disabled = !c || s.started;
  $('stop').disabled = !c;
  $('minus').disabled = $('plus').disabled = !running;
  $('sync').disabled = !c;
  $('readGains').disabled = $('refresh').disabled = !c;
  $('reset').disabled = !c || s.started;
  $('reset').title = c && s.started ? 'Stop the motor first' : '';
  $('stepHint').textContent = running ? 'Each click moves the target by one step.' : 'Start the motor to move it.';
}

async function pollState() {
  try {
    if (!busy) {
      state = await get('/api/state');
      if (state.connected && state.comm) {
        const now = performance.now();
        history.push({ t: now, p: state.position, g: state.started ? state.target : null });
        while (history.length && history[0].t < now - HISTORY_MS) history.shift();
      }
      render();
      drawChart();
      // Show the connected motor's settings (also after reloading the page)
      const active = state.connected ? state.id : null;
      if (active !== shownMotor) {
        shownMotor = active;
        if (active != null) {
          $('motorId').value = state.id;
          $('motorType').value = String(state.type);
          history = [];
          readGains();
        }
      }
    }
  } catch (e) {
    $('status').textContent = 'Server not reachable';
    $('status').className = 'pill bad';
  }
  setTimeout(pollState, 150);
}

function drawChart() {
  const cv = $('chart'), dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (cv.width !== w * dpr || cv.height !== h * dpr) { cv.width = w * dpr; cv.height = h * dpr; }
  const ctx = cv.getContext('2d');
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  const css = getComputedStyle(document.documentElement);
  const color = n => css.getPropertyValue(n).trim();
  const padL = 64, padR = 8, padT = 8, padB = 8;

  const vals = history.flatMap(p => [p.p, p.g]).filter(v => v != null);
  if (!vals.length) {
    ctx.fillStyle = color('--muted');
    ctx.font = '13px system-ui';
    ctx.fillText('No data yet', padL, h / 2);
    return;
  }
  let lo = Math.min(...vals), hi = Math.max(...vals);
  if (hi - lo < 1) { const m = (hi + lo) / 2; lo = m - 0.5; hi = m + 0.5; }
  const pad = (hi - lo) * 0.1; lo -= pad; hi += pad;
  const now = performance.now();
  const x = t => padL + (w - padL - padR) * (1 - (now - t) / HISTORY_MS);
  const y = v => padT + (h - padT - padB) * (hi - v) / (hi - lo);

  ctx.font = '11px system-ui';
  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  for (let i = 0; i <= 4; i++) {
    const v = lo + (hi - lo) * i / 4, yy = y(v);
    ctx.strokeStyle = color('--line'); ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(padL, yy); ctx.lineTo(w - padR, yy); ctx.stroke();
    ctx.fillStyle = color('--muted');
    ctx.fillText(v.toFixed(Math.abs(hi - lo) < 5 ? 2 : 1) + '°', padL - 6, yy);
  }

  const line = (key, col, stepped) => {
    ctx.strokeStyle = color(col); ctx.lineWidth = 2; ctx.beginPath();
    let prev = null;
    for (const p of history) {
      const v = p[key];
      if (v == null) { prev = null; continue; }
      if (prev == null) ctx.moveTo(x(p.t), y(v));
      else { if (stepped) ctx.lineTo(x(p.t), y(prev)); ctx.lineTo(x(p.t), y(v)); }
      prev = v;
    }
    ctx.stroke();
  };
  line('g', '--tgt', true);
  line('p', '--pos', false);
}

function stepSize() {
  const v = parseFloat($('step').value);
  return Number.isFinite(v) && v > 0 ? Math.min(v, state.maxStep || 45) : null;
}

function renderChips() {
  const cur = parseFloat($('step').value);
  $('chips').replaceChildren(...PRESETS.map(p => {
    const b = document.createElement('button');
    b.className = 'chip' + (p === cur ? ' sel' : '');
    b.textContent = p + '°';
    b.onclick = () => { $('step').value = p; renderChips(); };
    return b;
  }));
}

async function move(sign) {
  const s = stepSize();
  if (s == null) { log('Enter a step size greater than 0', false); return; }
  const j = await post('/api/move', { delta: sign * s });
  if (j.ok) state.target = j.target;
  render();
}

function renderGains(list) {
  const body = $('gains');
  body.replaceChildren(...list.map(g => {
    const tr = document.createElement('tr');
    tr.dataset.key = g.key;
    const name = document.createElement('td'); name.textContent = g.label;
    const cur = document.createElement('td'); cur.className = 'num'; cur.textContent = g.value ?? 'no reply';
    const inTd = document.createElement('td');
    const input = document.createElement('input');
    input.type = 'number'; input.min = 0; input.step = 1;
    input.value = g.value ?? '';
    input.oninput = () => tr.classList.toggle('changed', input.value !== String(cur.textContent));
    input.onkeydown = e => { if (e.key === 'Enter') write(); };
    inTd.append(input);
    const btnTd = document.createElement('td');
    const btn = document.createElement('button'); btn.textContent = 'Write'; btn.className = 'chip';
    const write = async () => {
      const value = input.value.trim();
      if (!/^\d+$/.test(value)) { log(`${g.label}: enter a whole number ≥ 0`, false); return; }
      btn.disabled = true;
      const j = await post('/api/gain', { key: g.key, value });
      btn.disabled = false;
      if (j.gain) {
        cur.textContent = j.gain.value ?? 'no reply';
        if (j.gain.value != null) input.value = j.gain.value;
        tr.classList.toggle('changed', input.value !== String(cur.textContent));
      }
    };
    btn.onclick = write;
    btnTd.append(btn);
    tr.append(name, cur, inTd, btnTd);
    return tr;
  }));
}

async function readGains() {
  busy = true;
  try {
    const j = await get('/api/gains');
    if (j.gains) renderGains(j.gains);
    log(j.message, j.ok);
  } catch (e) {
    log('Server not reachable', false);
  } finally {
    busy = false;
  }
}

// Default motor types from arm.h: ID 1 = GIM3505-8 (small), ID 2 = GIM4310-36 (medium)
$('motorId').oninput = () => {
  const id = parseInt($('motorId').value);
  if (id === 1) $('motorType').value = '0';
  if (id === 2) $('motorType').value = '1';
};
$('connect').onclick = async () => {
  const j = await post('/api/connect', { id: $('motorId').value, type: $('motorType').value });
  if (j.ok) { shownMotor = null; }  // next state poll reloads the gains
};
$('start').onclick = async () => { history = []; await post('/api/start'); };
$('stop').onclick = () => post('/api/stop');
$('minus').onclick = () => move(-1);
$('plus').onclick = () => move(1);
$('sync').onclick = () => post('/api/sync');
$('readGains').onclick = readGains;
$('refresh').onclick = () => post('/api/refresh');
$('reset').onclick = async () => {
  const ok = confirm(`Reset motor ${state.id} to its factory defaults?\n\n` +
    'This sends Reset Config (0x81). It may reset the whole configuration, not only the gains ' +
    '(for example the CAN ID or zero position), and it cannot be undone from this page.\n\n' +
    'Write down the current gains first if you want to keep them.');
  if (!ok) return;
  await post('/api/reset');
  await readGains();
};
$('step').oninput = renderChips;

renderChips();
render();
pollState();
</script>
</body>
</html>
)STWPAGE";

#endif
