#ifndef WEB_UI_H
#define WEB_UI_H

#include <pgmspace.h>

static const char INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ESP32 Robot Controller</title>
<style>
  :root {
    --bg: #13161a;
    --surface: #1c2128;
    --surface-2: #242a33;
    --border: #2d333b;
    --text: #eef2f6;
    --muted: #8b949e;
    --accent: #f59e0b;
    --accent-ink: #111317;
    --danger: #dc2626;
    --danger-hover: #b91c1c;
    --ok: #16a34a;
    --chart-actual: #38bdf8;
    --radius: 10px;
  }
  * { box-sizing: border-box; }
  html, body {
    margin: 0;
    padding: 0;
    background: var(--bg);
    color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    font-size: 16px;
    line-height: 1.4;
    overflow-x: hidden;
  }
  button, input {
    font: inherit;
    color: inherit;
  }
  button {
    cursor: pointer;
    min-height: 48px;
    padding: 10px 14px;
    border-radius: 8px;
    border: 1px solid var(--border);
    background: var(--surface-2);
    font-weight: 600;
    transition: background 0.12s ease, border-color 0.12s ease, transform 0.06s ease;
    touch-action: manipulation;
  }
  button:hover:not(:disabled) {
    border-color: #4b5563;
    background: #2d3540;
  }
  button:active:not(:disabled) {
    transform: scale(0.98);
  }
  button:disabled {
    cursor: not-allowed;
    opacity: 0.45;
  }
  button:focus-visible, input:focus-visible, [role="slider"]:focus-visible {
    outline: 2px solid var(--accent);
    outline-offset: 2px;
  }
  .btn-primary {
    background: var(--accent);
    color: var(--accent-ink);
    border-color: var(--accent);
  }
  .btn-primary:hover:not(:disabled) {
    background: #fbbf24;
    border-color: #fbbf24;
  }
  .btn-danger {
    background: var(--danger);
    color: #ffffff;
    border-color: var(--danger);
  }
  .btn-danger:hover:not(:disabled) {
    background: var(--danger-hover);
    border-color: var(--danger-hover);
  }
  .btn-active {
    background: var(--accent);
    color: var(--accent-ink);
    border-color: var(--accent);
  }
  .btn-ok {
    background: var(--ok);
    color: #ffffff;
    border-color: var(--ok);
  }
  @media (prefers-reduced-motion: reduce) {
    button { transition: none; }
    button:active:not(:disabled) { transform: none; }
  }
  .topbar {
    position: sticky;
    top: 0;
    z-index: 20;
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 10px 14px;
    background: var(--surface);
    border-bottom: 1px solid var(--border);
  }
  .brand {
    display: flex;
    align-items: center;
    gap: 10px;
    min-width: 0;
  }
  .brand h1 {
    margin: 0;
    font-size: 1rem;
    font-weight: 700;
    white-space: nowrap;
  }
  .status-pill {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    font-size: 0.8rem;
    color: var(--muted);
  }
  .dot {
    width: 10px;
    height: 10px;
    border-radius: 50%;
    background: var(--danger);
    flex-shrink: 0;
  }
  .dot.online { background: var(--ok); }
  .stop-btn {
    min-width: 92px;
    font-size: 1rem;
    letter-spacing: 0.04em;
  }
  .wrap {
    max-width: 680px;
    margin: 0 auto;
    padding: 12px 12px 32px;
    display: flex;
    flex-direction: column;
    gap: 12px;
  }
  .banner-error {
    display: none;
    padding: 10px 12px;
    border-radius: 8px;
    background: #3b1216;
    border: 1px solid var(--danger);
    color: #fecaca;
    font-size: 0.9rem;
  }
  .banner-error.show { display: block; }
  .telemetry {
    display: grid;
    grid-template-columns: repeat(5, 1fr);
    gap: 6px;
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    padding: 10px 8px;
  }
  .stat {
    text-align: center;
    min-width: 0;
  }
  .stat-label {
    font-size: 0.72rem;
    color: var(--muted);
    text-transform: uppercase;
  }
  .stat-val {
    font-size: 1rem;
    font-weight: 700;
    font-variant-numeric: tabular-nums;
    white-space: nowrap;
    overflow: hidden;
    text-overflow: ellipsis;
  }
  @media (max-width: 440px) {
    .telemetry { grid-template-columns: repeat(3, 1fr); }
  }
  .tabs {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 8px;
  }
  .tab-panel { display: none; flex-direction: column; gap: 12px; }
  .tab-panel.active { display: flex; }
  .card {
    background: var(--surface);
    border: 1px solid var(--border);
    border-radius: var(--radius);
    padding: 14px;
    display: flex;
    flex-direction: column;
    gap: 12px;
  }
  .card-head {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
  }
  .card-title {
    margin: 0;
    font-size: 0.95rem;
    font-weight: 700;
  }
  .readout {
    font-size: 0.9rem;
    color: var(--accent);
    font-weight: 700;
    font-variant-numeric: tabular-nums;
  }
  .seg {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  input[type="range"] {
    width: 100%;
    height: 40px;
    accent-color: var(--accent);
    touch-action: none;
    cursor: pointer;
    margin: 0;
  }
  .quick-row {
    display: grid;
    grid-template-columns: repeat(5, 1fr);
    gap: 6px;
  }
  .quick-row button {
    padding: 8px 4px;
    font-size: 0.85rem;
  }
  .steer-row {
    display: grid;
    grid-template-columns: 1fr 1fr 1fr;
    gap: 8px;
  }
  .move-row {
    display: grid;
    grid-template-columns: 1fr 1fr auto;
    gap: 8px;
    align-items: end;
  }
  .field {
    display: flex;
    flex-direction: column;
    gap: 4px;
    min-width: 0;
  }
  .field label {
    font-size: 0.78rem;
    color: var(--muted);
  }
  .field input[type="number"] {
    width: 100%;
    min-height: 48px;
    padding: 8px 10px;
    border-radius: 8px;
    border: 1px solid var(--border);
    background: var(--bg);
    color: var(--text);
    font-variant-numeric: tabular-nums;
  }
  .toggle-grid {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 8px;
  }
  canvas {
    width: 100%;
    height: 190px;
    display: block;
    background: var(--bg);
    border: 1px solid var(--border);
    border-radius: 8px;
  }
  .legend {
    display: flex;
    gap: 16px;
    font-size: 0.8rem;
    color: var(--muted);
  }
  .legend span {
    display: inline-flex;
    align-items: center;
    gap: 6px;
  }
  .swatch {
    width: 14px;
    height: 3px;
    display: inline-block;
  }
  .pid-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
  }
  .action-pair {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 8px;
  }
  .hint {
    font-size: 0.82rem;
    color: var(--muted);
    margin: 0;
  }
  .rc-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
    align-items: stretch;
  }
  .stick-box {
    background: var(--bg);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 12px 10px;
    display: flex;
    flex-direction: column;
    align-items: center;
    justify-content: space-between;
    gap: 10px;
    min-width: 0;
    user-select: none;
    -webkit-user-select: none;
  }
  .stick-head {
    width: 100%;
    display: flex;
    justify-content: space-between;
    align-items: center;
    gap: 4px;
    font-size: 0.82rem;
  }
  .stick-head span:first-child {
    color: var(--muted);
    font-weight: 600;
  }
  .v-track {
    position: relative;
    width: 72px;
    height: 240px;
    border-radius: 14px;
    background: var(--surface-2);
    border: 1px solid var(--border);
    touch-action: none;
    cursor: pointer;
  }
  .v-center-mark {
    position: absolute;
    left: 10px;
    right: 10px;
    top: 50%;
    height: 2px;
    background: #4b5563;
    transform: translateY(-50%);
    pointer-events: none;
  }
  .v-thumb {
    position: absolute;
    left: 50%;
    top: 50%;
    width: 56px;
    height: 52px;
    border-radius: 10px;
    background: var(--accent);
    border: 2px solid #fbbf24;
    transform: translate(-50%, -50%);
    pointer-events: none;
  }
  .h-track-wrap {
    width: 100%;
    flex: 1;
    display: flex;
    flex-direction: column;
    justify-content: center;
    gap: 10px;
  }
  .h-track {
    position: relative;
    width: 100%;
    height: 72px;
    border-radius: 14px;
    background: var(--surface-2);
    border: 1px solid var(--border);
    touch-action: none;
    cursor: pointer;
  }
  .h-center-mark {
    position: absolute;
    top: 10px;
    bottom: 10px;
    left: 50%;
    width: 2px;
    background: #4b5563;
    transform: translateX(-50%);
    pointer-events: none;
  }
  .h-thumb {
    position: absolute;
    top: 50%;
    left: 50%;
    width: 52px;
    height: 56px;
    border-radius: 10px;
    background: var(--accent);
    border: 2px solid #fbbf24;
    transform: translate(-50%, -50%);
    pointer-events: none;
  }
  .stick-ends {
    width: 100%;
    display: flex;
    justify-content: space-between;
    font-size: 0.75rem;
    color: var(--muted);
    font-variant-numeric: tabular-nums;
  }
  .rc-opts {
    display: flex;
    flex-direction: column;
    gap: 8px;
  }
  .rc-limit-row {
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 8px;
  }
</style>
</head>
<body>
<header class="topbar">
  <div class="brand">
    <h1>ESP32 Robot</h1>
    <div class="status-pill" aria-live="polite">
      <span id="connDot" class="dot"></span>
      <span id="connText">Connecting</span>
    </div>
  </div>
  <button id="stopTopBtn" type="button" class="btn-danger stop-btn">STOP</button>
</header>

<main class="wrap">
  <div id="errBanner" class="banner-error" role="alert">Connection lost. Reconnecting to ESP32...</div>

  <section class="telemetry" aria-label="Live telemetry">
    <div class="stat"><div class="stat-label">RPM</div><div id="tRpm" class="stat-val">0.0</div></div>
    <div class="stat"><div class="stat-label">Target</div><div id="tTarget" class="stat-val">0.0</div></div>
    <div class="stat"><div class="stat-label">PWM</div><div id="tPwm" class="stat-val">0</div></div>
    <div class="stat"><div class="stat-label">Dist cm</div><div id="tDist" class="stat-val">--</div></div>
    <div class="stat"><div class="stat-label">Ticks</div><div id="tTicks" class="stat-val">0</div></div>
  </section>

  <nav class="tabs" aria-label="Control sections">
    <button id="tabRcBtn" type="button" class="btn-active">RC</button>
    <button id="tabDriveBtn" type="button">Drive</button>
    <button id="tabTuneBtn" type="button">Tune PID</button>
  </nav>

  <section id="panelRc" class="tab-panel active">
    <div class="card">
      <div class="card-head">
        <h2 class="card-title">RC Transmitter (PID Speed)</h2>
        <span id="rcSafetyTag" class="readout">Safety OFF</span>
      </div>
      <div class="rc-grid">
        <div class="stick-box">
          <div class="stick-head">
            <span>Throttle</span>
            <span id="rcThrottleReadout" class="readout">0 RPM</span>
          </div>
          <div class="stick-ends"><span id="rcMaxTopLabel">+600</span><span>FWD</span></div>
          <div id="rcThrottleTrack" class="v-track" role="slider" tabindex="0" aria-label="RC Throttle RPM" aria-valuemin="-600" aria-valuemax="600" aria-valuenow="0">
            <div class="v-center-mark"></div>
            <div id="rcThrottleThumb" class="v-thumb"></div>
          </div>
          <div class="stick-ends"><span id="rcMaxBotLabel">-600</span><span>REV</span></div>
        </div>

        <div class="stick-box">
          <div class="stick-head">
            <span>Steering</span>
            <span id="rcSteerReadout" class="readout">0 (90 deg)</span>
          </div>
          <div class="h-track-wrap">
            <div class="stick-ends"><span>LEFT (-6)</span><span>CENTER</span><span>RIGHT (+6)</span></div>
            <div id="rcSteerTrack" class="h-track" role="slider" tabindex="0" aria-label="RC Steering" aria-valuemin="-6" aria-valuemax="6" aria-valuenow="0">
              <div class="h-center-mark"></div>
              <div id="rcSteerThumb" class="h-thumb"></div>
            </div>
            <p class="hint">Use both thumbs together. Steering springs back to center on release.</p>
          </div>
        </div>
      </div>

      <div class="rc-opts">
        <div class="rc-limit-row" role="group" aria-label="Throttle speed limit">
          <button type="button" data-rclimit="200">200 RPM</button>
          <button type="button" data-rclimit="400">400 RPM</button>
          <button type="button" data-rclimit="600" class="btn-active">600 RPM</button>
        </div>
        <button id="rcSpringBtn" type="button" class="btn-active">Spring Return Throttle: ON</button>
      </div>
    </div>
  </section>

  <section id="panelDrive" class="tab-panel">
    <div class="card">
      <div class="card-head">
        <h2 class="card-title">Throttle</h2>
        <span id="throttleLabel" class="readout">0 RPM</span>
      </div>
      <div class="seg" role="group" aria-label="Drive mode">
        <button id="modePidBtn" type="button" class="btn-active">PID Speed (RPM)</button>
        <button id="modePwmBtn" type="button">Raw PWM</button>
      </div>
      <label for="throttleSlider" class="hint">Drag to set speed or PWM; tap 0 to stop</label>
      <input id="throttleSlider" type="range" min="-600" max="600" step="10" value="0">
      <div id="quickThrottle" class="quick-row"></div>
    </div>

    <div class="card">
      <div class="card-head">
        <h2 class="card-title">Steering Servo</h2>
        <span id="servoLabel" class="readout">90 deg (0)</span>
      </div>
      <input id="servoSlider" type="range" min="-6" max="6" step="1" value="0" aria-label="Steering angle">
      <div class="steer-row">
        <button type="button" data-servo="-6">Left (-6)</button>
        <button type="button" data-servo="0">Center (0)</button>
        <button type="button" data-servo="6">Right (+6)</button>
      </div>
    </div>

    <div class="card">
      <div class="card-head">
        <h2 class="card-title">Move Distance</h2>
        <span id="modeBadge" class="readout">STOPPED</span>
      </div>
      <div class="move-row">
        <div class="field">
          <label for="moveCm">Distance (cm)</label>
          <input id="moveCm" type="number" step="5" value="50">
        </div>
        <div class="field">
          <label for="moveRpm">Speed (RPM)</label>
          <input id="moveRpm" type="number" min="10" max="600" step="10" value="60">
        </div>
        <button id="moveGoBtn" type="button" class="btn-primary">Go</button>
      </div>
      <button id="resetTicksBtn" type="button">Reset Encoder Ticks</button>
    </div>

    <div class="card">
      <div class="card-head">
        <h2 class="card-title">Lights &amp; Safety</h2>
        <span id="blockBadge" class="readout">Path Clear</span>
      </div>
      <div class="toggle-grid">
        <button id="ledLeftBtn" type="button">Left LED</button>
        <button id="ledFrontBtn" type="button">Front LED</button>
        <button id="ledRightBtn" type="button">Right LED</button>
      </div>
      <button id="safetyBtn" type="button">Obstacle Safety (20 cm): OFF</button>
    </div>
  </section>

  <section id="panelTune" class="tab-panel">
    <div class="card">
      <div class="card-head">
        <h2 class="card-title">Live Speed Response</h2>
        <div class="legend">
          <span><i class="swatch" style="background:var(--accent)"></i>Target</span>
          <span><i class="swatch" style="background:var(--chart-actual)"></i>Actual</span>
        </div>
      </div>
      <canvas id="pidChart" width="600" height="220"></canvas>
      <div class="quick-row">
        <button type="button" data-step="pwm:120">PWM 120</button>
        <button type="button" data-step="pwm:200">PWM 200</button>
        <button type="button" data-step="rpm:150">150 RPM</button>
        <button type="button" data-step="rpm:350">350 RPM</button>
        <button type="button" data-step="stop" class="btn-danger">STOP</button>
      </div>
      <p class="hint">1. Test Raw PWM first to find the lowest PWM that keeps the wheel spinning. 2. Set PWM Min Run and Kf, then tune Kp and Ki.</p>
    </div>

    <div class="card">
      <div class="card-head">
        <h2 class="card-title">PID &amp; Feedforward Gains</h2>
      </div>
      <div class="pid-grid">
        <div class="field"><label for="cfgMinPwm">PWM Min Run</label><input id="cfgMinPwm" type="number" step="5" min="0" max="200"></div>
        <div class="field"><label for="cfgKf">Kf (PWM / RPM)</label><input id="cfgKf" type="number" step="0.01" min="0" max="5"></div>
        <div class="field"><label for="cfgKp">Kp</label><input id="cfgKp" type="number" step="0.05" min="0" max="10"></div>
        <div class="field"><label for="cfgKi">Ki</label><input id="cfgKi" type="number" step="0.05" min="0" max="10"></div>
        <div class="field"><label for="cfgAlpha">EMA Alpha (0.1-1.0)</label><input id="cfgAlpha" type="number" step="0.05" min="0.1" max="1"></div>
        <div class="field"><label for="cfgAccel">Accel (RPM/s)</label><input id="cfgAccel" type="number" step="25" min="20" max="3000"></div>
      </div>
      <div class="action-pair">
        <button id="applyGainsBtn" type="button" class="btn-primary">Apply Gains</button>
        <button id="copyCfgBtn" type="button">Copy C++ Config</button>
      </div>
    </div>
  </section>
</main>

<script>
(function () {
  var driveMode = "pid";
  var pollBusy = false;
  var gainsLoaded = false;
  var historyTarget = [];
  var historyActual = [];
  var maxPoints = 80;
  var throttleTimer = null;
  var servoTimer = null;
  var rcThrottleTimer = null;
  var rcSteerTimer = null;
  var ledState = { left: false, right: false, front: false };
  var safetyOn = false;
  var rcMaxRpm = 600;
  var rcSpringReturn = true;
  var rcCurrentRpm = 0;
  var rcCurrentSteer = 0;

  function $(id) { return document.getElementById(id); }

  function sendPost(url, params) {
    var body = new URLSearchParams(params).toString();
    return fetch(url, {
      method: "POST",
      headers: { "Content-Type": "application/x-www-form-urlencoded" },
      body: body
    }).then(function (r) {
      if (!r.ok) throw new Error("HTTP " + r.status);
      return r.json();
    });
  }

  function renderQuickButtons() {
    var container = $("quickThrottle");
    var values = driveMode === "pid" ? [-400, -200, 0, 200, 400] : [-200, -120, 0, 120, 200];
    container.innerHTML = "";
    values.forEach(function (v) {
      var btn = document.createElement("button");
      btn.type = "button";
      btn.textContent = v > 0 ? "+" + v : String(v);
      if (v === 0) btn.className = "btn-danger";
      btn.addEventListener("click", function () {
        $("throttleSlider").value = v;
        updateThrottleLabel(v);
        sendThrottle(v);
      });
      container.appendChild(btn);
    });
  }

  function updateThrottleLabel(v) {
    $("throttleLabel").textContent = driveMode === "pid" ? (v + " RPM") : ("PWM " + v);
  }

  function sendThrottle(v) {
    var val = Number(v);
    if (val === 0) {
      sendPost("/api/cmd", { type: "stop" }).catch(function () {});
    } else if (driveMode === "pid") {
      sendPost("/api/cmd", { type: "speed", rpm: val }).catch(function () {});
    } else {
      sendPost("/api/cmd", { type: "pwm", val: val }).catch(function () {});
    }
  }

  function setDriveMode(mode) {
    driveMode = mode;
    $("modePidBtn").classList.toggle("btn-active", mode === "pid");
    $("modePwmBtn").classList.toggle("btn-active", mode === "pwm");
    var slider = $("throttleSlider");
    if (mode === "pid") {
      slider.min = -600;
      slider.max = 600;
      slider.step = 10;
    } else {
      slider.min = -255;
      slider.max = 255;
      slider.step = 5;
    }
    slider.value = 0;
    updateThrottleLabel(0);
    renderQuickButtons();
  }

  function setTab(name) {
    var isRc = name === "rc";
    var isDrive = name === "drive";
    var isTune = name === "tune";
    $("tabRcBtn").classList.toggle("btn-active", isRc);
    $("tabDriveBtn").classList.toggle("btn-active", isDrive);
    $("tabTuneBtn").classList.toggle("btn-active", isTune);
    $("panelRc").classList.toggle("active", isRc);
    $("panelDrive").classList.toggle("active", isDrive);
    $("panelTune").classList.toggle("active", isTune);
    if (isRc) {
      setRcThrottleVisual(rcCurrentRpm);
      setRcSteerVisual(rcCurrentSteer);
    }
    if (isTune) drawChart();
  }

  function setRcThrottleVisual(rpm) {
    rcCurrentRpm = rpm;
    $("rcThrottleReadout").textContent = rpm + " RPM";
    var track = $("rcThrottleTrack");
    var thumb = $("rcThrottleThumb");
    var trackH = track.clientHeight || 240;
    var thumbH = thumb.offsetHeight || 52;
    var usable = (trackH - thumbH) / 2;
    var ratio = rcMaxRpm > 0 ? (rpm / rcMaxRpm) : 0;
    if (ratio > 1) ratio = 1;
    if (ratio < -1) ratio = -1;
    var topPx = (trackH / 2) - ratio * usable;
    thumb.style.top = topPx + "px";
    track.setAttribute("aria-valuenow", String(rpm));
  }

  function setRcSteerVisual(step) {
    rcCurrentSteer = step;
    $("rcSteerReadout").textContent = step + " (" + (90 - step * 10) + " deg)";
    var track = $("rcSteerTrack");
    var thumb = $("rcSteerThumb");
    var trackW = track.clientWidth || 200;
    var thumbW = thumb.offsetWidth || 52;
    var usable = (trackW - thumbW) / 2;
    var ratio = step / 6;
    if (ratio > 1) ratio = 1;
    if (ratio < -1) ratio = -1;
    var leftPx = (trackW / 2) + ratio * usable;
    thumb.style.left = leftPx + "px";
    track.setAttribute("aria-valuenow", String(step));
  }

  function sendRcThrottle(rpm) {
    if (rpm === 0) {
      sendPost("/api/cmd", { type: "stop" }).catch(function () {});
    } else {
      sendPost("/api/cmd", { type: "speed", rpm: rpm }).catch(function () {});
    }
  }

  function sendRcSteer(step) {
    $("servoSlider").value = step;
    $("servoLabel").textContent = (90 - step * 10) + " deg (" + step + ")";
    sendPost("/api/cmd", { type: "servo", angle: step }).catch(function () {});
  }

  function setupRcSticks() {
    var tTrack = $("rcThrottleTrack");
    var tPointerId = null;

    function updateThrottleFromEvent(e) {
      var rect = tTrack.getBoundingClientRect();
      var thumbH = $("rcThrottleThumb").offsetHeight || 52;
      var usable = Math.max(1, (rect.height - thumbH) / 2);
      var dy = (rect.top + rect.height / 2) - e.clientY;
      var norm = Math.max(-1, Math.min(1, dy / usable));
      var rpm = Math.round((norm * rcMaxRpm) / 10) * 10;
      if (Math.abs(rpm) <= 10) rpm = 0;
      setRcThrottleVisual(rpm);
      if (!rcThrottleTimer) {
        rcThrottleTimer = setTimeout(function () {
          rcThrottleTimer = null;
          sendRcThrottle(rcCurrentRpm);
        }, 70);
      }
    }

    tTrack.addEventListener("pointerdown", function (e) {
      e.preventDefault();
      tPointerId = e.pointerId;
      tTrack.setPointerCapture(e.pointerId);
      updateThrottleFromEvent(e);
    });
    tTrack.addEventListener("pointermove", function (e) {
      if (e.pointerId !== tPointerId) return;
      e.preventDefault();
      updateThrottleFromEvent(e);
    });
    function releaseThrottle(e) {
      if (e.pointerId !== tPointerId) return;
      tPointerId = null;
      clearTimeout(rcThrottleTimer);
      rcThrottleTimer = null;
      if (rcSpringReturn) {
        setRcThrottleVisual(0);
        sendPost("/api/cmd", { type: "stop" }).catch(function () {});
      } else {
        sendRcThrottle(rcCurrentRpm);
      }
    }
    tTrack.addEventListener("pointerup", releaseThrottle);
    tTrack.addEventListener("pointercancel", releaseThrottle);

    var sTrack = $("rcSteerTrack");
    var sPointerId = null;

    function updateSteerFromEvent(e) {
      var rect = sTrack.getBoundingClientRect();
      var thumbW = $("rcSteerThumb").offsetWidth || 52;
      var usable = Math.max(1, (rect.width - thumbW) / 2);
      var dx = e.clientX - (rect.left + rect.width / 2);
      var norm = Math.max(-1, Math.min(1, dx / usable));
      var step = Math.round(norm * 6);
      if (step !== rcCurrentSteer) {
        setRcSteerVisual(step);
        if (!rcSteerTimer) {
          rcSteerTimer = setTimeout(function () {
            rcSteerTimer = null;
            sendRcSteer(rcCurrentSteer);
          }, 60);
        }
      }
    }

    sTrack.addEventListener("pointerdown", function (e) {
      e.preventDefault();
      sPointerId = e.pointerId;
      sTrack.setPointerCapture(e.pointerId);
      updateSteerFromEvent(e);
    });
    sTrack.addEventListener("pointermove", function (e) {
      if (e.pointerId !== sPointerId) return;
      e.preventDefault();
      updateSteerFromEvent(e);
    });
    function releaseSteer(e) {
      if (e.pointerId !== sPointerId) return;
      sPointerId = null;
      clearTimeout(rcSteerTimer);
      rcSteerTimer = null;
      setRcSteerVisual(0);
      sendRcSteer(0);
    }
    sTrack.addEventListener("pointerup", releaseSteer);
    sTrack.addEventListener("pointercancel", releaseSteer);
  }

  function drawChart() {
    var canvas = $("pidChart");
    if (!canvas) return;
    var ctx = canvas.getContext("2d");
    var w = canvas.width;
    var h = canvas.height;
    ctx.clearRect(0, 0, w, h);

    var maxAbs = 80;
    var i;
    for (i = 0; i < historyTarget.length; i++) {
      maxAbs = Math.max(maxAbs, Math.abs(historyTarget[i]), Math.abs(historyActual[i]));
    }
    var stepUnit = maxAbs > 160 ? 50 : 20;
    maxAbs = Math.ceil(maxAbs / stepUnit) * stepUnit;

    ctx.strokeStyle = "#242a33";
    ctx.lineWidth = 1;
    for (i = -2; i <= 2; i++) {
      var gy = h / 2 - (i / 2) * (h * 0.42);
      ctx.beginPath();
      ctx.moveTo(0, gy);
      ctx.lineTo(w, gy);
      ctx.stroke();
    }

    ctx.fillStyle = "#8b949e";
    ctx.font = "12px sans-serif";
    ctx.fillText("+" + maxAbs, 6, 16);
    ctx.fillText("0", 6, h / 2 - 4);
    ctx.fillText("-" + maxAbs, 6, h - 6);

    function plotSeries(arr, color, dashed) {
      if (arr.length < 2) return;
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = 2.5;
      if (dashed) ctx.setLineDash([6, 4]);
      ctx.beginPath();
      for (var k = 0; k < arr.length; k++) {
        var x = (k / (maxPoints - 1)) * w;
        var y = h / 2 - (arr[k] / maxAbs) * (h * 0.42);
        if (k === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    }

    plotSeries(historyTarget, "#f59e0b", true);
    plotSeries(historyActual, "#38bdf8", false);
  }

  function updateUI(s) {
    $("connDot").classList.add("online");
    $("connText").textContent = "Online";
    $("errBanner").classList.remove("show");

    $("tRpm").textContent = Number(s.rpm).toFixed(1);
    $("tTarget").textContent = Number(s.target).toFixed(1);
    $("tPwm").textContent = String(s.pwm);
    $("tDist").textContent = s.dist < 0 ? "--" : String(s.dist);
    $("tTicks").textContent = String(s.ticks);

    var modes = ["STOPPED", "RAW PWM", "SPEED PID", "MOVE CM"];
    $("modeBadge").textContent = modes[s.mode] || "UNKNOWN";
    $("blockBadge").textContent = s.blocked ? "BLOCKED" : "Path Clear";
    $("blockBadge").style.color = s.blocked ? "#f87171" : "#f59e0b";

    ledState.left = !!s.leftLed;
    ledState.right = !!s.rightLed;
    ledState.front = !!s.frontLed;
    $("ledLeftBtn").classList.toggle("btn-active", ledState.left);
    $("ledRightBtn").classList.toggle("btn-active", ledState.right);
    $("ledFrontBtn").classList.toggle("btn-active", ledState.front);

    safetyOn = !!s.safety;
    $("safetyBtn").textContent = "Obstacle Safety (20 cm): " + (safetyOn ? "ON" : "OFF");
    $("safetyBtn").classList.toggle("btn-ok", safetyOn);
    $("rcSafetyTag").textContent = s.blocked ? "OBSTACLE STOP" : (safetyOn ? "Safety ON" : "Safety OFF");
    $("rcSafetyTag").style.color = s.blocked ? "#f87171" : (safetyOn ? "#4ade80" : "#f59e0b");

    if (!gainsLoaded && s.cfg) {
      $("cfgMinPwm").value = s.cfg.minPwm;
      $("cfgKf").value = s.cfg.kf;
      $("cfgKp").value = s.cfg.kp;
      $("cfgKi").value = s.cfg.ki;
      $("cfgAlpha").value = s.cfg.alpha;
      $("cfgAccel").value = s.cfg.accel;
      gainsLoaded = true;
    }

    historyTarget.push(Number(s.target));
    historyActual.push(Number(s.rpm));
    if (historyTarget.length > maxPoints) historyTarget.shift();
    if (historyActual.length > maxPoints) historyActual.shift();
    if ($("panelTune").classList.contains("active")) drawChart();
  }

  function pollStatus() {
    if (pollBusy) return;
    pollBusy = true;
    fetch("/api/status", { cache: "no-store" })
      .then(function (r) {
        if (!r.ok) throw new Error("HTTP " + r.status);
        return r.json();
      })
      .then(updateUI)
      .catch(function () {
        $("connDot").classList.remove("online");
        $("connText").textContent = "Offline";
        $("errBanner").classList.add("show");
      })
      .finally(function () {
        pollBusy = false;
      });
  }

  $("stopTopBtn").addEventListener("click", function () {
    clearTimeout(rcThrottleTimer);
    rcThrottleTimer = null;
    setRcThrottleVisual(0);
    $("throttleSlider").value = 0;
    updateThrottleLabel(0);
    sendPost("/api/cmd", { type: "stop" }).catch(function () {});
  });

  $("tabRcBtn").addEventListener("click", function () { setTab("rc"); });
  $("tabDriveBtn").addEventListener("click", function () { setTab("drive"); });
  $("tabTuneBtn").addEventListener("click", function () { setTab("tune"); });
  $("modePidBtn").addEventListener("click", function () { setDriveMode("pid"); });
  $("modePwmBtn").addEventListener("click", function () { setDriveMode("pwm"); });

  document.querySelectorAll("[data-rclimit]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      rcMaxRpm = Number(btn.getAttribute("data-rclimit"));
      document.querySelectorAll("[data-rclimit]").forEach(function (b) {
        b.classList.toggle("btn-active", b === btn);
      });
      $("rcMaxTopLabel").textContent = "+" + rcMaxRpm;
      $("rcMaxBotLabel").textContent = "-" + rcMaxRpm;
      $("rcThrottleTrack").setAttribute("aria-valuemin", String(-rcMaxRpm));
      $("rcThrottleTrack").setAttribute("aria-valuemax", String(rcMaxRpm));
      setRcThrottleVisual(0);
      sendPost("/api/cmd", { type: "stop" }).catch(function () {});
    });
  });

  $("rcSpringBtn").addEventListener("click", function () {
    rcSpringReturn = !rcSpringReturn;
    $("rcSpringBtn").textContent = "Spring Return Throttle: " + (rcSpringReturn ? "ON" : "OFF");
    $("rcSpringBtn").classList.toggle("btn-active", rcSpringReturn);
  });

  $("throttleSlider").addEventListener("input", function (e) {
    var v = e.target.value;
    updateThrottleLabel(v);
    clearTimeout(throttleTimer);
    throttleTimer = setTimeout(function () { sendThrottle(v); }, 60);
  });

  function sendServo(angle) {
    var a = Number(angle);
    $("servoSlider").value = a;
    $("servoLabel").textContent = (90 - a * 10) + " deg (" + a + ")";
    sendPost("/api/cmd", { type: "servo", angle: a }).catch(function () {});
  }

  $("servoSlider").addEventListener("input", function (e) {
    var a = Number(e.target.value);
    $("servoLabel").textContent = (90 - a * 10) + " deg (" + a + ")";
    clearTimeout(servoTimer);
    servoTimer = setTimeout(function () { sendServo(a); }, 60);
  });

  document.querySelectorAll("[data-servo]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      sendServo(btn.getAttribute("data-servo"));
    });
  });

  $("moveGoBtn").addEventListener("click", function () {
    sendPost("/api/cmd", {
      type: "move",
      cm: $("moveCm").value,
      rpm: $("moveRpm").value
    }).catch(function () {});
  });

  $("resetTicksBtn").addEventListener("click", function () {
    sendPost("/api/cmd", { type: "reset" }).catch(function () {});
  });

  function bindLed(btnId, which) {
    $(btnId).addEventListener("click", function () {
      var next = ledState[which] ? 0 : 1;
      sendPost("/api/cmd", { type: "led", which: which, on: next }).catch(function () {});
    });
  }
  bindLed("ledLeftBtn", "left");
  bindLed("ledRightBtn", "right");
  bindLed("ledFrontBtn", "front");

  $("safetyBtn").addEventListener("click", function () {
    sendPost("/api/cmd", { type: "safety", en: safetyOn ? 0 : 1 }).catch(function () {});
  });

  document.querySelectorAll("[data-step]").forEach(function (btn) {
    btn.addEventListener("click", function () {
      var spec = btn.getAttribute("data-step");
      if (spec === "stop") {
        sendPost("/api/cmd", { type: "stop" }).catch(function () {});
        return;
      }
      var parts = spec.split(":");
      if (parts[0] === "pwm") {
        sendPost("/api/cmd", { type: "pwm", val: parts[1] }).catch(function () {});
      } else if (parts[0] === "rpm") {
        sendPost("/api/cmd", { type: "speed", rpm: parts[1] }).catch(function () {});
      }
    });
  });

  $("applyGainsBtn").addEventListener("click", function () {
    var btn = $("applyGainsBtn");
    sendPost("/api/tune", {
      minPwm: $("cfgMinPwm").value,
      kf: $("cfgKf").value,
      kp: $("cfgKp").value,
      ki: $("cfgKi").value,
      alpha: $("cfgAlpha").value,
      accel: $("cfgAccel").value
    }).then(function () {
      btn.textContent = "Applied";
      setTimeout(function () { btn.textContent = "Apply Gains"; }, 1200);
    }).catch(function () {});
  });

  function toCFloat(v) {
    var s = String(v).trim();
    if (s.indexOf(".") === -1) s += ".0";
    return s + "f";
  }

  $("copyCfgBtn").addEventListener("click", function () {
    var text =
      "cfg.pwm_min_run = " + toCFloat($("cfgMinPwm").value) + ";\n" +
      "cfg.kf = " + toCFloat($("cfgKf").value) + ";\n" +
      "cfg.kp = " + toCFloat($("cfgKp").value) + ";\n" +
      "cfg.ki = " + toCFloat($("cfgKi").value) + ";\n" +
      "cfg.ema_alpha = " + toCFloat($("cfgAlpha").value) + ";\n" +
      "cfg.accel_rpm_per_sec = " + toCFloat($("cfgAccel").value) + ";";
    var btn = $("copyCfgBtn");
    if (navigator.clipboard && navigator.clipboard.writeText) {
      navigator.clipboard.writeText(text).then(function () {
        btn.textContent = "Copied";
        setTimeout(function () { btn.textContent = "Copy C++ Config"; }, 1200);
      }).catch(function () {
        window.prompt("Copy C++ config:", text);
      });
    } else {
      window.prompt("Copy C++ config:", text);
    }
  });

  setupRcSticks();
  setRcThrottleVisual(0);
  setRcSteerVisual(0);
  renderQuickButtons();
  pollStatus();
  setInterval(pollStatus, 150);
})();
</script>
</body>
</html>
)rawliteral";

#endif
