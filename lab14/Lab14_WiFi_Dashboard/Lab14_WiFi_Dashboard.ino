/*
 * Self-Balancing Robot — WiFi Dashboard (ACCESS POINT MODE)
 * Lab 14 CEP Part 3 | UET Lahore
 * ESP32-S3 | MPU6050 | TB6612FNG
 *
 * HOW TO USE:
 *  1. Upload to ESP32-S3
 *  2. ESP32 creates its OWN WiFi hotspot automatically
 *  3. On your phone → Settings → WiFi → connect to "BalanceBot"
 *  4. Password: 12345678
 *  5. Open browser → go to http://192.168.4.1
 *  6. Dashboard opens!
 */

#include <Wire.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>   // Install: Arduino Library Manager → ArduinoJson by Benoit Blanchon

// ════════════════════════════════════════
//  ESP32 ACCESS POINT — its own hotspot
//  Connect your phone to this network
// ════════════════════════════════════════
const char* AP_SSID     = "BalanceBot";   // WiFi name your phone will see
const char* AP_PASSWORD = "12345678";     // must be 8+ characters

// ── PINS ──────────────────────────────
#define I2C_SDA   21
#define I2C_SCL   47
#define PIN_PWMA  11
#define PIN_AIN1  12
#define PIN_AIN2  13
#define PIN_PWMB  14
#define PIN_BIN1  10
#define PIN_BIN2   9
#define PIN_STBY   4
#define LDR_LEFT_PIN   5
#define LDR_RIGHT_PIN  6

// ── PWM ───────────────────────────────
#define PWM_FREQ        20000
#define PWM_RESOLUTION  10
#define PWM_MAX         1023
#define PWM_MIN         120

// ── BALANCE PID (editable via dashboard) ──
volatile float Kp = 15.0;
volatile float Ki = 3.0;
volatile float Kd = 3.0;
volatile float SETPOINT     = -6.0;
#define MAX_OUTPUT    400.0
#define INT_LIMIT     50.0
#define FALL_ANGLE    40.0
#define ALPHA         0.98
#define INNER_MS      5

// ── LIGHT PID ─────────────────────────
float Kp_L = 0.3, Ki_L = 0.09, Kd_L = 0.003;
#define OUTER_MS        100
#define LIGHT_DEADBAND  200
#define MAX_DIR         30.0

// ── DATA LOGGING ──────────────────────
#define BUFFER_SIZE            2000
#define DISTURBANCE_THRESHOLD  3.0
#define STARTUP_DELAY_MS       5000

float log_angle[BUFFER_SIZE];
float log_time_arr[BUFFER_SIZE];
int   log_index       = 0;
bool  recording       = false;
bool  data_ready      = false;
bool  startup_done    = false;
unsigned long startup_time    = 0;
unsigned long record_start_ms = 0;
unsigned long lastLogSample   = 0;

// ── GLOBALS ───────────────────────────
MPU6050 mpu;
float angle      = 0.0;
float integral   = 0.0;
float prevError  = 0.0;
float u_output   = 0.0;
bool  mpuOK      = false;
unsigned long lastInner = 0;
unsigned long lastOuter = 0;
unsigned long lastLog   = 0;

float e_light = 0, e_light_prev = 0, I_light = 0, u_dir = 0;
int   ldrLeft = 0, ldrRight = 0;

// ── WEB SERVER ────────────────────────
WebServer server(80);

// ════════════════════════════════════════
//  HTML DASHBOARD (served from flash)
// ════════════════════════════════════════
const char DASHBOARD_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>BalanceBot Dashboard</title>
<style>
  @import url('https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Orbitron:wght@400;700;900&display=swap');

  :root {
    --bg:      #080d14;
    --panel:   #0d1520;
    --border:  #1a3a5c;
    --cyan:    #00e5ff;
    --green:   #00ff88;
    --orange:  #ff6b35;
    --red:     #ff2d55;
    --yellow:  #ffd60a;
    --text:    #c8d8e8;
    --dim:     #4a6a8a;
    --glow:    0 0 12px rgba(0,229,255,0.4);
  }

  * { box-sizing: border-box; margin: 0; padding: 0; }

  body {
    background: var(--bg);
    color: var(--text);
    font-family: 'Share Tech Mono', monospace;
    min-height: 100vh;
    padding: 16px;
    background-image:
      radial-gradient(ellipse 80% 40% at 50% 0%, rgba(0,80,120,0.15) 0%, transparent 70%),
      repeating-linear-gradient(0deg, transparent, transparent 39px, rgba(0,229,255,0.03) 39px, rgba(0,229,255,0.03) 40px),
      repeating-linear-gradient(90deg, transparent, transparent 39px, rgba(0,229,255,0.03) 39px, rgba(0,229,255,0.03) 40px);
  }

  header {
    text-align: center;
    padding: 12px 0 20px;
    border-bottom: 1px solid var(--border);
    margin-bottom: 20px;
  }

  header h1 {
    font-family: 'Orbitron', monospace;
    font-weight: 900;
    font-size: clamp(18px, 4vw, 28px);
    color: var(--cyan);
    text-shadow: var(--glow);
    letter-spacing: 4px;
    text-transform: uppercase;
  }

  header p {
    color: var(--dim);
    font-size: 11px;
    margin-top: 4px;
    letter-spacing: 2px;
  }

  .grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 14px;
    max-width: 900px;
    margin: 0 auto;
  }

  @media (max-width: 600px) { .grid { grid-template-columns: 1fr; } }

  .panel {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 8px;
    padding: 16px;
    position: relative;
    overflow: hidden;
  }

  .panel::before {
    content: '';
    position: absolute;
    top: 0; left: 0; right: 0;
    height: 2px;
    background: linear-gradient(90deg, transparent, var(--cyan), transparent);
    opacity: 0.5;
  }

  .panel-title {
    font-family: 'Orbitron', monospace;
    font-size: 10px;
    color: var(--cyan);
    letter-spacing: 3px;
    text-transform: uppercase;
    margin-bottom: 14px;
    opacity: 0.8;
  }

  /* ── LIVE READINGS ── */
  .live-grid {
    display: grid;
    grid-template-columns: 1fr 1fr;
    gap: 10px;
  }

  .metric {
    background: rgba(0,229,255,0.04);
    border: 1px solid rgba(0,229,255,0.15);
    border-radius: 6px;
    padding: 10px 12px;
  }

  .metric-label {
    font-size: 9px;
    color: var(--dim);
    letter-spacing: 2px;
    text-transform: uppercase;
    margin-bottom: 4px;
  }

  .metric-value {
    font-family: 'Orbitron', monospace;
    font-size: 22px;
    font-weight: 700;
    color: var(--cyan);
    text-shadow: var(--glow);
    line-height: 1;
  }

  .metric-value.green  { color: var(--green); text-shadow: 0 0 12px rgba(0,255,136,0.4); }
  .metric-value.orange { color: var(--orange); text-shadow: 0 0 12px rgba(255,107,53,0.4); }
  .metric-value.red    { color: var(--red);    text-shadow: 0 0 12px rgba(255,45,85,0.4); }

  .status-badge {
    display: inline-flex;
    align-items: center;
    gap: 6px;
    padding: 4px 10px;
    border-radius: 4px;
    font-size: 11px;
    font-family: 'Orbitron', monospace;
    font-weight: 700;
    letter-spacing: 1px;
    margin-top: 6px;
    border: 1px solid;
  }

  .status-badge.balancing  { color: var(--green);  border-color: var(--green);  background: rgba(0,255,136,0.08); }
  .status-badge.fallen     { color: var(--red);    border-color: var(--red);    background: rgba(255,45,85,0.08); }
  .status-badge.recording  { color: var(--yellow); border-color: var(--yellow); background: rgba(255,214,10,0.08); }
  .status-badge.done       { color: var(--cyan);   border-color: var(--cyan);   background: rgba(0,229,255,0.08); }

  .dot { width: 8px; height: 8px; border-radius: 50%; background: currentColor; animation: pulse 1.2s ease-in-out infinite; }
  @keyframes pulse { 0%,100%{opacity:1} 50%{opacity:0.3} }

  /* ── PID TUNING ── */
  .pid-row {
    display: flex;
    align-items: center;
    gap: 10px;
    margin-bottom: 10px;
  }

  .pid-row label {
    width: 60px;
    font-size: 11px;
    color: var(--dim);
    letter-spacing: 1px;
  }

  .pid-row input {
    flex: 1;
    background: rgba(0,229,255,0.06);
    border: 1px solid var(--border);
    border-radius: 4px;
    color: var(--cyan);
    font-family: 'Orbitron', monospace;
    font-size: 14px;
    font-weight: 700;
    padding: 6px 10px;
    outline: none;
    transition: border-color 0.2s;
    text-align: center;
  }

  .pid-row input:focus { border-color: var(--cyan); box-shadow: var(--glow); }

  .btn {
    width: 100%;
    padding: 9px;
    border: none;
    border-radius: 5px;
    font-family: 'Orbitron', monospace;
    font-size: 11px;
    font-weight: 700;
    letter-spacing: 2px;
    cursor: pointer;
    text-transform: uppercase;
    transition: all 0.15s;
    margin-top: 6px;
  }

  .btn-cyan   { background: var(--cyan);   color: #000; }
  .btn-green  { background: var(--green);  color: #000; }
  .btn-orange { background: var(--orange); color: #000; }
  .btn-red    { background: var(--red);    color: #fff; }

  .btn:hover  { transform: translateY(-1px); filter: brightness(1.15); }
  .btn:active { transform: translateY(0); }

  .btn-row { display: flex; gap: 8px; margin-top: 8px; }
  .btn-row .btn { margin-top: 0; }

  /* ── CHART ── */
  canvas {
    width: 100%;
    height: 180px;
    display: block;
    border-radius: 4px;
  }

  /* ── LOG CONSOLE ── */
  .log-console {
    background: #020810;
    border: 1px solid var(--border);
    border-radius: 4px;
    padding: 10px;
    height: 130px;
    overflow-y: auto;
    font-size: 10px;
    line-height: 1.6;
    color: var(--green);
  }

  .log-console::-webkit-scrollbar { width: 4px; }
  .log-console::-webkit-scrollbar-track { background: transparent; }
  .log-console::-webkit-scrollbar-thumb { background: var(--border); border-radius: 2px; }

  .log-entry { margin: 0; }
  .log-entry.warn { color: var(--yellow); }
  .log-entry.err  { color: var(--red); }
  .log-entry.info { color: var(--cyan); }

  /* ── CSV ── */
  textarea {
    width: 100%;
    height: 90px;
    background: #020810;
    border: 1px solid var(--border);
    border-radius: 4px;
    color: var(--dim);
    font-family: 'Share Tech Mono', monospace;
    font-size: 9px;
    padding: 8px;
    resize: none;
    outline: none;
    margin-top: 8px;
  }

  .full-width { grid-column: 1 / -1; }

  .pid-feedback {
    font-size: 10px;
    color: var(--green);
    margin-top: 6px;
    min-height: 14px;
    letter-spacing: 1px;
  }
</style>
</head>
<body>

<header>
  <h1>⚡ BalanceBot Dashboard</h1>
  <p>Lab 14 CEP — UET Lahore | Self-Balancing Robot Control</p>
</header>

<div class="grid">

  <!-- LIVE READINGS -->
  <div class="panel">
    <div class="panel-title">▶ Live Readings</div>
    <div class="live-grid">
      <div class="metric">
        <div class="metric-label">Angle (°)</div>
        <div class="metric-value" id="val-angle">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Output</div>
        <div class="metric-value green" id="val-output">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Setpoint (°)</div>
        <div class="metric-value orange" id="val-setpoint">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Integral</div>
        <div class="metric-value" id="val-integral">—</div>
      </div>
    </div>
    <div id="status-badge" class="status-badge balancing" style="margin-top:12px">
      <div class="dot"></div>
      <span id="status-text">BALANCING</span>
    </div>
  </div>

  <!-- PID TUNING -->
  <div class="panel">
    <div class="panel-title">⚙ PID Tuning</div>
    <div class="pid-row"><label>Kp</label><input type="number" id="inp-kp" step="0.5" value="15.0"></div>
    <div class="pid-row"><label>Ki</label><input type="number" id="inp-ki" step="0.1" value="3.0"></div>
    <div class="pid-row"><label>Kd</label><input type="number" id="inp-kd" step="0.1" value="3.0"></div>
    <div class="pid-row"><label>Target °</label><input type="number" id="inp-sp" step="0.1" value="-6.0"></div>
    <button class="btn btn-cyan" onclick="applyPID()">✓ Apply PID</button>
    <div class="pid-feedback" id="pid-feedback"></div>
  </div>

  <!-- ANGLE CHART -->
  <div class="panel">
    <div class="panel-title">📈 Angle Chart (live)</div>
    <canvas id="chart"></canvas>
  </div>

  <!-- DATA LOGGER -->
  <div class="panel">
    <div class="panel-title">💾 Data Logger</div>
    <div class="btn-row">
      <button class="btn btn-green"  onclick="startRecording()" style="flex:1">● Record</button>
      <button class="btn btn-orange" onclick="getCSV()"         style="flex:1">⬇ CSV</button>
      <button class="btn btn-red"    onclick="resetRobot()"     style="flex:1">↺ Reset</button>
    </div>
    <div class="log-console" id="log-console">
      <p class="log-entry info">[BOOT] Dashboard connected.</p>
    </div>
  </div>

  <!-- CSV OUTPUT -->
  <div class="panel full-width">
    <div class="panel-title">📋 CSV Data (copy → save as robot_data.csv)</div>
    <textarea id="csv-area" placeholder="Press 'CSV' after recording to fetch data..."></textarea>
    <button class="btn btn-cyan" onclick="downloadCSV()" style="margin-top:8px;width:auto;padding:8px 20px">⬇ Download CSV</button>
  </div>

</div>

<script>
// ── CHART ──────────────────────────────
const canvas  = document.getElementById('chart');
const ctx     = canvas.getContext('2d');
const W = 400, H = 180;
canvas.width  = W;
canvas.height = H;

const chartData = [];
const MAX_POINTS = 120;

function drawChart() {
  ctx.fillStyle = '#020810';
  ctx.fillRect(0, 0, W, H);

  // Grid
  ctx.strokeStyle = 'rgba(0,229,255,0.07)';
  ctx.lineWidth = 1;
  for (let y = 0; y <= H; y += H/4) {
    ctx.beginPath(); ctx.moveTo(0,y); ctx.lineTo(W,y); ctx.stroke();
  }
  for (let x = 0; x <= W; x += W/6) {
    ctx.beginPath(); ctx.moveTo(x,0); ctx.lineTo(x,H); ctx.stroke();
  }

  // Zero line
  ctx.strokeStyle = 'rgba(0,229,255,0.25)';
  ctx.lineWidth = 1;
  ctx.setLineDash([4,4]);
  ctx.beginPath(); ctx.moveTo(0,H/2); ctx.lineTo(W,H/2); ctx.stroke();
  ctx.setLineDash([]);

  if (chartData.length < 2) return;

  // Glow
  ctx.shadowBlur = 8;
  ctx.shadowColor = '#00e5ff';
  ctx.strokeStyle = '#00e5ff';
  ctx.lineWidth = 2;
  ctx.beginPath();
  chartData.forEach((v, i) => {
    const x = (i / (MAX_POINTS - 1)) * W;
    const y = H/2 - (v / 45) * (H/2 - 8);
    i === 0 ? ctx.moveTo(x,y) : ctx.lineTo(x,y);
  });
  ctx.stroke();
  ctx.shadowBlur = 0;
}

// ── LIVE POLLING ───────────────────────
let csvData = '';

async function poll() {
  try {
    const r = await fetch('/status');
    const d = await r.json();

    // Update metrics
    const ang = parseFloat(d.angle).toFixed(2);
    document.getElementById('val-angle').textContent    = ang + '°';
    document.getElementById('val-output').textContent   = parseFloat(d.output).toFixed(0);
    document.getElementById('val-setpoint').textContent = parseFloat(d.setpoint).toFixed(1) + '°';
    document.getElementById('val-integral').textContent = parseFloat(d.integral).toFixed(1);

    // Color angle by how far from setpoint
    const err = Math.abs(d.angle - d.setpoint);
    const av  = document.getElementById('val-angle');
    av.className = 'metric-value' + (err < 2 ? '' : err < 6 ? ' orange' : ' red');

    // Status badge
    const badge = document.getElementById('status-badge');
    const stxt  = document.getElementById('status-text');
    if (d.status === 'fallen') {
      badge.className = 'status-badge fallen'; stxt.textContent = 'FALLEN';
    } else if (d.status === 'recording') {
      badge.className = 'status-badge recording'; stxt.textContent = 'RECORDING ' + d.log_count + '/2000';
    } else if (d.status === 'done') {
      badge.className = 'status-badge done'; stxt.textContent = 'DATA READY';
    } else {
      badge.className = 'status-badge balancing'; stxt.textContent = 'BALANCING';
    }

    // Chart
    chartData.push(parseFloat(d.angle));
    if (chartData.length > MAX_POINTS) chartData.shift();
    drawChart();

    // Sync PID inputs if changed server-side
    document.getElementById('inp-kp').value = d.kp;
    document.getElementById('inp-ki').value = d.ki;
    document.getElementById('inp-kd').value = d.kd;
    document.getElementById('inp-sp').value = d.setpoint;

  } catch(e) { /* silently retry */ }
}

setInterval(poll, 200);

// ── APPLY PID ──────────────────────────
async function applyPID() {
  const kp = document.getElementById('inp-kp').value;
  const ki = document.getElementById('inp-ki').value;
  const kd = document.getElementById('inp-kd').value;
  const sp = document.getElementById('inp-sp').value;

  try {
    const r = await fetch(`/setpid?kp=${kp}&ki=${ki}&kd=${kd}&sp=${sp}`);
    const d = await r.json();
    const fb = document.getElementById('pid-feedback');
    fb.textContent = d.ok ? `✓ Applied Kp=${kp} Ki=${ki} Kd=${kd} Sp=${sp}` : '✗ Error';
    addLog(`PID updated: Kp=${kp} Ki=${ki} Kd=${kd} Target=${sp}`, 'info');
    setTimeout(() => fb.textContent = '', 3000);
  } catch(e) { addLog('PID apply failed', 'err'); }
}

// ── START RECORDING ────────────────────
async function startRecording() {
  try {
    await fetch('/record');
    addLog('Recording triggered — push robot now', 'warn');
  } catch(e) { addLog('Record request failed', 'err'); }
}

// ── GET CSV ────────────────────────────
async function getCSV() {
  addLog('Fetching CSV data...', 'info');
  try {
    const r = await fetch('/csv');
    csvData = await r.text();
    document.getElementById('csv-area').value = csvData;
    addLog('CSV ready — ' + csvData.split('\n').length + ' lines', 'info');
  } catch(e) { addLog('CSV fetch failed', 'err'); }
}

// ── DOWNLOAD CSV ───────────────────────
function downloadCSV() {
  if (!csvData) { addLog('No CSV data yet. Press CSV first.', 'warn'); return; }
  const blob = new Blob([csvData], { type: 'text/csv' });
  const url  = URL.createObjectURL(blob);
  const a    = document.createElement('a');
  a.href     = url;
  a.download = 'robot_data.csv';
  a.click();
  URL.revokeObjectURL(url);
  addLog('Downloaded robot_data.csv', 'info');
}

// ── RESET ──────────────────────────────
async function resetRobot() {
  try {
    await fetch('/reset');
    addLog('Robot reset — 5s stabilize window started', 'warn');
    document.getElementById('csv-area').value = '';
    csvData = '';
  } catch(e) { addLog('Reset failed', 'err'); }
}

// ── LOG ────────────────────────────────
function addLog(msg, type='') {
  const c    = document.getElementById('log-console');
  const t    = new Date().toLocaleTimeString('en-GB', {hour12:false});
  const p    = document.createElement('p');
  p.className = 'log-entry ' + type;
  p.textContent = `[${t}] ${msg}`;
  c.appendChild(p);
  c.scrollTop = c.scrollHeight;
  if (c.children.length > 80) c.removeChild(c.children[0]);
}
</script>
</body>
</html>
)rawhtml";

// ════════════════════════════════════════
//  WEB SERVER HANDLERS
// ════════════════════════════════════════

void handleRoot() {
  server.send_P(200, "text/html", DASHBOARD_HTML);
}

void handleStatus() {
  String st = "balancing";
  if (abs(angle) > FALL_ANGLE)   st = "fallen";
  else if (recording)            st = "recording";
  else if (data_ready)           st = "done";

  StaticJsonDocument<256> doc;
  doc["angle"]     = angle;
  doc["output"]    = u_output;
  doc["integral"]  = integral;
  doc["setpoint"]  = SETPOINT;
  doc["kp"]        = Kp;
  doc["ki"]        = Ki;
  doc["kd"]        = Kd;
  doc["status"]    = st;
  doc["log_count"] = log_index;

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleSetPID() {
  if (server.hasArg("kp")) Kp = server.arg("kp").toFloat();
  if (server.hasArg("ki")) Ki = server.arg("ki").toFloat();
  if (server.hasArg("kd")) Kd = server.arg("kd").toFloat();
  if (server.hasArg("sp")) SETPOINT = server.arg("sp").toFloat();

  integral  = 0.0;
  prevError = 0.0;

  Serial.printf("[WiFi] PID updated: Kp=%.2f Ki=%.2f Kd=%.2f SP=%.2f\n", (float)Kp, (float)Ki, (float)Kd, (float)SETPOINT);
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleRecord() {
  if (!data_ready && !recording) {
    recording       = true;
    log_index       = 0;
    record_start_ms = millis();
    lastLogSample   = millis();
    Serial.println("[WiFi] Manual recording started");
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleCSV() {
  String csv = "time,angle\n";
  for (int i = 0; i < log_index; i++) {
    csv += String(log_time_arr[i], 4);
    csv += ",";
    csv += String(log_angle[i], 4);
    csv += "\n";
  }
  server.send(200, "text/csv", csv);
}

void handleReset() {
  recording    = false;
  data_ready   = false;
  startup_done = false;
  log_index    = 0;
  integral     = 0.0;
  prevError    = 0.0;
  startup_time = millis();
  Serial.println("[WiFi] Robot reset via dashboard");
  server.send(200, "application/json", "{\"ok\":true}");
}

// ════════════════════════════════════════
//  MOTORS
// ════════════════════════════════════════
void motorsStop() {
  digitalWrite(PIN_AIN1, LOW); digitalWrite(PIN_AIN2, LOW);
  digitalWrite(PIN_BIN1, LOW); digitalWrite(PIN_BIN2, LOW);
  ledcWrite(PIN_PWMA, 0);
  ledcWrite(PIN_PWMB, 0);
}

void setMotorLeft(float u) {
  int pwm = constrain((int)abs(u), 0, PWM_MAX);
  if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;
  if      (u > 0) { digitalWrite(PIN_AIN1, HIGH); digitalWrite(PIN_AIN2, LOW);  }
  else if (u < 0) { digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, HIGH); }
  else            { digitalWrite(PIN_AIN1, LOW);  digitalWrite(PIN_AIN2, LOW);  pwm = 0; }
  ledcWrite(PIN_PWMA, pwm);
}

void setMotorRight(float u) {
  int pwm = constrain((int)abs(u), 0, PWM_MAX);
  if (pwm > 0 && pwm < PWM_MIN) pwm = PWM_MIN;
  if      (u > 0) { digitalWrite(PIN_BIN1, HIGH); digitalWrite(PIN_BIN2, LOW);  }
  else if (u < 0) { digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, HIGH); }
  else            { digitalWrite(PIN_BIN1, LOW);  digitalWrite(PIN_BIN2, LOW);  pwm = 0; }
  ledcWrite(PIN_PWMB, pwm);
}

// ════════════════════════════════════════
//  SETUP
// ════════════════════════════════════════
void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("\n==================================");
  Serial.println("  Lab 14 — WiFi Balance Dashboard");
  Serial.println("==================================");

  // Reduce WiFi TX power to lower current draw on battery
  WiFi.setTxPower(WIFI_POWER_8_5dBm);  // reduce from default 20dBm

  // Start ESP32 as Access Point (its own hotspot)
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  delay(1000);  // give buck converter time to stabilize
  Serial.println("\n✓ ESP32 Access Point started!");
  Serial.printf("  Connect your phone to WiFi: \"%s\"\n", AP_SSID);
  Serial.printf("  Password: \"%s\"\n", AP_PASSWORD);
  Serial.print("  Then open browser: http://");
  Serial.println(WiFi.softAPIP());

  // Web server routes
  server.on("/",       handleRoot);
  server.on("/status", handleStatus);
  server.on("/setpid", handleSetPID);
  server.on("/record", handleRecord);
  server.on("/csv",    handleCSV);
  server.on("/reset",  handleReset);
  server.begin();
  Serial.println("  HTTP server started");

  // I2C + MPU6050
  Wire.begin(I2C_SDA, I2C_SCL);
  mpu.initialize();
  delay(500);
  if (mpu.testConnection()) {
    Serial.println("  MPU6050 OK");
    mpuOK = true;
  } else {
    Serial.println("  MPU6050 FAILED!");
  }

  // Motor pins
  pinMode(PIN_AIN1, OUTPUT); pinMode(PIN_AIN2, OUTPUT);
  pinMode(PIN_BIN1, OUTPUT); pinMode(PIN_BIN2, OUTPUT);
  pinMode(PIN_STBY, OUTPUT);
  digitalWrite(PIN_STBY, HIGH);

  ledcAttach(PIN_PWMA, PWM_FREQ, PWM_RESOLUTION);
  ledcAttach(PIN_PWMB, PWM_FREQ, PWM_RESOLUTION);
  motorsStop();

  // Initial angle
  if (mpuOK) {
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
    float ay_g = ay / 16384.0, az_g = az / 16384.0;
    angle = atan2(ay_g, az_g) * 180.0 / PI;
    Serial.printf("  Initial angle: %.2f°\n", angle);
  }

  lastInner    = millis();
  lastOuter    = millis();
  startup_time = millis();
  Serial.println("  Stabilizing 5s — do not push yet...");
  Serial.println("==================================");
}

// ════════════════════════════════════════
//  MAIN LOOP
// ════════════════════════════════════════
void loop() {
  // Handle WiFi clients (non-blocking)
  server.handleClient();

  unsigned long now = millis();

  // ── INNER LOOP 200Hz — balance ─────
  if (now - lastInner >= INNER_MS) {
    float dt = (now - lastInner) / 1000.0;
    lastInner = now;

    if (!mpuOK) {
      mpu.initialize();
      if (mpu.testConnection()) mpuOK = true;
      else { delay(500); return; }
    }

    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    float ay_g    = ay / 16384.0;
    float az_g    = az / 16384.0;
    float gyro_ds = gx / 131.0;

    float accAngle = atan2(ay_g, az_g) * 180.0 / PI;
    angle = ALPHA * (angle + gyro_ds * dt) + (1.0 - ALPHA) * accAngle;

    // Fall detection
    if (abs(angle) > FALL_ANGLE) {
      motorsStop();
      integral = 0.0; prevError = 0.0;
      u_dir = 0.0; I_light = 0.0;
      recording = false;
      Serial.printf("FALLEN! angle=%.2f\n", angle);
      delay(500);
      mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
      angle = atan2(ay/16384.0, az/16384.0) * 180.0 / PI;
      lastInner = millis(); return;
    }

    // Startup countdown
    if (!startup_done && (now - startup_time >= STARTUP_DELAY_MS)) {
      startup_done = true;
      Serial.println("Ready! Push robot to record disturbance.");
    }

    // Disturbance detection
    if (startup_done && !recording && !data_ready
        && abs(angle - SETPOINT) > DISTURBANCE_THRESHOLD) {
      recording       = true;
      log_index       = 0;
      record_start_ms = now;
      lastLogSample   = now;
      Serial.printf(">> Recording triggered at angle=%.2f\n", angle);
    }

    // Data logging 100Hz
    if (recording && log_index < BUFFER_SIZE && (now - lastLogSample >= 10)) {
      lastLogSample               = now;
      log_time_arr[log_index]     = (now - record_start_ms) / 1000.0;
      log_angle[log_index]        = angle;
      log_index++;

      if (log_index >= BUFFER_SIZE) {
        recording  = false;
        data_ready = true;
        Serial.println(">> Recording complete! Open dashboard → CSV");
      }
    }

    // Balance PID
    float error = SETPOINT - angle;
    integral += error * dt;
    integral  = constrain(integral, -INT_LIMIT, INT_LIMIT);
    float derivative = (error - prevError) / dt;
    prevError = error;

    u_output = Kp * error + Ki * integral + Kd * derivative;
    u_output = constrain(u_output, -MAX_OUTPUT, MAX_OUTPUT);

    float cmdLeft  = constrain(u_output + u_dir, -MAX_OUTPUT, MAX_OUTPUT);
    float cmdRight = constrain(u_output - u_dir, -MAX_OUTPUT, MAX_OUTPUT);

    setMotorLeft(cmdLeft);
    setMotorRight(cmdRight);

    // Serial status every 500ms
    if (now - lastLog >= 500) {
      lastLog = now;
      Serial.printf("angle=%.2f  output=%.1f  integral=%.2f\n", angle, u_output, integral);
    }
  }

  // ── OUTER LOOP 10Hz — light following ──
  if (now - lastOuter >= OUTER_MS) {
    lastOuter = now;
    ldrLeft   = analogRead(LDR_LEFT_PIN);
    ldrRight  = analogRead(LDR_RIGHT_PIN);
    e_light   = (float)(ldrLeft - ldrRight);

    static float e_buf[3] = {0, 0, 0};
    e_buf[2] = e_buf[1]; e_buf[1] = e_buf[0]; e_buf[0] = e_light;
    e_light  = (e_buf[0] + e_buf[1] + e_buf[2]) / 3.0;

    if (abs(e_light) < LIGHT_DEADBAND) { e_light = 0.0; I_light = 0.0; }

    const float dt_light = 0.1;
    float P_L = Kp_L * e_light;
    I_light  += Ki_L * e_light * dt_light;
    I_light   = constrain(I_light, -20.0, 20.0);
    float D_L = Kd_L * (e_light - e_light_prev) / dt_light;
    e_light_prev = e_light;
    u_dir = constrain(P_L + I_light + D_L, -MAX_DIR, MAX_DIR);
  }
}
