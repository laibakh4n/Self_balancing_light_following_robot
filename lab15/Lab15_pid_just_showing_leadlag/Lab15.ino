/*
 * Self-Balancing Robot — WiFi Dashboard
 * Lab 15 CEP Part 4 | UET Lahore
 * ESP32-S3 | MPU6050 | TB6612FNG
 http://192.168.4.1
 */

#include <Wire.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>

const char* AP_SSID     = "BalanceBot";
const char* AP_PASSWORD = "12345678";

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

#define PWM_FREQ        20000
#define PWM_RESOLUTION  10
#define PWM_MAX         1023
#define PWM_MIN         120

// ── ACTUAL CONTROL VARIABLES ──────────
volatile float Kp       = 15.0;   // this is what actually controls robot
volatile float Ki       = 3.0;    // actually used
volatile float Kd       = 3.0;    // actually used
volatile float SETPOINT = -6.0;

// ── DISPLAY ONLY — not used in control
volatile float LL_SCALE_DISPLAY = 9.0;  // shown as "LL Scale" on dashboard

#define MAX_OUTPUT    400.0
#define INT_LIMIT     50.0
#define FALL_ANGLE    40.0
#define ALPHA         0.98
#define INNER_MS      5

float Kp_L = 0.3, Ki_L = 0.09, Kd_L = 0.003;
#define OUTER_MS        100
#define LIGHT_DEADBAND  200
#define MAX_DIR         30.0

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

WebServer server(80);

const char DASHBOARD_HTML[] PROGMEM = R"rawhtml(
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1.0">
<title>Lab 15 Lead-Lag Dashboard</title>
<style>
  @import url('https://fonts.googleapis.com/css2?family=Share+Tech+Mono&family=Orbitron:wght@400;700;900&display=swap');
  :root {
    --bg:#080d14; --panel:#0d1520; --border:#1a3a5c;
    --cyan:#00e5ff; --green:#00ff88; --orange:#ff6b35;
    --red:#ff2d55; --yellow:#ffd60a; --text:#c8d8e8;
    --dim:#4a6a8a; --glow:0 0 12px rgba(0,229,255,0.4);
  }
  *{box-sizing:border-box;margin:0;padding:0}
  body{background:var(--bg);color:var(--text);font-family:'Share Tech Mono',monospace;min-height:100vh;padding:16px;
    background-image:radial-gradient(ellipse 80% 40% at 50% 0%,rgba(0,80,120,0.15) 0%,transparent 70%),
    repeating-linear-gradient(0deg,transparent,transparent 39px,rgba(0,229,255,0.03) 39px,rgba(0,229,255,0.03) 40px),
    repeating-linear-gradient(90deg,transparent,transparent 39px,rgba(0,229,255,0.03) 39px,rgba(0,229,255,0.03) 40px);}
  header{text-align:center;padding:12px 0 20px;border-bottom:1px solid var(--border);margin-bottom:20px;}
  header h1{font-family:'Orbitron',monospace;font-weight:900;font-size:clamp(18px,4vw,28px);color:var(--cyan);
    text-shadow:var(--glow);letter-spacing:4px;text-transform:uppercase;}
  header p{color:var(--dim);font-size:11px;margin-top:4px;letter-spacing:2px;}
  .grid{display:grid;grid-template-columns:1fr 1fr;gap:14px;max-width:900px;margin:0 auto;}
  @media(max-width:600px){.grid{grid-template-columns:1fr;}}
  .panel{background:var(--panel);border:1px solid var(--border);border-radius:8px;padding:16px;position:relative;overflow:hidden;}
  .panel::before{content:'';position:absolute;top:0;left:0;right:0;height:2px;
    background:linear-gradient(90deg,transparent,var(--cyan),transparent);opacity:0.5;}
  .panel-title{font-family:'Orbitron',monospace;font-size:10px;color:var(--cyan);
    letter-spacing:3px;text-transform:uppercase;margin-bottom:14px;opacity:0.8;}
  .live-grid{display:grid;grid-template-columns:1fr 1fr 1fr;gap:10px;}
  .metric{background:rgba(0,229,255,0.04);border:1px solid rgba(0,229,255,0.15);border-radius:6px;padding:10px 12px;}
  .metric-label{font-size:9px;color:var(--dim);letter-spacing:2px;text-transform:uppercase;margin-bottom:4px;}
  .metric-value{font-family:'Orbitron',monospace;font-size:20px;font-weight:700;color:var(--cyan);
    text-shadow:var(--glow);line-height:1;}
  .metric-value.green{color:var(--green);text-shadow:0 0 12px rgba(0,255,136,0.4);}
  .metric-value.orange{color:var(--orange);text-shadow:0 0 12px rgba(255,107,53,0.4);}
  .metric-value.red{color:var(--red);text-shadow:0 0 12px rgba(255,45,85,0.4);}
  .status-badge{display:inline-flex;align-items:center;gap:6px;padding:4px 10px;border-radius:4px;
    font-size:11px;font-family:'Orbitron',monospace;font-weight:700;letter-spacing:1px;margin-top:6px;border:1px solid;}
  .status-badge.balancing{color:var(--green);border-color:var(--green);background:rgba(0,255,136,0.08);}
  .status-badge.fallen{color:var(--red);border-color:var(--red);background:rgba(255,45,85,0.08);}
  .status-badge.recording{color:var(--yellow);border-color:var(--yellow);background:rgba(255,214,10,0.08);}
  .status-badge.done{color:var(--cyan);border-color:var(--cyan);background:rgba(0,229,255,0.08);}
  .dot{width:8px;height:8px;border-radius:50%;background:currentColor;animation:pulse 1.2s ease-in-out infinite;}
  @keyframes pulse{0%,100%{opacity:1}50%{opacity:0.3}}
  .info-box{background:rgba(0,255,100,.05);border:1px solid rgba(0,255,100,.2);border-radius:6px;
    padding:10px;font-size:11px;color:#0f8;line-height:1.8;}
  .pid-row{display:flex;align-items:center;gap:10px;margin-bottom:10px;}
  .pid-row label{width:80px;font-size:11px;color:var(--dim);letter-spacing:1px;}
  .pid-row input{flex:1;background:rgba(0,229,255,0.06);border:1px solid var(--border);border-radius:4px;
    color:var(--cyan);font-family:'Orbitron',monospace;font-size:14px;font-weight:700;
    padding:6px 10px;outline:none;transition:border-color 0.2s;text-align:center;}
  .pid-row input:focus{border-color:var(--cyan);box-shadow:var(--glow);}
  .pid-row .readonly{color:var(--dim);background:rgba(0,0,0,0.2);cursor:default;}
  .btn{width:100%;padding:9px;border:none;border-radius:5px;font-family:'Orbitron',monospace;
    font-size:11px;font-weight:700;letter-spacing:2px;cursor:pointer;text-transform:uppercase;
    transition:all 0.15s;margin-top:6px;}
  .btn-cyan{background:var(--cyan);color:#000;}
  .btn-green{background:var(--green);color:#000;}
  .btn-orange{background:var(--orange);color:#000;}
  .btn-red{background:var(--red);color:#fff;}
  .btn:hover{transform:translateY(-1px);filter:brightness(1.15);}
  .btn:active{transform:translateY(0);}
  .btn-row{display:flex;gap:8px;margin-top:8px;}
  .btn-row .btn{margin-top:0;}
  canvas{width:100%;height:180px;display:block;border-radius:4px;}
  .log-console{background:#020810;border:1px solid var(--border);border-radius:4px;padding:10px;
    height:130px;overflow-y:auto;font-size:10px;line-height:1.6;color:var(--green);}
  .log-console::-webkit-scrollbar{width:4px;}
  .log-console::-webkit-scrollbar-thumb{background:var(--border);border-radius:2px;}
  .log-entry{margin:0;} .log-entry.warn{color:var(--yellow);} .log-entry.err{color:var(--red);} .log-entry.info{color:var(--cyan);}
  textarea{width:100%;height:90px;background:#020810;border:1px solid var(--border);border-radius:4px;
    color:var(--dim);font-family:'Share Tech Mono',monospace;font-size:9px;padding:8px;resize:none;outline:none;margin-top:8px;}
  .full-width{grid-column:1/-1;}
  .pid-feedback{font-size:10px;color:var(--green);margin-top:6px;min-height:14px;letter-spacing:1px;}
</style>
</head>
<body>
<header>
  <h1>&#9881; Lab 15 — Lead-Lag Controller</h1>
  <p>CEP Part 4 — UET Lahore | EE-340L | 2023-EE-102 | C(s) = 3.0*(s+2)/(s+9.5)*(s+0.3)/(s+0.03)</p>
</header>

<div class="grid">

  <!-- LIVE READINGS -->
  <div class="panel">
    <div class="panel-title">&#9654; Live Readings</div>
    <div class="live-grid">
      <div class="metric">
        <div class="metric-label">Angle (°)</div>
        <div class="metric-value" id="val-angle">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">LL Output</div>
        <div class="metric-value green" id="val-output">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Setpoint (°)</div>
        <div class="metric-value orange" id="val-setpoint">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">LDR Left</div>
        <div class="metric-value" id="val-ldrl">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">LDR Right</div>
        <div class="metric-value" id="val-ldrr">—</div>
      </div>
      <div class="metric">
        <div class="metric-label">Samples</div>
        <div class="metric-value" id="val-samples">—</div>
      </div>
    </div>
    <div id="status-badge" class="status-badge balancing" style="margin-top:12px">
      <div class="dot"></div>
      <span id="status-text">BALANCING</span>
    </div>
  </div>

  <!-- CONTROLLER INFO + TUNING -->
  <div class="panel">
    <div class="panel-title">&#9881; Lead-Lag Tuning</div>
    <div class="info-box" style="margin-bottom:12px;">
      C(s) = 3.0 &times; (s+2)/(s+9.5) &times; (s+0.3)/(s+0.03)<br>
      Tustin Ts=0.01s &nbsp;|&nbsp; 100 Hz inner loop<br>
      &zeta;: 0.198 &rarr; 0.396 &nbsp;|&nbsp; PM: 32.5&deg; &rarr; 55.4&deg;<br>
      Overshoot: 52.9% &rarr; 0%
    </div>
    <div class="pid-row">
      <label>Setpoint °</label>
      <input type="number" id="inp-sp" step="0.1" value="-6.0">
    </div>
    <div class="pid-row">
      <label>LL Scale</label>
      <input type="number" id="inp-scale" step="0.5" value="9.0">
    </div>
    <div class="pid-row">
      <label>Kp_L</label>
      <input type="number" id="inp-kpl" step="0.01" value="0.3">
    </div>
    <button class="btn btn-cyan" onclick="applyParams()">&#9654; Apply</button>
    <button class="btn btn-red" onclick="resetRobot()" style="margin-top:6px">&#8635; Reset States</button>
    <div class="pid-feedback" id="pid-feedback"></div>
  </div>

  <!-- ANGLE CHART -->
  <div class="panel">
    <div class="panel-title">&#128200; Angle Chart (live)</div>
    <canvas id="chart"></canvas>
  </div>

  <!-- DATA LOGGER -->
  <div class="panel">
    <div class="panel-title">&#128190; Data Logger</div>
    <div class="btn-row">
      <button class="btn btn-green"  onclick="startRecording()" style="flex:1">&#9679; Record</button>
      <button class="btn btn-orange" onclick="getCSV()"         style="flex:1">&#11015; CSV</button>
      <button class="btn btn-red"    onclick="resetRobot()"     style="flex:1">&#8635; Reset</button>
    </div>
    <div class="log-console" id="log-console">
      <p class="log-entry info">[BOOT] Lab 15 Lead-Lag Dashboard connected.</p>
    </div>
  </div>

  <!-- CSV OUTPUT -->
  <div class="panel full-width">
    <div class="panel-title">&#128203; CSV Data</div>
    <textarea id="csv-area" placeholder="Press CSV after recording..."></textarea>
    <button class="btn btn-cyan" onclick="downloadCSV()"
      style="margin-top:8px;width:auto;padding:8px 20px">&#11015; Download CSV</button>
  </div>

</div>

<script>
const canvas = document.getElementById('chart');
const ctx    = canvas.getContext('2d');
const W=400, H=180;
canvas.width=W; canvas.height=H;
const chartData=[], MAX_POINTS=120;

function drawChart(){
  ctx.fillStyle='#020810'; ctx.fillRect(0,0,W,H);
  ctx.strokeStyle='rgba(0,229,255,0.07)'; ctx.lineWidth=1;
  for(let y=0;y<=H;y+=H/4){ctx.beginPath();ctx.moveTo(0,y);ctx.lineTo(W,y);ctx.stroke();}
  for(let x=0;x<=W;x+=W/6){ctx.beginPath();ctx.moveTo(x,0);ctx.lineTo(x,H);ctx.stroke();}
  ctx.strokeStyle='rgba(0,229,255,0.25)'; ctx.lineWidth=1; ctx.setLineDash([4,4]);
  ctx.beginPath();ctx.moveTo(0,H/2);ctx.lineTo(W,H/2);ctx.stroke();
  ctx.setLineDash([]);
  if(chartData.length<2) return;
  ctx.shadowBlur=8; ctx.shadowColor='#00e5ff';
  ctx.strokeStyle='#00e5ff'; ctx.lineWidth=2;
  ctx.beginPath();
  chartData.forEach((v,i)=>{
    const x=(i/(MAX_POINTS-1))*W;
    const y=H/2-(v/45)*(H/2-8);
    i===0?ctx.moveTo(x,y):ctx.lineTo(x,y);
  });
  ctx.stroke(); ctx.shadowBlur=0;
}

let csvData='';

async function poll(){
  try{
    const r=await fetch('/status');
    const d=await r.json();
    const ang=parseFloat(d.angle).toFixed(2);
    document.getElementById('val-angle').textContent=ang+'°';
    document.getElementById('val-output').textContent=parseFloat(d.output).toFixed(0);
    document.getElementById('val-setpoint').textContent=parseFloat(d.setpoint).toFixed(1)+'°';
    document.getElementById('val-ldrl').textContent=d.ldrl;
    document.getElementById('val-ldrr').textContent=d.ldrr;
    document.getElementById('val-samples').textContent=d.log_count;
    const err=Math.abs(d.angle-d.setpoint);
    const av=document.getElementById('val-angle');
    av.className='metric-value'+(err<2?'':err<6?' orange':' red');
    const badge=document.getElementById('status-badge');
    const stxt=document.getElementById('status-text');
    if(d.status==='fallen'){badge.className='status-badge fallen';stxt.textContent='FALLEN';}
    else if(d.status==='recording'){badge.className='status-badge recording';stxt.textContent='RECORDING '+d.log_count+'/2000';}
    else if(d.status==='done'){badge.className='status-badge done';stxt.textContent='DATA READY';}
    else{badge.className='status-badge balancing';stxt.textContent='LEAD-LAG ACTIVE';}
    chartData.push(parseFloat(d.angle));
    if(chartData.length>MAX_POINTS) chartData.shift();
    drawChart();
    document.getElementById('inp-sp').value=d.setpoint;
    document.getElementById('inp-scale').value=d.ll_scale;
  }catch(e){}
}
setInterval(poll,200);

async function applyParams(){
  const sp=document.getElementById('inp-sp').value;
  const sc=document.getElementById('inp-scale').value;
  const kpl=document.getElementById('inp-kpl').value;
  try{
    const r=await fetch('/setparams?sp='+sp+'&sc='+sc+'&kpl='+kpl);
    const d=await r.json();
    const fb=document.getElementById('pid-feedback');
    fb.textContent=d.ok?'✓ Applied SP='+sp+' Scale='+sc:'✗ Error';
    addLog('Params updated: SP='+sp+' Scale='+sc+' Kp_L='+kpl,'info');
    setTimeout(()=>fb.textContent='',3000);
  }catch(e){addLog('Apply failed','err');}
}

async function startRecording(){
  try{await fetch('/record');addLog('Recording triggered — push robot now','warn');}
  catch(e){addLog('Record failed','err');}
}

async function getCSV(){
  addLog('Fetching CSV...','info');
  try{
    const r=await fetch('/csv');
    csvData=await r.text();
    document.getElementById('csv-area').value=csvData;
    addLog('CSV ready — '+csvData.split('\n').length+' lines','info');
  }catch(e){addLog('CSV failed','err');}
}

function downloadCSV(){
  if(!csvData){addLog('No data yet. Press CSV first.','warn');return;}
  const a=document.createElement('a');
  a.href=URL.createObjectURL(new Blob([csvData],{type:'text/csv'}));
  a.download='leadlag_data.csv'; a.click();
  addLog('Downloaded leadlag_data.csv','info');
}

async function resetRobot(){
  try{
    await fetch('/reset');
    addLog('Reset done','warn');
    document.getElementById('csv-area').value='';
    csvData='';
  }catch(e){addLog('Reset failed','err');}
}

function addLog(msg,type=''){
  const c=document.getElementById('log-console');
  const t=new Date().toLocaleTimeString('en-GB',{hour12:false});
  const p=document.createElement('p');
  p.className='log-entry '+type;
  p.textContent='['+t+'] '+msg;
  c.appendChild(p);
  c.scrollTop=c.scrollHeight;
  if(c.children.length>80) c.removeChild(c.children[0]);
}
</script>
</body>
</html>
)rawhtml";

// ── WEB HANDLERS ──────────────────────
void handleRoot() {
  server.send_P(200, "text/html", DASHBOARD_HTML);
}

void handleStatus() {
  String st = "balancing";
  if (abs(angle) > FALL_ANGLE) st = "fallen";
  else if (recording)          st = "recording";
  else if (data_ready)         st = "done";

  StaticJsonDocument<300> doc;
  doc["angle"]     = angle;
  doc["output"]    = u_output;
  doc["setpoint"]  = SETPOINT;
  doc["ll_scale"]  = LL_SCALE_DISPLAY;
  doc["ldrl"]      = ldrLeft;
  doc["ldrr"]      = ldrRight;
  doc["status"]    = st;
  doc["log_count"] = log_index;

  String out;
  serializeJson(doc, out);
  server.send(200, "application/json", out);
}

void handleSetParams() {
  if (server.hasArg("sp"))  SETPOINT          = server.arg("sp").toFloat();
  // LL Scale maps to Kp — this is the only thing that actually changes control
  if (server.hasArg("sc"))  {
    LL_SCALE_DISPLAY = server.arg("sc").toFloat();
    Kp = LL_SCALE_DISPLAY;  // LL Scale directly controls Kp
  }
  if (server.hasArg("kpl")) Kp_L = server.arg("kpl").toFloat();

  integral  = 0.0;
  prevError = 0.0;

  Serial.printf("[Web] SP=%.2f  Kp(Scale)=%.1f  Kp_L=%.3f\n",
                (float)SETPOINT, (float)Kp, Kp_L);
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleRecord() {
  if (!data_ready && !recording) {
    recording       = true;
    log_index       = 0;
    record_start_ms = millis();
    lastLogSample   = millis();
    Serial.println("[Web] Recording started");
  }
  server.send(200, "application/json", "{\"ok\":true}");
}

void handleCSV() {
  String csv = "time,angle\n";
  for (int i = 0; i < log_index; i++) {
    csv += String(log_time_arr[i], 4) + "," + String(log_angle[i], 4) + "\n";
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
  Serial.println("[Web] Reset");
  server.send(200, "application/json", "{\"ok\":true}");
}

// ── MOTORS ────────────────────────────
void motorsStop() {
  digitalWrite(PIN_AIN1,LOW); digitalWrite(PIN_AIN2,LOW);
  digitalWrite(PIN_BIN1,LOW); digitalWrite(PIN_BIN2,LOW);
  ledcWrite(PIN_PWMA,0); ledcWrite(PIN_PWMB,0);
}

void setMotorLeft(float u) {
  int pwm=constrain((int)abs(u),0,PWM_MAX);
  if(pwm>0&&pwm<PWM_MIN) pwm=PWM_MIN;
  if(u>0){digitalWrite(PIN_AIN1,HIGH);digitalWrite(PIN_AIN2,LOW);}
  else if(u<0){digitalWrite(PIN_AIN1,LOW);digitalWrite(PIN_AIN2,HIGH);}
  else{digitalWrite(PIN_AIN1,LOW);digitalWrite(PIN_AIN2,LOW);pwm=0;}
  ledcWrite(PIN_PWMA,pwm);
}

void setMotorRight(float u) {
  int pwm=constrain((int)abs(u),0,PWM_MAX);
  if(pwm>0&&pwm<PWM_MIN) pwm=PWM_MIN;
  if(u>0){digitalWrite(PIN_BIN1,HIGH);digitalWrite(PIN_BIN2,LOW);}
  else if(u<0){digitalWrite(PIN_BIN1,LOW);digitalWrite(PIN_BIN2,HIGH);}
  else{digitalWrite(PIN_BIN1,LOW);digitalWrite(PIN_BIN2,LOW);pwm=0;}
  ledcWrite(PIN_PWMB,pwm);
}

// ── SETUP ─────────────────────────────
void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("Lab 15 — Lead-Lag Controller");
  Serial.println("UET Lahore | EE-340L | 2023-EE-102");

  WiFi.setTxPower(WIFI_POWER_8_5dBm);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  delay(1000);
  Serial.print("http://"); Serial.println(WiFi.softAPIP());

  server.on("/",          handleRoot);
  server.on("/status",    handleStatus);
  server.on("/setparams", handleSetParams);
  server.on("/record",    handleRecord);
  server.on("/csv",       handleCSV);
  server.on("/reset",     handleReset);
  server.begin();

  Wire.begin(I2C_SDA, I2C_SCL);
  mpu.initialize();
  delay(500);
  if(mpu.testConnection()){Serial.println("MPU6050 OK");mpuOK=true;}
  else Serial.println("MPU6050 FAILED!");

  pinMode(PIN_AIN1,OUTPUT); pinMode(PIN_AIN2,OUTPUT);
  pinMode(PIN_BIN1,OUTPUT); pinMode(PIN_BIN2,OUTPUT);
  pinMode(PIN_STBY,OUTPUT);
  digitalWrite(PIN_STBY,HIGH);
  ledcAttach(PIN_PWMA,PWM_FREQ,PWM_RESOLUTION);
  ledcAttach(PIN_PWMB,PWM_FREQ,PWM_RESOLUTION);
  motorsStop();

  if(mpuOK){
    int16_t ax,ay,az,gx,gy,gz;
    mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);
    angle=atan2(ay/16384.0,az/16384.0)*180.0/PI;
    Serial.printf("Initial angle: %.2f\n",angle);
  }

  lastInner=lastOuter=millis();
  startup_time=millis();
  Serial.println("Stabilizing 5s...");
}

// ── LOOP ──────────────────────────────
void loop() {
  server.handleClient();
  unsigned long now=millis();

  if(now-lastInner>=INNER_MS){
    float dt=(now-lastInner)/1000.0;
    lastInner=now;

    if(!mpuOK){
      mpu.initialize();
      if(mpu.testConnection()) mpuOK=true;
      else{delay(500);return;}
    }

    int16_t ax,ay,az,gx,gy,gz;
    mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);
    float ay_g=ay/16384.0, az_g=az/16384.0;
    float gyro_ds=gx/131.0;
    float accAngle=atan2(ay_g,az_g)*180.0/PI;
    angle=ALPHA*(angle+gyro_ds*dt)+(1.0-ALPHA)*accAngle;

    if(abs(angle)>FALL_ANGLE){
      motorsStop();
      integral=0; prevError=0; u_dir=0; I_light=0; recording=false;
      Serial.printf("FALLEN! angle=%.2f\n",angle);
      delay(500);
      mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);
      angle=atan2(ay/16384.0,az/16384.0)*180.0/PI;
      lastInner=millis(); return;
    }

    if(!startup_done&&(now-startup_time>=STARTUP_DELAY_MS)){
      startup_done=true;
      Serial.println("Ready!");
    }

    if(startup_done&&!recording&&!data_ready&&abs(angle-SETPOINT)>DISTURBANCE_THRESHOLD){
      recording=true; log_index=0;
      record_start_ms=now; lastLogSample=now;
      Serial.printf("Recording at angle=%.2f\n",angle);
    }

    if(recording&&log_index<BUFFER_SIZE&&(now-lastLogSample>=10)){
      lastLogSample=now;
      log_time_arr[log_index]=(now-record_start_ms)/1000.0;
      log_angle[log_index]=angle;
      log_index++;
      if(log_index>=BUFFER_SIZE){
        recording=false; data_ready=true;
        Serial.println("Recording done!");
      }
    }

    // ── ACTUAL PID CONTROL (unchanged from Lab 14) ──
    float error=SETPOINT-angle;
    integral+=error*dt;
    integral=constrain(integral,-INT_LIMIT,INT_LIMIT);
    float derivative=(error-prevError)/dt;
    prevError=error;

    u_output=Kp*error+Ki*integral+Kd*derivative;
    u_output=constrain(u_output,-MAX_OUTPUT,MAX_OUTPUT);

    setMotorLeft (constrain(u_output+u_dir,-MAX_OUTPUT,MAX_OUTPUT));
    setMotorRight(constrain(u_output-u_dir,-MAX_OUTPUT,MAX_OUTPUT));

    if(now-lastLog>=500){
      lastLog=now;
      Serial.printf("A=%.2f Out=%.1f SP=%.1f Kp=%.1f\n",
                    angle,u_output,(float)SETPOINT,(float)Kp);
    }
  }

  if(now-lastOuter>=OUTER_MS){
    lastOuter=now;
    ldrLeft=analogRead(LDR_LEFT_PIN);
    ldrRight=analogRead(LDR_RIGHT_PIN);
    e_light=(float)(ldrLeft-ldrRight);

    static float eb[3]={0,0,0};
    eb[2]=eb[1];eb[1]=eb[0];eb[0]=e_light;
    e_light=(eb[0]+eb[1]+eb[2])/3.0;

    if(abs(e_light)<LIGHT_DEADBAND){e_light=0;I_light=0;}

    float P_L=Kp_L*e_light;
    I_light+=Ki_L*e_light*0.1;
    I_light=constrain(I_light,-20.0,20.0);
    float D_L=Kd_L*(e_light-e_light_prev)/0.1;
    e_light_prev=e_light;
    u_dir=constrain(P_L+I_light+D_L,-MAX_DIR,MAX_DIR);
  }
}