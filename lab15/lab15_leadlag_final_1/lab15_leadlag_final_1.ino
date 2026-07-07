/*
 * Self-Balancing Robot — Lab 15 CEP Part 4
 * Lead-Lag Controller Implementation
 * UET Lahore | EE-340L Control Systems Lab
 * 2023-EE-102 Laiba Khan
 */

#include <Wire.h>
#include <MPU6050.h>
#include <WiFi.h>
#include <WebServer.h>
#include <ArduinoJson.h>

const char* AP_SSID     = "BalanceBot";
const char* AP_PASSWORD = "12345678";
WebServer server(80);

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

// Lead-Lag coefficients — Tustin Ts=0.01s
const float b0 =  2.896506f;
const float b1 = -5.726979f;
const float b2 =  2.830645f;
const float a1 = -1.909008f;
const float a2 =  0.909035f;

float ll_e1=0, ll_e2=0, ll_u0=0, ll_u1=0, ll_u2=0;

// ── TUNE THESE TWO IF NOT BALANCING ──
volatile float SETPOINT  = -6.0f;   // more negative = leans back
volatile float LL_SCALE  = 10.0f;   // increase if motors don't move

#define MAX_OUTPUT   400.0
#define FALL_ANGLE    40.0
#define ALPHA          0.98
#define INNER_MS       10

float Kp_L=0.3, Ki_L=0.09, Kd_L=0.003;
#define OUTER_MS       100
#define LIGHT_DEADBAND 200
#define MAX_DIR         30.0

MPU6050 mpu;
float angle=0, u_output=0;
bool  mpuOK=false;
unsigned long lastInner=0, lastOuter=0, lastLog=0;
float e_light=0, e_light_prev=0, I_light=0, u_dir=0;
int   ldrLeft=0, ldrRight=0;

float leadLagStep(float error) {
  ll_u0 = b0*error + b1*ll_e1 + b2*ll_e2 - a1*ll_u1 - a2*ll_u2;
  ll_u0 = constrain(ll_u0, -MAX_OUTPUT, MAX_OUTPUT);
  ll_e2=ll_e1; ll_e1=error;
  ll_u2=ll_u1; ll_u1=ll_u0;
  return ll_u0 * LL_SCALE;
}

void resetLeadLag() { ll_e1=ll_e2=ll_u0=ll_u1=ll_u2=0; }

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

void handleRoot() {
  String html = R"rawhtml(
<!DOCTYPE html><html lang="en"><head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Lab 15 Lead-Lag</title>
<style>
*{box-sizing:border-box;margin:0;padding:0}
body{font-family:Arial;background:#080d14;color:#c8d8e8;padding:16px;max-width:500px;margin:auto}
h1{color:#00e5ff;text-align:center;font-size:18px;margin-bottom:12px}
.panel{background:#0d1520;border:1px solid #1a3a5c;border-radius:8px;padding:12px;margin-bottom:10px}
.ptitle{color:#00e5ff;font-size:10px;letter-spacing:2px;text-transform:uppercase;margin-bottom:10px}
.grid{display:grid;grid-template-columns:1fr 1fr 1fr;gap:6px;margin-bottom:8px}
.box{background:rgba(0,229,255,.04);border:1px solid rgba(0,229,255,.15);border-radius:6px;padding:8px;text-align:center}
.lbl{font-size:9px;color:#4a6a8a;text-transform:uppercase}
.val{font-size:18px;font-weight:700;color:#00e5ff}
.row{display:flex;align-items:center;gap:8px;margin-bottom:8px}
.row label{width:90px;font-size:12px;color:#aaa}
.row input{flex:1;background:#1a2a3a;border:1px solid #1a3a5c;border-radius:4px;padding:6px;color:#fff;font-size:13px;text-align:center}
.btn{width:100%;padding:10px;background:#00e5ff;color:#000;border:none;border-radius:6px;font-size:14px;font-weight:700;cursor:pointer;margin-top:6px}
.btn2{background:#ff2d55;color:#fff}
.dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:#00ff88;margin-right:5px}
</style></head><body>
<h1>&#9881; Lab 15 — Lead-Lag</h1>

<div class="panel">
<div class="ptitle">Live Telemetry</div>
<div class="grid">
  <div class="box"><div class="lbl">Angle°</div><div class="val" id="ta">—</div></div>
  <div class="box"><div class="lbl">LL Out</div><div class="val" id="to">—</div></div>
  <div class="box"><div class="lbl">Dir</div><div class="val" id="td">—</div></div>
  <div class="box"><div class="lbl">LDR L</div><div class="val" id="tl">—</div></div>
  <div class="box"><div class="lbl">LDR R</div><div class="val" id="tr">—</div></div>
  <div class="box"><div class="lbl">Scale</div><div class="val" id="ts">—</div></div>
</div>
<div style="font-size:11px"><span class="dot" id="dot"></span><span id="stxt">Connecting...</span></div>
</div>

<div class="panel">
<div class="ptitle">Tuning</div>
<div class="row"><label>Setpoint°</label><input id="sp" value="-6.0"></div>
<div class="row"><label>LL Scale</label><input id="sc" value="10.0"></div>
<div class="row"><label>Kp_L</label><input id="kpl" value="0.3"></div>
<button class="btn" onclick="upd()">Apply</button>
<button class="btn btn2" onclick="rst()" style="margin-top:6px">Reset States</button>
</div>

<script>
async function poll(){
  try{
    const d=await(await fetch('/status')).json();
    document.getElementById('ta').textContent=parseFloat(d.angle).toFixed(2);
    document.getElementById('to').textContent=parseFloat(d.output).toFixed(1);
    document.getElementById('td').textContent=parseFloat(d.dir).toFixed(1);
    document.getElementById('tl').textContent=d.lft;
    document.getElementById('tr').textContent=d.rgt;
    document.getElementById('ts').textContent=parseFloat(d.scale).toFixed(1);
    document.getElementById('stxt').textContent='Live';
    document.getElementById('dot').style.background='#00ff88';
  }catch(e){
    document.getElementById('stxt').textContent='No connection';
    document.getElementById('dot').style.background='#ff2d55';
  }
}
setInterval(poll,500); poll();
async function upd(){
  await fetch('/setparams?sp='+document.getElementById('sp').value
    +'&sc='+document.getElementById('sc').value
    +'&kpl='+document.getElementById('kpl').value);
  poll();
}
async function rst(){ await fetch('/reset'); poll(); }
</script>
</body></html>
)rawhtml";
  server.send(200,"text/html",html);
}

void handleStatus() {
  StaticJsonDocument<200> doc;
  doc["angle"]  = angle;
  doc["output"] = u_output;
  doc["dir"]    = u_dir;
  doc["lft"]    = ldrLeft;
  doc["rgt"]    = ldrRight;
  doc["scale"]  = (float)LL_SCALE;
  String out; serializeJson(doc,out);
  server.send(200,"application/json",out);
}

void handleSetParams() {
  if(server.hasArg("sp"))  SETPOINT = server.arg("sp").toFloat();
  if(server.hasArg("sc"))  LL_SCALE = constrain(server.arg("sc").toFloat(), 0.1f, 50.0f);
  if(server.hasArg("kpl")) Kp_L     = server.arg("kpl").toFloat();
  resetLeadLag();
  Serial.printf("[Web] SP=%.2f  Scale=%.1f  Kp_L=%.3f\n",(float)SETPOINT,(float)LL_SCALE,Kp_L);
  server.send(200,"application/json","{\"ok\":true}");
}

void handleReset() {
  resetLeadLag();
  I_light=0; u_dir=0;
  Serial.println("[Web] States reset");
  server.send(200,"application/json","{\"ok\":true}");
}

void setup() {
  Serial.begin(115200);
  delay(2000);
  Serial.println("Lab 15 — Lead-Lag Controller");
  Serial.printf("SETPOINT=%.1f  LL_SCALE=%.1f\n",(float)SETPOINT,(float)LL_SCALE);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);
  delay(500);
  Serial.print("http://"); Serial.println(WiFi.softAPIP());

  server.on("/",          handleRoot);
  server.on("/status",    handleStatus);
  server.on("/setparams", handleSetParams);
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
  analogReadResolution(12);

  if(mpuOK){
    int16_t ax,ay,az,gx,gy,gz;
    mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);
    angle=atan2(ay/16384.0,az/16384.0)*180.0/PI;
    Serial.printf("Initial angle: %.2f\n",angle);
  }

  resetLeadLag();
  lastInner=lastOuter=millis();
  Serial.println("Running...");
}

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
    float accAngle=atan2(ay_g,az_g)*180.0/PI;
    float gyro_ds=gx/131.0;
    angle=ALPHA*(angle+gyro_ds*dt)+(1.0-ALPHA)*accAngle;

    if(abs(angle)>FALL_ANGLE){
      motorsStop(); resetLeadLag();
      u_dir=0; I_light=0;
      Serial.printf("FALLEN! angle=%.2f\n",angle);
      delay(500);
      mpu.getMotion6(&ax,&ay,&az,&gx,&gy,&gz);
      angle=atan2(ay/16384.0,az/16384.0)*180.0/PI;
      lastInner=millis(); return;
    }

    float error=SETPOINT-angle;
    u_output=leadLagStep(error);
    u_output=constrain(u_output,-MAX_OUTPUT,MAX_OUTPUT);

    float cmdL=constrain(u_output+u_dir,-MAX_OUTPUT,MAX_OUTPUT);
    float cmdR=constrain(u_output-u_dir,-MAX_OUTPUT,MAX_OUTPUT);
    setMotorLeft(cmdL);
    setMotorRight(cmdR);

    if(now-lastLog>=500){
      lastLog=now;
      Serial.printf("A=%.2f LL=%.1f Sc=%.1f SP=%.1f\n",
        angle,u_output,(float)LL_SCALE,(float)SETPOINT);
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
    I_light=constrain(I_light,-20,20);
    float D_L=Kd_L*(e_light-e_light_prev)/0.1;
    e_light_prev=e_light;
    u_dir=constrain(P_L+I_light+D_L,-MAX_DIR,MAX_DIR);
  }
}