/**
 * KOTTA-mini V4 — Unified Residual PPO Inference, Drone Dual-Joystick UI & Calibration Firmware
 * ==============================================================================================
 * Works directly in BOTH PlatformIO (`src/main.cpp`) and Arduino IDE (`esp32_kotta_v4.ino`)!
 *
 * Features:
 *   1. On-Chip 50 Hz Residual PPO Neural Network (`kotta_rl_policy.h`, `[50->128->128->64->8]`,
 *      ~450 us/tick in ESP32 FPU, weights stored in `PROGMEM` Flash with 0 B heap usage).
 *   2. Drone Mode-2 Dual-Joystick Multi-Touch Phone Web App (`http://192.168.4.1` on AP
 *      `KOTTA-mini` / pass `kottamini`):
 *        - Left Thumbstick : X = Yaw Turn (`wz`), Y = Crouch / Tall Height (`height`)
 *        - Right Thumbstick: Y = Forward / Reverse (`vx`), X = Crab Strafe (`vy`)
 *        - 4 Unified RL Skills: Omni Walk, Active Spring/Push Stand, 4-Beat Crawl, 4-Bar Dance
 *        - 600 ms Wi-Fi Joystick Deadman Watchdog (smoothly stops walking on packet drop)
 *   3. Full 6-Axis MPU6050 (`0x68`) Complementary Attitude + Dynamic Linear Acceleration Filter
 *      with automatic boot detection (runs cleanly BOTH with and without an IMU installed!).
 *   4. Battery ADC (`GPIO 34`) Sag + IMU Vertical Impulse Downward-Press Load Estimator for
 *      cooperative O-ring suspension spring compliance, plus Stage 2 RasPi 3 `Serial1` bridge.
 *   5. SAFETY DEFAULT: Always boots into `MODE_CALIBRATE_ZERO` (`1500 us` + NVS sub-degree trims)
 *      so servos never jump unexpectedly during benchtop horn mounting!
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

#if __has_include("kotta_rl_policy.h")
  #include "kotta_rl_policy.h"
#else
  #include "src/kotta_rl_policy.h"
#endif

static constexpr uint8_t PIN_I2C_SDA  = 21;
static constexpr uint8_t PIN_I2C_SCL  = 22;
static constexpr uint8_t PIN_RPI_RX1  = 18;
static constexpr uint8_t PIN_RPI_TX1  = 19;
static constexpr uint8_t PIN_BAT_ADC  = 34;
static constexpr uint8_t PIN_LED      = 2;

static constexpr uint8_t PCA9685_ADDR = 0x40;
static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr float   PWM_FREQ_HZ  = 50.0f;

static constexpr float PULSE_CENTER_US = 1500.0f;
static constexpr float US_PER_DEG      = 1000.0f / 90.0f;
static constexpr float DEG_TO_RAD_F    = 0.0174532925f;
static constexpr float RAD_TO_DEG_F    = 57.2957795f;

// Exact Sim-to-Real hardware spline signs from urdf/kotta_mini_v3.urdf
static const float HW_SIGN[8] = {
  -1.0f, -1.0f, -1.0f, -1.0f,  // Ch 0..3: MG996R inverted -Z splines
  +1.0f, -1.0f, -1.0f, +1.0f   // Ch 4..7: SG90 TypeA (+1: FL,RR) & TypeB (-1: FR,RL)
};
static const float MIN_URDF_DEG[8] = {-45, -45, -45, -45, -40, -40, -40, -40};
static const float MAX_URDF_DEG[8] = {+45, +45, +45, +45, +50, +50, +50, +50};
static const float MAX_SLEW_DPS[8] = {353, 353, 353, 353, 545, 545, 545, 545};

enum OperatingMode : uint8_t {
  MODE_CALIBRATE_ZERO   = 0,  // Safe boot default: 0.0 deg (1500 us + NVS trim)
  MODE_RL_OMNI_WALK     = 1,  // Drone dual-joystick Omni Trot/Crab/Turn + Residual PPO
  MODE_RL_SPRING_STAND  = 2,  // Active O-ring Suspension Spring & Push-Recovery Stand
  MODE_RL_CRAWL         = 3,  // 4-Beat Rough-Ground Crawl + Residual PPO
  MODE_RL_DANCE         = 4,  // 4-Bar Expressive Quadruped Dance + Residual PPO
  MODE_OPENLOOP_TROT    = 5   // Pure base prior (rlGain = 0) for live A/B comparison
};

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDR);
Preferences prefs;
WebServer server(80);
kotta_rl::KottaRlController rlBrain;

// 6-Axis IMU & Battery/Load Proprioception State
bool  imuPresent       = false;
float gyroBiasRadS[3]  = {0.0f, 0.0f, 0.0f};
float projGrav[3]      = {0.0f, 0.0f, -1.0f};
float gyroRadS[3]      = {0.0f, 0.0f, 0.0f};
float accelDynMS2[3]   = {0.0f, 0.0f, 0.0f};
float imuRollDeg       = 0.0f;
float imuPitchDeg      = 0.0f;

float batVoltage       = 7.80f;
float batIdleBaselineV = 7.80f;
float emaDownLoadN     = 0.0f;
float virtualPressN    = 0.0f;  // Optional manual/UI test downward press load

// Control & Joystick State
OperatingMode currentMode = MODE_CALIBRATE_ZERO;
float joyCmd[4]           = {0.0f, 0.0f, 0.0f, 0.0f}; // [vx, vy, wz, height] in [-1, 1]
float smoothJoyCmd[4]     = {0.0f, 0.0f, 0.0f, 0.0f};
float rlGain              = 1.00f;
float gaitPhase           = 0.0f;

float trimDeg[8]          = {0, 0, 0, 0, 0, 0, 0, 0};
float smoothTargetDeg[8]  = {0, 0, 0, 0, 0, 0, 0, 0};
float slewDeg[8]          = {0, 0, 0, 0, 0, 0, 0, 0};
float lastResidual[8]     = {0, 0, 0, 0, 0, 0, 0, 0};

uint32_t lastTickMs       = 0;
uint32_t lastJoyUpdateMs  = 0;
uint32_t lastInferUs      = 0;
bool     joyStickActive   = false;

static inline float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static void writeServoUs(uint8_t ch, float pulseUs) {
  pulseUs = clampf(pulseUs, 550.0f, 2450.0f);
  uint16_t ticks = static_cast<uint16_t>((pulseUs / 20000.0f) * 4096.0f + 0.5f);
  pwm.setPWM(ch, 0, ticks);
}

static void probeAndInitMpu6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  if (Wire.endTransmission() != 0) {
    imuPresent = false;
    Serial.println("[IMU] No MPU6050 at 0x68 (Running cleanly in IMU-free fallback mode)");
    return;
  }
  // Wake up MPU6050
  Wire.beginTransmission(MPU6050_ADDR); Wire.write(0x6B); Wire.write(0x00); Wire.endTransmission();
  // DLPF = 44 Hz (0x03) to reject 50 Hz servo frame vibration
  Wire.beginTransmission(MPU6050_ADDR); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission();
  // Gyro ±500 deg/s (0x08 => 65.5 LSB / deg/s)
  Wire.beginTransmission(MPU6050_ADDR); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission();
  // Accel ±4g (0x08 => 8192 LSB / g)
  Wire.beginTransmission(MPU6050_ADDR); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission();
  delay(25);

  // Quick stationary gyro bias calibration (40 samples = 80 ms)
  float sumGx = 0.0f, sumGy = 0.0f, sumGz = 0.0f;
  int valid = 0;
  for (int i = 0; i < 40; ++i) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x43);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU6050_ADDR, static_cast<uint8_t>(6)) == 6) {
      int16_t gx = (Wire.read() << 8) | Wire.read();
      int16_t gy = (Wire.read() << 8) | Wire.read();
      int16_t gz = (Wire.read() << 8) | Wire.read();
      sumGx += (static_cast<float>(gx) / 65.5f) * DEG_TO_RAD_F;
      sumGy += (static_cast<float>(gy) / 65.5f) * DEG_TO_RAD_F;
      sumGz += (static_cast<float>(gz) / 65.5f) * DEG_TO_RAD_F;
      ++valid;
    }
    delay(2);
  }
  if (valid > 0) {
    gyroBiasRadS[0] = sumGx / valid;
    gyroBiasRadS[1] = sumGy / valid;
    gyroBiasRadS[2] = sumGz / valid;
  }
  imuPresent = true;
  projGrav[0] = 0.0f; projGrav[1] = 0.0f; projGrav[2] = -1.0f;
  Serial.println("[IMU] MPU6050 6-axis active @ 0x68 (44 Hz DLPF + gyro calibrated)");
}

static void updateSensors50Hz(float dt) {
  // 1. Battery voltage divider (100k / 47k -> scale ~ 3.128 * 3.3V / 4095)
  int rawAdc = analogRead(PIN_BAT_ADC);
  if (rawAdc > 400) {
    float vMeasured = static_cast<float>(rawAdc) * (3.30f / 4095.0f) * 3.128f;
    batVoltage = 0.85f * batVoltage + 0.15f * vMeasured;
    // Slow baseline tracks gradual battery discharge; sudden sag reflects extra load current
    if (vMeasured > batIdleBaselineV) {
      batIdleBaselineV = 0.96f * batIdleBaselineV + 0.04f * vMeasured;
    } else {
      batIdleBaselineV = 0.998f * batIdleBaselineV + 0.002f * vMeasured;
    }
  }
  float sagV = clampf(batIdleBaselineV - batVoltage, 0.0f, 0.80f);
  float sagLoadN = (sagV > 0.06f) ? (sagV - 0.06f) * 14.0f : 0.0f;

  // 2. Optional 6-Axis MPU6050 burst read (14 bytes: Accel[6] + Temp[2] + Gyro[6])
  if (imuPresent) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) == 0 && Wire.requestFrom(MPU6050_ADDR, static_cast<uint8_t>(14)) == 14) {
      int16_t axRaw = (Wire.read() << 8) | Wire.read();
      int16_t ayRaw = (Wire.read() << 8) | Wire.read();
      int16_t azRaw = (Wire.read() << 8) | Wire.read();
      Wire.read(); Wire.read(); // skip temperature
      int16_t gxRaw = (Wire.read() << 8) | Wire.read();
      int16_t gyRaw = (Wire.read() << 8) | Wire.read();
      int16_t gzRaw = (Wire.read() << 8) | Wire.read();

      // Proper acceleration in m/s^2 (+9.81 on +Z when flat upright)
      float axMS2 = (static_cast<float>(axRaw) / 8192.0f) * 9.81f;
      float ayMS2 = (static_cast<float>(ayRaw) / 8192.0f) * 9.81f;
      float azMS2 = (static_cast<float>(azRaw) / 8192.0f) * 9.81f;

      gyroRadS[0] = (static_cast<float>(gxRaw) / 65.5f) * DEG_TO_RAD_F - gyroBiasRadS[0];
      gyroRadS[1] = (static_cast<float>(gyRaw) / 65.5f) * DEG_TO_RAD_F - gyroBiasRadS[1];
      gyroRadS[2] = (static_cast<float>(gzRaw) / 65.5f) * DEG_TO_RAD_F - gyroBiasRadS[2];

      // Integrate projected gravity via body angular velocity: g_dot = -omega x g
      float gxPred = projGrav[0] - (gyroRadS[1] * projGrav[2] - gyroRadS[2] * projGrav[1]) * dt;
      float gyPred = projGrav[1] - (gyroRadS[2] * projGrav[0] - gyroRadS[0] * projGrav[2]) * dt;
      float gzPred = projGrav[2] - (gyroRadS[0] * projGrav[1] - gyroRadS[1] * projGrav[0]) * dt;

      // Normalize accelerometer gravity direction (-proper_accel) when near 1g
      float aNorm = sqrtf(axMS2 * axMS2 + ayMS2 * ayMS2 + azMS2 * azMS2);
      if (aNorm > 5.0f && aNorm < 15.0f) {
        float gxAcc = -axMS2 / aNorm;
        float gyAcc = -ayMS2 / aNorm;
        float gzAcc = -azMS2 / aNorm;
        projGrav[0] = 0.97f * gxPred + 0.03f * gxAcc;
        projGrav[1] = 0.97f * gyPred + 0.03f * gyAcc;
        projGrav[2] = 0.97f * gzPred + 0.03f * gzAcc;
      } else {
        projGrav[0] = gxPred; projGrav[1] = gyPred; projGrav[2] = gzPred;
      }
      float gNorm = sqrtf(projGrav[0] * projGrav[0] + projGrav[1] * projGrav[1] + projGrav[2] * projGrav[2]);
      if (gNorm > 1e-5f) {
        projGrav[0] /= gNorm; projGrav[1] /= gNorm; projGrav[2] /= gNorm;
      }

      // Gravity-cancelled dynamic linear body acceleration (0 at any static tilt!)
      accelDynMS2[0] = axMS2 + 9.81f * projGrav[0];
      accelDynMS2[1] = ayMS2 + 9.81f * projGrav[1];
      accelDynMS2[2] = azMS2 + 9.81f * projGrav[2];

      imuRollDeg  = atan2f(-projGrav[1], -projGrav[2]) * RAD_TO_DEG_F;
      imuPitchDeg = asinf(clampf(projGrav[0], -1.0f, 1.0f)) * RAD_TO_DEG_F;
    }
  } else {
    projGrav[0] = 0.0f; projGrav[1] = 0.0f; projGrav[2] = -1.0f;
    gyroRadS[0] = 0.0f; gyroRadS[1] = 0.0f; gyroRadS[2] = 0.0f;
    accelDynMS2[0] = 0.0f; accelDynMS2[1] = 0.0f; accelDynMS2[2] = 0.0f;
  }

  // Downward press impulse + sag + virtual test press fusion
  float imuPressImpulse = clampf(-accelDynMS2[2] * 0.55f, 0.0f, 5.0f);
  float rawPressN = sagLoadN + imuPressImpulse + virtualPressN;
  emaDownLoadN = 0.70f * emaDownLoadN + 0.30f * rawPressN;
}

static void pollRasPiSerial1() {
  // Non-blocking Stage 2 Raspberry Pi 3 / Gemini Robotics-ER UART command parser:
  // Format: `J <vx> <vy> <wz> <height> <mode> <rlGain>\n`
  while (Serial1.available() > 0) {
    String line = Serial1.readStringUntil('\n');
    line.trim();
    if (line.startsWith("J ")) {
      float vx = 0, vy = 0, wz = 0, h = 0, g = rlGain;
      int m = static_cast<int>(currentMode);
      int parsed = sscanf(line.c_str(), "J %f %f %f %f %d %f", &vx, &vy, &wz, &h, &m, &g);
      if (parsed >= 4) {
        joyCmd[0] = clampf(vx, -1.0f, 1.0f);
        joyCmd[1] = clampf(vy, -1.0f, 1.0f);
        joyCmd[2] = clampf(wz, -1.0f, 1.0f);
        joyCmd[3] = clampf(h, -1.0f, 1.0f);
        if (parsed >= 5 && m >= 0 && m <= 5) currentMode = static_cast<OperatingMode>(m);
        if (parsed >= 6) rlGain = clampf(g, 0.0f, 1.25f);
        lastJoyUpdateMs = millis();
        joyStickActive = true;
      }
    }
  }
}

static void loadTrims() {
  prefs.begin("kotta", true);
  for (int i = 0; i < 8; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "t%d", i);
    trimDeg[i] = prefs.getFloat(key, 0.0f);
  }
  prefs.end();
}

static void saveTrims() {
  prefs.begin("kotta", false);
  for (int i = 0; i < 8; ++i) {
    char key[8];
    snprintf(key, sizeof(key), "t%d", i);
    prefs.putFloat(key, trimDeg[i]);
  }
  prefs.end();
}

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!doctype html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>KOTTA-mini V4 — RL Drone Deck</title>
<style>
*{box-sizing:border-box;touch-action:manipulation;-webkit-user-select:none;user-select:none}
body{font-family:system-ui,-apple-system,sans-serif;background:#0d1117;color:#e6edf3;margin:0;padding:10px;max-width:860px;margin-inline:auto}
.top{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:6px;background:#161b22;border:1px solid #30363d;border-radius:10px;padding:8px 12px;margin-bottom:10px;font-size:13px}
.badge{background:#238636;color:#fff;padding:2px 8px;border-radius:12px;font-weight:700;font-size:11px}
.modes{display:grid;grid-template-columns:repeat(auto-fit,minmax(125px,1fr));gap:6px;margin-bottom:10px}
button{background:#21262d;color:#e6edf3;border:1px solid #30363d;border-radius:8px;padding:9px 8px;font-weight:600;font-size:13px;cursor:pointer}
button.act{background:#ea580c;border-color:#fb923c;color:#fff}
button.warn{background:#1f6feb;border-color:#58a6ff;color:#fff}
.sticks{display:grid;grid-template-columns:1fr 1fr;gap:12px;margin-bottom:10px}
.pad-wrap{background:#161b22;border:1px solid #30363d;border-radius:14px;padding:10px;text-align:center}
.pad-lbl{font-size:12px;color:#8b949e;margin-bottom:6px;font-weight:600}
canvas{width:100%;max-width:240px;aspect-ratio:1/1;background:#0d1117;border:2px solid #30363d;border-radius:50%;touch-action:none}
.card{background:#161b22;border:1px solid #30363d;border-radius:10px;padding:12px;margin-bottom:10px}
.row{display:grid;grid-template-columns:125px 1fr 54px;align-items:center;gap:8px;margin:6px 0;font-size:13px}
input[type=range]{width:100%;touch-action:pan-y}
details summary{cursor:pointer;font-weight:600;color:#58a6ff;padding:4px 0}
</style></head><body>

<div class="top">
  <div><b>KOTTA-mini V4</b> <span class="badge">Residual PPO</span></div>
  <div id="hud">IMU: -- | R/P: 0/0&deg; | NN: -- &micro;s</div>
</div>

<div class="modes">
  <button id="m0" class="warn" onclick="setMode(0)">Calibrate 90&deg;</button>
  <button id="m1" onclick="setMode(1)">RL Omni Walk</button>
  <button id="m2" onclick="setMode(2)">RL Spring Stand</button>
  <button id="m3" onclick="setMode(3)">RL 4-Beat Crawl</button>
  <button id="m4" onclick="setMode(4)">RL Dance</button>
  <button id="m5" onclick="setMode(5)">Open-Loop A/B</button>
</div>

<div class="sticks">
  <div class="pad-wrap">
    <div class="pad-lbl">LEFT STICK: Turn (X) &bull; Crouch/Height (Y)</div>
    <canvas id="joyL" width="240" height="240"></canvas>
    <div id="valL" style="font-size:12px;color:#8b949e;margin-top:4px">Wz: 0.00 | H: 0.00</div>
  </div>
  <div class="pad-wrap">
    <div class="pad-lbl">RIGHT STICK: Fwd/Rev (Y) &bull; Crab L/R (X)</div>
    <canvas id="joyR" width="240" height="240"></canvas>
    <div id="valR" style="font-size:12px;color:#8b949e;margin-top:4px">Vx: 0.00 | Vy: 0.00</div>
  </div>
</div>

<div class="card">
  <div class="row">
    <span>RL Assist Gain</span>
    <input id="rlg" type="range" min="0" max="1.2" step="0.05" value="1.0" oninput="updGain(this.value)">
    <span id="rlgv">100%</span>
  </div>
  <div class="row">
    <span>Spring Test Load</span>
    <input id="prs" type="range" min="0" max="6.0" step="0.2" value="0.0" oninput="updPress(this.value)" onchange="updPress(0);this.value=0">
    <span id="prsv">0.0 N</span>
  </div>
</div>

<div class="card">
  <details>
    <summary>Sub-Degree Servo Zero Trims (NVS Flash)</summary>
    <div id="trims" style="margin-top:8px"></div>
    <button style="margin-top:8px;background:#238636;color:#fff" onclick="fetch('/save',{method:'POST'}).then(()=>alert('Saved trims to ESP32 NVS!'))">Save Trims to NVS</button>
  </details>
</div>

<script>
const names=['Ch0 FL Hip','Ch1 FR Hip','Ch2 RL Hip','Ch3 RR Hip','Ch4 FL Knee','Ch5 FR Knee','Ch6 RL Knee','Ch7 RR Knee'];
let curMode=0, joy={lx:0,ly:0,rx:0,ry:0}, rlGain=1.0, pressN=0.0, dirty=false;

function highlightMode(m){
  curMode=m;
  for(let i=0;i<6;i++){
    const b=document.getElementById('m'+i);
    b.className=(i===m)?(i===0?'warn':'act'):'';
  }
}
function setMode(m){highlightMode(m);fetch('/cmd?mode='+m);}
function updGain(v){rlGain=parseFloat(v);document.getElementById('rlgv').textContent=Math.round(rlGain*100)+'%';dirty=true;}
function updPress(v){pressN=parseFloat(v);document.getElementById('prsv').textContent=pressN.toFixed(1)+' N';dirty=true;}

function setupStick(canvasId, onMove){
  const cv=document.getElementById(canvasId), ctx=cv.getContext('2d');
  let touchId=null, kx=0, ky=0;
  function draw(){
    const w=cv.width, h=cv.height, cx=w/2, cy=h/2, r=w*0.36;
    ctx.clearRect(0,0,w,h);
    ctx.strokeStyle='#30363d'; ctx.lineWidth=2;
    ctx.beginPath(); ctx.moveTo(cx,14); ctx.lineTo(cx,h-14); ctx.moveTo(14,cy); ctx.lineTo(w-14,cy); ctx.stroke();
    ctx.beginPath(); ctx.arc(cx,cy,r,0,Math.PI*2); ctx.stroke();
    ctx.fillStyle='#ea580c';
    ctx.beginPath(); ctx.arc(cx+kx*r, cy-ky*r, 26, 0, Math.PI*2); ctx.fill();
  }
  function updateFromClient(clientX, clientY){
    const rect=cv.getBoundingClientRect();
    const nx=((clientX-rect.left)/rect.width)*2-1;
    const ny=-(((clientY-rect.top)/rect.height)*2-1);
    const mag=Math.hypot(nx,ny);
    kx = mag>1 ? nx/mag : nx;
    ky = mag>1 ? ny/mag : ny;
    onMove(kx,ky); dirty=true; draw();
  }
  function release(){touchId=null; kx=0; ky=0; onMove(0,0); dirty=true; draw();}
  cv.addEventListener('pointerdown',e=>{cv.setPointerCapture(e.pointerId);touchId=e.pointerId;updateFromClient(e.clientX,e.clientY);});
  cv.addEventListener('pointermove',e=>{if(e.pointerId===touchId)updateFromClient(e.clientX,e.clientY);});
  cv.addEventListener('pointerup',e=>{if(e.pointerId===touchId)release();});
  cv.addEventListener('pointercancel',e=>{if(e.pointerId===touchId)release();});
  draw();
}

setupStick('joyL',(x,y)=>{joy.lx=-x; joy.ly=y; document.getElementById('valL').textContent=`Wz: ${joy.lx.toFixed(2)} | H: ${joy.ly.toFixed(2)}`;});
setupStick('joyR',(x,y)=>{joy.rx=-x; joy.ry=y; document.getElementById('valR').textContent=`Vx: ${joy.ry.toFixed(2)} | Vy: ${joy.rx.toFixed(2)}`;});

let inFlight=false;
setInterval(()=>{
  const active=(Math.abs(joy.lx)+Math.abs(joy.ly)+Math.abs(joy.rx)+Math.abs(joy.ry))>0.01;
  if((dirty||active)&&!inFlight){
    inFlight=true; dirty=false;
    fetch(`/joy?vx=${joy.ry.toFixed(3)}&vy=${joy.rx.toFixed(3)}&wz=${joy.lx.toFixed(3)}&h=${joy.ly.toFixed(3)}&g=${rlGain.toFixed(2)}&p=${pressN.toFixed(2)}`)
      .finally(()=>{inFlight=false;});
  }
}, 45);

function pollState(){
  fetch('/state').then(r=>r.json()).then(s=>{
    highlightMode(s.mode);
    document.getElementById('hud').innerHTML=`IMU: ${s.imu?'OK':'OpenLoop'} | R/P: ${s.roll}/${s.pitch}&deg; | Bat: ${s.bat}V | NN: ${s.us}&micro;s`;
    if(!document.getElementById('trims').hasChildNodes()){
      const box=document.getElementById('trims');
      names.forEach((n,i)=>{
        const d=document.createElement('div'); d.className='row';
        d.innerHTML=`<span>${n}</span><input type=range min=-15 max=15 step=0.5 value=${s.trims[i]} oninput="updTrim(${i},this.value)"><span id=tv${i}>${s.trims[i]}&deg;</span>`;
        box.appendChild(d);
      });
    }
  }).catch(()=>{});
}
function updTrim(ch,val){document.getElementById('tv'+ch).innerHTML=val+'&deg;';fetch(`/trim?ch=${ch}&v=${val}`);}
pollState(); setInterval(pollState, 600);
</script></body></html>
)HTML";

void setup() {
  Serial.begin(115200);
  Serial1.begin(115200, SERIAL_8N1, PIN_RPI_RX1, PIN_RPI_TX1);
  pinMode(PIN_LED, OUTPUT);
  analogReadResolution(12);

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  loadTrims();
  rlBrain.reset();

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(PWM_FREQ_HZ);
  delay(10);

  probeAndInitMpu6050();

  WiFi.mode(WIFI_AP);
  WiFi.softAP("KOTTA-mini", "kottamini");
  Serial.print("[WiFi] Drone Dual-Joystick RL Deck live at http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/cmd", HTTP_GET, []() {
    if (server.hasArg("mode")) {
      int m = server.arg("mode").toInt();
      if (m >= 0 && m <= 5) {
        currentMode = static_cast<OperatingMode>(m);
        rlBrain.reset();
      }
    }
    server.send(200, "text/plain", "OK");
  });
  server.on("/joy", HTTP_GET, []() {
    if (server.hasArg("vx")) joyCmd[0] = clampf(server.arg("vx").toFloat(), -1.0f, 1.0f);
    if (server.hasArg("vy")) joyCmd[1] = clampf(server.arg("vy").toFloat(), -1.0f, 1.0f);
    if (server.hasArg("wz")) joyCmd[2] = clampf(server.arg("wz").toFloat(), -1.0f, 1.0f);
    if (server.hasArg("h"))  joyCmd[3] = clampf(server.arg("h").toFloat(), -1.0f, 1.0f);
    if (server.hasArg("g"))  rlGain    = clampf(server.arg("g").toFloat(), 0.0f, 1.25f);
    if (server.hasArg("p"))  virtualPressN = clampf(server.arg("p").toFloat(), 0.0f, 7.0f);
    lastJoyUpdateMs = millis();
    joyStickActive = true;
    server.send(200, "text/plain", "OK");
  });
  server.on("/trim", HTTP_GET, []() {
    int ch = server.arg("ch").toInt();
    float v = server.arg("v").toFloat();
    if (ch >= 0 && ch < 8) trimDeg[ch] = clampf(v, -18.0f, 18.0f);
    server.send(200, "text/plain", "OK");
  });
  server.on("/save", HTTP_POST, []() { saveTrims(); server.send(200, "text/plain", "SAVED"); });
  server.on("/state", HTTP_GET, []() {
    String json = "{\"mode\":" + String(currentMode) +
                  ",\"imu\":" + String(imuPresent ? "true" : "false") +
                  ",\"roll\":" + String(imuRollDeg, 1) +
                  ",\"pitch\":" + String(imuPitchDeg, 1) +
                  ",\"bat\":" + String(batVoltage, 2) +
                  ",\"us\":" + String(lastInferUs) +
                  ",\"trims\":[";
    for (int i = 0; i < 8; ++i) json += String(trimDeg[i], 1) + (i < 7 ? "," : "]");
    json += "}";
    server.send(200, "application/json", json);
  });
  server.begin();

  lastTickMs = millis();
  Serial.println("[READY] Booted safely in MODE_CALIBRATE_ZERO (1500 us). Unified Residual PPO ready!");
}

void loop() {
  server.handleClient();
  pollRasPiSerial1();

  uint32_t now = millis();
  if (now - lastTickMs < 20) return;  // Strict 50 Hz (20 ms) control period
  float dt = clampf((now - lastTickMs) * 0.001f, 0.005f, 0.050f);
  lastTickMs = now;

  // Wi-Fi / UART Deadman Watchdog: smoothly zero planar velocity if link goes quiet > 650 ms
  if (joyStickActive && (now - lastJoyUpdateMs > 650)) {
    joyCmd[0] = 0.0f;
    joyCmd[1] = 0.0f;
    joyCmd[2] = 0.0f;
    virtualPressN = 0.0f;
    joyStickActive = false;
  }

  // Smooth joystick inputs (60 ms human-thumb filter)
  for (int i = 0; i < 4; ++i) {
    smoothJoyCmd[i] += 0.30f * (joyCmd[i] - smoothJoyCmd[i]);
  }

  updateSensors50Hz(dt);

  float targetDeg[8] = {0, 0, 0, 0, 0, 0, 0, 0};

  if (currentMode == MODE_CALIBRATE_ZERO) {
    gaitPhase = 0.0f;
    rlBrain.reset();
    for (int i = 0; i < 8; ++i) {
      targetDeg[i] = 0.0f;
      smoothTargetDeg[i] = 0.0f;
      slewDeg[i] = 0.0f;
    }
  } else {
    int skillId = kotta_rl::SKILL_OMNI_TROT;
    float activeGain = rlGain;
    if (currentMode == MODE_RL_SPRING_STAND) skillId = kotta_rl::SKILL_STAND_SPRING;
    else if (currentMode == MODE_RL_CRAWL)   skillId = kotta_rl::SKILL_CRAWL;
    else if (currentMode == MODE_RL_DANCE)   skillId = kotta_rl::SKILL_DANCE;
    else if (currentMode == MODE_OPENLOOP_TROT) {
      skillId = kotta_rl::SKILL_OMNI_TROT;
      activeGain = 0.0f;
    }

    float stepFreq = kotta_rl::computeStepFrequencyHz(
        smoothJoyCmd[0], smoothJoyCmd[1], smoothJoyCmd[2], skillId);
    float qBaseRad[8];
    kotta_rl::computeBasePriorRad(
        gaitPhase, smoothJoyCmd[0], smoothJoyCmd[1], smoothJoyCmd[2], smoothJoyCmd[3], skillId, qBaseRad);
    gaitPhase = fmodf(gaitPhase + stepFreq * dt, 4.0f);

    float slewRad[8];
    for (int i = 0; i < 8; ++i) slewRad[i] = slewDeg[i] * DEG_TO_RAD_F;

    uint32_t t0Us = micros();
    if (activeGain > 1e-4f) {
      float kneeLoadExcess = clampf(emaDownLoadN / 5.0f, -0.5f, 2.0f);
      rlBrain.stepInference(
          smoothJoyCmd, skillId, gaitPhase, imuPresent,
          projGrav, gyroRadS, accelDynMS2, kneeLoadExcess,
          slewRad, qBaseRad, lastResidual);
    } else {
      for (int i = 0; i < 8; ++i) lastResidual[i] = 0.0f;
    }
    lastInferUs = micros() - t0Us;

    float targetRad[8];
    kotta_rl::applyActionSynergyToTargets(qBaseRad, lastResidual, activeGain, targetRad);
    for (int i = 0; i < 8; ++i) {
      targetDeg[i] = targetRad[i] * RAD_TO_DEG_F;
    }
  }

  // Match MuJoCo 10 ms servo loop smoothing + datasheet angular slew limit + hardware spline map
  float alphaServo = clampf(dt / 0.010f, 0.0f, 1.0f);
  for (uint8_t ch = 0; ch < 8; ++ch) {
    float clampedUrdf = clampf(targetDeg[ch], MIN_URDF_DEG[ch], MAX_URDF_DEG[ch]);
    if (currentMode != MODE_CALIBRATE_ZERO) {
      smoothTargetDeg[ch] += alphaServo * (clampedUrdf - smoothTargetDeg[ch]);
      float maxStep = MAX_SLEW_DPS[ch] * dt;
      float diff = smoothTargetDeg[ch] - slewDeg[ch];
      slewDeg[ch] += clampf(diff, -maxStep, maxStep);
    }
    float physicalServoDeg = HW_SIGN[ch] * slewDeg[ch] + trimDeg[ch];
    float pulseUs = PULSE_CENTER_US + physicalServoDeg * US_PER_DEG;
    writeServoUs(ch, pulseUs);
  }

  // Low-battery LED warning (< 6.8V fast blink, else steady heartbeat)
  if (batVoltage < 6.80f) {
    digitalWrite(PIN_LED, (now / 120) % 2);
  } else {
    digitalWrite(PIN_LED, (now / 1000) % 2);
  }
}
