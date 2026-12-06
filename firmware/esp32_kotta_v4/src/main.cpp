/**
 * KOTTA-mini V4 — Real-World Benchtop Zero-Calibration, NVS Trim & 50 Hz Gait Firmware
 * ====================================================================================
 * Works directly in BOTH Arduino IDE (open esp32_kotta_v4.ino) and PlatformIO!
 *
 * Hardware Mapping (Matches V4 Fusion 360 CAD + urdf/kotta_mini_v3.urdf + sim/kotta_gaits.py):
 *   - I2C Bus: SDA = GPIO 21, SCL = GPIO 22 (400 kHz)
 *   - PCA9685 12/16-Ch Servo Driver @ 0x40 (50 Hz PWM):
 *       Ch 0: FL Hip Yaw (MG996R, -Z spline -> pwm_deg = -urdf_deg)
 *       Ch 1: FR Hip Yaw (MG996R, -Z spline -> pwm_deg = -urdf_deg)
 *       Ch 2: RL Hip Yaw (MG996R, -Z spline -> pwm_deg = -urdf_deg)
 *       Ch 3: RR Hip Yaw (MG996R, -Z spline -> pwm_deg = -urdf_deg)
 *       Ch 4: FL Knee Crank (SG90 Type A, +Y_leg spline -> pwm_deg = +urdf_deg)
 *       Ch 5: FR Knee Crank (SG90 Type B, -Y_leg spline -> pwm_deg = -urdf_deg)
 *       Ch 6: RL Knee Crank (SG90 Type B, -Y_leg spline -> pwm_deg = -urdf_deg)
 *       Ch 7: RR Knee Crank (SG90 Type A, +Y_leg spline -> pwm_deg = +urdf_deg)
 *   - Optional MPU6050 (GY-521) @ 0x68: Auto-detected at boot (runs w/ or w/o IMU!)
 *   - Wi-Fi Access Point: SSID "KOTTA-mini" (Pass: "kottamini") -> http://192.168.4.1
 *
 * SAFETY DEFAULT: Boots into MODE_CALIBRATE_ZERO (all 8 servos held at 1500 us + NVS trim)
 * so servos never jump unexpectedly during benchtop horn installation!
 */

#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>

static constexpr uint8_t PIN_I2C_SDA = 21;
static constexpr uint8_t PIN_I2C_SCL = 22;
static constexpr uint8_t PIN_BAT_ADC = 34;
static constexpr uint8_t PIN_LED     = 2;

static constexpr uint8_t PCA9685_ADDR = 0x40;
static constexpr uint8_t MPU6050_ADDR = 0x68;
static constexpr float   PWM_FREQ_HZ  = 50.0f;

// Servo pulse calibration (standard 500..2500 us over 180 deg => 11.111 us/deg, 1500 us = 0.0 deg neutral)
static constexpr float PULSE_CENTER_US = 1500.0f;
static constexpr float US_PER_DEG      = 1000.0f / 90.0f;

// Exact Sim-to-Real hardware spline signs from urdf/kotta_mini_v3.urdf
static const float HW_SIGN[8] = {
  -1.0f, -1.0f, -1.0f, -1.0f,  // Ch 0..3: MG996R inverted -Z splines
  +1.0f, -1.0f, -1.0f, +1.0f   // Ch 4..7: SG90 TypeA (+1: FL,RR) & TypeB (-1: FR,RL)
};
static const float MIN_URDF_DEG[8] = {-45, -45, -45, -45, -40, -40, -40, -40};
static const float MAX_URDF_DEG[8] = {+45, +45, +45, +45, +50, +50, +50, +50};
static const float FWD_HIP_SIGN[4] = {-1.0f, +1.0f, -1.0f, +1.0f};

//Datasheet angular slew limits @ 5.20V (deg/sec): MG996R = 353 deg/s, SG90 = 545 deg/s
static const float MAX_SLEW_DPS[8] = {350, 350, 350, 350, 540, 540, 540, 540};

enum RobotMode : uint8_t {
  MODE_CALIBRATE_ZERO = 0, // Strict 0.0 deg (1500 us + trim) for horn mounting
  MODE_STAND          = 1,
  MODE_TROT           = 2,
  MODE_CRAWL          = 3,
  MODE_CRAB           = 4,
  MODE_TURN           = 5,
  MODE_SQUAT_WAVE     = 6
};

Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(PCA9685_ADDR);
Preferences prefs;
WebServer server(80);

bool  imuPresent   = false;
float imuRollDeg   = 0.0f;
float imuPitchDeg  = 0.0f;

RobotMode currentMode    = MODE_CALIBRATE_ZERO;
float     gaitPhase      = 0.0f;
float     freqHz         = 1.80f;
float     strideDeg      = 18.0f;
float     liftDeg        = 32.0f;
float     stanceTrimDeg  = 4.0f;
float     directionCmd   = 1.0f;
float     turnBias       = 0.0f;

float trimDeg[8] = {0, 0, 0, 0, 0, 0, 0, 0};
float slewDeg[8] = {0, 0, 0, 0, 0, 0, 0, 0};
uint32_t lastTickMs = 0;

static float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

static void writeServoUs(uint8_t ch, float pulseUs) {
  pulseUs = clampf(pulseUs, 550.0f, 2450.0f);
  // PCA9685 12-bit tick at 50 Hz (20,000 us period)
  uint16_t ticks = static_cast<uint16_t>((pulseUs / 20000.0f) * 4096.0f + 0.5f);
  pwm.setPWM(ch, 0, ticks);
}

static void probeMpu6050() {
  Wire.beginTransmission(MPU6050_ADDR);
  if (Wire.endTransmission() == 0) {
    Wire.beginTransmission(MPU6050_ADDR);
    Wire.write(0x6B); // PWR_MGMT_1
    Wire.write(0x00); // Wake up MPU6050
    Wire.endTransmission();
    imuPresent = true;
    Serial.println("[IMU] Optional MPU6050 detected at 0x68 (Active!)");
  } else {
    imuPresent = false;
    Serial.println("[IMU] No MPU6050 on I2C (Running cleanly in IMU-free open-loop mode)");
  }
}

static void updateMpu6050() {
  if (!imuPresent) return;
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return;
  if (Wire.requestFrom(MPU6050_ADDR, static_cast<uint8_t>(6)) == 6) {
    int16_t ax = (Wire.read() << 8) | Wire.read();
    int16_t ay = (Wire.read() << 8) | Wire.read();
    int16_t az = (Wire.read() << 8) | Wire.read();
    float fax = static_cast<float>(ax);
    float fay = static_cast<float>(ay);
    float faz = static_cast<float>(az);
    float r = atan2f(fay, faz) * 57.29578f;
    float p = atan2f(-fax, sqrtf(fay * fay + faz * faz)) * 57.29578f;
    imuRollDeg  = 0.85f * imuRollDeg  + 0.15f * r;
    imuPitchDeg = 0.85f * imuPitchDeg + 0.15f * p;
  }
}

static void swingStanceProfile(float phase, float duty, float &hipNorm, float &liftOut) {
  float p = phase - floorf(phase);
  if (p < duty) {
    float u = p / duty;
    hipNorm = 1.0f - 2.0f * u;
    liftOut = 0.0f;
  } else {
    float u = (p - duty) / (1.0f - duty);
    hipNorm = -cosf(3.14159265f * u);
    float s = sinf(3.14159265f * u);
    liftOut = s * s;
  }
}

static void computeUrdfTargets(float outDeg[8]) {
  for (int i = 0; i < 4; ++i) {
    outDeg[i]     = 0.0f;
    outDeg[4 + i] = (currentMode == MODE_CALIBRATE_ZERO) ? 0.0f : stanceTrimDeg;
  }
  if (currentMode == MODE_CALIBRATE_ZERO || currentMode == MODE_STAND) {
    return;
  }
  if (currentMode == MODE_TROT) {
    const float off[4] = {0.0f, 0.5f, 0.5f, 0.0f};
    for (int i = 0; i < 4; ++i) {
      float hn, lf;
      swingStanceProfile(gaitPhase + off[i], 0.54f, hn, lf);
      float scale = directionCmd + ((i == 0 || i == 2) ? -0.55f : +0.55f) * turnBias;
      outDeg[i]     = FWD_HIP_SIGN[i] * strideDeg * scale * hn;
      outDeg[4 + i] = stanceTrimDeg - liftDeg * lf;
    }
  } else if (currentMode == MODE_CRAWL) {
    const float off[4] = {0.75f, 0.25f, 0.0f, 0.50f};
    float leanRight = sinf(6.2831853f * (gaitPhase - 0.12f));
    for (int i = 0; i < 4; ++i) {
      float hn, lf;
      swingStanceProfile(gaitPhase + off[i], 0.76f, hn, lf);
      outDeg[i] = FWD_HIP_SIGN[i] * strideDeg * directionCmd * hn;
      float shift = ((i == 0 || i == 2) ? -5.0f : +5.0f) * leanRight * (1.0f - lf);
      outDeg[4 + i] = stanceTrimDeg + shift - liftDeg * lf;
    }
  } else if (currentMode == MODE_CRAB) {
    const float lat[4] = {+24.0f, -24.0f, -24.0f, +24.0f};
    const float off[4] = {0.0f, 0.5f, 0.5f, 0.0f};
    for (int i = 0; i < 4; ++i) {
      float p = (gaitPhase + off[i]) - floorf(gaitPhase + off[i]);
      outDeg[i] = lat[i];
      bool isLeft = (i == 0 || i == 2);
      bool pullIn = (directionCmd >= 0.0f) ? isLeft : !isLeft;
      if (p < 0.52f) {
        float scull = (2.0f * (p / 0.52f) - 1.0f) * 16.0f;
        outDeg[4 + i] = stanceTrimDeg + (pullIn ? scull : -scull);
      } else {
        float u = (p - 0.52f) / 0.48f;
        float lf = sinf(3.14159265f * u); lf *= lf;
        float ret = cosf(3.14159265f * u) * 16.0f;
        outDeg[4 + i] = stanceTrimDeg + (pullIn ? ret : -ret) - liftDeg * lf;
      }
    }
  } else if (currentMode == MODE_TURN) {
    const float off[4] = {0.0f, 0.5f, 0.5f, 0.0f};
    float spin = (fabsf(directionCmd) > 0.05f) ? -directionCmd : -1.0f;
    for (int i = 0; i < 4; ++i) {
      float hn, lf;
      swingStanceProfile(gaitPhase + off[i], 0.54f, hn, lf);
      outDeg[i]     = strideDeg * spin * hn;
      outDeg[4 + i] = stanceTrimDeg - liftDeg * lf;
    }
  } else if (currentMode == MODE_SQUAT_WAVE) {
    float s = sinf(6.2831853f * gaitPhase);
    for (int i = 0; i < 4; ++i) {
      outDeg[4 + i] = stanceTrimDeg + 18.0f * s;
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
<!doctype html><html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>KOTTA-mini V4 Calibration & Gait UI</title>
<style>
body{font-family:system-ui,sans-serif;background:#12151a;color:#eef2f7;max-width:680px;margin:0 auto;padding:16px}
.card{background:#1c2129;border:1px solid #2e3644;border-radius:10px;padding:14px;margin-bottom:14px}
button{background:#e86a17;color:#fff;border:0;border-radius:6px;padding:9px 13px;margin:4px;font-weight:600;cursor:pointer}
button.sec{background:#2d3748}
input[type=range]{width:100%}
.row{display:grid;grid-template-columns:130px 1fr 56px;align-items:center;gap:8px;margin:6px 0}
</style></head><body>
<h2>KOTTA-mini V4 — Zero Calibration & Gait Deck</h2>
<div class="card">
  <b>1. Mode Select (Boot Default = Calibrate 90&deg; / 1500 &micro;s):</b><br>
  <button onclick="setMode(0)">Calibrate 90&deg; (Mount Horns)</button>
  <button class="sec" onclick="setMode(1)">Stand</button>
  <button onclick="setMode(2)">Trot Walk</button>
  <button class="sec" onclick="setMode(3)">4-Beat Crawl</button>
  <button class="sec" onclick="setMode(4)">Crab Step</button>
  <button class="sec" onclick="setMode(5)">Turn CCW</button>
  <button class="sec" onclick="setMode(6)">Squat Demo</button>
</div>
<div class="card">
  <b>2. Sub-Degree Servo Trim Offsets (Saved to ESP32 Flash):</b>
  <div id="trims"></div>
  <button onclick="fetch('/save',{method:'POST'}).then(()=>alert('Saved trims to NVS!'))">Save Trims to NVS</button>
</div>
<script>
const names=['Ch0 FL Hip','Ch1 FR Hip','Ch2 RL Hip','Ch3 RR Hip','Ch4 FL Knee','Ch5 FR Knee','Ch6 RL Knee','Ch7 RR Knee'];
function setMode(m){fetch('/cmd?mode='+m);}
fetch('/state').then(r=>r.json()).then(s=>{
  const box=document.getElementById('trims');
  names.forEach((n,i)=>{
    const d=document.createElement('div'); d.className='row';
    d.innerHTML=`<span>${n}</span><input type=range min=-15 max=15 step=0.5 value=${s.trims[i]} oninput="upd(${i},this.value)"><span id=v${i}>${s.trims[i]}&deg;</span>`;
    box.appendChild(d);
  });
});
function upd(ch,val){document.getElementById('v'+ch).innerHTML=val+'&deg;';fetch(`/trim?ch=${ch}&v=${val}`);}
</script></body></html>
)HTML";

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(400000);

  loadTrims();
  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(PWM_FREQ_HZ);
  delay(10);

  probeMpu6050();

  WiFi.mode(WIFI_AP);
  WiFi.softAP("KOTTA-mini", "kottamini");
  Serial.print("[WiFi] AP 'KOTTA-mini' live at http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/cmd", HTTP_GET, []() {
    if (server.hasArg("mode")) currentMode = static_cast<RobotMode>(server.arg("mode").toInt());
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
    String json = "{\"mode\":" + String(currentMode) + ",\"imu\":" + String(imuPresent ? "true" : "false") + ",\"trims\":[";
    for (int i = 0; i < 8; ++i) json += String(trimDeg[i], 1) + (i < 7 ? "," : "]");
    json += "}";
    server.send(200, "application/json", json);
  });
  server.begin();
  lastTickMs = millis();
  Serial.println("[READY] Booted safely in MODE_CALIBRATE_ZERO (1500 us). Ready to mount servo horns!");
}

void loop() {
  server.handleClient();
  uint32_t now = millis();
  if (now - lastTickMs < 20) return; // Exact 50 Hz control loop (20 ms)
  float dt = (now - lastTickMs) * 0.001f;
  lastTickMs = now;

  updateMpu6050();
  if (currentMode >= MODE_TROT) {
    gaitPhase = fmodf(gaitPhase + freqHz * dt, 4.0f);
  }

  float urdfTarget[8];
  computeUrdfTargets(urdfTarget);

  for (uint8_t ch = 0; ch < 8; ++ch) {
    float clampedUrdf = clampf(urdfTarget[ch], MIN_URDF_DEG[ch], MAX_URDF_DEG[ch]);
    float maxStep = MAX_SLEW_DPS[ch] * dt;
    float diff = clampedUrdf - slewDeg[ch];
    if (currentMode == MODE_CALIBRATE_ZERO) {
      slewDeg[ch] = 0.0f;
    } else {
      slewDeg[ch] += clampf(diff, -maxStep, maxStep);
    }
    float physicalServoDeg = HW_SIGN[ch] * slewDeg[ch] + trimDeg[ch];
    float pulseUs = PULSE_CENTER_US + physicalServoDeg * US_PER_DEG;
    writeServoUs(ch, pulseUs);
  }
}
