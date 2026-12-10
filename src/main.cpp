#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <math.h>

// ================= KONFIGURASI WI-FI AP =================
const char* AP_SSID = "SBR-Kelompok21";
const char* AP_PASS = "12345678";
WebServer server(80);

// ================= PINOUT IMU & DRIVER L298N =================
const int SDA_PIN = 13;
const int SCL_PIN = 14;
const uint8_t MPU_ADDR = 0x68;

const int IN1 = 27; // Motor Kiri A
const int IN2 = 26; // Motor Kiri B
const int IN3 = 25; // Motor Kanan A
const int IN4 = 33; // Motor Kanan B

// ================= PARAMETER MOTOR & KEAMANAN =================
const int PWM_MAX_LIMIT = 165;       // Batas aman motor kuning dengan baterai 3S
const float FALL_ANGLE_LIMIT = 45.0; // Cut-off jika miring > 45 derajat
int pwmDeadzone = 50;
int manualSpeed = 120;

int8_t leftDir = 1;  // 1 = normal, -1 = terbalik
int8_t rightDir = 1; // 1 = normal, -1 = terbalik

// ================= KALIBRASI & FILTER IMU =================
float gyroX_offset = 0.0;
float gyroY_offset = 0.0;
float pitchAccel_offset = 0.0;
float pitchAcc = 0.0;
float pitchFiltered = 0.0;
int8_t gyroSign = 1; // Ubah ke -1 jika arah gyro berlawanan dengan accel

// ================= PARAMETER PID & KONTROL =================
String mode = "MANUAL"; // "MANUAL" atau "BALANCE"
String currentCmd = "STOP";

float setpoint = 0.0;
float Kp = 15.0;
float Ki = 0.0;
float Kd = 1.2;

float integralErr = 0.0;
float prevErr = 0.0;
float lastPidOutput = 0.0;
float moveOffset = 0.0;
float turnOffset = 0.0;

unsigned long lastImuMicros = 0;
unsigned long lastPidMicros = 0;
unsigned long lastPrintMillis = 0;

// ================= FUNGSI I2C & IMU =================
void writeMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

bool readRawMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true) != 14) return false;

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

float calcPitchFromAccel(int16_t ax, int16_t ay, int16_t az) {
  float fx = (float)ax;
  float fy = (float)ay;
  float fz = (float)az;
  return atan2(-fx, sqrt(fy * fy + fz * fz)) * 180.0 / PI;
}

void calibrateMPU() {
  const int samples = 500;
  long sumGx = 0, sumGy = 0;
  float sumPitchAcc = 0.0;
  int validCount = 0;

  Serial.println("Kalibrasi IMU... tahan posisi diam!");
  for (int i = 0; i < samples; i++) {
    int16_t ax, ay, az, gx, gy, gz;
    if (readRawMPU(ax, ay, az, gx, gy, gz)) {
      sumGx += gx;
      sumGy += gy;
      sumPitchAcc += calcPitchFromAccel(ax, ay, az);
      validCount++;
    }
    delay(3);
  }

  if (validCount > 0) {
    gyroX_offset = (sumGx / (float)validCount) / 131.0;
    gyroY_offset = (sumGy / (float)validCount) / 131.0;
    pitchAccel_offset = sumPitchAcc / (float)validCount;
    pitchFiltered = 0.0;
    integralErr = 0.0;
    prevErr = 0.0;
    lastPidOutput = 0.0;
  }
  Serial.println("Kalibrasi IMU selesai.");
}

void updateIMU() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastImuMicros) / 1000000.0;
  if (dt <= 0.0 || dt > 0.1) dt = 0.01;
  lastImuMicros = nowMicros;

  int16_t ax, ay, az, gx, gy, gz;
  if (!readRawMPU(ax, ay, az, gx, gy, gz)) return;

  pitchAcc = calcPitchFromAccel(ax, ay, az) - pitchAccel_offset;
  float gyroRateY = (((float)gy / 131.0) - gyroY_offset) * gyroSign;

  pitchFiltered = 0.95 * (pitchFiltered + gyroRateY * dt) + 0.05 * pitchAcc;
}

// ================= FUNGSI MOTOR =================
void setMotor(int pinA, int pinB, int speed) {
  if (speed == 0) {
    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
    return;
  }

  int absSpeed = constrain(abs(speed), pwmDeadzone, PWM_MAX_LIMIT);
  if (speed > 0) {
    analogWrite(pinA, absSpeed);
    analogWrite(pinB, 0);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, absSpeed);
  }
}

void driveRobot(int leftSpeed, int rightSpeed) {
  setMotor(IN1, IN2, leftSpeed * leftDir);
  setMotor(IN3, IN4, rightSpeed * rightDir);
}

// ================= KONTROL PID BALANCING =================
void updateBalancingPID() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastPidMicros) / 1000000.0;
  if (dt < 0.008) return; // ~100 Hz
  if (dt > 0.05) dt = 0.01;
  lastPidMicros = nowMicros;

  if (fabs(pitchFiltered - setpoint) > FALL_ANGLE_LIMIT) {
    integralErr = 0.0;
    prevErr = 0.0;
    lastPidOutput = 0.0;
    driveRobot(0, 0);
    return;
  }

  float targetAngle = setpoint + moveOffset;
  float error = targetAngle - pitchFiltered;

  integralErr = constrain(integralErr + error * dt, -80.0, 80.0);
  float derivative = (error - prevErr) / dt;
  prevErr = error;

  float output = (Kp * error) + (Ki * integralErr) + (Kd * derivative);
  lastPidOutput = output;

  int leftCmd = (int)round(output + turnOffset);
  int rightCmd = (int)round(output - turnOffset);

  if (abs(leftCmd) < pwmDeadzone) leftCmd = 0;
  if (abs(rightCmd) < pwmDeadzone) rightCmd = 0;

  leftCmd = constrain(leftCmd, -PWM_MAX_LIMIT, PWM_MAX_LIMIT);
  rightCmd = constrain(rightCmd, -PWM_MAX_LIMIT, PWM_MAX_LIMIT);

  driveRobot(leftCmd, rightCmd);
}

// ================= WEBAPP TUNING LIVE + INVERT MOTOR =================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>PID Live Tuner</title>
  <style>
    body { font-family: Arial, sans-serif; text-align: center; background: #121212; color: #eee; margin: 0; padding: 12px; }
    .card { background: #1e1e1e; border-radius: 12px; padding: 12px; margin: 9px auto; max-width: 380px; }
    .mode-btn { padding: 9px 12px; margin: 3px; border-radius: 8px; border: none; font-weight: bold; background: #444; color: #fff; font-size: 12px; }
    .active { background: #00c853; color: #000; }
    .inv-on { background: #ffab00; color: #000; }
    .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 7px; max-width: 250px; margin: 8px auto; }
    button.ctrl { padding: 14px 6px; font-size: 14px; font-weight: bold; border: none; border-radius: 10px; background: #2979ff; color: white; touch-action: manipulation; }
    .stop { background: #e53935; }
    .apply-btn { width: 100%; padding: 11px; margin-top: 8px; border: none; border-radius: 8px; background: #00b0ff; color: #000; font-weight: bold; font-size: 14px; }
    .sub-btn { padding: 7px 10px; border: none; border-radius: 7px; background: #ffb300; color: #000; font-weight: bold; font-size: 12px; }
    .row { display: flex; justify-content: space-between; align-items: center; margin: 6px 0; font-size: 13px; gap: 6px; }
    input[type=range] { flex: 1; }
    input[type=number] { width: 72px; padding: 4px; border-radius: 6px; border: 1px solid #555; background: #2c2c2c; color: #fff; }
    .telemetry { display: flex; justify-content: space-around; font-size: 13px; color: #90caf9; margin-top: 6px; }
  </style>
</head>
<body>
  <h3>Self-Balancing Live PID Tuner</h3>

  <div class="card">
    <div>Mode: <b id="mTxt">MANUAL</b></div>
    <div style="margin-top:6px;">
      <button id="btnMan" class="mode-btn active" onclick="setMode('MANUAL')">MANUAL</button>
      <button id="btnBal" class="mode-btn" onclick="setMode('BALANCE')">BALANCE</button>
      <button class="mode-btn" style="background:#ff7043;color:#000;" onclick="fetch('/cal')">KALIBRASI</button>
    </div>
    <div style="margin-top:6px;">
      <button id="btnInvL" class="mode-btn" onclick="toggleInv('L')">INV KIRI: NORM</button>
      <button id="btnInvR" class="mode-btn" onclick="toggleInv('R')">INV KANAN: NORM</button>
    </div>
    <div class="telemetry">
      <span>Angle: <b id="tAng">0.00</b>&deg;</span>
      <span>SP: <b id="tSp">0.00</b>&deg;</span>
      <span>Out: <b id="tOut">0</b></span>
    </div>
  </div>

  <div class="card">
    <div class="dpad">
      <div></div>
      <button class="ctrl" onmousedown="sendCmd('MAJU')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('MAJU')" ontouchend="sendCmd('STOP')">MAJU</button>
      <div></div>
      <button class="ctrl" onmousedown="sendCmd('KIRI')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('KIRI')" ontouchend="sendCmd('STOP')">KIRI</button>
      <button class="ctrl stop" onclick="sendCmd('STOP')">STOP</button>
      <button class="ctrl" onmousedown="sendCmd('KANAN')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('KANAN')" ontouchend="sendCmd('STOP')">KANAN</button>
      <div></div>
      <button class="ctrl" onmousedown="sendCmd('MUNDUR')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('MUNDUR')" ontouchend="sendCmd('STOP')">MUNDUR</button>
      <div></div>
    </div>
  </div>

  <div class="card">
    <div class="row">
      <span>Setpoint</span>
      <input id="nSp" type="number" step="0.2" value="0.0" oninput="sSp.value=this.value">
      <input id="sSp" type="range" min="-15" max="15" step="0.2" value="0.0" oninput="nSp.value=this.value; sendPidLive()">
      <button class="sub-btn" onclick="setCurrentAsSetpoint()">SET NOL</button>
    </div>

    <div class="row">
      <span>Kp</span>
      <input id="nKp" type="number" step="0.5" value="15.0" oninput="sKp.value=this.value">
      <input id="sKp" type="range" min="0" max="80" step="0.5" value="15.0" oninput="nKp.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Ki</span>
      <input id="nKi" type="number" step="0.1" value="0.0" oninput="sKi.value=this.value">
      <input id="sKi" type="range" min="0" max="20" step="0.1" value="0.0" oninput="nKi.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Kd</span>
      <input id="nKd" type="number" step="0.05" value="1.2" oninput="sKd.value=this.value">
      <input id="sKd" type="range" min="0" max="10" step="0.05" value="1.2" oninput="nKd.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Deadzone</span>
      <input id="nDz" type="number" step="1" value="50" oninput="sDz.value=this.value">
      <input id="sDz" type="range" min="0" max="120" step="1" value="50" oninput="nDz.value=this.value; sendPidLive()">
    </div>

    <button class="apply-btn" onclick="sendPidLive()">TERAPKAN NILAI (APPLY)</button>
  </div>

  <script>
    let lastAngle = 0;
    let invL = false;
    let invR = false;

    function setMode(m) {
      document.getElementById('mTxt').innerText = m;
      document.getElementById('btnMan').className = 'mode-btn' + (m==='MANUAL'?' active':'');
      document.getElementById('btnBal').className = 'mode-btn' + (m==='BALANCE'?' active':'');
      fetch('/mode?val=' + m);
    }

    function toggleInv(side) {
      if (side === 'L') {
        invL = !invL;
        const b = document.getElementById('btnInvL');
        b.innerText = 'INV KIRI: ' + (invL ? 'REV' : 'NORM');
        b.className = 'mode-btn' + (invL ? ' inv-on' : '');
      } else {
        invR = !invR;
        const b = document.getElementById('btnInvR');
        b.innerText = 'INV KANAN: ' + (invR ? 'REV' : 'NORM');
        b.className = 'mode-btn' + (invR ? ' inv-on' : '');
      }
      fetch(`/set?invL=${invL ? -1 : 1}&invR=${invR ? -1 : 1}`);
    }

    function sendCmd(c) {
      fetch('/cmd?dir=' + c);
    }

    function sendPidLive() {
      const sp = document.getElementById('nSp').value;
      const kp = document.getElementById('nKp').value;
      const ki = document.getElementById('nKi').value;
      const kd = document.getElementById('nKd').value;
      const dz = document.getElementById('nDz').value;
      fetch(`/set?sp=${sp}&kp=${kp}&ki=${ki}&kd=${kd}&dz=${dz}`);
    }

    function setCurrentAsSetpoint() {
      document.getElementById('nSp').value = lastAngle.toFixed(2);
      document.getElementById('sSp').value = lastAngle.toFixed(2);
      sendPidLive();
    }

    setInterval(() => {
      fetch('/status').then(r => r.json()).then(d => {
        lastAngle = d.ang;
        document.getElementById('tAng').innerText = d.ang.toFixed(2);
        document.getElementById('tSp').innerText = d.sp.toFixed(2);
        document.getElementById('tOut').innerText = Math.round(d.out);
      }).catch(() => {});
    }, 180);
  </script>
</body>
</html>
)rawliteral";

void handleRoot() { server.send_P(200, "text/html", HTML_PAGE); }

void handleMode() {
  if (server.hasArg("val")) {
    mode = server.arg("val");
    integralErr = 0.0;
    prevErr = 0.0;
    lastPidOutput = 0.0;
    moveOffset = 0.0;
    turnOffset = 0.0;
    driveRobot(0, 0);
  }
  server.send(200, "text/plain", "OK");
}

void handleCmd() {
  if (server.hasArg("dir")) {
    currentCmd = server.arg("dir");
    moveOffset = 0.0;
    turnOffset = 0.0;

    if (currentCmd == "MAJU") moveOffset = -2.0;
    else if (currentCmd == "MUNDUR") moveOffset = 2.0;
    else if (currentCmd == "KIRI") turnOffset = -20.0;
    else if (currentCmd == "KANAN") turnOffset = 20.0;
  }
  server.send(200, "text/plain", "OK");
}

void handleSet() {
  if (server.hasArg("dz")) pwmDeadzone = server.arg("dz").toInt();
  if (server.hasArg("sp")) setpoint = server.arg("sp").toFloat();
  if (server.hasArg("kp")) Kp = server.arg("kp").toFloat();
  if (server.hasArg("ki")) Ki = server.arg("ki").toFloat();
  if (server.hasArg("kd")) Kd = server.arg("kd").toFloat();
  if (server.hasArg("invL")) leftDir = (server.arg("invL").toInt() < 0) ? -1 : 1;
  if (server.hasArg("invR")) rightDir = (server.arg("invR").toInt() < 0) ? -1 : 1;
  integralErr = 0.0;
  server.send(200, "text/plain", "OK");
}

void handleCal() {
  driveRobot(0, 0);
  calibrateMPU();
  server.send(200, "text/plain", "OK");
}

void handleStatus() {
  String json = "{\"ang\":" + String(pitchFiltered, 2) +
                ",\"sp\":" + String(setpoint, 2) +
                ",\"out\":" + String(lastPidOutput, 1) + "}";
  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  driveRobot(0, 0);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  writeMPU(0x6B, 0x00);
  delay(100);
  calibrateMPU();

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP IP: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/mode", handleMode);
  server.on("/cmd", handleCmd);
  server.on("/set", handleSet);
  server.on("/cal", handleCal);
  server.on("/status", handleStatus);
  server.begin();

  lastImuMicros = micros();
  lastPidMicros = micros();
}

void loop() {
  server.handleClient();
  updateIMU();

  if (mode == "MANUAL") {
    if (currentCmd == "MAJU") driveRobot(manualSpeed, manualSpeed);
    else if (currentCmd == "MUNDUR") driveRobot(-manualSpeed, -manualSpeed);
    else if (currentCmd == "KIRI") driveRobot(-manualSpeed, manualSpeed);
    else if (currentCmd == "KANAN") driveRobot(manualSpeed, -manualSpeed);
    else driveRobot(0, 0);
  } else {
    updateBalancingPID();
  }

  if (millis() - lastPrintMillis >= 50) {
    lastPrintMillis = millis();
    Serial.print("Accel:");
    Serial.print(pitchAcc, 2);
    Serial.print("\tFiltered:");
    Serial.print(pitchFiltered, 2);
    Serial.print("\tSP:");
    Serial.println(setpoint, 2);
  }
}