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

const int IN1 = 26; // Motor Kiri A
const int IN2 = 27; // Motor Kiri B
const int IN3 = 33; // Motor Kanan A
const int IN4 = 25; // Motor Kanan B

const int MOTOR_PINS[4] = {IN1, IN2, IN3, IN4};
const uint8_t PWM_RES = 8; // Resolusi 8-bit (0-255)

// ================= PARAMETER MOTOR, KICKSTART & KEAMANAN =================
const float FALL_ANGLE_LIMIT = 45.0; // Cut-off jika miring > 45 derajat
const float I_TERM_MAX = 60.0;       // Batas aman kontribusi suku I (anti-windup)

int pwmMaxLimit = 210;       // Bisa diatur live 120-255 untuk torsi tangkap dorongan
int pwmFreq = 120;           // Frekuensi PWM awal (Hz)
int pwmDeadzone = 0;         // Deadzone kinetis
int kickPwm = 26;            // Kekuatan hentakan awal
int kickMs = 10;             // Durasi hentakan awal (ms)
float angleDeadband = 0.25;  // Deadband sudut (derajat)
int manualSpeed = 120;

int8_t leftDir = 1;  // 1 = normal, -1 = terbalik
int8_t rightDir = 1; // 1 = normal, -1 = terbalik

// Status arah & timer kickstart masing-masing roda
int8_t lastDirL = 0;
int8_t lastDirR = 0;
unsigned long kickEndL = 0;
unsigned long kickEndR = 0;

// ================= KALIBRASI & FILTER IMU =================
float gyroX_offset = 0.0;
float gyroY_offset = 0.0;
float pitchAccel_offset = 0.0;
float pitchAcc = 0.0;
float pitchFiltered = 0.0;
float currentGyroRate = 0.0;

int8_t gyroAxis = 1;  // 1 = GY, 0 = GX
int8_t gyroSign = -1; // -1 atau 1

// ================= PARAMETER PID & KONTROL =================
String mode = "MANUAL"; // "MANUAL" atau "BALANCE"
String currentCmd = "STOP";

float setpoint = 1.20;
float Kp = 60.0;
float Ki = 8.0;
float Kd = 3.0;

float integralTerm = 0.0; // Sudah dalam satuan PWM (Ki * integral error)
float prevErr = 0.0;
float lastError = 0.0;
float lastP = 0.0;
float lastI = 0.0;
float lastD = 0.0;
float lastPidOutput = 0.0;
float moveOffset = 0.0;
float turnOffset = 0.0;

// Variabel diagnostik serial
int logMode = 1; // 1 = DEBUG (CSV), 2 = PLOTTER, 0 = OFF
int lastAppliedPwmL = 0;
int lastAppliedPwmR = 0;
int lastKickActive = 0;
float maxPidDtMs = 0.0;

unsigned long lastImuMicros = 0;
unsigned long lastPidMicros = 0;
unsigned long lastPrintMillis = 0;

// ================= FUNGSI HARDWARE PWM (LEDC) =================
void setupMotorPwm() {
  for (int i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcAttach(MOTOR_PINS[i], pwmFreq, PWM_RES);
    ledcWrite(MOTOR_PINS[i], 0);
#else
    ledcSetup(i, pwmFreq, PWM_RES);
    ledcAttachPin(MOTOR_PINS[i], i);
    ledcWrite(i, 0);
#endif
  }
}

void applyPwmFrequency() {
  for (int i = 0; i < 4; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcChangeFrequency(MOTOR_PINS[i], pwmFreq, PWM_RES);
#else
    ledcSetup(i, pwmFreq, PWM_RES);
#endif
  }
}

void writeMotorPwm(int idx, int duty) {
  duty = constrain(duty, 0, 255);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcWrite(MOTOR_PINS[idx], duty);
#else
  ledcWrite(idx, duty);
#endif
}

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

  if (logMode != 2) Serial.println("# Kalibrasi IMU... tahan posisi diam!");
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
    currentGyroRate = 0.0;
    integralTerm = 0.0;
    prevErr = 0.0;
    lastError = 0.0;
    lastP = 0.0;
    lastI = 0.0;
    lastD = 0.0;
    lastPidOutput = 0.0;
  }
  lastImuMicros = micros();
  lastPidMicros = micros();
  if (logMode != 2) Serial.println("# Kalibrasi IMU selesai.");
}

void updateIMU() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastImuMicros) / 1000000.0;
  if (dt <= 0.0 || dt > 0.1) dt = 0.01;
  lastImuMicros = nowMicros;

  int16_t ax, ay, az, gx, gy, gz;
  if (!readRawMPU(ax, ay, az, gx, gy, gz)) return;

  pitchAcc = calcPitchFromAccel(ax, ay, az) - pitchAccel_offset;

  float rawGyro = (gyroAxis == 1) ? (float)gy : (float)gx;
  float gyroOff = (gyroAxis == 1) ? gyroY_offset : gyroX_offset;
  float gyroRate = ((rawGyro / 131.0) - gyroOff) * gyroSign;
  currentGyroRate = gyroRate;

  // Bobot gyro lebih tinggi agar lonjakan percepatan motor tidak menipu sudut
  pitchFiltered = 0.98 * (pitchFiltered + gyroRate * dt) + 0.02 * pitchAcc;
}

// ================= FUNGSI MOTOR + KICK-START TERSINKRONISASI =================
int setMotorChannel(int idxA, int idxB, int speed, int8_t &lastDir, unsigned long &kickEndMs, bool &kickActive, unsigned long nowMs) {
  kickActive = false;
  if (speed == 0) {
    writeMotorPwm(idxA, 0);
    writeMotorPwm(idxB, 0);
    lastDir = 0;
    kickEndMs = 0;
    return 0;
  }

  int8_t dir = (speed > 0) ? 1 : -1;
  int absSpeed;

  if (mode == "BALANCE") {
    if (dir != lastDir && kickMs > 0 && kickPwm > 0) {
      kickEndMs = nowMs + (unsigned long)kickMs;
    }
    lastDir = dir;

    absSpeed = abs(speed) + pwmDeadzone;

    if (nowMs < kickEndMs) {
      kickActive = true;
      if (absSpeed < kickPwm) absSpeed = kickPwm;
    }
    absSpeed = constrain(absSpeed, 0, pwmMaxLimit);
  } else {
    lastDir = dir;
    absSpeed = constrain(abs(speed), pwmDeadzone, pwmMaxLimit);
  }

  if (dir > 0) {
    writeMotorPwm(idxA, absSpeed);
    writeMotorPwm(idxB, 0);
  } else {
    writeMotorPwm(idxA, 0);
    writeMotorPwm(idxB, absSpeed);
  }
  return absSpeed;
}

void driveRobot(int leftSpeed, int rightSpeed) {
  unsigned long nowMs = millis(); // Satu referensi waktu agar roda kiri-kanan selalu sinkron
  bool kL = false;
  bool kR = false;
  int pwmL = setMotorChannel(0, 1, leftSpeed * leftDir, lastDirL, kickEndL, kL, nowMs);
  int pwmR = setMotorChannel(2, 3, rightSpeed * rightDir, lastDirR, kickEndR, kR, nowMs);

  lastAppliedPwmL = (leftSpeed == 0) ? 0 : ((leftSpeed > 0) ? pwmL : -pwmL);
  lastAppliedPwmR = (rightSpeed == 0) ? 0 : ((rightSpeed > 0) ? pwmR : -pwmR);
  lastKickActive = (kL || kR) ? 1 : 0;
}

// ================= FUNGSI LOGGING SERIAL =================
void printConfigSnapshot() {
  if (logMode != 1) return;
  Serial.print("# CFG | mode="); Serial.print(mode);
  Serial.print(" SP="); Serial.print(setpoint, 2);
  Serial.print(" Kp="); Serial.print(Kp, 2);
  Serial.print(" Ki="); Serial.print(Ki, 2);
  Serial.print(" Kd="); Serial.print(Kd, 3);
  Serial.print(" MaxPWM="); Serial.print(pwmMaxLimit);
  Serial.print(" Dz="); Serial.print(pwmDeadzone);
  Serial.print(" Kpwm="); Serial.print(kickPwm);
  Serial.print(" Kms="); Serial.print(kickMs);
  Serial.print(" Freq="); Serial.print(pwmFreq);
  Serial.print(" Db="); Serial.print(angleDeadband, 2);
  Serial.print(" Gyro="); Serial.print(gyroAxis == 1 ? "GY" : "GX");
  Serial.print(" Sign="); Serial.println(gyroSign);
}

void printSerialLog() {
  if (logMode == 0) return;

  if (millis() - lastPrintMillis < 30) return;
  lastPrintMillis = millis();

  if (logMode == 1) {
    Serial.print(millis()); Serial.print(",");
    Serial.print(maxPidDtMs, 1); Serial.print(",");
    Serial.print(pitchAcc, 2); Serial.print(",");
    Serial.print(pitchFiltered, 2); Serial.print(",");
    Serial.print(lastError, 2); Serial.print(",");
    Serial.print(currentGyroRate, 2); Serial.print(",");
    Serial.print(lastP, 2); Serial.print(",");
    Serial.print(lastI, 2); Serial.print(",");
    Serial.print(lastD, 2); Serial.print(",");
    Serial.print(lastPidOutput, 1); Serial.print(",");
    Serial.print(lastAppliedPwmL); Serial.print(",");
    Serial.print(lastAppliedPwmR); Serial.print(",");
    Serial.println(lastKickActive);
  } else if (logMode == 2) {
    Serial.print("Acc:"); Serial.print(pitchAcc, 2);
    Serial.print("\tPitch:"); Serial.print(pitchFiltered, 2);
    Serial.print("\tGyro:"); Serial.print(currentGyroRate, 2);
    Serial.print("\tP:"); Serial.print(lastP, 2);
    Serial.print("\tI:"); Serial.print(lastI, 2);
    Serial.print("\tD:"); Serial.print(lastD, 2);
    Serial.print("\tPWM:"); Serial.println(lastAppliedPwmL);
  }

  maxPidDtMs = 0.0;
}

// ================= KONTROL PID BALANCING (DENGAN ANTI-WINDUP) =================
void updateBalancingPID() {
  unsigned long nowMicros = micros();
  float rawDtMs = (nowMicros - lastPidMicros) / 1000.0;
  if (rawDtMs < 8.0) return; // Target ~100 Hz

  if (rawDtMs > maxPidDtMs) maxPidDtMs = rawDtMs;

  float dt = rawDtMs / 1000.0;
  if (dt > 0.05) dt = 0.01;
  lastPidMicros = nowMicros;

  if (fabs(pitchFiltered - setpoint) > FALL_ANGLE_LIMIT) {
    integralTerm = 0.0;
    prevErr = 0.0;
    lastError = setpoint - pitchFiltered;
    lastP = 0.0;
    lastI = 0.0;
    lastD = 0.0;
    lastPidOutput = 0.0;
    driveRobot(0, 0);
    return;
  }

  float targetAngle = setpoint + moveOffset;
  float error = targetAngle - pitchFiltered;
  lastError = error;

  // Reset integral saat melewati titik nol agar tidak melempar balik berlebihan
  if ((error > 0.0 && prevErr < 0.0) || (error < 0.0 && prevErr > 0.0)) {
    integralTerm = 0.0;
  }
  prevErr = error;

  if (fabs(error) < angleDeadband && fabs(turnOffset) < 1.0) {
    lastP = 0.0;
    lastI = 0.0;
    lastD = 0.0;
    lastPidOutput = 0.0;
    driveRobot(0, 0);
    return;
  }

  float derivative = -currentGyroRate;
  lastP = Kp * error;
  lastD = Kd * derivative;

  // Conditional Integration Anti-Windup:
  // Hentikan akumulasi I saat PWM sudah mentok dan batasi maksimum +-I_TERM_MAX
  if (Ki <= 0.001f) {
    integralTerm = 0.0;
  } else {
    float candI = constrain(integralTerm + (Ki * error * dt), -I_TERM_MAX, I_TERM_MAX);
    float candOut = lastP + candI + lastD;
    if (fabs(candOut) < (float)pwmMaxLimit || (error * integralTerm < 0.0f)) {
      integralTerm = candI;
    }
  }
  lastI = integralTerm;

  float output = lastP + lastI + lastD;
  lastPidOutput = output;

  int leftCmd = (int)round(output + turnOffset);
  int rightCmd = (int)round(output - turnOffset);

  leftCmd = constrain(leftCmd, -pwmMaxLimit, pwmMaxLimit);
  rightCmd = constrain(rightCmd, -pwmMaxLimit, pwmMaxLimit);

  driveRobot(leftCmd, rightCmd);
}

// ================= WEBAPP TUNING LIVE (SP -5..5 DETAIL 0.0x, KP HINGGA 150) =================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>PID Live Tuner</title>
  <style>
    body { font-family: Arial, sans-serif; text-align: center; background: #121212; color: #eee; margin: 0; padding: 12px; }
    .card { background: #1e1e1e; border-radius: 12px; padding: 12px; margin: 9px auto; max-width: 400px; }
    .card-title { font-size: 12px; color: #90caf9; text-transform: uppercase; letter-spacing: 0.5px; margin-bottom: 6px; font-weight: bold; }
    .mode-btn { padding: 8px 10px; margin: 3px; border-radius: 8px; border: none; font-weight: bold; background: #444; color: #fff; font-size: 12px; }
    .active { background: #00c853; color: #000; }
    .inv-on { background: #ffab00; color: #000; }
    .gyro-btn { background: #26a69a; color: #000; }
    .log-btn { background: #7e57c2; color: #fff; }
    .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 7px; max-width: 250px; margin: 8px auto; }
    button.ctrl { padding: 14px 6px; font-size: 14px; font-weight: bold; border: none; border-radius: 10px; background: #2979ff; color: white; touch-action: manipulation; }
    .stop { background: #e53935; }
    .apply-btn { width: 100%; padding: 11px; margin-top: 8px; border: none; border-radius: 8px; background: #00b0ff; color: #000; font-weight: bold; font-size: 14px; }
    .sub-btn { padding: 6px 8px; border: none; border-radius: 7px; background: #ffb300; color: #000; font-weight: bold; font-size: 11px; }
    .step-btn { padding: 6px 8px; border: none; border-radius: 6px; background: #37474f; color: #fff; font-weight: bold; font-size: 11px; }
    .row { display: flex; justify-content: space-between; align-items: center; margin: 7px 0; font-size: 12px; gap: 5px; }
    .row span { min-width: 68px; text-align: left; }
    input[type=range] { flex: 1; }
    input[type=number] { width: 62px; padding: 4px; border-radius: 6px; border: 1px solid #555; background: #2c2c2c; color: #fff; font-size: 12px; }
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
      <button id="btnPoll" class="mode-btn active" onclick="togglePoll()">POLL: ON</button>
    </div>
    <div style="margin-top:6px;">
      <button id="btnGaxis" class="mode-btn gyro-btn" onclick="toggleGyroAxis()">GYRO: GY</button>
      <button id="btnGsign" class="mode-btn gyro-btn" onclick="toggleGyroSign()">SIGN: -1</button>
      <button id="btnLog" class="mode-btn log-btn" onclick="cycleLogMode()">LOG: DEBUG</button>
    </div>
    <div class="telemetry">
      <span>Angle: <b id="tAng">0.00</b>&deg;</span>
      <span>SP: <b id="tSp">1.20</b>&deg;</span>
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
    <div class="card-title">Tuning PID &amp; Setpoint (-5.00 s/d +5.00)</div>
    <div class="row">
      <span>Setpoint</span>
      <input id="nSp" type="number" step="0.01" value="1.20" oninput="sSp.value=this.value">
      <button class="step-btn" onclick="nudgeSp(-0.05)">-0.05</button>
      <button class="step-btn" onclick="nudgeSp(0.05)">+0.05</button>
      <button class="sub-btn" onclick="setCurrentAsSetpoint()">SET NOL</button>
    </div>
    <div class="row">
      <span style="color:#888;font-size:11px;">-5&deg; .. +5&deg;</span>
      <input id="sSp" type="range" min="-5" max="5" step="0.02" value="1.20" oninput="nSp.value=Number(this.value).toFixed(2); sendPidLive()">
    </div>

    <div class="row">
      <span>Kp</span>
      <input id="nKp" type="number" step="0.5" value="30.5" oninput="sKp.value=this.value">
      <input id="sKp" type="range" min="0" max="50" step="0.5" value="60.0" oninput="nKp.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Ki</span>
      <input id="nKi" type="number" step="0.1" value="20.0" oninput="sKi.value=this.value">
      <input id="sKi" type="range" min="0" max="30" step="0.1" value="8.0" oninput="nKi.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Kd</span>
      <input id="nKd" type="number" step="0.05" value="0.7" oninput="sKd.value=this.value">
      <input id="sKd" type="range" min="0" max="3" step="0.05" value="3.00" oninput="nKd.value=this.value; sendPidLive()">
    </div>
  </div>

  <div class="card">
    <div class="card-title">Motor Response (Max PWM, Kickstart &amp; Freq)</div>
    <div class="row">
      <span>Max PWM</span>
      <input id="nMpwm" type="number" step="5" value="210" oninput="sMpwm.value=this.value">
      <input id="sMpwm" type="range" min="120" max="255" step="5" value="210" oninput="nMpwm.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Deadzone</span>
      <input id="nDz" type="number" step="1" value="0" oninput="sDz.value=this.value">
      <input id="sDz" type="range" min="0" max="80" step="1" value="0" oninput="nDz.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Kick PWM</span>
      <input id="nKpwm" type="number" step="1" value="26" oninput="sKpwm.value=this.value">
      <input id="sKpwm" type="range" min="0" max="120" step="1" value="26" oninput="nKpwm.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Kick (ms)</span>
      <input id="nKms" type="number" step="1" value="10" oninput="sKms.value=this.value">
      <input id="sKms" type="range" min="0" max="60" step="1" value="10" oninput="nKms.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Freq PWM</span>
      <input id="nFreq" type="number" step="10" value="120" oninput="sFreq.value=this.value">
      <input id="sFreq" type="range" min="50" max="1000" step="10" value="120" oninput="nFreq.value=this.value; sendPidLive()">
    </div>

    <div class="row">
      <span>Deadband&deg;</span>
      <input id="nDb" type="number" step="0.05" value="0.25" oninput="sDb.value=this.value">
      <input id="sDb" type="range" min="0" max="2.0" step="0.05" value="0.25" oninput="nDb.value=this.value; sendPidLive()">
    </div>

    <button class="apply-btn" onclick="sendPidLive()">TERAPKAN SEMUA NILAI (APPLY)</button>
  </div>

  <script>
    let lastAngle = 0;
    let invL = false;
    let invR = false;
    let gAxis = 1;
    let gSign = -1;
    let logMode = 1;
    let pollEnabled = true;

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

    function togglePoll() {
      pollEnabled = !pollEnabled;
      const b = document.getElementById('btnPoll');
      b.innerText = 'POLL: ' + (pollEnabled ? 'ON' : 'OFF');
      b.className = 'mode-btn' + (pollEnabled ? ' active' : '');
    }

    function toggleGyroAxis() {
      gAxis = (gAxis === 1) ? 0 : 1;
      document.getElementById('btnGaxis').innerText = 'GYRO: ' + (gAxis === 1 ? 'GY' : 'GX');
      fetch(`/set?gaxis=${gAxis}`);
    }

    function toggleGyroSign() {
      gSign = (gSign === -1) ? 1 : -1;
      document.getElementById('btnGsign').innerText = 'SIGN: ' + (gSign > 0 ? '+1' : '-1');
      fetch(`/set?gsign=${gSign}`);
    }

    function cycleLogMode() {
      logMode = (logMode + 1) % 3;
      const names = ['OFF', 'DEBUG', 'PLOTTER'];
      document.getElementById('btnLog').innerText = 'LOG: ' + names[logMode];
      fetch(`/set?log=${logMode}`);
    }

    function sendCmd(c) {
      fetch('/cmd?dir=' + c);
    }

    function nudgeSp(delta) {
      let v = parseFloat(document.getElementById('nSp').value) || 0;
      v = Math.max(-5, Math.min(5, v + delta));
      document.getElementById('nSp').value = v.toFixed(2);
      document.getElementById('sSp').value = v.toFixed(2);
      sendPidLive();
    }

    function sendPidLive() {
      const sp   = document.getElementById('nSp').value;
      const kp   = document.getElementById('nKp').value;
      const ki   = document.getElementById('nKi').value;
      const kd   = document.getElementById('nKd').value;
      const mpwm = document.getElementById('nMpwm').value;
      const dz   = document.getElementById('nDz').value;
      const kpwm = document.getElementById('nKpwm').value;
      const kms  = document.getElementById('nKms').value;
      const freq = document.getElementById('nFreq').value;
      const db   = document.getElementById('nDb').value;
      fetch(`/set?sp=${sp}&kp=${kp}&ki=${ki}&kd=${kd}&mpwm=${mpwm}&dz=${dz}&kpwm=${kpwm}&kms=${kms}&freq=${freq}&db=${db}`);
    }

    function setCurrentAsSetpoint() {
      const clamped = Math.max(-5, Math.min(5, lastAngle));
      document.getElementById('nSp').value = clamped.toFixed(2);
      document.getElementById('sSp').value = clamped.toFixed(2);
      sendPidLive();
    }

    setInterval(() => {
      if (!pollEnabled) return;
      fetch('/status').then(r => r.json()).then(d => {
        lastAngle = d.ang;
        document.getElementById('tAng').innerText = d.ang.toFixed(2);
        document.getElementById('tSp').innerText = d.sp.toFixed(2);
        document.getElementById('tOut').innerText = Math.round(d.out);
      }).catch(() => {});
    }, 800);
  </script>
</body>
</html>
)rawliteral";

void sendTextOK() {
  server.sendHeader("Connection", "close");
  server.send(200, "text/plain", "OK");
}

void handleRoot() {
  server.sendHeader("Connection", "close");
  server.send_P(200, "text/html", HTML_PAGE);
}

void handleMode() {
  if (server.hasArg("val")) {
    mode = server.arg("val");
    integralTerm = 0.0;
    prevErr = 0.0;
    lastError = 0.0;
    lastP = 0.0;
    lastI = 0.0;
    lastD = 0.0;
    lastPidOutput = 0.0;
    moveOffset = 0.0;
    turnOffset = 0.0;
    lastPidMicros = micros();
    driveRobot(0, 0);
    printConfigSnapshot();
  }
  sendTextOK();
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
  sendTextOK();
}

void handleSet() {
  if (server.hasArg("mpwm"))  pwmMaxLimit = constrain(server.arg("mpwm").toInt(), 120, 255);
  if (server.hasArg("dz"))    pwmDeadzone = constrain(server.arg("dz").toInt(), 0, 120);
  if (server.hasArg("sp"))    setpoint = server.arg("sp").toFloat();
  if (server.hasArg("kp"))    Kp = server.arg("kp").toFloat();
  if (server.hasArg("ki"))    Ki = server.arg("ki").toFloat();
  if (server.hasArg("kd"))    Kd = server.arg("kd").toFloat();
  if (server.hasArg("kpwm"))  kickPwm = constrain(server.arg("kpwm").toInt(), 0, pwmMaxLimit);
  if (server.hasArg("kms"))   kickMs = constrain(server.arg("kms").toInt(), 0, 80);
  if (server.hasArg("db"))    angleDeadband = constrain(server.arg("db").toFloat(), 0.0f, 3.0f);
  if (server.hasArg("invL"))  leftDir = (server.arg("invL").toInt() < 0) ? -1 : 1;
  if (server.hasArg("invR"))  rightDir = (server.arg("invR").toInt() < 0) ? -1 : 1;
  if (server.hasArg("gaxis")) gyroAxis = (server.arg("gaxis").toInt() == 0) ? 0 : 1;
  if (server.hasArg("gsign")) gyroSign = (server.arg("gsign").toInt() < 0) ? -1 : 1;

  if (server.hasArg("log")) {
    logMode = constrain(server.arg("log").toInt(), 0, 2);
    if (logMode == 1) {
      printConfigSnapshot();
      Serial.println("ms,dt_ms,acc,pitch,err,gyro,P,I,D,out,pwmL,pwmR,kick");
    }
  } else {
    printConfigSnapshot();
  }

  if (server.hasArg("freq")) {
    int newFreq = constrain(server.arg("freq").toInt(), 50, 2000);
    if (newFreq != pwmFreq) {
      pwmFreq = newFreq;
      applyPwmFrequency();
    }
  }

  integralTerm = 0.0;
  sendTextOK();
}

void handleCal() {
  driveRobot(0, 0);
  calibrateMPU();
  sendTextOK();
}

void handleStatus() {
  String json = "{\"ang\":" + String(pitchFiltered, 2) +
                ",\"sp\":" + String(setpoint, 2) +
                ",\"out\":" + String(lastPidOutput, 1) + "}";
  server.sendHeader("Connection", "close");
  server.send(200, "application/json", json);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  setupMotorPwm();
  driveRobot(0, 0);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  writeMPU(0x6B, 0x00); // Bangunkan MPU-6050
  writeMPU(0x1A, 0x03); // Hardware DLPF 44 Hz untuk meredam getaran motor
  delay(100);
  calibrateMPU();

  WiFi.softAP(AP_SSID, AP_PASS);
  if (logMode != 2) {
    Serial.print("# AP IP: http://");
    Serial.println(WiFi.softAPIP());
  }

  server.on("/", handleRoot);
  server.on("/mode", handleMode);
  server.on("/cmd", handleCmd);
  server.on("/set", handleSet);
  server.on("/cal", handleCal);
  server.on("/status", handleStatus);
  server.begin();

  if (logMode == 1) {
    printConfigSnapshot();
    Serial.println("ms,dt_ms,acc,pitch,err,gyro,P,I,D,out,pwmL,pwmR,kick");
  }

  lastImuMicros = micros();
  lastPidMicros = micros();
}

void loop() {
  server.handleClient();
  updateIMU();

  if (mode == "MANUAL") {
    lastError = setpoint - pitchFiltered;
    lastP = 0.0;
    lastI = 0.0;
    lastD = 0.0;
    lastPidOutput = 0.0;
    if (currentCmd == "MAJU") driveRobot(manualSpeed, manualSpeed);
    else if (currentCmd == "MUNDUR") driveRobot(-manualSpeed, -manualSpeed);
    else if (currentCmd == "KIRI") driveRobot(-manualSpeed, manualSpeed);
    else if (currentCmd == "KANAN") driveRobot(manualSpeed, -manualSpeed);
    else driveRobot(0, 0);
  } else {
    updateBalancingPID();
  }

  printSerialLog();
}