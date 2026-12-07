#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>

// ================= KONFIGURASI WI-FI AP =================
const char* AP_SSID = "SBR-Kelompok";
const char* AP_PASS = "12345678";
WebServer server(80);

// ================= PIN DRIVER L298N =================
const int IN1 = 27; // Motor Kiri A
const int IN2 = 26; // Motor Kiri B
const int IN3 = 25; // Motor Kanan A
const int IN4 = 33; // Motor Kanan B

// ================= BATAS AMAN MOTOR KUNING (BATERAI 3S) =================
const int PWM_MAX_LIMIT = 165; // Batas aman (~65% dari 255)
int pwmDeadzone = 65;          // PWM minimal agar roda mulai bergerak (bisa dituning di web)
int manualSpeed = 120;         // Kecepatan uji gerak manual

// ================= VARIABEL KONTROL & TUNING (UNTUK TAHAP 3) =================
String currentCmd = "STOP";
float targetOffset = 0.0;      // Offset sudut untuk maju/mundur saat mode balancing
float turnOffset = 0.0;        // Selisih kiri/kanan saat belok

float Kp = 18.0;
float Ki = 0.0;
float Kd = 0.8;
float setpoint = 0.0;

// ================= FUNGSI PENGGERAK MOTOR =================
void setMotor(int pinA, int pinB, int speed) {
  if (speed == 0) {
    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
    return;
  }

  // Terapkan kompensasi deadzone & batasi PWM maksimum
  int absSpeed = abs(speed);
  absSpeed = constrain(absSpeed, pwmDeadzone, PWM_MAX_LIMIT);

  if (speed > 0) {
    analogWrite(pinA, absSpeed);
    analogWrite(pinB, 0);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, absSpeed);
  }
}

void driveRobot(int leftSpeed, int rightSpeed) {
  setMotor(IN1, IN2, leftSpeed);
  setMotor(IN3, IN4, rightSpeed);
}

// ================= HALAMAN WEB KONTROL =================
const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta name="viewport" content="width=device-width, initial-scale=1, user-scalable=no">
  <title>SBR Controller</title>
  <style>
    body { font-family: Arial, sans-serif; text-align: center; background: #121212; color: #eee; margin: 0; padding: 15px; }
    h2 { margin-bottom: 8px; color: #4fc3f7; }
    .card { background: #1e1e1e; border-radius: 12px; padding: 14px; margin: 10px auto; max-width: 360px; }
    .dpad { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; max-width: 260px; margin: 10px auto; }
    button { padding: 18px 10px; font-size: 16px; font-weight: bold; border: none; border-radius: 10px; background: #2979ff; color: white; touch-action: manipulation; }
    button:active { background: #004ecb; }
    .stop { background: #e53935; }
    .row { display: flex; justify-content: space-between; align-items: center; margin: 8px 0; font-size: 14px; }
    input[type=range] { width: 55%; }
    input[type=number] { width: 70px; padding: 4px; border-radius: 6px; border: 1px solid #555; background: #2c2c2c; color: #fff; }
  </style>
</head>
<body>
  <h2>Self-Balancing Remote</h2>
  <div class="card">
    <div id="status">Status: STOP</div>
    <div class="dpad">
      <div></div>
      <button onmousedown="sendCmd('MAJU')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('MAJU')" ontouchend="sendCmd('STOP')">MAJU</button>
      <div></div>
      <button onmousedown="sendCmd('KIRI')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('KIRI')" ontouchend="sendCmd('STOP')">KIRI</button>
      <button class="stop" onclick="sendCmd('STOP')">STOP</button>
      <button onmousedown="sendCmd('KANAN')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('KANAN')" ontouchend="sendCmd('STOP')">KANAN</button>
      <div></div>
      <button onmousedown="sendCmd('MUNDUR')" onmouseup="sendCmd('STOP')" ontouchstart="sendCmd('MUNDUR')" ontouchend="sendCmd('STOP')">MUNDUR</button>
      <div></div>
    </div>
  </div>

  <div class="card">
    <div class="row">
      <span>Speed Tes: <b id="vSpd">50</b></span>
      <input type="range" min="0" max="165" value="50" oninput="vSpd.innerText=this.value; updateParam('spd', this.value)">
    </div>
    <div class="row">
      <span>Deadzone: <b id="vDz">65</b></span>
      <input type="range" min="0" max="120" value="65" oninput="vDz.innerText=this.value; updateParam('dz', this.value)">
    </div>
  </div>

  <div class="card">
    <div style="margin-bottom:6px; color:#aaa;">Tuning PID (Siap untuk Tahap 3)</div>
    <div class="row"><span>Setpoint</span><input type="number" step="0.1" value="0.0" onchange="updateParam('sp', this.value)"></div>
    <div class="row"><span>Kp</span><input type="number" step="0.5" value="18.0" onchange="updateParam('kp', this.value)"></div>
    <div class="row"><span>Ki</span><input type="number" step="0.1" value="0.0" onchange="updateParam('ki', this.value)"></div>
    <div class="row"><span>Kd</span><input type="number" step="0.05" value="0.8" onchange="updateParam('kd', this.value)"></div>
  </div>

  <script>
    function sendCmd(c) {
      document.getElementById('status').innerText = 'Status: ' + c;
      fetch('/cmd?dir=' + c);
    }
    function updateParam(k, v) {
      fetch('/set?' + k + '=' + v);
    }
  </script>
</body>
</html>
)rawliteral";

// ================= HANDLER HTTP =================
void handleRoot() {
  server.send_P(200, "text/html", HTML_PAGE);
}

void handleCmd() {
  if (server.hasArg("dir")) {
    currentCmd = server.arg("dir");
  }
  server.send(200, "text/plain", "OK");
}

void handleSet() {
  if (server.hasArg("spd")) manualSpeed = server.arg("spd").toInt();
  if (server.hasArg("dz"))  pwmDeadzone = server.arg("dz").toInt();
  if (server.hasArg("sp"))  setpoint = server.arg("sp").toFloat();
  if (server.hasArg("kp"))  Kp = server.arg("kp").toFloat();
  if (server.hasArg("ki"))  Ki = server.arg("ki").toFloat();
  if (server.hasArg("kd"))  Kd = server.arg("kd").toFloat();
  server.send(200, "text/plain", "OK");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);
  driveRobot(0, 0);

  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.print("AP Aktif! Hubungkan HP ke WiFi: ");
  Serial.println(AP_SSID);
  Serial.print("Buka browser di HP ke: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/set", handleSet);
  server.begin();
}

void loop() {
  server.handleClient();

  // Eksekusi gerak non-blocking (tanpa delay)
  if (currentCmd == "MAJU") {
    driveRobot(manualSpeed, manualSpeed);
  } else if (currentCmd == "MUNDUR") {
    driveRobot(-manualSpeed, -manualSpeed);
  } else if (currentCmd == "KIRI") {
    driveRobot(-manualSpeed, manualSpeed);
  } else if (currentCmd == "KANAN") {
    driveRobot(manualSpeed, -manualSpeed);
  } else {
    driveRobot(0, 0);
  }
}