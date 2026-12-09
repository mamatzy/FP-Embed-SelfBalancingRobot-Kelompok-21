#include <Arduino.h>
#include <Wire.h>
#include <math.h>

// Pinout I2C sesuai konfigurasi rangkaian
const int SDA_PIN = 13;
const int SCL_PIN = 14;
const uint8_t MPU_ADDR = 0x68;

// Offset kalibrasi awal (diisi otomatis saat startup)
float gyroX_offset = 0.0;
float gyroY_offset = 0.0;
float pitchAccel_offset = 0.0;

// Sudut & waktu loop
float pitchAngle = 0.0;
unsigned long lastMicros = 0;

void writeMPU(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission(true);
}

bool readRawMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B); // Mulai baca dari ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) {
    return false;
  }

  uint8_t bytesReceived = Wire.requestFrom(MPU_ADDR, (uint8_t)14, (uint8_t)true);
  if (bytesReceived != 14) {
    return false;
  }

  ax = (Wire.read() << 8) | Wire.read();
  ay = (Wire.read() << 8) | Wire.read();
  az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // Lewati suhu (TEMP_OUT_H/L)
  gx = (Wire.read() << 8) | Wire.read();
  gy = (Wire.read() << 8) | Wire.read();
  gz = (Wire.read() << 8) | Wire.read();
  return true;
}

float calcPitchFromAccel(int16_t ax, int16_t ay, int16_t az) {
  // Sudut pitch (derajat) berdasarkan percepatan gravitasi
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

  Serial.println("Kalibrasi MPU6050... jaga sensor tetap diam!");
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
    gyroX_offset = (sumGx / (float)validCount) / 131.0; // LSB sensitivity +/-250 dps = 131
    gyroY_offset = (sumGy / (float)validCount) / 131.0;
    pitchAccel_offset = sumPitchAcc / (float)validCount;
    pitchAngle = 0.0;
  }

  Serial.print("Kalibrasi selesai. GyroX_off=");
  Serial.print(gyroX_offset, 3);
  Serial.print(" deg/s | Pitch_off=");
  Serial.println(pitchAccel_offset, 2);
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000); // Fast mode I2C 400 kHz

  // Bangunkan MPU-6050 dari mode sleep (PWR_MGMT_1 = 0x6B)
  writeMPU(0x6B, 0x00);
  delay(100);

  // Cek koneksi I2C
  int16_t ax, ay, az, gx, gy, gz;
  if (!readRawMPU(ax, ay, az, gx, gy, gz)) {
    Serial.println("MPU6050 tidak terdeteksi! Cek wiring VCC(3V3), GND, SDA(13), SCL(14).");
    while (true) {
      delay(1000);
    }
  }

  calibrateMPU();
  lastMicros = micros();
}

void loop() {
  unsigned long nowMicros = micros();
  float dt = (nowMicros - lastMicros) / 1000000.0;
  if (dt <= 0.0 || dt > 0.1) {
    dt = 0.01;
  }
  lastMicros = nowMicros;

  int16_t ax, ay, az, gx, gy, gz;
  if (!readRawMPU(ax, ay, az, gx, gy, gz)) {
    Serial.println("Gagal membaca data I2C");
    delay(20);
    return;
  }

  float pitchAcc = calcPitchFromAccel(ax, ay, az) - pitchAccel_offset;
  float gyroRateY = ((float)gy / 131.0) - gyroY_offset;

  // Complementary filter (0.98 gyro + 0.02 accelerometer)
  pitchAngle = 0.98 * (pitchAngle + gyroRateY * dt) + 0.02 * pitchAcc;

  // Format rapi untuk Serial Monitor & Serial Plotter
  Serial.print("Pitch_Accel:");
  Serial.print(pitchAcc, 2);
  Serial.print("\tPitch_Filtered:");
  Serial.println(pitchAngle, 2);

  delay(10);
}