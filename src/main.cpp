#include <Arduino.h>
// Pin Driver L298N (Jumper ENA & ENB tetap terpasang)
const int IN1 = 27; // Motor Kiri
const int IN2 = 26; // Motor Kiri
const int IN3 = 25; // Motor Kanan
const int IN4 = 33; // Motor Kanan

// Batas PWM aman untuk motor gearbox kuning dengan baterai 3S (11-12V)
const int PWM_SPEED = 150;   // ~59% dari 255
const int STEP_DURATION = 1000; // 1 detik per gerakan
const int PAUSE_DURATION = 500; // jeda singkat antar gerakan agar tidak hentakan keras

void setMotor(int pinA, int pinB, int speed) {
  // speed: -255 s/d +255 (positif = maju, negatif = mundur, 0 = stop)
  if (speed > 0) {
    analogWrite(pinA, speed);
    analogWrite(pinB, 0);
  } else if (speed < 0) {
    analogWrite(pinA, 0);
    analogWrite(pinB, -speed);
  } else {
    analogWrite(pinA, 0);
    analogWrite(pinB, 0);
  }
}

void gerak(int kiri, int kanan, int durasiMs) {
  setMotor(IN1, IN2, kiri);
  setMotor(IN3, IN4, kanan);
  delay(durasiMs);

  // Stop sejenak
  setMotor(IN1, IN2, 0);
  setMotor(IN3, IN4, 0);
  delay(PAUSE_DURATION);
}

void setup() {
  Serial.begin(115200);
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT);
  pinMode(IN4, OUTPUT);

  setMotor(IN1, IN2, 0);
  setMotor(IN3, IN4, 0);
  Serial.println("Mulai tes motor dalam 2 detik...");
  delay(2000);
}

void loop() {
  // 1. Maju (1 detik)
  Serial.println("MAJU");
  gerak(PWM_SPEED, PWM_SPEED, STEP_DURATION);

  // 2. Mundur (1 detik)
  Serial.println("MUNDUR");
  gerak(-PWM_SPEED, -PWM_SPEED, STEP_DURATION);

  // 3. Belok Kanan (kiri maju, kanan mundur - 1 detik)
  Serial.println("KANAN");
  gerak(PWM_SPEED, -PWM_SPEED, STEP_DURATION);

  // 4. Belok Kiri (kiri mundur, kanan maju - 1 detik)
  Serial.println("KIRI");
  gerak(-PWM_SPEED, PWM_SPEED, STEP_DURATION);

  // Jeda sebelum mengulang siklus
  Serial.println("Selesai 1 siklus, jeda 2 detik...");
  delay(2000);
}