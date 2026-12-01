#include <Arduino.h>
#include <math.h>

/*
 * CPS607 A4 - Test 3: read all three ultrasonics (motors OFF)
 *
 * Every 200 ms prints:  FR  BR  FRONT  theta  d
 * Each value is the median of 3 pings (removes single bad echoes); "--" = no echo.
 * The sensors are pinged one at a time with a 12 ms gap so they don't hear each other.
 *
 * Use it to check the range of the side sensors: put the robot with its RIGHT side facing a
 * wall at 30, 60, 90, 120 cm (measure with a ruler) and see whether FR/BR read the true
 * distance and stay steady (no jumping to ~57 cm like the front sensor).
 *
 * Serial: 115200 baud.
 */

constexpr byte LEFT_MOTOR_A = 9;
constexpr byte LEFT_MOTOR_B = 6;
constexpr byte RIGHT_MOTOR_A = 5;
constexpr byte RIGHT_MOTOR_B = 3;
constexpr byte RIGHT_FRONT_TRIG = 7;
constexpr byte RIGHT_FRONT_ECHO = 8;
constexpr byte RIGHT_BACK_TRIG = 10;
constexpr byte RIGHT_BACK_ECHO = 11;
constexpr byte FRONT_TRIG = 2;
constexpr byte FRONT_ECHO = 4;

constexpr float SENSOR_SPACING_CM = 16.5f;
constexpr unsigned long ECHO_TIMEOUT_US = 15000UL;  // ~2.5 m
constexpr unsigned long PING_GAP_MS = 60;

float pingCm(byte trig, byte echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, ECHO_TIMEOUT_US);
  delay(PING_GAP_MS);
  if (us == 0) return -1;
  float cm = us / 58.2f;
  return (cm < 2.0f || cm > 250.0f) ? -1 : cm;
}

// Median of 3 pings; -1 if fewer than 2 valid
float median3Cm(byte trig, byte echo) {
  float a = pingCm(trig, echo), b = pingCm(trig, echo), c = pingCm(trig, echo);
  byte n = (a > 0) + (b > 0) + (c > 0);
  if (n == 3) return max(min(a, b), min(max(a, b), c));
  if (n == 2) return a < 0 ? (b + c) / 2 : b < 0 ? (a + c) / 2 : (a + b) / 2;
  return -1;
}

void printCm(float cm) {
  if (cm > 0) Serial.print(cm, 1); else Serial.print("--");
  Serial.print('\t');
}

void setup() {
  byte motorPins[4] = {LEFT_MOTOR_A, LEFT_MOTOR_B, RIGHT_MOTOR_A, RIGHT_MOTOR_B};
  for (byte i = 0; i < 4; i++) { pinMode(motorPins[i], OUTPUT); analogWrite(motorPins[i], 0); }
  pinMode(RIGHT_FRONT_TRIG, OUTPUT); pinMode(RIGHT_FRONT_ECHO, INPUT);
  pinMode(RIGHT_BACK_TRIG, OUTPUT);  pinMode(RIGHT_BACK_ECHO, INPUT);
  pinMode(FRONT_TRIG, OUTPUT);       pinMode(FRONT_ECHO, INPUT);
  Serial.begin(115200);
  Serial.println("A4 sensor test - motors OFF");
  Serial.println("FR\tBR\tFRONT\ttheta\td");
}

void loop() {
  float fr = median3Cm(RIGHT_FRONT_TRIG, RIGHT_FRONT_ECHO);
  float br = median3Cm(RIGHT_BACK_TRIG, RIGHT_BACK_ECHO);
  float fw = median3Cm(FRONT_TRIG, FRONT_ECHO);
  printCm(fr); printCm(br); printCm(fw);
  if (fr > 0 && br > 0) {
    float th = atan2(fr - br, SENSOR_SPACING_CM);
    Serial.print(th * RAD_TO_DEG, 1); Serial.print('\t');
    Serial.println(0.5f * (fr + br) * cos(th), 1);
  } else {
    Serial.println("--\t--");
  }
  delay(50);
}
