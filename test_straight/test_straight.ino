#include <Arduino.h>
#include <math.h>

/*
 * CPS607 A4 - Test 1: open-loop motion check (no controller)
 *
 * Pick MODE below, upload, unplug if you like, put the robot down and wait 5 s.
 *
 *  MODE_STRAIGHT : drive LEFT_PWM / RIGHT_PWM for DRIVE_MS, then stop.
 *                  Setup: wall on the RIGHT side, robot parallel, right side ~17 cm from it,
 *                         and (optional) a wall in FRONT about 1.0-1.5 m ahead.
 *                  Result: side drift (d, theta) start -> end, and speed from the front sensor.
 *
 *  MODE_PIVOT_90 : pivot left for LEFT_TURN_MS.
 *                  Setup: robot FACING a wall squarely, about 20 cm away.
 *                  Result: after the turn the same wall is on the right; theta should be ~0.
 *
 *  MODE_PIVOT_360: pivot left for SCAN_MS (used by the SCAN step of A4).
 *                  Setup: wall on the RIGHT side, robot parallel, ~17 cm away.
 *                  Result: theta after the full turn should be ~0 again.
 *
 * theta sign (same as A3): theta > 0 = nose pointing AWAY from the right wall.
 * Serial: 115200 baud. Live log while moving, summary after stopping.
 */

// ---------- Choose the test ----------
//  MODE_DEADBAND : robot on the floor. Runs the LEFT wheel alone, PWM 60 -> 200 in steps of 10
//                  (1 s each), then the RIGHT wheel alone. Watch the robot and write down the
//                  PWM printed when that wheel FIRST starts turning = its deadband.
enum TestMode { MODE_STRAIGHT, MODE_PIVOT_90, MODE_PIVOT_360, MODE_DEADBAND };
constexpr TestMode MODE = MODE_STRAIGHT;

// ---------- Pins (same as A3) ----------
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

// ---------- Parameters to try ----------
constexpr int LEFT_PWM = 150;                 // A3 straight-line values
constexpr int RIGHT_PWM = 133;
constexpr unsigned long DRIVE_MS = 3000;      // straight drive time
constexpr int TURN_PWM = 128;                 // A3 pivot PWM
constexpr unsigned long LEFT_TURN_MS = 780;   // A3: pivot left 90 deg
constexpr unsigned long SCAN_MS = 3660;       // MODE_PIVOT_360: time for one full turn (A4 SCAN_MS)
constexpr unsigned long START_DELAY_MS = 5000;

constexpr float SENSOR_SPACING_CM = 16.5f;    // distance between FR and BR sensors
constexpr unsigned long ECHO_TIMEOUT_US = 15000UL;  // ~2.5 m
constexpr unsigned long PING_GAP_MS = 12;           // quiet time between pings (crosstalk)

// Types are declared before the first function, because the Arduino IDE puts its
// auto-generated function prototypes there.
struct SideGeom { bool ok; float d, thetaDeg; };       // wall geometry from FR/BR
struct Snapshot { float fr, br, front; SideGeom g; };  // all sensors, robot standing still

// ---------- Motors (wired reversed, positive = forward) ----------
void setMotor(byte a, byte b, int pwm) {
  analogWrite(a, 0); analogWrite(b, 0);
  if (pwm > 0) analogWrite(a, pwm);
  else if (pwm < 0) analogWrite(b, -pwm);
}
void setMotors(int left, int right) {
  setMotor(LEFT_MOTOR_A, LEFT_MOTOR_B, -constrain(left, -255, 255));
  setMotor(RIGHT_MOTOR_A, RIGHT_MOTOR_B, -constrain(right, -255, 255));
}
void stopMotors() { setMotors(0, 0); }

// ---------- Ultrasonic (blocking is fine for a test) ----------
// One ping, returns cm or -1 if no valid echo.
float pingCm(byte trig, byte echo) {
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10); digitalWrite(trig, LOW);
  unsigned long us = pulseIn(echo, HIGH, ECHO_TIMEOUT_US);
  delay(PING_GAP_MS);
  if (us == 0) return -1;
  float cm = us / 58.2f;
  return (cm < 2.0f || cm > 250.0f) ? -1 : cm;
}

// Median of up to 7 pings (robot standing still). -1 if fewer than 3 valid.
float medianCm(byte trig, byte echo) {
  float v[7]; byte n = 0;
  for (byte i = 0; i < 7; i++) {
    float cm = pingCm(trig, echo);
    if (cm > 0) v[n++] = cm;
  }
  if (n < 3) return -1;
  for (byte i = 1; i < n; i++) {          // insertion sort
    float x = v[i]; int j = i - 1;
    while (j >= 0 && v[j] > x) { v[j + 1] = v[j]; j--; }
    v[j + 1] = x;
  }
  return v[n / 2];
}

SideGeom geom(float fr, float br) {
  SideGeom g = {false, 0, 0};
  if (fr <= 0 || br <= 0) return g;
  float th = atan2(fr - br, SENSOR_SPACING_CM);
  g.ok = true; g.d = 0.5f * (fr + br) * cos(th); g.thetaDeg = th * RAD_TO_DEG;
  return g;
}

Snapshot measureStill() {
  Snapshot s;
  s.fr = medianCm(RIGHT_FRONT_TRIG, RIGHT_FRONT_ECHO);
  s.br = medianCm(RIGHT_BACK_TRIG, RIGHT_BACK_ECHO);
  s.front = medianCm(FRONT_TRIG, FRONT_ECHO);
  s.g = geom(s.fr, s.br);
  return s;
}

void printCm(const char* label, float cm) {
  Serial.print(label);
  if (cm > 0) Serial.print(cm, 1); else Serial.print("--");
  Serial.print("  ");
}
void printSnapshot(const char* title, const Snapshot& s) {
  Serial.print(title);
  printCm("FR=", s.fr); printCm("BR=", s.br); printCm("FRONT=", s.front);
  if (s.g.ok) { printCm("d=", s.g.d); Serial.print("theta="); Serial.print(s.g.thetaDeg, 1); Serial.print(" deg"); }
  else Serial.print("d/theta=-- (side wall not seen)");
  Serial.println();
}

// Run the motors for durationMs while printing a live log of the sensors.
void runAndLog(int left, int right, unsigned long durationMs) {
  Serial.println("t_ms\tFR\tBR\tFRONT\ttheta_deg");
  unsigned long t0 = millis();
  setMotors(left, right);
  while (millis() - t0 < durationMs) {
    float fr = pingCm(RIGHT_FRONT_TRIG, RIGHT_FRONT_ECHO);
    float br = pingCm(RIGHT_BACK_TRIG, RIGHT_BACK_ECHO);
    float fw = pingCm(FRONT_TRIG, FRONT_ECHO);
    SideGeom g = geom(fr, br);
    Serial.print(millis() - t0); Serial.print('\t');
    Serial.print(fr, 1); Serial.print('\t');
    Serial.print(br, 1); Serial.print('\t');
    Serial.print(fw, 1); Serial.print('\t');
    if (g.ok) Serial.println(g.thetaDeg, 1); else Serial.println("--");
  }
  stopMotors();
}

void setup() {
  pinMode(LEFT_MOTOR_A, OUTPUT); pinMode(LEFT_MOTOR_B, OUTPUT);
  pinMode(RIGHT_MOTOR_A, OUTPUT); pinMode(RIGHT_MOTOR_B, OUTPUT);
  stopMotors();
  pinMode(RIGHT_FRONT_TRIG, OUTPUT); pinMode(RIGHT_FRONT_ECHO, INPUT);
  pinMode(RIGHT_BACK_TRIG, OUTPUT);  pinMode(RIGHT_BACK_ECHO, INPUT);
  pinMode(FRONT_TRIG, OUTPUT);       pinMode(FRONT_ECHO, INPUT);
  Serial.begin(115200);

  Serial.print("A4 motion test, mode = ");
  Serial.println(MODE == MODE_STRAIGHT ? "STRAIGHT" : MODE == MODE_PIVOT_90 ? "PIVOT_90" :
                 MODE == MODE_PIVOT_360 ? "PIVOT_360" : "DEADBAND");
  Serial.println("Starting in 5 s...");
  delay(START_DELAY_MS);

  if (MODE == MODE_DEADBAND) {
    for (byte wheel = 0; wheel < 2; wheel++) {
      Serial.println(wheel == 0 ? "--- LEFT wheel only ---" : "--- RIGHT wheel only ---");
      for (int pwm = 60; pwm <= 200; pwm += 10) {
        Serial.print("PWM = "); Serial.println(pwm);
        if (wheel == 0) setMotors(pwm, 0); else setMotors(0, pwm);
        delay(1000);
      }
      stopMotors();
      delay(1500);
    }
    Serial.println("Done. Press RESET to run again.");
    return;
  }

  Snapshot before = measureStill();
  printSnapshot("BEFORE: ", before);

  unsigned long runMs;
  if (MODE == MODE_STRAIGHT) { runMs = DRIVE_MS; runAndLog(LEFT_PWM, RIGHT_PWM, runMs); }
  else if (MODE == MODE_PIVOT_90) { runMs = LEFT_TURN_MS; runAndLog(-TURN_PWM, TURN_PWM, runMs); }
  else { runMs = SCAN_MS; runAndLog(-TURN_PWM, TURN_PWM, runMs); }

  delay(400);   // let the robot settle before the final measurement
  Snapshot after = measureStill();
  printSnapshot("AFTER:  ", after);

  // ---------- Summary ----------
  Serial.println("----- SUMMARY -----");
  if (MODE == MODE_STRAIGHT) {
    if (before.front > 0 && after.front > 0) {
      float travel = before.front - after.front;
      Serial.print("Travel (front sensor): "); Serial.print(travel, 1); Serial.println(" cm");
      Serial.print("Average speed: "); Serial.print(travel / (runMs / 1000.0f), 1);
      Serial.println(" cm/s (includes start-up, slightly low)");
    } else {
      Serial.println("No front wall in range, speed not measured.");
    }
    if (before.g.ok && after.g.ok) {
      float dd = after.g.d - before.g.d;
      float dth = after.g.thetaDeg - before.g.thetaDeg;
      Serial.print("Side distance change: "); Serial.print(dd, 1); Serial.println(" cm (+ = moved away from wall)");
      Serial.print("Heading change: "); Serial.print(dth, 1); Serial.println(" deg (+ = turned left)");
      if (dth > 3) Serial.println("-> Veers LEFT: lower RIGHT_PWM a little (or raise LEFT_PWM).");
      else if (dth < -3) Serial.println("-> Veers RIGHT: lower LEFT_PWM a little (or raise RIGHT_PWM).");
      else Serial.println("-> Straight enough (|heading change| <= 3 deg).");
    } else {
      Serial.println("Side wall lost before/after, drift not measured.");
    }
  } else {
    if (after.g.ok) {
      float err = after.g.thetaDeg;   // wall on the right; >0 = turned too far left
      Serial.print("Heading error after turn: "); Serial.print(err, 1); Serial.println(" deg");
      Serial.println(err > 0 ? "(+ = turned TOO FAR)" : "(- = turned NOT FAR ENOUGH)");
      if (MODE == MODE_PIVOT_90) {
        Serial.print("Suggested LEFT_TURN_MS: ");
        Serial.println(LEFT_TURN_MS - (long)lroundf(err * LEFT_TURN_MS / 90.0f));
      } else {
        // only valid if the error is small (< ~40 deg): the wall must be back on the right side
        Serial.print("Suggested SCAN_MS: ");
        Serial.println(SCAN_MS - (long)lroundf(err * SCAN_MS / 360.0f));
      }
    } else {
      Serial.println("Side sensors do not see the wall after the turn, check the setup / turn time.");
    }
  }
  Serial.println("Done. Press RESET to run again.");
}

void loop() {}
