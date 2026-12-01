#include <Arduino.h>

/*
 * CPS607 A4 - Test 2: wall colour with the front binary IR sensor (+ floor tape check)
 *
 * Motors stay OFF. Push the robot slowly by hand, straight toward a wall (square to it).
 * Do it once for a WHITE wall and once for a BLACK wall.
 *
 * Every 100 ms it prints:  FRONT distance | IR votes (out of 10) | IR on/off | colour guess | tape
 * Every time the IR switches on/off it prints the distance where it happened:
 *     ">>> IR ON  at 14.2 cm"
 * Write down the ON distance for white and for black. Then set COLOR_CHECK_CM halfway between
 * them: at that distance white must trigger the IR and black must not.
 * (If black never triggers, use about 2/3 of the white ON distance.)
 *
 * The binary IR module usually has a potentiometer for its range. Tune it so white triggers
 * clearly farther than black, then leave it alone.
 *
 * Pin 13 note: on an Uno R3 the onboard LED is driven through a buffer, so pin 13 works as an
 * input and the LED shows the sensor output (LED OFF = obstacle seen, the sensor is active LOW).
 * If the reading is stuck or weird (some clone boards), move the wire to A0 and change PROX_IR.
 *
 * Serial: 115200 baud.
 */

// ---------- Pins ----------
constexpr byte LEFT_MOTOR_A = 9;
constexpr byte LEFT_MOTOR_B = 6;
constexpr byte RIGHT_MOTOR_A = 5;
constexpr byte RIGHT_MOTOR_B = 3;
constexpr byte FRONT_TRIG = 2;
constexpr byte FRONT_ECHO = 4;
constexpr byte PROX_IR = A0;          // front binary IR (wall colour)
constexpr int PROX_ACTIVE = LOW;      // active LOW, same as A2 (A2 inverted the reading)
constexpr byte LINE_IR = 12;          // floor line-following IR (tape)
constexpr int LINE_ACTIVE = HIGH;     // same as A3 BOUNDARY_ACTIVE

// ---------- Parameters ----------
constexpr float COLOR_CHECK_CM = 10.0f;   // placeholder: distance where colour is decided (calibrate!)
constexpr float CHECK_WINDOW_CM = 1.5f;   // only guess a colour when FRONT is within +-this of COLOR_CHECK_CM
constexpr byte IR_VOTES = 10;             // IR reads per sample
constexpr byte IR_ON_VOTES = 7;           // >= this many "active" reads = IR on
constexpr unsigned long ECHO_TIMEOUT_US = 15000UL;
constexpr unsigned long PRINT_MS = 100;

bool irOn = false;
unsigned long lastPrintMs = 0;
float lastFront = -1;

float pingCm() {
  digitalWrite(FRONT_TRIG, LOW); delayMicroseconds(2);
  digitalWrite(FRONT_TRIG, HIGH); delayMicroseconds(10); digitalWrite(FRONT_TRIG, LOW);
  unsigned long us = pulseIn(FRONT_ECHO, HIGH, ECHO_TIMEOUT_US);
  if (us == 0) return -1;
  float cm = us / 58.2f;
  return (cm < 2.0f || cm > 250.0f) ? -1 : cm;
}

// Median of 3 pings, to remove single bad echoes.
float frontCm() {
  float a = pingCm(); delay(12);
  float b = pingCm(); delay(12);
  float c = pingCm();
  if (a < 0 || b < 0 || c < 0) {            // fall back to any valid one
    if (a > 0) return a; if (b > 0) return b; return c;
  }
  return max(min(a, b), min(max(a, b), c));
}

byte irVotes() {
  byte n = 0;
  for (byte i = 0; i < IR_VOTES; i++) {
    if (digitalRead(PROX_IR) == PROX_ACTIVE) n++;
    delay(1);
  }
  return n;
}

void setup() {
  // keep the motors off
  byte motorPins[4] = {LEFT_MOTOR_A, LEFT_MOTOR_B, RIGHT_MOTOR_A, RIGHT_MOTOR_B};
  for (byte i = 0; i < 4; i++) { pinMode(motorPins[i], OUTPUT); analogWrite(motorPins[i], 0); }

  pinMode(FRONT_TRIG, OUTPUT); digitalWrite(FRONT_TRIG, LOW);
  pinMode(FRONT_ECHO, INPUT);
  pinMode(PROX_IR, INPUT);      // no pull-up: the module drives the line itself
  pinMode(LINE_IR, INPUT);
  Serial.begin(115200);

  Serial.println("A4 IR colour test - motors OFF. Push the robot slowly toward a wall.");
  Serial.print("COLOR_CHECK_CM = "); Serial.println(COLOR_CHECK_CM, 1);
  Serial.println("FRONT_cm\tIR_votes\tIR\tcolour\ttape");
}

void loop() {
  float front = frontCm();
  byte votes = irVotes();
  bool on = votes >= IR_ON_VOTES;
  bool offNow = votes <= IR_VOTES - IR_ON_VOTES;   // hysteresis: needs a clear majority to switch

  // Report the distance where the IR switches state (this is the number to write down)
  if (!irOn && on) {
    irOn = true;
    Serial.print(">>> IR ON  at "); Serial.print(front, 1); Serial.println(" cm");
  } else if (irOn && offNow) {
    irOn = false;
    Serial.print(">>> IR OFF at "); Serial.print(front, 1); Serial.println(" cm");
  }

  if (millis() - lastPrintMs >= PRINT_MS) {
    lastPrintMs = millis();
    bool tape = digitalRead(LINE_IR) == LINE_ACTIVE;

    if (front > 0) Serial.print(front, 1); else Serial.print("--");
    Serial.print('\t');
    Serial.print(votes); Serial.print("/"); Serial.print(IR_VOTES); Serial.print('\t');
    Serial.print(irOn ? "ON " : "off"); Serial.print('\t');

    // Colour is only decided near the check distance (that is how A4 will use it)
    if (front > 0 && fabs(front - COLOR_CHECK_CM) <= CHECK_WINDOW_CM) Serial.print(irOn ? "WHITE" : "BLACK");
    else Serial.print("-");
    Serial.print('\t');
    Serial.println(tape ? "TAPE" : "-");
  }
}
