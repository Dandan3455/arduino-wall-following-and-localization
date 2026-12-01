#include <Arduino.h>
#include <math.h>

/*
 * CPS607 Assignment 3 - right wall following
 *
 * Sensors:  three ultrasonic sensors, triggered one at a time (non-blocking) so they don't interfere.
 *           Each reading goes through a 3-sample median and a low-pass filter.
 *           No echo = invalid reading (not 0 cm).
 * Geometry: theta = atan2(d_fr - d_br, L),  d = (d_fr + d_br)/2 * cos(theta)
 * Control:  omega = -(KP_D*e_d + KI_D*integral(e_d)) - KP_TH*theta,  e_d = d - 15
 *           omega is mapped to a left/right PWM difference, forward speed stays constant.
 *           Units: cm, rad. theta > 0 = nose pointing away from the wall, omega > 0 = turn left.
 *
 * FSM: WAIT_START -> FIND_WALL -> WALL_FOLLOW <-> VERIFY_CORNER
 *      front wall               -> TURN_LEFT -> RECOVER
 *      front wall + FR lost     -> BEND_LEFT -> RECOVER
 *      FR lost, front clear     -> PROBE (pivot left ~30 deg, look again)
 *          wall appears         -> BEND_LEFT -> RECOVER
 *          still nothing        -> UNPROBE -> ADVANCE_RIGHT -> TURN_RIGHT -> RECOVER
 *
 * Why PROBE: a wall angled more than ~25 deg to the sensor reflects the ping away, so the
 * steep slope looks the same as an outside corner until the robot turns toward it.
 */

// Pins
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
constexpr byte BOUNDARY_IR = 12;
constexpr int BOUNDARY_ACTIVE = HIGH;

// Motion (measured on our robot)
constexpr int LEFT_PWM = 205;            // straight-line PWM, left wheel (constant vx)
constexpr int RIGHT_PWM = 133;           // straight-line PWM, right wheel
constexpr int TURN_PWM = 128;            // pivot turns: wheels run in opposite directions
constexpr unsigned long LEFT_TURN_MS = 780;   // pivot left 90 deg
constexpr unsigned long RIGHT_TURN_MS = 350;  // max time for the right pivot (it usually stops earlier when aligned)

// FSM timing / thresholds
constexpr unsigned long START_DELAY_MS = 5000;   // wait after power-on
constexpr unsigned long VERIFY_SETTLE_MS = 200;  // let the robot stop moving before re-measuring
constexpr unsigned long RIGHT_ADVANCE_MS = 800;  // drive forward after a right corner is confirmed, so the axle clears it
constexpr unsigned long RECOVER_MAX_MS = 3000;   // give up aligning after this and go to WALL_FOLLOW
constexpr unsigned long FALSE_ALARM_HOLD_MS = 600; // no new VERIFY right after a false alarm
constexpr unsigned long PROBE_MS = LEFT_TURN_MS * 30 / 90;  // ~30 deg probe pivot
constexpr float PROBE_SEEN_CM = 35.0f;            // FR closer than this after probing = slope, not corner
constexpr byte RIGHT_LOST_SAMPLES = 5;            // FR must be lost this many times in a row to trigger VERIFY
constexpr byte FRONT_VOTES_NEEDED = 3;            // all 3 front samples must agree before turning left
constexpr unsigned long BEND_LEFT_MAX_MS = LEFT_TURN_MS * 60 / 90;  // BEND_LEFT turns at most ~60 deg
constexpr unsigned long RIGHT_TURN_MIN_MS = 250;  // ignore side readings at the start of a right turn (old wall edge)
constexpr byte TURN_ALIGNED_SAMPLES = 2;          // aligned samples in a row that end the right turn

// Ranging
constexpr float SENSOR_SPACING_CM = 16.5f;  // L, distance between the two side sensors
constexpr float TARGET_CM = 15.0f;          // desired distance to the wall
constexpr float WALL_PRESENT_CM = 40.0f;    // both sides must be under this to compute theta/d
constexpr float WALL_LOST_CM = 50.0f;       // over this (or no echo) counts as "wall lost"
constexpr float FRONT_TURN_CM = 18.0f;      // front wall closer than this -> check for left corner
constexpr float FRONT_GUARD_CM = 12.0f;     // collision guard used in FIND/RECOVER
constexpr float TOO_CLOSE_CM = 7.0f;        // side too close -> pivot left first
constexpr float MAX_THETA_RAD = 50.0f * DEG_TO_RAD;  // larger angles are not trusted
constexpr float NOSE_IN_RAD = -12.0f * DEG_TO_RAD;    // theta below this = nose pointing into the wall
constexpr float FRONT_WALL_RATIO = 0.6f;    // front reading must be < 60% of d/sin|theta| to count as a real front wall
constexpr float JUMP_RESET_CM = 10.0f;      // big jump -> skip low-pass and take the new value
constexpr float FILTER_ALPHA = 0.5f;        // low-pass weight
constexpr unsigned long ECHO_TIMEOUT_US = 15000UL;  // ~2.5 m
constexpr unsigned long TRIGGER_GAP_US = 12000UL;   // quiet time between pings (crosstalk)
constexpr unsigned long SAMPLE_FRESH_MS = 200;      // readings older than this are ignored

// Controller
constexpr float KP_D = 0.04f;      // rad/s per cm
constexpr float KI_D = 0.02f;      // rad/s per cm*s
constexpr float KP_TH = 2.0f;      // rad/s per rad
constexpr float I_LIMIT = 10.0f;   // integral clamp (max I contribution = 0.2 rad/s)
constexpr float MAX_OMEGA = 0.8f;  // rad/s
constexpr float MAX_STEER = 0.45f; // at MAX_OMEGA each wheel changes by 45%
constexpr float STABLE_THETA_RAD = 15.0f * DEG_TO_RAD;  // "aligned" check in FIND/RECOVER
constexpr float STABLE_DIST_CM = 6.0f;
constexpr byte STABLE_SAMPLES = 3;

// State
enum State { WAIT_START, FIND_WALL, WALL_FOLLOW, VERIFY_CORNER, PROBE, UNPROBE,
             BEND_LEFT, ADVANCE_RIGHT, TURN_LEFT, TURN_RIGHT, RECOVER, STOPPED };
enum EchoPhase { ECHO_IDLE, WAIT_RISE, WAIT_FALL };
enum SensorId { FR = 0, BR = 1, FRONT = 2 };

struct RangeSensor {
  byte trig, echo;
  float hist[3];        // last 3 valid readings (median filter)
  byte histN, histIdx;
  float filtered;       // median + low-pass result
  bool valid;           // was the last reading valid
  unsigned long sampleMs, seq;  // time of last reading, reading counter
  byte lostCount;       // readings in a row with no wall
  byte nearCount;       // readings in a row under FRONT_TURN_CM
  byte guardCount;      // readings in a row under FRONT_GUARD_CM
};

RangeSensor sensors[3] = {
  {RIGHT_FRONT_TRIG, RIGHT_FRONT_ECHO, {0, 0, 0}, 0, 0, 0, false, 0, 0, 0, 0, 0},
  {RIGHT_BACK_TRIG,  RIGHT_BACK_ECHO,  {0, 0, 0}, 0, 0, 0, false, 0, 0, 0, 0, 0},
  {FRONT_TRIG,       FRONT_ECHO,       {0, 0, 0}, 0, 0, 0, false, 0, 0, 0, 0, 0}
};

State state = WAIT_START;
EchoPhase echoPhase = ECHO_IDLE;
byte activeSensor = 0;
unsigned long triggerUs = 0, echoStartUs = 0, echoDoneUs = 0;
unsigned long stateMs = 0, falseAlarmMs = 0;

// Geometry
bool geomValid = false, newGeom = false;
unsigned long seenSeq[3] = {0, 0, 0};
float theta = 0, distCm = 0, distErr = 0;

// Controller
float integ = 0, omega = 0;
unsigned long lastCtrlMs = 0;
byte stableCount = 0;
int leftOut = 0, rightOut = 0;

// VERIFY_CORNER / PROBE votes
byte votesFront = 0, votesFrLost = 0, votesFrSeen = 0, samplesFront = 0, samplesFr = 0;
unsigned long verifySeq[3] = {0, 0, 0};

// Arduino puts auto prototypes above the enums, so declare this ourselves.
void enterState(State next);

// Motors
void setMotor(byte a, byte b, int pwm) {
  analogWrite(a, 0); analogWrite(b, 0);
  if (pwm > 0) analogWrite(a, pwm);
  else if (pwm < 0) analogWrite(b, -pwm);
}
void setMotors(int left, int right) {
  left = constrain(left, -255, 255); right = constrain(right, -255, 255);
  if (left == leftOut && right == rightOut) return;
  leftOut = left; rightOut = right;
  setMotor(LEFT_MOTOR_A, LEFT_MOTOR_B, -left);    // motors are wired reversed, so flip sign (positive = forward)
  setMotor(RIGHT_MOTOR_A, RIGHT_MOTOR_B, -right);
}
void stopMotors() { setMotors(0, 0); }
void driveStraight() { setMotors(LEFT_PWM, RIGHT_PWM); }
void pivotLeft() { setMotors(-TURN_PWM, TURN_PWM); }
void pivotRight() { setMotors(TURN_PWM, -TURN_PWM); }

// Ultrasonic (non-blocking)
float median3(float a, float b, float c) {
  return max(min(a, b), min(max(a, b), c));
}
void finishEcho(bool received, unsigned long durationUs) {
  RangeSensor& s = sensors[activeSensor];
  float cm = durationUs / 58.2f;
  bool ok = received && cm >= 2.0f && cm <= 250.0f;
  if (ok) {
    s.hist[s.histIdx] = cm; s.histIdx = (s.histIdx + 1) % 3;
    if (s.histN < 3) s.histN++;
    float m = s.histN >= 3 ? median3(s.hist[0], s.hist[1], s.hist[2]) : cm;
    if (!s.valid || fabs(m - s.filtered) > JUMP_RESET_CM) s.filtered = m;
    else s.filtered += FILTER_ALPHA * (m - s.filtered);
  } else {
    s.histN = 0; s.histIdx = 0;
  }
  s.valid = ok; s.sampleMs = millis(); s.seq++;
  bool lost = !ok || cm > WALL_LOST_CM;
  s.lostCount = lost ? min(s.lostCount + 1, 5) : 0;
  s.nearCount = (ok && cm < FRONT_TURN_CM) ? min(s.nearCount + 1, 5) : 0;
  s.guardCount = (ok && cm < FRONT_GUARD_CM) ? min(s.guardCount + 1, 5) : 0;
  echoPhase = ECHO_IDLE; echoDoneUs = micros();
  activeSensor = (activeSensor + 1) % 3;
}

void updateSensors() {
  unsigned long now = micros();
  RangeSensor& s = sensors[activeSensor];
  if (echoPhase == WAIT_RISE) {
    if (digitalRead(s.echo) == HIGH) { echoStartUs = now; echoPhase = WAIT_FALL; }
    else if (now - triggerUs >= ECHO_TIMEOUT_US) finishEcho(false, 0);
    return;
  }
  if (echoPhase == WAIT_FALL) {
    if (digitalRead(s.echo) == LOW) finishEcho(true, now - echoStartUs);
    else if (now - echoStartUs >= ECHO_TIMEOUT_US) finishEcho(false, 0);
    return;
  }
  // ECHO_IDLE
  if (now - echoDoneUs < TRIGGER_GAP_US) return;
  if (digitalRead(s.echo) == HIGH) { finishEcho(false, 0); return; }
  digitalWrite(s.trig, HIGH); delayMicroseconds(10); digitalWrite(s.trig, LOW);
  triggerUs = micros(); echoPhase = WAIT_RISE;
}
bool fresh(byte i) {
  return sensors[i].valid && millis() - sensors[i].sampleMs <= SAMPLE_FRESH_MS;
}

// Geometry: theta and d from FR/BR
void updateGeometry() {
  newGeom = false;
  if (sensors[FR].seq == seenSeq[FR] && sensors[BR].seq == seenSeq[BR]) return;
  seenSeq[FR] = sensors[FR].seq; seenSeq[BR] = sensors[BR].seq;
  geomValid = false;
  if (!fresh(FR) || !fresh(BR)) return;
  float dfr = sensors[FR].filtered, dbr = sensors[BR].filtered;
  if (dfr > WALL_PRESENT_CM || dbr > WALL_PRESENT_CM) return;
  float th = atan2(dfr - dbr, SENSOR_SPACING_CM);
  if (fabs(th) > MAX_THETA_RAD) return;   // probably two different walls, don't use it
  theta = th;
  distCm = 0.5f * (dfr + dbr) * cos(th);
  distErr = distCm - TARGET_CM;
  geomValid = true; newGeom = true;
}

// Controller: PI on distance, P on heading
void resetController() { integ = 0; omega = 0; lastCtrlMs = 0; stableCount = 0; }
void applyOmega(float w) {
  float u = constrain(w, -MAX_OMEGA, MAX_OMEGA) / MAX_OMEGA * MAX_STEER;   // w > 0: left wheel slower, right faster
  setMotors((int)lroundf(LEFT_PWM * (1.0f - u)), (int)lroundf(RIGHT_PWM * (1.0f + u)));
}
void wallController() {
  if (!newGeom) return;
  unsigned long now = millis();
  float dt = lastCtrlMs ? (now - lastCtrlMs) / 1000.0f : 0;
  lastCtrlMs = now;
  if (dt > 0.3f) dt = 0;   // long gap in data, skip integrating it
  float omegaP = -KP_D * distErr - KP_TH * theta;
  float omegaUnsat = omegaP - KI_D * integ;
  // anti-windup: stop integrating when saturated and the error would push it further
  bool saturated = fabs(omegaUnsat) > MAX_OMEGA;
  bool pushesFurther = (omegaUnsat > 0 && distErr < 0) || (omegaUnsat < 0 && distErr > 0);
  if (!(saturated && pushesFurther)) integ = constrain(integ + distErr * dt, -I_LIMIT, I_LIMIT);
  omega = constrain(omegaP - KI_D * integ, -MAX_OMEGA, MAX_OMEGA);
  applyOmega(omega);
}

// FSM
void enterState(State next) {
  if (state == STOPPED) return;
  state = next; stateMs = millis();
  resetController();
  switch (next) {
    case FIND_WALL:
    case RECOVER:
    case ADVANCE_RIGHT:
    case WALL_FOLLOW:   driveStraight(); break;
    case TURN_LEFT:
    case BEND_LEFT:     pivotLeft(); break;
    case TURN_RIGHT:
    case UNPROBE:       pivotRight(); break;
    case PROBE:         pivotLeft();   // no break, also reset the vote counters below
    case VERIFY_CORNER:
      if (next == VERIFY_CORNER) stopMotors();
      votesFront = votesFrLost = votesFrSeen = samplesFront = samplesFr = 0;
      for (byte i = 0; i < 3; i++) verifySeq[i] = sensors[i].seq;
      break;
    case STOPPED:       stopMotors(); break;
    default: break;
  }
}

// If the nose points into the right wall, the front sensor sees that same wall at about d/sin|theta|.
// Only count it as a front wall if the reading is clearly shorter than that.
bool frontExplainedByRightWall() {
  if (!geomValid || theta > NOSE_IN_RAD || !fresh(FRONT)) return false;
  float expected = distCm / sinf(-theta);
  return sensors[FRONT].filtered >= FRONT_WALL_RATIO * expected;
}
bool frontTurnTrigger() {
  return fresh(FRONT) && sensors[FRONT].nearCount >= 2 && !frontExplainedByRightWall();
}
bool frontGuardTrigger() {
  return fresh(FRONT) && sensors[FRONT].guardCount >= 2 && !frontExplainedByRightWall();
}
bool noseIntoWall() {   // nose into the wall and front is close -> pivot left
  return geomValid && theta < NOSE_IN_RAD && fresh(FRONT) &&
         sensors[FRONT].filtered < FRONT_GUARD_CM;
}
bool rightLostTrigger() { return sensors[FR].lostCount >= RIGHT_LOST_SAMPLES; }
bool verifyAllowed() { return millis() - falseAlarmMs >= FALSE_ALARM_HOLD_MS; }

// No valid theta/d: steer with whichever side sensor still sees the wall (P only, theta = 0).
// If neither does, just drive straight.
void approachWithSingleSide() {
  resetController();
  float single = -1;
  if (fresh(FR) && sensors[FR].filtered <= WALL_PRESENT_CM) single = sensors[FR].filtered;
  else if (fresh(BR) && sensors[BR].filtered <= WALL_PRESENT_CM) single = sensors[BR].filtered;
  if (single > 0) applyOmega(-KP_D * (single - TARGET_CM));
  else driveStraight();
}

// Used by FIND_WALL and RECOVER: align with PI, go to WALL_FOLLOW once stable.
void alignToWall() {
  bool frClose = fresh(FR) && sensors[FR].filtered < TOO_CLOSE_CM;
  if (frClose || noseIntoWall()) { pivotLeft(); resetController(); return; }   // too close, turn away first
  if (geomValid) {
    wallController();
    if (newGeom) {
      bool ok = fabs(theta) < STABLE_THETA_RAD && fabs(distErr) < STABLE_DIST_CM;
      stableCount = ok ? stableCount + 1 : 0;
      if (stableCount >= STABLE_SAMPLES) enterState(WALL_FOLLOW);
    }
  } else {
    approachWithSingleSide();
  }
}

void updateFSM() {
  unsigned long now = millis();
  switch (state) {
    case STOPPED: return;

    case WAIT_START:
      if (now - stateMs >= START_DELAY_MS) enterState(FIND_WALL);
      break;

    case FIND_WALL:
      if (frontGuardTrigger()) { enterState(VERIFY_CORNER); break; }
      alignToWall();
      break;

    case WALL_FOLLOW:
      if (verifyAllowed() && (frontTurnTrigger() || rightLostTrigger())) {
        enterState(VERIFY_CORNER); break;
      }
      if (geomValid) wallController();
      else approachWithSingleSide();   // one side may still see the wall
      break;

    case VERIFY_CORNER: {
      // stopped: wait to settle, then vote with fresh readings only
      if (now - stateMs < VERIFY_SETTLE_MS) {
        for (byte i = 0; i < 3; i++) verifySeq[i] = sensors[i].seq;
        break;
      }
      if (sensors[FRONT].seq != verifySeq[FRONT]) {
        verifySeq[FRONT] = sensors[FRONT].seq; samplesFront++;
        if (sensors[FRONT].valid && sensors[FRONT].filtered < FRONT_TURN_CM) votesFront++;
      }
      if (sensors[FR].seq != verifySeq[FR]) {
        verifySeq[FR] = sensors[FR].seq; samplesFr++;
        if (!sensors[FR].valid || sensors[FR].filtered > WALL_LOST_CM) votesFrLost++;
      }
      if (samplesFront >= 3 && samplesFr >= 3) {
        if (votesFront >= FRONT_VOTES_NEEDED) {
          // At a real inside corner FR still sees the wall. If FR is already lost, it's the
          // start of the steep slope, so turn only until aligned instead of a full 90.
          if (votesFrLost >= 2 && fresh(BR) && sensors[BR].filtered <= WALL_PRESENT_CM) enterState(BEND_LEFT);
          else enterState(TURN_LEFT);
        }
        else if (votesFrLost >= 2) enterState(PROBE);         // FR lost: slope or corner? check first
        else { falseAlarmMs = now; enterState(WALL_FOLLOW); } // false alarm
      }
      break;
    }

    case PROBE: {
      // pivot left ~30 deg, stop, then see if FR finds a wall
      if (now - stateMs < PROBE_MS) break;
      stopMotors();
      if (now - stateMs < PROBE_MS + VERIFY_SETTLE_MS) {
        verifySeq[FR] = sensors[FR].seq;
        break;
      }
      if (sensors[FR].seq != verifySeq[FR]) {
        verifySeq[FR] = sensors[FR].seq; samplesFr++;
        if (sensors[FR].valid && sensors[FR].filtered < PROBE_SEEN_CM) votesFrSeen++;
      }
      if (samplesFr >= 3) {
        if (votesFrSeen >= 2) enterState(BEND_LEFT);   // angled wall found -> keep turning left
        else enterState(UNPROBE);                      // nothing there -> outside corner
      }
      break;
    }

    case UNPROBE:   // turn back to the original heading, then do the right corner
      if (now - stateMs >= PROBE_MS) enterState(ADVANCE_RIGHT);
      break;

    case BEND_LEFT:
      // keep pivoting left until both side sensors see the wall and we are roughly parallel
      if (newGeom && geomValid && fabs(theta) < STABLE_THETA_RAD) { enterState(RECOVER); break; }
      if (now - stateMs >= BEND_LEFT_MAX_MS) enterState(RECOVER);   // limit ~60 deg
      break;

    case ADVANCE_RIGHT:
      if (frontGuardTrigger()) { enterState(VERIFY_CORNER); break; }
      if (now - stateMs >= RIGHT_ADVANCE_MS) enterState(TURN_RIGHT);
      break;

    case TURN_LEFT:
      if (now - stateMs >= LEFT_TURN_MS) enterState(RECOVER);
      break;

    case TURN_RIGHT:
      // pivot right until both side sensors see the new wall and theta is small, so the
      // bend after the slope and the 90 deg corner both stop at the right angle
      if (now - stateMs >= RIGHT_TURN_MIN_MS && newGeom) {
        stableCount = (geomValid && fabs(theta) < STABLE_THETA_RAD) ? stableCount + 1 : 0;
        if (stableCount >= TURN_ALIGNED_SAMPLES) { enterState(RECOVER); break; }
      }
      if (now - stateMs >= RIGHT_TURN_MS) enterState(RECOVER);
      break;

    case RECOVER:
      if (frontGuardTrigger()) { enterState(VERIFY_CORNER); break; }
      if (now - stateMs >= RECOVER_MAX_MS) { enterState(WALL_FOLLOW); break; }
      alignToWall();
      break;
  }
}

// setup / loop
void setup() {
  pinMode(LEFT_MOTOR_A, OUTPUT); pinMode(LEFT_MOTOR_B, OUTPUT);
  pinMode(RIGHT_MOTOR_A, OUTPUT); pinMode(RIGHT_MOTOR_B, OUTPUT);
  analogWrite(LEFT_MOTOR_A, 0); analogWrite(LEFT_MOTOR_B, 0);
  analogWrite(RIGHT_MOTOR_A, 0); analogWrite(RIGHT_MOTOR_B, 0);
  pinMode(BOUNDARY_IR, INPUT);
  for (byte i = 0; i < 3; i++) {
    pinMode(sensors[i].trig, OUTPUT); digitalWrite(sensors[i].trig, LOW);
    pinMode(sensors[i].echo, INPUT);
  }
  stateMs = millis();
  echoDoneUs = micros() - TRIGGER_GAP_US;
}

void loop() {
  // black tape at the finish stops the robot (press RESET to restart)
  if (digitalRead(BOUNDARY_IR) == BOUNDARY_ACTIVE) enterState(STOPPED);
  updateSensors();
  updateGeometry();
  updateFSM();
}