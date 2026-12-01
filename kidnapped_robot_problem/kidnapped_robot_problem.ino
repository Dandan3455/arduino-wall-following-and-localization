#include <Arduino.h>
#include <math.h>

// CPS607 Assignment 4 - Kidnapped Robot
//
// Walls (counter-clockwise): A = bottom (white), B = right (black), C = top (black), D = left (white).
// The robot scans for the nearest wall, reads its colour, turns left and follows it (wall on the
// right). At the first corner it reads the next wall's colour. The two colours tell which wall
// it is on, so the robot is localized. Then it follows the walls 25 cm away and stops at
// W1, W2 (corners, front sensor) and W3 (middle of wall D, speed estimate + tape).
//
// Wall following: PI on the distance to the wall + P on the angle.
// Front ultrasonic is only trusted below 35 cm (it gives random values past ~50 cm).

// ===== Pins =====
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
constexpr byte PROX_IR = A0;          // front IR (wall colour)
constexpr int PROX_ACTIVE = LOW;      // LOW = sees something
constexpr byte LINE_IR = 12;          // floor IR (tape)
constexpr int LINE_ACTIVE = HIGH;     // HIGH = black tape
constexpr byte LED_PIN = 13;          // on at a waypoint, blinks when done

// ===== Calibrated motion =====
constexpr int LEFT_PWM = 230;                 // straight line
constexpr int RIGHT_PWM = 110;
constexpr int TURN_PWM = 128;
constexpr unsigned long LEFT_TURN_MS = 730;   // left 90 deg
constexpr unsigned long SCAN_MS = 2700;       // turn 360 deg
constexpr float CRUISE_CM_S = 14.0f;          // first speed guess (measured later)

// ===== Robot geometry (cm) =====
constexpr float SENSOR_SPACING_CM = 16.5f;    // between the two side sensors
constexpr float SIDE_OFFSET_CM = 7.8f;        // side sensor to robot centre line
constexpr float FRONT_OFFSET_CM = 8.75f;      // front sensor to wheel axle

// ===== Arena / track (cm) =====
constexpr float ARENA_CM = 150.0f;
constexpr float TRACK_CM = 25.0f;                           // drive 25 cm from the walls
constexpr float TARGET_CM = TRACK_CM - SIDE_OFFSET_CM;      // side reading on the track
constexpr float TURN_FRONT_CM = TRACK_CM - FRONT_OFFSET_CM; // turn here to stay on the track
constexpr float START_FRONT_CM = ARENA_CM - TRACK_CM - FRONT_OFFSET_CM;  // front distance after a corner turn
constexpr float CM_PER_M = 100.0f;

// Waypoints (cm): W1, W2, W3
constexpr float WP_X[3] = {125.0f, 125.0f, 25.0f};
constexpr float WP_Y[3] = {25.0f, 125.0f, 75.0f};

// Stop distances from the coordinates
constexpr float WP_CORNER_FRONT_CM = ARENA_CM - WP_X[0];   // W1/W2: 25 cm from the front wall
constexpr float W3_CORRECTION_CM = 2.0f;                   // measured: robot stopped 2 cm early
constexpr float W3_FRONT_CM = WP_Y[2] - W3_CORRECTION_CM;  // W3: 73 cm from wall A
constexpr float W3_SEARCH_START_CM = W3_FRONT_CM + 7.0f;   // look for the W3 tape between these
constexpr float W3_SEARCH_END_CM = W3_FRONT_CM - 7.0f;
constexpr float CORNER_CM = 30.0f;            // front below this = corner
constexpr float CORNER_FALLBACK_CM = 15.0f;   // estimate below this = corner
constexpr float COLOR_CHECK_CM = 10.0f;       // white triggers the IR here, black does not
constexpr float MOVE_TOL_CM = 1.0f;

// ===== Front sensor range =====
constexpr float FRONT_TRUST_CM = 35.0f;       // only trust readings below this
constexpr float SEEK_STOP_CM = 30.0f;         // stop seeking when the front is below this
constexpr float SEEK_SIDE_CM = 10.0f;         // or a side sensor is this close
constexpr unsigned long SEEK_MAX_MS = 8000;

// ===== Scan / face the wall =====
constexpr byte SCAN_BINS = 72;                // 5 deg per bin
constexpr unsigned long BIN_MS = SCAN_MS / SCAN_BINS;
constexpr byte EMPTY_BIN = 255;               // no reading in this bin
constexpr float FACE_TOL_CM = 1.5f;           // "as close as the minimum": min + 1.5 cm + 3%
constexpr float FACE_TOL_RATIO = 0.03f;
constexpr byte FACE_MAX_BINS = 12;            // closest region is at most 60 deg each side
constexpr unsigned long FACE_CONFIRM_MS = 40; // time used to confirm 2 readings
constexpr unsigned long FACE_MAX_MS = SCAN_MS + SCAN_MS / 10;

// ===== Along-wall estimate =====
constexpr float FRONT_GAIN = 0.7f;            // correction gain
constexpr float FRONT_GATE_CM = 25.0f;        // ignore readings too far from the prediction
constexpr float EARLY_CORNER_CM = 40.0f;      // corner seen too early -> robot is crooked
constexpr float RECOVER_BACK_CM = 10.0f;      // back up this far to recover
constexpr byte MAX_RECOVERS = 2;
constexpr unsigned long WALL_SPEED_MIN_MS = 3000;
constexpr float SPEED_MIN_CM_S = 5.0f;        // ignore speed measurements outside this range
constexpr float SPEED_MAX_CM_S = 30.0f;
constexpr float SPEED_WEIGHT = 0.6f;          // weight of a new speed measurement

// ===== Timing =====
constexpr unsigned long START_DELAY_MS = 2000;
constexpr unsigned long SETTLE_MS = 250;       // wait before measuring
constexpr unsigned long TURN_SETTLE_MS = 250;  // wait before a corner turn
constexpr unsigned long SEEK_SETTLE_MS = 200;  // wait before scanning again
constexpr unsigned long DWELL_MS = 3500;       // stop at each waypoint (>= 3 s)
constexpr unsigned long MOVE_TIMEOUT_MS = 8000;
constexpr unsigned long FOLLOW_SETTLE_MS = 600;           // ignore the front sensor right after a turn
constexpr float FOLLOW_ALIGNED_RAD = 15.0f * DEG_TO_RAD;
constexpr unsigned long TAPE_CONFIRM_MS = 40;  // tape debounce
constexpr byte COLOR_SAMPLES = 30;
constexpr byte COLOR_WHITE_VOTES = 21;         // 70% -> white
constexpr unsigned long COLOR_SAMPLE_MS = 5;
constexpr unsigned long BLINK_MS = 300;

// ===== Alignment after turns =====
constexpr float ALIGN_OK_RAD = 6.0f * DEG_TO_RAD;
constexpr byte ALIGN_SAMPLES = 3;
constexpr byte ALIGN_MAX_TRIES = 3;
constexpr unsigned long ALIGN_GIVEUP_MS = 1200;
constexpr float NUDGE_STOP_RAD = 3.0f * DEG_TO_RAD;
constexpr unsigned long NUDGE_MAX_MS = 600;

// ===== Ultrasonic =====
constexpr float US_PER_CM = 58.2f;            // echo time (us) per cm
constexpr float MIN_RANGE_CM = 2.0f;
constexpr float MAX_RANGE_CM = 250.0f;
constexpr float WALL_PRESENT_CM = 40.0f;      // side wall must be closer than this
constexpr float TOO_CLOSE_CM = 7.0f;
constexpr float FRONT_GUARD_CM = 12.0f;
constexpr float MAX_THETA_RAD = 50.0f * DEG_TO_RAD;
constexpr float NOSE_IN_RAD = -12.0f * DEG_TO_RAD;
constexpr float FRONT_WALL_RATIO = 0.6f;
constexpr float JUMP_RESET_CM = 10.0f;        // big jump -> skip the low-pass filter
constexpr float FILTER_ALPHA = 0.5f;
constexpr unsigned long ECHO_TIMEOUT_US = 15000UL;
constexpr unsigned long TRIGGER_GAP_US = 12000UL;   // gap between pings
constexpr unsigned long SAMPLE_FRESH_MS = 200;

// ===== Controller =====
constexpr float KP_D = 0.08f;
constexpr float KI_D = 0.05f;
constexpr float KP_TH = 2.0f;
constexpr float I_LIMIT = 10.0f;
constexpr float MAX_OMEGA = 0.8f;
constexpr float MAX_STEER = 0.45f;

// ===== Types =====
enum State { WAIT_START, SCAN, FACE_WALL, SEEK_WALL, MOVE_FRONT, COLOR_CHECK, TURN_LEFT, ALIGN, NUDGE,
             FOLLOW, W3_BACK, DWELL, DONE };
enum EchoPhase { ECHO_IDLE, WAIT_RISE, WAIT_FALL };
enum SensorId { FR = 0, BR = 1, FRONT = 2 };
enum SensorMode { SENSE_ALL, SENSE_FRONT, SENSE_SIDES };
enum WallColor { WHITE, BLACK };
enum Wall { WALL_A = 0, WALL_B = 1, WALL_C = 2, WALL_D = 3 };
enum MovePurpose { GO_COLOR1, GO_COLOR2, GO_TURN, GO_WAYPOINT, GO_RECOVER };
enum AlignNext { NEXT_FOLLOW, NEXT_NEW_WALL, NEXT_TURN, NEXT_WAYPOINT, NEXT_COLOR2 };

constexpr int8_t W1 = 0, W2 = 1, W3 = 2, NO_WP = -1;

struct RangeSensor {
  byte trig, echo;
  float hist[3];        // last 3 readings for the median filter
  byte histN, histIdx;
  float filtered;       // median + low-pass
  float raw;            // last reading, -1 = no echo
  bool valid;
  unsigned long sampleMs, seq;
};

// ===== Map =====
const WallColor WALL_COLOR[4] = {WHITE, BLACK, BLACK, WHITE};   // A, B, C, D
const int8_t CORNER_WP[4] = {W1, W2, NO_WP, NO_WP};            // waypoint at the end of each wall
// Waypoint position along the track (m, 1 m per wall, 0 = corner (25,25))
const float WP_S[3] = {
  (WP_X[W1] - TRACK_CM) / CM_PER_M,                         // wall A
  1.0f + (WP_Y[W2] - TRACK_CM) / CM_PER_M,                  // wall B
  3.0f + (ARENA_CM - TRACK_CM - WP_Y[W3]) / CM_PER_M        // wall D
};

// ===== Globals =====
RangeSensor sensors[3] = {
  {RIGHT_FRONT_TRIG, RIGHT_FRONT_ECHO, {0, 0, 0}, 0, 0, 0, -1, false, 0, 0},
  {RIGHT_BACK_TRIG,  RIGHT_BACK_ECHO,  {0, 0, 0}, 0, 0, 0, -1, false, 0, 0},
  {FRONT_TRIG,       FRONT_ECHO,       {0, 0, 0}, 0, 0, 0, -1, false, 0, 0}
};

State state = WAIT_START;
unsigned long stateMs = 0;
SensorMode sensorMode = SENSE_ALL;
EchoPhase echoPhase = ECHO_IDLE;
byte activeSensor = FRONT;
unsigned long triggerUs = 0, echoStartUs = 0, echoDoneUs = 0;

// Wall geometry (from the side sensors)
bool geomValid = false, newGeom = false;
unsigned long seenSeq[3] = {0, 0, 0};
float theta = 0;        // angle to the wall, > 0 = nose away from the wall
float distCm = 0;       // distance to the wall
float distErr = 0;      // distance - target

// Controller
float integ = 0, omega = 0;
unsigned long lastCtrlMs = 0;
int leftOut = 0, rightOut = 0;

// Scan / face wall / seek wall
byte scanBins[SCAN_BINS];             // smallest front reading in each 5 deg bin
unsigned long scanStartMs = 0, lastScanSeq = 0;
byte scanCount = 0;
float faceTargetCm = 0;               // stop turning when the front reading is below this
unsigned long faceExtraMs = 0;        // keep turning this long to reach the middle of the region
unsigned long faceFoundMs = 0;        // when the region was reached (0 = not yet)
byte faceHits = 0;
unsigned long faceSeq = 0;
byte seekHits = 0;
unsigned long seekSeq = 0;

// Move / colour / dwell
MovePurpose movePurpose = GO_COLOR1;
float moveTarget = 0;
int8_t moveDir = 0;                   // +1 forward, -1 backward, 0 = not decided
byte moveHits = 0;
unsigned long moveSeq = 0;
byte colorReads = 0, colorVotes = 0;
unsigned long lastColorMs = 0;
int8_t dwellWp = NO_WP;
bool dwellAtCorner = false;
unsigned long backMs = 0;             // W3_BACK reverse time

// Alignment
AlignNext alignNext = NEXT_FOLLOW;
byte alignTries = 0, alignN = 0;
float alignSum = 0;
bool nudgeLeft = true;

// Localization
WallColor color1 = WHITE;
bool localized = false;
byte wall = WALL_A;                   // wall on the right
bool visited[3] = {false, false, false};
bool firstWallTapeStop = false;
float frontLast3[3];                  // last 3 front readings while following
byte frontCount = 0;
float frontMax = -1;                  // largest of the last 3 (-1 = not enough readings)
unsigned long lastFrontSeq = 0;
int8_t plan[3];                       // planned waypoint order
byte planLen = 0;
float robotX = 0, robotY = 0, robotHeading = 0;   // pose in the world frame (cm, deg)

// Along-wall estimate and speed
bool frontEstValid = false;
float frontEst = 0;                   // estimated distance to the front wall
unsigned long lastFollowMs = 0;
float speedEst = CRUISE_CM_S;
unsigned long wallDriveMs = 0;        // driving time on this wall
bool fullWall = false;                // this wall started at a corner (good for speed)
byte recoverCount = 0;

// Tape
bool tapeOn = false;
unsigned long tapeSinceMs = 0;

void enterState(State next);
void enterMove(float target, MovePurpose purpose);
void startDwell(int8_t wp, bool atCorner);
void startAlign(AlignNext next);

// ===== Motors =====
void setMotor(byte a, byte b, int pwm) {
  analogWrite(a, 0);
  analogWrite(b, 0);
  if (pwm > 0) analogWrite(a, pwm);
  else if (pwm < 0) analogWrite(b, -pwm);
}
void setMotors(int left, int right) {
  left = constrain(left, -255, 255);
  right = constrain(right, -255, 255);
  if (left == leftOut && right == rightOut) return;
  leftOut = left;
  rightOut = right;
  setMotor(LEFT_MOTOR_A, LEFT_MOTOR_B, -left);    // motors are wired reversed
  setMotor(RIGHT_MOTOR_A, RIGHT_MOTOR_B, -right);
}
void stopMotors() { setMotors(0, 0); }
void driveStraight() { setMotors(LEFT_PWM, RIGHT_PWM); }
void driveBack() { setMotors(-LEFT_PWM, -RIGHT_PWM); }
void pivotLeft() { setMotors(-TURN_PWM, TURN_PWM); }
void pivotRight() { setMotors(TURN_PWM, -TURN_PWM); }

// ===== Ultrasonic (non-blocking, one sensor at a time) =====
float median3(float a, float b, float c) {
  return max(min(a, b), min(max(a, b), c));
}
byte nextSensor(byte cur) {
  if (sensorMode == SENSE_FRONT) return FRONT;
  if (sensorMode == SENSE_SIDES) return cur == FR ? BR : FR;
  return (cur + 1) % 3;
}
void finishEcho(bool received, unsigned long durationUs) {
  RangeSensor& s = sensors[activeSensor];
  float cm = durationUs / US_PER_CM;
  bool ok = received && cm >= MIN_RANGE_CM && cm <= MAX_RANGE_CM;
  if (ok) {
    s.hist[s.histIdx] = cm;
    s.histIdx = (s.histIdx + 1) % 3;
    if (s.histN < 3) s.histN++;
    float m = s.histN >= 3 ? median3(s.hist[0], s.hist[1], s.hist[2]) : cm;
    if (!s.valid || fabs(m - s.filtered) > JUMP_RESET_CM) s.filtered = m;
    else s.filtered += FILTER_ALPHA * (m - s.filtered);
  } else {
    s.histN = 0;
    s.histIdx = 0;
  }
  s.raw = ok ? cm : -1;
  s.valid = ok;
  s.sampleMs = millis();
  s.seq++;
  echoPhase = ECHO_IDLE;
  echoDoneUs = micros();
  activeSensor = nextSensor(activeSensor);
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
  // idle: wait for the gap, then trigger the next sensor
  if (now - echoDoneUs < TRIGGER_GAP_US) return;
  if (digitalRead(s.echo) == HIGH) { finishEcho(false, 0); return; }
  digitalWrite(s.trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(s.trig, LOW);
  triggerUs = micros();
  echoPhase = WAIT_RISE;
}
bool isFresh(byte i) {
  return sensors[i].valid && millis() - sensors[i].sampleMs <= SAMPLE_FRESH_MS;
}
bool frontNear() { return isFresh(FRONT) && sensors[FRONT].filtered < FRONT_TRUST_CM; }

// Tape must be seen for 40 ms in a row
void updateTape() {
  if (digitalRead(LINE_IR) == LINE_ACTIVE) {
    if (tapeSinceMs == 0) tapeSinceMs = millis();
    tapeOn = millis() - tapeSinceMs >= TAPE_CONFIRM_MS;
  } else {
    tapeSinceMs = 0;
    tapeOn = false;
  }
}

// ===== Wall geometry: angle and distance from the two side sensors =====
void updateGeometry() {
  newGeom = false;
  if (sensors[FR].seq == seenSeq[FR] && sensors[BR].seq == seenSeq[BR]) return;
  seenSeq[FR] = sensors[FR].seq;
  seenSeq[BR] = sensors[BR].seq;
  geomValid = false;
  if (!isFresh(FR) || !isFresh(BR)) return;
  float dfr = sensors[FR].filtered;
  float dbr = sensors[BR].filtered;
  if (dfr > WALL_PRESENT_CM || dbr > WALL_PRESENT_CM) return;
  float th = atan2(dfr - dbr, SENSOR_SPACING_CM);
  if (fabs(th) > MAX_THETA_RAD) return;
  theta = th;
  distCm = 0.5f * (dfr + dbr) * cos(th);
  distErr = distCm - TARGET_CM;
  geomValid = true;
  newGeom = true;
}

// Front sensor may see the right wall when the nose points into it
bool frontExplainedByRightWall() {
  if (!geomValid || theta > NOSE_IN_RAD || !isFresh(FRONT)) return false;
  float expected = distCm / sinf(-theta);
  return sensors[FRONT].filtered >= FRONT_WALL_RATIO * expected;
}
bool frontUsable() { return isFresh(FRONT) && !frontExplainedByRightWall(); }
bool noseIntoWall() {
  return geomValid && theta < NOSE_IN_RAD && isFresh(FRONT) && sensors[FRONT].filtered < FRONT_GUARD_CM;
}

// ===== Wall following controller =====
void resetController() {
  integ = 0;
  omega = 0;
  lastCtrlMs = 0;
}
// omega > 0 turns left: left wheel slower, right wheel faster
void applyOmega(float w) {
  float steer = constrain(w, -MAX_OMEGA, MAX_OMEGA) / MAX_OMEGA * MAX_STEER;
  setMotors((int)lroundf(LEFT_PWM * (1.0f - steer)), (int)lroundf(RIGHT_PWM * (1.0f + steer)));
}
void wallController() {
  if (!newGeom) return;
  unsigned long now = millis();
  float dt = lastCtrlMs ? (now - lastCtrlMs) / 1000.0f : 0;
  lastCtrlMs = now;
  if (dt > 0.3f) dt = 0;
  float omegaP = -KP_D * distErr - KP_TH * theta;
  float omegaUnsat = omegaP - KI_D * integ;
  // anti-windup: don't integrate when saturated and the error pushes further
  bool saturated = fabs(omegaUnsat) > MAX_OMEGA;
  bool pushesFurther = (omegaUnsat > 0 && distErr < 0) || (omegaUnsat < 0 && distErr > 0);
  if (!(saturated && pushesFurther)) integ = constrain(integ + distErr * dt, -I_LIMIT, I_LIMIT);
  omega = constrain(omegaP - KI_D * integ, -MAX_OMEGA, MAX_OMEGA);
  applyOmega(omega);
}
// Only one side sensor sees the wall: P control on that one
void approachWithSingleSide() {
  resetController();
  float single = -1;
  if (isFresh(FR) && sensors[FR].filtered <= WALL_PRESENT_CM) single = sensors[FR].filtered;
  else if (isFresh(BR) && sensors[BR].filtered <= WALL_PRESENT_CM) single = sensors[BR].filtered;
  if (single > 0) applyOmega(-KP_D * (single - TARGET_CM));
  else driveStraight();
}

// ===== Localization / planning =====
// (right colour, front colour) -> which wall we are following
byte wallFromColors(WallColor right, WallColor front) {
  for (byte k = 0; k < 4; k++)
    if (WALL_COLOR[k] == right && WALL_COLOR[(k + 1) % 4] == front) return k;
  return WALL_A;
}
bool allVisited() { return visited[W1] && visited[W2] && visited[W3]; }

// Distance along the track, counter-clockwise (track is 4 m)
float ccwDist(float a, float b) {
  float d = fmod(b - a, 4.0f);
  return d < 0 ? d + 4.0f : d;
}

// True if the order only uses the first n remaining waypoints (for n < 3)
bool orderFits(const byte order[3], byte n) {
  for (byte i = 0; i < n; i++)
    if (order[i] >= n) return false;
  return true;
}

// Try all orders of the remaining waypoints, keep the shortest
void planRoute(float sNow) {
  int8_t todo[3];
  byte n = 0;
  for (int8_t w = 0; w < 3; w++)
    if (!visited[w]) todo[n++] = w;
  planLen = n;
  if (n == 0) return;
  const byte ORDERS[6][3] = {{0,1,2}, {0,2,1}, {1,0,2}, {1,2,0}, {2,0,1}, {2,1,0}};
  float bestCost = 1e9;
  byte best = 0;
  for (byte p = 0; p < 6; p++) {
    if (!orderFits(ORDERS[p], n)) continue;
    float s = sNow, cost = 0;
    for (byte i = 0; i < n; i++) {
      float next = WP_S[todo[ORDERS[p][i]]];
      cost += ccwDist(s, next);
      s = next;
    }
    if (cost < bestCost) { bestCost = cost; best = p; }
  }
  for (byte i = 0; i < n; i++) plan[i] = todo[ORDERS[best][i]];
}

// Robot pose in the world frame from the wall index, side distance and along-wall estimate
void updatePose() {
  if (!localized || !geomValid || !frontEstValid) return;
  float side = distCm + SIDE_OFFSET_CM;                     // centre to the right wall
  float ahead = (frontEst + FRONT_OFFSET_CM) * cos(theta);   // axle to the front wall
  switch (wall) {
    case WALL_A: robotX = ARENA_CM - ahead; robotY = side;            break;
    case WALL_B: robotX = ARENA_CM - side;  robotY = ARENA_CM - ahead; break;
    case WALL_C: robotX = ahead;            robotY = ARENA_CM - side;  break;
    default:     robotX = side;             robotY = ahead;            break;
  }
  robotHeading = 90.0f * wall + theta * RAD_TO_DEG;
}

void updateSpeed(float v) {
  if (v < SPEED_MIN_CM_S || v > SPEED_MAX_CM_S) return;
  speedEst += SPEED_WEIGHT * (v - speedEst);
}

// ===== FSM =====
void enterState(State next) {
  state = next;
  stateMs = millis();
  resetController();
  digitalWrite(LED_PIN, next == DWELL ? HIGH : LOW);
  switch (next) {
    case SCAN:
      sensorMode = SENSE_FRONT;
      for (byte i = 0; i < SCAN_BINS; i++) scanBins[i] = EMPTY_BIN;
      scanStartMs = stateMs;
      lastScanSeq = sensors[FRONT].seq;
      pivotLeft();
      break;
    case FACE_WALL:
      sensorMode = SENSE_FRONT;
      faceFoundMs = 0;
      faceHits = 0;
      faceSeq = sensors[FRONT].seq;
      pivotLeft();
      break;
    case SEEK_WALL:
      sensorMode = SENSE_ALL;
      seekHits = 0;
      seekSeq = sensors[FRONT].seq;
      driveStraight();
      break;
    case MOVE_FRONT:
      sensorMode = SENSE_FRONT;
      stopMotors();
      moveDir = 0;
      moveHits = 0;
      moveSeq = sensors[FRONT].seq;
      break;
    case COLOR_CHECK:
      sensorMode = SENSE_FRONT;
      stopMotors();
      colorReads = 0;
      colorVotes = 0;
      break;
    case TURN_LEFT:
      sensorMode = SENSE_SIDES;
      pivotLeft();
      break;
    case ALIGN:
      sensorMode = SENSE_SIDES;
      stopMotors();
      alignN = 0;
      alignSum = 0;
      break;
    case NUDGE:
      sensorMode = SENSE_SIDES;
      if (nudgeLeft) pivotLeft(); else pivotRight();
      break;
    case FOLLOW:
      sensorMode = SENSE_ALL;
      driveStraight();
      frontCount = 0;
      frontMax = -1;
      lastFrontSeq = sensors[FRONT].seq;
      lastFollowMs = stateMs;
      break;
    case W3_BACK:
      sensorMode = SENSE_ALL;
      driveBack();
      break;
    case DWELL:
    case DONE:
      sensorMode = SENSE_ALL;
      stopMotors();
      break;
    default:
      break;
  }
}

void enterMove(float target, MovePurpose purpose) {
  moveTarget = target;
  movePurpose = purpose;
  enterState(MOVE_FRONT);
}
void startDwell(int8_t wp, bool atCorner) {
  dwellWp = wp;
  dwellAtCorner = atCorner;
  enterState(DWELL);
}
void startAlign(AlignNext next) {
  alignNext = next;
  alignTries = 0;
  enterState(ALIGN);
}

// After the scan: find the nearest wall. False if none within 35 cm.
bool prepareFaceWall() {
  byte best = 0;
  for (byte i = 1; i < SCAN_BINS; i++)
    if (scanBins[i] < scanBins[best]) best = i;
  if (scanBins[best] >= FRONT_TRUST_CM) return false;
  // the bins around the minimum that are almost as close form the "closest region"
  faceTargetCm = scanBins[best] + FACE_TOL_CM + FACE_TOL_RATIO * scanBins[best];
  byte binsBefore = 0, binsAfter = 0;
  while (binsBefore < FACE_MAX_BINS && scanBins[(best + SCAN_BINS - binsBefore - 1) % SCAN_BINS] <= faceTargetCm) binsBefore++;
  while (binsAfter < FACE_MAX_BINS && scanBins[(best + binsAfter + 1) % SCAN_BINS] <= faceTargetCm) binsAfter++;
  // the reading drops at the edge of the region: keep turning half its width to face the middle
  long extraMs = (long)((binsBefore + binsAfter + 1) * BIN_MS / 2) - (long)FACE_CONFIRM_MS;
  faceExtraMs = extraMs > 0 ? extraMs : 0;
  return true;
}

void onMoveDone() {
  switch (movePurpose) {
    case GO_COLOR1:
    case GO_COLOR2:
      enterState(COLOR_CHECK);
      break;
    case GO_TURN:
      delay(TURN_SETTLE_MS);
      enterState(TURN_LEFT);
      break;
    case GO_WAYPOINT:
      startDwell(dwellWp, true);
      break;
    case GO_RECOVER:
      startAlign(NEXT_FOLLOW);
      break;
  }
}

void onColorDone(WallColor c) {
  if (movePurpose == GO_COLOR1) {
    color1 = c;
    enterMove(TURN_FRONT_CM, GO_TURN);
    return;
  }
  // second colour -> localized
  wall = wallFromColors(color1, c);
  localized = true;
  if (wall == WALL_D && firstWallTapeStop) visited[W3] = true;   // the earlier tape stop was W3
  planRoute(wall + 1.0f);
  int8_t cornerWp = CORNER_WP[wall];
  if (cornerWp != NO_WP && !visited[cornerWp]) {
    dwellWp = cornerWp;
    enterMove(WP_CORNER_FRONT_CM, GO_WAYPOINT);
  } else {
    enterMove(TURN_FRONT_CM, GO_TURN);
  }
}

void onDwellDone() {
  if (dwellWp != NO_WP) visited[dwellWp] = true;
  if (allVisited()) { enterState(DONE); return; }
  if (dwellAtCorner) startAlign(NEXT_TURN);
  else enterState(FOLLOW);
}

void finishAlign() {
  switch (alignNext) {
    case NEXT_NEW_WALL:            // after a corner turn: we are on the next wall
      recoverCount = 0;
      wallDriveMs = 0;
      fullWall = localized;
      if (localized) {
        wall = (wall + 1) % 4;
        frontEst = START_FRONT_CM;
        frontEstValid = true;
      }
      enterState(FOLLOW);
      break;
    case NEXT_FOLLOW:   enterState(FOLLOW); break;
    case NEXT_TURN:     enterMove(TURN_FRONT_CM, GO_TURN); break;
    case NEXT_WAYPOINT: enterMove(WP_CORNER_FRONT_CM, GO_WAYPOINT); break;
    case NEXT_COLOR2:   enterMove(COLOR_CHECK_CM, GO_COLOR2); break;
  }
}

// Corner reached: measure the speed on a full wall, then waypoint or turn
void cornerReached() {
  if (fullWall && wallDriveMs >= WALL_SPEED_MIN_MS && frontMax > 0)
    updateSpeed((START_FRONT_CM - frontMax) * 1000.0f / wallDriveMs);
  fullWall = false;
  int8_t cornerWp = CORNER_WP[wall];
  if (cornerWp != NO_WP && !visited[cornerWp]) {
    dwellWp = cornerWp;
    startAlign(NEXT_WAYPOINT);
  } else {
    startAlign(NEXT_TURN);
  }
}

// New front reading while following: correct the along-wall estimate. False = started a recovery.
bool followFrontSample() {
  float z = sensors[FRONT].filtered;
  frontLast3[frontCount % 3] = z;
  frontCount++;
  if (frontCount < 3) return true;
  frontMax = max(frontLast3[0], max(frontLast3[1], frontLast3[2]));   // last 3 must agree
  if (!localized || !frontEstValid) return true;

  if (frontMax <= CORNER_CM) {
    // corner seen but the estimate is still far: robot is crooked, back up and align
    if (frontEst > CORNER_CM + EARLY_CORNER_CM && recoverCount < MAX_RECOVERS) {
      recoverCount++;
      fullWall = false;
      frontEst += RECOVER_BACK_CM;
      enterMove(frontMax + RECOVER_BACK_CM, GO_RECOVER);
      return false;
    }
    frontEst = frontMax;
  } else if (z < FRONT_TRUST_CM && fabs(z - frontEst) <= FRONT_GATE_CM) {
    frontEst += FRONT_GAIN * (z - frontEst);
  }
  return true;
}

// Checked every loop while following a wall
void followEvents() {
  bool cornerSeen = frontMax >= 0 && frontMax <= CORNER_CM;

  if (!localized) {
    // first wall: a tape away from the corner can only be W3
    if (tapeOn && !firstWallTapeStop && !frontNear()) {
      firstWallTapeStop = true;
      startDwell(NO_WP, false);
      return;
    }
    if (cornerSeen) startAlign(NEXT_COLOR2);
    return;
  }

  // W3: search for the tape around the estimated position
  if (wall == WALL_D && !visited[W3]) {
    if (frontEst <= W3_SEARCH_START_CM && tapeOn) {
      frontEst = W3_FRONT_CM;
      startDwell(W3, false);
    } else if (frontEst <= W3_SEARCH_END_CM) {        // no tape found: go back to the estimate
      backMs = (unsigned long)((W3_FRONT_CM - W3_SEARCH_END_CM) * 1000.0f / speedEst);
      enterState(W3_BACK);
    }
    return;
  }

  // corner: from the front sensor, or from the estimate
  if (cornerSeen || (frontEstValid && frontEst < CORNER_FALLBACK_CM)) cornerReached();
}

void updateFSM() {
  unsigned long now = millis();
  switch (state) {
    case WAIT_START:
      if (now - stateMs >= START_DELAY_MS) enterState(SCAN);
      break;

    case SCAN: {
      // turn 360 deg, keep the smallest front reading in each 5 deg bin
      unsigned long tScan = now - scanStartMs;
      if (sensors[FRONT].seq != lastScanSeq) {
        lastScanSeq = sensors[FRONT].seq;
        float cm = sensors[FRONT].raw;
        if (cm > 0 && cm < FRONT_TRUST_CM && tScan < SCAN_MS) {
          byte bin = (byte)(tScan * SCAN_BINS / SCAN_MS);
          if (cm < scanBins[bin]) scanBins[bin] = (byte)cm;
        }
      }
      if (tScan >= SCAN_MS) {
        scanCount++;
        if (prepareFaceWall()) {
          enterState(FACE_WALL);
        } else if (scanCount < 2) {
          enterState(SEEK_WALL);                     // no wall close: drive closer, scan again
        } else {
          stopMotors();
          enterMove(COLOR_CHECK_CM, GO_COLOR1);      // give up: use the wall ahead
        }
      }
      break;
    }

    case FACE_WALL:
      // keep turning until the front reading is back at the scan minimum
      if (faceFoundMs == 0) {
        if (sensors[FRONT].seq != faceSeq) {
          faceSeq = sensors[FRONT].seq;
          float cm = sensors[FRONT].raw;
          faceHits = (cm > 0 && cm <= faceTargetCm) ? faceHits + 1 : 0;
          if (faceHits >= 2) faceFoundMs = now;
        }
        if (now - stateMs > FACE_MAX_MS) {           // not found: use the wall ahead
          stopMotors();
          enterMove(COLOR_CHECK_CM, GO_COLOR1);
        }
      } else if (now - faceFoundMs >= faceExtraMs) {
        stopMotors();
        enterMove(COLOR_CHECK_CM, GO_COLOR1);
      }
      break;

    case SEEK_WALL: {
      // drive straight until a wall is close, then scan again
      bool sideClose = (isFresh(FR) && sensors[FR].filtered < SEEK_SIDE_CM) ||
                       (isFresh(BR) && sensors[BR].filtered < SEEK_SIDE_CM);
      if (sensors[FRONT].seq != seekSeq) {
        seekSeq = sensors[FRONT].seq;
        seekHits = (isFresh(FRONT) && sensors[FRONT].filtered < SEEK_STOP_CM) ? seekHits + 1 : 0;
      }
      if (seekHits >= 2 || sideClose || now - stateMs > SEEK_MAX_MS) {
        stopMotors();
        delay(SEEK_SETTLE_MS);
        enterState(SCAN);
      }
      break;
    }

    case MOVE_FRONT: {
      // drive forward/backward until the front distance is moveTarget
      if (now - stateMs < SETTLE_MS) break;
      if (now - stateMs > MOVE_TIMEOUT_MS) {
        stopMotors();
        onMoveDone();
        break;
      }
      if (!isFresh(FRONT)) {
        if (movePurpose == GO_COLOR1 && moveDir >= 0) driveStraight();   // wall is ahead
        break;
      }
      if (sensors[FRONT].seq == moveSeq) break;
      moveSeq = sensors[FRONT].seq;
      float f = sensors[FRONT].filtered;
      if (moveDir == 0) moveDir = f > moveTarget ? 1 : -1;
      bool reached = (moveDir > 0 && f <= moveTarget + MOVE_TOL_CM) ||
                     (moveDir < 0 && f >= moveTarget - MOVE_TOL_CM);
      if (reached) {
        stopMotors();                                // stop, then confirm with one more reading
        if (++moveHits >= 2) onMoveDone();
      } else {
        moveHits = 0;
        if (moveDir > 0) driveStraight(); else driveBack();
      }
      break;
    }

    case COLOR_CHECK:
      // read the IR 30 times, majority vote
      if (now - stateMs < SETTLE_MS) break;
      if (now - lastColorMs >= COLOR_SAMPLE_MS) {
        lastColorMs = now;
        colorReads++;
        if (digitalRead(PROX_IR) == PROX_ACTIVE) colorVotes++;
      }
      if (colorReads >= COLOR_SAMPLES) onColorDone(colorVotes >= COLOR_WHITE_VOTES ? WHITE : BLACK);
      break;

    case TURN_LEFT:
      // timed 90 deg turn
      if (now - stateMs >= LEFT_TURN_MS) {
        stopMotors();
        startAlign(NEXT_NEW_WALL);
      }
      break;

    case ALIGN: {
      // standing still: average theta, nudge if it is off
      if (now - stateMs < SETTLE_MS) break;
      if (newGeom && geomValid) {
        alignSum += theta;
        alignN++;
      }
      if (alignN >= ALIGN_SAMPLES) {
        float avgTheta = alignSum / alignN;
        if (fabs(avgTheta) <= ALIGN_OK_RAD || alignTries >= ALIGN_MAX_TRIES) {
          finishAlign();
        } else {
          alignTries++;
          nudgeLeft = avgTheta < 0;                  // nose into the wall -> turn left
          enterState(NUDGE);
        }
        break;
      }
      if (now - stateMs > ALIGN_GIVEUP_MS) finishAlign();   // no side wall seen
      break;
    }

    case NUDGE:
      // small turn until theta is close to 0
      if (newGeom && geomValid) {
        bool done = nudgeLeft ? theta >= -NUDGE_STOP_RAD : theta <= NUDGE_STOP_RAD;
        if (done) {
          stopMotors();
          enterState(ALIGN);
          break;
        }
      }
      if (now - stateMs >= NUDGE_MAX_MS) {
        stopMotors();
        enterState(ALIGN);
      }
      break;

    case FOLLOW: {
      // steering
      bool frClose = isFresh(FR) && sensors[FR].filtered < TOO_CLOSE_CM;
      if (frClose || noseIntoWall()) {
        pivotLeft();
        resetController();
      } else if (geomValid) {
        wallController();
      } else {
        approachWithSingleSide();
      }
      // predict the position along the wall
      unsigned long dt = now - lastFollowMs;
      lastFollowMs = now;
      wallDriveMs += dt;
      if (frontEstValid) frontEst -= speedEst * dt / 1000.0f;
      updatePose();
      // correct it with the front sensor (not right after a turn, only when parallel to the wall)
      if (now - stateMs < FOLLOW_SETTLE_MS) break;
      bool parallel = !geomValid || fabs(theta) <= FOLLOW_ALIGNED_RAD;
      if (parallel && frontUsable() && sensors[FRONT].seq != lastFrontSeq) {
        lastFrontSeq = sensors[FRONT].seq;
        if (!followFrontSample()) break;             // started a recovery
      }
      followEvents();
      break;
    }

    case W3_BACK:
      // reverse back to the estimated W3 position
      if (now - stateMs >= backMs) {
        stopMotors();
        frontEst = W3_FRONT_CM;
        startDwell(W3, false);
      }
      break;

    case DWELL:
      if (now - stateMs >= DWELL_MS) onDwellDone();
      break;

    case DONE:
      digitalWrite(LED_PIN, (now / BLINK_MS) % 2);
      break;
  }
}

// ===== setup / loop =====
void setup() {
  pinMode(LEFT_MOTOR_A, OUTPUT);
  pinMode(LEFT_MOTOR_B, OUTPUT);
  pinMode(RIGHT_MOTOR_A, OUTPUT);
  pinMode(RIGHT_MOTOR_B, OUTPUT);
  analogWrite(LEFT_MOTOR_A, 0);           // motors off
  analogWrite(LEFT_MOTOR_B, 0);
  analogWrite(RIGHT_MOTOR_A, 0);
  analogWrite(RIGHT_MOTOR_B, 0);
  pinMode(PROX_IR, INPUT);
  pinMode(LINE_IR, INPUT);
  pinMode(LED_PIN, OUTPUT);
  for (byte i = 0; i < 3; i++) {
    pinMode(sensors[i].trig, OUTPUT);
    digitalWrite(sensors[i].trig, LOW);
    pinMode(sensors[i].echo, INPUT);
  }
  stateMs = millis();
  echoDoneUs = micros() - TRIGGER_GAP_US;
}

void loop() {
  updateSensors();
  updateGeometry();
  updateTape();
  updateFSM();
}
