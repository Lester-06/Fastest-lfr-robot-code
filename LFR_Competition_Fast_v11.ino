#include <Arduino.h>
#include <math.h>

// =====================================================
// LFR - FAST & ACCURATE ALL-TRACK SOLVER (v11)
// Arduino Nano + TB6612FNG + TechGeeks 8 IR PCB
//
// FIXES IN v11:
// 1. Eliminates dead-end / tip FAULT shutoffs:
//    - Extended recovery sweeps (850 ms -> 1800 ms) so
//      long-wheelbase chassis always sweeps past 180 deg
//    - Added smart REVERSE_RECOVER fallback: if a spin misses
//      after overshooting a dead-end tip, backs up onto the tape
//      instead of turning off!
//    - Faster dead-end trigger (GAP_MS = 45 ms) prevents overshoot
// 2. Faster & crisper speeds ("lil fast + accurate"):
//    - STRAIGHT_PWM = 185, CURVE_PWM = 130, TURN_PWM = 145
//    - Higher KD (34.0) + quadratic KP keeps straights rock-steady
//      and tight omega/hairpin curves razor-sharp
//    - Instant 1-frame active-braked turn lock-on (no overshoot)
// 3. Marble / patterned-floor noise immunity:
//    - Firmer Schmitt thresholds (580 ON / 400 OFF) ignore floor veins
//
// NORMAL PRIORITY: STRAIGHT > LEFT > RIGHT > U-TURN
// No EEPROM | No dry run | No route replay
// All original pins, buttons, LEDs & defaults preserved.
// =====================================================

// ================= PIN CONFIGURATION =================

const byte PWMA = 3, AIN1 = 5, AIN2 = 4;
const byte PWMB = 9, BIN1 = 7, BIN2 = 8;
const byte STBY = 6;

const byte BUTTON_CAL = 2;
const byte BUTTON_RUN = 10;

const byte LED_CAL = 11;
const byte LED_RUN = 12;

const byte N = 8;

const byte sensors[N] = {
  A7, A6, A5, A4, A3, A2, A1, A0
};

// Set true for black line on white floor, false for white line on black floor
const bool BLACK_READS_HIGH = true;

const bool REVERSE_A = false;
const bool REVERSE_B = false;

// ================= SPEED SETTINGS (FAST + ACCURATE) =================

const int STRAIGHT_PWM       = 185;  // Fast cruise on straights
const int CURVE_PWM          = 130;  // Quick & planted on omega/hairpin curves
const int MAX_PWM            = 235;
const int MIN_FOLLOW_PWM     = -110; // Strong inner-wheel reverse assist on tight bends

const int CAL_PWM            = 120;
const int JUNCTION_PWM       = 125;
const int TURN_PWM           = 145;  // Crisp, fast 90-deg & acute pivots
const int TURN_APPROACH_PWM  = 82;   // Controlled final capture (zero overshoot)
const int UTURN_PWM          = 145;
const int SEARCH_PWM         = 145;
const int REVERSE_PWM        = -125; // Backup speed if robot ever overshoots a tip

// ================= NON-LINEAR PD SETTINGS =================

const float KP_LINEAR        = 40.0f;
const float KP_QUAD          = 7.5f;
const float KD               = 34.0f;
const float PROBE_KP         = 16.0f;

const unsigned long CONTROL_US = 4000; // 250 Hz fixed control loop

// ================= SENSOR SETTINGS =================

const int MIN_RANGE            = 40;
const int BLACK_ON_THRESHOLD   = 580;  // Firmer threshold ignores marble floor veins
const int BLACK_OFF_THRESHOLD  = 400;
const int NOISE_THRESHOLD      = 150;

const byte JUNCTION_CONFIRM    = 2;
const byte CENTRE_CONFIRM      = 2;

const float EDGE_ERROR         = 1.35f;
const float HARD_CURVE_ERROR   = 1.80f;

// ================= CALIBRATION =================

const unsigned long CAL_MS     = 6000;
const unsigned long SWEEP_MS   = 1200;

// ================= JUNCTION & ACUTE SETTINGS =================

const unsigned long PROBE_MIN_MS     = 32;
const unsigned long PROBE_MAX_MS     = 72;

const unsigned long TURN_ALIGN_MS    = 16;  // Short axle alignment nudge at higher speed
const unsigned long BRAKE_PULSE_MS   = 20;  // TB6612FNG active short-brake pulse

const unsigned long REARM_MIN_MS     = 22;
const unsigned long REARM_MAX_MS     = 140;
const byte REARM_FRAMES              = 3;

const unsigned long ACUTE_HINT_MS    = 240;
const unsigned long ACUTE_TIP_MS     = 8;

// ================= TURN SETTINGS =================

const unsigned long TURN_MIN_MS      = 40;
const unsigned long ACUTE_MIN_MS     = 80;
const unsigned long TURN_MAX_MS      = 1300;

const unsigned long UTURN_MIN_MS     = 200;
const unsigned long UTURN_MAX_MS     = 1800;

const unsigned long TURN_RETRY_MS    = 1800;

// ================= RECOVERY SETTINGS (NO PREMATURE SHUTOFF) =================

const unsigned long GAP_MS           = 45;   // Short gap window prevents dead-end overshoot
const unsigned long EDGE_LOST_MS     = 8;

const unsigned long SEARCH_FIRST_MS  = 850;  // Sweeps >180 deg even on long-wheelbase chassis
const unsigned long SEARCH_SECOND_MS = 1800; // Full opposite sweep
const unsigned long REVERSE_MAX_MS   = 380;  // Backup onto tape if tip was overshot

// ================= FINISH SETTINGS =================

const bool USE_FINISH_PATCH          = true;

const byte FINISH_MIN_SENSORS        = 7;
const unsigned long FINISH_MS        = 180;

const byte PAD_ARM_FRAMES            = 25;
const unsigned long MIN_FINISH_DECISIONS = 0;

const unsigned long RUN_TIMEOUT_MS   = 180000;

// ================= ANTI-LOOP ESCAPE SETTINGS =================

const bool ENABLE_LOOP_ESCAPE        = true;

const byte HISTORY_SIZE              = 48;
const byte MAX_LOOP_PERIOD           = 20;
const byte CONTEXT_TABLE_SIZE        = 16;

const int8_t WINDING_LIMIT           = 4;

// ================= DIRECTIONS =================

enum Direction : byte {
  LEFT     = 0,
  STRAIGHT = 1,
  RIGHT    = 2,
  BACK     = 3
};

const byte EXIT_LEFT     = 0x01;
const byte EXIT_STRAIGHT = 0x02;
const byte EXIT_RIGHT    = 0x04;

// ================= ROBOT STATES =================

enum RobotState : byte {
  IDLE,
  CALIBRATING,
  RUNNING,
  FINISHED,
  FAULT
};

RobotState state = IDLE;

enum NavState : byte {
  FOLLOW,
  PROBE,
  ALIGN_FOR_TURN,
  BRAKE_BEFORE_TURN,
  TURNING,
  BRAKE_AFTER_TURN,
  REVERSE_RECOVER
};

NavState nav = FOLLOW;

enum TurnType : byte {
  SIDE_TURN,
  ACUTE_TURN,
  U_TURN,
  RECOVERY
};

TurnType turnType = SIDE_TURN;

// ================= STRUCTURES =================

struct Button {
  byte pin;
  bool raw;
  bool stable;
  unsigned long changed;
};

Button calButton = { BUTTON_CAL, HIGH, HIGH, 0 };
Button runButton = { BUTTON_RUN, HIGH, HIGH, 0 };

struct Reading {
  byte mask;
  byte count;
  byte groups;
  byte branches;
  byte acuteBranches;

  bool seen;
  bool centre;
  bool narrow;
  bool junction;

  float error;
  float innerError;
  bool innerSeen;
};

struct DecisionRecord {
  byte exits;
  byte dir;
  byte segBucket;
};

struct ContextSlot {
  uint16_t key;
  byte triedMask;
  byte lastDir;
  byte age;
};

// ================= FUNCTION PROTOTYPES =================

bool pressed(Button &b);
Reading readTrack();

void brakeMotors();
void stopMotors();
void drive(int left, int right);
void forward(int speed);
void rotateRobot(Direction direction, int speed);
void stopRobot(RobotState result);

void followPD(const Reading &r);
void driveProbeGuided(const Reading &r);
void updateFollow(const Reading &r);
void updateProbe(const Reading &r);
void updateAlign(const Reading &r);
void updateBrakeBeforeTurn(const Reading &r);
void updateTurn(const Reading &r);
void updateBrakeAfterTurn(const Reading &r);
void updateReverseRecover(const Reading &r);
void finishManeuver(const Reading &r);

void startTurnPhase(
  Direction direction,
  unsigned long minimum,
  unsigned long maximum,
  const Reading &r
);

void beginTurn(Direction direction, TurnType kind, const Reading &r);
void queueBrakedTurn(Direction direction, TurnType kind, bool alignFirst, const Reading &r);
void executeDecision(byte exits, const Reading &r);

Direction chooseDirection(byte exits, byte segBucket);
Direction priorityDirection(byte exits);
Direction unwindPriorityDirection(byte exits, int8_t winding);
Direction opposite(Direction d);

byte directionBit(Direction d);
byte computeSegmentBucket(unsigned long dtMs);
void rememberDecision(byte exits, Direction direction, byte segBucket);
byte detectLoop(byte currentExits, byte currentBucket, Direction &loopDirOut);
ContextSlot &getContextSlot(byte prevExits, byte curExits, byte segBucket);

bool checkFinish(const Reading &r);

// ================= SENSOR VARIABLES =================

int sensorMin[N];
int sensorMax[N];
int filteredRaw[N];
bool sensorBlack[N];

bool filterReady = false;
bool calibrated = false;

// ================= PD VARIABLES =================

bool pdReady = false;
float lastError = 0.0f;
float filteredChange = 0.0f;

// ================= LOOP MEMORY =================

DecisionRecord history[HISTORY_SIZE];
byte historyHead = 0;
byte historyCount = 0;

ContextSlot contextTable[CONTEXT_TABLE_SIZE];
byte contextTick = 0;

byte lastJunctionExits = 0;
int8_t loopWinding = 0;

unsigned long lastDecisionMs = 0;
unsigned long decisionCount = 0;
unsigned long loopEscapes = 0;

// ================= JUNCTION & ACUTE VARIABLES =================

bool junctionArmed = true;

byte junctionFrames = 0;
byte cleanFrames = 0;
byte forwardFrames = 0;

byte pendingExits = 0;
byte availableExits = 0;

byte acuteHint = 0;
unsigned long acuteHintTime = 0;
unsigned long rearmStarted = 0;

// ================= LINE LOSS VARIABLES =================

bool lineLost = false;
float lostError = 0.0f;
byte lostAcuteHint = 0;
unsigned long lostStarted = 0;

// ================= TURN VARIABLES =================

Direction turnDirection = RIGHT;
Direction pendingTurnDir = RIGHT;
TurnType pendingTurnKind = SIDE_TURN;

bool turnRetried = false;
bool reverseTried = false;
bool centreCleared = false;
bool approachSlowdown = false;

byte clearFrames = 0;

unsigned long turnMinimum = 0;
unsigned long turnMaximum = 0;

// ================= FINISH VARIABLES =================

bool padArmed = false;
bool padTiming = false;
byte padClearFrames = 0;
unsigned long padStarted = 0;

// ================= TIMERS =================

unsigned long calStarted = 0;
unsigned long lastSample = 0;
unsigned long lastControl = 0;
unsigned long runStarted = 0;
unsigned long navStarted = 0;

// ================= SERIAL LOGGING =================

void logEvent(const __FlashStringHelper *msg) {
  if (Serial.availableForWrite() >= 48) {
    Serial.println(msg);
  }
}

// ================= BUTTON DEBOUNCING =================

bool pressed(Button &b) {
  bool reading = digitalRead(b.pin);
  unsigned long now = millis();

  if (reading != b.raw) {
    b.raw = reading;
    b.changed = now;
  }

  if (reading != b.stable && now - b.changed >= 25) {
    b.stable = reading;
    return reading == LOW;
  }

  return false;
}

// ================= MOTOR CONTROL =================

void setMotor(
  byte pwm,
  byte in1,
  byte in2,
  int speed,
  bool reverse
) {
  speed = constrain(speed, -255, 255);

  if (reverse) {
    speed = -speed;
  }

  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    analogWrite(pwm, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    analogWrite(pwm, -speed);
  } else {
    digitalWrite(in1, LOW);
    digitalWrite(in2, LOW);
    analogWrite(pwm, 0);
  }
}

void drive(int left, int right) {
  setMotor(PWMA, AIN1, AIN2, left, REVERSE_A);
  setMotor(PWMB, BIN1, BIN2, right, REVERSE_B);
}

void forward(int speed) {
  drive(speed, speed);
}

void rotateRobot(Direction direction, int speed) {
  if (direction == LEFT) {
    drive(-speed, speed);
  } else {
    drive(speed, -speed);
  }
}

// TB6612FNG active short-brake
void brakeMotors() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(AIN2, HIGH);
  analogWrite(PWMA, 255);

  digitalWrite(BIN1, HIGH);
  digitalWrite(BIN2, HIGH);
  analogWrite(PWMB, 255);
}

void stopMotors() {
  drive(0, 0);
}

Direction opposite(Direction d) {
  return d == LEFT ? RIGHT : LEFT;
}

// ================= STOP ROBOT =================

void stopRobot(RobotState result) {
  if (result == FINISHED) {
    brakeMotors();
    delay(40);
  }

  stopMotors();
  digitalWrite(STBY, LOW);

  state = result;
  nav = FOLLOW;

  pdReady = false;
  lineLost = false;

  digitalWrite(LED_CAL, LOW);
  digitalWrite(LED_RUN, LOW);

  if (result == FINISHED) {
    digitalWrite(LED_CAL, HIGH);
    digitalWrite(LED_RUN, HIGH);

    Serial.println(F("FINISH PAD REACHED"));
    Serial.print(F("Time: "));
    Serial.println((millis() - runStarted) / 1000.0f);
    Serial.print(F("Decisions: "));
    Serial.println(decisionCount);
    Serial.print(F("Loop escapes: "));
    Serial.println(loopEscapes);

  } else if (result == FAULT) {
    Serial.println(F("FAULT: ROBOT STOPPED"));
  } else {
    digitalWrite(LED_RUN, calibrated);
    Serial.println(F("ROBOT STOPPED"));
  }
}

// ================= RESET NAVIGATION =================

void resetNavigation() {
  nav = FOLLOW;

  pdReady = false;
  filterReady = false;

  lastError = 0.0f;
  filteredChange = 0.0f;

  for (byte i = 0; i < N; i++) {
    sensorBlack[i] = false;
  }

  lineLost = false;
  lostError = 0.0f;
  lostAcuteHint = 0;

  junctionArmed = true;
  junctionFrames = 0;
  cleanFrames = 0;
  forwardFrames = 0;

  pendingExits = 0;
  availableExits = 0;

  acuteHint = 0;
  acuteHintTime = 0;

  turnRetried = false;
  reverseTried = false;
  centreCleared = false;
  approachSlowdown = false;

  clearFrames = 0;

  padArmed = false;
  padTiming = false;
  padClearFrames = 0;

  historyHead = 0;
  historyCount = 0;
  contextTick = 0;
  lastJunctionExits = 0;
  loopWinding = 0;

  lastDecisionMs = millis();
  decisionCount = 0;
  loopEscapes = 0;

  for (byte i = 0; i < CONTEXT_TABLE_SIZE; i++) {
    contextTable[i].key = 0;
    contextTable[i].triedMask = 0;
    contextTable[i].lastDir = BACK;
    contextTable[i].age = 0;
  }
}

// ================= START CALIBRATION =================

void startCalibration() {
  stopMotors();
  resetNavigation();

  calibrated = false;
  state = CALIBRATING;

  for (byte i = 0; i < N; i++) {
    sensorMin[i] = 1023;
    sensorMax[i] = 0;
  }

  digitalWrite(STBY, HIGH);
  digitalWrite(LED_CAL, HIGH);
  digitalWrite(LED_RUN, LOW);

  calStarted = millis();
  lastSample = calStarted - 4;

  Serial.println(F("CALIBRATION STARTED"));
}

// ================= UPDATE CALIBRATION =================

void updateCalibration() {
  unsigned long now = millis();
  unsigned long elapsed = now - calStarted;

  if (elapsed >= CAL_MS) {
    brakeMotors();
    delay(25);
    stopMotors();
    digitalWrite(STBY, LOW);

    state = IDLE;
    calibrated = true;

    Serial.println(F("Sensor Min Max Range"));

    for (byte i = 0; i < N; i++) {
      int range = sensorMax[i] - sensorMin[i];

      Serial.print(F("A"));
      Serial.print(7 - i);
      Serial.print(' ');
      Serial.print(sensorMin[i]);
      Serial.print(' ');
      Serial.print(sensorMax[i]);
      Serial.print(' ');
      Serial.println(range);

      if (range < MIN_RANGE) {
        calibrated = false;
      }
    }

    digitalWrite(LED_CAL, LOW);
    digitalWrite(LED_RUN, calibrated);

    filterReady = false;

    Serial.println(
      calibrated ?
      F("CALIBRATION SUCCESSFUL") :
      F("CALIBRATION FAILED")
    );

    return;
  }

  if (elapsed < SWEEP_MS / 2) {
    rotateRobot(LEFT, CAL_PWM);
  } else {
    unsigned long phase = (elapsed - SWEEP_MS / 2) / SWEEP_MS;
    rotateRobot(phase % 2 == 0 ? RIGHT : LEFT, CAL_PWM);
  }

  if (now - lastSample >= 4) {
    lastSample = now;

    for (byte i = 0; i < N; i++) {
      int raw = analogRead(sensors[i]);
      sensorMin[i] = min(sensorMin[i], raw);
      sensorMax[i] = max(sensorMax[i], raw);
    }
  }
}

// ================= SENSOR PROCESSING =================

Reading readTrack() {
  Reading r = {};

  int values[N];
  long moment = 0;
  long total = 0;

  long innerMoment = 0;
  long innerTotal = 0;

  bool previousBlack = false;

  for (byte i = 0; i < N; i++) {
    int raw = analogRead(sensors[i]);

    filteredRaw[i] = filterReady ?
      ((filteredRaw[i] + 3 * raw + 2) >> 2) :
      raw;

    int range = sensorMax[i] - sensorMin[i];
    long value = 0;

    if (range >= MIN_RANGE) {
      value = ((long)(filteredRaw[i] - sensorMin[i]) * 1000L) / range;
      value = constrain(value, 0L, 1000L);

      if (!BLACK_READS_HIGH) {
        value = 1000L - value;
      }
    }

    values[i] = (int)value;

    // Schmitt-trigger hysteresis filters out marble veins & glare
    bool black = sensorBlack[i] ?
      (value >= BLACK_OFF_THRESHOLD) :
      (value >= BLACK_ON_THRESHOLD);
    sensorBlack[i] = black;

    if (black) {
      r.mask |= (1U << i);
      r.count++;

      if (!previousBlack) {
        r.groups++;
      }
    }

    previousBlack = black;

    if (value >= NOISE_THRESHOLD) {
      long weight = (2L * i - 7);
      moment += weight * value;
      total += value;

      if (i >= 2 && i <= 5) {
        innerMoment += weight * value;
        innerTotal += value;
      }
    }
  }

  filterReady = true;

  r.seen = r.count > 0;
  r.error = (total > 0) ? ((float)moment / (2.0f * (float)total)) : 0.0f;

  r.innerSeen = (r.mask & 0x3C) != 0;
  r.innerError = (innerTotal > 0) ?
    ((float)innerMoment / (2.0f * (float)innerTotal)) : 0.0f;

  r.centre = (r.mask & 0x18) != 0;

  bool leftOuter  = (r.mask & 0x03) != 0;
  bool rightOuter = (r.mask & 0xC0) != 0;

  // Multi-stripe handling (acute spikes & diamond Y-splits)
  if (r.groups >= 2) {
    float predicted = pdReady ?
      constrain(lastError + filteredChange, -3.5f, 3.5f) :
      lastError;

    float closestDist = 10.0f;
    float chosenPos   = r.error;
    byte chosenMask   = 0;

    byte i = 0;
    while (i < N) {
      if (!sensorBlack[i]) {
        i++;
        continue;
      }

      byte groupMask = 0;
      long groupMoment = 0;
      long strength = 0;

      do {
        groupMask |= (1U << i);
        strength += values[i];
        groupMoment += (2L * i - 7) * values[i];
        i++;
      } while (i < N && sensorBlack[i]);

      float pos = (float)groupMoment / (2.0f * (float)strength);
      float dist = fabsf(pos - predicted);

      bool better =
        (dist + 0.35f < closestDist) ||
        (fabsf(dist - closestDist) <= 0.35f && pos < chosenPos);

      if (better) {
        closestDist = dist;
        chosenPos = pos;
        chosenMask = groupMask;
      }
    }

    r.error = chosenPos;

    byte otherMask = r.mask & ~chosenMask;
    if (otherMask & 0x0F) r.acuteBranches |= EXIT_LEFT;
    if (otherMask & 0xF0) r.acuteBranches |= EXIT_RIGHT;
  }

  // Contiguous broad 90-deg / X-crossing junction detection
  bool broad =
    (r.count >= 5) ||
    (r.count >= 4 && r.groups == 1 && r.centre && (leftOuter || rightOuter));

  if (broad) {
    if (leftOuter)  r.branches |= EXIT_LEFT;
    if (rightOuter) r.branches |= EXIT_RIGHT;
  }

  r.junction = (r.branches != 0);

  r.narrow =
    r.seen &&
    r.centre &&
    r.groups == 1 &&
    r.count <= 4 &&
    !(r.mask & 0x81) &&
    fabsf(r.error) <= EDGE_ERROR;

  return r;
}

// ================= NON-LINEAR PD LINE FOLLOWING =================

void followPD(const Reading &r) {
  if (!pdReady) {
    lastError = r.error;
    filteredChange = 0.0f;
    pdReady = true;
  }

  float change = r.error - lastError;
  filteredChange += 0.45f * (change - filteredChange);
  lastError = r.error;

  float absErr = fabsf(r.error);

  float pTerm = (KP_LINEAR * r.error) + (KP_QUAD * r.error * absErr);
  float correction = pTerm + (KD * filteredChange);

  float offset = constrain(absErr / 3.2f, 0.0f, 1.0f);
  float turnFactor = constrain(offset + fabsf(filteredChange) * 0.28f, 0.0f, 1.0f);
  int base = STRAIGHT_PWM - (int)((STRAIGHT_PWM - CURVE_PWM) * turnFactor);

  int minPwm = (absErr >= HARD_CURVE_ERROR) ? MIN_FOLLOW_PWM : 0;

  int leftSpeed  = constrain((int)(base + correction), minPwm, MAX_PWM);
  int rightSpeed = constrain((int)(base - correction), minPwm, MAX_PWM);

  drive(leftSpeed, rightSpeed);
}

void driveProbeGuided(const Reading &r) {
  if (r.innerSeen) {
    int corr = (int)(PROBE_KP * r.innerError);
    int leftSpeed  = constrain(JUNCTION_PWM + corr, 50, JUNCTION_PWM + 50);
    int rightSpeed = constrain(JUNCTION_PWM - corr, 50, JUNCTION_PWM + 50);
    drive(leftSpeed, rightSpeed);
  } else {
    forward(JUNCTION_PWM);
  }
}

// =====================================================
// ANTI-LOOP MEMORY & DETECTION
// =====================================================

byte computeSegmentBucket(unsigned long dtMs) {
  if (dtMs < 250UL)  return 0;
  if (dtMs < 550UL)  return 1;
  if (dtMs < 1000UL) return 2;
  if (dtMs < 1800UL) return 3;
  return 4;
}

void rememberDecision(byte exits, Direction direction, byte segBucket) {
  history[historyHead].exits     = exits & 0x07;
  history[historyHead].dir       = (byte)direction;
  history[historyHead].segBucket = segBucket;

  historyHead = (historyHead + 1) % HISTORY_SIZE;
  if (historyCount < HISTORY_SIZE) historyCount++;

  if (direction == LEFT) {
    if (loopWinding < 12) loopWinding++;
  } else if (direction == RIGHT) {
    if (loopWinding > -12) loopWinding--;
  } else if (direction == BACK) {
    loopWinding = 0;
  }
}

DecisionRecord previousRecord(byte back) {
  DecisionRecord empty = { 0, BACK, 0 };
  if (back == 0 || back > historyCount) return empty;
  byte index = (historyHead + HISTORY_SIZE - back) % HISTORY_SIZE;
  return history[index];
}

ContextSlot &getContextSlot(byte prevExits, byte curExits, byte segBucket) {
  uint16_t key =
    ((uint16_t)(prevExits & 0x07) << 6) |
    ((uint16_t)(curExits & 0x07) << 3) |
    (uint16_t)(segBucket & 0x07) |
    0x8000U;

  contextTick++;

  byte freeIdx = 255;
  byte oldestIdx = 0;
  byte maxAgeDiff = 0;

  for (byte i = 0; i < CONTEXT_TABLE_SIZE; i++) {
    if (contextTable[i].key == key) {
      contextTable[i].age = contextTick;
      return contextTable[i];
    }

    if (contextTable[i].key == 0 && freeIdx == 255) {
      freeIdx = i;
    }

    byte ageDiff = (byte)(contextTick - contextTable[i].age);
    if (ageDiff >= maxAgeDiff) {
      maxAgeDiff = ageDiff;
      oldestIdx = i;
    }
  }

  byte idx = (freeIdx != 255) ? freeIdx : oldestIdx;
  contextTable[idx].key       = key;
  contextTable[idx].triedMask = 0;
  contextTable[idx].lastDir   = BACK;
  contextTable[idx].age       = contextTick;
  return contextTable[idx];
}

byte detectLoop(byte currentExits, byte currentBucket, Direction &loopDirOut) {
  if (!ENABLE_LOOP_ESCAPE) return 0;

  if (historyCount >= 4) {
    DecisionRecord r1 = previousRecord(1);
    if (r1.exits == currentExits && (r1.dir == LEFT || r1.dir == RIGHT)) {
      bool allSame = true;
      for (byte k = 2; k <= 4; k++) {
        DecisionRecord rk = previousRecord(k);
        if (rk.exits != currentExits || rk.dir != r1.dir) {
          allSame = false;
          break;
        }
      }
      if (allSame) {
        loopDirOut = static_cast<Direction>(r1.dir);
        return 1;
      }
    }
  }

  for (byte period = 2; period <= MAX_LOOP_PERIOD; period++) {
    if (historyCount < (byte)(period * 2)) break;

    DecisionRecord cand = previousRecord(period);
    if (cand.exits != currentExits) continue;

    int8_t entryDiff = (int8_t)cand.segBucket - (int8_t)currentBucket;
    if (entryDiff < -1 || entryDiff > 1) continue;

    bool repeated = true;
    int8_t cycleWinding = 0;
    bool timingMatches = true;

    for (byte i = 1; i <= period; i++) {
      DecisionRecord recent = previousRecord(i);
      DecisionRecord older  = previousRecord(i + period);

      if (recent.exits != older.exits || recent.dir != older.dir) {
        repeated = false;
        break;
      }

      int8_t segDiff = (int8_t)recent.segBucket - (int8_t)older.segBucket;
      if (segDiff < -1 || segDiff > 1) timingMatches = false;

      if (recent.dir == LEFT)       cycleWinding++;
      else if (recent.dir == RIGHT) cycleWinding--;
    }

    if (repeated && (cycleWinding != 0 || timingMatches)) {
      loopDirOut = static_cast<Direction>(cand.dir);
      return period;
    }
  }

  return 0;
}

byte directionBit(Direction d) {
  if (d == BACK) return 0;
  return 1U << (byte)d;
}

Direction priorityDirection(byte exits) {
  if (exits & EXIT_STRAIGHT) return STRAIGHT;
  if (exits & EXIT_LEFT)     return LEFT;
  if (exits & EXIT_RIGHT)    return RIGHT;
  return BACK;
}

Direction unwindPriorityDirection(byte exits, int8_t winding) {
  if (exits & EXIT_STRAIGHT) return STRAIGHT;
  if (winding > 0) {
    if (exits & EXIT_RIGHT) return RIGHT;
    if (exits & EXIT_LEFT)  return LEFT;
  } else if (winding < 0) {
    if (exits & EXIT_LEFT)  return LEFT;
    if (exits & EXIT_RIGHT) return RIGHT;
  }
  return priorityDirection(exits);
}

Direction chooseDirection(byte exits, byte segBucket) {
  exits &= 0x07;
  if (exits == 0) return BACK;

  byte count = 0;
  if (exits & EXIT_STRAIGHT) count++;
  if (exits & EXIT_LEFT)     count++;
  if (exits & EXIT_RIGHT)    count++;

  Direction normal = priorityDirection(exits);

  if (count == 1 || !ENABLE_LOOP_ESCAPE) {
    return normal;
  }

  ContextSlot &slot = getContextSlot(lastJunctionExits, exits, segBucket);

  Direction loopingDir = normal;
  bool patternLoop = (detectLoop(exits, segBucket, loopingDir) > 0);
  bool windingLoop = (abs(loopWinding) >= WINDING_LIMIT);

  if (!patternLoop && !windingLoop) {
    slot.triedMask |= directionBit(normal);
    slot.lastDir = (byte)normal;
    return normal;
  }

  byte bannedMask = 0;
  if (patternLoop) bannedMask |= directionBit(loopingDir);
  if (windingLoop) bannedMask |= (loopWinding > 0) ? EXIT_LEFT : EXIT_RIGHT;
  if (slot.lastDir != BACK) {
    bannedMask |= directionBit(static_cast<Direction>(slot.lastDir));
  }

  slot.triedMask |= bannedMask;

  byte alternatives = exits & ~slot.triedMask;
  if (alternatives == 0) {
    slot.triedMask = bannedMask & exits;
    alternatives = exits & ~bannedMask;
  }
  if (alternatives == 0 && patternLoop) {
    alternatives = exits & ~directionBit(loopingDir);
  }
  if (alternatives == 0 && windingLoop) {
    alternatives = exits & ~((loopWinding > 0) ? EXIT_LEFT : EXIT_RIGHT);
  }
  if (alternatives == 0) {
    alternatives = exits;
  }

  Direction selected = windingLoop ?
    unwindPriorityDirection(alternatives, loopWinding) :
    priorityDirection(alternatives);

  slot.triedMask |= directionBit(selected);
  slot.lastDir = (byte)selected;

  if (loopWinding > 0)      loopWinding -= 2;
  else if (loopWinding < 0) loopWinding += 2;

  loopEscapes++;
  logEvent(F("LOOP ESCAPE -> ALTERNATIVE EXIT"));
  return selected;
}

// ================= MANEUVER COMPLETION =================

void finishManeuver(const Reading &r) {
  nav = FOLLOW;

  pdReady = false;
  lastError = r.error;
  filteredChange = 0.0f;

  lineLost = false;
  junctionArmed = false;

  junctionFrames = 0;
  cleanFrames = 0;
  forwardFrames = 0;

  pendingExits = 0;
  availableExits = 0;

  acuteHint = 0;
  lostAcuteHint = 0;

  turnRetried = false;
  reverseTried = false;
  approachSlowdown = false;

  rearmStarted = millis();

  clearFrames = 0;
  padTiming = false;

  forward(JUNCTION_PWM);
}

// ================= QUEUE BRAKED TURN =================

void queueBrakedTurn(
  Direction direction,
  TurnType kind,
  bool alignFirst,
  const Reading &r
) {
  pendingTurnDir = direction;
  pendingTurnKind = kind;
  navStarted = millis();

  if (alignFirst && TURN_ALIGN_MS > 0) {
    nav = ALIGN_FOR_TURN;
    driveProbeGuided(r);
  } else {
    nav = BRAKE_BEFORE_TURN;
    brakeMotors();
  }
}

// ================= START JUNCTION PROBE =================

void startProbe() {
  nav = PROBE;
  navStarted = millis();

  availableExits = pendingExits;
  pendingExits = 0;

  junctionFrames = 0;
  forwardFrames = 0;

  lineLost = false;
  pdReady = false;

  forward(JUNCTION_PWM);
  logEvent(F("JUNCTION PROBE"));
}

// ================= EXECUTE DECISION =================

void executeDecision(byte exits, const Reading &r) {
  unsigned long now = millis();
  byte segBucket = computeSegmentBucket(now - lastDecisionMs);
  lastDecisionMs = now;

  Direction direction = chooseDirection(exits, segBucket);

  rememberDecision(exits, direction, segBucket);
  lastJunctionExits = exits & 0x07;
  decisionCount++;

  if (Serial.availableForWrite() >= 40) {
    Serial.print(F("EXITS: "));
    if (exits & EXIT_STRAIGHT) Serial.print('S');
    if (exits & EXIT_LEFT)     Serial.print('L');
    if (exits & EXIT_RIGHT)    Serial.print('R');
    Serial.print(F(" -> "));
    Serial.println("LSRB"[(byte)direction]);
  }

  switch (direction) {
    case STRAIGHT:
      finishManeuver(r);
      break;

    case LEFT:
      queueBrakedTurn(LEFT, SIDE_TURN, true, r);
      break;

    case RIGHT:
      queueBrakedTurn(RIGHT, SIDE_TURN, true, r);
      break;

    case BACK:
      queueBrakedTurn(RIGHT, U_TURN, false, r);
      break;
  }
}

// ================= UPDATE JUNCTION PROBE =================

void updateProbe(const Reading &r) {
  unsigned long elapsed = millis() - navStarted;

  availableExits |= r.branches;

  if (r.narrow && !r.junction) {
    if (forwardFrames < CENTRE_CONFIRM) forwardFrames++;
  } else {
    forwardFrames = 0;
  }

  if (elapsed < PROBE_MIN_MS) {
    driveProbeGuided(r);
    return;
  }

  if (
    USE_FINISH_PATCH &&
    padArmed &&
    padTiming &&
    r.count >= FINISH_MIN_SENSORS
  ) {
    forward(JUNCTION_PWM);
    return;
  }

  if (r.junction && elapsed < PROBE_MAX_MS) {
    driveProbeGuided(r);
    return;
  }

  if (forwardFrames >= CENTRE_CONFIRM) {
    availableExits |= EXIT_STRAIGHT;
  } else if (r.narrow && elapsed < PROBE_MAX_MS) {
    driveProbeGuided(r);
    return;
  }

  if (r.seen && !r.junction && !r.narrow && r.groups == 1) {
    if (r.error <= -EDGE_ERROR)      availableExits |= EXIT_LEFT;
    else if (r.error >= EDGE_ERROR)  availableExits |= EXIT_RIGHT;
  }

  if (
    !(availableExits & EXIT_STRAIGHT) &&
    !r.seen &&
    (millis() - acuteHintTime <= ACUTE_HINT_MS)
  ) {
    if (acuteHint == EXIT_LEFT || acuteHint == EXIT_RIGHT) {
      Direction d = (acuteHint == EXIT_LEFT) ? LEFT : RIGHT;
      logEvent(F("ACUTE VERTEX TURN"));
      queueBrakedTurn(d, ACUTE_TURN, false, r);
      return;
    }
  }

  if (availableExits == 0 && r.seen) {
    finishManeuver(r);
    return;
  }

  if (availableExits == 0) {
    beginTurn(lastError < 0.0f ? LEFT : RIGHT, RECOVERY, r);
    return;
  }

  executeDecision(availableExits, r);
}

// ================= AXLE ALIGNMENT & BRAKE PHASES =================

void updateAlign(const Reading &r) {
  if (millis() - navStarted < TURN_ALIGN_MS) {
    driveProbeGuided(r);
    return;
  }

  nav = BRAKE_BEFORE_TURN;
  navStarted = millis();
  brakeMotors();
}

void updateBrakeBeforeTurn(const Reading &r) {
  if (millis() - navStarted < BRAKE_PULSE_MS) {
    brakeMotors();
    return;
  }

  beginTurn(pendingTurnDir, pendingTurnKind, r);
}

// ================= START TURN PHASE =================

void startTurnPhase(
  Direction direction,
  unsigned long minimum,
  unsigned long maximum,
  const Reading &r
) {
  nav = TURNING;

  turnDirection = direction;
  turnMinimum = minimum;
  turnMaximum = maximum;

  navStarted = millis();

  centreCleared = !r.narrow;
  approachSlowdown = false;
  clearFrames = 0;

  pdReady = false;
  lineLost = false;
  padTiming = false;

  int speed =
    turnType == U_TURN ? UTURN_PWM :
    (turnType == RECOVERY ? SEARCH_PWM : TURN_PWM);

  rotateRobot(turnDirection, speed);
}

void beginTurn(Direction direction, TurnType kind, const Reading &r) {
  turnType = kind;
  turnRetried = false;
  reverseTried = false;

  if (kind == U_TURN) {
    logEvent(F("U-TURN"));
    startTurnPhase(direction, UTURN_MIN_MS, UTURN_MAX_MS, r);
  } else if (kind == ACUTE_TURN) {
    logEvent(direction == LEFT ? F("ACUTE LEFT") : F("ACUTE RIGHT"));
    startTurnPhase(direction, ACUTE_MIN_MS, TURN_MAX_MS, r);
  } else if (kind == RECOVERY) {
    logEvent(F("LINE RECOVERY"));
    startTurnPhase(direction, 0, SEARCH_FIRST_MS, r);
  } else {
    logEvent(direction == LEFT ? F("TURN LEFT") : F("TURN RIGHT"));
    startTurnPhase(direction, TURN_MIN_MS, TURN_MAX_MS, r);
  }
}

// ================= UPDATE TURN (FAST TWO-STAGE + INSTANT BRAKE) =================

void updateTurn(const Reading &r) {
  unsigned long elapsed = millis() - navStarted;

  int baseSpeed =
    turnType == U_TURN ? UTURN_PWM :
    (turnType == RECOVERY ? SEARCH_PWM : TURN_PWM);

  if (!r.narrow) {
    if (clearFrames < 2) clearFrames++;
    if (clearFrames >= 2) centreCleared = true;
  } else {
    clearFrames = 0;
  }

  // Slow down as the leading outer sensor catches the incoming line
  if (centreCleared && elapsed >= turnMinimum && !approachSlowdown) {
    bool leadingHit =
      (turnDirection == LEFT  && (r.mask & 0x07) != 0) ||
      (turnDirection == RIGHT && (r.mask & 0xE0) != 0);

    if (leadingHit) {
      approachSlowdown = true;
    }
  }

  // Instant 1-frame capture with active brake (prevents skipping past line at high turn speed)
  bool targetFound =
    centreCleared &&
    elapsed >= turnMinimum &&
    r.seen &&
    r.centre &&
    r.groups == 1 &&
    fabsf(r.error) <= 1.45f;

  if (targetFound) {
    brakeMotors();
    logEvent(F("LINE ACQUIRED"));
    nav = BRAKE_AFTER_TURN;
    navStarted = millis();
    return;
  }

  // Timeout escalation: opposite sweep -> reverse backup -> fault only if truly off-track
  if (elapsed >= turnMaximum) {
    if (!turnRetried) {
      turnRetried = true;
      logEvent(F("TURN RETRY: OPPOSITE SIDE"));

      unsigned long retryTime =
        turnType == RECOVERY ? SEARCH_SECOND_MS : TURN_RETRY_MS;

      turnType = RECOVERY;
      startTurnPhase(opposite(turnDirection), 0, retryTime, r);
      return;
    }

    if (!reverseTried) {
      reverseTried = true;
      logEvent(F("TIP OVERSHOOT -> REVERSING TO LINE"));
      nav = REVERSE_RECOVER;
      navStarted = millis();
      drive(REVERSE_PWM, REVERSE_PWM);
      return;
    }

    Serial.println(F("RECOVERY FAILED"));
    stopRobot(FAULT);
    return;
  }

  int activeSpeed = approachSlowdown ? TURN_APPROACH_PWM : baseSpeed;
  rotateRobot(turnDirection, activeSpeed);
}

// ================= REVERSE RECOVERY (SAVES OVERSHOT DEAD ENDS) =================

void updateReverseRecover(const Reading &r) {
  unsigned long elapsed = millis() - navStarted;

  if (r.seen) {
    brakeMotors();
    if (r.centre) {
      logEvent(F("RECOVERED VIA REVERSE"));
      nav = BRAKE_AFTER_TURN;
      navStarted = millis();
    } else {
      // Line caught on an outer sensor: spin gently toward it to center up
      Direction d = (r.error < 0.0f) ? LEFT : RIGHT;
      turnRetried = false;
      turnType = RECOVERY;
      startTurnPhase(d, 0, SEARCH_FIRST_MS, r);
    }
    return;
  }

  if (elapsed >= REVERSE_MAX_MS) {
    // Reversed back near the tip: do one final full spin to catch the line
    brakeMotors();
    turnRetried = true; // Next timeout after this spin will fault
    turnType = RECOVERY;
    startTurnPhase(opposite(turnDirection), 0, SEARCH_SECOND_MS, r);
    return;
  }

  drive(REVERSE_PWM, REVERSE_PWM);
}

void updateBrakeAfterTurn(const Reading &r) {
  if (millis() - navStarted < BRAKE_PULSE_MS) {
    brakeMotors();
    return;
  }

  finishManeuver(r);
}

// ================= FINISH DETECTION =================

bool checkFinish(const Reading &r) {
  if (
    !USE_FINISH_PATCH ||
    !padArmed ||
    nav == TURNING ||
    nav == BRAKE_BEFORE_TURN ||
    nav == BRAKE_AFTER_TURN ||
    nav == REVERSE_RECOVER ||
    decisionCount < MIN_FINISH_DECISIONS
  ) {
    padTiming = false;
    return false;
  }

  if (r.count < FINISH_MIN_SENSORS) {
    padTiming = false;
    return false;
  }

  unsigned long now = millis();

  if (!padTiming) {
    padTiming = true;
    padStarted = now;
  }

  if (now - padStarted >= FINISH_MS) {
    stopRobot(FINISHED);
    return true;
  }

  return false;
}

// ================= MAIN LINE FOLLOWING =================

void updateFollow(const Reading &r) {
  unsigned long now = millis();

  // ================= FINISH ARMING =================

  if (!padArmed) {
    if (r.narrow) {
      if (padClearFrames < PAD_ARM_FRAMES) padClearFrames++;
      if (padClearFrames >= PAD_ARM_FRAMES) {
        padArmed = true;
        logEvent(F("FINISH DETECTION ARMED"));
      }
    } else {
      padClearFrames = 0;
    }
  }

  // ================= JUNCTION REARM =================

  if (!junctionArmed) {
    if (r.seen && !r.junction && r.groups == 1) {
      if (cleanFrames < REARM_FRAMES) cleanFrames++;
    } else {
      cleanFrames = 0;
    }

    if (cleanFrames >= REARM_FRAMES && now - rearmStarted >= REARM_MIN_MS) {
      junctionArmed = true;
    }

    if (!junctionArmed && now - rearmStarted >= REARM_MAX_MS) {
      junctionArmed = true;
    }
  }

  // ================= ACUTE SPIKE / SIDE BRANCH MEMORY =================

  byte hintBits = r.acuteBranches | r.branches;
  if (hintBits != 0) {
    if (now - acuteHintTime > ACUTE_HINT_MS) {
      acuteHint = 0;
    }
    if (hintBits == EXIT_LEFT || hintBits == EXIT_RIGHT) {
      acuteHint = hintBits;
    } else {
      acuteHint |= hintBits;
    }
    acuteHintTime = now;
  }

  // ================= BROAD / 90-DEG / X-CROSSING DETECTION =================

  if (junctionArmed && r.junction) {
    pendingExits |= r.branches;
    lineLost = false;

    driveProbeGuided(r);

    if (++junctionFrames >= JUNCTION_CONFIRM) {
      startProbe();
    }

    return;
  }

  junctionFrames = 0;
  pendingExits = 0;

  // ================= LINE LOSS (ACUTE SPIKE / SHARP CURVE / DEAD END) =================

  if (!r.seen) {
    if (!lineLost) {
      lineLost = true;
      lostStarted = now;
      lostError = lastError;
      lostAcuteHint = (now - acuteHintTime <= ACUTE_HINT_MS) ? acuteHint : 0;
      pdReady = false;
      logEvent(F("LINE LOST"));
    }

    unsigned long elapsed = now - lostStarted;

    // 1. Acute V-spike vertex: immediate braked pivot toward latched leg
    if (lostAcuteHint == EXIT_LEFT || lostAcuteHint == EXIT_RIGHT) {
      if (elapsed < ACUTE_TIP_MS) {
        forward(JUNCTION_PWM);
      } else {
        Direction d = (lostAcuteHint == EXIT_LEFT) ? LEFT : RIGHT;
        queueBrakedTurn(d, ACUTE_TURN, false, r);
      }
      return;
    }

    // 2. Sharp curve / edge overshoot: pivot toward last known edge (with full 850ms sweep!)
    if (fabsf(lostError) >= EDGE_ERROR) {
      if (elapsed < EDGE_LOST_MS) {
        forward(JUNCTION_PWM);
      } else {
        queueBrakedTurn(lostError < 0.0f ? LEFT : RIGHT, RECOVERY, false, r);
      }
      return;
    }

    // 3. Small gap window (kept tight at 45ms so dead ends don't overshoot)
    if (elapsed < GAP_MS) {
      forward(JUNCTION_PWM);
      return;
    }

    // 4. Confirmed dead end: braked U-turn
    byte segBucket = computeSegmentBucket(now - lastDecisionMs);
    lastDecisionMs = now;
    rememberDecision(0, BACK, segBucket);
    lastJunctionExits = 0;
    decisionCount++;

    queueBrakedTurn(RIGHT, U_TURN, false, r);
    return;
  }

  // ================= LINE REACQUIRED =================

  if (lineLost) {
    lineLost = false;
    pdReady = false;
    logEvent(F("LINE REACQUIRED"));
  }

  if (!junctionArmed && r.junction) {
    driveProbeGuided(r);
    return;
  }

  followPD(r);
}

// ================= START RUN =================

void startRun() {
  if (!calibrated) {
    Serial.println(F("CALIBRATE FIRST"));
    return;
  }

  resetNavigation();

  Reading r = readTrack();

  if (!r.seen || r.count >= FINISH_MIN_SENSORS) {
    Serial.println(F("PLACE ROBOT ON START LINE"));
    return;
  }

  state = RUNNING;

  digitalWrite(STBY, HIGH);
  digitalWrite(LED_CAL, LOW);
  digitalWrite(LED_RUN, HIGH);

  lastError = r.error;
  runStarted = millis();
  lastDecisionMs = runStarted;
  lastControl = micros() - CONTROL_US;

  Serial.println(F("FAST ALL-TRACK SOLVER v11 STARTED"));
}

// ================= UPDATE ROBOT =================

void updateRun() {
  if (millis() - runStarted >= RUN_TIMEOUT_MS) {
    logEvent(F("RUN TIMEOUT"));
    stopRobot(FAULT);
    return;
  }

  unsigned long now = micros();
  if (now - lastControl < CONTROL_US) {
    return;
  }
  lastControl = now;

  Reading r = readTrack();

  if (checkFinish(r)) {
    return;
  }

  switch (nav) {
    case FOLLOW:
      updateFollow(r);
      break;

    case PROBE:
      updateProbe(r);
      break;

    case ALIGN_FOR_TURN:
      updateAlign(r);
      break;

    case BRAKE_BEFORE_TURN:
      updateBrakeBeforeTurn(r);
      break;

    case TURNING:
      updateTurn(r);
      break;

    case BRAKE_AFTER_TURN:
      updateBrakeAfterTurn(r);
      break;

    case REVERSE_RECOVER:
      updateReverseRecover(r);
      break;
  }
}

// ================= SETUP =================

void setup() {
  Serial.begin(115200);

#ifdef __AVR__
  ADCSRA = (ADCSRA & 0xF8) | 0x06;
#endif

  pinMode(STBY, OUTPUT);
  digitalWrite(STBY, LOW);

  pinMode(PWMA, OUTPUT);
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);

  pinMode(PWMB, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);

  pinMode(BUTTON_CAL, INPUT_PULLUP);
  pinMode(BUTTON_RUN, INPUT_PULLUP);

  pinMode(LED_CAL, OUTPUT);
  pinMode(LED_RUN, OUTPUT);

  stopMotors();
  digitalWrite(LED_CAL, LOW);
  digitalWrite(LED_RUN, LOW);

  Serial.println(F("=========================="));
  Serial.println(F("ALL-TRACK LFR SOLVER v11"));
  Serial.println(F("FAST + REVERSE RECOVERY"));
  Serial.println(F("LEFT: CALIBRATE"));
  Serial.println(F("RIGHT: START/STOP"));
  Serial.println(F("=========================="));
}

// ================= MAIN LOOP =================

void loop() {
  bool calPressed = pressed(calButton);
  bool runPressed = pressed(runButton);

  if (calPressed || runPressed) {
    if (state == RUNNING || state == CALIBRATING) {
      if (state == CALIBRATING) {
        calibrated = false;
      }
      stopRobot(IDLE);
      return;
    }

    if (runPressed) {
      startRun();
    } else {
      startCalibration();
    }
  }

  if (state == CALIBRATING) {
    updateCalibration();
  } else if (state == RUNNING) {
    updateRun();
  } else if (state == FAULT) {
    bool blink = (millis() / 200) % 2;
    digitalWrite(LED_CAL, blink);
    digitalWrite(LED_RUN, blink);
  }
}
