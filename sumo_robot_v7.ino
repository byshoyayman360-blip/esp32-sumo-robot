#include <Arduino.h>

constexpr uint8_t US_FRONT_TRIG = 32;
constexpr uint8_t US_FRONT_ECHO = 36;
constexpr uint8_t US_RIGHT_TRIG = 33;
constexpr uint8_t US_RIGHT_ECHO = 39;
constexpr uint8_t US_LEFT_TRIG = 25;
constexpr uint8_t US_LEFT_ECHO = 34;
constexpr uint8_t US_REAR_TRIG = 26;
constexpr uint8_t US_REAR_ECHO = 35;

constexpr uint8_t PIN_ENA = 23;
constexpr uint8_t PIN_IN1 = 22;
constexpr uint8_t PIN_IN2 = 21;
constexpr uint8_t PIN_ENB = 17;
constexpr uint8_t PIN_IN3 = 19;
constexpr uint8_t PIN_IN4 = 18;

constexpr uint8_t EDGE_FL = 27;
constexpr uint8_t EDGE_FR = 13;
constexpr uint8_t EDGE_RL = 16;
constexpr uint8_t EDGE_RR = 4;

constexpr uint32_t US_TIMEOUT_US   = 10000;
constexpr uint32_t INTER_PING_US   = 4000;
constexpr uint16_t US_MAX_CM       = 150;
constexpr uint16_t US_PUSH_EXIT_CM = 65;
constexpr uint16_t US_TIE_CM       = 5;
constexpr uint32_t RAMP_DUTY_PER_SEC = 6000;
constexpr uint16_t US_MIN_CM       = 3;
constexpr uint32_t US_MIN_DUR_US   = 58u * US_MIN_CM;
constexpr uint32_t US_MAX_DUR_US   = 58u * US_MAX_CM;

constexpr uint32_t US_SCAN_CYCLE_MS = (4u * (US_TIMEOUT_US + INTER_PING_US)) / 1000u;
constexpr uint32_t US_STALE_MS     = 3u * US_SCAN_CYCLE_MS;
constexpr uint8_t US_FILTER_N      = 3;

constexpr uint8_t   DUTY_SEARCH     = 90;
constexpr uint8_t   DUTY_TRACK      = 120;
constexpr uint8_t   DUTY_ESCAPE     = 150;
constexpr uint8_t   DUTY_ESCAPE_HARD = 210;
constexpr uint8_t   DUTY_FLANK      = 200;
constexpr uint8_t   DUTY_MAX        = 255;

constexpr uint16_t FLANK_START_CM   = 35;
constexpr uint16_t FLANK_MIN_CM     = 12;
constexpr uint16_t FLANK_SIDE_CM    = 45;
constexpr uint16_t FLANK_PASS_CM    = 60;
constexpr uint32_t FLANK_TURN_MS    = 900;
constexpr uint32_t FLANK_DRIVE_MS   = 1300;

constexpr uint32_t SEARCH_TURN_MS    = 1500;
constexpr uint32_t SEARCH_DRIVE_MS   = 300;
constexpr uint32_t SEARCH_ESCAPE_SWEEP_MS = 1600;

constexpr int16_t COUNTER_CLOSING_CMPS = 100;
constexpr uint16_t COUNTER_RANGE_CM    = 60;
constexpr uint32_t COUNTER_MS          = 300;
constexpr uint32_t COUNTER_COOLDOWN_MS = 800;
constexpr uint8_t DUTY_COUNTER         = 220;

constexpr uint8_t DUTY_SIDE_PUSH       = 200;
constexpr uint8_t DUTY_SIDE_PUSH_IN    = 60;
constexpr uint16_t US_SIDE_PUSH_CM     = 50;
constexpr uint32_t TRACK_LOST_MS    = 800;
constexpr uint32_t ESCAPE_MIN_MS    = 250;
constexpr uint32_t ESCAPE_CLEAR_MS  = 200;
constexpr uint32_t ESCAPE_PHASE_MS  = 700;
constexpr uint32_t ESCAPE_MAX_MS    = 8000;
constexpr uint32_t LOOP_MAX_MS      = 120;
constexpr uint8_t LOOP_MAX_HITS     = 5;
constexpr uint32_t EDGE_CONFIRM_MS  = 8;
constexpr uint32_t EDGE_FLUTTER_MS  = 400;
constexpr uint8_t EDGE_FLUTTER_MAX = 6;
constexpr uint8_t US_MISS_LIMIT     = 3;
constexpr uint32_t PUSH_HOLD_MS     = 250;

constexpr bool MOTOR_A_INVERTED = false;
constexpr bool MOTOR_B_INVERTED = false;

enum State : uint8_t { ST_SAFE_STOP, ST_SEARCH, ST_TRACK, ST_PUSH, ST_ESCAPE, ST_FLANK, ST_COUNTER };

enum Side : uint8_t { SIDE_FRONT = 0, SIDE_RIGHT = 1, SIDE_REAR = 2, SIDE_LEFT = 3 };
enum EdgeIx : uint8_t { EDGE_IX_FL = 0, EDGE_IX_FR = 1, EDGE_IX_RL = 2, EDGE_IX_RR = 3 };

struct RangeSensor {
  uint8_t trig;
  uint8_t echo;
  uint16_t history[US_FILTER_N];
  uint8_t count;
  uint8_t cursor;
  uint16_t cm;
  bool     valid;
  uint32_t lastValidMs;
  uint8_t misses;
};

struct EchoCapture {
  volatile uint32_t riseUs;
  volatile uint32_t fallUs;
  volatile uint16_t seq;
  volatile bool     done;
};

RangeSensor us[4] = {
  { US_FRONT_TRIG, US_FRONT_ECHO, {0}, 0, 0, 0, false, 0, 0 },
  { US_RIGHT_TRIG, US_RIGHT_ECHO, {0}, 0, 0, 0, false, 0, 0 },
  { US_REAR_TRIG, US_REAR_ECHO, {0}, 0, 0, 0, false, 0, 0 },
  { US_LEFT_TRIG, US_LEFT_ECHO, {0}, 0, 0, 0, false, 0, 0 },
};
EchoCapture cap[4];
volatile uint16_t pingSeq = 0;
uint32_t pingStartUs = 0;

const uint8_t edgePins[4] = { EDGE_FL, EDGE_FR, EDGE_RL, EDGE_RR };
bool     edgeSafeLevel[4] = { true, true, true, true };
uint32_t edgeDiffSinceMs[4] = { 0, 0, 0, 0 };
bool     edgeActive[4]    = { false, false, false, false };
uint8_t edgeFlutter[4]    = { 0, 0, 0, 0 };
bool     edgeLastRaw[4]   = { true, true, true, true };
uint32_t edgeFlutterMs[4] = { 0, 0, 0, 0 };

State    state          = ST_SAFE_STOP;
bool     armed          = false;
bool     diagOn         = false;
uint32_t lastDiagMs     = 0;
bool     selfTestPassed = false;
bool     baselineCaptured = false;
uint32_t stateSinceMs   = 0;
uint32_t searchPhaseMs = 0;
uint32_t searchCreepBlockedUntilMs = 0;
uint32_t lastTargetMs   = 0;
uint8_t searchDir       = 1;

enum SearchPhase : uint8_t { SEARCH_TURN, SEARCH_DRIVE };
SearchPhase searchPhase = SEARCH_TURN;

uint16_t frontPrevCm     = 0;
uint32_t frontPrevMs     = 0;
int16_t frontClosingCmps = 0;
int8_t   counterDir      = 1;
bool     counterUsed     = false;
uint32_t lastCounterMs   = 0;

enum FlankPhase : uint8_t { FL_TURN_OUT, FL_DRIVE, FL_TURN_IN };
FlankPhase flankPhase = FL_TURN_OUT;
int8_t     flankDir    = 1;
bool       flankSeen   = false;
uint32_t   flankSinceMs = 0;
uint32_t   lastPushSeenMs = 0;
uint32_t   rampLastMs = 0;
uint8_t pingIdx         = 0;
bool     pingInFlight   = false;
uint32_t pingDeadlineUs = 0;
uint32_t gapUntilUs     = 0;
uint32_t lastLoopMs     = 0;
uint8_t loopHits        = 0;
const char* stopReason = "not armed";

void IRAM_ATTR echoIsr(uint8_t i) {
  uint32_t t = micros();
  if (digitalRead(us[i].echo) == HIGH) {
    cap[i].riseUs = t;
    cap[i].seq    = pingSeq;
    cap[i].done   = false;
  } else if (cap[i].seq == pingSeq) {

    cap[i].fallUs = t;
    cap[i].done   = true;
  }
}
void IRAM_ATTR isrEcho0() { echoIsr(0); }
void IRAM_ATTR isrEcho1() { echoIsr(1); }
void IRAM_ATTR isrEcho2() { echoIsr(2); }
void IRAM_ATTR isrEcho3() { echoIsr(3); }

static uint16_t medianOf(const uint16_t* v, uint8_t n) {
  uint16_t tmp[US_FILTER_N];
  for (uint8_t i = 0; i < n; i++) tmp[i] = v[i];
  for (uint8_t i = 1; i < n; i++) {
    uint16_t key = tmp[i];
    int8_t j = (int8_t)i - 1;
    while (j >= 0 && tmp[j] > key) { tmp[j + 1] = tmp[j]; j--; }
    tmp[j + 1] = key;
  }
  return tmp[n / 2];
}

int dutyL = 0;
int dutyR = 0;

static void motorStop() {
  dutyL = 0;
  dutyR = 0;
  analogWrite(PIN_ENA, 0);
  analogWrite(PIN_ENB, 0);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);
}

static void setChannel(uint8_t en, uint8_t inA, uint8_t inB, int duty, bool inverted) {
  if (inverted) duty = -duty;
  if (duty > 255) duty = 255;
  if (duty < -255) duty = -255;
  if (duty > 0) {
    digitalWrite(inA, HIGH); digitalWrite(inB, LOW);
    analogWrite(en, (uint8_t)duty);
  } else if (duty < 0) {
    digitalWrite(inA, LOW); digitalWrite(inB, HIGH);
    analogWrite(en, (uint8_t)(-duty));
  } else {
    digitalWrite(inA, LOW); digitalWrite(inB, LOW);
    analogWrite(en, 0);
  }
}

static int rampToward(int current, int target, uint32_t dtMs) {
  if (dtMs > 50) dtMs = 50;
  int step = (int)((RAMP_DUTY_PER_SEC * dtMs) / 1000u);
  if (step < 1) step = 1;
  if (target > current) return (target - current > step) ? current + step : target;
  if (target < current) return (current - target > step) ? current - step : target;
  return current;
}

static void setMotors(int left, int right) {
  if (!armed || state == ST_SAFE_STOP) { motorStop(); return; }
  uint32_t nowMs = millis();
  uint32_t dtMs  = nowMs - rampLastMs;
  rampLastMs = nowMs;
  dutyL = rampToward(dutyL, left, dtMs);
  dutyR = rampToward(dutyR, right, dtMs);
  setChannel(PIN_ENA, PIN_IN1, PIN_IN2, dutyL, MOTOR_A_INVERTED);
  setChannel(PIN_ENB, PIN_IN3, PIN_IN4, dutyR, MOTOR_B_INVERTED);
}

static void transitionTo(State s, const char* why, bool cutMotors) {
  if (cutMotors) motorStop();
  state = s;
  stateSinceMs = millis();
  stopReason = why;
  if (s == ST_PUSH) lastPushSeenMs = 0;
}

static void safeStop(const char* why) {
  motorStop();
  armed = false;
  state = ST_SAFE_STOP;
  stopReason = why;
  stateSinceMs = millis();
    Serial.print(F("# SAFE STOP: "));
    Serial.println(why);
}

static bool fresh(uint8_t i) {
  return us[i].valid && (millis() - us[i].lastValidMs) <= US_STALE_MS;
}

static void markUnusable(uint8_t i) {
  RangeSensor& s = us[i];
  if (s.misses < 255) s.misses++;
  if (s.misses >= US_MISS_LIMIT) s.valid = false;
}

static void recordEcho(uint8_t i, uint32_t durUs) {
  RangeSensor& s = us[i];
  uint32_t cmCalc = durUs / 58u;
  s.history[s.cursor] = (uint16_t)cmCalc;
  s.cursor = (uint8_t)((s.cursor + 1) % US_FILTER_N);
  if (s.count < US_FILTER_N) s.count++;
  s.cm = medianOf(s.history, s.count);
  s.valid = true;
  s.lastValidMs = millis();
  s.misses = 0;
}

static void serviceRanging() {
  uint32_t nowUs = micros();
  if (!pingInFlight) {
    if ((int32_t)(nowUs - gapUntilUs) < 0) return;
    RangeSensor& s = us[pingIdx];
    pingSeq = (uint16_t)(pingSeq + 1);
    cap[pingIdx].done = false;
    cap[pingIdx].seq = pingSeq;
    digitalWrite(s.trig, LOW);
    delayMicroseconds(2);
    digitalWrite(s.trig, HIGH);
    delayMicroseconds(12);
    digitalWrite(s.trig, LOW);
    pingStartUs = nowUs;
    pingDeadlineUs = nowUs + US_TIMEOUT_US;
    pingInFlight = true;
    return;
  }

    if (cap[pingIdx].done && cap[pingIdx].seq == pingSeq) {
      uint32_t rise = cap[pingIdx].riseUs;
      uint32_t fall = cap[pingIdx].fallUs;
      uint32_t dur = fall - rise;
      bool usable = (dur >= US_MIN_DUR_US) && (dur <= US_MAX_DUR_US) &&
                    ((uint32_t)(rise - pingStartUs) < US_TIMEOUT_US + 1000u);
      if (usable) recordEcho(pingIdx, dur);
      else        markUnusable(pingIdx);
      pingInFlight = false;
      gapUntilUs = micros() + INTER_PING_US;
      pingIdx = (uint8_t)((pingIdx + 1) % 4);
    } else if ((int32_t)(nowUs - pingDeadlineUs) >= 0) {

      markUnusable(pingIdx);
      pingInFlight = false;
      gapUntilUs = micros() + INTER_PING_US;
      pingIdx = (uint8_t)((pingIdx + 1) % 4);
    }
}

static uint8_t readEdges() {
  uint32_t now = millis();
  uint8_t mask = 0;
  for (uint8_t i = 0; i < 4; i++) {
    bool raw = digitalRead(edgePins[i]);

     if (raw != edgeLastRaw[i]) {
       edgeLastRaw[i] = raw;
       if (edgeFlutter[i] < 255) edgeFlutter[i]++;
       edgeFlutterMs[i] = now;
     }
     if (now - edgeFlutterMs[i] > EDGE_FLUTTER_MS) edgeFlutter[i] = 0;

     if (raw != edgeSafeLevel[i]) {
       if (edgeDiffSinceMs[i] == 0) edgeDiffSinceMs[i] = now | 1u;
       edgeActive[i] = (now - edgeDiffSinceMs[i]) >= EDGE_CONFIRM_MS;
     } else {
       edgeDiffSinceMs[i] = 0;
       edgeActive[i] = false;
     }
     if (edgeFlutter[i] >= EDGE_FLUTTER_MAX) edgeActive[i] = true;
     if (edgeActive[i]) mask |= (uint8_t)(1u << i);
    }
    return mask;
}

static void captureEdgeBaseline() {
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t high = 0;
    for (uint8_t k = 0; k < 20; k++) {
      if (digitalRead(edgePins[i])) high++;
      delay(2);
    }
    edgeSafeLevel[i] = (high >= 10);
    edgeLastRaw[i] = edgeSafeLevel[i];
    edgeDiffSinceMs[i] = 0;
    edgeFlutter[i] = 0;
    edgeActive[i] = false;
  }
  baselineCaptured = true;
  Serial.println(F("# edge baseline captured (robot must be on the ring surface)"));
}

static bool selfTestRange() {
  Serial.println(F("# range self-test: hold a flat target 20-30 cm from each sensor"));
  bool allOk = true;
  for (uint8_t i = 0; i < 4; i++) {
    uint8_t ok = 0;
    for (uint8_t k = 0; k < 5; k++) {
      cap[i].done = false;
      digitalWrite(us[i].trig, LOW); delayMicroseconds(2);
      digitalWrite(us[i].trig, HIGH); delayMicroseconds(12);
      digitalWrite(us[i].trig, LOW);
      uint32_t deadline = micros() + US_TIMEOUT_US;
      while (!cap[i].done && (int32_t)(micros() - deadline) < 0) {  }
      if (cap[i].done) {
        uint32_t dur = cap[i].fallUs - cap[i].riseUs;
        uint32_t cmCalc = dur / 58u;
        if (cmCalc >= US_MIN_CM && cmCalc <= US_MAX_CM) { ok++; recordEcho(i, dur); }
      }
      delay(60);
    }
    Serial.print(F("# sensor ")); Serial.print(i);
    Serial.print(F(" valid ")); Serial.print(ok); Serial.println(F("/5"));
    if (ok == 0) allOk = false;
  }
  return allOk;
}

static void printDiag() {
  Serial.print(F("# DIAG "));
  Serial.print((int)state); Serial.print(F(" armed=")); Serial.print(armed ? 1 : 0);
  Serial.print(F(" edge="));
  for (uint8_t i = 0; i < 4; i++) { Serial.print(edgeActive[i] ? 1 : 0); }
  Serial.print(F(" cm="));
  for (uint8_t i = 0; i < 4; i++) { Serial.print(fresh(i) ? us[i].cm : 0); Serial.print(' '); }
  Serial.println();
}

static int8_t nearestSide(uint16_t* outCm) {
    int8_t best = -1;
    uint16_t bestCm = 0xFFFF;
    uint32_t bestMs = 0;
    for (uint8_t i = 0; i < 4; i++) {
      if (!fresh(i)) continue;
      if (best < 0 || us[i].cm < bestCm) {
        best = (int8_t)i; bestCm = us[i].cm; bestMs = us[i].lastValidMs;
      } else if (us[i].cm <= (uint16_t)(bestCm + US_TIE_CM) && us[i].lastValidMs > bestMs) {
        best = (int8_t)i; bestCm = us[i].cm; bestMs = us[i].lastValidMs;
      }
    }
    if (best >= 0 && outCm) *outCm = bestCm;
    return best;
}

int escapeL = 0, escapeR = 0;
int8_t escapeDir    = 1;
uint32_t lastEdgeSeenMs     = 0;
uint32_t lastEscapeEndMs    = 0;
uint32_t escapeEpisodeMs    = 0;
uint8_t escapeStreak        = 0;

static void startEscape(uint8_t mask, const char* why) {
  bool fl = (mask & 0x01) != 0;
  bool fr = (mask & 0x02) != 0;

    if (millis() - lastEscapeEndMs > 1000) { escapeStreak = 0; escapeEpisodeMs = millis(); }
    escapeStreak++;

    escapeL = -DUTY_ESCAPE;
    escapeR = -DUTY_ESCAPE;
    if (fl && !fr)      escapeL = -(DUTY_ESCAPE / 2);
    else if (fr && !fl) escapeR = -(DUTY_ESCAPE / 2);
    if (fl && !fr)      escapeDir = 1;
    else if (fr && !fl) escapeDir = -1;
    else                escapeDir = searchDir ? 1 : -1;

    if (escapeStreak >= 2) {
      escapeDir = -escapeDir;
      int swap = escapeL; escapeL = escapeR; escapeR = swap;
    }
    transitionTo(ST_ESCAPE, why, true);
}

static void startFlank() {
  bool rightFree = fresh(SIDE_RIGHT) && us[SIDE_RIGHT].cm > FLANK_PASS_CM;
  bool leftFree = fresh(SIDE_LEFT) && us[SIDE_LEFT].cm > FLANK_PASS_CM;
  if (rightFree && !leftFree)       flankDir = 1;
  else if (leftFree && !rightFree) flankDir = -1;
  else                              flankDir = searchDir ? 1 : -1;
  flankPhase   = FL_TURN_OUT;
  flankSeen    = false;
  flankSinceMs = millis();
  transitionTo(ST_FLANK, "flank", false);
}

static void startCounter() {
  bool rightFree = fresh(SIDE_RIGHT) && us[SIDE_RIGHT].cm > US_SIDE_PUSH_CM;
  bool leftFree = fresh(SIDE_LEFT) && us[SIDE_LEFT].cm > US_SIDE_PUSH_CM;
  if (rightFree && !leftFree)       counterDir = 1;
  else if (leftFree && !rightFree) counterDir = -1;
  else                              counterDir = searchDir ? 1 : -1;
  lastCounterMs = millis();
  counterUsed   = true;
  transitionTo(ST_COUNTER, "counter", false);
}

static void turnInPlace(int dir, uint8_t duty) {
    if (dir > 0) setMotors(duty, -duty);
    else         setMotors(-duty, duty);
}

void setup() {

  pinMode(PIN_ENA, OUTPUT); pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN1, OUTPUT); pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT); pinMode(PIN_IN4, OUTPUT);
  digitalWrite(PIN_IN1, LOW); digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW); digitalWrite(PIN_IN4, LOW);
  analogWrite(PIN_ENA, 0); analogWrite(PIN_ENB, 0);
  motorStop();

    Serial.begin(115200);

    for (uint8_t i = 0; i < 4; i++) {
      pinMode(us[i].trig, OUTPUT);
      digitalWrite(us[i].trig, LOW);
      pinMode(us[i].echo, INPUT);
      cap[i].done = false;
      pinMode(edgePins[i], INPUT_PULLUP);
    }
    attachInterrupt(digitalPinToInterrupt(us[0].echo), isrEcho0, CHANGE);
    attachInterrupt(digitalPinToInterrupt(us[1].echo), isrEcho1, CHANGE);
    attachInterrupt(digitalPinToInterrupt(us[2].echo), isrEcho2, CHANGE);
    attachInterrupt(digitalPinToInterrupt(us[3].echo), isrEcho3, CHANGE);

    delay(50);
    Serial.println(F("sumo robot: motors disabled at start"));
    Serial.println(F("order: C = edge baseline, T = range self-test, D = diagnostics, A = arm, S = stop, P = print"));
    Serial.println(F("csv: millis,state,edgeFL,edgeFR,edgeRL,edgeRR,cmFront,cmRight,cmRear,cmLeft"));
    lastLoopMs = millis();
}

void loop() {
  uint32_t now = millis();

    if (armed && (now - lastLoopMs) > LOOP_MAX_MS) {
      if (loopHits < 255) loopHits++;
      if (loopHits >= LOOP_MAX_HITS) safeStop("loop overrun");
    } else {
      loopHits = 0;
    }
    lastLoopMs = now;

    while (Serial.available()) {
      char c = (char)Serial.read();
      if (c == 'C' || c == 'c') {
        if (armed) { Serial.println(F("# refused: disarm first (S)")); }
        else { captureEdgeBaseline(); lastLoopMs = millis(); loopHits = 0; }
      } else if (c == 'T' || c == 't') {
        if (armed) { Serial.println(F("# refused: disarm first (S)")); }
        else {
          selfTestPassed = selfTestRange();
          Serial.println(selfTestPassed ? F("# self-test PASS") : F("# self-test FAIL"));
          lastLoopMs = millis(); loopHits = 0;
        }
      } else if (c == 'A' || c == 'a') {
        if (armed)                  Serial.println(F("# already armed (S to disarm)"));
        else if (!selfTestPassed)   Serial.println(F("# arm refused: run the range self-test first (T)"));
        else if (!baselineCaptured) Serial.println(F("# arm refused: capture the edge baseline first (C)"));
        else {
          for (uint8_t i = 0; i < 4; i++) edgeFlutter[i] = 0;
          dutyL = 0; dutyR = 0;
          armed = true;
          searchPhase = SEARCH_TURN; searchPhaseMs = millis();
          frontPrevMs = 0; lastCounterMs = 0; counterUsed = false;
          rampLastMs = millis(); lastPushSeenMs = 0;
          lastTargetMs = millis();
          transitionTo(ST_SEARCH, "armed", true);
          Serial.println(F("# ARMED"));
        }
      } else if (c == 'D' || c == 'd') {
        diagOn = !diagOn;
        Serial.println(diagOn ? F("# diagnostics on") : F("# diagnostics off"));
      } else if (c == 'S' || c == 's') {
        safeStop("operator stop");
      } else if (c == 'P' || c == 'p') {
        Serial.print(F("# state=")); Serial.print((int)state);
        Serial.print(F(" armed=")); Serial.print(armed);
        Serial.print(F(" why=")); Serial.print(stopReason);
        Serial.print(F(" edge="));
        for (uint8_t i = 0; i < 4; i++) { Serial.print(edgeActive[i] ? 1 : 0); }
        Serial.print(F(" cm F/R/B/L="));
        for (uint8_t i = 0; i < 4; i++) { Serial.print(fresh(i) ? us[i].cm : 0); Serial.print(' '); }
        Serial.println();
      }
  }

  uint8_t edges = readEdges();
  bool frontEdge = edgeActive[EDGE_IX_FL] || edgeActive[EDGE_IX_FR];
  bool rearEdge = edgeActive[EDGE_IX_RL] || edgeActive[EDGE_IX_RR];
  bool anyEdge   = (edges != 0);
  if (anyEdge) lastEdgeSeenMs = millis();

  if (!armed) {
    motorStop();
    serviceRanging();
    if (diagOn && (millis() - lastDiagMs) >= 250) { lastDiagMs = millis(); printDiag(); }
    return;
  }
  if (state == ST_SAFE_STOP) { motorStop(); return; }

  if (state != ST_ESCAPE) {

    bool drivingForward = (state == ST_PUSH) || (state == ST_FLANK && flankPhase == FL_DRIVE);
    if (drivingForward ? frontEdge : anyEdge) {
      startEscape(edges, "edge");
      return;
    }
  }

  serviceRanging();

  if (fresh(SIDE_FRONT) && us[SIDE_FRONT].lastValidMs != frontPrevMs) {
    if (frontPrevMs != 0) {
      uint32_t dt = us[SIDE_FRONT].lastValidMs - frontPrevMs;
      if (dt >= 20 && dt <= 300) {
        int32_t dv  = (int32_t)frontPrevCm - (int32_t)us[SIDE_FRONT].cm;
        int32_t cps = (dv * 1000) / (int32_t)dt;
        if (cps > 30000)  cps = 30000;
        if (cps < -30000) cps = -30000;
        frontClosingCmps = (int16_t)cps;
      }
    }
    frontPrevCm = us[SIDE_FRONT].cm;
    frontPrevMs = us[SIDE_FRONT].lastValidMs;
  }

  uint16_t targetCm = 0;
  int8_t side = nearestSide(&targetCm);

  switch (state) {
    case ST_SEARCH: {
      if (side >= 0) { transitionTo(ST_TRACK, "target seen", false); break; }

      uint32_t inPhase = millis() - searchPhaseMs;
      if (searchPhase == SEARCH_TURN && inPhase > SEARCH_TURN_MS) {
        if (millis() < searchCreepBlockedUntilMs) {
          searchPhaseMs = millis();
        } else {
          searchPhase = SEARCH_DRIVE; searchPhaseMs = millis();
        }
      } else if (searchPhase == SEARCH_DRIVE && inPhase > SEARCH_DRIVE_MS) {
        searchPhase = SEARCH_TURN; searchPhaseMs = millis();
        searchDir = searchDir ? 0 : 1;
       }
       if (searchPhase == SEARCH_TURN) turnInPlace(searchDir ? 1 : -1, DUTY_SEARCH);
       else                            setMotors(DUTY_SEARCH, DUTY_SEARCH);
       break;
     }
     case ST_TRACK: {
       if (side < 0) {

         if (millis() - lastTargetMs > TRACK_LOST_MS) { transitionTo(ST_SEARCH, "target lost", false); break; }
         turnInPlace(searchDir ? 1 : -1, DUTY_TRACK);
         break;
       }
       lastTargetMs = millis();
       if (side == SIDE_FRONT) {

         if ((!counterUsed || millis() - lastCounterMs > COUNTER_COOLDOWN_MS)
             && (millis() - frontPrevMs) < 200
             && frontClosingCmps >= COUNTER_CLOSING_CMPS
             && us[SIDE_FRONT].cm <= COUNTER_RANGE_CM) { startCounter(); break; }

         if (us[SIDE_FRONT].cm <= FLANK_MIN_CM) { transitionTo(ST_PUSH, "too close to flank", false); break; }

         if (us[SIDE_FRONT].cm <= FLANK_START_CM) { startFlank(); break; }

         setMotors(DUTY_TRACK, DUTY_TRACK);
         break;
       }
       int dir;
       if (side == SIDE_RIGHT)      dir = 1;
       else if (side == SIDE_LEFT) dir = -1;
       else                          dir = searchDir ? 1 : -1;
       searchDir = dir > 0 ? 1 : 0;
       if (side != SIDE_REAR && us[side].cm <= US_SIDE_PUSH_CM) {

         if (dir > 0) setMotors(DUTY_SIDE_PUSH, DUTY_SIDE_PUSH_IN);
         else         setMotors(DUTY_SIDE_PUSH_IN, DUTY_SIDE_PUSH);
       } else {
         turnInPlace(dir, DUTY_TRACK);
       }
       break;
     }
     case ST_COUNTER: {
       if (millis() - stateSinceMs < COUNTER_MS) {
         turnInPlace(counterDir, DUTY_COUNTER);
         break;
       }
       transitionTo(ST_TRACK, "counter done", false);
       break;
     }
     case ST_FLANK: {
       uint32_t inPhase = millis() - flankSinceMs;

       if (flankPhase == FL_TURN_OUT) {

         bool frontClear = fresh(SIDE_FRONT) && us[SIDE_FRONT].cm > FLANK_SIDE_CM;
         if (frontClear) { flankPhase = FL_DRIVE; flankSinceMs = millis(); break; }
         if (inPhase > FLANK_TURN_MS) {

           transitionTo(ST_PUSH, "flank blocked", false);
           break;
         }
         turnInPlace(flankDir, DUTY_TRACK);
         break;
       }

       if (flankPhase == FL_DRIVE) {

         uint8_t beside = (flankDir > 0) ? SIDE_LEFT : SIDE_RIGHT;
         bool    besideOk = fresh(beside) && us[beside].cm <= FLANK_SIDE_CM;
         if (besideOk) flankSeen = true;

         if (flankSeen && !besideOk) { flankPhase = FL_TURN_IN; flankSinceMs = millis(); break; }
         if (inPhase > FLANK_DRIVE_MS) { transitionTo(ST_SEARCH, "flank timeout", false); break; }
         setMotors(DUTY_FLANK, DUTY_FLANK);
         break;
       }

       if (fresh(SIDE_FRONT) && us[SIDE_FRONT].cm <= US_PUSH_EXIT_CM) {
           transitionTo(ST_PUSH, "flank done", false);
           break;
         }
         if (inPhase > FLANK_TURN_MS) { transitionTo(ST_SEARCH, "flank lost", false); break; }
         turnInPlace(-flankDir, DUTY_TRACK);
         break;
        }
        case ST_PUSH: {

          bool frontNow = fresh(SIDE_FRONT) && (us[SIDE_FRONT].cm <= US_PUSH_EXIT_CM);
          if (frontNow) lastPushSeenMs = millis();
          bool pushOk = frontNow || (lastPushSeenMs != 0 && (millis() - lastPushSeenMs) < PUSH_HOLD_MS);
          if (pushOk) {
            lastTargetMs = millis();
            setMotors(DUTY_MAX, DUTY_MAX);
          } else {
            transitionTo(ST_TRACK, "push exit", false);
          }
          break;
        }
        case ST_ESCAPE: {
          uint32_t inPhase = millis() - stateSinceMs;

         bool cleared = (millis() - lastEdgeSeenMs) >= ESCAPE_CLEAR_MS;
         if (inPhase >= ESCAPE_MIN_MS && (cleared || inPhase >= ESCAPE_PHASE_MS)) {

           searchPhase = SEARCH_TURN; searchPhaseMs = millis();
           searchDir = searchDir ? 0 : 1;
           searchCreepBlockedUntilMs = millis() + SEARCH_ESCAPE_SWEEP_MS;

           if (cleared) { escapeStreak = 0; escapeEpisodeMs = millis(); }
           lastEscapeEndMs = millis();
           transitionTo(ST_SEARCH, "edge clear", false);
           break;
         }
         if (millis() - escapeEpisodeMs > ESCAPE_MAX_MS) {
           safeStop("could not leave the boundary");
           break;
         }
         uint8_t duty = (escapeStreak >= 2) ? DUTY_ESCAPE_HARD : DUTY_ESCAPE;

         if (rearEdge && !frontEdge) {

           setMotors(duty, duty);
         } else if (rearEdge && frontEdge) {

           bool rightOver = edgeActive[EDGE_IX_FR] && edgeActive[EDGE_IX_RR];
           bool leftOver  = edgeActive[EDGE_IX_FL] && edgeActive[EDGE_IX_RL];
           if (rightOver && !leftOver)       setMotors(-duty, duty);
           else if (leftOver && !rightOver)  setMotors(duty, -duty);
           else if (escapeDir > 0)           setMotors(-duty, -(duty / 3));
           else                              setMotors(-(duty / 3), -duty);
         } else {

           setMotors(escapeL, escapeR);
         }
         break;
        }
        default: motorStop(); break;
    }

    static uint32_t lastLogMs = 0;
    if (millis() - lastLogMs >= 100) {
      lastLogMs = millis();
      Serial.print(millis()); Serial.print(',');
      Serial.print((int)state); Serial.print(',');
      for (uint8_t i = 0; i < 4; i++) { Serial.print(edgeActive[i] ? 1 : 0); Serial.print(','); }
      for (uint8_t i = 0; i < 4; i++) { Serial.print(fresh(i) ? us[i].cm : 0); if (i < 3) Serial.print(','); }
      Serial.println();
    }
}
