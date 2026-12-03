#include <Arduino.h>
#include <Servo.h>   // arduino-libraries/Servo (lib_deps in platformio.ini)

/*
  Dragon Robot — Arduino Uno, timed auto run of the MEC2105 course
  -----------------------------------------------------------------
  No remote. Wheels + wings only (no egg, no bubbles).
  Course (Parcours_MEC2105_H2026, 1829 x 1219 mm):
    start square facing the arrow -> forward to top-right circle,
    spin LEFT 90 -> forward to top-left circle,
    spin LEFT 90 -> forward to bottom-left circle (finish) -> flap wings.

  WIRING (Uno)
    DRV 1 (left wheels):  AIN1 -> 5,  AIN2 -> 6   (AIN1<->BIN1, AIN2<->BIN2 bridged)
    DRV 2 (right wheels): AIN1 -> 3,  AIN2 -> 11  (same bridges)
    Both DRV STBY -> Uno 5V, VM -> motor supply, GND -> common GND
    Left wing servo signal -> 9, right wing servo signal -> 10
    Servo power from the 5 V converter (never from the Uno 5V pin)
    START button: pin 2 to GND (press = start, press again = stop)
    ALL grounds common.

  START: press the button on pin 2, or send 'c' in the Serial Monitor (115200).
         If AUTO_START is true, the run also starts AUTO_START_DELAY_MS after reset.
  STOP:  press the button again, or send 'x'.

  CALIBRATE (no wheel sensors, the run is purely timed):
    'k' = drive straight TEST_MM. Measure the distance d, then set
          SPEED_MMS = SPEED_MMS * d / TEST_MM.
    'q' = one left spin of TURN90_MS. Adjust until it turns exactly 90 deg.
    Recalibrate with a charged battery: speed drops as the battery drains.
*/

// ======================= SETTINGS =============================
float         SPEED_MMS     = 300;   // straight speed, mm/s (MEASURE IT)
unsigned long TURN90_MS     = 600;   // spin time for 90 deg (MEASURE IT)
int           LEG1_MM       = 644;   // start square centre -> top-right circle centre
int           LEG2_MM       = 1289;  // top-right -> top-left circle centre
int           LEG3_MM       = 644;   // top-left -> bottom-left circle centre (finish)
unsigned long PAUSE_MS      = 500;   // full stop between moves
bool          FLAP_EACH_STOP = false; // true = flap at every circle
int           TEST_MM       = 1000;  // 'k' calibration distance

bool          AUTO_START          = false; // true = start by itself after reset
unsigned long AUTO_START_DELAY_MS = 5000;

int   MOTOR_MAX_DUTY = 165;   // 255 x 6 V / motor supply voltage (9.3 V -> 165)
int   DRIVE_DUTY     = 255;   // 0..255 before the cap
unsigned long RAMP_MS = 300;  // 0 -> full speed time
float TRIM_LEFT  = 1.00, TRIM_RIGHT = 1.00;
bool  INVERT_LEFT = false, INVERT_RIGHT = false;

// Wings: same angles as the ESP32 code (servos mirrored)
int   WING_L_REST = 120, WING_L_FLAP = 8;
int   WING_R_REST = 60,  WING_R_FLAP = 180;
int   WING_CYCLES = 3;
float WING_SPEED_DPS = 110;
unsigned long WING_PAUSE_MS = 100;

// ========================= PINS ===============================
const uint8_t PIN_L_IN1 = 5,  PIN_L_IN2 = 6;
const uint8_t PIN_R_IN1 = 3,  PIN_R_IN2 = 11;
const uint8_t PIN_WING_L = 9, PIN_WING_R = 10;
const uint8_t PIN_START  = 2;

// ========================= MOTORS =============================
float curL = 0, curR = 0;   // ramped -255..255
int   tgtL = 0, tgtR = 0;

void setMotor(uint8_t in1, uint8_t in2, int v, bool inv, float trim) {
  if (inv) v = -v;
  v = (int)(v * trim);
  int cap = constrain(MOTOR_MAX_DUTY, 0, 255);
  v = constrain(v, -cap, cap);
  if (v == 0) { analogWrite(in1, 0); analogWrite(in2, 0); return; }   // coast
  int d = abs(v);
  // slow decay: one input HIGH, PWM on the other
  if (v > 0) { analogWrite(in1, 255); analogWrite(in2, 255 - d); }
  else       { analogWrite(in1, 255 - d); analogWrite(in2, 255); }
}

void updateMotors(float dt) {
  float step = (RAMP_MS == 0) ? 1000 : 255.0f * dt * 1000.0f / RAMP_MS;
  curL += constrain(tgtL - curL, -step, step);
  curR += constrain(tgtR - curR, -step, step);
  setMotor(PIN_L_IN1, PIN_L_IN2, (int)curL, INVERT_LEFT,  TRIM_LEFT);
  setMotor(PIN_R_IN1, PIN_R_IN2, (int)curR, INVERT_RIGHT, TRIM_RIGHT);
}

// ========================= WINGS ==============================
Servo wingL, wingR;
float wLcur, wRcur, wLtgt, wRtgt;
int   wingCycle = 0;
enum { W_IDLE, W_OUT, W_PAUSE_OUT, W_BACK, W_PAUSE_REST } wingState = W_IDLE;
unsigned long wingTimer = 0;

float moveTo(float cur, float tgt, float stepDeg) {
  if (fabs(tgt - cur) <= stepDeg) return tgt;
  return cur + (tgt > cur ? stepDeg : -stepDeg);
}

void wingsStart() {
  if (wingState != W_IDLE) return;
  wingCycle = 0; wLtgt = WING_L_FLAP; wRtgt = WING_R_FLAP; wingState = W_OUT;
}

void updateWings(unsigned long now, float dt) {
  float s = WING_SPEED_DPS * dt;
  wLcur = moveTo(wLcur, wLtgt, s);
  wRcur = moveTo(wRcur, wRtgt, s);
  wingL.write((int)wLcur);
  wingR.write((int)wRcur);
  bool there = (wLcur == wLtgt && wRcur == wRtgt);
  switch (wingState) {
    case W_OUT:   if (there) { wingState = W_PAUSE_OUT; wingTimer = now; } break;
    case W_PAUSE_OUT:
      if (now - wingTimer >= WING_PAUSE_MS) { wLtgt = WING_L_REST; wRtgt = WING_R_REST; wingState = W_BACK; }
      break;
    case W_BACK:  if (there) { wingState = W_PAUSE_REST; wingTimer = now; } break;
    case W_PAUSE_REST:
      if (now - wingTimer >= WING_PAUSE_MS) {
        if (++wingCycle >= WING_CYCLES) wingState = W_IDLE;
        else { wLtgt = WING_L_FLAP; wRtgt = WING_R_FLAP; wingState = W_OUT; }
      }
      break;
    default: break;
  }
}

// ========================= COURSE =============================
enum StepType { ST_FWD, ST_LEFT, ST_PAUSE, ST_WINGS };
struct Step { StepType type; unsigned long ms; };
Step steps[16];
int  nSteps = 0, idx = -1;
unsigned long stepStart = 0;
bool wingsKicked = false;

unsigned long mmToMs(int mm) {
  float v = SPEED_MMS > 10 ? SPEED_MMS : 10;
  return (unsigned long)(1000.0f * mm / v) + RAMP_MS / 2;   // ramp loses ~RAMP/2
}
void add(StepType t, unsigned long ms) { if (nSteps < 16) steps[nSteps++] = {t, ms}; }

void courseStart(char which) {
  nSteps = 0;
  if (which == 'k')      add(ST_FWD, mmToMs(TEST_MM));
  else if (which == 'q') add(ST_LEFT, TURN90_MS);
  else {
    add(ST_FWD, mmToMs(LEG1_MM));  add(ST_PAUSE, PAUSE_MS);
    if (FLAP_EACH_STOP) add(ST_WINGS, 0);
    add(ST_LEFT, TURN90_MS);       add(ST_PAUSE, PAUSE_MS);
    add(ST_FWD, mmToMs(LEG2_MM));  add(ST_PAUSE, PAUSE_MS);
    if (FLAP_EACH_STOP) add(ST_WINGS, 0);
    add(ST_LEFT, TURN90_MS);       add(ST_PAUSE, PAUSE_MS);
    add(ST_FWD, mmToMs(LEG3_MM));  add(ST_PAUSE, PAUSE_MS);
    add(ST_WINGS, 0);
  }
  idx = 0; stepStart = millis(); wingsKicked = false;
  Serial.print(F("[course] start ")); Serial.println(which);
}

void courseStop(const __FlashStringHelper* why) {
  idx = -1; tgtL = tgtR = 0;
  Serial.print(F("[course] stopped: ")); Serial.println(why);
}

void updateCourse(unsigned long now) {
  if (idx < 0) { tgtL = tgtR = 0; return; }
  Step &s = steps[idx];
  unsigned long t = now - stepStart;
  bool done = false;
  int sp = DRIVE_DUTY;
  switch (s.type) {
    case ST_FWD:   tgtL = sp;  tgtR = sp; done = t >= s.ms; break;
    case ST_LEFT:  tgtL = -sp; tgtR = sp; done = t >= s.ms; break;   // spin in place
    case ST_PAUSE: tgtL = tgtR = 0;       done = t >= s.ms; break;
    case ST_WINGS:
      tgtL = tgtR = 0;
      if (!wingsKicked) { wingsStart(); wingsKicked = true; }
      done = (wingState == W_IDLE && t > 50);
      break;
  }
  if (done) {
    idx++; stepStart = now; wingsKicked = false;
    if (idx >= nSteps) { idx = -1; tgtL = tgtR = 0; Serial.println(F("[course] finished")); }
  }
}

// ======================== BUTTON ==============================
bool btnStable = false, btnLastRaw = false;
unsigned long btnChange = 0;

bool startPressed(unsigned long now) {    // true once per press (debounced)
  bool raw = digitalRead(PIN_START) == LOW;
  if (raw != btnLastRaw) { btnLastRaw = raw; btnChange = now; }
  if (raw != btnStable && now - btnChange >= 30) { btnStable = raw; return raw; }
  return false;
}

// ========================= MAIN ===============================
unsigned long lastTick = 0;
bool autoDone = false;

void setup() {
  pinMode(PIN_L_IN1, OUTPUT); pinMode(PIN_L_IN2, OUTPUT);
  pinMode(PIN_R_IN1, OUTPUT); pinMode(PIN_R_IN2, OUTPUT);
  setMotor(PIN_L_IN1, PIN_L_IN2, 0, false, 1); setMotor(PIN_R_IN1, PIN_R_IN2, 0, false, 1);
  pinMode(PIN_START, INPUT_PULLUP);
  Serial.begin(115200);
  wLcur = wLtgt = WING_L_REST; wRcur = wRtgt = WING_R_REST;
  wingL.attach(PIN_WING_L); wingR.attach(PIN_WING_R);
  wingL.write(WING_L_REST); wingR.write(WING_R_REST);
  Serial.println(F("Dragon Uno course. c = run, x = stop, k = straight test, q = 90 deg spin, w = wings"));
  lastTick = millis();
}

void loop() {
  unsigned long now = millis();
  if (now - lastTick < 5) return;
  float dt = (now - lastTick) / 1000.0f;
  lastTick = now;

  while (Serial.available()) {
    char c = tolower(Serial.read());
    if (c == 'c' || c == 'k' || c == 'q') courseStart(c);
    else if (c == 'x') courseStop(F("serial x"));
    else if (c == 'w') wingsStart();
  }
  if (startPressed(now)) {
    if (idx >= 0) courseStop(F("button")); else courseStart('c');
  }
  if (AUTO_START && !autoDone && now >= AUTO_START_DELAY_MS) { autoDone = true; courseStart('c'); }

  updateCourse(now);
  updateMotors(dt);
  updateWings(now, dt);
}
