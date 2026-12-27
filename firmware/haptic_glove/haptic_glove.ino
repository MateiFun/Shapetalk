/*
  haptic_glove.ino
  One glove: 5 string spools with potentiometers, 5 SG90 servos that tension a
  one-way capstan brake through elastic, 5 coin vibration motors.

  Board:  30-pin ESP32-WROOM-32 dev board, Arduino-ESP32 core 3.x
  Tools > Board: "ESP32 Dev Module".  No extra libraries.

  How the brake is used
    Each spool drum carries a cord wrapped around it. One end is fixed, the
    other is pulled by the servo through elastic. Curling a finger drags the
    cord tighter, so a small servo pull gives a large holding force. Opening
    the hand drags the cord looser, so the brake is meant to let go.
    The firmware sets how hard a finger is held back. It cannot push a finger.

  Quick start (Serial Monitor, 115200 baud, newline line ending)
    cal              open and closed range of every finger (follow the buzzes)
    jog index 30     raise a servo a degree at a time until its elastic just goes
                     taut, then type  touch  to save it. Do this for each finger
    rewind           how hard each brake may pull and still let go
    weigh index 520  how strong a brake is, with a full half litre bottle on the line
    demo             virtual ball, no PC software needed
    stop             release everything
    help             all commands
    fingers index    if only some fingers are built, say which. "fingers *" is all
    click early      fire the contact click just ahead of contact. "click normal" undoes it
  The BOOT button on the board (reachable only with the box open) does nothing
  that a command cannot: tap is demo or stop, holding it two seconds is cal.

  From your own software (glove.py does this for you)
    PC to glove, at least 4 times a second, 50 or more is better:
      set 0.50 4  0.50 4  0.50 1  -1 0  -1 0
      For thumb, index, middle, ring, pinky: where the finger meets the object
      (0 = hand flat, 1 = fist, -1 = no object) and its stiffness in N per mm.
    Glove to PC, after "stream 50":
      s 12345 0.000 0.512 0.498 0.100 0.000 0.0 3.2 3.1 0.0 0.0 6 0
      time in ms, five curls 0 to 1, five estimated brake forces in N,
      fingers in contact as bits, fingers with a sensor fault as bits.

  For SteamVR through the OpenGloves driver: type "opengloves on" once.
*/

#include <Arduino.h>
#include <Preferences.h>
#include <esp_task_wdt.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
//  HARDWARE NUMBERS.  Everything that depends on the physical glove is here.
//  "FINAL" is a settled design number, "CAD" is from the saved 3D model.
//  "GUESS" means nobody has measured it yet.
// ============================================================================

#define RIGHT_HAND 1                       // 1 = right glove, 0 = left glove

// To tighten, the right glove's servo arms turn clockwise seen from above, the
// left glove's the other way. SG90 servos usually turn counterclockwise as the
// pulse gets longer, so the right glove runs them reversed. If this glove's
// servos turn out to go the other way, type "flip": it is saved in the glove.
const bool SERVO_REVERSED = RIGHT_HAND;

// ----- Pins, in the order thumb, index, middle, ring, pinky -----------------
const uint8_t PIN_POT[5]   = {36, 39, 34, 35, 32};   // ADC1 only, so radio can be added later
const uint8_t PIN_SERVO[5] = {33, 25, 26, 27, 13};
const uint8_t PIN_VIBE[5]  = {23, 22, 21, 19, 18};   // to ULN2003A inputs 1 to 5
const uint8_t PIN_BUTTON   = 0;                      // the BOOT button already on the board
const uint8_t PIN_LED      = 2;                      // the LED already on the board

// ----- Spool, drum and cord -------------------------------------------------
const float SPOOL_RADIUS_MM = 12.15f;      // FINAL  finger line winding radius
const float DRUM_RADIUS_MM  = 11.1f;       // FINAL  brake cord radius on the drum
const float WRAP_TURNS      = 1.5f;        // FINAL  brake cord wrap
const float FRICTION_NOM    = 0.25f;       // GUESS  cord on drum, used until "weigh" is run
const float FRICTION_MAX    = 0.35f;       // GUESS  worst case, used for the pull limit until "rewind" is run

// ----- Forces measured at the finger line -----------------------------------
const float RECOIL_N        = 1.2f;        // FINAL  pull of the rewind elastic, at the line
const float POT_DRAG_N      = 0.4f;        // GUESS  drag of the potentiometer
//  Check: a weight on the line should only just start to turn the spool at
//  (RECOIL_N + POT_DRAG_N) / 9.81, about 160 g.
const float FORCE_MAX_N     = 6.0f;        // choice: most the firmware will ask for

// ----- Servo and series elastic ---------------------------------------------
//  Angles: 0 = arm points at the fingertips, larger = tighter, on both hands.
const float SERVO_ARM_MM    = 8.0f;        // FINAL  horn hole radius
const float CORD_MM[5]      = {37.15f, 61.55f, 37.15f, 61.55f, 37.15f};  // CAD  servo axis to where the cord leaves the drum
const float ELASTIC_N_MM    = 0.10f;       // FINAL  stiffness of the series elastic
const float SERVO_SLACK_DEG = 20.0f;       // FINAL  cord loose
const float SERVO_TOUCH_DEG = 35.0f;       // FINAL  elastic just goes taut ("touch" saves the real one)
const float SERVO_MAX_DEG   = 110.0f;      // FINAL  limit of horn travel
const int   SERVO_US_0      = 500;         // GUESS  pulse at one end of the servo's travel
const int   SERVO_US_180    = 2400;        // GUESS  pulse 180 degrees on

// ----- Potentiometer --------------------------------------------------------
const float POT_SPAN_DEG    = 300.0f;      // end to end rotation
const float POT_RAIL_MV     = 3300.0f;     // voltage across the pot (lower if a series resistor is fitted)
const float POT_HIGH_MV     = 3050.0f;     // above this: broken ground wire, or a bad range
const float POT_LOW_MV      = 180.0f;      // below this: broken supply or signal wire, or the line is unhooked

// ----- Finger travel for a 7 inch (178 mm) hand, replaced by "cal" ----------
const float DEF_OPEN_MV     = 350.0f;      // FINAL  hand flat: 22 degrees off the spool's stop, which is 10 off the pot's end
const float DEF_TRAVEL_MM[5] = {23, 44, 44, 44, 44};  // FINAL estimate, flat to fist (thumb from CAD)
const float MIN_TRAVEL_MM   = 12.0f;       // smaller than this and "cal" is refused

// ----- Vibration motors: 3 V coin motors fed from 5 V through a ULN2003A ----
const float VIBE_SUPPLY_V   = 5.2f;        // highest the 5 V line is likely to be
const float VIBE_DRIVER_V   = 0.8f;        // lost in the ULN2003A at about 80 mA
const float VIBE_MOTOR_V    = 3.0f;        // motor rating
const int   CLICK_MS        = 45;          // contact click
//  "click early" fires the click just ahead of contact, to hide the motor's spin-up,
//  and starts it at full voltage (about 4.4 V) for a moment. Off until you turn it on.
const bool  CLICK_EARLY     = false;       // true = early click from power up
const float CLICK_LEAD_S    = 0.022f;      // how far ahead of contact
const uint32_t CLICK_KICK_MS = 20;         // time at full voltage

// ============================================================================
//  CONTROL AND SAFETY SETTINGS
// ============================================================================
const uint32_t TICK_US           = 5000;   // 200 Hz control loop
const uint32_t FRAME_US          = 20000;  // servo pulse period (50 Hz)
const float    BIG_MOVE_DEG      = 10.0f;  // a servo move this large draws a start-up current spike
const int      BIG_MOVES         = 2;      // so only this many may begin in any 20 ms
const float    SERVO_STEP_DEG    = 1.0f;   // smaller changes are ignored (stops buzzing)
const uint32_t SERVO_REST_MS     = 600;    // stop pulses once loose for this long

const float PRELOAD_MM    = 8.0f;          // take up cord slack this far before contact
const float LEAD_S        = 0.06f;         // look ahead while closing, hides servo lag
const float LEAD_FULL_MMS = 250.0f;        // full look-ahead at this speed, less when slower, so slow fingers are not stopped early
const float OPEN_MM       = 1.2f;          // string back-travel that counts as opening
const float CLOSE_MM      = 0.8f;          // forward travel that counts as closing again
const float REARM_MM      = 3.0f;          // back off this far before the next click
const float K_HARD        = 4.0f;          // N per mm that feels like a hard object
const float K_MIN         = 0.02f, K_MAX = 20.0f;
const float REWIND_SAFETY = 0.8f;          // keep brake pull this far under the rewind limit

const uint32_t HOST_TIMEOUT_MS   = 300;    // no byte from the PC: release
const uint32_t MANUAL_TIMEOUT_MS = 30000;  // no typed line after "obj" or "jog": release
const uint32_t DEMO_TIMEOUT_MS   = 300000; // demo stops by itself
const uint32_t HOLD_TIMEOUT_MS   = 60000;  // one finger held this long without moving: release
const uint32_t WATCHDOG_MS       = 1000;   // hung loop: reset, and booting releases the brakes

// ============================================================================
//  TYPES AND STATE
// ============================================================================
enum Mode : uint8_t { M_IDLE, M_HOST, M_MANUAL, M_DEMO, M_CAL, M_JOG, M_REWIND, M_WEIGH };
const char* const MODE_NAME[] = {"idle", "host", "manual", "demo", "cal", "jog", "rewind", "weigh"};
const char* const FINGER_NAME[] = {"thumb", "index", "middle", "ring", "pinky"};

struct Saved {                 // kept in flash
  uint32_t magic;
  uint32_t openGloves;         // 1 = talk to the OpenGloves driver from power up
  uint32_t flipped;            // 1 = servos turn the other way from SERVO_REVERSED
  uint32_t fitted;             // one bit per finger that is built
  float openMv[5], closedMv[5];
  float touchDeg[5];
  float gain[5];               // finger newtons per newton of servo pull
  float pullCap[5];            // most servo pull that still lets the spool rewind
};

struct Finger {
  // sensing
  float mv, x, v, peak, trough;
  bool  opening, inContact, fault;
  uint32_t faultMs, holdMs;
  // object: contact point in mm of string, stiffness in N per mm
  bool  hasObject, heldTooLong;
  float contactMm, stiffness;
  // brake
  float pullN;                 // servo side tension asked for
  float wantDeg, sentDeg;
  float recentDeg;             // moved in the last 20 ms
  uint32_t movedUs, looseSinceMs;
  bool  pulsing;
  // vibration
  float vibe;
  uint32_t vibeUntilMs, kickUntilMs;
};

const uint32_t SAVE_MAGIC = 0x47C10006;
Saved   cfg;
Finger  fin[5];
Preferences prefs;

Mode     mode = M_IDLE;
uint32_t modeMs = 0, lastByteMs = 0, lastLineMs = 0;
uint32_t nextTickUs = 0, nextStreamUs = 0, loopMaxUs = 0;
uint32_t streamUs = 0;                     // 0 = not streaming
uint32_t bigMoveUs[BIG_MOVES];             // when the last big moves began
float    openGlovesStiffness = K_HARD;
bool     clickEarly = CLICK_EARLY;
char     line[128];
uint8_t  lineLen = 0;
bool     lineOverflow = false;

int      jogFinger = 0;   float jogDeg = 0;
int      calPhase = 0;    uint32_t calMs = 0, calCount = 0; float calSum[5], calOpen[5];
int      rewPhase = 0;    uint32_t rewMs = 0; float rewPull = 0, rewX0[5]; bool rewDone[5];
int      weighFinger = 0, weighPhase = 0;  float weighN = 0, weighPull = 0, weighX0 = 0; uint32_t weighMs = 0;
int      demoBall = 0;    uint32_t demoOpenMs = 0; float demoSize = 0, demoK = 0; bool demoTouched = false;
bool     buttonWas = false, buttonLong = false; uint32_t buttonMs = 0;

// ============================================================================
//  SMALL HELPERS
// ============================================================================
static inline float clampf(float a, float lo, float hi) { return a < lo ? lo : (a > hi ? hi : a); }

static inline bool fitted(int i) { return cfg.fitted >> i & 1; }

static float wrapRad() { return WRAP_TURNS * 2.0f * (float)M_PI; }

// Finger force per newton of servo pull, for a given friction.
static float capstanGain(float mu) {
  return (expf(mu * wrapRad()) - 1.0f) * DRUM_RADIUS_MM / SPOOL_RADIUS_MM;
}

// Straight distance from the drum to the hole in the servo arm, at a servo angle.
static float cordMm(int i, float deg) {
  float L = CORD_MM[i], a = SERVO_ARM_MM;
  return sqrtf(L * L + a * a - 2.0f * L * a * cosf(deg * (float)M_PI / 180.0f));
}

// Servo angle that stretches the elastic to a given pull.
static float pullToDeg(int i, float pullN) {
  float L = CORD_MM[i], a = SERVO_ARM_MM;
  float d = cordMm(i, cfg.touchDeg[i]) + pullN / ELASTIC_N_MM;
  float c = (L * L + a * a - d * d) / (2.0f * L * a);
  return acosf(clampf(c, -1.0f, 1.0f)) * 180.0f / (float)M_PI;
}

// The most the servo can pull before it runs out of travel.
static float servoPullMax(int i) {
  return (cordMm(i, SERVO_MAX_DEG) - cordMm(i, cfg.touchDeg[i])) * ELASTIC_N_MM;
}

// Largest servo pull that still lets the elastic rewind the spool with the brake on.
// Above this the line would go slack when the hand opens, the pot would not
// move, and the firmware could not tell that the hand had opened.
// This is the estimate; the "rewind" command measures the real one.
static float pullCapGuess(int i) {
  float spare = RECOIL_N - POT_DRAG_N;
  if (spare < 0.0f) spare = 0.0f;
  float back = (1.0f - expf(-FRICTION_MAX * wrapRad())) * DRUM_RADIUS_MM / SPOOL_RADIUS_MM;
  return fminf(REWIND_SAFETY * spare / back, servoPullMax(i));
}

static float vibeCap() { return clampf(VIBE_MOTOR_V / (VIBE_SUPPLY_V - VIBE_DRIVER_V), 0.0f, 1.0f); }

static float mmPerMv() { return POT_SPAN_DEG / POT_RAIL_MV * (float)M_PI / 180.0f * SPOOL_RADIUS_MM; }

static float travelMm(int i) { return fabsf(cfg.closedMv[i] - cfg.openMv[i]) * mmPerMv(); }

static float curl(int i) {
  float t = travelMm(i);
  return t > 1.0f ? clampf(fin[i].x / t, 0.0f, 1.0f) : 0.0f;
}

// ============================================================================
//  SAVED SETTINGS
// ============================================================================
static void setDefaults(bool keepBuild) {                  // keepBuild: which fingers, which way the servos turn
  if (!keepBuild) { cfg.flipped = 0; cfg.fitted = 31; }
  cfg.magic = SAVE_MAGIC;
  cfg.openGloves = 0;
  for (int i = 0; i < 5; i++) {
    cfg.openMv[i]   = DEF_OPEN_MV;
    cfg.closedMv[i] = DEF_OPEN_MV + DEF_TRAVEL_MM[i] / mmPerMv();
    cfg.touchDeg[i] = SERVO_TOUCH_DEG;
    cfg.gain[i]     = capstanGain(FRICTION_NOM);
    cfg.pullCap[i]  = pullCapGuess(i);
  }
}

static bool settingsSane(const Saved& s) {
  if (s.magic != SAVE_MAGIC || s.fitted == 0 || s.fitted > 31 || s.flipped > 1) return false;
  for (int i = 0; i < 5; i++) {
    if (!(s.openMv[i] >= 0 && s.openMv[i] <= 3400)) return false;
    if (!(s.closedMv[i] >= 0 && s.closedMv[i] <= 3400)) return false;
    if (!(s.touchDeg[i] >= SERVO_SLACK_DEG && s.touchDeg[i] <= SERVO_MAX_DEG)) return false;
    if (!(s.gain[i] > 0.2f && s.gain[i] < 200.0f)) return false;
    if (!(s.pullCap[i] >= 0.0f && s.pullCap[i] <= 5.0f)) return false;
  }
  return true;
}

static void loadSettings() {
  Saved s;
  memset(&s, 0, sizeof s);
  prefs.begin("glove", true);
  size_t n = prefs.getBytes("cfg", &s, sizeof s);
  prefs.end();
  if (n == sizeof s && settingsSane(s)) cfg = s;
  else setDefaults(false);
}

static void saveSettings() {
  prefs.begin("glove", false);
  prefs.putBytes("cfg", &cfg, sizeof cfg);
  prefs.end();
}

// ============================================================================
//  OUTPUTS
// ============================================================================
static uint32_t servoDuty(float deg) {
  deg = clampf(deg, 0.0f, 180.0f);
  if (SERVO_REVERSED != (bool)cfg.flipped) deg = 180.0f - deg;
  float us = SERVO_US_0 + (SERVO_US_180 - SERVO_US_0) * deg / 180.0f;
  return (uint32_t)(us * 65536.0f / (float)FRAME_US + 0.5f);
}

static void moveServo(int i, uint32_t nowUs, uint32_t nowMs) {
  Finger& f = fin[i];
  if (nowUs - f.movedUs > FRAME_US) f.recentDeg = 0;
  f.recentDeg += fabsf(f.wantDeg - f.sentDeg);
  f.movedUs = nowUs;
  f.sentDeg = f.wantDeg;
  f.pulsing = true;
  f.looseSinceMs = nowMs;
  ledcWrite(PIN_SERVO[i], servoDuty(f.sentDeg));
}

// Small moves go out at once. Big ones wait their turn, releases first.
static void sendServos(uint32_t nowUs, uint32_t nowMs) {
  bool big[5];
  for (int i = 0; i < 5; i++) {
    Finger& f = fin[i];
    float d = fabsf(f.wantDeg - f.sentDeg);
    float recent = nowUs - f.movedUs > FRAME_US ? 0.0f : f.recentDeg;
    big[i] = d >= SERVO_STEP_DEG && (!f.pulsing || d + recent >= BIG_MOVE_DEG);
    if (d >= SERVO_STEP_DEG && !big[i]) moveServo(i, nowUs, nowMs);
  }
  for (int slot = 0; slot < BIG_MOVES; slot++) {
    if (nowUs - bigMoveUs[slot] <= FRAME_US) continue;     // this slot is still busy
    int best = -1;
    float bestScore = -1;
    for (int i = 0; i < 5; i++) {
      if (!big[i]) continue;
      float d = fin[i].wantDeg - fin[i].sentDeg;
      float score = fabsf(d) + (d < 0 ? 1000.0f : 0.0f);
      if (score > bestScore) { bestScore = score; best = i; }
    }
    if (best < 0) break;
    big[best] = false;
    bigMoveUs[slot] = nowUs;
    moveServo(best, nowUs, nowMs);
  }
  // A loose cord needs no holding, so let the servo rest quietly.
  for (int i = 0; i < 5; i++) {
    Finger& f = fin[i];
    if (mode == M_JOG && i == jogFinger) continue;         // hold still while an arm is being fitted
    if (f.pulsing && f.sentDeg < SERVO_SLACK_DEG + SERVO_STEP_DEG &&
        f.wantDeg <= SERVO_SLACK_DEG + 0.01f && nowMs - f.looseSinceMs > SERVO_REST_MS) {
      f.pulsing = false;
      ledcWrite(PIN_SERVO[i], 0);
    }
  }
}

static void vibrate(int i, float level, uint32_t ms) {
  fin[i].vibe = clampf(level, 0.0f, 1.0f);
  fin[i].vibeUntilMs = millis() + ms;
}

static void vibrateAll(float level, uint32_t ms) { for (int i = 0; i < 5; i++) if (fitted(i)) vibrate(i, level, ms); }

static void sendVibes(uint32_t nowMs) {
  for (int i = 0; i < 5; i++) {
    if (fin[i].vibe > 0 && (int32_t)(nowMs - fin[i].vibeUntilMs) >= 0) fin[i].vibe = 0;
    float top = (int32_t)(fin[i].kickUntilMs - nowMs) > 0 ? 1.0f : vibeCap();
    ledcWrite(PIN_VIBE[i], (uint32_t)(fin[i].vibe * top * 1023.0f));
  }
}

// ============================================================================
//  OBJECTS AND MODES
// ============================================================================
static void clearObject(int i) {
  fin[i].hasObject = false;
  fin[i].heldTooLong = false;
  fin[i].inContact = false;
}

static void releaseAll() {
  for (int i = 0; i < 5; i++) {
    clearObject(i);
    fin[i].pullN = 0;
    fin[i].wantDeg = SERVO_SLACK_DEG;
  }
}

static void setMode(Mode m) {
  releaseAll();
  mode = m;
  modeMs = millis();
}

// fraction: 0 = hand flat, 1 = fist
static void setObject(int i, float fraction, float nPerMm) {
  if (!fitted(i)) return;
  Finger& f = fin[i];
  f.contactMm = clampf(fraction, 0.0f, 1.0f) * travelMm(i);
  f.stiffness = clampf(nPerMm, K_MIN, K_MAX);
  if (!f.hasObject) {
    f.hasObject = true;
    f.heldTooLong = false;
    f.opening = false;
    f.inContact = false;
    f.peak = f.trough = f.x;
    f.holdMs = millis();
  }
}

// ============================================================================
//  SENSING
// ============================================================================
static void readFingers(uint32_t nowMs) {
  const float dt = TICK_US * 1e-6f;
  for (int i = 0; i < 5; i++) {
    Finger& f = fin[i];
    if (!fitted(i)) { f.mv = f.x = f.v = 0; f.fault = false; f.faultMs = nowMs; continue; }
    float sum = 0;
    for (int k = 0; k < 4; k++) sum += (float)analogReadMilliVolts(PIN_POT[i]);
    f.mv = sum / 4.0f;
    float dir = cfg.closedMv[i] >= cfg.openMv[i] ? 1.0f : -1.0f;
    float x = (f.mv - cfg.openMv[i]) * dir * mmPerMv();
    float before = f.x;
    f.x += 0.5f * (x - f.x);
    f.v += 0.3f * ((f.x - before) / dt - f.v);

    // A broken wire puts the reading at one end or far outside the calibrated range.
    // An unhooked line also reads near 0 V, because the spool is at its stop.
    float t = travelMm(i);
    bool bad = f.mv < POT_LOW_MV || f.mv > POT_HIGH_MV || x < -0.25f * t - 6.0f || x > 1.25f * t + 6.0f;
    if (!bad) { f.faultMs = nowMs; f.fault = false; }
    else if (nowMs - f.faultMs > 50) f.fault = true;

    // Opening or closing, with hysteresis so noise does not count.
    if (!f.opening) {
      if (f.x > f.peak) f.peak = f.x;
      if (f.x < f.peak - OPEN_MM) { f.opening = true; f.trough = f.x; }
    } else {
      if (f.x < f.trough) f.trough = f.x;
      if (f.x > f.trough + CLOSE_MM) { f.opening = false; f.peak = f.x; }
    }
  }
}

// ============================================================================
//  THE BRAKE LAW
//  force = stiffness * penetration, capped. servo pull = force / gain.
// ============================================================================
static void controlFinger(int i, uint32_t nowMs) {
  Finger& f = fin[i];
  if (!f.hasObject || f.fault) {
    f.pullN = 0;
    f.inContact = false;
    f.wantDeg = SERVO_SLACK_DEG;
    return;
  }

  // Contact click
  float seen = f.x + (clickEarly && !f.opening && f.v > 0 ? f.v * CLICK_LEAD_S : 0.0f);
  if (!f.inContact && seen >= f.contactMm) {
    f.inContact = true;
    vibrate(i, 1.0f, CLICK_MS);
    if (clickEarly) f.kickUntilMs = nowMs + CLICK_KICK_MS;
  } else if (f.inContact && seen < f.contactMm - REARM_MM) {
    f.inContact = false;
  }

  // Penetration, looking slightly ahead while the finger is closing
  float ahead = (!f.opening && f.v > 0) ? f.v * LEAD_S * fminf(1.0f, f.v / LEAD_FULL_MMS) : 0.0f;
  float deep = f.x + ahead - f.contactMm;
  float force = f.opening ? 0.0f : clampf(f.stiffness * deep, 0.0f, FORCE_MAX_N);

  // Never hold a still finger for ever
  if (force <= 0.0f || fabsf(f.v) > 15.0f) f.holdMs = nowMs;
  if (nowMs - f.holdMs > HOLD_TIMEOUT_MS) f.heldTooLong = true;
  if (f.heldTooLong) {
    if (f.x < f.contactMm - REARM_MM) f.heldTooLong = false;
    force = 0.0f;
  }

  float pull = force / cfg.gain[i];
  if (pull > cfg.pullCap[i]) pull = cfg.pullCap[i];
  f.pullN = pull;

  bool near = f.x + ahead > f.contactMm - PRELOAD_MM;
  float deg;
  if (f.heldTooLong || !near)  deg = SERVO_SLACK_DEG;
  else if (f.opening)          deg = cfg.touchDeg[i] - 5.0f;     // loose, but close by
  else                         deg = pullToDeg(i, pull);
  f.wantDeg = clampf(deg, SERVO_SLACK_DEG, SERVO_MAX_DEG);
}

// ============================================================================
//  CALIBRATION.  One long buzz: hand flat. Two buzzes: make a fist.
//  Three short buzzes: saved. One very long buzz: refused, old values kept.
// ============================================================================
static void startCal() {
  setMode(M_CAL);
  calPhase = 0;
  calMs = millis();
  vibrateAll(0.8f, 500);
  Serial.println("# cal: hold your hand flat and open");
}

static void runCal(uint32_t nowMs) {
  uint32_t t = nowMs - calMs;
  if (calPhase == 0 || calPhase == 2) {                    // time to get into position
    if (calPhase == 2 && t >= 350 && t < 360) vibrateAll(0.8f, 200);
    if (t >= 2500) {
      calPhase++;
      calMs = nowMs;
      calCount = 0;
      for (int i = 0; i < 5; i++) calSum[i] = 0;
    }
  } else if (calPhase == 1 || calPhase == 3) {             // average for one second
    for (int i = 0; i < 5; i++) calSum[i] += fin[i].mv;
    calCount++;
    if (t < 1000) return;
    if (calPhase == 1) {
      for (int i = 0; i < 5; i++) {
        calOpen[i] = calSum[i] / calCount;
        if (fitted(i) && calOpen[i] < POT_LOW_MV) {
          Serial.printf("# cal: refused, %s reads near 0 v. hook its line on, tie it with more line pulled out, or check its wires\n", FINGER_NAME[i]);
          calPhase = 5;
          calMs = nowMs;
          vibrateAll(0.8f, 1200);
          return;
        }
      }
      calPhase = 2;
      calMs = nowMs;
      vibrateAll(0.8f, 200);
      Serial.println("# cal: now make a fist and hold it");
    } else {
      bool ok = true;
      for (int i = 0; i < 5; i++) {
        if (!fitted(i)) continue;
        float mm = fabsf(calSum[i] / calCount - calOpen[i]) * mmPerMv();
        Serial.printf("# cal: %s moved %.1f mm%s\n", FINGER_NAME[i], mm, mm < MIN_TRAVEL_MM ? " (too little)" : "");
        if (mm < MIN_TRAVEL_MM) ok = false;
      }
      if (ok) {
        for (int i = 0; i < 5; i++) if (fitted(i)) { cfg.openMv[i] = calOpen[i]; cfg.closedMv[i] = calSum[i] / calCount; }
        saveSettings();
      }
      Serial.println(ok ? "# cal: saved" : "# cal: refused, old values kept");
      calPhase = ok ? 4 : 5;
      calMs = nowMs;
      if (!ok) vibrateAll(0.8f, 1200);
    }
  } else if (calPhase == 4) {                              // three short buzzes
    if (t >= 600) { setMode(M_IDLE); return; }
    if (t % 200 < 10) vibrateAll(0.8f, 80);
  } else {
    if (t >= 1300) setMode(M_IDLE);
  }
}

// ============================================================================
//  REWIND.  Finds how hard each brake may pull and still let the spool rewind.
//  Make a fist, the brakes go on hard, then open the hand: the strings hang
//  slack. The brakes ease off together until each spool winds itself back in.
//  80 % of that pull becomes the limit. Wear the glove, no tools needed.
// ============================================================================
static void startRewind() {
  setMode(M_REWIND);
  rewPhase = 0;
  rewMs = millis();
  vibrateAll(0.8f, 500);
  Serial.println("# rewind: make a fist and hold it");
}

static void runRewind(uint32_t nowMs) {
  uint32_t t = nowMs - rewMs;
  if (rewPhase == 0) {
    if (t < 2500) return;
    for (int i = 0; i < 5; i++) if (fitted(i) && (fin[i].fault || fin[i].x < MIN_TRAVEL_MM)) {
      Serial.printf("# rewind: refused, %s is not curled\n", FINGER_NAME[i]);
      setMode(M_IDLE);
      return;
    }
    rewPull = 99;
    for (int i = 0; i < 5; i++) {
      rewDone[i] = !fitted(i);
      if (fitted(i)) rewPull = fminf(rewPull, servoPullMax(i));
    }
  } else if (rewPhase == 1) {
    if (t < 1000) return;
    vibrateAll(0.8f, 200);
    Serial.println("# rewind: open your hand and keep it flat");
  } else if (rewPhase == 2) {
    if (t < 2500) return;
    for (int i = 0; i < 5; i++) rewX0[i] = fin[i].x;
  } else {
    int left = 0;
    for (int i = 0; i < 5; i++) {
      Finger& f = fin[i];
      if (!rewDone[i] && (f.x < rewX0[i] - 3.0f || rewX0[i] < 3.0f)) {
        rewDone[i] = true;
        cfg.pullCap[i] = REWIND_SAFETY * rewPull;
        f.wantDeg = SERVO_SLACK_DEG;
        Serial.printf("# rewind: %s lets go at %.2f n pull, limit %.2f n\n", FINGER_NAME[i], rewPull, cfg.pullCap[i]);
      }
      if (!rewDone[i]) left++;
    }
    if (left > 0 && t < 200) return;
    rewMs = nowMs;
    rewPull -= 0.06f;
    if (left > 0 && rewPull > 0.0f) {
      for (int i = 0; i < 5; i++) if (!rewDone[i]) fin[i].wantDeg = pullToDeg(i, rewPull);
      return;
    }
    for (int i = 0; i < 5; i++) if (!rewDone[i]) {
      cfg.pullCap[i] = 0.0f;
      Serial.printf("# rewind: %s never wound back. its rewind elastic is too weak, brake switched off\n", FINGER_NAME[i]);
    }
    saveSettings();
    Serial.println("# rewind: saved");
    setMode(M_IDLE);
    return;
  }
  for (int i = 0; i < 5; i++) if (fitted(i)) fin[i].wantDeg = clampf(pullToDeg(i, rewPull), SERVO_SLACK_DEG, SERVO_MAX_DEG);
  rewPhase++;
  rewMs = nowMs;
}

// ============================================================================
//  WEIGH.  Measures one brake with a known weight hung on its finger string,
//  just above a table. Full pull, then ease off until the spool slips. If it slips
//  at full pull, use less weight. A full half litre bottle is about 520 g. This cancels the unknown friction.
// ============================================================================
static void startWeigh(int i, float grams) {
  if (!fitted(i)) { Serial.printf("# weigh: refused, %s is not fitted\n", FINGER_NAME[i]); return; }
  setMode(M_WEIGH);
  weighFinger = i;
  weighN = grams * 0.00981f;
  weighPull = cfg.pullCap[i];
  weighPhase = 0;
  weighMs = millis();
  Serial.printf("# weigh: %s, %.0f g. hang it just above the table and let it go still\n", FINGER_NAME[i], grams);
}

static void runWeigh(uint32_t nowMs) {
  Finger& f = fin[weighFinger];
  uint32_t t = nowMs - weighMs;
  if (weighPhase == 0) {                                   // five seconds to hang the weight
    f.wantDeg = clampf(pullToDeg(weighFinger, weighPull), SERVO_SLACK_DEG, SERVO_MAX_DEG);
    if (t < 5000) return;
    weighX0 = f.x;
    weighPhase = 1;
    weighMs = nowMs;
    return;
  }
  if (weighPhase == 2) {                                   // weight caught again, time to take it off
    if (t > 5000) { setMode(M_IDLE); Serial.println("# weigh: brake released"); }
    return;
  }
  f.wantDeg = clampf(pullToDeg(weighFinger, weighPull), SERVO_SLACK_DEG, SERVO_MAX_DEG);
  bool slipped = f.x > weighX0 + 1.5f;
  if (!slipped) {
    if (t < 400) return;
    weighMs = nowMs;
    weighPull -= 0.03f;
    if (weighPull > 0.0f) return;
    Serial.println("# weigh: never slipped. use a heavier weight, or a lighter one if it sank to the table");
  } else if (weighPull >= cfg.pullCap[weighFinger] - 0.01f) {
    Serial.println("# weigh: slipped at full pull. use a lighter weight, tighten the rewind cord and run rewind, or use a grippier cord");
  } else {
    float g = (weighN - RECOIL_N - POT_DRAG_N) / (weighPull + 0.015f);  // middle of the step
    if (g > 0.2f && g < 200.0f) {
      float mu = logf(g * SPOOL_RADIUS_MM / DRUM_RADIUS_MM + 1.0f) / wrapRad();
      cfg.gain[weighFinger] = g;
      saveSettings();
      Serial.printf("# weigh: slipped at %.2f n pull, gain %.1f, friction about %.2f. saved\n", weighPull, g, mu);
      Serial.printf("# weigh: this finger can be held with up to %.1f n\n", fminf(g * cfg.pullCap[weighFinger], FORCE_MAX_N));
    } else {
      Serial.println("# weigh: result makes no sense, not saved. use a heavier weight");
    }
  }
  Serial.println("# weigh: take the weight off now");
  f.wantDeg = clampf(pullToDeg(weighFinger, cfg.pullCap[weighFinger]), SERVO_SLACK_DEG, SERVO_MAX_DEG);
  weighPhase = 2;
  weighMs = nowMs;
}

// ============================================================================
//  DEMO: a ball in the hand, no PC needed.
//  Open the hand flat for a second to get the next ball.
// ============================================================================
struct Ball { const char* name; float mm; float nPerMm; };
const Ball BALLS[] = {
  {"hard ball",   70.0f, 4.0f},
  {"tennis ball", 65.0f, 0.60f},
  {"foam ball",   70.0f, 0.15f},
};
const int BALL_COUNT = sizeof(BALLS) / sizeof(BALLS[0]);

static void placeBall(float mm, float nPerMm) {
  // Rough grip model: a 120 mm ball needs a flat hand, a 0 mm ball a full fist.
  const float shape[5] = {0.90f, 1.00f, 1.05f, 1.00f, 0.90f};
  for (int i = 0; i < 5; i++) setObject(i, clampf((1.0f - mm / 120.0f) * shape[i], 0.05f, 0.95f), nPerMm);
}

static void nextBall(int n) {
  demoBall = n;
  demoTouched = false;
  demoOpenMs = millis();
  for (int i = 0; i < 5; i++) clearObject(i);
  if (demoSize > 0) {
    placeBall(demoSize, demoK);
    Serial.printf("# demo: ball %.0f mm, %.2f n/mm\n", demoSize, demoK);
  } else {
    placeBall(BALLS[n].mm, BALLS[n].nPerMm);
    Serial.printf("# demo: %s, %.0f mm, %.2f n/mm\n", BALLS[n].name, BALLS[n].mm, BALLS[n].nPerMm);
  }
  vibrateAll(0.6f, 100);
}

static void startDemo(float mm, float nPerMm) {
  setMode(M_DEMO);
  demoSize = mm;
  demoK = nPerMm;
  nextBall(0);
}

static void runDemo(uint32_t nowMs) {
  if (nowMs - modeMs > DEMO_TIMEOUT_MS) {
    setMode(M_IDLE);
    Serial.println("# demo: time is up, brakes released");
    return;
  }
  bool allOpen = true;
  for (int i = 0; i < 5; i++) {
    if (curl(i) > 0.12f) allOpen = false;
    if (fin[i].inContact) demoTouched = true;
  }
  if (!allOpen || !demoTouched || demoSize > 0) demoOpenMs = nowMs;
  else if (nowMs - demoOpenMs > 1000) nextBall((demoBall + 1) % BALL_COUNT);
}

// ============================================================================
//  OPENGLOVES ("alpha" lines, second mode, for SteamVR)
//  Glove to PC:  A2048B100C0D4095E33P0L\n   curl of thumb to pinky, 0 to 4095,
//                P analog trigger, I trigger, L grab, M pinch
//  PC to glove:  A500B500C0D0E0\n           0 = free, 1000 = blocked when open,
//                so a finger may curl to (1 - value / 1000) of its travel.
//                F160.00G0.10H0.50\n        vibration frequency, seconds, level
//  The driver also sends a bare newline after every packet it reads. That is
//  used as the sign that the PC is still there.
// ============================================================================
static void sendAlpha() {
  int v[5];
  for (int i = 0; i < 5; i++) v[i] = (int)(curl(i) * 4095.0f + 0.5f);
  int trigger = v[1] > 2048 ? (v[1] - 2048) * 2 : 0;
  if (trigger > 4095) trigger = 4095;
  bool grab  = v[2] > 2600 && v[3] > 2600 && v[4] > 2600;
  bool pinch = !grab && v[0] > 2000 && v[1] > 2000;
  Serial.printf("A%dB%dC%dD%dE%dP%d%s%s%s\n", v[0], v[1], v[2], v[3], v[4], trigger,
                trigger > 2600 ? "I" : "", grab ? "L" : "", pinch ? "M" : "");
}

static void handleAlpha(const char* s) {
  float seconds = 0.1f, level = -1;
  while (*s) {
    if (strncmp(s, "(ZA)", 4) == 0) { streamUs = 10000; s += 4; continue; }
    if (strncmp(s, "(ZZ)", 4) == 0) { streamUs = 0;     s += 4; continue; }
    char key = *s++;
    if (key == 'Z') { Serial.printf("Z(ZV)1(ZG)0(ZH)%d\n", RIGHT_HAND); continue; }
    if (key < 'A' || key > 'H') continue;
    char* end;
    float value = strtof(s, &end);
    if (end == s) continue;                                // key without a number
    s = end;
    if (key <= 'E') {
      if (value < 0) continue;                             // negative means "no change"
      if (mode == M_IDLE) setMode(M_HOST);
      if (mode != M_HOST) continue;                        // demo, cal and the rest win
      if (value < 1.0f) clearObject(key - 'A');
      else setObject(key - 'A', 1.0f - clampf(value, 0.0f, 1000.0f) / 1000.0f, openGlovesStiffness);
    } else if (key == 'G') seconds = value;
    else if (key == 'H')   level = value;
  }
  if (level >= 0 && mode < M_CAL) vibrateAll(level, (uint32_t)(clampf(seconds, 0.02f, 1.0f) * 1000.0f));
}

// ============================================================================
//  PLAIN TEXT PROTOCOL, for your own software and for typing
// ============================================================================
static void sendPlain(uint32_t nowMs) {
  int touching = 0, faults = 0;
  float n[5];
  for (int i = 0; i < 5; i++) {
    if (fin[i].inContact) touching |= 1 << i;
    if (fin[i].fault) faults |= 1 << i;
    n[i] = fin[i].pullN * cfg.gain[i];
  }
  Serial.printf("s %lu %.3f %.3f %.3f %.3f %.3f %.1f %.1f %.1f %.1f %.1f %d %d\n", (unsigned long)nowMs,
                curl(0), curl(1), curl(2), curl(3), curl(4), n[0], n[1], n[2], n[3], n[4], touching, faults);
}

static void printHelp() {
  Serial.println("# finger is 0 to 4 or thumb index middle ring pinky, * is all");
  Serial.println("# cal                       set open and closed range");
  Serial.println("# demo [mm] [n/mm]          virtual ball, or cycle through three");
  Serial.println("# obj finger contact n/mm   object that meets the finger at contact, 0 open to 1 fist");
  Serial.println("# free finger               remove it");
  Serial.println("# buzz finger level ms      vibrate, level 0 to 1");
  Serial.println("# jog finger degrees        move one servo by hand");
  Serial.println("# touch                     save the jog angle where the elastic goes taut");
  Serial.println("# rewind                    find how hard the brakes may pull and still let go");
  Serial.println("# weigh finger grams        measure one brake with a hanging weight");
  Serial.println("# fingers index thumb       which fingers are built, * is all");
  Serial.println("# flip                      servos turn the other way on this glove");
  Serial.println("# click early               contact click just ahead of contact, click normal undoes it");
  Serial.println("# state  stop  defaults");
  Serial.println("# for software: hello, stream hz, set c k c k c k c k c k");
  Serial.println("# for steamvr:  opengloves on, opengloves off, soft n/mm");
}

static void printState() {
  Serial.printf("# mode %s, slowest loop %lu us\n", MODE_NAME[mode], (unsigned long)loopMaxUs);
  for (int i = 0; i < 5; i++) {
    Finger& f = fin[i];
    if (!fitted(i)) { Serial.printf("# %-6s not fitted\n", FINGER_NAME[i]); continue; }
    Serial.printf("# %-6s %4.0f mv %5.1f of %4.1f mm, pull %.2f of %.2f n, servo %5.1f, touch %5.1f, gain %5.1f%s%s\n",
                  FINGER_NAME[i], f.mv, f.x, travelMm(i), f.pullN, cfg.pullCap[i], f.sentDeg, cfg.touchDeg[i], cfg.gain[i],
                  !f.fault ? "" : f.mv < POT_LOW_MV ? ", sensor fault: near 0 v, line unhooked or a broken wire" : ", sensor fault", f.heldTooLong ? ", held too long" : "");
  }
  loopMaxUs = 0;
}

static int whichFinger(const char* s) {                    // -1 = all, -2 = not a finger
  if (!s) return -2;
  if (s[0] == '*') return -1;
  if (s[0] >= '0' && s[0] <= '4' && s[1] == 0) return s[0] - '0';
  for (int i = 0; i < 5; i++) if (strcmp(s, FINGER_NAME[i]) == 0) return i;
  if (strcmp(s, "little") == 0) return 4;
  return -2;
}

static void sayFingers() {
  Serial.print("# fingers:");
  for (int i = 0; i < 5; i++) if (fitted(i)) Serial.printf(" %s", FINGER_NAME[i]);
  Serial.println("");
}

static void setFingers(char** word, int n) {
  uint32_t bits = 0;
  for (int k = 1; k < n; k++) {
    int who = whichFinger(word[k]);
    if (who == -2) { Serial.printf("# fingers: %s is not a finger\n", word[k]); return; }
    bits |= who < 0 ? 31u : 1u << who;
  }
  if (bits) {
    setMode(M_IDLE);
    cfg.fitted = bits;
    saveSettings();
  }
  sayFingers();
}

static void flipServos() {
  setMode(M_IDLE);
  cfg.flipped = !cfg.flipped;
  saveSettings();
  for (int i = 0; i < 5; i++) {                            // no pulses, so nothing swings with a cord tied on
    fin[i].pulsing = false;
    fin[i].wantDeg = fin[i].sentDeg = SERVO_SLACK_DEG;
    ledcWrite(PIN_SERVO[i], 0);
  }
  Serial.println("# flip: saved. take the servo arms off, then for each finger type jog finger 20 and refit its arm");
}

static void handleSet(char** word, int n) {
  if (n != 11) return;                                     // damaged line: ignore it, the next one follows
  if (mode == M_CAL || mode == M_REWIND || mode == M_WEIGH) return;
  if (mode != M_HOST) setMode(M_HOST);
  for (int i = 0; i < 5; i++) {
    float c = strtof(word[1 + 2 * i], NULL), k = strtof(word[2 + 2 * i], NULL);
    if (c >= 0.0f && c <= 1.0f && k > 0.0f) setObject(i, c, k);
    else clearObject(i);
  }
}

static void handleText(char* s) {
  char* word[12];
  int n = 0;
  for (char* p = strtok(s, " \t"); p && n < 12; p = strtok(NULL, " \t")) word[n++] = p;
  if (n == 0) return;
  const char* c = word[0];
  if (!strcmp(c, "set")) { handleSet(word, n); return; }

  for (int i = n; i < 12; i++) word[i] = NULL;
  float a1 = word[1] ? strtof(word[1], NULL) : 0, a2 = word[2] ? strtof(word[2], NULL) : 0, a3 = word[3] ? strtof(word[3], NULL) : 0;
  int who = whichFinger(word[1]);

  if (!strcmp(c, "hello"))         Serial.printf("hello glove 1 %s %lu\n", RIGHT_HAND ? "right" : "left", (unsigned long)cfg.fitted);
  else if (!strcmp(c, "stream"))   streamUs = a1 >= 1.0f ? (uint32_t)(1e6f / clampf(a1, 1, 100)) : 0;
  else if (!strcmp(c, "stop"))     { setMode(M_IDLE); Serial.println("# released"); }
  else if (!strcmp(c, "help"))     printHelp();
  else if (!strcmp(c, "state"))    printState();
  else if (!strcmp(c, "cal"))      startCal();
  else if (!strcmp(c, "rewind"))   startRewind();
  else if (!strcmp(c, "fingers"))  setFingers(word, n);
  else if (!strcmp(c, "flip"))     flipServos();
  else if (!strcmp(c, "defaults")) { setMode(M_IDLE); setDefaults(true); saveSettings(); Serial.println("# defaults saved. fingers and servo direction kept"); }
  else if (!strcmp(c, "demo"))     startDemo(clampf(a1, 0, 115), word[2] ? a2 : K_HARD);
  else if (!strcmp(c, "obj") && who > -2 && word[3]) {
    if (mode != M_MANUAL) setMode(M_MANUAL);
    for (int i = 0; i < 5; i++) if (who < 0 || who == i) setObject(i, a2, a3);
    Serial.println("# ok, released again after 30 s without a command");
  }
  else if (!strcmp(c, "free") && who > -2) {
    for (int i = 0; i < 5; i++) if (who < 0 || who == i) clearObject(i);
    Serial.println("# ok");
  }
  else if (!strcmp(c, "buzz") && who > -2 && word[3]) {
    for (int i = 0; i < 5; i++) if ((who < 0 && fitted(i)) || who == i) vibrate(i, a2, (uint32_t)clampf(a3, 0, 2000));
  }
  else if (!strcmp(c, "jog") && who >= 0 && word[2]) {
    if (mode != M_JOG || jogFinger != who) setMode(M_JOG);
    jogFinger = who;
    jogDeg = clampf(a2, SERVO_SLACK_DEG, SERVO_MAX_DEG);
    fin[who].sentDeg = -1000;                              // always send it, even if it is already there
    Serial.printf("# %s servo to %.0f\n", FINGER_NAME[who], jogDeg);
  }
  else if (!strcmp(c, "touch") && mode != M_JOG) Serial.println("# touch: jog a finger first");
  else if (!strcmp(c, "touch")) {
    cfg.touchDeg[jogFinger] = jogDeg;
    saveSettings();
    Serial.printf("# %s elastic goes taut at %.0f. saved\n", FINGER_NAME[jogFinger], jogDeg);
  }
  else if (!strcmp(c, "weigh") && who >= 0 && word[2]) startWeigh(who, a2);
  else if (!strcmp(c, "opengloves") && word[1]) {
    setMode(M_IDLE);
    cfg.openGloves = !strcmp(word[1], "on");
    saveSettings();
    Serial.println(cfg.openGloves ? "# opengloves on. unplug and plug in again" : "# opengloves off");
    streamUs = 0;
  }
  else if (!strcmp(c, "click") && word[1] && (!strcmp(word[1], "early") || !strcmp(word[1], "normal"))) {
    clickEarly = !strcmp(word[1], "early");
    Serial.printf("# click %s until power off\n", word[1]);
  }
  else if (!strcmp(c, "soft") && word[1]) {
    openGlovesStiffness = clampf(a1, K_MIN, K_MAX);
    Serial.printf("# opengloves objects now %.2f n/mm\n", openGlovesStiffness);
  }
  else Serial.println("# not understood, type help");
}

static void readSerial(uint32_t nowMs) {
  int budget = 256;                                        // never let serial starve the control loop
  while (budget-- > 0 && Serial.available() > 0) {
    int ch = Serial.read();
    if (ch < 0) break;
    lastByteMs = nowMs;
    if (ch == '\n' || ch == '\r') {
      line[lineLen] = 0;
      if (lineLen > 0 && !lineOverflow) {
        lastLineMs = nowMs;
        if (line[0] >= 'a' && line[0] <= 'z') handleText(line);
        else if (cfg.openGloves) handleAlpha(line);
      }
      lineLen = 0;
      lineOverflow = false;
    } else if (lineLen < sizeof line - 1) line[lineLen++] = (char)ch;
    else lineOverflow = true;                              // too long: drop the whole line
  }
}

// ============================================================================
//  BUTTON AND TIMEOUTS
// ============================================================================
static void readButton(uint32_t nowMs) {
  bool down = digitalRead(PIN_BUTTON) == LOW;
  if (down && !buttonWas) { buttonMs = nowMs; buttonLong = false; }
  if (down && !buttonLong && nowMs - buttonMs > 2000) { buttonLong = true; startCal(); }
  if (!down && buttonWas && !buttonLong && nowMs - buttonMs > 30) {
    if (mode != M_IDLE) setMode(M_IDLE);
    else startDemo(0, 0);
  }
  buttonWas = down;
}

static void checkTimeouts(uint32_t nowMs) {
  if (mode == M_HOST && nowMs - lastByteMs > HOST_TIMEOUT_MS) setMode(M_IDLE);
  if ((mode == M_MANUAL || mode == M_JOG) && nowMs - lastLineMs > MANUAL_TIMEOUT_MS) {
    setMode(M_IDLE);
    Serial.println("# no command for 30 s, brakes released");
  }
}

// ============================================================================
//  SETUP AND LOOP
// ============================================================================
void setup() {
  // Keep the vibration drivers off from the first instant.
  for (int i = 0; i < 5; i++) { pinMode(PIN_VIBE[i], OUTPUT); digitalWrite(PIN_VIBE[i], LOW); }
  pinMode(PIN_LED, OUTPUT);
  pinMode(PIN_BUTTON, INPUT_PULLUP);

  Serial.setTxBufferSize(1024);
  Serial.begin(115200);
  loadSettings();

  // Release every brake first, one servo at a time to keep the current down.
  for (int i = 0; i < 5; i++) {
    fin[i] = Finger();
    fin[i].wantDeg = fin[i].sentDeg = SERVO_SLACK_DEG;
    fin[i].pulsing = true;
    fin[i].looseSinceMs = millis();
    ledcAttachChannel(PIN_SERVO[i], 50, 16, i);            // channels 0 to 4
    if (fitted(i)) ledcWrite(PIN_SERVO[i], servoDuty(SERVO_SLACK_DEG));
    else fin[i].pulsing = false;
    delay(40);
  }
  for (int i = 0; i < 5; i++) {
    ledcAttachChannel(PIN_VIBE[i], 20000, 10, 8 + i);      // channels 8 to 12, a different timer group
    ledcWrite(PIN_VIBE[i], 0);
  }

  // Start the position filters at the real position.
  for (int i = 0; i < 5; i++) {
    fin[i].mv = (float)analogReadMilliVolts(PIN_POT[i]);
    float dir = cfg.closedMv[i] >= cfg.openMv[i] ? 1.0f : -1.0f;
    fin[i].x = fin[i].peak = fin[i].trough = (fin[i].mv - cfg.openMv[i]) * dir * mmPerMv();
    fin[i].faultMs = millis();
  }

  esp_task_wdt_config_t wdt = {};
  wdt.timeout_ms = WATCHDOG_MS;
  wdt.idle_core_mask = 0;
  wdt.trigger_panic = true;                                // reset, and booting releases the brakes
  if (esp_task_wdt_reconfigure(&wdt) != ESP_OK) esp_task_wdt_init(&wdt);
  esp_task_wdt_add(NULL);

  streamUs = cfg.openGloves ? 10000 : 0;                   // the OpenGloves driver expects data straight away
  mode = M_IDLE;
  nextTickUs = nextStreamUs = micros();
  for (int k = 0; k < BIG_MOVES; k++) bigMoveUs[k] = nextTickUs - 2 * FRAME_US;
  lastByteMs = lastLineMs = modeMs = millis();
}

void loop() {
  uint32_t nowMs = millis();
  esp_task_wdt_reset();
  readSerial(nowMs);

  uint32_t nowUs = micros();
  if ((int32_t)(nowUs - nextTickUs) >= 0) {
    nextTickUs += TICK_US;
    if ((int32_t)(nowUs - nextTickUs) > (int32_t)(4 * TICK_US)) nextTickUs = nowUs + TICK_US;  // fell behind: skip, do not race

    readButton(nowMs);
    checkTimeouts(nowMs);
    readFingers(nowMs);

    if (mode == M_CAL) runCal(nowMs);
    else if (mode == M_REWIND) runRewind(nowMs);
    else if (mode == M_WEIGH) runWeigh(nowMs);
    else if (mode == M_JOG) fin[jogFinger].wantDeg = jogDeg;
    else {
      if (mode == M_DEMO) runDemo(nowMs);
      for (int i = 0; i < 5; i++) controlFinger(i, nowMs);
    }
    sendServos(micros(), nowMs);
    sendVibes(nowMs);

    bool fault = false;
    for (int i = 0; i < 5; i++) fault |= fin[i].fault;
    digitalWrite(PIN_LED, fault ? ((nowMs / 100) & 1) : (mode != M_IDLE));

    uint32_t took = micros() - nowUs;
    if (took > loopMaxUs) loopMaxUs = took;
  }

  if (streamUs && (int32_t)(nowUs - nextStreamUs) >= 0) {
    nextStreamUs = nowUs + streamUs;
    if (Serial.availableForWrite() > 100) {                // skip a packet rather than block
      if (cfg.openGloves) sendAlpha(); else sendPlain(nowMs);
    }
  }
}
