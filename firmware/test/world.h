// Simulated hand: finger, string, spool, pot, one-way capstan brake, elastic, SG90.
// Units mm, N, kg, s. All physical values are independent of the sketch's own
// constants, so the sketch can be tested against a glove that differs from its guesses.
#pragma once
#include "mock/Arduino.h"
#include "mock/Preferences.h"
#include "mock/esp_task_wdt.h"
#include <random>
#include <algorithm>
#ifndef RIGHT_GLOVE
#define RIGHT_GLOVE 1
#endif
HardwareSerial Serial;
static uint64_t T_US = 0;
struct Phys {
  double mu = 0.25, turns = 1.5, rs = 12.15, rd = 11.1, recoil = 1.2, potDrag = 0.4;
  double arm = 8, ke = 0.10, touch = 35;           // servo arm, elastic, real angle where it goes taut
  double cord[5] = {37.15, 61.55, 37.15, 61.55, 37.15};  // servo axis to drum
  bool servoCcw = true;                              // shaft turns counterclockwise as the pulse widens
  double kinetic = 0.9;                              // sliding friction / static
  double kString = 3.0, cString = 0.01;              // string plus fingertip pad, N/mm
  double mFinger = 0.03, kHand = 0.7, cHand = 0.012, handMax = 25;
  double mSpool = 0.004;
  double noiseMv = 6, potStartMv = 350, stopMm = -4.7;  // spool rests 22 degrees back from the flat hand
} P;
struct FingerSim { double xf = 0, vf = 0, xs = 0, vs = 0, want = 0, weight = -1, table = 15, servo = 160, target = 160, arm = 20, tension = 0, Ts = 0; bool pulse = false; bool unplugged = false; } S[5];
static uint32_t dutyOf[40]; static uint32_t latched[40]; static bool attached[40]; static uint8_t pinState[40]; static uint32_t freqOf[40], resOf[40];
static int button = 1; static double unplugMv = 142;
static double mountShaft = 160, mountArm = 20;       // shaft angle and arm angle when the arms were pressed on
static std::mt19937 rng(7); static std::normal_distribution<double> gauss(0, 1);
static double maxVibeDuty = 0; static int maxBigStarts = 0, wdtResets = 0;
uint32_t micros() { return (uint32_t)T_US; } uint32_t millis() { return (uint32_t)(T_US / 1000); }
void pinMode(uint8_t, uint8_t) {} void digitalWrite(uint8_t p, uint8_t v) { pinState[p] = v; }
int digitalRead(uint8_t p) { return p == 0 ? button : 0; }
bool ledcAttachChannel(uint8_t p, uint32_t f, uint8_t r, uint8_t) { attached[p] = true; freqOf[p] = f; resOf[p] = r; return true; }
bool ledcWrite(uint8_t p, uint32_t d) { if (!attached[p]) { fprintf(stderr, "ledcWrite before attach, pin %d\n", p); return false; } dutyOf[p] = d; return true; }
esp_err_t esp_task_wdt_init(const esp_task_wdt_config_t*) { return 0; } esp_err_t esp_task_wdt_reconfigure(const esp_task_wdt_config_t*) { return 0; }
esp_err_t esp_task_wdt_add(TaskHandle_t) { return 0; } esp_err_t esp_task_wdt_reset(void) { wdtResets++; return 0; }
static const uint8_t SIM_POT[5] = {36, 39, 34, 35, 32}, SIM_SERVO[5] = {33, 25, 26, 27, 13}, SIM_VIBE[5] = {23, 22, 21, 19, 18};
uint32_t analogReadMilliVolts(uint8_t pin) {
  for (int i = 0; i < 5; i++) if (SIM_POT[i] == pin) {
    if (S[i].unplugged) return (uint32_t)unplugMv;
    double mv = P.potStartMv + S[i].xs / P.rs * 180 / M_PI / 300.0 * 3300.0 + P.noiseMv * gauss(rng);
    return (uint32_t)std::clamp(mv, 142.0, 3150.0);   // the ESP32 ADC cannot read closer to the rails
  }
  return 0;
}
static double capstan(double mu) { return (std::exp(mu * P.turns * 2 * M_PI) - 1) * P.rd / P.rs; }
static double brakeForce(int i) { return S[i].Ts * capstan(P.mu); }   // available holding force at the string, N
static void physics(double dt) {
  static uint64_t frame = ~0ull;
  static double was[5]; static bool on[5];
  uint64_t fr = T_US / 20000;
  if (fr != frame) {                                  // servo reads its pulse once per 20 ms frame
    frame = fr; int big = 0;
    for (int i = 0; i < 5; i++) {
      uint32_t d = dutyOf[SIM_SERVO[i]]; latched[SIM_SERVO[i]] = d; S[i].pulse = d > 0;
      if (d) { double us = d * 20000.0 / 65536.0, a = (us - 500) / 1900.0 * 180.0; if (std::fabs(a - was[i]) >= 10.5 && on[i]) big++; was[i] = a; S[i].target = a; } on[i] = d > 0;
    }
    maxBigStarts = std::max(maxBigStarts, big);
  }
  for (int i = 0; i < 5; i++) {
    maxVibeDuty = std::max(maxVibeDuty, dutyOf[SIM_VIBE[i]] / 1023.0);
    auto& s = S[i];
    if (s.pulse) { double e = s.target - s.servo, step = 500.0 * dt; if (std::fabs(e) > 0.6) s.servo += std::clamp(e, -step, step); }
    // Arm angle, 0 toward the fingertips, positive in the direction that tightens:
    // clockwise from above on the right glove, counterclockwise on the left.
    double ccw = P.servoCcw ? 1 : -1, tight = RIGHT_GLOVE ? -1 : 1;
    s.arm = mountArm + ccw * tight * (s.servo - mountShaft);
    auto path = [&](double deg) { double t = deg * M_PI / 180, y = P.cord[i] - P.arm * std::cos(t), x = P.arm * std::sin(t); return std::hypot(y, x); };
    s.Ts = P.ke * std::max(0.0, path(s.arm) - path(P.touch));
    double muNow = std::fabs(s.vs) > 0.5 ? P.mu * P.kinetic : P.mu;
    double e = std::exp(muNow * P.turns * 2 * M_PI);
    double fwd = P.potDrag + s.Ts * (e - 1) * P.rd / P.rs, back = P.potDrag + s.Ts * (1 - 1 / e) * P.rd / P.rs;
    double tension;
    if (s.weight >= 0) tension = std::clamp(s.weight - 5.0 * std::max(0.0, s.xs - s.table) - (s.xs > s.table ? 0.02 * s.vs : 0), 0.0, 100.0);  // it can sink 15 mm, then rests on the table
    else tension = std::max(0.0, P.kString * (s.xf - s.xs) + P.cString * (s.vf - s.vs));
    s.tension = tension;
    double net = tension - P.recoil;                  // + pays string out
    if (s.xs <= P.stopMm && net < 0) { s.xs = P.stopMm; if (s.vs < 0) s.vs = 0; net = 0; }
    double visc = 0.002 * s.vs, v0 = s.vs, drive = net - visc;
    if (std::fabs(v0) < 1e-9) {
      if (drive > fwd) s.vs += (drive - fwd) / P.mSpool * 1000 * dt; else if (drive < -back) s.vs += (drive + back) / P.mSpool * 1000 * dt;
    } else {
      double fr2 = v0 > 0 ? fwd : -back, v1 = v0 + (drive - fr2) / P.mSpool * 1000 * dt;
      s.vs = (v1 * v0 <= 0) ? 0 : v1;
    }
    s.xs += s.vs * dt;
    if (s.weight < 0) {
      double Fh = std::clamp(P.kHand * (s.want - s.xf) - P.cHand * s.vf, -P.handMax, P.handMax);
      s.vf += (Fh - tension) / P.mFinger * 1000 * dt; s.xf += s.vf * dt;
      if (s.xf < 0) { s.xf = 0; s.vf = 0; }
    }
  }
}
static void worldStep(int us) { const int sub = 25; for (int k = 0; k < us; k += sub) { physics(sub * 1e-6); T_US += sub; } }
void delay(uint32_t ms) { worldStep(ms * 1000); }
#ifndef INO
#define INO "../haptic_glove/haptic_glove.ino"
#endif
#include INO
static void run(double seconds) { uint64_t end = T_US + (uint64_t)(seconds * 1e6); while (T_US < end) { loop(); worldStep(200); } }
static void feed(const std::string& s) { for (char c : s) Serial.rx.push_back((uint8_t)c); }
static void fresh(bool wipe = true) {                 // power cycle
  if (wipe) Preferences::flash().clear();
  Serial.rx.clear(); Serial.tx.clear(); memset(dutyOf, 0, sizeof dutyOf); memset(attached, 0, sizeof attached);
  mode = M_IDLE; lineLen = 0; lineOverflow = false; openGlovesStiffness = K_HARD; button = 1; buttonWas = false;
  mountArm = 20; mountShaft = RIGHT_GLOVE == P.servoCcw ? 160 : 20;    // fitted correctly at jog 20
  for (auto& s : S) { s = FingerSim(); s.servo = s.target = mountShaft; }
  setup();
}
