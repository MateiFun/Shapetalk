#include "world.h"
#include <functional>
#include <sstream>
#include <vector>
static int fails = 0;
static void check(bool ok, const char* what, const std::string& got) { printf("%s  %-62s %s\n", ok ? "PASS" : "FAIL", what, got.c_str()); fails += !ok; }
static std::string F(const char* f, ...) { char b[300]; va_list a; va_start(a, f); vsnprintf(b, sizeof b, f, a); va_end(a); return b; }
static void ramp(double to, double speed, std::function<void()> each = {}) {   // all fingers, mm/s
  for (;;) { bool go = false; for (auto& s : S) { double d = to - s.want; if (std::fabs(d) > 1e-6) { go = true; s.want += std::clamp(d, -speed * 0.005, speed * 0.005); } } if (!go) break; if (each) each(); run(0.005); }
}
static void newPhys() { P = Phys(); }
static std::string setAll(double c, double k) { std::string s = "set"; for (int i = 0; i < 5; i++) s += F(" %.3f %.3f", c, k); return s + "\n"; }
static void calibrate(double mm = 44) {
  feed("cal\n"); run(3.6); for (auto& s : S) s.want = 0; ramp(mm + 2.0, 60); run(4.5); ramp(0, 60); run(1.0);
}
// Hang a weight on the index string, run weigh, take it off when told, copy the gain to all fingers.
static std::string weighIndex(double grams) {
  for (auto& s : S) s.want = 0;
  S[1].weight = 0; run(0.5);               // line unhooked, spool at its stop
  Serial.tx.clear(); feed(F("weigh index %.0f\n", grams)); run(1.0); S[1].weight = grams * 0.00981; S[1].table = S[1].xs + 15;
  for (int k = 0; k < 9000 && Serial.tx.find("take the weight off") == std::string::npos; k++) run(0.005);
  run(1.0);
  S[1].weight = 0; run(1.0); S[1].weight = -1; S[1].xf = 0; S[1].vf = 0; run(6.0);
  for (int i = 0; i < 5; i++) cfg.gain[i] = cfg.gain[1];
  return Serial.tx;
}
// Jog the index servo up a degree at a time until its elastic pulls, then save, as the user would.
static void touchIndex() {
  for (int d = 25; d < 60; d++) { feed(F("jog index %d\n", d)); run(0.25); if (S[1].Ts > 0.01) break; }
  feed("touch\nstop\n"); run(0.3); for (int i = 0; i < 5; i++) cfg.touchDeg[i] = cfg.touchDeg[1];
}
static bool rewindTest() {
  Serial.tx.clear(); feed("rewind\n"); run(0.2); ramp(44, 60); run(3.6); ramp(0, 150); run(16);
  return Serial.tx.find("rewind: saved") != std::string::npos;
}
int main() {
  puts("== 1. boot ==");
  newPhys(); fresh(); run(1.2);
  { double worst = 0; for (auto& s : S) worst = std::max(worst, s.Ts); bool rest = true; for (int p : SIM_SERVO) rest &= dutyOf[p] == 0;
    check(worst == 0 && rest, "all brakes loose, servos resting after boot", F("max servo pull %.2f N", worst)); }

  puts("== 2. calibration ==");
  calibrate(); { bool ok = true; for (int i = 0; i < 5; i++) ok &= std::fabs(travelMm(i) - 44) < 3; check(ok, "cal learns finger travel (simulated about 44 mm)", F("index %.1f mm, mode %s", travelMm(1), MODE_NAME[mode])); }
  { Saved old = cfg; Serial.tx.clear(); feed("cal\n"); run(9.5); check(memcmp(&old, &cfg, sizeof cfg) == 0 && Serial.tx.find("refused") != std::string::npos, "cal with a hand that never moves is refused", "old values kept"); }
  { fresh(false); check(std::fabs(travelMm(1) - 44) < 3, "calibration survives a power cycle", F("%.1f mm", travelMm(1))); }

  puts("== 3. force against penetration, index finger, contact at 40 % curl ==");
  puts("   force = brake part of the string tension while pressing slowly; asked = stiffness x penetration, cap 6 N");
  puts("   'nominal' assumes friction 0.25; 'tuned' has run jog + touch, rewind, and weigh with 520 g (400, 300, 250 or 200 g when that slips)");
  printf("   %-9s %-9s %-7s | %-38s | %s\n", "friction", "gain", "N/mm", "N felt at 1, 2, 4, 8 mm deep", "max N, mm deep at that point");
  struct Row { double mu; bool weighed; double k; double f[4]; double maxF, maxP, lim; };
  std::vector<Row> rows; int weighFail = 0;
  for (bool weighed : {false, true}) for (double mu : {0.15, 0.20, 0.25, 0.30, 0.35}) for (double k : {0.15, 0.6, 4.0}) {
    newPhys(); P.mu = mu; fresh(); calibrate();
    if (weighed) { touchIndex(); rewindTest(); std::string t; for (double g : {520., 400., 300., 250., 200.}) { t = weighIndex(g); if (t.find("saved") != std::string::npos && t.find("not saved") == std::string::npos) { if (k == 0.6) { size_t q = t.find("slipped at"); printf("   friction %.2f, %3.0f g: %s\n", mu, g, t.substr(q, t.find(". saved") - q).c_str()); } break; } t = ""; }
      if (t.empty()) { printf("   friction %.2f could not be weighed\n", mu); weighFail++; } }
    Row r{mu, weighed, k, {-1, -1, -1, -1}, 0, 0, (std::exp(mu * P.kinetic * P.turns * 2 * M_PI) - 1) * P.rd / P.rs * cfg.pullCap[1]}; double at[4] = {1, 2, 4, 8}, sum[4] = {}, n[4] = {};
    double c = 0.4 * travelMm(1); uint64_t last = 0; bool done = false;
    auto each = [&] { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, k)); }
      double p = S[1].xs - c, f = S[1].tension - P.recoil - P.potDrag; if (done) return;
      for (int j = 0; j < 4; j++) if (std::fabs(p - at[j]) < 0.3) { sum[j] += f; n[j]++; } if (p > 0 && f > r.maxF) { r.maxF = f; r.maxP = p; } };
    ramp(c - 4, 40, each); ramp(c + 24, 12, each);
    for (int j = 0; j < 4; j++) r.f[j] = n[j] ? sum[j] / n[j] : -1; rows.push_back(r);
    std::string cells; for (double f : r.f) cells += f < -0.5 ? "   not reached"  + std::string() : F("%8.2f", f);
    printf("   %-9.2f %-9s %-7.2f | %-38s | %.1f N at %.1f mm\n", mu, weighed ? "tuned" : "nominal", k, cells.c_str(), r.maxF, r.maxP);
  }
  { double lo = 1e9, hi = 0, lo2 = 1e9, hi2 = 0; bool full = weighFail == 0; for (auto& r : rows) full &= r.maxF > 0.5 && (!r.weighed || r.k > 1 || r.f[2] > 0); check(full, "every case was really measured", F("%d cases, %d not weighed", (int)rows.size(), weighFail)); for (auto& r : rows) if (r.k == 0.6) { double& a = r.weighed ? lo2 : lo; double& b = r.weighed ? hi2 : hi; a = std::min(a, r.f[2]); b = std::max(b, r.f[2]); }
    printf("   0.6 N/mm at 4 mm should be 2.4 N: nominal %.2f to %.2f N, tuned %.2f to %.2f N\n", lo, hi, lo2, hi2);
    bool mono = true; for (auto& r : rows) for (int j = 0; j < 3; j++) if (r.f[j] >= 0 && r.f[j + 1] >= 0 && r.f[j + 1] < r.f[j] - 0.5) mono = false;
    check(mono, "force never falls by more than 0.5 N (stick-slip) with depth", "all 30 cases");
    bool w = true; for (auto& r : rows) if (r.weighed && r.k < 1) { double e = std::min(r.k * 4, r.lim); w &= std::fabs(r.f[2] - e) < 0.35 * e + 0.25; } check(w, "after tuning, soft objects within 35 % + 0.25 N at 4 mm, or at the most the brake can hold", F("%.2f to %.2f N", lo2, hi2)); }

  puts("== 4. release when the hand opens ==");
  for (double mu : {0.15, 0.25, 0.35}) {
    newPhys(); P.mu = mu; fresh(); calibrate(); double c = 0.4 * travelMm(1); uint64_t last = 0;
    auto each = [&] { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, 4)); } };
    ramp(c + 15, 60, each); for (int k = 0; k < 200; k++) { each(); run(0.005); }
    double held = S[1].tension; uint64_t t0 = T_US; double tRel = -1, slack = 0;
    double want0 = S[1].want; (void)want0;
    for (int k = 0; k < 300; k++) { for (auto& s : S) s.want = std::max(0.0, s.want - 150 * 0.005); each(); run(0.005); if (tRel < 0 && S[1].Ts < 0.02) tRel = (T_US - t0) / 1000.0; slack = std::max(slack, S[1].xs - S[1].xf); }
    check(tRel > 0 && tRel < 400 && S[1].xs < 1.5, F("mu %.2f: opening the hand releases and rewinds", mu).c_str(), F("held %.1f N, loose %.0f ms after the hand starts opening, most slack %.1f mm", held, tRel, slack));
  }
  puts("   the same at friction 0.35, with a rewind elastic weaker than the sketch assumes, before and after the rewind command");
    for (bool tuned : {false, true}) for (double rec : {1.2, 1.0, 0.78, 0.55, 0.35}) {
    newPhys(); P.recoil = rec; P.mu = 0.35; fresh(); calibrate(); bool ran = true; if (tuned) ran = rewindTest();
    double c = 0.4 * travelMm(1); uint64_t last = 0; auto each = [&] { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, 4)); } };
    ramp(c + 15, 60, each); double held = S[1].tension; for (int k = 0; k < 400; k++) { for (auto& s : S) s.want = std::max(0.0, s.want - 150 * 0.005); each(); run(0.005); }
    bool stuck = S[1].xs > 2;
    printf("   %-6s recoil %.2f N: pull limit %.2f N, held %4.1f N, spool ended %4.1f mm out%s\n", tuned ? "after" : "before", rec, cfg.pullCap[1], held, S[1].xs, stuck ? "  <-- STUCK" : "");
    if (tuned && rec > 0.5) check(ran && !stuck, F("rewind command makes %.2f N recoil let go", rec).c_str(), "");
    if (tuned && rec < 0.4) check(ran && cfg.pullCap[1] == 0, "rewind command refuses a spool that cannot rewind at all", "");
  }

  puts("== 5. fail-safe release ==");
  auto grab = [&](double k = 4) { newPhys(); fresh(); calibrate(); uint64_t last = 0; auto each = [&] { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, k)); } }; ramp(0.4 * travelMm(1) + 15, 60, each); for (int j = 0; j < 100; j++) { each(); run(0.005); } };
  auto untilLoose = [&](double maxS) { uint64_t t0 = T_US; for (;;) { double w = 0; for (auto& s : S) w = std::max(w, s.Ts); if (w < 0.02) return (T_US - t0) / 1000.0; if ((T_US - t0) / 1e6 > maxS) return -1.0; run(0.002); } };
  { grab(); double b = brakeForce(1); double t = untilLoose(2); check(t > 0 && t < 600, "PC program stops sending: all five loose", F("holding %.1f N each, loose %.0f ms after the last line", b, t)); }
  { grab(); feed("stop\n"); double t = untilLoose(2); check(t > 0 && t < 250, "stop command: all five loose", F("%.0f ms", t)); }
  { grab(); uint64_t t0 = T_US; feed("set 0.4 4 0.4 4\n"); run(0.05); check(mode == M_HOST && T_US > t0, "damaged set line is ignored", "still holding"); }
  { grab(); setup(); double t = untilLoose(1); check(t >= 0 && t < 250, "reset while holding: boot releases", F("%.0f ms after setup returned", t)); }
  { grab(); uint64_t t0 = T_US, last = 0; double when = -1; while (T_US - t0 < 75e6) { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, 4)); } run(0.005); double w = 0; for (auto& s : S) w = std::max(w, s.Ts); if (w < 0.02) { when = (T_US - t0) / 1e6; break; } }
    check(when > 55 && when < 65, "still finger with the PC alive: hold time limit", F("released after %.1f s", when)); }
  { grab(); S[1].unplugged = true; uint64_t last = 0; double t = -1; uint64_t t0 = T_US; for (int k = 0; k < 200; k++) { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, 4)); } run(0.005); if (t < 0 && S[1].Ts < 0.02) t = (T_US - t0) / 1000.0; }
    check(t > 0 && fin[1].fault, "pot supply or signal wire breaks, reading near 0 V", F("index loose after %.0f ms, fault reported", t));
    Serial.tx.clear(); feed("state\n"); run(0.05); check(Serial.tx.find("near 0 v") != std::string::npos && !fin[2].fault, "state names the cause, other fingers unaffected", ""); }
  { newPhys(); fresh(); calibrate(); S[3].unplugged = true; feed("stream 50\n"); Serial.tx.clear(); run(0.3); std::string l = Serial.tx.substr(Serial.tx.rfind("s ", Serial.tx.size() - 4)); check(fin[3].fault && l.find(" 0 8\n") != std::string::npos, "broken ring wire with the hand flat and no object: fault bit in the stream", l.substr(0, l.size() - 1)); feed("stream 0\n"); }
  { grab(); S[1].unplugged = true; unplugMv = 3150; uint64_t last = 0; double t = -1; uint64_t t0 = T_US; for (int k = 0; k < 200; k++) { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, 4)); } run(0.005); if (t < 0 && S[1].Ts < 0.02) t = (T_US - t0) / 1000.0; } unplugMv = 142;
    check(t > 0 && fin[1].fault, "sensor ground breaks, reading jumps to the 3.3 V end", F("index loose after %.0f ms, fault reported", t)); }
  { newPhys(); fresh(); calibrate(); feed("obj * 0.4 4\n"); ramp(0.4 * travelMm(1) + 15, 60); double b = brakeForce(1); run(20); double mid = S[1].Ts; run(12); double w = 0; for (auto& s : S) w = std::max(w, s.Ts); check(b > 1 && mid > 0.1 && w < 0.02, "typed obj: released 30 s after the last line", F("%.1f N, then %.2f", b, w)); }

  puts("== 6. demo without a PC ==");
  { newPhys(); fresh(); calibrate(); button = 0; run(0.2); button = 1; run(0.1); std::string names;
    double f[3]; for (int b = 0; b < 3; b++) { ramp(0.42 * travelMm(1) + 12, 60); run(0.6); f[b] = S[1].tension - P.recoil - P.potDrag; names += F("%s %.1f N  ", BALLS[demoBall].name, f[b]); ramp(0, 80); run(1.8); }
    check(f[0] > f[1] - 0.1 && f[1] > f[2] + 0.3 && f[2] > 0.3, "BOOT button demo cycles hard, tennis, foam", names);
    button = 0; run(0.2); button = 1; run(0.1); check(mode == M_IDLE, "second tap stops it", MODE_NAME[mode]); }

  puts("== 7. limits ==");
  check(maxBigStarts <= 2, "servo moves of 10 degrees or more starting in one 20 ms frame", F("most seen %d", maxBigStarts));
  check(maxVibeDuty * (5.2 - 0.8) <= 3.0 + 0.01, "vibration motor average voltage at 5.2 V supply", F("duty %.2f, %.2f V", maxVibeDuty, maxVibeDuty * 4.4));
  { double keep = maxVibeDuty; maxVibeDuty = 0; feed("click early\n"); run(0.1); check(clickEarly, "click early is understood", ""); feed("click normal\n"); run(0.1); check(!clickEarly, "click normal undoes it", ""); feed("click\n"); run(0.1); check(!clickEarly, "a bare click changes nothing", ""); maxVibeDuty = std::max(keep, maxVibeDuty); }
  { newPhys(); P.noiseMv = 25; fresh(); calibrate(); uint64_t last = 0; auto each = [&] { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, 4)); } }; ramp(0.4 * travelMm(1) + 15, 60, each); run(0.001);
    int drops = 0; bool was = true; double lo = 9, hi = 0; for (int k = 0; k < 2000; k++) { each(); run(0.005); bool on = S[1].Ts > 0.05; if (was && !on) drops++; was = on; lo = std::min(lo, S[1].Ts); hi = std::max(hi, S[1].Ts); }
    check(drops == 0, "25 mV rms sensor noise: no dropouts in 10 s of holding", F("servo pull %.2f to %.2f N", lo, hi)); }

  puts("== 7b. fast grabs at a hard object, all five fingers together (friction 0.25) ==");
  puts("   overshoot past the contact point, worst finger. A brake cannot push the finger back out.");
  for (double sp : {30., 60., 120., 250., 400.}) { newPhys(); fresh(); calibrate(); double c = 0.5 * travelMm(1), peak = 0; uint64_t last = 0; auto each = [&] { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.5, 4)); } for (auto& s : S) peak = std::max(peak, s.xs - c); };
    for (int k = 0; k < 100; k++) { each(); run(0.005); } ramp(c + 10, sp, each); for (int k = 0; k < 100; k++) { each(); run(0.005); } printf("   %3.0f mm/s (flat to fist in %.2f s): %4.1f mm\n", sp, 50 / sp, peak); }

  puts("== 9. servo direction ==");
  { const char* hand = RIGHT_GLOVE ? "right" : "left";
    newPhys(); fresh(); run(1.0); double swing[2]; int k = 0; for (int d : {20, 60}) { feed(F("jog index %d\n", d)); run(0.6); swing[k++] = S[1].arm; }
    check(std::fabs(swing[0] - 20) < 1.5 && std::fabs(swing[1] - 60) < 1.5, F("%s glove, usual SG90: jog 20 then 60 turns %s from above", hand, RIGHT_GLOVE ? "clockwise" : "counterclockwise").c_str(), F("arm at %.0f then %.0f degrees, shaft pulse side %.0f", swing[0], swing[1], S[1].servo));
    double other = 0; for (int i : {0, 2, 3, 4}) other = std::max(other, std::fabs(S[i].arm - 20)); check(other < 1.5, "the other servos stay loose while one is jogged", "");
    newPhys(); fresh(); feed("jog index 20\n"); run(2.0); check(dutyOf[SIM_SERVO[1]] > 0, "jog holds the servo while an arm is pressed on", "still pulsing after 2 s");
    // servos that turn the other way
    newPhys(); P.servoCcw = false; fresh(); mountShaft = S[1].servo = RIGHT_GLOVE ? 160 : 20; run(1.0); feed("jog index 60\n"); run(0.6); double wrong = S[1].arm;
    Serial.tx.clear(); feed("flip\n"); run(0.3); bool quiet = true; for (int p : SIM_SERVO) quiet &= dutyOf[p] == 0; feed("jog index 20\n"); run(1.0); mountShaft = S[1].servo; mountArm = 20;   // arm taken off and refitted
    feed("jog index 60\n"); run(0.6); double right_ = S[1].arm; setup(); feed("jog index 60\n"); run(0.6);
    check(wrong < 0 && quiet && std::fabs(right_ - 60) < 1.5 && std::fabs(S[1].arm - 60) < 1.5, "a servo that turns the other way: flip fixes it and is remembered", F("jog 60 went to %.0f, after flip %.0f, after power cycle %.0f", wrong, right_, S[1].arm)); }

  puts("== 10. one-finger build ==");
  { newPhys(); fresh(); for (int i : {0, 2, 3, 4}) S[i].unplugged = true; Serial.tx.clear(); feed("fingers index\n"); run(1.0);
    bool off = true; for (int i : {0, 2, 3, 4}) off &= dutyOf[SIM_SERVO[i]] == 0; bool nofault = true; for (auto& f : fin) nofault &= !f.fault; check(off && nofault && Serial.tx.find("# fingers: index\r\n") != std::string::npos, "fingers index: the rest are ignored, no faults", "");
    auto only = [&](double to, double sp) { double d; while ((d = to - S[1].want) != 0) { S[1].want += std::clamp(d, -sp * 0.005, sp * 0.005); if (std::fabs(to - S[1].want) < 1e-6) S[1].want = to; run(0.005); } };
    Serial.tx.clear(); feed("cal\n"); run(3.6); only(46, 60); run(4.5); only(0, 60); run(1.0); check(Serial.tx.find("cal: saved") != std::string::npos, "cal with only the index moving", F("%.1f mm", travelMm(1)));
    Serial.tx.clear(); feed("rewind\n"); run(0.2); only(44, 60); run(3.6); only(0, 150); run(16); check(Serial.tx.find("rewind: saved") != std::string::npos && cfg.pullCap[1] > 0.1, "rewind with only the index", F("limit %.2f N", cfg.pullCap[1]));
    std::string t; double used = 0; for (double g : {520., 400., 300., 250.}) { Saved keep = cfg; t = weighIndex(g); (void)keep; if (t.find(". saved") != std::string::npos) { used = g; break; } } check(used > 0, "weigh index", F("worked with %.0f g, gain %.1f", used, cfg.gain[1]));
    Serial.tx.clear(); feed("weigh thumb 300\n"); run(0.2); check(Serial.tx.find("refused") != std::string::npos && mode == M_IDLE, "weigh on an unfitted finger is refused", "");
    feed("demo\n"); run(0.2); int before = demoBall; only(0.42 * travelMm(1) + 12, 60); run(0.6); double f = S[1].tension - P.recoil - P.potDrag; only(0, 80); run(1.8); check(f > 1 && demoBall == before + 1, "demo runs and moves on with one finger", F("%.1f N", f)); feed("stop\n"); run(0.2);
    uint64_t last = 0; for (int k = 0; k < 200; k++) { if (T_US - last >= 20000) { last = T_US; feed(setAll(0.4, 4)); } S[1].want = std::min(28.0, S[1].want + 0.3); run(0.005); } double w = 0; for (int i : {0, 2, 3, 4}) w = std::max({w, S[i].Ts, (double)dutyOf[SIM_SERVO[i]], (double)dutyOf[SIM_VIBE[i]]}); check(w == 0 && S[1].Ts > 0.1, "set for five fingers drives only the fitted one", F("index pull %.2f N", S[1].Ts));
    S[1].want = 0; run(1.0); feed("defaults\n"); run(0.2); setup(); run(0.2); check(cfg.fitted == 2, "survives defaults and a power cycle", "");
    Serial.tx.clear(); feed("fingers banana\n"); run(0.1); check(cfg.fitted == 2 && Serial.tx.find("not a finger") != std::string::npos, "a wrong name changes nothing", ""); feed("fingers *\n"); run(0.1); check(cfg.fitted == 31, "fingers * is all five", "");
    Serial.tx.clear(); feed("cal\n"); run(8); check(Serial.tx.find("refused") != std::string::npos && Serial.tx.find("near 0 v") != std::string::npos, "with all five chosen but one built, cal says which sensor is missing", ""); }

  puts("== 11. BOOT button and its commands do the same ==");
  { newPhys(); fresh(); calibrate(); feed("demo\n"); run(0.1); bool a = mode == M_DEMO; feed("stop\n"); run(0.1); a &= mode == M_IDLE; button = 0; run(0.2); button = 1; run(0.1); bool b = mode == M_DEMO; button = 0; run(0.2); button = 1; run(0.1); b &= mode == M_IDLE;
    feed("cal\n"); run(0.1); a &= mode == M_CAL; run(12); button = 0; run(2.2); b &= mode == M_CAL; button = 1; run(12); b &= mode == M_IDLE; check(a && b, "demo, stop and cal, typed and by button", ""); }

  puts("== 8. stream line ==");
  { newPhys(); fresh(); feed("hello\nstream 50\n"); run(1.0); std::stringstream ss(Serial.tx); std::string l, firstL, s1; int n = 0; while (std::getline(ss, l)) { if (firstL.empty()) firstL = l; if (l[0] == 's') { n++; s1 = l; } } check(n >= 48 && n <= 52, "stream 50 gives 50 lines a second", F("%d lines, '%s', '%s'", n, firstL.c_str(), s1.c_str())); }
  { newPhys(); P.mu = 0.25; double g = 0; for (double m : {0.20, 0.25, 0.30}) { g = (std::exp(m * P.kinetic * P.turns * 2 * M_PI) - 1) * P.rd / P.rs; setDefaults(false); printf("most a brake can hold with the line starting at %.0f g, friction %.2f: %.1f N\n", (RECOIL_N + POT_DRAG_N) / 0.00981, m, g * cfg.pullCap[1]); } }
  printf("\n%s, %d failed\n", fails ? "SOME CHECKS FAILED" : "all checks passed", fails);
  return fails != 0;
}
