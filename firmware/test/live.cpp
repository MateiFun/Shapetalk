// Runs the sketch and the simulated glove in real time behind a virtual serial port,
// so glove.py can talk to it. The simulated hand opens and closes by itself.
#include "world.h"
#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <pty.h>
#include <chrono>
#include <signal.h>
static uint32_t nowMsOf() { return millis(); }
int main() {
  int m, sl; char name[100]; termios t{}; cfmakeraw(&t); openpty(&m, &sl, name, &t, nullptr); fcntl(m, F_SETFL, O_NONBLOCK);
  signal(SIGHUP, SIG_IGN); printf("%s\n", name); fflush(stdout);
  P = Phys(); fresh(); auto t0 = std::chrono::steady_clock::now(); uint64_t base = T_US; double rep = 0;
  for (;;) {
    char b[256]; ssize_t n = read(m, b, sizeof b); for (ssize_t i = 0; i < n; i++) Serial.rx.push_back((uint8_t)b[i]);
    double now = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    double want = mode == M_CAL ? (calPhase < 2 ? 0 : 46) : mode == M_REWIND ? (rewPhase < 2 ? 44 : 0) : mode == M_WEIGH ? 0 : 19 - 19 * std::cos(now * 1.2);
    static bool hung = false; if (mode == M_WEIGH && weighPhase == 0 && nowMsOf() - weighMs > 1000 && !hung) { hung = true; S[weighFinger].weight = weighN; S[weighFinger].table = S[weighFinger].xs + 15; }
    if (mode != M_WEIGH && hung) { hung = false; S[weighFinger].weight = -1; S[weighFinger].xf = 0; S[weighFinger].vf = 0; }
    for (auto& s : S) s.want += std::clamp(want - s.want, -0.4, 0.4);
    while ((T_US - base) / 1e6 < now) run(0.001);
    if (!Serial.tx.empty()) { if (write(m, Serial.tx.data(), Serial.tx.size()) < 0) {} Serial.tx.clear(); }
    if (now - rep > 0.5) { rep = now; fprintf(stderr, "%6.1f s mode %-7s index string %4.1f mm tension %4.1f N servo pull %.2f N\n", now, MODE_NAME[mode], S[1].xs, S[1].tension, S[1].Ts); }
    usleep(1500);
  }
}
