// Small stand-in for the parts of the Arduino-ESP32 core that the sketch uses.
// Prototypes copied in form from arduino-esp32 3.3.13 and ESP-IDF 5.5 headers.
#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdarg>
#include <cmath>
#include <cstring>
#include <string>
#include <deque>
#define HIGH 1
#define LOW 0
#define OUTPUT 3
#define INPUT_PULLUP 5
uint32_t millis(); uint32_t micros(); void delay(uint32_t);
void pinMode(uint8_t, uint8_t); void digitalWrite(uint8_t, uint8_t); int digitalRead(uint8_t);
uint32_t analogReadMilliVolts(uint8_t pin);
bool ledcAttachChannel(uint8_t pin, uint32_t freq, uint8_t resolution, uint8_t channel);
bool ledcWrite(uint8_t pin, uint32_t duty);
struct HardwareSerial {
  std::deque<uint8_t> rx; std::string tx;
  size_t setTxBufferSize(size_t n) { return n; }
  void begin(unsigned long) {}
  int available() { return (int)rx.size(); }
  int availableForWrite() { return 1000; }
  int read() { if (rx.empty()) return -1; int c = rx.front(); rx.pop_front(); return c; }
  size_t printf(const char* f, ...) __attribute__((format(printf, 2, 3))) {
    char b[512]; va_list a; va_start(a, f); int n = vsnprintf(b, sizeof b, f, a); va_end(a); tx.append(b, n); return n; }
  size_t print(const char s[]) { tx += s; return strlen(s); }
  size_t println(const char s[]) { tx += s; tx += "\r\n"; return strlen(s) + 2; }
};
extern HardwareSerial Serial;
