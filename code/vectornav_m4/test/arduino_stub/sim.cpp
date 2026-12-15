// sim.cpp : runs firmware/vn_low/vn_low.ino on a PC, with a made-up clock, three made-up HC-SR04 and a
// made-up serial port. Only for the offline tests (test_low_v3.py).
//
//   sim SECONDS L C R [MS:TEXT ...]
//
// L, C, R: a number = us that ECHO stays high (1160 = 200 mm, 38000 = no echo for an HC-SR04),
//          dead = ECHO never goes high, stuck = ECHO high all the time.
// MS:TEXT  TEXT typed in the Serial Monitor at MS milliseconds (\n = Enter).
// Prints every line the sketch sent as "time_ms<TAB>line".
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

#include "Arduino.h"
#include "../../firmware/vn_low/vn_low.ino"

static unsigned long now_us = 0;
static const unsigned long RISE_US = 460;   // a real HC-SR04 raises ECHO about 0.46 ms after the pulse

struct Sensor {
  unsigned long high_us = 0;
  bool dead = false, stuck = false, trig = false, fired = false;
  unsigned long fired_us = 0;
};
static Sensor S[3];
static std::vector<std::pair<unsigned long, char> > keys;
static size_t key_i = 0;
static std::string line;
HardwareSerial Serial;

static int which(pin_size_t pin, const byte *pins) {
  for (int i = 0; i < 3; i++)
    if (pins[i] == pin) return i;
  return -1;
}

static bool echo_high(const Sensor &s) {
  if (s.stuck) return true;
  if (s.dead || !s.fired) return false;
  unsigned long t = now_us - s.fired_us;
  return t >= RISE_US && t < RISE_US + s.high_us;
}

void pinMode(pin_size_t, PinMode) {}

void digitalWrite(pin_size_t pin, PinStatus v) {
  int i = which(pin, TRIG);
  if (i < 0) return;
  Sensor &s = S[i];
  if (s.trig && v == LOW && !echo_high(s)) {   // a busy sensor ignores a new pulse
    s.fired = true;
    s.fired_us = now_us;
  }
  s.trig = v == HIGH;
}

PinStatus digitalRead(pin_size_t pin) {
  now_us += 1;
  int i = which(pin, ECHO);
  return (i >= 0 && echo_high(S[i])) ? HIGH : LOW;
}

unsigned long micros() { return now_us += 1; }
unsigned long millis() { now_us += 1; return now_us / 1000; }
void delayMicroseconds(unsigned int us) { now_us += us; }

static size_t put(const char *s) {
  for (const char *c = s; *c; c++) {
    line += *c;
    if (*c == '\n') {
      printf("%lu\t%s", now_us / 1000, line.c_str());
      line.clear();
    }
  }
  return strlen(s);
}

void HardwareSerial::begin(unsigned long) {}
int HardwareSerial::available() {
  int n = 0;
  for (size_t k = key_i; k < keys.size() && keys[k].first <= now_us; k++) n++;
  return n;
}
int HardwareSerial::read() { return available() ? keys[key_i++].second : -1; }
size_t HardwareSerial::print(const __FlashStringHelper *s) { return put(reinterpret_cast<const char *>(s)); }
size_t HardwareSerial::print(const char s[]) { return put(s); }
size_t HardwareSerial::print(char c) { char b[2] = {c, 0}; return put(b); }
size_t HardwareSerial::print(int n, int) { return print((long)n); }
size_t HardwareSerial::print(unsigned int n, int) { return print((unsigned long)n); }
size_t HardwareSerial::print(long n, int) { char b[24]; snprintf(b, sizeof b, "%ld", n); return put(b); }
size_t HardwareSerial::print(unsigned long n, int) { char b[24]; snprintf(b, sizeof b, "%lu", n); return put(b); }
size_t HardwareSerial::println() { return put("\r\n"); }   // Arduino ends a line with CR LF
size_t HardwareSerial::println(const __FlashStringHelper *s) { return print(s) + println(); }
size_t HardwareSerial::println(const char s[]) { return print(s) + println(); }
size_t HardwareSerial::println(char c) { return print(c) + println(); }
size_t HardwareSerial::println(int n, int b) { return print(n, b) + println(); }
size_t HardwareSerial::println(unsigned int n, int b) { return print(n, b) + println(); }
size_t HardwareSerial::println(long n, int b) { return print(n, b) + println(); }
size_t HardwareSerial::println(unsigned long n, int b) { return print(n, b) + println(); }

int main(int argc, char **argv) {
  if (argc < 5) {
    fprintf(stderr, "sim SECONDS L C R [MS:TEXT ...]\n");
    return 2;
  }
  double seconds = atof(argv[1]);
  for (int i = 0; i < 3; i++) {
    const char *a = argv[2 + i];
    if (!strcmp(a, "dead")) S[i].dead = true;
    else if (!strcmp(a, "stuck")) S[i].stuck = true;
    else S[i].high_us = strtoul(a, 0, 10);
  }
  for (int k = 5; k < argc; k++) {
    char *colon = strchr(argv[k], ':');
    if (!colon) continue;
    unsigned long t = strtoul(argv[k], 0, 10) * 1000UL;
    for (const char *c = colon + 1; *c; c++) {
      if (c[0] == '\\' && c[1] == 'n') {
        keys.push_back(std::make_pair(t, '\n'));
        c++;
      } else {
        keys.push_back(std::make_pair(t, *c));
      }
    }
  }
  setup();
  while (now_us < seconds * 1e6) loop();
  return 0;
}
