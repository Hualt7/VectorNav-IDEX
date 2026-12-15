// Arduino.h stand-in: just enough of the Arduino API (as in the megaAVR core of the Nano Every) to build
// firmware/vn_low/vn_low.ino on a PC with g++. Declarations only. sim.cpp gives them a made-up clock,
// made-up sensors and a made-up serial port.
#pragma once
#include <stddef.h>
#include <stdint.h>

typedef uint8_t byte;
typedef uint8_t pin_size_t;
typedef enum { LOW = 0, HIGH = 1, CHANGE = 2, FALLING = 3, RISING = 4 } PinStatus;
typedef enum { INPUT = 0x0, OUTPUT = 0x1, INPUT_PULLUP = 0x2, INPUT_PULLDOWN = 0x3 } PinMode;

class __FlashStringHelper;
#define F(s) (reinterpret_cast<const __FlashStringHelper *>(s))
#define DEC 10

void pinMode(pin_size_t pin, PinMode mode);
void digitalWrite(pin_size_t pin, PinStatus val);
PinStatus digitalRead(pin_size_t pin);
unsigned long micros();
unsigned long millis();
void delayMicroseconds(unsigned int us);

class HardwareSerial {
 public:
  void begin(unsigned long baud);
  int available();
  int read();
  size_t print(const __FlashStringHelper *s);
  size_t print(const char s[]);
  size_t print(char c);
  size_t print(int n, int base = DEC);
  size_t print(unsigned int n, int base = DEC);
  size_t print(long n, int base = DEC);
  size_t print(unsigned long n, int base = DEC);
  size_t println(const __FlashStringHelper *s);
  size_t println(const char s[]);
  size_t println(char c);
  size_t println(int n, int base = DEC);
  size_t println(unsigned int n, int base = DEC);
  size_t println(long n, int base = DEC);
  size_t println(unsigned long n, int base = DEC);
  size_t println();
};
extern HardwareSerial Serial;
