#pragma once
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295769236907684886f
#endif
#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.295779513082320876798154814105f
#endif
extern uint32_t fakeNow;
inline uint32_t millis() { return fakeNow; }
inline uint32_t micros() { return fakeNow * 1000U; }
inline void delay(uint32_t ms) { fakeNow+=ms; }
inline void delayMicroseconds(uint32_t) {}
using portMUX_TYPE=int;
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(x) ((void)0)
#define portEXIT_CRITICAL(x) ((void)0)
#define SERIAL_8N1 0
struct HardwareSerial {
  HardwareSerial(int) {}
  void begin(uint32_t,int,int,int) {}
  void flush() {}
  int read() { return -1; }
  size_t write(const uint8_t *,size_t n) { return n; }
};
struct Console {
  template<typename... T> void printf(const char *,T...) {}
  void print(const char *) {}
  void println() {}
  void println(const char *) {}
  int available() { return 0; }
  int read() { return -1; }
};
extern Console Serial;
