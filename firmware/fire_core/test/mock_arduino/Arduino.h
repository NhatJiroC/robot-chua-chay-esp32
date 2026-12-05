#pragma once
// Arduino.h gia cho test tren PC (test_sensors_real_mq.cpp). Chi du ham ma sensors_real.h dung.
// Mo hinh ADC ESP32: 12 bit; 0 dB toi ~950 mV, 11 dB toi ~3100 mV; "vung chet" o day thang
// (0 dB ~ 60 mV, 11 dB ~ 140 mV) doc ra so tho 0; ham millivolt hieu chuan tra ve it nhat
// khoang offset cua thang (giong esp_adc_cal: so tho 0 -> ~75 / ~142 mV).
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

#define IRAM_ATTR
#define INPUT 0
#define OUTPUT 1
#define LOW 0
#define HIGH 1
#define CHANGE 3

typedef enum { ADC_0db = 0, ADC_2_5db = 1, ADC_6db = 2, ADC_11db = 3 } adc_attenuation_t;

namespace mock {
extern uint32_t now_ms, now_us;
extern double v35;                 // dien ap that tai GPIO35 (V)
extern double echo_v35;            // dien ap GPIO35 khi ECHO dang cao (mo phong xung lot vao)
extern bool echo_high;             // ECHO dang o muc cao
extern int att35;                  // do suy giam hien tai cua GPIO35
extern int reads_while_echo;       // so lan doc GPIO35 trong luc ECHO cao
extern int flame_raw;
}

inline uint32_t millis() { return mock::now_ms; }
inline uint32_t micros() { return mock::now_us; }
inline void delayMicroseconds(unsigned) {}
inline void pinMode(int, int) {}
inline void digitalWrite(int, int) {}
inline void analogReadResolution(int) {}
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void analogSetPinAttenuation(int pin, adc_attenuation_t a) { if (pin == 35) mock::att35 = (int)a; }

inline double mock_v35() {
  if (mock::echo_high) { ++mock::reads_while_echo; return mock::echo_v35; }
  return mock::v35;
}
inline int analogRead(int pin) {
  if (pin != 35) return mock::flame_raw;
  const double v = mock_v35() * 1000.0;
  const double off = mock::att35 == ADC_0db ? 60 : 140, top = mock::att35 == ADC_0db ? 950 : 3100;
  const double r = (v - off) / (top - off) * 4095.0;
  return r <= 0 ? 0 : (r >= 4095 ? 4095 : (int)r);
}
inline uint32_t analogReadMilliVolts(int pin) {
  const int raw = analogRead(pin);
  const double off = mock::att35 == ADC_0db ? 75 : 142, top = mock::att35 == ADC_0db ? 950 : 3100;
  return (uint32_t)(off + raw / 4095.0 * (top - off));
}
