#pragma once
// actuators.h — Đưa lệnh của fire_core ra motor, servo, bơm THẬT (chỉ dùng trên ESP32).
//
// Mặc định TẮT. Chỉ bật khi laptop gửi "H ON" và đang nhận đều dòng cảm biến "S".
// Mất dòng S quá linkTimeoutMs (200 ms) -> tắt hết tải ngay, kể cả đang giữa nhịp phun.
//
// Lệnh "H ..." (có mã kiểm tra *XX như các dòng khác):
//   H ON | H OFF                 bật / tắt toàn bộ tải thật
//   H MASK <0..31>               bit 1 motor, bit 2 hai servo, bit 4 bom, bit 8 chi pan, bit 16 coi
//                               mask 23 = motor + hai servo + bom + coi bip ngan
//                               mask 9 = MOTOR + PAN, khoa tilt va bom
//   H PAN 0|1                    cho phép servo pan (chân theo H PINS). Mặc định 0: CHƯA rõ loại servo
//   H MAP <swap> <invL> <invR>   đổi kênh A/B thành trái/phải, đảo chiều từng bên (0/1)
//   H PWMMAX <0..255>            giới hạn PWM bánh (mặc định 200)
//   H DRY <ms>                   bơm chạy khô: mỗi nhịp bơm thật tối đa <ms> (mặc định 300; 0 = không giới hạn, khi có nước)
//   H TRIM <panDeg> <tiltDeg>    bù lệch tâm servo
//   H LIM <panDeg> <tiltDeg>     giới hạn góc thật của cụm pan/tilt (mặc định 30 / 15)
//   H SIGN <pan> <tilt>          1 hoặc -1: đảo chiều servo nếu lắp ngược
//   H PINS <panGPIO> <tiltGPIO>  chỉ cặp 13/14 hoặc 14/13; chỉ khi OFF
//   H CAL <P|T> <centerUs> <usPerDeg> <homeDeg> <minUs> <maxUs>  cấu hình từng trục, chỉ khi OFF
//   H FIX <panDeg>               góc lắp cố định khi pan tắt, chỉ khi OFF
//   H SERVO <P|T> <us> <ms>      thử riêng một servo <=3s, mask=2 và MANUAL; motor/bơm khóa
//   H JOGWIN <us>                V5.26: vùng H SERVO quanh tâm CAL, 60..900 us (mặc định 60 ≈ ±5°), chỉ khi OFF.
//                                Dùng cho công cụ dạy servo bằng tay cầm (day_servo.py); vẫn kẹp trong minUs..maxUs.
//   H PTAP <us> <ms>            pan tay: 1444..1556 us, toi da 200 ms; 0 0 = ngat xung
//   H THOLD 0|1                 tilt MANUAL nhan-tha (chi cau hinh khi OFF)
//   H TTAP <us> <ms>            tilt tay: cung gioi han PTAP; can THOLD 1
//                               mask 2 dành cho hiệu chuẩn, không tự bật servo khi H ON
//   H JOG <A|B> <ms>             chạy kênh A hoặc B tiến PWM 150 trong <ms> (chỉ khi lõi ở MANUAL) để xem bánh nào quay
// ESP32 trả "K H... 1|0" và mỗi 100 ms gửi:
//   P <ms> <hw> <link> <pwmA> <pwmB> <panUs> <tiltUs> <pump> <pumpMsTotal> <jog>
//     pwmA/pwmB có dấu (dương = tiến), panUs/tiltUs = 0 khi không phát xung.

#include <Arduino.h>
#include "fire_core.h"
#include "hil_node.h"
#include "servo_geometry.h"
#include "quiet_buzzer.h"

namespace act {

// Chân theo robot_all_test
static const int PWMA = 18, AIN1 = 21, AIN2 = 22, PWMB = 19, BIN1 = 23, BIN2 = 25, STBY = 26;
static const int PUMP = 17;
static const int BUZZER = 27;  // MH-FMD: LOW sounds, HIGH silent
static constexpr float OBSTACLE_ALARM_CM = 10.0f;
static const int CH_PAN = 0, CH_TILT = 1, CH_A = 4, CH_B = 5;  // servo timer 0, motor timer 2 (như robot_all_test)

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
inline bool pwmAttach(int pin, int ch, uint32_t f, uint8_t b) { return ledcAttachChannel(pin, f, b, ch); }
inline void pwmWrite(int pin, int, uint32_t d) { ledcWrite(pin, d); }
inline void pwmDetach(int pin, int) { ledcDetach(pin); }
#else
inline bool pwmAttach(int pin, int ch, uint32_t f, uint8_t b) { if (ledcSetup(ch, f, b) <= 0) return false; ledcAttachPin(pin, ch); return true; }
inline void pwmWrite(int, int ch, uint32_t d) { ledcWrite(ch, d); }
inline void pwmDetach(int pin, int) { ledcDetachPin(pin); }
#endif

class Actuators {
 public:
  bool hwOn = false, panEnabled = false, swapLR = false, invL = false, invR = false;
  // Wiring observed on the robot; H PINS can select the alternate harness.
  int panPin = 13, tiltPin = 14;
  uint8_t outputMask = 7;
  int pwmMax = 200; uint32_t dryMaxMs = 300, linkTimeoutMs = 200;
  float panTrim = 0, tiltTrim = 0, panLim = 30, tiltLim = 15; int panSign = 1, tiltSign = 1;
  fc::ServoAxis panCal, tiltCal;
  float panFixedDeg = 0;
  char servoJogAxis = 0; int servoJogUs = 1500; uint32_t servoJogUntil = 0; long servoJogWinUs = 60;
  int panTapUs = 0; uint32_t panTapUntil = 0;
  bool tiltHold = false;
  int tiltTapUs = 0; uint32_t tiltTapUntil = 0;
  fc::QuietBuzzer buzzer;
  uint8_t buzzerAlarm = 0;  // bit value 1: confirmed fire; bit value 2: near obstacle
  // trạng thái thật đang xuất
  int outA = 0, outB = 0, panUs = 0, tiltUs = 0; bool pumpOut = false; uint32_t pumpMsTotal = 0;
  char jogCh = 0; uint32_t jogUntil = 0;

  Actuators() { tiltCal.homeDeg = -10; tiltCal.limitDeg = 15; }
  fc::ServoAxis axis(bool pan) const {
    fc::ServoAxis a = pan ? panCal : tiltCal;
    a.trimDeg = pan ? panTrim : tiltTrim; a.sign = pan ? panSign : tiltSign;
    a.limitDeg = pan ? panLim : tiltLim;
    return a;
  }

  void begin() {
    pinMode(BUZZER, OUTPUT); digitalWrite(BUZZER, HIGH);
    pinMode(STBY, OUTPUT); digitalWrite(STBY, LOW);
    pinMode(PUMP, OUTPUT); digitalWrite(PUMP, LOW);
    for (int p : {AIN1, AIN2, BIN1, BIN2}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
    pinMode(PWMA, OUTPUT); digitalWrite(PWMA, LOW); pinMode(PWMB, OUTPUT); digitalWrite(PWMB, LOW);
    pinMode(panPin, OUTPUT); digitalWrite(panPin, LOW);
    pinMode(tiltPin, OUTPUT); digitalWrite(tiltPin, LOW);
  }

  // Tắt mọi tải (gọi được bất cứ lúc nào).
  void allOff() {
    buzzer.off(); buzzerAlarm = 0; digitalWrite(BUZZER, HIGH);
    digitalWrite(PUMP, LOW); pumpOut = false;
    digitalWrite(STBY, LOW);
    if (motorAttached) { pwmWrite(PWMA, CH_A, 0); pwmWrite(PWMB, CH_B, 0); pwmDetach(PWMA, CH_A); pwmDetach(PWMB, CH_B); motorAttached = false; }
    digitalWrite(PWMA, LOW); digitalWrite(PWMB, LOW);
    digitalWrite(AIN1, LOW); digitalWrite(AIN2, LOW); digitalWrite(BIN1, LOW); digitalWrite(BIN2, LOW);
    outA = outB = 0;
    servoOff(true); servoOff(false);
    jogCh = 0;
    servoJogAxis = 0;
    panTapUs = 0;
    tiltTapUs = 0;
  }

  // Lệnh H (đã bỏ mã kiểm tra). Trả độ dài phản hồi.
  int command(char* line, uint32_t now, const fc::Output& o, char* reply, unsigned n) {
    char w[8] = {0}; long a = 0, b = 0, c = 0; float fa = 0, fb = 0;
    bool ok = true;
    if (sscanf(line, "H %7s", w) != 1) ok = false;
    else if (!strcmp(w, "ON")) { hwOn = true; }
    else if (!strcmp(w, "OFF")) { hwOn = false; allOff(); }
    else if (!strcmp(w, "MASK") && sscanf(line, "H MASK %ld", &a) == 1 && a >= 0 && a <= 31) {
      allOff(); outputMask = (uint8_t)a;
    }
    else if (!strcmp(w, "BZCHECK")) { ok = !hwOn && fc::quietBuzzerSelfTest(); }
    else if (!strcmp(w, "PAN") && sscanf(line, "H PAN %ld", &a) == 1) { panTapUs = 0; panEnabled = a != 0; if (!panEnabled) servoOff(true); }
    else if (!strcmp(w, "PTAP")) {
      ok = sscanf(line, "H PTAP %ld %ld", &a, &b) == 2;
      if (ok && a == 0 && b == 0) { panTapUs = 0; servoOff(true); }
      else {
        ok = ok && hwOn && !panEnabled && outputMask != 2 && (outputMask & (2 | 8)) &&
             o.state == fc::ST_MANUAL && !o.pump && a >= 1444 && a <= 1556 && b >= 20 && b <= 200;
        if (ok) { panTapUs = (int)a; panTapUntil = now + (uint32_t)b; }
      }
    }
    else if (!strcmp(w, "THOLD")) {
      ok = !hwOn && sscanf(line, "H THOLD %ld", &a) == 1 && (a == 0 || a == 1);
      if (ok) { tiltHold = a != 0; tiltTapUs = 0; servoOff(false); }
    }
    else if (!strcmp(w, "TTAP")) {
      ok = sscanf(line, "H TTAP %ld %ld", &a, &b) == 2;
      if (ok && a == 0 && b == 0) { tiltTapUs = 0; servoOff(false); }
      else {
        ok = ok && hwOn && tiltHold && outputMask != 2 && (outputMask & 2) &&
             o.state == fc::ST_MANUAL && !o.pump && a >= 1444 && a <= 1556 && b >= 20 && b <= 200;
        if (ok) { tiltTapUs = (int)a; tiltTapUntil = now + (uint32_t)b; }
      }
    }
    else if (!strcmp(w, "MAP") && sscanf(line, "H MAP %ld %ld %ld", &a, &b, &c) == 3) { swapLR = a; invL = b; invR = c; }
    else if (!strcmp(w, "PWMMAX") && sscanf(line, "H PWMMAX %ld", &a) == 1 && a >= 0 && a <= 255) { pwmMax = (int)a; }
    else if (!strcmp(w, "DRY") && sscanf(line, "H DRY %ld", &a) == 1 && a >= 0) { dryMaxMs = (uint32_t)a; }
    else if (!strcmp(w, "TRIM") && sscanf(line, "H TRIM %f %f", &fa, &fb) == 2 && isfinite(fa) && isfinite(fb) && fabsf(fa) <= panLim && fabsf(fb) <= tiltLim) { panTrim = fa; tiltTrim = fb; }
    else if (!strcmp(w, "LIM") && sscanf(line, "H LIM %f %f", &fa, &fb) == 2 && fa >= 0 && fa <= 80 && fb >= 0 && fb <= 45) { panLim = fa; tiltLim = fb; }
    else if (!strcmp(w, "SIGN") && sscanf(line, "H SIGN %ld %ld", &a, &b) == 2 && (a == 1 || a == -1) && (b == 1 || b == -1)) { panSign = (int)a; tiltSign = (int)b; }
    else if (!strcmp(w, "PINS")) {
      ok = !hwOn && sscanf(line, "H PINS %ld %ld", &a, &b) == 2 &&
           ((a == 13 && b == 14) || (a == 14 && b == 13));
      if (ok) { allOff(); panPin = (int)a; tiltPin = (int)b; }
    }
    else if (!strcmp(w, "CAL")) {
      char ch = 0; fc::ServoAxis next;
      ok = !hwOn && sscanf(line, "H CAL %c %f %f %f %d %d", &ch, &next.centerUs, &next.usPerDeg,
                          &next.homeDeg, &next.minUs, &next.maxUs) == 6 && (ch == 'P' || ch == 'T');
      if (ok) {
        next.limitDeg = ch == 'P' ? panLim : tiltLim;
        next.trimDeg = ch == 'P' ? panTrim : tiltTrim; next.sign = ch == 'P' ? panSign : tiltSign;
        ok = next.valid(); if (ok) (ch == 'P' ? panCal : tiltCal) = next;
      }
    }
    else if (!strcmp(w, "FIX") && sscanf(line, "H FIX %f", &fa) == 1 && !hwOn && isfinite(fa) && fabsf(fa) <= 90) { panFixedDeg = fa; }
    else if (!strcmp(w, "SERVO")) {
      char ch = 0;
      ok = sscanf(line, "H SERVO %c %ld %ld", &ch, &a, &b) == 3 && (ch == 'P' || ch == 'T') &&
           hwOn && outputMask == 2 && o.state == fc::ST_MANUAL && !o.left && !o.right && !o.pump && b > 0 && b <= 3000;
      if (ok) {
        const fc::ServoAxis cal = axis(ch == 'P');
        // First probe is restricted to roughly +/-5 nominal degrees around centre.
        ok = a >= cal.minUs && a <= cal.maxUs && fabsf(a - cal.centerUs) <= servoJogWinUs;
        if (ok) { servoJogAxis = ch; servoJogUs = (int)a; servoJogUntil = now + (uint32_t)b; }
      }
    }
    else if (!strcmp(w, "JOGWIN") && sscanf(line, "H JOGWIN %ld", &a) == 1 && !hwOn && a >= 60 && a <= 900) { servoJogWinUs = a; }
    else if (!strcmp(w, "JOG")) {
      char ch = 0;
      ok = sscanf(line, "H JOG %c %ld", &ch, &a) == 2 && (ch == 'A' || ch == 'B') && a > 0 && a <= 3000 &&
           hwOn && o.state == fc::ST_MANUAL && !o.left && !o.right;
      if (ok) { jogCh = ch; jogUntil = now + (uint32_t)a; }
    } else ok = false;
    return fc::HilNode::seal(reply, n, snprintf(reply, n, "K H%s %d", w, ok ? 1 : 0));
  }

  // Gọi mỗi chu kỳ sau core.step().
  // fixedNozzle (V5.27): vòi cố định, ngắm bằng thân -> bơm AUTO không cần mốc và không cần nhóm servo; servo vẫn
  // chỉ phát xung ở AUTO khi có mốc (mountReady), nên với vòi cố định hai servo đứng yên suốt AUTO.
  void apply(const fc::Output& o, uint32_t now, bool linkOk, uint32_t dt, bool mountReady, bool fixedNozzle = false) {
    // Mất S quá linkTimeoutMs: CHỐT tải tắt (12/11/2026). Trước đây chỉ tắt chân ra nên khi S quay lại
    // (vd. Wi-Fi chập chờn 300 ms) tải tự chạy tiếp. Giờ phải "H ON" lại có ý.
    if (hwOn && !linkOk) hwOn = false;
    if (!hwOn || !linkOk || o.state == fc::ST_ESTOP) { if (outA || outB || pumpOut || panUs || tiltUs || jogCh || servoJogAxis || panTapUs || tiltTapUs || buzzer.on || buzzerAlarm) allOff(); return; }
    const bool fireAlarm = o.votes >= 2 && !o.camVeto;
    const bool obstacleAlarm = o.sonarValid && o.sonarCm > 0 && o.sonarCm <= OBSTACLE_ALARM_CM;
    buzzerAlarm = (outputMask & 16) ? (fireAlarm ? 1 : 0) | (obstacleAlarm ? 2 : 0) : 0;
    const bool sound = buzzer.step(now, (outputMask & 16) != 0, buzzerAlarm != 0);
    digitalWrite(BUZZER, sound ? LOW : HIGH);
    if (outputMask == 2) {
      // Calibration: never drive motor/pump; keep the other servo detached.
      digitalWrite(STBY, LOW); digitalWrite(PUMP, LOW); pumpOut = false; outA = outB = 0;
      if (servoJogAxis && (int32_t)(now - servoJogUntil) < 0 && o.state == fc::ST_MANUAL) {
        const bool pan = servoJogAxis == 'P'; servoOff(!pan); servoPulse(pan, servoJogUs);
      } else { servoJogAxis = 0; servoOff(true); servoOff(false); }
      return;
    }
    // --- bánh
    int L = o.left, R = o.right;
    if (invL) L = -L;
    if (invR) R = -R;
    int A = swapLR ? R : L, B = swapLR ? L : R;
    if (jogCh) {
      if ((int32_t)(now - jogUntil) >= 0 || o.state != fc::ST_MANUAL) jogCh = 0;
      else { A = jogCh == 'A' ? 150 : 0; B = jogCh == 'B' ? 150 : 0; }
    }
    A = clampPwm(A); B = clampPwm(B);
    if (!(outputMask & 1)) A = B = 0;
    if ((A || B) && !motorAttached) {
      const bool okA = pwmAttach(PWMA, CH_A, 20000, 8);
      const bool okB = pwmAttach(PWMB, CH_B, 20000, 8);
      motorAttached = okA && okB;
      if (!motorAttached) {
        if (okA) pwmDetach(PWMA, CH_A);
        if (okB) pwmDetach(PWMB, CH_B);
        digitalWrite(STBY, LOW);
        digitalWrite(PWMA, LOW); digitalWrite(PWMB, LOW);
      }
    }
    if (motorAttached) {
      digitalWrite(AIN1, A > 0 ? HIGH : LOW); digitalWrite(AIN2, A < 0 ? HIGH : LOW);
      digitalWrite(BIN1, B > 0 ? HIGH : LOW); digitalWrite(BIN2, B < 0 ? HIGH : LOW);
      pwmWrite(PWMA, CH_A, (uint32_t)abs(A)); pwmWrite(PWMB, CH_B, (uint32_t)abs(B));
      digitalWrite(STBY, (A || B) ? HIGH : LOW);
    }
    outA = motorAttached ? A : 0; outB = motorAttached ? B : 0;
    // --- servo (góc lõi đã đổi từ từ 120°/s; ở đây chỉ giới hạn hành trình thật)
    if (tiltTapUs && (o.state != fc::ST_MANUAL || o.pump || (int32_t)(now - tiltTapUntil) >= 0)) tiltTapUs = 0;
    if ((outputMask & 2) && tiltHold && o.state == fc::ST_MANUAL) {
      if (tiltTapUs) servoPulse(false, tiltTapUs); else servoOff(false);
    } else if ((outputMask & 2) && (o.state == fc::ST_MANUAL || mountReady)) {
      servoPulse(false, axis(false).pulseAtAngle(o.tiltDeg));
    } else servoOff(false);
    if (panTapUs && (o.state != fc::ST_MANUAL || o.pump || (int32_t)(now - panTapUntil) >= 0)) panTapUs = 0;
    if ((outputMask & (2 | 8)) && panEnabled) servoPulse(true, axis(true).pulseAtAngle(o.panDeg));
    else if ((outputMask & (2 | 8)) && panTapUs) servoPulse(true, panTapUs);
    else servoOff(true);
    // --- bơm (chạy khô: cắt sau dryMaxMs kể từ đầu mỗi nhịp)
    if (o.pump && !pumpPrev) pumpStart = now;
    pumpPrev = o.pump;
    const bool p = (outputMask & 4) && o.pump &&
                   (o.state == fc::ST_MANUAL || fixedNozzle || (mountReady && (outputMask & 2))) &&
                   (dryMaxMs == 0 || now - pumpStart < dryMaxMs);
    digitalWrite(PUMP, p ? HIGH : LOW); pumpOut = p;
    if (p) pumpMsTotal += dt;
  }

  int report(uint32_t now, bool linkOk, char* buf, unsigned n) {
    return fc::HilNode::seal(buf, n, snprintf(buf, n, "P %lu %d %d %d %d %d %d %d %lu %c %u %d %d %d %d %u %lu",
        (unsigned long)now, hwOn ? 1 : 0, linkOk ? 1 : 0, outA, outB, panUs, tiltUs, pumpOut ? 1 : 0,
        (unsigned long)pumpMsTotal, jogCh ? jogCh : '-', (unsigned)outputMask, motorAttached ? 1 : 0, panPin, tiltPin,
        buzzer.on ? 1 : 0, (unsigned)buzzerAlarm, (unsigned long)buzzer.count));
  }

 private:
  bool motorAttached = false, panAttached = false, tiltAttached = false, pumpPrev = false;
  uint32_t pumpStart = 0;

  int clampPwm(int v) const { return v > pwmMax ? pwmMax : (v < -pwmMax ? -pwmMax : v); }

  void servoPulse(bool pan, int us) {
    const int pin = pan ? panPin : tiltPin, ch = pan ? CH_PAN : CH_TILT;
    bool& att = pan ? panAttached : tiltAttached;
    if (!att) { att = pwmAttach(pin, ch, 50, 16); if (!att) return; }
    pwmWrite(pin, ch, ((uint32_t)us * 65536UL + 10000UL) / 20000UL);
    (pan ? panUs : tiltUs) = us;
  }
  void servoOff(bool pan) {
    const int pin = pan ? panPin : tiltPin, ch = pan ? CH_PAN : CH_TILT;
    bool& att = pan ? panAttached : tiltAttached;
    if (att) { pwmWrite(pin, ch, 0); pwmDetach(pin, ch); att = false; }
    pinMode(pin, OUTPUT); digitalWrite(pin, LOW);
    (pan ? panUs : tiltUs) = 0;
  }
};

}  // namespace act
