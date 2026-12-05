#pragma once
// sensors_real.h — Đọc cảm biến THẬT trên ESP32 chính trong chế độ HIL và gửi về laptop
// bằng dòng "R" (có mã kiểm tra). Khi app xe chọn LOCAL_SONAR, lõi dùng lần phát TRIG
// gốc của HC-SR04. Môi trường HIL vẫn chọn riêng từng cảm biến qua dòng S.
//
// Không điều khiển tải nào. Mặc định TẮT (không gửi R) cho tới khi nhận "H SENS <ms>".
//
// Lệnh (đã cắt "*XX"):
//   H SENS <ms>   gửi dòng R mỗi <ms> (20..1000); 0 = tắt.        -> K HSENS 1|0
//   H SENS BASE   lấy lại nền MQ-2 (chỉ khi đã làm nóng xong).     -> K HSENSBASE 1|0
// Dòng gửi:
//   R <ms> <adcL> <adcM> <adcR> <mqRaw> <mqFilt> <mqBase> <mqState> <sonarOk> <sonarCm> <mqMv> <mqAtt> <mqWarmS> <mqLost> <noTargetPulse> <pulseUs>*XX
//     mqRaw/mqFilt/mqBase: MILLIVOLT tại GPIO35 (đã hiệu chuẩn eFuse) khi mqMv = 1.
//       Bản cũ có thể thiếu phần mở rộng MQ hoặc hai trường dạng xung siêu âm.
//     noTargetPulse: 1 khi thu đủ xung dài báo ngoài tầm. pulseUs bằng 0 khi không thu được cặp cạnh đúng hạn.
//     mqState: 1 đang làm nóng, 2 đang lấy nền, 3 sẵn sàng
//     mqAtt: độ suy giảm ADC của lần đọc MQ-2 gần nhất (0 hoặc 11 dB)
//     mqWarmS: số giây làm nóng còn lại (0 khi đã xong)
//     mqLost: 1 khi số ADC thô ở 0 dB ~0 liên tục >= 3 s: dưới ngưỡng đo của ESP32. Với module trên xe đây là
//       mức BÌNH THƯỜNG trong không khí sạch (đo 11/11/2026: sạch ~0 V, xả gas lên ~250 mV), nên chỉ là
//       thông tin; không phân biệt được với hở dây AO -> thử bằng gas trước khi chạy.
//
// Chân (Arduino15/sketches/robot_all_test/README.md):
//   lửa AO trái GPIO39, giữa GPIO36, phải GPIO34 (VCC 3V3, AO giảm khi có lửa)
//   MQ-2 AO -> 10k -> GPIO35, GPIO35 -> 10k+2k -> GND (VCC 5 V)
//   HC-SR04 TRIG GPIO32, ECHO GPIO33 qua chia áp 1k+470R / 2k
// MQ-2 (sửa 11/11/2026 theo số đo trên xe):
//   * Trong không khí sạch module này cho AO rất thấp; ở 11 dB, ADC ESP32 không thấy dưới ~0,1 V nên
//     đọc ra 0. Vì vậy đọc millivolt ở 0 dB (thang ~0..950 mV), lên cao thì tự đổi sang 11 dB.
//   * Không đọc MQ-2 khi siêu âm đang chờ echo (trên xe đã thấy xung trùng nhịp siêu âm 300 ms).
//   * Làm nóng 120 s tính từ lúc ESP32 khởi động (trong không khí sạch module này dưới ngưỡng đo, nên
//     không nhận ra được lúc MQ-2 có điện).
//   * Lấy nền: 100 mẫu (mỗi mẫu TB 8 lần đọc, mỗi ~50 ms); nhận nếu độ rộng <= 100 mV. Nền ở đáy thang
//     (~75 mV, chân ~0 V) là hợp lệ: khói được bắt bằng phần TĂNG lên trên nền.
//     và còn khoảng trống phía trên.
// LƯU Ý: nền lấy khi motor/bơm đang chạy có thể lệch (sụt áp 5 V). Laptop nên giữ tải TẮT
// trong 5 s lấy nền; số đo vẫn chỉ là tương đối, không phải ppm.

#include <Arduino.h>
#include "soc/gpio_reg.h"
#include "hil_node.h"

namespace sr {

class RealSensors {
 public:
  static const int PIN_FLAME_L = 39, PIN_FLAME_M = 36, PIN_FLAME_R = 34;
  static const int PIN_MQ2 = 35, PIN_TRIG = 32, PIN_ECHO = 33;
  static const uint32_t MQ2_WARMUP_MS = 120000, SONAR_PERIOD_MS = 60, SONAR_TIMEOUT_US = 25000;
  // Một số HC-SR04 trả ECHO cao khoảng 38 ms khi không bắt được vật (datasheet Elecrow).
  static const uint32_t NUMERIC_CYCLE_US = 30000, NO_TARGET_RISE_US = 2000;
  static const uint32_t NO_TARGET_MIN_US = 36000, NO_TARGET_MAX_US = 40000, CYCLE_TIMEOUT_US = 45000;
  static const int MQ_MIN_CNT = 3;         // số ADC thô ở 0 dB dưới mức này = không có tín hiệu (mất nguồn/dây AO)
  static const int MQ_0DB_MAX_MV = 850;    // 0 dB gần bão hòa (~950 mV) -> đọc bằng 11 dB
  static const int MQ_11DB_BACK_MV = 700;  // từ 11 dB về 0 dB khi xuống dưới mức này (trễ để khỏi nhảy)
  static const int MQ_CAL_SPAN_MV = 100, MQ_TOP_MV = 3000;
  static const uint32_t MQ_LOST_MS = 3000;

  void begin(uint32_t now) {
    analogReadResolution(12);
    const int ain[] = {PIN_FLAME_L, PIN_FLAME_M, PIN_FLAME_R, PIN_MQ2};
    for (int p : ain) { pinMode(p, INPUT); analogSetPinAttenuation(p, ADC_11db); }
    pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW);
    pinMode(PIN_ECHO, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_ECHO), echoIsr, CHANGE);
    boot_ = now;
    mqState_ = 1;
    warmFrom_ = now ? now : 1;             // làm nóng tính từ lúc khởi động
  }

  // Trả số byte phản hồi (0 nếu không phải lệnh H SENS). line đã cắt mã kiểm tra.
  int command(const char* line, uint32_t now, char* reply, unsigned n) {
    if (strncmp(line, "H SENS", 6) != 0 || (line[6] != ' ' && line[6] != 0)) return 0;
    const char* a = line + 6;
    while (*a == ' ') ++a;
    if (!strcmp(a, "BASE")) {
      const bool ok = mqState_ != 1;   // đã làm nóng xong
      if (ok) startCal();
      return fc::HilNode::seal(reply, n, snprintf(reply, n, "K HSENSBASE %d", ok ? 1 : 0));
    }
    char* end = 0;
    const long ms = strtol(a, &end, 10);
    const bool ok = end != a && *end == 0 && (ms == 0 || (ms >= 20 && ms <= 1000));
    if (ok) { periodMs_ = (uint32_t)ms; lastReport_ = now; }
    return fc::HilNode::seal(reply, n, snprintf(reply, n, "K HSENS %d", ok ? 1 : 0));
  }

  bool enabled() const { return periodMs_ != 0; }
  const fc::TimedSonar& sonar() const { return sonar_; }

  // Gọi mỗi vòng loop(); không chặn (đọc ADC ~ vài chục µs mỗi lần).
  void tick(uint32_t now) {
    if (now - lastFlame_ >= 20) {
      lastFlame_ = now;
      const int pins[3] = {PIN_FLAME_L, PIN_FLAME_M, PIN_FLAME_R};
      for (int i = 0; i < 3; ++i) {
        uint32_t s = 0;
        for (int k = 0; k < 4; ++k) s += analogRead(pins[i]);
        flame_[i] = (uint16_t)(s / 4);
      }
    }
    // Đọc MQ-2 trước khi phát siêu âm, không đọc khi đang chờ echo (ECHO có thể lên cao).
    if (now - lastMq_ >= 50 && !waiting_) { lastMq_ = now; readMq(now); }
    sonarTick(now);
  }

  // Thời gian làm nóng MQ-2 còn lại (giây); 0 khi xong.
  unsigned mqWarmLeftS(uint32_t now) const {
    if (mqState_ != 1) return 0;
    const uint32_t d = now - warmFrom_;
    return d >= MQ2_WARMUP_MS ? 0 : (unsigned)((MQ2_WARMUP_MS - d + 999) / 1000);
  }

  // Dòng R khi đến hạn; 0 nếu chưa.
  int report(uint32_t now, char* buf, unsigned n) {
    if (!periodMs_ || now - lastReport_ < periodMs_) return 0;
    lastReport_ = now;
    return fc::HilNode::seal(buf, n, snprintf(buf, n, "R %lu %u %u %u %d %d %d %d %d %.1f 1 %d %u %d %d %lu",
        (unsigned long)now, flame_[0], flame_[1], flame_[2], mqRaw_, mqFilt_, mqBase_, mqState_,
        sonar_.sample.valid ? 1 : 0, (double)sonar_.sample.cm, mqAtt_, mqWarmLeftS(now), mqLost(now) ? 1 : 0,
        sonar_.sample.noTargetPulse ? 1 : 0, (unsigned long)lastPulseUs_));
  }

 private:
  uint32_t periodMs_ = 0, lastReport_ = 0, lastFlame_ = 0, lastMq_ = 0, boot_ = 0;
  uint16_t flame_[3] = {4095, 4095, 4095};
  // MQ-2
  int mqRaw_ = 0, mqFilt_ = 0, mqBase_ = 0, mqState_ = 0, mqAtt_ = 0, mqCnt_ = 0;
  bool mqFiltStarted_ = false, mqHigh_ = false;
  uint32_t warmFrom_ = 0, lowSince_ = 0;
  int32_t calSum_ = 0; int calN_ = 0, calLo_ = 4095, calHi_ = 0; uint32_t calRetryAt_ = 0; bool calWait_ = false, calBad_ = false;
  // siêu âm (ngắt)
  static volatile uint32_t echoRise_, echoFall_;
  enum EdgeState : uint8_t { E_IDLE, E_WAIT_RISE, E_WAIT_FALL, E_COMPLETE, E_BAD };
  static volatile EdgeState edge_;
  uint32_t lastTrig_ = 0, trigUs_ = 0; bool waiting_ = false;
  uint32_t lastPulseUs_ = 0;
  fc::TimedSonar sonar_ = {{0.f, false}, 0};

  static void echoIsr();

  void sonarTick(uint32_t now) {
    if (waiting_) {
      const EdgeState edge = edge_;
      if (edge == E_COMPLETE || edge == E_BAD || (uint32_t)micros() - trigUs_ >= CYCLE_TIMEOUT_US) {
        sonar_.triggerMs = lastTrig_;
        lastPulseUs_ = 0;
        sonar_.sample = fc::SonarSample();
        const uint32_t elapsed = echoFall_ - trigUs_;
        if (edge == E_COMPLETE && elapsed < CYCLE_TIMEOUT_US) {
          const uint32_t us = echoFall_ - echoRise_;
          lastPulseUs_ = us;
          if (elapsed <= NUMERIC_CYCLE_US && us > 0 && us < SONAR_TIMEOUT_US)
            sonar_.sample = {us / 58.0f, true};
          else if (echoRise_ - trigUs_ <= NO_TARGET_RISE_US && us >= NO_TARGET_MIN_US && us <= NO_TARGET_MAX_US)
            sonar_.sample.noTargetPulse = true;
        }
        edge_ = E_IDLE;
        waiting_ = false;
      }
    }
    if (!waiting_ && now - lastTrig_ >= SONAR_PERIOD_MS) {
      lastTrig_ = now;
      trigUs_ = (uint32_t)micros();
      edge_ = E_WAIT_RISE;
      digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
      waiting_ = true;
    }
  }

  void startCal() { mqState_ = 2; calSum_ = 0; calN_ = 0; calLo_ = 4095; calHi_ = 0; calWait_ = false; calBad_ = false; mqFiltStarted_ = false; }

  // Trung bình 8 lần đọc ở một độ suy giảm: millivolt đã hiệu chuẩn + số ADC thô.
  // Số thô cần riêng: hàm hiệu chuẩn trả về ~70+ mV ngay cả khi chân ở 0 V, nên "không có tín hiệu"
  // chỉ nhận ra được bằng số thô = 0.
  int readMv(adc_attenuation_t att, int& rawOut) {
    analogSetPinAttenuation(PIN_MQ2, att);
    uint32_t s = 0, r = 0;
    for (int k = 0; k < 8; ++k) { r += analogRead(PIN_MQ2); s += analogReadMilliVolts(PIN_MQ2); }
    rawOut = (int)(r / 8);
    return (int)(s / 8);
  }

  // Tự đổi thang: 0 dB cho vùng thấp (phân giải tốt, "vùng chết" nhỏ hơn nhiều so với ~0,1 V của 11 dB),
  // 11 dB khi tín hiệu cao. Có trễ giữa hai ngưỡng để không đổi qua lại liên tục.
  int readMqMv() {
    if (!mqHigh_) {
      const int mv = readMv(ADC_0db, mqCnt_);
      if (mv < MQ_0DB_MAX_MV) { mqAtt_ = 0; return mv; }
      mqHigh_ = true;
    }
    const int mv = readMv(ADC_11db, mqCnt_);
    mqAtt_ = 11;
    if (mv < MQ_11DB_BACK_MV) mqHigh_ = false;
    return mv;
  }

  bool mqNoSignal() const { return mqAtt_ == 0 && mqCnt_ < MQ_MIN_CNT; }
  bool mqLost(uint32_t now) const { return lowSince_ && now - lowSince_ >= MQ_LOST_MS; }

  void readMq(uint32_t now) {
    mqRaw_ = readMqMv();
    // Dưới ngưỡng đo (số thô ~0 ở 0 dB): chỉ ghi lại để báo, không chặn (xem mqLost ở đầu tệp).
    if (mqNoSignal()) { if (!lowSince_) lowSince_ = now ? now : 1; }
    else lowSince_ = 0;
    if (mqState_ == 1 && now - warmFrom_ >= MQ2_WARMUP_MS) startCal();
    if (mqState_ == 2) {
      if (calWait_) { if (now - calRetryAt_ < 2000) return; startCal(); }
      calSum_ += mqRaw_; ++calN_;
      if (mqRaw_ < calLo_) calLo_ = mqRaw_;
      if (mqRaw_ > calHi_) calHi_ = mqRaw_;
      if (calN_ < 100) return;
      const int base = (int)(calSum_ / calN_), span = calHi_ - calLo_;
      if (span > MQ_CAL_SPAN_MV || base + 300 >= MQ_TOP_MV) { calWait_ = true; calRetryAt_ = now; return; }
      mqBase_ = base; mqFilt_ = base; mqFiltStarted_ = true; mqState_ = 3;
      return;
    }
    if (!mqFiltStarted_) { mqFilt_ = mqRaw_; mqFiltStarted_ = true; }
    else mqFilt_ = (mqFilt_ * 3 + mqRaw_ + 2) / 4;
  }
};

// Keep the IRAM handler out of the class body. Xtensa GCC can put an inline
// member's literal pool in a different section, causing "literal placed after
// use" at link time. This definition keeps the handler and its literals together.
void IRAM_ATTR RealSensors::echoIsr() {
  const uint32_t t = (uint32_t)micros();
  // GPIO32..39 nằm ở GPIO_IN1_REG; không gọi digitalRead trong ngắt.
  const bool high = (REG_READ(GPIO_IN1_REG) & (1u << (PIN_ECHO - 32))) != 0;
  if (edge_ == E_WAIT_RISE) {
    if (high) { echoRise_ = t; edge_ = E_WAIT_FALL; }
    else edge_ = E_BAD;
  } else if (edge_ == E_WAIT_FALL) {
    if (!high) { echoFall_ = t; edge_ = E_COMPLETE; }
    else edge_ = E_BAD;
  }
}

volatile uint32_t RealSensors::echoRise_ = 0;
volatile uint32_t RealSensors::echoFall_ = 0;
volatile RealSensors::EdgeState RealSensors::edge_ = RealSensors::E_IDLE;

}  // namespace sr
