// test_sensors_real_mq.cpp — Kiem tra phan doc MQ-2 trong sensors_real.h tren PC (khong can ESP32).
//   zig c++ -std=c++17 -I test/mock_arduino -I . test/test_sensors_real_mq.cpp -o test_mq.exe
// Mo hinh lay tu so do tren xe 11/11/2026: AO sach rat thap (GPIO35 ~0,13 V); 11 dB doc ra 0.
#include "Arduino.h"
#define private public          // test can xem trang thai ben trong
#include "sensors_real.h"
#undef private

namespace mock {
uint32_t now_ms = 0, now_us = 0;
double v35 = 0.13, echo_v35 = 2.7;
bool echo_high = false;
int att35 = ADC_11db, reads_while_echo = 0, flame_raw = 4095;
}

static int dat = 0, hong = 0;
static void K(const char* ten, bool ok, const char* them = "") {
  (ok ? dat : hong)++;
  printf("  %s  %s %s\n", ok ? "DAT " : "HONG", ten, them);
}

// Chay ms mili giay; moi lan phat TRIG thi ECHO len cao sau 0,5 ms trong 1 ms (vat cach ~17 cm).
static void chay(sr::RealSensors& s, uint32_t ms, bool co_echo = true) {
  for (uint32_t i = 0; i < ms * 4; ++i) {          // buoc 250 us
    mock::now_us += 250;
    mock::now_ms = mock::now_us / 1000;
    if (co_echo && s.waiting_) {
      const uint32_t d = mock::now_us - s.trigUs_;
      const bool cao = d >= 500 && d < 1500;
      if (cao != mock::echo_high) { mock::echo_high = cao; sr::RealSensors::echoIsr(); }
    } else if (mock::echo_high) { mock::echo_high = false; sr::RealSensors::echoIsr(); }
    if (i % 4 == 0) s.tick(mock::now_ms);
  }
}

static int so_truong(const char* line) {
  int n = 0; bool trong = true;
  for (const char* p = line; *p && *p != '*'; ++p) { if (*p == ' ') trong = true; else if (trong) { ++n; trong = false; } }
  return n;
}

// Một chu kỳ TRIG và các cạnh GPIO33, dùng cả khi micros() tràn giữa hai cạnh.
static void thu_xung(const char* ten, uint32_t bat_dau, uint32_t len, uint32_t xuong,
                     bool co_cm, bool ngoai_tam, unsigned rong) {
  sr::RealSensors s;
  mock::echo_high = false;
  mock::now_us = bat_dau;
  const uint32_t triggerMs = bat_dau / 1000;
  s.sonarTick(triggerMs);
  if (len) {
    mock::now_us = bat_dau + len; mock::echo_high = true;
    sr::RealSensors::echoIsr();
  }
  if (xuong) {
    mock::now_us = bat_dau + xuong; mock::echo_high = false;
    sr::RealSensors::echoIsr();
  }
  mock::now_us = bat_dau + 48000;
  s.sonarTick(triggerMs + 48);
  const fc::TimedSonar& echo = s.sonar();
  K(ten, !s.waiting_ && echo.triggerMs == triggerMs && echo.sample.valid == co_cm &&
         echo.sample.noTargetPulse == ngoai_tam && s.lastPulseUs_ == rong &&
         (co_cm ? fabs(echo.sample.cm - rong / 58.f) < .01f : echo.sample.cm == 0));
  if (ngoai_tam) {
    char line[180];
    s.periodMs_ = 20;
    s.report(triggerMs + 48, line, sizeof line);
    K("R phan biet ngoai tam va khoang cach", so_truong(line) == 17 && strstr(line, " 1 38000*"));
  }
}

int main() {
  printf("MQ-2 trong sensors_real.h (module tren xe: sach ~0 V, gas ~0,25 V)\n");
  sr::RealSensors s;
  s.begin(0);
  char rep[64], line[200], b[48];
  K("H SENS BASE bi tu choi khi dang lam nong", s.command("H SENS BASE", 1000, rep, sizeof rep) > 0 && strstr(rep, "HSENSBASE 0"));

  mock::v35 = 0.0;                                   // khong khi sach: duoi nguong do cua ESP32
  chay(s, 60000);
  K("dang lam nong sau 60 s", s.mqState_ == 1);
  K("dem nguoc tinh tu luc khoi dong (~60 s)", s.mqWarmLeftS(mock::now_ms) >= 58 && s.mqWarmLeftS(mock::now_ms) <= 61);
  K("khong khi sach doc o 0 dB, so tho 0", s.mqAtt_ == 0 && s.mqNoSignal());
  chay(s, 66000);
  snprintf(b, sizeof b, "(nen %d mV)", s.mqBase_);
  K("san sang du khong khi sach o day thang", s.mqState_ == 3, b);
  K("nen = day thang ~75 mV", s.mqBase_ >= 70 && s.mqBase_ <= 80, b);
  s.lastReport_ = 0; s.periodMs_ = 50; s.report(mock::now_ms, line, sizeof line);
  K("dong R: dung trang thai MQ-2, don vi mV va hai truong ECHO", so_truong(line) == 17 &&
    strstr(line, " 3 1 ") && strstr(line, " 1 0 0 1 0 1000*"), line);
  K("khong doc MQ-2 luc ECHO dang cao", mock::reads_while_echo == 0);
  const uint32_t measuredAt = s.sonar().triggerMs;
  K("mau sieu am mang gio phat TRIG gan nhat da hoan tat", s.sonar().sample.valid &&
    mock::now_ms - measuredAt <= sr::RealSensors::SONAR_PERIOD_MS + 2);
  s.report(mock::now_ms + 100, line, sizeof line);
  K("gui lai R khong doi tuoi phep do", s.sonar().triggerMs == measuredAt);
  chay(s, 180, false);
  K("mat echo: mau moi bao khong hop le", !s.sonar().sample.valid && s.sonar().triggerMs != measuredAt);

  // xa gas: GPIO35 len 0,25 V (giong lan thu that)
  mock::v35 = 0.25; chay(s, 3000);
  snprintf(b, sizeof b, "(+%d mV)", s.mqFilt_ - s.mqBase_);
  K("gas: tang ro tren nen (>= 60 mV)", s.mqFilt_ - s.mqBase_ >= 60, b);
  K("gas: van san sang, khong con co duoi-nguong", s.mqState_ == 3 && !s.mqLost(mock::now_ms));
  mock::v35 = 1.6; chay(s, 2000);
  snprintf(b, sizeof b, "(%d mV, %d dB)", s.mqRaw_, s.mqAtt_);
  K("gas manh: tu doi sang 11 dB va doc dung ~1600 mV", s.mqAtt_ == 11 && s.mqRaw_ >= 1500 && s.mqRaw_ <= 1700, b);
  mock::v35 = 0.0; chay(s, 4000);
  K("het gas: ve 0 dB, van san sang", s.mqAtt_ == 0 && s.mqState_ == 3);
  K("het gas > 3 s: bao duoi-nguong", s.mqLost(mock::now_ms));

  // lay nen lai
  K("H SENS BASE duoc nhan khi da lam nong", s.command("H SENS BASE", mock::now_ms, rep, sizeof rep) > 0 && strstr(rep, "HSENSBASE 1"));
  for (int i = 0; i < 100; ++i) { mock::v35 = (i % 2) ? 0.10 : 0.40; chay(s, 50); }
  mock::v35 = 0.0;
  K("nen dao dong > 100 mV: khong nhan, cho lay lai", s.mqState_ == 2 && s.calWait_);
  chay(s, 8000);
  K("on dinh lai: lay nen xong", s.mqState_ == 3);

  {
    sr::RealSensors c; c.begin(mock::now_ms); mock::reads_while_echo = 0;
    for (int i = 0; i < 2000; ++i) { mock::echo_high = (i % 60) < 2; c.readMq(mock::now_ms + i); }
    mock::echo_high = false;
    K("doi chung: doc khong tranh ECHO thi co doc trung luc ECHO cao", mock::reads_while_echo > 0);
  }
  const uint32_t bat_dau = 1000000;
  thu_xung("100 cm: hai canh trong cua so do", bat_dau, 500, 6300, true, false, 5800);
  thu_xung("38 ms: module tra xung ngoai tam", bat_dau, 500, 38500, false, true, 38000);
  thu_xung("38 ms van doc dung khi micros tran", UINT32_MAX - 19000, 500, 38500, false, true, 38000);
  thu_xung("chan ECHO im hoan toan", bat_dau, 0, 0, false, false, 0);
  thu_xung("chan ECHO ket cao", bat_dau, 500, 0, false, false, 0);
  thu_xung("canh xuong lac khong co canh len", bat_dau, 0, 8000, false, false, 0);
  thu_xung("xung 30 ms khong thuoc loai nao", bat_dau, 500, 30500, false, false, 30000);
  thu_xung("xung so cua module cu van nam trong chu ky 30 ms", bat_dau, 5000, 10800, true, false, 5800);
  thu_xung("xung so ve qua han cua phep do cu", bat_dau, 28000, 33800, false, false, 5800);
  thu_xung("canh len muon voi xung 38 ms", bat_dau, 4000, 42000, false, false, 38000);
  thu_xung("canh xuong sau han chu ky", bat_dau, 500, 47000, false, false, 0);
  printf("\nKET QUA: %d dat, %d hong\n", dat, hong);
  return hong ? 1 : 0;
}
