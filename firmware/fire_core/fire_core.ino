// fire_core.ino — Lõi fire_core.h trên ESP32 chính.
//
// FC_HIL = 1 (mặc định): HARDWARE-IN-THE-LOOP. Cảm biến lấy từ môi trường ảo trên laptop
//   qua USB (Serial 115200, mã kiểm tra từng dòng, giao thức hil_node.h). ESP32 chạy đúng
//   chu trình và gửi lệnh về laptop để xe ảo chạy theo.
//   TẢI THẬT (motor, servo, bơm — actuators.h) mặc định TẮT; chỉ chạy khi laptop gửi
//   "H ON" và đang gửi đều dòng cảm biến. Mất liên lạc 200 ms -> tắt hết.
// FC_HIL = 0: CHẠY KHÔ với cảm biến THẬT (3 lửa, MQ-2, HC-SR04), Serial 115200, in quyết
//   định ra màn hình, KHÔNG điều khiển tải. Lệnh: AUTO | MANUAL | ESTOP | CLEAR | REFILL |
//   CAM <0|1> <xErr> | CAMOFF.

#ifndef FC_HIL
#define FC_HIL 1
#endif

#include "fire_core.h"
#include "robot_config.h"
#include "hil_node.h"
#include "link_mux.h"   // ở đầu tệp: Arduino tự chèn khai báo hàm (dùng fc::LinkSrc) ngay sau các include đầu

// Chân theo Arduino15/sketches/robot_all_test/README.md
static const int PIN_STBY = 26, PIN_PUMP = 17, PIN_BUZZER = 27;
static const int PIN_FLAME_L = 39, PIN_FLAME_M = 36, PIN_FLAME_R = 34;
static const int PIN_MQ2 = 35, PIN_TRIG = 32, PIN_ECHO = 33;

static fc::HilNode node{fc::robotConfig()};
static uint32_t lastStep = 0;
static char rxLine[288]; static unsigned rxLen = 0;   // đủ cho "H WIFI <tên hex 64> <mật khẩu hex 126> <khoá>"
static char txBuf[200];

#if !FC_HIL
static void keepOutputsOff() {
  digitalWrite(PIN_STBY, LOW);
  digitalWrite(PIN_PUMP, LOW);
  digitalWrite(PIN_BUZZER, HIGH);  // MH-FMD: LOW = kêu
}
#endif

// Đọc Serial thành từng dòng, đưa vào node. Tối đa 512 byte mỗi lần gọi (ngập dữ liệu không làm trễ
// vòng điều khiển). Dòng quá dài bị bỏ CẢ DÒNG tới dấu xuống dòng (không để phần đuôi thành lệnh mới).
static void pumpSerial(void (*onLine)(char*)) {
  static bool dropping = false;
  for (int budget = 512; budget > 0 && Serial.available(); --budget) {
    const int c = Serial.read();
    if (c < 0) break;
    if (c == '\n') { rxLine[rxLen] = 0; if (!dropping) onLine(rxLine); rxLen = 0; dropping = false; }
    else if (c != '\r') { if (rxLen < sizeof(rxLine) - 1) rxLine[rxLen++] = (char)c; else { rxLen = 0; dropping = true; } }
  }
}

#if FC_HIL
// ============================================================ HIL
#include "actuators.h"
#include "sensors_real.h"
#include "wifi_link.h"
#include <esp_system.h>
static act::Actuators hw;
static sr::RealSensors sens;   // cảm biến thật -> dòng R (chỉ đọc, mặc định tắt)
static uint32_t lastReport = 0, lastNet = 0;
// Đường lệnh: USB (như trước) và Wi-Fi/UDP (wifi_link.h, chỉ bật khi đã cấu hình qua USB).
// LinkMux chọn MỘT nguồn lái; dừng khẩn / tắt tải nhận từ mọi nguồn. Mọi dòng báo gửi ra cả hai.
static fc::LinkMux mux;
static WifiLink wifi;
static bool bootSentOverWifi = false;

static const char* resetName() {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON: return "POWERON";  case ESP_RST_BROWNOUT: return "BROWNOUT";
    case ESP_RST_PANIC: return "PANIC";      case ESP_RST_INT_WDT: case ESP_RST_TASK_WDT: case ESP_RST_WDT: return "WATCHDOG";
    case ESP_RST_SW: return "SOFTWARE";      case ESP_RST_EXT: return "EXTERNAL";
    default: return "OTHER";
  }
}

// Servo không có phản hồi góc: lõi tính hướng lửa = góc pan ĐÃ RA LỆNH + lệch trong ảnh.
// Vì vậy giới hạn góc của lõi phải TRÙNG giới hạn servo thật, nếu không lõi "tưởng" camera
// quay tới nơi mà servo không tới được. Pan tắt -> lõi coi camera không quay ngang được.
static void syncServoLimits() {
  const fc::ServoAxis pan = hw.axis(true), tilt = hw.axis(false);
  node.core.configureServos(hw.panEnabled ? pan.lowDeg() : hw.panFixedDeg,
                           hw.panEnabled ? pan.highDeg() : hw.panFixedDeg,
                           tilt.lowDeg(), tilt.highDeg(), tilt.homeDeg, millis());
}

// Một dòng ra: USB luôn có; Wi-Fi khi đang có app nối qua UDP.
static void out(const char* b, int n) {
  if (n <= 0) return;
  Serial.write((const uint8_t*)b, (size_t)n);
  wifi.queue(b, n);
}

static void onLine(fc::LinkSrc src, char* line) {
  const uint32_t now = millis();
  const bool isV = line[0] == 'V' && (line[1] == 0 || line[1] == '*');
  static uint32_t tLastV = 0;
  if (isV) { if ((uint32_t)(now - tLastV) < 50) return; tLastV = now; }       // ngập "V" không làm nghẽn đường ra
  if (!isV && !fc::HilNode::checkAndStrip(line)) { ++node.rxBadSum; return; }  // sai mã: bỏ im lặng
  if (!mux.accept(src, line, now)) return;                                     // không phải nguồn đang lái
  const bool estop = fc::LinkMux::word(line, "A ESTOP");
  int n = 0;
  if (isV) {
    n = snprintf(txBuf, sizeof txBuf, "V %s\n", fc::HIL_VERSION);
  } else if (line[0] == 'H') {
    if (fc::LinkMux::word(line, "H WIFI")) {
      // Đổi Wi-Fi chỉ qua dây USB và khi tải đang TẮT: không ai từ xa đổi được mạng/khoá của xe,
      // và việc khởi động lại radio/ghi NVS không xảy ra lúc motor hay bơm đang chạy.
      const bool ok = src == fc::SRC_USB && !hw.hwOn;
      n = ok ? wifi.command(line, txBuf, sizeof txBuf)
             : fc::HilNode::seal(txBuf, sizeof txBuf, snprintf(txBuf, sizeof txBuf, "K WIFI 0"));
    } else if (fc::LinkMux::word(line, "H MOUNT")) {
      n = node.mountCommand(line, !hw.hwOn, txBuf, sizeof txBuf);
    } else if (fc::LinkMux::word(line, "H WATER")) {
      n = node.waterCommand(line, !hw.hwOn, hw.dryMaxMs, txBuf, sizeof txBuf);
    } else if (fc::LinkMux::word(line, "H NEAR")) {
      n = node.nearCommand(line, !hw.hwOn, txBuf, sizeof txBuf);
    } else if (fc::LinkMux::word(line, "H SPRAY")) {
      n = node.sprayCommand(line, !hw.hwOn, txBuf, sizeof txBuf);
    } else if (fc::LinkMux::word(line, "H AIM")) {
      n = node.aimCommand(line, !hw.hwOn, txBuf, sizeof txBuf);
    } else if (fc::LinkMux::word(line, "H PATROL")) {
      n = node.patrolCommand(line, txBuf, sizeof txBuf);
    } else {
      n = sens.command(line, now, txBuf, sizeof txBuf);   // "H SENS ..." không đụng tới tải
      if (n == 0) {
        if (fc::LinkMux::word(line, "H PINS") || fc::LinkMux::word(line, "H CAL") ||
            fc::LinkMux::word(line, "H SIGN") || fc::LinkMux::word(line, "H TRIM") ||
            fc::LinkMux::word(line, "H LIM") || fc::LinkMux::word(line, "H FIX")) {
          node.core.cfg.fixedCameraPitchCalibrated = false;
        }
        n = hw.command(line, now, node.core.output(), txBuf, sizeof txBuf);
        syncServoLimits();
      }
    }
  } else {
    n = node.handleChecked(line, now, txBuf, sizeof txBuf);
  }
  // Dừng khẩn: cắt chân ra NGAY (không đợi hw.apply() ở chu kỳ 20 ms kế tiếp) và chốt tải tắt —
  // sau khi gỡ dừng khẩn phải bật tải lại có ý.
  if (estop) { hw.hwOn = false; hw.allOff(); }
  // Phản hồi lệnh đến từ Wi-Fi chỉ gửi lại qua Wi-Fi (không đổ ra USB, tránh Serial.write chặn vòng lặp
  // khi bị ngập gói). Dòng báo định kỳ O/P/R/N vẫn ra cả hai đường.
  if (src == fc::SRC_USB) out(txBuf, n); else wifi.queue(txBuf, n);
}
static void onUsbLine(char* line) { onLine(fc::SRC_USB, line); }

void setup() {
  pinMode(PIN_BUZZER, OUTPUT); digitalWrite(PIN_BUZZER, HIGH);  // MH-FMD: LOW = kêu
  hw.begin();
  hw.allOff();
  sens.begin(millis());
  syncServoLimits();
  Serial.setRxBufferSize(2048);
  Serial.setTxBufferSize(2048);   // các dòng báo (~8,5 KB/s ở 115200) không làm Serial.write chặn vòng điều khiển
  Serial.begin(fc::HIL_BAUD);
  delay(200);
  Serial.printf("V %s boot reset=%s\n", fc::HIL_VERSION, resetName());  // dòng V không có mã kiểm tra
  wifi.begin();   // chỉ nối Wi-Fi nếu đã cấu hình "H WIFI" qua USB; không thì Wi-Fi tắt như bản cũ
}

void loop() {
  pumpSerial(onUsbLine);
  wifi.poll(onLine);              // gọi onLine(SRC_WIFI | SRC_WIFI_KHAC, dòng)
  const uint32_t now = millis();
  // App nối qua Wi-Fi lần đầu sau khi ESP32 khởi động: báo "boot" để app biết mọi cấu hình H đã mất.
  if (!bootSentOverWifi && wifi.hasPeer()) {
    bootSentOverWifi = true;
    const int n = snprintf(txBuf, sizeof txBuf, "V %s boot reset=%s\n", fc::HIL_VERSION, resetName());
    wifi.queue(txBuf, n);
  }
  sens.tick(now);
  if (now - lastStep >= 20) {  // chu kỳ điều khiển 20 ms như trên xe thật
    const uint32_t dt = now - lastStep;
    lastStep = now;
    const bool linkOk = node.haveS && now - node.tLastS <= hw.linkTimeoutMs;
    node.core.cfg.permitAutoPump = node.waterMode && hw.hwOn && linkOk && (hw.outputMask & 6) == 6;
    out(txBuf, node.step(now, txBuf, sizeof txBuf, &sens.sonar()));
    const bool wasOn = hw.hwOn;
    hw.apply(node.core.output(), now, linkOk, dt, node.core.cfg.fixedCameraPitchCalibrated, node.core.cfg.fixedNozzle);
    if (wasOn && !hw.hwOn) out(txBuf, fc::HilNode::seal(txBuf, sizeof txBuf, snprintf(txBuf, sizeof txBuf,
                                       "E link tai tat sau %lu ms khong co S", (unsigned long)(now - node.tLastS))));
    if (now - lastReport >= 100) {
      lastReport = now;
      out(txBuf, hw.report(now, linkOk, txBuf, sizeof txBuf));
    }
  }
  // Dòng R có chu kỳ riêng (vd. 50 ms), không làm tròn lên bội số 20 ms.
  out(txBuf, sens.report(now, txBuf, sizeof txBuf));
  if (wifi.enabled && now - lastNet >= 1000) {
    lastNet = now;
    out(txBuf, wifi.status(txBuf, sizeof txBuf, mux.owner, mux.rejected));
  }
  wifi.flush(now);
}

#else
// ============================================================ CHẠY KHÔ, cảm biến thật
static uint32_t lastSonar = 0, lastSmoke = 0, lastPrint = 0, lastFakeCam = 0, bootMs = 0, camSeq = 0;
static bool fakeCam = false, fakeFire = false; static float fakeX = 0;
static const uint32_t MQ2_WARMUP_MS = 120000;  // giống sensor_servo_bench_test
static int32_t gasSum = 0; static int gasN = 0; static int16_t gasBase = 0; static bool gasReady = false;

static void onDryLine(char* line) {
  for (char* q = line; *q; ++q) if (*q >= 'a' && *q <= 'z') *q = (char)(*q - 32);
  const uint32_t now = millis();
  if (!strncmp(line, "CAMOFF", 6)) { fakeCam = false; Serial.println("OK CAMOFF"); return; }
  if (!strncmp(line, "CAM ", 4)) {
    int a = 0; float x = 0;
    if (sscanf(line + 4, "%d %f", &a, &x) >= 1) { fakeCam = true; fakeFire = a != 0; fakeX = x; Serial.println("OK CAM"); }
    return;
  }
  char cmd[40]; fc::HilNode::seal(cmd, sizeof cmd, snprintf(cmd, sizeof cmd, "A %s", line));  // AUTO -> "A AUTO*XX"
  { char* nl = strchr(cmd, '\n'); if (nl) *nl = 0; }
  const int n = node.handleLine(cmd, now, txBuf, sizeof txBuf);
  if (n > 0) Serial.write((const uint8_t*)txBuf, (size_t)n);
}

void setup() {
  pinMode(PIN_STBY, OUTPUT); pinMode(PIN_PUMP, OUTPUT); pinMode(PIN_BUZZER, OUTPUT);
  keepOutputsOff();
  pinMode(PIN_TRIG, OUTPUT); digitalWrite(PIN_TRIG, LOW); pinMode(PIN_ECHO, INPUT);
  analogReadResolution(12);
  Serial.begin(115200);
  bootMs = millis();
  Serial.println("FIRE_CORE_DRYRUN_V1 - khong dieu khien tai. Go AUTO de thu logic.");
}

void loop() {
  keepOutputsOff();
  pumpSerial(onDryLine);
  const uint32_t now = millis();
  fc::FlameSample f;
  f.adc[0] = analogRead(PIN_FLAME_L); f.adc[1] = analogRead(PIN_FLAME_M); f.adc[2] = analogRead(PIN_FLAME_R);
  f.valid = true;
  node.core.onFlame(f, now);
  if (now - lastSmoke >= 50) {
    lastSmoke = now;
    const int raw = analogRead(PIN_MQ2);
    if (!gasReady && now - bootMs >= MQ2_WARMUP_MS) {
      gasSum += raw;
      if (++gasN >= 100) { gasBase = (int16_t)(gasSum / gasN); gasReady = true; Serial.printf("MQ2 READY base=%d\n", gasBase); }
    }
    fc::SmokeSample s = {(int16_t)raw, gasBase, gasReady, true};
    node.core.onSmoke(s, now);
  }
  if (now - lastSonar >= 60) {
    lastSonar = now;
    digitalWrite(PIN_TRIG, HIGH); delayMicroseconds(10); digitalWrite(PIN_TRIG, LOW);
    const unsigned long us = pulseIn(PIN_ECHO, HIGH, 25000UL);
    fc::SonarSample s = {us / 58.0f, us > 0};
    node.core.onSonar(s, millis());
  }
  if (fakeCam && now - lastFakeCam >= 125) {
    lastFakeCam = now;
    fc::CameraPacket p = {0xBEEF, ++camSeq, true, fakeFire, fakeX, 0, 0};
    node.core.onCamera(p, now);
  }
  if (now - lastStep >= 20) { lastStep = now; node.core.step(now); }  // không đưa ra chân nào
  if (now - lastPrint >= 250) {
    lastPrint = now;
    char buf[300];
    node.core.format(buf, sizeof buf);
    Serial.printf("t=%lu adc=%u/%u/%u %s\n", (unsigned long)now, f.adc[0], f.adc[1], f.adc[2], buf);
  }
  delay(2);
}
#endif
