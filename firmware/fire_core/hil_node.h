#pragma once
// hil_node.h — Giao thức dòng văn bản giữa môi trường ảo (laptop) và fire_core.
// Dùng chung cho firmware ESP32 (fire_core.ino, chế độ HIL) và pc_core (chạy
// lõi trên PC để thử không cần ESP32). Không gọi Serial/millis: bên ngoài đưa
// từng dòng vào handleLine() và gọi step() theo nhịp.
//
// Mỗi dòng (trừ "V") kết thúc bằng "*XX": XX = XOR mọi byte trước dấu '*', dạng hex
// 2 chữ số, giống NMEA. Dòng sai hoặc thiếu mã kiểm tra bị bỏ (đường USB đã từng
// mất dữ liệu ở 460800 baud, nên giao thức chạy 115200 và vẫn kiểm tra từng dòng).
//
// Laptop -> ESP32 (mỗi dòng kết thúc bằng \n):
//   S <adcL> <adcM> <adcR> <flameOk> <smokeRaw> <smokeBase> <smokeReady> <smokeOk> <sonarOk> <sonarCm> [LOCAL_SONAR]
//   LOCAL_SONAR chọn phép đo HC-SR04 ngay trên bo tại mỗi bước. Các bộ mô phỏng vẫn gửi S như cũ.
//   C <session> <seq> <imageOk> <fire> <xErr> <yErr> <frameAgeMs>
//   M <seq> <left> <right> <panRate> <tiltRate> <pump>
//   A AUTO | A MANUAL | A ESTOP | A CLEAR | A REFILL
//   V                      (hỏi phiên bản)
// ESP32 -> laptop:
//   O <ms> <L> <R> <pan> <tilt> <pump> <state> <reason> <votes> <flags> <sector> <block> <camAge> <budgetLeft> <aimFrames> <centered> <tiltLimit> <operatorCause>
//     flags: 1 lửa, 2 khói, 4 camera, 8 phủ quyết, 16 có hướng, 32 siêu âm hợp lệ, 64 mốc vòi, 128 có nước,
//            256 bơm liên tục khi có nước, 512 vòi cố định (V5.27: ngắm bằng thân, không cần mốc)
//   H SPRAY <minCm> <maxCm>  V5.27: tầm phun (siêu âm tới lửa), 10 <= min, min + 5 <= max <= 80; chỉ khi tải TẮT, Thủ công
//   H AIM <x> <y>            V5.28: chỗ nước rơi trên ảnh (thang -1..1 như gói C), |x|,|y| <= 0.8; chỉ khi tải TẮT, Thủ công
//   H PATROL <0|1|2>         V5.28: không có lửa thì 0 đứng yên, 1 xoay thân nhìn quanh, 2 xoay nhìn + đi tuần
//                            (gặp tường lùi một chút rồi quay); chỉ ở Thủ công
//   K <lệnh> <0|1>         (xác nhận lệnh A)
//   V FIRE_CORE_HIL_V5.7
//   E <mô tả>              (dòng lỗi)

#include "fire_core.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

namespace fc {

static const char* const HIL_VERSION = "FIRE_CORE_HIL_V5.28";
static const unsigned long HIL_BAUD = 115200;

struct TimedSonar {
  SonarSample sample;
  uint32_t triggerMs;
};

class HilNode {
 public:
  explicit HilNode(const Config& config = Config{}) : core(config) {}

  Core core;
  uint32_t rxS = 0, rxC = 0, rxM = 0, rxBad = 0, rxBadSum = 0;
  uint32_t tLastS = 0; bool haveS = false;   // lần cuối nhận dòng S hợp lệ (để phát hiện mất liên lạc)
  bool waterMode = false;

  int waterCommand(const char* line, bool outputsOff, uint32_t& limitMs, char* reply, unsigned n) {
    const bool wet = strcmp(line, "H WATER 1") == 0;
    const bool ok = outputsOff && core.mode() == MODE_MANUAL && core.output().state == ST_MANUAL &&
                    (wet || strcmp(line, "H WATER 0") == 0);
    if (ok) {
      waterMode = wet;
      limitMs = wet ? 0u : 300u;
      core.cfg.manualPumpMaxMs = limitMs;
      core.cfg.continuousWetPump = wet;
      core.cfg.wetSpraySightTimeoutMs = wet ? 5000u : 0u;
    }
    return seal(reply, n, snprintf(reply, n, "K HWATER %d", ok ? 1 : 0));
  }

  // Mốc đo trên xe chỉ có hiệu lực trong phiên cấu hình hiện tại.
  int mountCommand(const char* line, bool outputsOff, char* reply, unsigned n) {
    bool ok = outputsOff && core.output().state == ST_MANUAL && core.mode() == MODE_MANUAL && !core.cfg.cameraFollowsTilt;
    if (ok) {
      core.cfg.fixedCameraPitchCalibrated = false;
      core.cfg.fixedCameraRangeCm = 0;
      if (strcmp(line, "H MOUNT OFF")) {
        float center, distance; int sign; char extra;
        ok = sscanf(line, "H MOUNT %f %d %f %c", &center, &sign, &distance, &extra) == 3 &&
             finitef(center) && center >= core.cfg.tiltMinDeg && center <= core.cfg.tiltMaxDeg &&
             (sign == -1 || sign == 1) && finitef(distance) &&
             distance >= fireStopCm(core.cfg) && distance <= core.cfg.sprayMaxCm;   // V5.24: 15..25 cm trên xe
        if (ok) {
          core.cfg.fixedCameraCenterTiltDeg = center;
          core.cfg.fixedCameraPitchSign = (int8_t)sign;
          core.cfg.fixedCameraRangeCm = distance;
          core.cfg.fixedCameraPitchCalibrated = true;
        }
      }
    }
    return seal(reply, n, snprintf(reply, n, "K HMOUNT %d", ok ? 1 : 0));
  }

  // V5.23: "H NEAR <adc> <ms>" — ngưỡng cảm biến lửa GIỮA để coi tiếng dội phía trước là chính đám lửa (fireNearAdc)
  // và thời gian giữ đỉnh (fireNearHoldMs), đo trên xe thật (robot_profile.json). Chỉ nhận khi tải TẮT và ở Thủ công,
  // như mốc vòi, để ngưỡng không đổi giữa lúc AUTO đang chạy.
  int nearCommand(const char* line, bool outputsOff, char* reply, unsigned n) {
    long adc = -1, hold = -1; char extra;
    const bool ok = outputsOff && core.output().state == ST_MANUAL && core.mode() == MODE_MANUAL &&
        sscanf(line, "H NEAR %ld %ld %c", &adc, &hold, &extra) == 2 &&
        adc >= 0 && adc <= 4095 && hold >= 0 && hold <= 5000;
    if (ok) { core.cfg.fireNearAdc = (uint16_t)adc; core.cfg.fireNearHoldMs = (uint32_t)hold; }
    return seal(reply, n, snprintf(reply, n, "K HNEAR %d", ok ? 1 : 0));
  }

  // V5.27: "H SPRAY <minCm> <maxCm>" — tầm phun đo trên xe (robot_profile.json). Như H NEAR: chỉ khi tải TẮT, Thủ công.
  // Mốc vòi cũ (nếu có) bị xóa vì nó được kiểm theo tầm phun cũ.
  int sprayCommand(const char* line, bool outputsOff, char* reply, unsigned n) {
    float lo = -1, hi = -1; char extra;
    const bool ok = outputsOff && core.output().state == ST_MANUAL && core.mode() == MODE_MANUAL &&
        sscanf(line, "H SPRAY %f %f %c", &lo, &hi, &extra) == 2 && finitef(lo) && finitef(hi) &&
        lo >= 10.f && hi <= 80.f && lo + 5.f <= hi;
    if (ok) {
      core.cfg.sprayMinCm = lo; core.cfg.sprayMaxCm = hi;
      core.cfg.fixedCameraPitchCalibrated = false; core.cfg.fixedCameraRangeCm = 0;
    }
    return seal(reply, n, snprintf(reply, n, "K HSPRAY %d", ok ? 1 : 0));
  }

  // V5.28: "H AIM <x> <y>" — chỗ nước rơi trên ảnh (robot_profile.json "aim_point"). Như H SPRAY: tải TẮT, Thủ công.
  int aimCommand(const char* line, bool outputsOff, char* reply, unsigned n) {
    float x = 9, y = 9; char extra;
    const bool ok = outputsOff && core.output().state == ST_MANUAL && core.mode() == MODE_MANUAL &&
        sscanf(line, "H AIM %f %f %c", &x, &y, &extra) == 2 && finitef(x) && finitef(y) &&
        x >= -0.8f && x <= 0.8f && y >= -0.8f && y <= 0.8f;
    if (ok) { core.cfg.aimX = x; core.cfg.aimY = y; }
    return seal(reply, n, snprintf(reply, n, "K HAIM %d", ok ? 1 : 0));
  }
  // V5.28: "H PATROL <0|1|2>" — hành vi khi không có lửa (robot_profile.json "patrol_mode"). Chỉ ở Thủ công.
  int patrolCommand(const char* line, char* reply, unsigned n) {
    long m = -1; char extra;
    const bool ok = core.output().state == ST_MANUAL && core.mode() == MODE_MANUAL &&
        sscanf(line, "H PATROL %ld %c", &m, &extra) == 1 && m >= 0 && m <= 2;
    if (ok) core.cfg.patrolMode = (uint8_t)m;
    return seal(reply, n, snprintf(reply, n, "K HPATROL %d", ok ? 1 : 0));
  }

  // Xử lý một dòng (đã bỏ \r\n). Ghi phản hồi (nếu có) vào reply, trả về độ dài.
  int handleLine(char* line, uint32_t now, char* reply, unsigned n) {
    if (line[0] == 'V' && (line[1] == 0 || line[1] == '*')) return snprintf(reply, n, "V %s\n", HIL_VERSION);
    if (!checkAndStrip(line)) { ++rxBadSum; return 0; }  // im lặng: không làm nghẽn đường truyền
    return handleChecked(line, now, reply, n);
  }

  // Xử lý dòng đã kiểm tra mã (không còn "*XX").
  int handleChecked(char* line, uint32_t now, char* reply, unsigned n) {
    char* p = line;
    char* cmd = tok(p);
    if (!cmd) return 0;
#ifdef FC_PC_GEOMETRY
    if (!strcmp(cmd, "G")) {
      float v[5]; bool ok = core.mode() == MODE_MANUAL;
      for (int i = 0; i < 5; ++i) { char* t = tok(p); if (!t) return bad(reply, n, "G"); v[i] = atof(t); ok = ok && finitef(v[i]) && absf(v[i]) <= 90; }
      ok = ok && v[0] <= v[1] && v[2] <= v[3] && v[4] >= v[2] && v[4] <= v[3];
      if (ok) core.configureServos(v[0], v[1], v[2], v[3], v[4], now);
      return seal(reply, n, snprintf(reply, n, "K G %d", ok ? 1 : 0));
    }
#endif
    if (!strcmp(cmd, "S")) {
      long v[10];
      if (!nums(p, v, 9)) return bad(reply, n, "S");
      char* t = tok(p); if (!t) return bad(reply, n, "S");
      FlameSample f = {{(uint16_t)clampL(v[0]), (uint16_t)clampL(v[1]), (uint16_t)clampL(v[2])}, v[3] != 0};
      SmokeSample s = {(int16_t)v[4], (int16_t)v[5], v[6] != 0, v[7] != 0};
      SonarSample so = {(float)atof(t), v[8] != 0};
      const char* source = tok(p);
      useLocalSonar_ = source && !strcmp(source, "LOCAL_SONAR");
      core.onFlame(f, now); core.onSmoke(s, now);
      if (!useLocalSonar_) core.onSonar(so, now, false);
      ++rxS; tLastS = now; haveS = true; return 0;
    }
    if (!strcmp(cmd, "C")) {
      char* a[7];
      for (int i = 0; i < 7; ++i) { a[i] = tok(p); if (!a[i]) return bad(reply, n, "C"); }
      CameraPacket c;
      c.session = (uint32_t)strtoul(a[0], 0, 10); c.seq = (uint32_t)strtoul(a[1], 0, 10);
      c.imageOk = atoi(a[2]) != 0; c.fire = atoi(a[3]) != 0;
      c.xErr = (float)atof(a[4]); c.yErr = (float)atof(a[5]);
      c.frameAgeMs = (uint32_t)strtoul(a[6], 0, 10);
      core.onCamera(c, now); ++rxC; return 0;
    }
    if (!strcmp(cmd, "M")) {
      char* a[6];
      for (int i = 0; i < 6; ++i) { a[i] = tok(p); if (!a[i]) return bad(reply, n, "M"); }
      ManualPacket m;
      m.seq = (uint32_t)strtoul(a[0], 0, 10);
      m.left = (int16_t)atoi(a[1]); m.right = (int16_t)atoi(a[2]);
      m.panRate = (int8_t)atoi(a[3]); m.tiltRate = (int8_t)atoi(a[4]); m.pump = atoi(a[5]) != 0;
      core.onManual(m, now); ++rxM; return 0;
    }
    if (!strcmp(cmd, "A")) {
      char* w = tok(p); if (!w) return bad(reply, n, "A");
      bool ok = true;
      if (!strcmp(w, "AUTO")) ok = core.requestMode(MODE_AUTO, now);
      else if (!strcmp(w, "MANUAL")) ok = core.requestMode(MODE_MANUAL, now);
      else if (!strcmp(w, "ESTOP")) core.estop(now);
      else if (!strcmp(w, "CLEAR")) core.clearEstop(now);
      else if (!strcmp(w, "REFILL")) ok = core.refillBudget();
      else return bad(reply, n, "A?");
      return seal(reply, n, snprintf(reply, n, "K %s %d", w, ok ? 1 : 0));
    }
    return bad(reply, n, "?");
  }

  // Chạy một bước và viết dòng O.
  int step(uint32_t now, char* buf, unsigned n, const TimedSonar* local = nullptr) {
    if (useLocalSonar_) {
      if (local) core.onSonar(local->sample, local->triggerMs);
      else core.onSonar({0.f, false}, now);
    }
    const Output& o = core.step(now);
    const unsigned flags = (o.flameVote ? 1u : 0u) | (o.smokeVote ? 2u : 0u) | (o.camVote ? 4u : 0u) |
                           (o.camVeto ? 8u : 0u) | (o.bearingValid ? 16u : 0u) | (o.sonarValid ? 32u : 0u) |
                           (core.cfg.fixedCameraPitchCalibrated ? 64u : 0u) | (waterMode ? 128u : 0u) |
                           (core.cfg.continuousWetPump ? 256u : 0u) | (core.cfg.fixedNozzle ? 512u : 0u);
    return seal(buf, n, snprintf(buf, n, "O %lu %d %d %.1f %.1f %d %u %u %u %u %d %lu %ld %lu %u %d %d %lu",
                    (unsigned long)now, o.left, o.right, (double)o.panDeg, (double)o.tiltDeg, o.pump ? 1 : 0,
                    (unsigned)o.state, (unsigned)o.reason, (unsigned)o.votes, flags, (int)o.flameSector,
                    (unsigned long)o.block, o.camAgeMs == 0xFFFFFFFFu ? -1L : (long)o.camAgeMs,
                    (unsigned long)o.budgetLeftMs, (unsigned)o.aimFrames, o.cameraCentered ? 1 : 0, o.tiltLimited ? 1 : 0,
                    (unsigned long)o.operatorCause));
  }

  // Thêm "*XX\n" vào cuối chuỗi dài len.
  static int seal(char* buf, unsigned n, int len) {
    if (len < 0 || (unsigned)len + 5 > n) return 0;
    uint8_t x = 0; for (int i = 0; i < len; ++i) x ^= (uint8_t)buf[i];
    return len + snprintf(buf + len, n - (unsigned)len, "*%02X\n", x);
  }
  // Kiểm tra và cắt "*XX". Trả về false nếu thiếu hoặc sai.
  static bool checkAndStrip(char* line) {
    char* star = strrchr(line, '*');
    if (!star || !isHex(star[1]) || !isHex(star[2]) || star[3]) return false;   // đúng 2 chữ số hex
    uint8_t x = 0; for (char* q = line; q < star; ++q) x ^= (uint8_t)*q;
    char hex[3] = {star[1], star[2], 0}; char* end = 0;
    const long v = strtol(hex, &end, 16);
    if (*end || v != x) return false;
    *star = 0; return true;
  }

 private:
  bool useLocalSonar_ = false;
  static bool isHex(char c) { return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F'); }
  static long clampL(long v) { return v < 0 ? 0 : (v > 4095 ? 4095 : v); }
  static char* tok(char*& p) {
    while (*p == ' ' || *p == '\t') ++p;
    if (!*p) return 0;
    char* s = p;
    while (*p && *p != ' ' && *p != '\t') ++p;
    if (*p) { *p = 0; ++p; }
    return s;
  }
  static bool nums(char*& p, long* v, int k) {
    for (int i = 0; i < k; ++i) { char* t = tok(p); if (!t) return false; v[i] = strtol(t, 0, 10); }
    return true;
  }
  int bad(char* reply, unsigned n, const char* what) { ++rxBad; return seal(reply, n, snprintf(reply, n, "E bad %s", what)); }
};

}  // namespace fc
