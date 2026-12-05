// V5.27 — dựng từ xe thật ngày 05/12/2026:
//   * Vòi gắn CỐ ĐỊNH trên đế, servo trên chỉ nghiêng camera, cả hai servo là loại quay liên tục (lệnh tay ±56 µs
//     mà đế quay 50-60°). Firmware cũ coi vòi nằm trên servo dọc và đòi mốc H MOUNT, mốc này không đo được
//     -> AUTO không bao giờ bơm (B_CAMERA_MOUNT), hoặc đứng im vì "ngoài tầm ngắm dọc" (B_TILT_LIMIT).
//   * Người dùng: "50 cm là đã trúng trọn", "tầm 40 đến 50, 15 quá gần phải lùi lại".
//   F1  lửa thẳng trước mặt, bắt đầu 80 cm, lửa thấp trong ảnh: V5.26 không phun; V5.27 tiến, dừng và phun trong
//       40..50 cm, không ra lệnh servo dọc.
//   F2  lửa đã xác nhận ở 20 cm: V5.27 lùi thẳng về >= 40 cm rồi phun (quỹ lùi 3 s), không tiến.
//   F3  lửa lệch ngang ở 45 cm: xoay thân cho tới khi lửa vào giữa ảnh rồi phun, không tiến/lùi.
//   F4  vật chắn ở 45 cm (IR giữa không thấy lửa), camera thấy lửa: không phun.
//   F5  camera không thấy lửa, chỉ IR + khói ở 45 cm: không phun.
//   F6  H SPRAY: nhận 40 50, từ chối min < 10, max > 80, khoảng < 5 cm, khi đang Tự động; cờ 512 trên dòng O.
#include "../robot_config.h"
#include "../hil_node.h"
#include <cmath>
#include <cstdio>
#include <cstring>

using namespace fc;

static int failures = 0;
static void check(bool ok, const char* label) {
  std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", label);
  failures += !ok;
}

static Config cfgV527() {
  Config c = robotConfigV527();
  c.fireNearAdc = 2500; c.fireNearHoldMs = 1000;   // như robot_profile.json (H NEAR)
  c.permitAutoPump = true;
  return c;
}
// V5.26 trên xe: vòi coi như trên servo dọc, cần mốc H MOUNT (chưa đo), tầm 15..25 cm.
static Config cfgV526() {
  Config c = cfgV527();
  c.fixedNozzle = false; c.sprayMinCm = 15.f; c.sprayMaxCm = 25.f; c.backoffMaxMs = 1500; c.nearIrMaxCm = 0;
  return c;
}

// IR giữa theo khoảng cách tới lửa (ngõ DO lấy trung bình): gần thì mạnh, 30-60 cm chỉ còn thấy yếu, xa hơn mất.
static uint16_t midIr(float d, uint32_t t) {
  if (d <= 28.f) return (uint16_t)(1100 + (t / 50 % 3) * 150);
  if (d <= 60.f) return (uint16_t)(2900 + (t / 50 % 3) * 150);
  return 4095;
}

struct Rig {
  Core core;
  uint32_t now = 0, seq = 0, ping = 0;
  float dist, echoCm, x, y;
  float backPerTick = 0.25f, fwdPerTick = 0.1f, xPerPivotTick = 0.01f;
  uint32_t reverseMs = 0, forwardMs = 0, pivotMs = 0, pumpMs = 0;
  float minDist, maxDist, sprayStartCm = -1, tiltFirst = NAN, tiltMin = 1e9f, tiltMax = -1e9f;
  bool pumped = false, mountBlocked = false;
  Rig(Config c, float d, float x0 = 0.02f, float y0 = -0.5f)
      : core((c.camTransitMaxMs = 0, c)), dist(d), echoCm(d), x(x0), y(y0), minDist(d), maxDist(d) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
  }
  const Output& tick(bool irSees = true, bool camFire = true) {
    if (now % 60 == 0) { ping = now; echoCm = dist; }
    core.onSonar({echoCm, echoCm > 0}, ping);
    const uint16_t m = irSees ? midIr(dist, now) : 4095;
    const uint16_t side = irSees ? (uint16_t)(x > 0.15f ? 4095 : 3200) : 4095;
    const uint16_t right = irSees ? (uint16_t)(x > 0.15f ? 2600 : 3300) : 4095;
    core.onFlame({{side, m, right}, true}, now);
    core.onSmoke({(int16_t)300, 100, true, true}, now);
    if (now % 100 == 0) core.onCamera({1, ++seq, true, camFire, x, y, 60}, now);
    const Output& o = core.step(now);
    if (o.left < 0 && o.right < 0) { reverseMs += 20; dist += backPerTick; }
    if (o.left > 0 && o.right > 0) { forwardMs += 20; dist -= fwdPerTick; }
    if ((o.left > 0 && o.right < 0) || (o.left < 0 && o.right > 0)) {
      pivotMs += 20; x -= (o.left > o.right ? 1.f : -1.f) * xPerPivotTick;   // xoay phải: lửa trôi sang trái ảnh
    }
    if (o.pump) { if (!pumped) sprayStartCm = dist; pumped = true; pumpMs += 20; }
    if (o.block & B_CAMERA_MOUNT) mountBlocked = true;
    if (std::isnan(tiltFirst)) tiltFirst = o.tiltDeg;
    tiltMin = fminf(tiltMin, o.tiltDeg); tiltMax = fmaxf(tiltMax, o.tiltDeg);
    if (dist < minDist) minDist = dist;
    if (dist > maxDist) maxDist = dist;
    now += 20;
    return o;
  }
  void run(uint32_t ms, bool irSees = true, bool camFire = true) {
    for (uint32_t t = 0; t < ms && !pumped; t += 20) {
      const Output& o = tick(irSees, camFire);
      if (o.reason == R_NEED_OPERATOR) break;
    }
  }
};

int main() {
  // F1
  Rig old1(cfgV526(), 80.f); old1.run(60000);
  Rig new1(cfgV527(), 80.f); new1.run(60000);
  std::printf("    F1 V5.26: phun=%d chặn-mốc=%d gần nhất %.1f | V5.27: phun=%d ở %.1f cm, gần nhất %.1f, tilt %.1f..%.1f\n",
              old1.pumped, old1.mountBlocked, old1.minDist, new1.pumped, new1.sprayStartCm, new1.minDist,
              new1.tiltMin, new1.tiltMax);
  check(!old1.pumped, "F1 tái hiện V5.26: vòi cố định, chưa có mốc -> AUTO không bao giờ phun");
  check(new1.pumped && new1.sprayStartCm >= 40.f && new1.sprayStartCm <= 50.f && new1.minDist >= 38.f &&
        !new1.mountBlocked, "F1 V5.27: tiến từ 80 cm, dừng và phun trong 40..50 cm, không cần mốc");
  check(new1.tiltMax - new1.tiltMin < 0.01f, "F1 V5.27: không ngắm dọc (góc tilt của lõi không đổi)");

  // F2
  Rig new2(cfgV527(), 20.f); new2.run(30000);
  std::printf("    F2 V5.27: lùi %u ms, tiến %u ms, phun=%d ở %.1f cm\n", new2.reverseMs, new2.forwardMs, new2.pumped,
              new2.sprayStartCm);
  check(new2.pumped && new2.sprayStartCm >= 40.f && new2.sprayStartCm <= 50.f && new2.reverseMs > 0 &&
        new2.reverseMs <= cfgV527().backoffMaxMs && new2.forwardMs == 0,
        "F2 V5.27: lửa ở 20 cm -> lùi thẳng về 40..50 cm rồi phun, không tiến");

  // F3
  Rig new3(cfgV527(), 45.f, 0.45f); new3.run(30000);
  std::printf("    F3 V5.27: xoay %u ms, tiến %u ms, lùi %u ms, phun=%d ở %.1f cm, x cuối %.2f\n", new3.pivotMs,
              new3.forwardMs, new3.reverseMs, new3.pumped, new3.sprayStartCm, new3.x);
  check(new3.pumped && new3.pivotMs > 0 && std::fabs(new3.x) <= cfgV527().aimTol + 0.02f &&
        new3.sprayStartCm >= 40.f && new3.sprayStartCm <= 50.f,
        "F3 V5.27: lửa lệch ngang ở 45 cm -> xoay thân vào giữa ảnh rồi phun");

  // F4
  Rig new4(cfgV527(), 45.f); new4.run(30000, false, true);
  check(!new4.pumped, "F4 V5.27: IR giữa không thấy lửa ở 45 cm (vật chắn) -> không phun");

  // F5
  Rig new5(cfgV527(), 45.f); new5.run(30000, true, false);
  check(!new5.pumped, "F5 V5.27: camera không thấy lửa -> không phun");

  // F6
  {
    HilNode node(robotConfig());
    char reply[64];
    node.core.requestMode(MODE_MANUAL, 0);
    node.core.step(0);
    auto spray = [&](const char* line) {
      char buf[48]; std::snprintf(buf, sizeof buf, "%s", line);
      node.sprayCommand(buf, true, reply, sizeof reply);
      return strstr(reply, "K HSPRAY 1") != nullptr;
    };
    const bool ok = spray("H SPRAY 40 50") && node.core.cfg.sprayMinCm == 40.f && node.core.cfg.sprayMaxCm == 50.f;
    const bool rej = !spray("H SPRAY 5 50") && !spray("H SPRAY 40 90") && !spray("H SPRAY 45 48") &&
                     !spray("H SPRAY 40") && !spray("H SPRAY 40 50 x");
    char buf[48]; std::snprintf(buf, sizeof buf, "H SPRAY 30 45");
    const bool offOnly = !node.sprayCommand(buf, false, reply, sizeof reply) || strstr(reply, "K HSPRAY 0");
    node.core.requestMode(MODE_AUTO, 0); node.core.step(20);
    const bool autoRej = !spray("H SPRAY 30 45") && node.core.cfg.sprayMinCm == 40.f;
    char line[256]; node.step(40, line, sizeof line);
    unsigned long ms; int l, r; float pan, tilt; int pump; unsigned st, rs, votes, flags = 0;
    std::sscanf(line, "O %lu %d %d %f %f %d %u %u %u %u", &ms, &l, &r, &pan, &tilt, &pump, &st, &rs, &votes, &flags);
    check(ok && rej && offOnly && autoRej && (flags & 512u),
          "F6 H SPRAY: nhận 40 50; từ chối sai dạng, ngoài 10..80, khoảng < 5 cm, tải bật, Tự động; cờ 512 vòi cố định");
  }

  std::printf("%s\n", failures ? "CÓ LỖI" : "TẤT CẢ ĐẠT");
  return failures ? 1 : 0;
}
