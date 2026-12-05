// V5.24 — dựng lại từ video xe thật ngày 03/12/2026 (V5.23 + app V2.21) và yêu cầu "phun ở 15..25 cm, quá gần thì tự lùi".
//   T1  lửa giấy ở 16-17 cm: lúc đầu IR giữa yếu -> bị coi là vật chắn, xe dừng chờ người; lửa cháy to (IR giữa mạnh,
//       camera thấy lửa): V5.23 đứng yên mãi (16 cm < 25); V5.24 tự thử lại, ngắm và phun ngay tại chỗ, không lăn bánh.
//   T2  lửa đã xác nhận ở 10 cm: V5.24 lùi thẳng từng nhịp tới >= 18 cm rồi phun; V5.23 không bao giờ lùi, không phun.
//   T3  lùi mà khoảng cách không tăng (bánh kẹt / vướng phía sau): dừng sau 2 nhịp, chờ người, không phun.
//   T4  vật chắn (IR giữa không thấy lửa) ở 10 cm, camera thấy lửa phía sau: KHÔNG lùi, không phun.
//   T5  đang lùi thì mất hết bằng chứng: dừng bánh ngay; dừng khẩn khi đang lùi: bánh về 0 ngay.
//   T6  lùi chậm (mỗi nhịp tăng ít): tổng thời gian lùi trong một lượt <= backoffMaxMs rồi chờ người.
//   T7  H MOUNT trên cấu hình xe: nhận 15..25 cm, từ chối 14 và 26.
#include "../robot_config.h"
#include "../hil_node.h"
#include <cstdio>
#include <cstring>
#include <initializer_list>

using namespace fc;

static int failures = 0;
static void check(bool ok, const char* label) {
  std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", label);
  failures += !ok;
}

// V5.24 trên xe: robotConfig (15..25 cm, lùi ngắn) + H NEAR 2500 1000 + mốc vòi đo ở 20 cm.
static Config cfgV524() {
  Config c = robotConfigV526();
  c.fireNearAdc = 2500; c.fireNearHoldMs = 1000;
  c.fixedCameraPitchCalibrated = true; c.fixedCameraCenterTiltDeg = -10.f; c.fixedCameraRangeCm = 20.f;
  c.permitAutoPump = true;
  return c;
}
// V5.23 trên xe: tầm 25..35 cm, không lùi; mốc vòi đo ở 30 cm như hướng dẫn cũ.
static Config cfgV523() {
  Config c = robotConfigV526();
  c.sprayMaxCm = 35.f; c.sprayMinCm = 0.f; c.fixedCameraRangeToleranceCm = 2.f; c.nearBackoff = false;
  c.fireNearAdc = 2500; c.fireNearHoldMs = 1000;
  c.fixedCameraPitchCalibrated = true; c.fixedCameraCenterTiltDeg = -10.f; c.fixedCameraRangeCm = 30.f;
  c.permitAutoPump = true;
  return c;
}

struct Rig {
  Core core;
  uint32_t now = 0, seq = 0, ping = 0;
  float dist, echoCm;
  float backPerTick = 0.25f;       // ~12 cm/s khi lùi ở PWM 130 (sim2d: vùng chết 70, 40 cm/s ở 255)
  float fwdPerTick = 0.1f;
  uint32_t reverseMs = 0, forwardMs = 0, pumpMs = 0;
  float minDist, maxDist, sprayStartCm = -1;
  bool pumped = false;
  Rig(Config c, float d) : core((c.camTransitMaxMs = 0, c)), dist(d), echoCm(d), minDist(d), maxDist(d) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
  }
  // Một chu kỳ 20 ms; siêu âm phát mỗi 60 ms, ảnh mỗi 100 ms. Bánh quay thì khoảng cách tới lửa đổi theo.
  const Output& tick(uint16_t l, uint16_t m, uint16_t r, bool camOk, bool camFire, float x, int16_t smokeOver = 0) {
    if (now % 60 == 0) { ping = now; echoCm = dist; }
    core.onSonar({echoCm, echoCm > 0}, ping);
    core.onFlame({{l, m, r}, true}, now);
    core.onSmoke({(int16_t)(100 + smokeOver), 100, true, true}, now);
    if (now % 100 == 0) core.onCamera({1, ++seq, camOk, camFire, x, 0, 60}, now);
    const Output& o = core.step(now);
    if (o.left < 0 && o.right < 0) { reverseMs += 20; dist += backPerTick; }
    if (o.left > 0 && o.right > 0) { forwardMs += 20; dist -= fwdPerTick; }
    if (o.pump) { if (!pumped) sprayStartCm = dist; pumped = true; pumpMs += 20; }
    if (dist < minDist) minDist = dist;
    if (dist > maxDist) maxDist = dist;
    now += 20;
    return o;
  }
};

// T1: giai đoạn A (IR giữa yếu 3400..4095, IR trái thấy lửa, camera thấy lửa) cho tới khi xe dừng chờ người,
// giai đoạn B: lửa cháy to — IR giữa mạnh ~1000, camera thấy lửa.
struct T1 { bool parked = false, aim = false, pumped = false; uint32_t moveMs = 0; float sprayCm = -1; };
static T1 runT1(Config c) {
  Rig g(c, 16.5f); T1 r;
  uint32_t parkedAt = 0;
  for (uint32_t t = 0; t < 120000; t += 20) {
    const bool grown = parkedAt && t >= parkedAt + 2000;
    const uint16_t mid = grown ? (uint16_t)(900 + (t / 50 % 3) * 150) : (uint16_t)(3400 + (t / 50 % 2) * 695);
    const Output& o = g.tick(2400, mid, 4095, true, true, 0.02f, 200);
    if (!parkedAt && o.reason == R_NEED_OPERATOR) { parkedAt = t; r.parked = true; }
    if (grown) r.aim |= o.state == ST_AIM || o.state == ST_SPRAY;
    if (g.pumped) break;
  }
  r.pumped = g.pumped; r.moveMs = g.reverseMs + g.forwardMs; r.sprayCm = g.sprayStartCm;
  return r;
}

// T2: lửa đã xác nhận (camera + IR giữa mạnh) ở 10 cm ngay trước mặt.
static Rig runT2(Config c, float start = 10.f, float backPerTick = 0.25f, uint32_t maxMs = 30000) {
  Rig g(c, start); g.backPerTick = backPerTick;
  for (uint32_t t = 0; t < maxMs; t += 20) {
    const Output& o = g.tick(2400, (uint16_t)(800 + (t / 50 % 3) * 200), 2600, true, true, 0.01f, 200);
    if (g.pumped || o.reason == R_NEED_OPERATOR) break;
  }
  return g;
}

int main() {
  // T1
  const T1 old1 = runT1(cfgV523()), new1 = runT1(cfgV524());
  std::printf("    T1 V5.23: chờ-người=%d aim=%d phun=%d | V5.24: chờ-người=%d aim=%d phun=%d ở %.1f cm, lăn bánh %u ms\n",
              old1.parked, old1.aim, old1.pumped, new1.parked, new1.aim, new1.pumped, new1.sprayCm, new1.moveMs);
  check(old1.parked && !old1.pumped, "T1 tái hiện V5.23: lửa 16-17 cm -> dừng chờ người, không phun");
  check(new1.parked && new1.aim && new1.pumped && new1.sprayCm >= 15.f && new1.sprayCm <= 25.f && new1.moveMs == 0,
        "T1 V5.24: lửa cháy to ở 16-17 cm -> tự thử lại, phun tại chỗ trong 15..25 cm, không lăn bánh");

  // T2
  Rig old2 = runT2(cfgV523()), new2 = runT2(cfgV524());
  std::printf("    T2 V5.23: lùi %u ms phun=%d | V5.24: lùi %u ms, tiến %u ms, xa nhất %.1f cm, phun=%d ở %.1f cm\n",
              old2.reverseMs, old2.pumped, new2.reverseMs, new2.forwardMs, new2.maxDist, new2.pumped, new2.sprayStartCm);
  check(old2.reverseMs == 0 && !old2.pumped, "T2 V5.23: lửa ở 10 cm -> không lùi, không phun");
  check(new2.pumped && new2.sprayStartCm >= 15.f && new2.sprayStartCm <= 25.f && new2.reverseMs > 0 &&
        new2.reverseMs <= cfgV524().backoffMaxMs && new2.forwardMs == 0 && new2.maxDist <= 25.f,
        "T2 V5.24: lửa ở 10 cm -> lùi thẳng vào 15..25 cm rồi phun, không tiến, không vượt tầm");

  // T3: lùi mà khoảng cách không đổi
  Rig g3 = runT2(cfgV524(), 10.f, 0.f);
  const Output& o3 = g3.core.output();
  std::printf("    T3 lùi %u ms, kết thúc %s/%s nguyên nhân 0x%lx\n", g3.reverseMs, stateName(o3.state), reasonName(o3.reason),
              (unsigned long)o3.operatorCause);
  check(o3.reason == R_NEED_OPERATOR && (o3.operatorCause & B_MOUNT_RANGE) && !g3.pumped &&
        g3.reverseMs <= 2 * cfgV524().backoffBurstMs + 100,
        "T3 lùi mà khoảng cách không tăng -> dừng sau 2 nhịp, chờ người, không phun");

  // T4: vật chắn 10 cm che IR giữa, camera + khói thấy lửa phía sau
  {
    Rig g(cfgV524(), 10.f);
    for (uint32_t t = 0; t < 40000; t += 20) g.tick(4095, 4095, 4095, true, true, 0.0f, 200);
    std::printf("    T4 vật chắn: lùi %u ms, tiến %u ms, phun=%d, cuối %s/%s\n", g.reverseMs, g.forwardMs, g.pumped,
                stateName(g.core.output().state), reasonName(g.core.output().reason));
    check(g.reverseMs == 0 && !g.pumped, "T4 vật chắn (IR giữa không thấy lửa) ở 10 cm -> không lùi, không phun");
  }

  // T5: mất bằng chứng / dừng khẩn khi đang lùi
  {
    Rig g(cfgV524(), 8.f); g.backPerTick = 0.05f;
    uint32_t lostAt = 0, reverseAfterLoss = 0;
    for (uint32_t t = 0; t < 20000; t += 20) {
      const bool lost = lostAt && t >= lostAt;
      const Output& o = lost ? g.tick(4095, 4095, 4095, true, false, 0.0f, 0)
                             : g.tick(2400, 900, 2600, true, true, 0.01f, 200);
      if (!lostAt && o.state == ST_BACKOFF && o.left < 0) lostAt = t + 20;
      if (lost && o.left < 0) reverseAfterLoss += 20;
    }
    std::printf("    T5 mất bằng chứng lúc %u ms: còn lùi %u ms sau đó\n", lostAt, reverseAfterLoss);
    check(lostAt && reverseAfterLoss <= 20, "T5 đang lùi mà mất hết bằng chứng -> dừng bánh ngay");

    Rig e(cfgV524(), 8.f); e.backPerTick = 0.05f;
    bool hit = false, stopped = false;
    for (uint32_t t = 0; t < 20000 && !hit; t += 20) {
      const Output& o = e.tick(2400, 900, 2600, true, true, 0.01f, 200);
      if (o.state == ST_BACKOFF && o.left < 0) {
        e.core.estop(e.now);
        const Output& s = e.core.output();
        stopped = s.left == 0 && s.right == 0 && !s.pump && s.state == ST_ESTOP;
        const Output& n = e.tick(2400, 900, 2600, true, true, 0.01f, 200);
        stopped = stopped && n.left == 0 && n.right == 0;
        hit = true;
      }
    }
    check(hit && stopped, "T5 dừng khẩn khi đang lùi -> bánh về 0 ngay");
  }

  // T6: mỗi nhịp lùi chỉ thêm ~1,5 cm, lửa ở 5 cm: hết thời gian lùi của lượt thì chờ người
  {
    Rig g = runT2(cfgV524(), 5.f, 0.12f, 60000);
    const Output& o = g.core.output();
    std::printf("    T6 lùi %u ms (giới hạn %u), %.1f -> %.1f cm, kết thúc %s nguyên nhân 0x%lx\n", g.reverseMs,
                (unsigned)cfgV524().backoffMaxMs, 5.f, g.dist, reasonName(o.reason), (unsigned long)o.operatorCause);
    check(o.reason == R_NEED_OPERATOR && (o.operatorCause & B_MOUNT_RANGE) && !g.pumped &&
          g.reverseMs == cfgV524().backoffMaxMs,
          "T6 lùi tối đa backoffMaxMs trong một lượt rồi chờ người, không phun");
  }

  // T7: H MOUNT theo tầm 15..25 cm
  {
    HilNode node(robotConfigV526());
    char reply[64];
    node.core.requestMode(MODE_MANUAL, 0);
    node.core.step(0);
    auto mount = [&](const char* line) {
      char buf[48]; std::snprintf(buf, sizeof buf, "%s", line);
      node.mountCommand(buf, true, reply, sizeof reply);
      return strstr(reply, "K HMOUNT 1") != nullptr;
    };
    const bool ok20 = mount("H MOUNT -10 1 20") && node.core.cfg.fixedCameraRangeCm == 20.f;
    const bool ok15 = mount("H MOUNT -10 1 15"), ok25 = mount("H MOUNT -10 1 25");
    const bool no14 = !mount("H MOUNT -10 1 14"), no26 = !mount("H MOUNT -10 1 26");
    check(ok20 && ok15 && ok25 && no14 && no26, "T7 H MOUNT trên xe: nhận 15..25 cm, từ chối 14 và 26");
  }

  // Both inclusive spray limits, followed by an actual out-of-band echo during continuous spraying.
  for (float edge : {15.f, 25.f}) {
    Config c = cfgV524(); c.continuousWetPump = true; c.wetSpraySightTimeoutMs = 5000;
    Rig g = runT2(c, edge);
    bool stationary = g.forwardMs == 0 && g.reverseMs == 0;
    bool cut = false;
    g.dist = edge == 15.f ? 14.9f : 25.1f;
    for (int i = 0; i < 4; ++i) {
      const auto& o = g.tick(2400, 900, 2600, true, true, 0, 200);
      if (g.ping == g.now - 20) {
        cut = !o.pump && !o.left && !o.right && o.reason == R_OUT_OF_RANGE;
        break;
      }
    }
    check(stationary && g.pumped && cut, edge == 15.f ? "15.0 cm sprays, 14.9 cm cuts pump" :
                                                       "25.0 cm sprays, 25.1 cm cuts pump");
  }

  for (bool loseCamera : {false, true}) {
    Rig g(cfgV524(), 10.f); bool tested = false;
    for (int i = 0; i < 800 && !tested; ++i) {
      const auto& o = g.tick(2400, 900, 2600, true, true, 0, 200);
      if (o.state != ST_BACKOFF || o.left >= 0) continue;
      // IR and smoke still vote. A new negative image or a failed echo alone must cut reverse this tick.
      if (loseCamera) g.core.onCamera({1, ++g.seq, true, false, 0, 0, 0}, g.now);
      else g.core.onSonar({0, false}, g.now);
      const auto& stopped = g.core.step(g.now);
      tested = !stopped.left && !stopped.right && !stopped.pump;
      break;
    }
    check(tested, loseCamera ? "new negative camera frame stops reverse with two remaining votes" :
                               "invalid sonar echo stops an active reverse burst");
  }

  // An edge calibration narrows the usable band to the overlap of +/-5 cm and 15..25 cm.
  Config edgeMount = cfgV524(); edgeMount.fixedCameraRangeCm = 15;
  Rig approach = runT2(edgeMount, 26);
  check(approach.pumped && approach.forwardMs && approach.reverseMs == 0 &&
        approach.sprayStartCm >= 15 && approach.sprayStartCm <= 20,
        "15 cm mount: approach from 26 cm to the calibrated band before spraying");

  std::printf("%s\n", failures ? "CÓ LỖI" : "TẤT CẢ ĐẠT");
  return failures ? 1 : 0;
}
