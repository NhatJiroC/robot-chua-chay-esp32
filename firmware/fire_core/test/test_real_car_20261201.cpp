// Cảnh dựng lại từ ba video xe thật ngày 01/12/2026 (V5.18 / V5.21 / V5.22), chạy trên cấu hình V5.22 và V5.23.
//   R1  lửa giấy 25 cm, cảm biến giữa chập chờn 500..1700: V5.22 coi chính đám lửa là vật chắn; V5.23 tới AIM rồi phun.
//   R2  vật chắn thật che cảm biến lửa (IR giữa 4095 hoặc yếu 3000..3600), camera vẫn thấy lửa phía sau: V5.23 vẫn chặn.
//   R3  bộ nhận diện chớp "thấy lửa" <-> "nghi" khi đang tiến: V5.22 dừng xác nhận lại liên tục; V5.23 đi tiếp.
//   R4  đã dừng chờ người vì vật chắn, vật được dỡ đi, lửa ngay trước mặt: V5.23 tự thử lại; V5.22 đứng chờ người.
//   R5  lệnh "H NEAR": chỉ nhận ở Thủ công khi tải TẮT, kiểm tra miền giá trị.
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

// V5.24 đổi tầm phun của xe thành 15..25 cm và thêm lùi ngắn; V5.22 / V5.23 phun 25..35 cm, không bao giờ lùi.
static void tamPhunCu(Config& c) {
  c.sprayMaxCm = 35.f; c.sprayMinCm = 0.f; c.fixedCameraRangeToleranceCm = 2.f; c.nearBackoff = false;
}
// V5.22 trên xe: robotConfig cũ + fireNearAdc mặc định 1000 (không có H NEAR), không giữ đỉnh, không giữ phiếu.
static Config cfgV522() {
  Config c = robotConfigV527();
  tamPhunCu(c);
  c.fireNearHoldMs = 0; c.evidenceHoldMs = 0; c.operatorAutoRecover = false;
  c.fireNearAdc = 1000;
  return c;
}
// V5.23 trên xe: robotConfig + H NEAR 2500 1000 do app gửi từ robot_profile.json.
static Config cfgV523() {
  Config c = robotConfigV527();
  tamPhunCu(c);
  c.fireNearAdc = 2500; c.fireNearHoldMs = 1000;
  return c;
}
static void mountAndWater(Config& c, float rangeCm) {
  c.fixedCameraPitchCalibrated = true; c.fixedCameraCenterTiltDeg = -10.f; c.fixedCameraRangeCm = rangeCm;
  c.permitAutoPump = true;
}

// Chuỗi ADC cảm biến giữa đọc từ đồ thị video 3 lúc 17:31:23..38 (lửa giấy 23-27 cm), đổi mỗi dòng R 50 ms.
static const uint16_t kFlicker[] = {1650, 1205, 900, 1500, 620, 1400, 1700, 980, 560, 1300, 1600, 1100, 700, 1550};
static uint16_t flicker(uint32_t ms, uint16_t offset = 0) {
  const unsigned n = sizeof kFlicker / sizeof kFlicker[0];
  const unsigned v = kFlicker[(ms / 50) % n] + offset;
  return (uint16_t)(v > 4095 ? 4095 : v);
}

struct Rig {
  Core core;
  uint32_t now = 0, seq = 0, ping = 0;
  explicit Rig(Config c) : core((c.camTransitMaxMs = 0, c)) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
  }
  // Một chu kỳ 20 ms như dòng S của app; siêu âm phát mỗi 60 ms, ảnh mỗi 100 ms.
  const Output& tick(uint16_t l, uint16_t m, uint16_t r, float sonarCm, bool camOk, bool camFire, float x,
                     int16_t smokeOver = 0) {
    if (now % 60 == 0) ping = now;
    core.onSonar({sonarCm, sonarCm > 0}, ping);
    core.onFlame({{l, m, r}, true}, now);
    core.onSmoke({(int16_t)(100 + smokeOver), 100, true, true}, now);
    if (now % 100 == 0) core.onCamera({1, ++seq, camOk, camFire, x, 0, 60}, now);
    const Output& o = core.step(now);
    now += 20;
    return o;
  }
};

static bool blockedReason(const Output& o) {
  return o.state == ST_DETOUR || o.reason == R_PATH_BLOCKED || (o.block & B_PATH_BLOCKED);
}

// R1
struct R1 { bool blocked = false, aim = false, spray = false, moved = false, operatorStop = false; };
static R1 runR1(Config c) {
  mountAndWater(c, 25.f);
  Rig g(c); R1 r;
  for (uint32_t t = 0; t < 30000; t += 20) {
    const Output& o = g.tick(2400, flicker(t), 1600, 25.f, true, true, 0.02f);
    r.blocked |= blockedReason(o);
    r.aim |= o.state == ST_AIM;
    r.spray |= o.pump;
    r.moved |= o.left != 0 || o.right != 0;
    r.operatorStop |= o.reason == R_NEED_OPERATOR;
  }
  return r;
}

// R2: kind 0 = IR giữa bị che hẳn (4095), có khói; kind 1 = IR giữa chập chờn yếu 3000..3600 (lửa xa sau vật).
static bool runR2(Config c, int kind, bool& pumped) {
  mountAndWater(c, 30.f);
  Rig g(c); bool blocked = false; pumped = false;
  for (uint32_t t = 0; t < 20000; t += 20) {
    const uint16_t m = kind == 0 ? 4095 : (uint16_t)(3000 + (t / 50 % 2) * 600);
    const Output& o = g.tick(4095, m, 4095, 30.f, true, true, 0.0f, 200);
    blocked |= blockedReason(o);
    pumped |= o.pump;
  }
  return blocked;
}

// R3: đang tiến ở 90 cm, camera + khói là hai phiếu; bộ nhận diện chớp sang "nghi" (ok=0) 300 ms trong mỗi 700 ms.
struct R3 { unsigned recheckTicks = 0, forwardTicks = 0; bool approach = false; };
static R3 runR3(Config c) {
  Rig g(c); R3 r;
  float dist = 90.f;
  for (uint32_t t = 0; t < 12000; t += 20) {
    const bool approaching = r.approach;
    const bool nghi = approaching && (t % 700) >= 400;
    const Output& o = g.tick(4095, 4095, 4095, dist, !nghi, true, 0.0f, 200);
    r.approach |= o.state == ST_APPROACH;
    if (o.reason == R_RECHECK_EVIDENCE) ++r.recheckTicks;
    if (o.left > 0 && o.right > 0) { ++r.forwardTicks; dist = dist > 45.f ? dist - 0.05f : dist; }
  }
  return r;
}

// R4: vật chắn 30 cm che IR (camera + khói thấy lửa) cho tới khi xe dừng chờ người; dỡ vật, lửa ở 26 cm ngay trước.
struct R4 { bool parked = false, resumed = false, aim = false, pumped = false, movedWhileBlocked = false; };
static R4 runR4(Config c) {
  mountAndWater(c, 26.f);
  Rig g(c); R4 r;
  uint32_t parkedAt = 0;
  for (uint32_t t = 0; t < 140000; t += 20) {
    const bool removed = parkedAt && t >= parkedAt + 3000;
    const Output& o = removed ? g.tick(2400, flicker(t), 1600, 26.f, true, true, 0.02f, 200)
                              : g.tick(4095, 4095, 4095, 30.f, true, true, 0.0f, 200);
    if (!parkedAt && o.reason == R_NEED_OPERATOR && (o.operatorCause & B_PATH_BLOCKED)) { parkedAt = t; r.parked = true; }
    if (!removed) { r.movedWhileBlocked |= (o.left > 0 && o.right > 0); r.pumped |= o.pump; }
    if (removed && o.reason != R_NEED_OPERATOR && o.state != ST_IDLE) r.resumed = true;
    if (removed) r.aim |= o.state == ST_AIM || o.state == ST_SPRAY;
    if (r.aim) break;
  }
  return r;
}

static void testNearCommand() {
  HilNode node(robotConfig());
  char reply[64];
  node.core.requestMode(MODE_MANUAL, 0);
  node.core.step(0);
  char ok1[] = "H NEAR 2600 800";
  node.nearCommand(ok1, true, reply, sizeof reply);
  const bool applied = strstr(reply, "K HNEAR 1") && node.core.cfg.fireNearAdc == 2600 && node.core.cfg.fireNearHoldMs == 800;
  char on[] = "H NEAR 3000 800";
  node.nearCommand(on, false, reply, sizeof reply);
  const bool loadOnRejected = strstr(reply, "K HNEAR 0") && node.core.cfg.fireNearAdc == 2600;
  char bad1[] = "H NEAR 5000 800", bad2[] = "H NEAR 2000 9000", bad3[] = "H NEAR 2000", bad4[] = "H NEAR 2000 800 x";
  bool rangeRejected = true;
  for (char* b : {bad1, bad2, bad3, bad4}) {
    node.nearCommand(b, true, reply, sizeof reply);
    rangeRejected = rangeRejected && strstr(reply, "K HNEAR 0");
  }
  node.core.requestMode(MODE_AUTO, 20);
  node.core.step(20);
  char inAuto[] = "H NEAR 1000 0";
  node.nearCommand(inAuto, true, reply, sizeof reply);
  const bool autoRejected = strstr(reply, "K HNEAR 0") && node.core.cfg.fireNearAdc == 2600;
  check(applied && loadOnRejected && rangeRejected && autoRejected && node.core.cfg.fireNearAdc == 2600,
        "R5 H NEAR: nhận ở Thủ công khi tải tắt; từ chối khi tải bật, đang AUTO hoặc sai miền");
}

int main() {
  const R1 old1 = runR1(cfgV522()), new1 = runR1(cfgV523());
  std::printf("    R1 V5.22: chặn=%d aim=%d phun=%d chờ-người=%d | V5.23: chặn=%d aim=%d phun=%d\n",
              old1.blocked, old1.aim, old1.spray, old1.operatorStop, new1.blocked, new1.aim, new1.spray);
  check(old1.blocked && !old1.spray, "R1 tái hiện lỗi V5.22: lửa giấy 25 cm bị coi là vật chắn, không phun");
  check(!new1.blocked && new1.aim && new1.spray, "R1 V5.23: không coi lửa là vật chắn, tới AIM và phun");

  for (int kind = 0; kind < 2; ++kind) {
    bool pumped = false;
    const bool blocked = runR2(cfgV523(), kind, pumped);
    check(blocked && !pumped, kind == 0 ? "R2 V5.23: vật chắn che IR, camera thấy lửa phía sau -> vẫn chặn, không phun"
                                        : "R2 V5.23: IR giữa chập chờn yếu 3000..3600 -> vẫn coi là vật chắn");
  }

  const R3 old3 = runR3(cfgV522()), new3 = runR3(cfgV523());
  std::printf("    R3 V5.22: dừng-xác-nhận=%u nhịp, tiến=%u nhịp | V5.23: dừng-xác-nhận=%u, tiến=%u\n",
              old3.recheckTicks, old3.forwardTicks, new3.recheckTicks, new3.forwardTicks);
  check(old3.approach && new3.approach, "R3 cả hai bản đều vào APPROACH");
  check(old3.recheckTicks > 0, "R3 tái hiện V5.22: ảnh chớp làm xe dừng xác nhận lại");
  check(new3.recheckTicks == 0 && new3.forwardTicks > old3.forwardTicks,
        "R3 V5.23: còn phiếu khói thì ảnh chớp không làm xe dừng, đi được xa hơn");

  const R4 old4 = runR4(cfgV522()), new4 = runR4(cfgV523());
  std::printf("    R4 V5.22: dừng-chờ=%d tự-thử-lại=%d aim=%d | V5.23: dừng-chờ=%d tự-thử-lại=%d aim=%d\n",
              old4.parked, old4.resumed, old4.aim, new4.parked, new4.resumed, new4.aim);
  check(old4.parked && !old4.resumed, "R4 tái hiện V5.22: đã chờ người vì vật chắn thì đứng yên mãi");
  check(new4.parked && new4.resumed && new4.aim && !new4.movedWhileBlocked && !new4.pumped,
        "R4 V5.23: vật được dỡ, lửa ngay trước -> tự thử lại tới AIM; lúc còn vật không tiến, không phun");

  testNearCommand();
  std::printf("%s\n", failures ? "CÓ LỖI" : "TẤT CẢ ĐẠT");
  return failures ? 1 : 0;
}
