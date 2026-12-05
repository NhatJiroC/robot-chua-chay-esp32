// V5.28 — dựng từ hai video xe thật ngày 05/12/2026 (18:06 và 18:23):
//   * Nước rơi lệch TRÁI tâm ảnh: đo ở ~46 cm tia nước chạm chậu tại x = -0.23, y = +0.03 (thang -1..1 của gói C), trong
//     khi khung lửa ở gần giữa ảnh -> nước trượt qua trái/trên ngọn nến.
//   * Người dùng: tầm phun hiệu quả 46..60 cm; lùi "lực quá yếu, giật cục rất ngắn" (lửa 18 cm mất lâu mới ra tầm);
//     không có lửa thì xoay CẢ THÂN 360° (camera không quay ngang) hoặc đi tuần, gặp tường lùi một chút rồi quay.
//   G1  lửa ở giữa ảnh, 52 cm: V5.27 phun khi lửa ở giữa ảnh (lệch chỗ nước rơi 0.23); V5.28 xoay cho lửa về x ~ -0.23
//       rồi mới phun.
//   G2  bắt đầu 90 cm: V5.28 tiến, dừng và phun trong 46..60 cm.
//   G3  lửa ở 18 cm: V5.27 lùi từng nhịp 130 PWM; V5.28 lùi một mạch 190 PWM -> ra tầm nhanh hơn, ít lần khựng.
//   G4  lùi mà bánh trượt (khoảng cách không tăng): V5.28 dừng sau ~1 s, chờ người, không lùi mãi.
//   G5  lửa lệch ngang ở 20 cm (quá gần để xoay): V5.27 đứng chờ khoảng hở; V5.28 lùi ra rồi xoay căn rồi phun.
//   G6  phòng 300 x 200 cm, không có lửa: xoay nhìn quanh rồi đi tuần; không lao vào tường; gặp tường thì lùi + quay;
//       không bơm.
//   G7  đang tuần tra mà camera thấy lửa: bánh dừng ngay vòng đó, chuyển sang xác minh.
//   G8  không có ảnh camera: không tuần tra.
//   G9  patrol 1 (chỉ xoay nhìn): không bao giờ tiến; H AIM / H PATROL nhận và từ chối đúng.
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

static Config withNear(Config c) {
  c.fireNearAdc = 2500; c.fireNearHoldMs = 1000;   // như robot_profile.json (H NEAR)
  c.permitAutoPump = true;
  return c;
}
static Config cfgV527() { return withNear(robotConfigV527()); }
static Config cfgV528() { return withNear(robotConfig()); }

// Tốc độ bánh trên sàn theo PWM (vùng chết ~70): 190 -> 0,5 cm mỗi vòng 20 ms (25 cm/s), 130 -> 0,25 cm.
static float cmPerTick(int pwm) {
  const int a = pwm < 0 ? -pwm : pwm;
  return a <= 70 ? 0.f : (a - 70) * (0.5f / 120.f);
}
// IR giữa theo khoảng cách tới lửa: gần thì mạnh, 30..65 cm chỉ còn thấy yếu, xa hơn mất.
static uint16_t midIr(float d, uint32_t t) {
  if (d <= 28.f) return (uint16_t)(1100 + (t / 50 % 3) * 150);
  if (d <= 65.f) return (uint16_t)(2900 + (t / 50 % 3) * 150);
  return 4095;
}

struct FireRig {
  Core core;
  uint32_t now = 0, seq = 0, ping = 0;
  float dist, echoCm, x, y;
  bool stuck = false;
  uint32_t reverseMs = 0, forwardMs = 0, pivotMs = 0, firstPumpMs = 0, reverseStops = 0;
  float minDist, sprayStartCm = -1, sprayX = NAN;
  bool pumped = false, wasReversing = false;
  FireRig(Config c, float d, float x0, float y0 = -0.5f)
      : core((c.camTransitMaxMs = 0, c)), dist(d), echoCm(d), x(x0), y(y0), minDist(d) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
  }
  const Output& tick() {
    if (now % 60 == 0) { ping = now; echoCm = dist; }
    core.onSonar({echoCm, echoCm > 0}, ping);
    const uint16_t m = midIr(dist, now);
    const uint16_t left = x < -0.35f ? 2600 : 3300, right = x > 0.35f ? 2600 : 3300;
    core.onFlame({{left, m, right}, true}, now);
    core.onSmoke({(int16_t)300, 100, true, true}, now);
    if (now % 100 == 0) core.onCamera({1, ++seq, true, true, x, y, 60}, now);
    const Output& o = core.step(now);
    const bool rev = o.left < 0 && o.right < 0;
    if (rev) { reverseMs += 20; if (!stuck) dist += cmPerTick(o.left); }
    if (wasReversing && !rev) ++reverseStops;
    wasReversing = rev;
    if (o.left > 0 && o.right > 0) { forwardMs += 20; dist -= cmPerTick(o.left); }
    if ((o.left > 0 && o.right < 0) || (o.left < 0 && o.right > 0)) {
      pivotMs += 20; x -= (o.left > o.right ? 1.f : -1.f) * 0.01f;   // xoay phải: lửa trôi sang trái ảnh
    }
    if (o.pump && !pumped) { pumped = true; sprayStartCm = dist; sprayX = x; firstPumpMs = now; }
    if (dist < minDist) minDist = dist;
    now += 20;
    return o;
  }
  Reason run(uint32_t ms) {
    Reason last = R_NONE;
    for (uint32_t t = 0; t < ms && !pumped; t += 20) {
      last = tick().reason;
      if (last == R_NEED_OPERATOR) break;
    }
    return last;
  }
};

// Phòng chữ nhật, xe là điểm có hướng; siêu âm = khoảng cách ngắn nhất trong búp ±15° tới tường (> 400 cm: ngoài tầm).
struct RoomRig {
  Core core;
  float W = 300, H = 200, px = 150, py = 100, hd = 0;   // hd: độ, ngược chiều kim đồng hồ
  uint32_t now = 0, seq = 0, ping = 0;
  float echo = 0; bool echoOk = false, noTarget = false;
  bool camOn = true, fireAt = false;
  float pivotDeg = 0, fwdCm = 0, backCm = 0, minFront = 1e9f, minWall = 1e9f;
  uint32_t pumpMs = 0, patrolMs = 0, walls = 0, backs = 0, operatorMs = 0;
  bool wasBack = false;
  explicit RoomRig(Config c) : core((c.camTransitMaxMs = 0, c)) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
  }
  float ray(float deg) const {
    const float a = deg * 3.14159265f / 180.f, dx = cosf(a), dy = sinf(a);
    float t = 1e9f;
    if (dx > 1e-6f) t = fminf(t, (W - px) / dx);
    if (dx < -1e-6f) t = fminf(t, -px / dx);
    if (dy > 1e-6f) t = fminf(t, (H - py) / dy);
    if (dy < -1e-6f) t = fminf(t, -py / dy);
    return t;
  }
  float sonar() const { return fminf(ray(hd), fminf(ray(hd - 15.f), ray(hd + 15.f))); }
  const Output& tick() {
    if (now % 60 == 0) {
      ping = now; const float d = sonar();
      echoOk = d <= 400.f; noTarget = !echoOk; echo = echoOk ? d : 0.f;
    }
    core.onSonar({echo, echoOk, noTarget}, ping);
    core.onFlame({{4095, 4095, 4095}, true}, now);
    core.onSmoke({(int16_t)100, 100, true, true}, now);
    if (camOn && now % 100 == 0) core.onCamera({1, ++seq, true, fireAt, 0.5f, 0.f, 60}, now);
    const Output& o = core.step(now);
    const float a = hd * 3.14159265f / 180.f;
    if (o.left > 0 && o.right > 0) { const float v = cmPerTick(o.left); px += v * cosf(a); py += v * sinf(a); fwdCm += v; }
    const bool back = o.left < 0 && o.right < 0;
    if (back) { const float v = cmPerTick(o.left); px -= v * cosf(a); py -= v * sinf(a); backCm += v; }
    if (back && !wasBack) ++backs;
    wasBack = back;
    if ((o.left > 0 && o.right < 0) || (o.left < 0 && o.right > 0)) {
      const float r = 2.0f;                       // quay thật 0,10°/ms (lõi đoán 0,12°/ms)
      hd += o.left > o.right ? -r : r; pivotDeg += r;
    }
    if (o.pump) pumpMs += 20;
    if (o.state == ST_PATROL) patrolMs += 20;
    if (o.reason == R_PATROL_WALL && o.state == ST_PATROL) walls = 1;
    if (o.reason == R_NEED_OPERATOR) operatorMs += 20;
    minFront = fminf(minFront, ray(hd));
    minWall = fminf(minWall, fminf(fminf(px, W - px), fminf(py, H - py)));
    now += 20;
    return o;
  }
};

int main() {
  // G1
  {
    FireRig a(cfgV527(), 52.f, 0.0f); a.run(30000);
    FireRig b(cfgV528(), 52.f, 0.0f); b.run(30000);
    std::printf("    G1 V5.27: phun=%d lửa ở x=%.2f (nước rơi -0.23) | V5.28: phun=%d lửa ở x=%.2f, %.1f cm, xoay %u ms\n",
                a.pumped, a.sprayX, b.pumped, b.sprayX, b.sprayStartCm, b.pivotMs);
    check(a.pumped && std::fabs(a.sprayX) <= 0.15f && std::fabs(a.sprayX + 0.23f) > 0.08f,
          "G1 tái hiện V5.27: phun khi lửa ở giữa ảnh, lệch chỗ nước rơi");
    check(b.pumped && std::fabs(b.sprayX + 0.23f) <= cfgV528().aimTol + 0.03f && b.pivotMs > 0 &&
          b.sprayStartCm >= 46.f && b.sprayStartCm <= 60.f,
          "G1 V5.28: xoay cho lửa về chỗ nước rơi (x ~ -0.23) rồi mới phun, trong 46..60 cm");
  }
  // G2
  {
    FireRig b(cfgV528(), 90.f, -0.23f); b.run(60000);
    std::printf("    G2 V5.28: phun=%d ở %.1f cm, gần nhất %.1f\n", b.pumped, b.sprayStartCm, b.minDist);
    check(b.pumped && b.sprayStartCm >= 46.f && b.sprayStartCm <= 60.f && b.minDist >= 45.f,
          "G2 V5.28: tiến từ 90 cm, dừng và phun trong 46..60 cm");
  }
  // G3
  {
    FireRig a(cfgV527(), 18.f, 0.02f); a.run(30000);
    FireRig b(cfgV528(), 18.f, -0.21f); b.run(30000);
    std::printf("    G3 V5.27: lùi %u ms, khựng %u lần, phun ở %.1f cm lúc %u ms | V5.28: lùi %u ms, khựng %u lần, "
                "phun ở %.1f cm lúc %u ms\n", a.reverseMs, a.reverseStops, a.sprayStartCm, a.firstPumpMs, b.reverseMs,
                b.reverseStops, b.sprayStartCm, b.firstPumpMs);
    check(b.pumped && b.sprayStartCm >= 46.f && b.sprayStartCm <= 60.f && b.forwardMs == 0 &&
          b.reverseMs <= cfgV528().backoffMaxMs && b.reverseStops <= 2,
          "G3 V5.28: lửa 18 cm -> lùi một mạch (<= 2 lần dừng) về 46..60 rồi phun, không tiến");
    check(a.reverseStops >= 4 && (!a.pumped || b.firstPumpMs * 2 < a.firstPumpMs),
          "G3 so với V5.27: V5.28 ra tầm và phun nhanh hơn ít nhất 2 lần, V5.27 khựng nhiều nhịp");
  }
  // G4
  {
    FireRig b(cfgV528(), 20.f, -0.21f); b.stuck = true;
    const Reason r = b.run(30000);
    std::printf("    G4 V5.28 bánh trượt: lùi %u ms, lý do cuối %s, phun=%d\n", b.reverseMs, reasonName(r), b.pumped);
    check(!b.pumped && r == R_NEED_OPERATOR && b.reverseMs <= cfgV528().backoffStallMs + 300,
          "G4 V5.28: lùi mà khoảng cách không tăng -> dừng sau ~1 s, chờ người, không phun");
  }
  // G5
  {
    FireRig a(cfgV527(), 20.f, 0.45f); a.run(40000);
    FireRig b(cfgV528(), 20.f, 0.45f); b.run(40000);
    std::printf("    G5 V5.27: phun=%d, lùi %u ms | V5.28: phun=%d ở %.1f cm, x=%.2f, lùi %u ms, xoay %u ms\n",
                a.pumped, a.reverseMs, b.pumped, b.sprayStartCm, b.sprayX, b.reverseMs, b.pivotMs);
    check(!a.pumped, "G5 tái hiện V5.27: lửa lệch ngang ở 20 cm -> đứng chờ khoảng hở, không phun");
    check(b.pumped && b.reverseMs > 0 && b.pivotMs > 0 && b.sprayStartCm >= 46.f && b.sprayStartCm <= 60.f &&
          std::fabs(b.sprayX + 0.23f) <= cfgV528().aimTol + 0.03f,
          "G5 V5.28: lùi ra tầm trước, rồi xoay căn chỗ nước rơi, rồi phun");
  }
  // G6
  {
    RoomRig r(cfgV528());
    float spinAtFirstDrive = -1;
    for (int i = 0; i < 180000 / 20; ++i) {
      r.tick();
      if (spinAtFirstDrive < 0 && r.fwdCm > 0) spinAtFirstDrive = r.pivotDeg;
    }
    std::printf("    G6 V5.28 tuần tra 180 s: xoay %.0f° (trước đoạn đi đầu %.0f°), tiến %.0f cm, lùi %.0f cm (%u lần), "
                "trán xe gần tường nhất %.1f cm, tâm xe gần tường nhất %.1f cm, chờ người %u ms, bơm %u ms\n",
                r.pivotDeg, spinAtFirstDrive, r.fwdCm, r.backCm, r.backs, r.minFront, r.minWall, r.operatorMs, r.pumpMs);
    check(spinAtFirstDrive >= 250.f, "G6 V5.28: không có lửa -> xoay cả thân nhìn quanh trước khi đi");
    check(r.fwdCm >= 150.f && r.walls && r.pumpMs == 0 && r.operatorMs == 0,
          "G6 V5.28: đi tuần được, gặp tường thì lùi + quay tìm lối, không kẹt chờ người, không bơm");
    check(r.minFront >= 25.f && r.minWall >= 15.f, "G6 V5.28: không lao vào tường (siêu âm dừng ở <= 45 cm)");
  }
  // G7
  {
    RoomRig r(cfgV528());
    bool moved = false;
    for (int i = 0; i < 30000 / 20; ++i) { const Output& o = r.tick(); moved = moved || o.left || o.right; }
    r.fireAt = true;
    while (r.now % 100) r.tick();
    const Output& o = r.tick();   // vòng nhận ảnh có lửa
    std::printf("    G7 V5.28: đã chạy=%d, vòng thấy lửa: trạng thái %s, bánh %d/%d\n", moved, stateName(o.state),
                o.left, o.right);
    check(moved && o.state != ST_PATROL && o.left == 0 && o.right == 0,
          "G7 V5.28: đang tuần tra thấy lửa -> dừng bánh ngay, chuyển sang xác minh");
  }
  // G8
  {
    RoomRig r(cfgV528()); r.camOn = false;
    bool moved = false;
    for (int i = 0; i < 30000 / 20; ++i) { const Output& o = r.tick(); moved = moved || o.left || o.right; }
    check(!moved, "G8 V5.28: không có ảnh camera -> không tuần tra");
  }
  // G9
  {
    Config c = cfgV528(); c.patrolMode = 1;
    RoomRig r(c);
    for (int i = 0; i < 90000 / 20; ++i) r.tick();
    std::printf("    G9 patrol 1: xoay %.0f°, tiến %.0f cm\n", r.pivotDeg, r.fwdCm);
    check(r.pivotDeg >= 250.f && r.fwdCm == 0.f && r.backCm == 0.f, "G9 patrol 1: chỉ xoay nhìn quanh, không tiến/lùi");

    HilNode node(robotConfig());
    char reply[64];
    node.core.requestMode(MODE_MANUAL, 0);
    node.core.step(0);
    auto send = [&](const char* line, bool off, const char* ack) {
      char buf[48]; std::snprintf(buf, sizeof buf, "%s", line);
      if (!std::strncmp(line, "H AIM", 5)) node.aimCommand(buf, off, reply, sizeof reply);
      else node.patrolCommand(buf, reply, sizeof reply);
      return std::strstr(reply, ack) != nullptr;
    };
    const bool aimOk = send("H AIM -0.2 0.05", true, "K HAIM 1") && std::fabs(node.core.cfg.aimX + 0.2f) < 1e-6f &&
                       std::fabs(node.core.cfg.aimY - 0.05f) < 1e-6f;
    const bool aimRej = !send("H AIM 0.9 0", true, "K HAIM 1") && !send("H AIM 0.1", true, "K HAIM 1") &&
                        !send("H AIM 0.1 0 x", true, "K HAIM 1") && !send("H AIM 0.1 0", false, "K HAIM 1");
    const bool patOk = send("H PATROL 1", true, "K HPATROL 1") && node.core.cfg.patrolMode == 1 &&
                       send("H PATROL 0", true, "K HPATROL 1") && node.core.cfg.patrolMode == 0;
    const bool patRej = !send("H PATROL 3", true, "K HPATROL 1") && !send("H PATROL", true, "K HPATROL 1");
    node.core.requestMode(MODE_AUTO, 0); node.core.step(20);
    const bool autoRej = !send("H PATROL 2", true, "K HPATROL 1") && !send("H AIM 0 0", true, "K HAIM 1") &&
                         node.core.cfg.patrolMode == 0;
    check(aimOk && aimRej && patOk && patRej && autoRej,
          "G9 H AIM / H PATROL: nhận đúng dạng; từ chối ngoài khoảng, sai dạng, tải bật, đang Tự động");
  }

  std::printf("%s\n", failures ? "CÓ LỖI" : "TẤT CẢ ĐẠT");
  return failures ? 1 : 0;
}
