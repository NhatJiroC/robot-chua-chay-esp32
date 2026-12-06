// V5.29 — dựng từ hai video xe thật ngày 06/12/2026 (14:29 và 14:33), app V2.26 + ESP32 V5.28:
//   * Lệnh "quay phải" (trái +160 / phải -160) mà ảnh trôi như xe quay TRÁI: lúc đi tuần cảnh vật trôi sang phải, lúc
//     căn hướng ngọn nến ở x ~ +0.4 trôi tiếp ra mép phải rồi mất ("né lửa"). App đang chạy vẫn gửi H MAP cũ sau khi
//     hai bên bánh đổi chỗ trên TB6612.
//   * Đang phun có nước ở 44 cm thì siêu âm nhảy 125 cm một nhịp -> "Bơm đã ngắt vì khoảng cách".
//   * Tuần tra "chỉ thấy quay": mỗi lần camera nghi (người, đồ đỏ) rồi thôi, xe lại xoay một vòng 360° từ đầu.
//   H1  bánh quay ngược, lửa ở x = +0.4, 47 cm: V5.28 xoay mãi không phun trúng; V5.29 dừng chờ người (B_TURN_REVERSED)
//       sau vài nhịp, không phun.
//   H2  bánh đúng chiều (cùng cảnh, và lửa trôi chậm 2°/s): V5.29 vẫn căn và phun đúng chỗ nước rơi, không báo nhầm.
//   H3  phun có nước, siêu âm nhảy 125 cm một nhịp mỗi 0,4 s: V5.28 ngắt bơm ngay; V5.29 phun tới khi tắt lửa.
//       Nếu số đo xa kéo dài thật (lửa / xe dời đi): V5.29 vẫn ngắt trong ~1 s.
//   H4  phòng 300 x 200 cm, camera nghi nhầm một khung mỗi 20 s: V5.28 xoay lại vòng mỗi lần; V5.29 tuần tiếp.
//   H5  phòng 400 x 300 cm có 2 vật cản, 6 vị trí xuất phát, 5 phút: phần sàn camera đã nhìn thấy lúc đứng yên và
//       phần sàn xe đã đi qua; không va chạm, không đứng chờ người. H5b: như H5 nhưng không nghi nhầm lần nào.
#include "../robot_config.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace fc;

static int failures = 0;
static void check(bool ok, const char* label) {
  std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", label);
  failures += !ok;
}

static const float D2R = 3.14159265f / 180.f;
static Config withNear(Config c) {
  c.fireNearAdc = 2500; c.fireNearHoldMs = 1000;   // như robot_profile.json (H NEAR)
  c.permitAutoPump = true;
  return c;
}
static Config wet(Config c) { c.continuousWetPump = true; c.wetSpraySightTimeoutMs = 5000; return c; }   // H WATER 1
static Config cfgV528() { return withNear(robotConfigV528()); }
static Config cfgV529() { return withNear(robotConfig()); }

// Tốc độ bánh trên sàn theo PWM (vùng chết ~70): 190 -> 0,5 cm mỗi vòng 20 ms.
static float cmPerTick(int pwm) {
  const int a = pwm < 0 ? -pwm : pwm;
  return a <= 70 ? 0.f : (a - 70) * (0.5f / 120.f);
}
static uint16_t midIr(float d, uint32_t t) {
  if (d <= 28.f) return (uint16_t)(1100 + (t / 50 % 3) * 150);
  if (d <= 65.f) return (uint16_t)(2900 + (t / 50 % 3) * 150);
  return 4095;
}
static bool pivoting(const Output& o) { return (o.left > 0 && o.right < 0) || (o.left < 0 && o.right > 0); }

// Một ngọn lửa trước xe. ang: góc lửa so với thân (độ, dương = bên phải). Xoay thật 0,10°/ms (lõi đoán 0,12).
struct FireRig {
  Core core;
  uint32_t now = 0, seq = 0, ping = 0;
  float dist, echoCm, ang;
  bool reversed = false, out = false;     // bánh quay ngược lệnh; lửa đã tắt
  float driftDegPerS = 0, turnDegPerTick = 2.0f;
  float irRangeCm = 65.f;                // mắt hồng ngoại chỉ thấy lửa trong chừng này (module thật: ~25 cm)
  bool midBlind = false;                 // mắt giữa không thấy lửa (bị che)
  bool irDropToo = false;                // lúc camera mất lửa sau nhịp xoay thì mắt IR cũng mất (lửa giấy lụi một lúc)
  int dropFrames = 0, dropLeft = 0; bool wasPivot = false;   // camera mất lửa N khung sau mỗi nhịp xoay (chớp)
  int glitchEveryMs = 0; bool farAfterPump = false;   // siêu âm nhảy 125 cm khi đang phun
  uint32_t pumpMs = 0, pumpOnAimMs = 0, pivotMs = 0, firstPumpMs = 0, pumpStopMs = 0, farFromMs = 0;
  bool pumped = false, pumpNow = false;
  explicit FireRig(Config c, float d, float a)
      : core((c.camTransitMaxMs = 0, c)), dist(d), echoCm(d), ang(a) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
  }
  float camX() const { return tanf(ang * D2R) / tanf(30.f * D2R); }
  bool visible() const { return !out && std::fabs(camX()) <= 1.f; }
  const Output& tick() {
    if (now % 60 == 0) {
      ping = now; echoCm = dist;
      if (pumpNow && glitchEveryMs && (now - firstPumpMs) % glitchEveryMs < 60) echoCm = 125.f;
      if (pumpNow && farAfterPump) { echoCm = 125.f; if (!farFromMs) farFromMs = now; }
    }
    core.onSonar({echoCm, echoCm > 0}, ping);
    const bool irNear = dist <= irRangeCm && !(irDropToo && dropLeft > 0);
    const bool midSees = !out && irNear && !midBlind && std::fabs(ang) <= 30.f;
    const uint16_t m = midSees ? midIr(dist, now) : 4095;
    const uint16_t left = !out && irNear && std::fabs(ang + 35.f) <= 30.f ? 2600 : 4095;
    const uint16_t right = !out && irNear && std::fabs(ang - 35.f) <= 30.f ? 2600 : 4095;
    core.onFlame({{left, m, right}, true}, now);
    core.onSmoke({(int16_t)300, 100, true, true}, now);
    if (now % 100 == 0) {
      const bool seen = visible() && dropLeft == 0;
      if (dropLeft > 0) --dropLeft;
      core.onCamera({1, ++seq, true, seen, seen ? camX() : 0.f, -0.5f, 60}, now);
    }
    const Output& o = core.step(now);
    if (!pivoting(o) && wasPivot) dropLeft = dropFrames;
    wasPivot = pivoting(o);
    if (pivoting(o)) {
      pivotMs += 20;
      const float dir = o.left > o.right ? 1.f : -1.f;   // +1: lệnh quay phải
      ang -= (reversed ? -dir : dir) * turnDegPerTick;  // quay phải thật: lửa trôi sang trái
    }
    ang += driftDegPerS * 0.02f;
    if (o.left > 0 && o.right > 0) dist -= cmPerTick(o.left);
    if (o.left < 0 && o.right < 0) dist += cmPerTick(o.left);
    pumpNow = o.pump;
    if (o.pump) {
      if (!pumped) { pumped = true; firstPumpMs = now; }
      pumpMs += 20;
      if (std::fabs(camX() - core.cfg.aimX) <= 0.15f && dist <= 62.f) pumpOnAimMs += 20;
      if (pumpOnAimMs >= 3000) out = true;   // phun trúng 3 s thì tắt lửa
    } else if (pumped && !pumpStopMs) pumpStopMs = now;
    now += 20;
    return o;
  }
};

// Phòng chữ nhật có các hộp chắn. Xe là điểm có hướng (bán kính thân 12 cm để tính va chạm); siêu âm = khoảng cách
// ngắn nhất trong búp ±15° (> 400 cm: ngoài tầm). Camera: nửa góc 30°, nhìn xa 300 cm, bị hộp che.
struct Box { float x0, y0, x1, y1; };
struct RoomRig {
  Core core;
  float W, H, px, py, hd;   // hd: độ, ngược chiều kim đồng hồ
  std::vector<Box> boxes;
  uint32_t now = 0, seq = 0, ping = 0;
  float echo = 0; bool echoOk = false, noTarget = false;
  bool camOn = true;
  uint32_t ghostEveryMs = 0;   // camera nghi nhầm một khung (người, đồ đỏ) mỗi chừng này
  float pivotDeg = 0, fwdCm = 0, backCm = 0, minFront = 1e9f;
  uint32_t pumpMs = 0, operatorMs = 0, collisions = 0, spinStarts = 0;
  uint32_t collideStreak = 0, maxCollideMs = 0;   // quệt/đẩy vào vật liên tục bao lâu (siêu âm trước không thấy góc vật)
  bool inSpin = false;
  static const int CELL = 25;
  std::vector<char> seen, visited, freeCell;
  int nx, ny;
  RoomRig(Config c, float w, float h, float x, float y, float heading, std::vector<Box> b = {})
      : core((c.camTransitMaxMs = 0, c)), W(w), H(h), px(x), py(y), hd(heading), boxes(b) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
    nx = (int)(W / CELL); ny = (int)(H / CELL);
    seen.assign(nx * ny, 0); visited.assign(nx * ny, 0); freeCell.assign(nx * ny, 1);
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const float cx = (i + .5f) * CELL, cy = (j + .5f) * CELL;
        for (const Box& bx : boxes) if (cx > bx.x0 && cx < bx.x1 && cy > bx.y0 && cy < bx.y1) freeCell[j * nx + i] = 0;
      }
  }
  float rayFrom(float x, float y, float deg) const {
    const float a = deg * D2R, dx = cosf(a), dy = sinf(a);
    float t = 1e9f;
    if (dx > 1e-6f) t = fminf(t, (W - x) / dx);
    if (dx < -1e-6f) t = fminf(t, -x / dx);
    if (dy > 1e-6f) t = fminf(t, (H - y) / dy);
    if (dy < -1e-6f) t = fminf(t, -y / dy);
    for (const Box& b : boxes) {   // slab
      float t0 = 0, t1 = 1e9f;
      const float o[2] = {x, y}, d[2] = {dx, dy}, lo[2] = {b.x0, b.y0}, hi[2] = {b.x1, b.y1};
      bool hit = true;
      for (int k = 0; k < 2 && hit; ++k) {
        if (std::fabs(d[k]) < 1e-6f) { if (o[k] < lo[k] || o[k] > hi[k]) hit = false; continue; }
        float ta = (lo[k] - o[k]) / d[k], tb = (hi[k] - o[k]) / d[k];
        if (ta > tb) { const float s = ta; ta = tb; tb = s; }
        t0 = fmaxf(t0, ta); t1 = fminf(t1, tb);
        if (t0 > t1) hit = false;
      }
      if (hit && t0 > 0) t = fminf(t, t0);
    }
    return t;
  }
  float ray(float deg) const { return rayFrom(px, py, deg); }
  float sonar() const { return fminf(ray(hd), fminf(ray(hd - 15.f), ray(hd + 15.f))); }
  bool blocked(float x, float y) const {
    const float r = 12.f;
    if (x < r || y < r || x > W - r || y > H - r) return true;
    for (const Box& b : boxes) if (x > b.x0 - r && x < b.x1 + r && y > b.y0 - r && y < b.y1 + r) return true;
    return false;
  }
  void markSeen() {
    for (int j = 0; j < ny; ++j)
      for (int i = 0; i < nx; ++i) {
        const float cx = (i + .5f) * CELL - px, cy = (j + .5f) * CELL - py, d = hypotf(cx, cy);
        if (d > 300.f || d < 1.f) continue;
        float rel = atan2f(cy, cx) / D2R - hd;
        while (rel > 180.f) rel -= 360.f;
        while (rel < -180.f) rel += 360.f;
        if (std::fabs(rel) <= 30.f && d <= ray(hd + rel) + 1.f) seen[j * nx + i] = 1;
      }
  }
  const Output& tick() {
    if (now % 60 == 0) {
      ping = now; const float d = sonar();
      echoOk = d <= 400.f; noTarget = !echoOk; echo = echoOk ? d : 0.f;
    }
    core.onSonar({echo, echoOk, noTarget}, ping);
    core.onFlame({{4095, 4095, 4095}, true}, now);
    core.onSmoke({(int16_t)100, 100, true, true}, now);
    const bool ghost = ghostEveryMs && now >= ghostEveryMs && now % ghostEveryMs < 100;
    if (camOn && now % 100 == 0) core.onCamera({1, ++seq, true, ghost, ghost ? 0.6f : 0.f, 0.f, 60}, now);
    const Output& o = core.step(now);
    const float a = hd * D2R;
    float nxp = px, nyp = py;
    if (o.left > 0 && o.right > 0) { const float v = cmPerTick(o.left); nxp += v * cosf(a); nyp += v * sinf(a); fwdCm += v; }
    if (o.left < 0 && o.right < 0) { const float v = cmPerTick(o.left); nxp -= v * cosf(a); nyp -= v * sinf(a); backCm += v; }
    if (nxp != px || nyp != py) {
      if (blocked(nxp, nyp)) { ++collisions; collideStreak += 20; maxCollideMs = std::max(maxCollideMs, collideStreak); }
      else { px = nxp; py = nyp; collideStreak = 0; }
    }
    if (pivoting(o)) { hd += o.left > o.right ? -2.0f : 2.0f; pivotDeg += 2.0f; }
    if (o.pump) pumpMs += 20;
    if (o.reason == R_NEED_OPERATOR) operatorMs += 20;
    const bool spin = o.state == ST_PATROL && o.reason == R_PATROL_SPIN;
    if (spin && !inSpin) ++spinStarts;
    inSpin = spin;
    // Lõi xét khung camera cả lúc đi thẳng chậm (khung nghi lúc PATROL_DRIVE làm xe dừng xác nhận), chỉ bỏ lúc đang
    // xoay (ảnh nhòe): tính phần sàn camera đã quét lúc đứng và lúc đi thẳng.
    if (o.state == ST_PATROL && !pivoting(o) && now % 500 == 0) markSeen();
    const int ci = (int)(px / CELL), cj = (int)(py / CELL);
    if (ci >= 0 && ci < nx && cj >= 0 && cj < ny) visited[cj * nx + ci] = 1;
    minFront = fminf(minFront, ray(hd));
    now += 20;
    return o;
  }
  void run(uint32_t ms) { for (uint32_t t = 0; t < ms; t += 20) tick(); }
  float pct(const std::vector<char>& v) const {
    int n = 0, k = 0;
    for (size_t i = 0; i < v.size(); ++i) if (freeCell[i]) { ++n; k += v[i]; }
    return n ? 100.f * k / n : 0.f;
  }
};

int main() {
  // H1: bánh quay ngược (tái hiện video 14:33, giây 161-165)
  {
    FireRig a(cfgV528(), 47.f, 13.f); a.reversed = true;
    FireRig b(cfgV529(), 47.f, 13.f); b.reversed = true;
    uint32_t stopAt = 0;
    for (int i = 0; i < 40000 / 20; ++i) {
      a.tick();
      const Output& o = b.tick();
      if (!stopAt && o.reason == R_NEED_OPERATOR && (o.operatorCause & B_TURN_REVERSED)) stopAt = b.now;
    }
    const Output& ob = b.core.output();
    std::printf("    H1 V5.28: xoay %u ms, phun %u ms (trúng %u ms), lửa ở góc %.0f° | V5.29: dừng lúc %u ms, xoay %u ms, "
                "phun %u ms, lý do %s, nguyên nhân 0x%lx, bánh %d/%d\n",
                a.pivotMs, a.pumpMs, a.pumpOnAimMs, a.ang, stopAt, b.pivotMs, b.pumpMs, reasonName(ob.reason),
                (unsigned long)ob.operatorCause, ob.left, ob.right);
    check(a.pumpOnAimMs == 0 && a.pivotMs >= 1000,
          "H1 tái hiện V5.28: bánh quay ngược -> căn hướng đẩy lửa ra xa, không phun trúng");
    check(stopAt && stopAt <= 15000 && b.pumpMs == 0 && ob.left == 0 && ob.right == 0 && b.pivotMs < a.pivotMs,
          "H1 V5.29: thấy ảnh trôi ngược lệnh xoay -> dừng bánh, chờ người (B_TURN_REVERSED), không phun");
  }
  // H1b: như H1 nhưng mắt hồng ngoại chỉ thấy lửa trong 25 cm (module thật): vẫn phải dừng nhờ góc đo trên ảnh.
  {
    FireRig b(cfgV529(), 47.f, 13.f); b.reversed = true; b.irRangeCm = 25.f;
    uint32_t stopAt = 0;
    for (int i = 0; i < 40000 / 20 && !stopAt; ++i) {
      const Output& o = b.tick();
      if (o.reason == R_NEED_OPERATOR && (o.operatorCause & B_TURN_REVERSED)) stopAt = b.now;
    }
    std::printf("    H1b V5.29 IR không thấy lửa ở 47 cm: dừng lúc %u ms, xoay %u ms, phun %u ms\n", stopAt, b.pivotMs, b.pumpMs);
    check(stopAt && stopAt <= 15000 && b.pumpMs == 0, "H1b V5.29: bánh ngược, IR không thấy lửa -> vẫn dừng chờ người, không phun");
  }
  // H2f: bánh ĐÚNG chiều, nhưng sau mỗi nhịp xoay lửa lụi 0,8 s: camera và mắt IR cùng không thấy
  // -> "mất lửa sau nhịp xoay" một mình (không đo được góc trôi ngược) không được làm dừng xe.
  {
    FireRig b(wet(cfgV529()), 47.f, 22.f); b.irDropToo = true; b.dropFrames = 8;
    bool fault = false;
    for (int i = 0; i < 60000 / 20 && !b.out; ++i) {
      const Output& o = b.tick();
      fault = fault || (o.operatorCause & B_TURN_REVERSED);
    }
    std::printf("    H2f camera chớp mất lửa sau mỗi nhịp xoay: phun %u ms, trúng %u ms, xoay %u ms, lửa tắt=%d, báo ngược=%d\n",
                b.pumpMs, b.pumpOnAimMs, b.pivotMs, b.out, fault);
    check(!fault, "H2f V5.29: bánh đúng chiều, camera chớp mất lửa sau mỗi nhịp xoay -> không báo nhầm bánh ngược");
  }
  // H2g: lửa lụi lâu hơn (1,2 s) sau MỖI nhịp xoay, có/không trôi, lửa lệch 13..28°: lõi đếm được rất nhiều lần "mất lửa
  // sau nhịp xoay" (tới 46) mà không đo được lần nào trôi ngược -> không được dừng (quy tắc đầu "2 lần là dừng" sẽ dừng).
  {
    int bad = 0, runs = 0, outs = 0;
    const float a0s[3] = {13.f, 25.f, -28.f}, drifts[3] = {0.f, 3.f, -4.f};
    for (float a0 : a0s) for (float dr : drifts) {
      FireRig b(wet(cfgV529()), 47.f, a0); b.irDropToo = true; b.dropFrames = 12; b.driftDegPerS = dr;
      bool fault = false;
      for (int i = 0; i < 60000 / 20 && !b.out; ++i) {
        const Output& o = b.tick();
        fault = fault || (o.operatorCause & B_TURN_REVERSED);
      }
      ++runs; bad += fault; outs += b.out;
    }
    std::printf("    H2g lửa lụi 1,2 s sau mỗi nhịp xoay: %d/%d lượt báo nhầm bánh ngược, %d/%d lượt dập tắt lửa\n", bad, runs, outs, runs);
    check(bad == 0, "H2g V5.29: lửa lụi sau mỗi nhịp xoay (không đo được trôi ngược) -> không báo nhầm bánh ngược");
  }
  // H2: bánh đúng chiều, cùng cảnh; lửa trôi chậm; xe quay nhanh gấp 3 số đoán (nhịp đầu xoay lố)
  {
    static const char* const names[] = {
        "H2 V5.29: bánh đúng chiều -> căn về chỗ nước rơi, phun trúng tới tắt lửa, không báo nhầm",
        "H2b V5.29: lửa trôi chậm 2°/s -> vẫn bám và dập được, không báo nhầm bánh ngược",
        "H2c V5.29: xe quay nhanh gấp 2 số đoán (nhịp đầu xoay lố) -> không báo nhầm bánh ngược",
        "H2d V5.29: xe quay chậm bằng 1/3 số đoán -> không báo nhầm bánh ngược",
        // Gấp 3: mỗi nhịp 20 ms xoay 6°, lố cả cửa ngắm nên cả V5.28 lẫn V5.29 lắc qua lại không phun (giới hạn có từ
        // trước, không do V5.29). Ở đây chỉ đòi: lắc hàng trăm nhịp vẫn không báo nhầm bánh ngược.
        "H2e V5.29: xe quay nhanh gấp 3 (lắc qua lại quanh lửa) -> vẫn không báo nhầm bánh ngược"};
    for (int k = 0; k < 5; ++k) {
      FireRig b(wet(cfgV529()), 47.f, k >= 2 ? 22.f : 13.f);
      if (k == 1) b.driftDegPerS = 2.f;
      if (k == 2) b.turnDegPerTick = 4.f;
      if (k == 3) b.turnDegPerTick = 0.7f;
      if (k == 4) b.turnDegPerTick = 6.f;
      bool fault = false;
      for (int i = 0; i < 40000 / 20 && !b.out; ++i) {
        const Output& o = b.tick();
        fault = fault || (o.operatorCause & B_TURN_REVERSED);
      }
      std::printf("    H2%c: phun %u ms, trúng %u ms, xoay %u ms, lửa tắt=%d, báo ngược=%d\n", k ? "-bcde"[k] : ' ',
                  b.pumpMs, b.pumpOnAimMs, b.pivotMs, b.out, fault);
      check((k == 4 || b.out) && !fault, names[k]);
    }
  }
  // H3: siêu âm nhảy xa lúc phun có nước
  {
    FireRig a(wet(cfgV528()), 50.f, -7.6f); a.glitchEveryMs = 400;
    FireRig b(wet(cfgV529()), 50.f, -7.6f); b.glitchEveryMs = 400;
    for (int i = 0; i < 30000 / 20 && !b.out; ++i) { a.tick(); b.tick(); }
    for (int i = 0; i < 2000 / 20; ++i) a.tick();
    const uint32_t aFirst = a.pumpStopMs ? a.pumpStopMs - a.firstPumpMs : 0;
    std::printf("    H3 V5.28: nhịp phun đầu %u ms rồi ngắt (%s), tổng %u ms | V5.29: phun %u ms, lửa tắt=%d\n", aFirst,
                reasonName(a.core.output().reason), a.pumpMs, b.pumpMs, b.out);
    check(a.pumped && aFirst <= 500, "H3 tái hiện V5.28: một số đo 125 cm lúc phun -> ngắt bơm ngay");
    check(b.out && b.pumpOnAimMs >= 3000, "H3 V5.29: số đo xa chập chờn lúc phun -> vẫn phun tới khi tắt lửa");
    FireRig c(wet(cfgV529()), 50.f, -7.6f); c.farAfterPump = true;
    for (int i = 0; i < 20000 / 20 && !c.pumpStopMs; ++i) c.tick();
    const uint32_t lag = c.pumpStopMs && c.farFromMs ? c.pumpStopMs - c.farFromMs : 99999;
    std::printf("    H3b V5.29: số đo xa kéo dài -> ngắt bơm sau %u ms (%s)\n", lag, reasonName(c.core.output().reason));
    check(lag <= 1300, "H3b V5.29: số đo xa kéo dài thật -> vẫn ngắt bơm trong khoảng 1 s");
  }
  // H4: camera nghi nhầm một khung mỗi 20 s
  {
    RoomRig a(cfgV528(), 300, 200, 150, 100, 0); a.ghostEveryMs = 20000;
    RoomRig b(cfgV529(), 300, 200, 150, 100, 0); b.ghostEveryMs = 20000;
    a.run(180000); b.run(180000);
    std::printf("    H4 V5.28: xoay %.0f°, %u lượt nhìn quanh, tiến %.0f cm | V5.29: xoay %.0f°, %u lượt, tiến %.0f cm, "
                "va chạm %u/%u, chờ người %u/%u ms\n", a.pivotDeg, a.spinStarts, a.fwdCm, b.pivotDeg, b.spinStarts, b.fwdCm,
                a.collisions, b.collisions, a.operatorMs, b.operatorMs);
    check(b.fwdCm >= 1.5f * a.fwdCm && b.spinStarts < a.spinStarts,
          "H4 V5.29: bị ngắt vì nghi nhầm -> tuần tiếp, đi xa hơn V5.28 ít nhất 1,5 lần, ít lượt xoay vòng hơn");
    check(b.collisions == 0 && b.operatorMs == 0 && b.pumpMs == 0, "H4 V5.29: không va chạm, không chờ người, không bơm");
  }
  // H5: độ phủ trong phòng có vật cản
  {
    const std::vector<Box> boxes = {{80, 180, 180, 240}, {250, 60, 310, 150}};
    const float starts[6][3] = {{40, 40, 0}, {360, 260, 180}, {200, 150, 90}, {40, 260, -45}, {360, 40, 135}, {150, 110, 30}};
    float seenA = 0, seenB = 0, visA = 0, visB = 0; uint32_t colA = 0, colB = 0, opA = 0, opB = 0;
    float minSeenA = 100, minSeenB = 100;
    for (const auto& s : starts) {
      RoomRig a(cfgV528(), 400, 300, s[0], s[1], s[2], boxes);
      RoomRig b(cfgV529(), 400, 300, s[0], s[1], s[2], boxes);
      a.ghostEveryMs = b.ghostEveryMs = 30000;
      a.run(300000); b.run(300000);
      seenA += a.pct(a.seen); seenB += b.pct(b.seen); visA += a.pct(a.visited); visB += b.pct(b.visited);
      minSeenA = fminf(minSeenA, a.pct(a.seen)); minSeenB = fminf(minSeenB, b.pct(b.seen));
      std::printf("      xuất phát (%3.0f,%3.0f): nhìn %3.0f%% -> %3.0f%%, đi qua %3.0f%% -> %3.0f%%, tiến %4.0f -> %4.0f cm\n",
                  s[0], s[1], a.pct(a.seen), b.pct(b.seen), a.pct(a.visited), b.pct(b.visited), a.fwdCm, b.fwdCm);
      colA += a.collisions; colB += b.collisions; opA += a.operatorMs; opB += b.operatorMs;
    }
    seenA /= 6; seenB /= 6; visA /= 6; visB /= 6;
    std::printf("    H5 5 phút x 6 lượt: camera đã nhìn %.0f%% -> %.0f%% sàn (lượt kém nhất %.0f%% -> %.0f%%), xe đi qua "
                "%.0f%% -> %.0f%%, va chạm %u/%u, chờ người %u/%u ms\n",
                seenA, seenB, minSeenA, minSeenB, visA, visB, colA, colB, opA, opB);
    // Camera của V5.28 đã nhìn gần hết sàn nhờ xoay vòng liên tục; cái thiếu là xe gần như không rời chỗ. Dội tường ngẫu
    // nhiên thì từng lượt hơn kém nhau (V5.28 có lượt ăn may đi chéo qua phòng): so trung bình và lượt kém nhất.
    check(seenB >= seenA && minSeenB >= minSeenA && visB >= 1.5f * visA,
          "H5 V5.29: camera nhìn sàn không kém V5.28 (trung bình và lượt kém nhất), xe đi qua sàn nhiều gấp >= 1,5 lần");
    check(colB == 0 && opB == 0, "H5 V5.29: không va chạm, không đứng chờ người");
  }
  // H5b: như H5 nhưng camera không nghi nhầm lần nào: xe đi tuần liền 5 phút. Lượt (40,260) từng kẹt ở góc trên-trái
  // (bên xoay ngẫu nhiên chọn trúng phía có hộp, lùi hết lượt -> chờ người). Chỉ có một siêu âm phía trước (búp ±15°):
  // góc vật ở sườn không thấy được, quệt thì phải tự gỡ nhờ "lệnh tiến mà không tới gần" (noProgressMs).
  {
    const std::vector<Box> boxes = {{80, 180, 180, 240}, {250, 60, 310, 150}};
    const float starts[6][3] = {{40, 40, 0}, {360, 260, 180}, {200, 150, 90}, {40, 260, -45}, {360, 40, 135}, {150, 110, 30}};
    float seenA = 0, seenB = 0, visA = 0, visB = 0, minSeenA = 100, minSeenB = 100;
    uint32_t opB = 0, colB = 0, maxColB = 0;
    for (const auto& s : starts) {
      RoomRig a(cfgV528(), 400, 300, s[0], s[1], s[2], boxes);
      RoomRig b(cfgV529(), 400, 300, s[0], s[1], s[2], boxes);
      a.run(300000); b.run(300000);
      seenA += a.pct(a.seen); seenB += b.pct(b.seen); visA += a.pct(a.visited); visB += b.pct(b.visited);
      minSeenA = fminf(minSeenA, a.pct(a.seen)); minSeenB = fminf(minSeenB, b.pct(b.seen));
      opB += b.operatorMs; colB += b.collisions; maxColB = std::max(maxColB, b.maxCollideMs);
    }
    seenA /= 6; seenB /= 6; visA /= 6; visB /= 6;
    std::printf("    H5b không nghi nhầm: camera nhìn %.0f%% -> %.0f%% (kém nhất %.0f%% -> %.0f%%), xe đi qua %.0f%% -> %.0f%%, "
                "chờ người %u ms, quệt %u nhịp (lâu nhất %u ms)\n",
                seenA, seenB, minSeenA, minSeenB, visA, visB, opB, colB, maxColB);
    check(opB == 0 && seenB >= seenA && minSeenB >= minSeenA && visB >= 1.5f * visA,
          "H5b V5.29: tuần liền 5 phút không kẹt góc chờ người, nhìn và đi được nhiều sàn hơn V5.28");
    check(maxColB <= 3000, "H5b V5.29: quệt góc vật bên sườn (siêu âm không thấy) thì tự gỡ trong <= 3 s");
  }

  std::printf("%s\n", failures ? "CÓ LỖI" : "TẤT CẢ ĐẠT");
  return failures ? 1 : 0;
}
