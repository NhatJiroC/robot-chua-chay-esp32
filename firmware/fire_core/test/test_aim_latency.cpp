// test_aim_latency.cpp — servo camera: bù trễ ảnh, giữ ánh nhìn khi xoay thân, nhớ chỗ vừa thấy lửa.
// Claude 01/11/2026. Biên dịch: g++ -std=c++11 -O2 -Wall -Wextra -o test_aim_latency test_aim_latency.cpp
// Thế giới tối giản: lửa ở hướng cố định (độ, so với thế giới), xe xoay tại chỗ với tốc độ THẬT
// khác tốc độ lõi đoán ban đầu, camera 8 fps, ảnh tới lõi trễ 300 ms. Servo trong cảnh = mô hình lõi.
#include "../fire_core.h"
#include <math.h>
#include <stdio.h>
#include <deque>

static int failures = 0, checks = 0;
#define VERIFY(c) do { ++checks; if (!(c)) { ++failures; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

struct World {
  fc::Core c;
  uint32_t t = 1000, seq = 0, nextCap = 1000;
  double heading = 0;            // thân xe, độ (dương = phải)
  double fireB = 20, fireE = -10;  // hướng / độ cao góc của lửa so với thế giới
  double trueTurnDegPerMs = 0.25;  // xe thật xoay nhanh gấp đôi lõi đoán (0.12)
  uint32_t camAgeMs = 280, transitMs = 20, periodMs = 125;
  double sonar = 30;
  bool occluded = false, smoke = true;
  double fireV = 0;               // lửa trôi ngang, độ/s
  double noise = 0; unsigned rng = 12345;
  double sprayErrMax = 0;         // lệch đế-vs-lửa lớn nhất trong lúc phun
  struct Frame { uint32_t deliver; fc::CameraPacket p; };
  std::deque<Frame> pipe;
  // thống kê
  bool seen = false; int lostFrames = 0, maxLostRun = 0, run = 0; int evidenceLost = 0;
  uint32_t firstSeen = 0, firstPump = 0; double maxAimOvershoot = 0;
  fc::Reason lastReason = fc::R_BOOT;

  World() { c.cfg.camTransitMaxMs = 40; c.requestMode(fc::MODE_AUTO, t); }
  static double rad(double d) { return d * 0.017453292519943295; }
  fc::Output step() {
    const fc::Output& o0 = c.output();
    // Camera chụp theo tư thế servo HIỆN TẠI (mô hình lõi), giao sau camAge+transit.
    if (t >= nextCap) {
      nextCap += periodMs;
      const double rel = fireB - heading - o0.panDeg, relE = fireE - o0.tiltDeg;
      rng = rng * 1103515245u + 12345u;
      const double nz = noise * (((rng >> 16) & 0x7fff) / 16383.5 - 1.0);
      const double x = tan(rad(rel)) / tan(rad(30)) + nz, y = tan(rad(relE)) / tan(rad(22.5));
      const bool vis = !occluded && fabs(rel) < 80 && fabs(x) <= 1 && fabs(y) <= 1;
      fc::CameraPacket p = {7, ++seq, true, vis, vis ? (float)x : 0.f, vis ? (float)y : 0.f, camAgeMs};
      pipe.push_back({t + camAgeMs + transitMs, p});
      if (seen && !(o0.state == fc::ST_SPRAY || o0.state == fc::ST_REST)) {
        if (!vis) { ++lostFrames; ++run; if (run > maxLostRun) maxLostRun = run; } else run = 0;
      }
      if (vis && !seen) { seen = true; firstSeen = t; }
    }
    while (!pipe.empty() && pipe.front().deliver <= t) { c.onCamera(pipe.front().p, t); pipe.pop_front(); }
    // Bài này chỉ đo ngắm bằng camera (+ khói): KHÔNG gắn cảm biến lửa (valid=false). Từ HIL V5.8, cảm biến lửa có gắn
    // mà không thấy lửa khi siêu âm báo 30 cm thì tiếng dội bị coi là VẬT CHẮN (đi vòng, không phun) — xem T23..T27.
    fc::FlameSample f = {{4095, 4095, 4095}, false};
    fc::SmokeSample s = {(int16_t)(smoke ? 600 : 300), 300, true, true};
    fc::SonarSample so = {(float)sonar, true};
    c.onFlame(f, t); c.onSmoke(s, t); c.onSonar(so, t);
    fc::Output o = c.step(t);
    if (o.left && o.left == -o.right) heading += (o.left > 0 ? 1 : -1) * trueTurnDegPerMs * 20;
    if (o.reason == fc::R_EVIDENCE_LOST && lastReason != fc::R_EVIDENCE_LOST) ++evidenceLost;
    lastReason = o.reason;
    if (o.state == fc::ST_AIM) {
      const double want = fireB - heading;
      // Vượt qua mục tiêu (cùng phía với lệch ban đầu thì không tính)
      if ((want - o.panDeg) * want < 0) maxAimOvershoot = fmax(maxAimOvershoot, fabs(want - o.panDeg));
    }
    if (o.pump && !firstPump) firstPump = t;
    if (o.pump) sprayErrMax = fmax(sprayErrMax, fabs(fireB - heading - o.panDeg));
    fireB += fireV * 0.02;
    t += 20;
    return o;
  }
};

int main() {
  {  // 1) Lửa lệch 20°, ảnh trễ 300 ms: ngắm nhanh, ảnh trễ không làm servo cộng dồn vượt mục tiêu.
    World w; w.fireB = 20; w.fireE = -2;
    for (int i = 0; i < 1500 && !w.firstPump; ++i) w.step();
    printf("  [1] lech 20 do: thay lua %.2fs -> phun %.2fs, mat dau %d anh (dai nhat %d), vuot %.1f do\n",
           (w.firstSeen - 1000) / 1000.0, (w.firstPump - 1000) / 1000.0, w.lostFrames, w.maxLostRun, w.maxAimOvershoot);
    VERIFY(w.firstPump);
    VERIFY(w.firstPump - w.firstSeen <= 4500);  // ban cu: 7,3 s, mat dau 14 anh lien tiep
    VERIFY(w.maxLostRun <= 2);
    VERIFY(w.evidenceLost == 0);
    VERIFY(w.maxAimOvershoot <= 3.0);
  }
  {  // 2) Lửa 55° bên phải (ngoài khung lúc đầu), thân thật xoay nhanh gấp đôi lõi đoán:
     //    đế camera phải bù trước khi xoay, không vọt qua lửa rồi quét lại.
    World w; w.fireB = 55; w.fireE = -5;
    for (int i = 0; i < 2000 && !w.firstPump; ++i) w.step();
    printf("  [2] lech 55 do: thay lua %.2fs -> phun %.2fs, mat dau %d anh (dai nhat %d), EVIDENCE_LOST %d\n",
           (w.firstSeen - 1000) / 1000.0, (w.firstPump - 1000) / 1000.0, w.lostFrames, w.maxLostRun, w.evidenceLost);
    VERIFY(w.firstPump);
    VERIFY(w.evidenceLost == 0);   // ban cu: 1 lan mat dau, quet lai
    VERIFY(w.maxLostRun <= 2);
  }
  {  // 3) Lửa bị che 0,8 s (khói/vật chắn): camera ở lại chỗ vừa thấy, không chạy quét đi nơi khác.
    World w; w.fireB = 15; w.fireE = -10; w.smoke = false;  // chỉ camera thấy: 1 phiếu
    // Không có cảm biến lửa/khói phiếu 2 -> giữ ở SUSPECT, chỉ servo nhìn.
    for (int i = 0; i < 200; ++i) w.step();
    const double before = w.c.output().panDeg;
    w.occluded = true;
    double worst = 0;
    for (int i = 0; i < 40; ++i) { w.step(); worst = fmax(worst, fabs(w.c.output().panDeg - before)); }
    w.occluded = false;
    uint32_t back = 0;
    for (int i = 0; i < 100; ++i) {
      w.step();
      const double rel = w.fireB - w.heading - w.c.output().panDeg;
      if (!back && fabs(rel) < 8) back = w.t;
    }
    printf("  [3] bi che 0.8 s: pan lech toi da %.1f do khi mat dau; tim lai sau %.2fs\n", worst,
           back ? (back - (w.t - 2000)) / 1000.0 : -1.0);
    VERIFY(worst <= 8);            // ban cu: quet lech 60 do, khong tim lai
    VERIFY(back);
  }
  {  // 4) Lửa đứng yên + nhiễu ảnh: ước lượng tốc độ không được làm đế trôi khi phun.
    World w; w.fireB = 10; w.fireE = -5; w.noise = 0.015;
    for (int i = 0; i < 1500 && !(w.firstPump && w.t > w.firstPump + 2000); ++i) w.step();
    printf("  [4] lua dung yen + nhieu: phun %.2fs, lech de khi phun toi da %.1f do\n", (w.firstPump - 1000) / 1000.0, w.sprayErrMax);
    VERIFY(w.firstPump);
    VERIFY(w.sprayErrMax <= 1.5);   // ban cu: 3,3 do (chi can nam trong dung sai)
  }
  {  // 5) Lửa trôi ngang 6°/s (như B07 ở 30 cm): vẫn ngắm xong và đế bám theo khi phun.
    World w; w.fireB = 5; w.fireE = -5; w.fireV = 6;
    for (int i = 0; i < 1500 && !(w.firstPump && w.t > w.firstPump + 2000); ++i) w.step();
    printf("  [5] lua troi 6 do/s: phun %.2fs, lech de khi phun toi da %.1f do\n", w.firstPump ? (w.firstPump - 1000) / 1000.0 : -1.0, w.sprayErrMax);
    VERIFY(w.firstPump);
    VERIFY(w.firstPump && w.firstPump - 1000 <= 6000);
    VERIFY(w.sprayErrMax <= 3.0);   // ban cu: 14,4 do (camera mu khi phun, de dung yen)
  }
  {  // 6) Lửa -85° (chỉ lọt mép khung khi đế quét ra hết cỡ, có nhiễu): bắt được thì không quét đi mất.
    World w; w.fireB = -85; w.fireE = -5; w.noise = 0.03;
    for (int i = 0; i < 1500 && !w.firstPump; ++i) w.step();
    printf("  [6] lua -85 do o mep khung: thay lua %.2fs -> phun %.2fs, EVIDENCE_LOST %d\n",
           (w.firstSeen - 1000) / 1000.0, w.firstPump ? (w.firstPump - 1000) / 1000.0 : -1.0, w.evidenceLost);
    VERIFY(w.firstPump);
    VERIFY(w.firstPump && w.firstPump - w.firstSeen <= 6000);
  }
  printf("aim latency: %d/%d checks passed\n", checks - failures, checks);
  return failures ? 1 : 0;
}
