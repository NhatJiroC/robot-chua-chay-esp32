// ghi_mo_phong.cpp — Chạy các cảnh vật chắn trong sim2d và ghi từng bước (20 ms) ra CSV để dựng video.
// Biên dịch được với fire_core.h bất kỳ phiên bản nào (chỉ dùng stateName/reasonName, không dùng tên trạng thái mới).
//   zig c++ -std=c++11 -O2 -I . -o ghi_mo_phong.exe ghi_mo_phong.cpp
//   ghi_mo_phong.exe <thư mục ra> <nhãn phiên bản>              5 cảnh so firmware (nhãn V5.7 / V5.8)
//   ghi_mo_phong.exe <thư mục ra> <nhãn> tuong_cao               cùng cảnh, vật THẤP hơn camera và vật CAO che camera
//   ghi_mo_phong.exe <thư mục ra> <nhãn> khoi                    cảnh CHỈ CÓ KHÓI (nhãn V5.8 / V5.9)
#include "sim2d.h"
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>
using namespace fc;

struct Canh { const char* ma; const char* ten; double fx, fy; std::vector<sim::Obstacle> vat; uint32_t toiDaMs;
              double khoiMax = 400; };

static void chay(const std::string& ra, const Canh& k, const std::string& nhan, bool cao) {
  sim::Params p; p.fireX = k.fx; p.fireY = k.fy; p.obstacles = k.vat; p.smokeMax = k.khoiMax;
  if (cao) { p.vatCheCamera = true; p.khoiQuaVat = 0.6; }   // vật cao: che camera + cảm biến lửa, khói qua được một phần
  sim::World w(p, Config()); w.core.requestMode(MODE_AUTO, w.now);
  const std::string tep = ra + "/" + k.ma + "_" + nhan + ".csv";
  FILE* f = fopen(tep.c_str(), "w");
  if (!f) { fprintf(stderr, "khong ghi duoc %s\n", tep.c_str()); return; }
  fprintf(f, "# canh=%s|ten=%s|phien_ban=%s|cao=%d|lua=%.1f,%.1f|vat=", k.ma, k.ten, nhan.c_str(), cao ? 1 : 0, k.fx, k.fy);
  for (size_t i = 0; i < k.vat.size(); ++i) fprintf(f, "%s%.1f,%.1f,%.1f", i ? ";" : "", k.vat[i].x, k.vat[i].y, k.vat[i].r);
  fprintf(f, "\nt_ms,x,y,th_deg,pan,tilt,L,R,pump,state,reason,sonar_ok,sonar_cm,fire_alive,fire_health,collisions,pump_starts,"
             "votes,flame_vote,smoke_vote,cam_vote,smoke,block\n");
  uint32_t xong = 0;   // mốc kết thúc (lửa tắt / chờ người / hết ngân sách) + đuôi 2,5 s
  w.hook = [&](sim::World& x) {
    fprintf(f, "%u,%.2f,%.2f,%.2f,%.1f,%.1f,%d,%d,%d,%s,%s,%d,%.1f,%d,%.0f,%d,%d,%u,%d,%d,%d,%.0f,%u\n", x.now - 1000, x.x, x.y,
            sim::deg(x.th), x.out.panDeg, x.out.tiltDeg, x.out.left, x.out.right, x.out.pump ? 1 : 0,
            stateName(x.out.state), reasonName(x.out.reason), x.out.sonarValid ? 1 : 0, x.out.sonarCm,
            x.fireAlive ? 1 : 0, x.fireHealth, x.judge.collisions, x.judge.pumpStarts, x.out.votes,
            x.out.flameVote ? 1 : 0, x.out.smokeVote ? 1 : 0, x.out.camVote ? 1 : 0, x.smoke, (unsigned)x.out.block);
    const bool ketThuc = !x.fireAlive || !strcmp(reasonName(x.out.reason), "NEED_OPERATOR") ||
                         !strcmp(reasonName(x.out.reason), "SMOKE_NO_FIRE") ||
                         (x.core.budgetUsedMs() >= x.core.cfg.budgetMs && !x.out.pump);
    if (ketThuc && !xong) xong = x.now;
  };
  w.runUntil([&](sim::World& x) { return xong && x.now - xong >= 2500; }, k.toiDaMs);
  fclose(f);
  printf("%-5s %-22s %s sau %5.1f s, phun %d, va %d, cuoi %s/%s\n", nhan.c_str(), k.ma, w.fireAlive ? "CHUA DAP" : "da dap",
         (w.now - 1000) / 1000.0, w.judge.pumpStarts, w.judge.collisions, stateName(w.out.state), reasonName(w.out.reason));
}

int main(int argc, char** argv) {
  if (argc < 3) { fprintf(stderr, "can: <thu muc ra> <nhan> [tuong_cao]\n"); return 2; }
  const std::string ra = argv[1], nhan = argv[2];
  std::vector<sim::Obstacle> tuongKe, tuongKin;
  for (int y = -40; y <= 40; y += 20) tuongKe.push_back({70, (double)y, 10});
  for (int y = -200; y <= 200; y += 20) tuongKin.push_back({70, (double)y, 10});
  if (argc > 3 && !strcmp(argv[3], "khoi")) {
    // Lửa mà cảm biến lửa (chỉ nhìn trước) và camera (pan ±60°, nhìn ±30°) không thấy: chỉ MQ-2 báo khói.
    Canh lungHop = {"b_sau_lung_co_hop", "Lửa sau lưng, có hộp thấp chắn giữa", -140, 10, {{-70, 5, 10}}, 90000};
    Canh day = {"d_khoi_day", "Khói rất dày, lửa sau lưng", -90, 35, {}, 30000}; day.khoiMax = 900;
    const Canh ds[] = {
      {"a_lua_sau_lung", "Lửa ở sau lưng xe — chỉ có khói", -90, 35, {}, 60000},
      lungHop,
      {"e_lua_truoc_mat", "Lửa trước mặt (đối chứng)", 120, 25, {}, 40000},
      day,
    };
    for (const Canh& k : ds) chay(ra, k, nhan, false);
    Canh tuong = {"c_tuong_cao_lua_khuat", "Lửa khuất sau tường CAO hơn xe", 140, 0, tuongKe, 80000};
    chay(ra, tuong, nhan, true);
    return 0;
  }
  if (argc > 3 && !strcmp(argv[3], "tuong_cao")) {
    // Cùng cảnh, hai loại vật: THẤP hơn camera (camera trên cụm pan/tilt vẫn thấy lửa) và CAO hơn xe (che hết).
    const Canh ds[] = {
      {"6_tuong_1m", "Tường rộng 1 m chắn giữa xe và lửa", 140, 0, tuongKe, 90000},
      {"7_hop_lua_lech", "Hộp chắn, lửa lệch sang bên", 130, 45, {{55, 0, 10}}, 60000},
      {"8_hop_chan_thang", "Hộp chắn thẳng đường tới lửa", 130, 0, {{55, 0, 10}}, 60000},
    };
    for (const Canh& k : ds) {
      chay(ra, k, "THAP", false);
      Canh kc = k; kc.toiDaMs = 40000;   // vật cao: xe đứng yên quét camera, 40 s là đủ thấy
      chay(ra, kc, "CAO", true);
    }
    return 0;
  }
  const Canh ds[] = {
    {"1_hop_chan_thang", "Hộp chắn thẳng đường tới lửa", 130, 0, {{55, 0, 10}}, 75000},
    {"2_hop_sat_lua_lech", "Hộp sát mũi xe, lửa lệch phía sau", 100, -47, {{30, 0, 6}}, 75000},
    {"3_tuong_co_khe", "Tường ngang 1 m, có khe hai bên", 140, 0, tuongKe, 90000},
    {"4_tuong_kin", "Tường kín, không có đường vòng", 140, 0, tuongKin, 130000},
    {"5_khong_vat_chan", "Không có vật chắn (đối chứng)", 120, 25, {}, 40000},
  };
  for (const Canh& k : ds) chay(ra, k, nhan, false);
  return 0;
}
