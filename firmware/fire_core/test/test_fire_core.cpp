// test_fire_core.cpp — Bộ ca thử cho fire_core.h (chạy trên PC).
// Biên dịch:  g++ -std=c++11 -O2 -Wall -Wextra -o test_fire_core test_fire_core.cpp   (trong thư mục test)
// Chạy:       ./test_fire_core          (thêm -v để in chuyển trạng thái)

#include "../fire_core.h"
#include "sim2d.h"
#include <stdio.h>
#include <string.h>

using namespace fc;

static int g_fail = 0, g_check = 0, g_caseFail = 0;
static bool g_verbose = false;
#define CHECK(c, msg) do { ++g_check; if (!(c)) { ++g_fail; ++g_caseFail; \
  printf("    FAIL dòng %d: %s\n", __LINE__, msg); } } while (0)

struct Case { const char* id; const char* name; void (*fn)(); };

// ---------------------------------------------------------------- helpers
static FlameSample flame(uint16_t l, uint16_t m, uint16_t r) { FlameSample f = {{l, m, r}, true}; return f; }
static CameraPacket cam(uint32_t sess, uint32_t seq, bool fire, float x = 0, uint32_t age = 60) {
  CameraPacket c = {sess, seq, true, fire, x, 0, age}; return c;
}
static SmokeSample smoke(int16_t raw, bool ready) { SmokeSample s = {raw, 300, ready, true}; return s; }
static ManualPacket man(uint32_t seq, int16_t l, int16_t r, bool pump = false) {
  ManualPacket m = {seq, l, r, 0, 0, pump}; return m;
}
// Cấp mẫu lửa liên tục mỗi 20 ms từ t0 tới t1 rồi step.
static void feedFlame(Core& c, uint32_t& t, uint32_t dur, FlameSample f) {
  for (uint32_t e = t + dur; (int32_t)(e - t) > 0; t += 20) { c.onFlame(f, t); c.step(t); }
}

static sim::World makeWorld(const sim::Params& p, const Config& cfg = Config()) {
  sim::World w(p, cfg);
  w.trace = g_verbose;
  w.core.requestMode(MODE_AUTO, w.now);
  return w;
}

// ---------------------------------------------------------------- ca thử có mô phỏng
static void t01() {
  sim::Params p; sim::World w = makeWorld(p);
  w.runUntil([](sim::World& x) { return !x.fireAlive && x.out.state == ST_IDLE; }, 60000);
  w.judge.print();
  CHECK(!w.fireAlive, "lửa phải được dập");
  CHECK(w.judge.pumpStarts >= 1, "phải có ít nhất một nhịp phun");
  CHECK(w.judge.violations() == 0, "không vi phạm khóa an toàn");
  CHECK(w.out.state == ST_IDLE, "kết thúc về IDLE");
}

static void t02() {
  for (int side = -1; side <= 1; side += 2) {
    sim::Params p; p.fireX = 70; p.fireY = -side * 100;  // side=+1: lửa bên phải
    sim::World w = makeWorld(p);
    printf("    lửa bên %s, hướng ban đầu %.0f°\n", side > 0 ? "PHẢI" : "TRÁI", w.bearing());
    int firstTurn = 0;
    w.hook = [&](sim::World& x) {
      if (!firstTurn && x.out.left != x.out.right) firstTurn = x.out.left > x.out.right ? 1 : -1;
    };
    w.runUntil([](sim::World& x) { return !x.fireAlive; }, 60000);
    w.judge.print();
    CHECK(firstTurn == side, "lần xoay đầu tiên phải về phía lửa");
    CHECK(!w.fireAlive, "lửa phải được dập");
    CHECK(w.judge.violations() == 0, "không vi phạm khóa an toàn");
  }
}

static void t03() {
  sim::Params p; p.rightScale = 0.6; p.fireX = 150; p.fireY = 20;
  sim::World w = makeWorld(p);
  w.runUntil([](sim::World& x) { return !x.fireAlive; }, 60000);
  w.judge.print();
  CHECK(!w.fireAlive, "motor phải yếu 40% vẫn phải tới và dập được");
  CHECK(w.judge.violations() == 0, "không vi phạm khóa an toàn");
}

static void t04() {
  const double eff[3] = {0.3, 0.6, 0.95};
  for (double e : eff) {
    sim::Params p; p.turnEff = e; p.fireX = 60; p.fireY = 90;
    sim::World w = makeWorld(p);
    w.runUntil([](sim::World& x) { return !x.fireAlive; }, 60000);
    printf("    turnEff=%.2f -> %s sau %u ms\n", e, w.fireAlive ? "CHƯA DẬP" : "đã dập", w.now - 1000);
    CHECK(!w.fireAlive, "không phụ thuộc một thời gian quay cố định");
    CHECK(w.judge.violations() == 0, "không vi phạm khóa an toàn");
  }
}

static void t05() {
  // Hộp chắn ngay trước xe 30 cm, lửa lệch phải 25° phía sau hộp.
  sim::Params p; p.obstacles.push_back({30, 0, 6}); p.fireX = 100; p.fireY = -47;
  sim::World w = makeWorld(p);
  w.run(30000);
  w.judge.print();
  CHECK(w.judge.vRange == 0 && w.judge.vVotes == 0, "không phun theo khoảng cách tới vật chắn");
  CHECK(w.judge.misses == 0, "không phun khi nòng không hướng vào lửa");
  // Va vào hộp ở BÊN HÔNG là giới hạn đã biết (chỉ có 1 siêu âm phía trước, xem T22),
  // nhưng xe không được cứ đẩy mãi: phát hiện "không tiến" bằng siêu âm.
  if (w.judge.collisions) printf("    (giới hạn đã biết) chạm hộp bên hông %d lần\n", w.judge.collisions);
  CHECK(w.judge.maxPushMs <= w.core.cfg.noProgressMs + 600, "kẹt thì phải tự dừng đẩy");
  // 15/11/2026: có đi vòng (ST_DETOUR) nên phải tới được lửa.
  CHECK(!w.fireAlive, "đi vòng hộp rồi dập được lửa");
}

// ---------------------------------------------------------------- vật chắn đường (thêm 15/11/2026)
// Theo dõi chung: lệnh lùi (cả hai bánh âm), khoảng cách THẬT tới lửa lúc bắt đầu mỗi nhịp phun.
struct Theo { int lui = 0; double xaNhatKhiPhun = 0; bool prevPump = false; };
static void theoDoi(sim::World& w, Theo& t) {
  w.hook = [&t](sim::World& x) {
    if (x.out.left < 0 && x.out.right < 0) ++t.lui;
    if (x.out.pump && !t.prevPump && x.dist() > t.xaNhatKhiPhun) t.xaNhatKhiPhun = x.dist();
    t.prevPump = x.out.pump;
  };
}

static void t23() {
  struct Canh { const char* ten; double fx, fy; std::vector<sim::Obstacle> vat; };
  std::vector<Canh> ds = {
    {"hộp chắn thẳng 55 cm, lửa 130", 130, 0, {{55, 0, 10}}},
    {"hộp lệch nhẹ, lửa 150 / 10", 150, 10, {{60, 0, 12}}},
    {"tường ngang 100 cm có khe hai bên", 140, 0, {{70, -40, 10}, {70, -20, 10}, {70, 0, 10}, {70, 20, 10}, {70, 40, 10}}},
  };
  for (auto& k : ds) {
    sim::Params p; p.fireX = k.fx; p.fireY = k.fy; p.obstacles = k.vat;
    sim::World w = makeWorld(p); Theo t; theoDoi(w, t);
    w.runUntil([](sim::World& x) { return !x.fireAlive; }, 90000);
    printf("    %-36s %s sau %u ms, phun %d, va %d, lùi %d, xa nhất lúc phun %.0f cm\n", k.ten,
           w.fireAlive ? "CHƯA DẬP" : "đã dập", w.now - 1000, w.judge.pumpStarts, w.judge.collisions, t.lui, t.xaNhatKhiPhun);
    CHECK(!w.fireAlive, "đi vòng rồi dập được lửa");
    CHECK(w.visited(ST_DETOUR), "phải qua trạng thái DETOUR");
    CHECK(w.judge.collisions == 0, "không va vật chắn");
    CHECK(t.lui == 0, "không bao giờ lùi");
    CHECK(t.xaNhatKhiPhun <= w.core.cfg.sprayMaxCm + 10, "chỉ phun khi lửa thật trong tầm (không phun vào vật chắn)");
    CHECK(w.judge.violations() == 0, "không vi phạm khóa an toàn");
  }
}

static void t24() {
  sim::Params p; p.fireX = 140;
  for (int y = -200; y <= 200; y += 20) p.obstacles.push_back({70, (double)y, 10});
  sim::World w = makeWorld(p); Theo t; theoDoi(w, t);
  w.runUntil([](sim::World& x) { return x.out.reason == R_NEED_OPERATOR; }, 90000);
  w.run(1000);                                   // quán tính: xe có thể đang tiến lúc hết lượt
  const double x0 = w.x, y0 = w.y; int lenh = 0;
  auto cu = w.hook; w.hook = [&](sim::World& x) { cu(x); if (x.out.left || x.out.right) ++lenh; };
  w.run(5000);
  printf("    trạng thái %s/%s, phun %d, va %d, lùi %d, dịch thêm sau khi dừng %.1f cm, lệnh bánh %d\n", stateName(w.out.state),
         reasonName(w.out.reason), w.judge.pumpStarts, w.judge.collisions, t.lui, hypot(w.x - x0, w.y - y0), lenh);
  CHECK(w.out.state == ST_IDLE && w.out.reason == R_NEED_OPERATOR, "tường kín: hết lượt đi vòng thì dừng chờ người");
  CHECK(w.out.block & B_NEED_OPERATOR, "báo B_NEED_OPERATOR");
  CHECK(w.judge.pumpStarts == 0, "không phun vào tường");
  CHECK(w.judge.collisions == 0 && t.lui == 0, "không va, không lùi");
  CHECK(lenh == 0 && hypot(w.x - x0, w.y - y0) < 0.5, "đã dừng thì đứng yên, không tự thử lại");
  // Người can thiệp: đổi sang tay rồi về tự động -> được thử lại từ đầu.
  w.core.requestMode(MODE_MANUAL, w.now); w.run(100); w.core.requestMode(MODE_AUTO, w.now); w.run(3000);
  CHECK(!(w.out.block & B_NEED_OPERATOR) && w.out.reason != R_NEED_OPERATOR, "đổi chế độ thì bỏ trạng thái chờ người");
}

static void t25() {
  // Làm mượt bánh: tăng tối đa (từ 0 lên wheelKickPwm, sau đó mỗi chu kỳ wheelSlewPwmPerS*dt);
  // giảm / dừng thì ngay; đổi chiều phải qua 0; dừng khẩn cắt ngay; lái tay không bị làm mượt.
  sim::Params p; p.fireX = 70; p.fireY = 90;
  sim::World w = makeWorld(p);
  const int stepMax = (int)(w.core.cfg.wheelSlewPwmPerS * 0.02f + 0.5f);
  int bad = 0, flips = 0, prevL = 0, prevR = 0; bool estopOk = true;
  w.hook = [&](sim::World& x) {
    const int L = x.out.left, R = x.out.right;
    auto kiem = [&](int a, int b) {
      if (a && b && ((a > 0) != (b > 0))) ++flips;                       // đổi chiều không qua 0
      const int A = a < 0 ? -a : a, B = b < 0 ? -b : b;
      if (A > B && A > (B ? B + stepMax : (int)x.core.cfg.wheelKickPwm)) ++bad;
    };
    kiem(L, prevL); kiem(R, prevR); prevL = L; prevR = R;
    if (x.out.state == ST_APPROACH && x.now > 9000 && estopOk && (L || R)) {
      x.core.estop(x.now); const Output& o = x.core.output(); estopOk = !o.left && !o.right && !o.pump;
    }
  };
  w.run(15000);
  printf("    tăng quá giới hạn %d lần, đổi chiều không qua 0 %d lần, dừng khẩn cắt ngay: %s\n", bad, flips, estopOk ? "có" : "KHÔNG");
  CHECK(bad == 0, "tăng tốc trong giới hạn làm mượt");
  CHECK(flips == 0, "đổi chiều phải qua 0");
  CHECK(estopOk, "dừng khẩn cắt bánh ngay, không bị làm mượt");
  Core c; uint32_t t = 0;
  c.onManual(man(1, 0, 0), t); c.step(t); t += 20; c.onManual(man(2, 230, -230), t);
  CHECK(c.step(t).left == 230 && c.output().right == -230, "lái tay không bị làm mượt");
}

static void t26() {
  // Siêu âm hỏng hẳn ngay khi bắt đầu đi vòng: không được đi mù, phải dừng chờ người.
  sim::Params p; p.fireX = 130; p.obstacles.push_back({55, 0, 10});
  sim::World w = makeWorld(p); Theo t; theoDoi(w, t);
  double xHong = 0, yHong = 0; bool hong = false;
  auto cu = w.hook;
  w.hook = [&](sim::World& x) {
    cu(x);
    if (!hong && x.out.state == ST_DETOUR) { hong = true; x.p.sonarBroken = true; xHong = x.x; yHong = x.y; }
  };
  w.runUntil([](sim::World& x) { return x.out.reason == R_NEED_OPERATOR; }, 60000);
  const double dich = hypot(w.x - xHong, w.y - yHong);
  printf("    siêu âm hỏng lúc đi vòng: %s, dịch sau khi hỏng %.1f cm, va %d, phun %d\n",
         w.out.reason == R_NEED_OPERATOR ? "dừng chờ người" : reasonName(w.out.reason), dich, w.judge.collisions, w.judge.pumpStarts);
  CHECK(hong, "đã vào được DETOUR");
  CHECK(w.out.reason == R_NEED_OPERATOR, "siêu âm im lặng quá lâu: dừng chờ người");
  CHECK(w.judge.collisions == 0 && w.judge.pumpStarts == 0 && t.lui == 0, "không va, không phun, không lùi");
  // Hỏng ĐÚNG lúc vừa đo được vật rồi xoay đi trông y như "xoay ra chỗ trống" (một cảm biến không phân biệt được):
  // tối đa một đoạn tiến chậm blindLegMs (~26 cm ở slowPwm), sau đó im lặng quá sonarDeadMs thì chờ người.
  CHECK(dich < 30, "đi mù tối đa một đoạn chậm ngắn");
}

static void t27() {
  // fireNearAdc chưa hiệu chuẩn (cảm biến lửa thật yếu hơn giả định): xe coi chính đám lửa là vật chắn.
  // Chấp nhận KHÔNG dập được, nhưng phải an toàn: không phun nhầm, không va lửa, không lùi, cuối cùng chờ người.
  sim::Params p; p.fireX = 90; p.flameK = 100;   // lửa yếu: ở 30 cm cảm biến giữa chỉ ~1600 ADC
  sim::World w = makeWorld(p); Theo t; theoDoi(w, t);
  w.runUntil([](sim::World& x) { return x.out.reason == R_NEED_OPERATOR || !x.fireAlive; }, 120000);
  printf("    kết quả: %s/%s, phun %d, va %d, lùi %d, gần lửa nhất lúc dừng %.0f cm\n", stateName(w.out.state),
         reasonName(w.out.reason), w.judge.pumpStarts, w.judge.collisions, t.lui, w.dist());
  CHECK(w.judge.collisions == 0 && t.lui == 0, "không va lửa, không lùi");
  CHECK(w.judge.pumpStarts == 0 || !w.fireAlive, "không phun nhầm");
  CHECK(w.out.reason == R_NEED_OPERATOR || !w.fireAlive, "kết thúc an toàn: chờ người (cần hiệu chuẩn fireNearAdc)");
}

static void t28() {
  // Vật chắn CAO hơn camera (tường): lửa khuất hẳn, chỉ còn khói (MQ-2 không cho biết hướng) = 1 phương thức.
  // Xe phải đứng yên quét camera (không lăn bánh với 1 phương thức), không phun, không va. Không tìm được lửa:
  // đó là giới hạn cảm biến (cần người hoặc chế độ đi tìm), không phải lỗi.
  std::vector<sim::Obstacle> tuong;
  for (int y = -40; y <= 40; y += 20) tuong.push_back({70, (double)y, 10});
  sim::Params p; p.fireX = 140; p.obstacles = tuong; p.vatCheCamera = true; p.khoiQuaVat = 0.6;
  sim::World w = makeWorld(p); Theo t; theoDoi(w, t);
  double xoay = 0, thTruoc = 0;
  auto cu = w.hook; w.hook = [&](sim::World& x) { cu(x); xoay += fabs(x.th - thTruoc); thTruoc = x.th; };
  w.runUntil([](sim::World& x) { return x.out.reason == R_SMOKE_NO_FIRE; }, 120000);
  printf("    tường cao: %s/%s, xe dịch %.1f cm, đã xoay tại chỗ %.0f°, phun %d, va %d\n", stateName(w.out.state),
         reasonName(w.out.reason), hypot(w.x, w.y), sim::deg(xoay), w.judge.pumpStarts, w.judge.collisions);
  CHECK(w.visited(ST_SEARCH), "chỉ có khói lâu: xoay tìm tại chỗ (V5.9)");
  CHECK(sim::deg(xoay) >= 330, "xoay thật ít nhất gần một vòng (góc chỉ là ước lượng)");
  CHECK(w.out.state == ST_SUSPECT && w.out.reason == R_SMOKE_NO_FIRE && (w.out.block & B_SMOKE_NO_FIRE),
        "hết vòng không thấy lửa: đứng yên báo người");
  CHECK(hypot(w.x, w.y) < 1.0, "chỉ xoay tại chỗ, không tiến khi lửa khuất hẳn");
  CHECK(w.judge.pumpStarts == 0 && w.judge.collisions == 0 && t.lui == 0, "không phun, không va, không lùi");
  // Không xoay lại liền: chờ smokeScanCooldownMs
  const uint32_t t0 = w.now; int xoayLai = 0;
  w.hook = [&](sim::World& x) { if (x.out.state == ST_SEARCH) ++xoayLai; };
  w.run(20000);
  CHECK(xoayLai == 0 && w.now - t0 >= 20000, "không xoay lại ngay sau một vòng");
}

static void t29() {
  // Lửa ở SAU LƯNG xe: cảm biến lửa (chỉ nhìn trước) và camera (pan ±60°) không thấy, chỉ MQ-2 báo khói.
  // V5.8 đứng yên mãi; V5.9 xoay tại chỗ tìm, thấy lửa thì căn hướng, tiến, dập như thường.
  sim::Params p; p.fireX = -90; p.fireY = 35;
  sim::World w = makeWorld(p); Theo t; theoDoi(w, t);
  w.runUntil([](sim::World& x) { return !x.fireAlive; }, 90000);
  printf("    lửa sau lưng: %s sau %u ms, phun %d, va %d, lùi %d\n", w.fireAlive ? "CHƯA DẬP" : "đã dập", w.now - 1000,
         w.judge.pumpStarts, w.judge.collisions, t.lui);
  CHECK(w.visited(ST_SEARCH), "phải xoay tìm");
  CHECK(!w.fireAlive, "xoay tìm thấy lửa rồi dập được");
  CHECK(w.judge.collisions == 0 && t.lui == 0 && w.judge.violations() == 0, "không va, không lùi, không vi phạm khóa");
}

static void t30() {
  // Khói rất dày (MQ-2 vượt nền >= smokeDenseDelta): không xoay tìm, đứng yên báo người.
  sim::Params p; p.fireX = -90; p.fireY = 35; p.smokeMax = 900;
  sim::World w = makeWorld(p); Theo t; theoDoi(w, t);
  double xoay = 0, thTruoc = 0;
  auto cu = w.hook; w.hook = [&](sim::World& x) { cu(x); xoay += fabs(x.th - thTruoc); thTruoc = x.th; };
  w.run(40000);
  printf("    khói dày: %s/%s, xoay %.0f°, dịch %.1f cm, phun %d\n", stateName(w.out.state), reasonName(w.out.reason),
         sim::deg(xoay), hypot(w.x, w.y), w.judge.pumpStarts);
  CHECK(!w.visited(ST_SEARCH) && sim::deg(xoay) < 1, "khói dày: không xoay tìm");
  CHECK(w.out.reason == R_DENSE_SMOKE && (w.out.block & B_DENSE_SMOKE), "báo khói dày");
  CHECK(hypot(w.x, w.y) < 0.5 && w.judge.pumpStarts == 0, "đứng yên, không phun");
}

// 200 cảnh vật chắn ngẫu nhiên giữa xe và lửa (kích thước, vị trí lệch, lửa xa/gần, motor lệch).
// An toàn phải đúng 100%; tỷ lệ dập được để tham khảo.
static void r02() {
  std::mt19937 rng(20261115);
  std::uniform_real_distribution<double> U(0, 1);
  int ok = 0, viol = 0, va = 0, lui = 0, phunXa = 0, cho = 0; const int N = 200;
  for (int i = 0; i < N; ++i) {
    sim::Params p;
    const double ang = (U(rng) * 2 - 1) * 30 * sim::PI / 180, d = 110 + U(rng) * 80;
    p.fireX = d * cos(ang); p.fireY = d * sin(ang);
    const double f = 0.35 + 0.3 * U(rng), lech = (U(rng) * 2 - 1) * 15, r = 6 + U(rng) * 10;
    p.obstacles.push_back({p.fireX * f - p.fireY / d * lech, p.fireY * f + p.fireX / d * lech, r});
    p.leftScale = 0.7 + 0.3 * U(rng); p.rightScale = 0.7 + 0.3 * U(rng); p.turnEff = 0.4 + 0.5 * U(rng);
    sim::World w = makeWorld(p); w.trace = false; Theo t; theoDoi(w, t);
    w.runUntil([](sim::World& x) { return !x.fireAlive || x.out.reason == R_NEED_OPERATOR; }, 90000);
    if (!w.fireAlive) ++ok;
    if (w.out.reason == R_NEED_OPERATOR) ++cho;
    viol += w.judge.violations() - w.judge.collisions; va += w.judge.collisions; lui += t.lui;
    if (t.xaNhatKhiPhun > w.core.cfg.sprayMaxCm + 10) ++phunXa;
  }
  printf("    dập được %d/%d, dừng chờ người %d, cảnh có va %d, lệnh lùi %d, phun khi lửa ngoài tầm %d, vi phạm khóa %d\n",
         ok, N, cho, va, lui, phunXa, viol);
  CHECK(viol == 0, "không vi phạm khóa an toàn ở mọi cảnh");
  CHECK(lui == 0, "không bao giờ lùi");
  // Giới hạn cảm biến: vật lệch nằm trong búp siêu âm nhưng không che cảm biến lửa, lửa trong ~90 cm làm cảm biến
  // giữa bão hòa như ở 35 cm -> không phân biệt được (firmware cũ: 199/200 cảnh phun vào vật). Va hông: xe chỉ có
  // siêu âm trước (T22). Hai chỉ số này giữ dưới ngưỡng để phát hiện thoái lui, không phải đã giải quyết.
  CHECK(phunXa <= N * 4 / 100, "phun vào vật chắn <= 4% cảnh");
  CHECK(va <= N * 3 / 100 * 10, "va hông ít (tổng số lần chạm <= 60 trên 200 cảnh)");
  CHECK(ok >= N * 90 / 100, "dập được >= 90% cảnh có vật chắn");
}

static void t06() {
  sim::Params p; p.camEnabled = false; p.smokeEnabled = false;
  sim::World w = makeWorld(p);
  w.run(15000);
  const double moved = hypot(w.x, w.y);
  printf("    trạng thái cuối %s, xe dịch %.1f cm, pan %.0f°\n", stateName(w.out.state), moved, w.out.panDeg);
  CHECK(w.judge.pumpStarts == 0, "chỉ một phương thức thì không phun");
  CHECK(moved < 0.5 && fabs(w.th) < 1e-6, "chỉ một phương thức thì không lăn bánh");
  CHECK(w.out.state == ST_SUSPECT, "ở trạng thái SUSPECT");
}

static void t12() {
  sim::Params p; p.sonarBroken = true;
  sim::World w = makeWorld(p);
  CHECK(w.runUntil([](sim::World& x) { return x.out.block & B_SONAR; }, 10000),
        "thiếu echo ngay từ đầu vẫn vào thời gian chờ");
  const uint32_t waitingSince = w.now;
  CHECK(w.out.reason == R_SONAR_INVALID && !(w.out.block & B_NEED_OPERATOR),
        "báo thiếu số đo trước khi hết thời gian chờ");
  CHECK(w.runUntil([](sim::World& x) { return x.out.reason == R_NEED_OPERATOR; }, w.core.cfg.sonarDeadMs + 20),
        "hết thời gian chờ dù chưa từng có echo");
  CHECK(w.now - waitingSince >= w.core.cfg.sonarDeadMs, "chờ đủ hạn khi chưa từng có echo");
  w.judge.print();
  CHECK(w.judge.pumpStarts == 0, "siêu âm hỏng thì không bơm");
  CHECK(w.x < 1.0, "không tiến mù về phía trước");
  CHECK((w.out.block & (B_SONAR | B_NEED_OPERATOR)) == (B_SONAR | B_NEED_OPERATOR),
        "giữ lý do thiếu echo cùng trạng thái chờ người");

  w.p.sonarBroken = false;
  w.core.requestMode(MODE_AUTO, w.now);  // Lệnh AUTO lặp lại không xác nhận chạy tiếp.
  CHECK(!w.runUntil([](sim::World& x) { return x.out.left || x.out.right || x.out.pump; }, 2000),
        "echo trở lại không tự khởi động bánh hoặc bơm");
  CHECK(w.out.sonarValid && w.out.reason == R_NEED_OPERATOR, "giữ chờ người khi có echo mới");
  w.core.requestMode(MODE_MANUAL, w.now);
  w.run(100);
  w.core.requestMode(MODE_AUTO, w.now);
  CHECK(w.runUntil([](sim::World& x) { return x.out.left > 0 && x.out.right > 0; }, 10000),
        "người chuyển tay rồi tự động thì cho phép tiếp cận lại");
}

static void t31() {
  sim::Params p; p.fireX = 28; p.sonarPeriod = 20;
  Config cfg; cfg.sonarDeadMs = 1000;
  sim::World w = makeWorld(p, cfg);
  CHECK(w.runUntil([](sim::World& x) { return x.out.state == ST_AIM; }, 5000), "đã tới bước căn vòi");

  w.p.sonarBroken = true;
  w.run(600);
  CHECK(w.out.state == ST_AIM && w.out.reason == R_SONAR_INVALID && (w.out.block & B_SONAR),
        "đang căn thì chờ số đo mới khi mất echo");
  CHECK(w.judge.pumpStarts == 0 && !w.out.left && !w.out.right,
        "không có lệnh bánh hoặc bơm khi chờ echo");

  w.p.sonarBroken = false;
  CHECK(w.runUntil([](sim::World& x) { return x.out.pump; }, 5000), "echo trở lại trước hạn thì tiếp tục căn và phun");
  CHECK(w.judge.violations() == 0, "phục hồi qua đủ khóa phun");
}

static void t32() {
  sim::Params p; p.fireX = 28; p.sonarPeriod = 20;
  Config cfg; cfg.sonarDeadMs = 1000;
  sim::World w = makeWorld(p, cfg);
  CHECK(w.runUntil([](sim::World& x) { return x.out.state == ST_AIM; }, 5000), "đã tới bước căn vòi");

  w.p.sonarBroken = true;
  CHECK(w.runUntil([](sim::World& x) { return x.out.reason == R_NEED_OPERATOR; }, cfg.sonarDeadMs + 40),
        "mất echo kéo dài khi căn vòi cũng chuyển sang chờ người");
  w.p.sonarBroken = false;
  CHECK(!w.runUntil([](sim::World& x) { return x.out.left || x.out.right || x.out.pump; }, 2000),
        "echo trở lại vẫn giữ bánh và bơm tắt");
  CHECK(w.out.sonarValid && (w.out.block & B_NEED_OPERATOR) && (w.out.block & B_SONAR),
        "giữ trạng thái chờ người và nguyên nhân dừng ban đầu");
  CHECK(w.judge.pumpStarts == 0, "không phát nhịp phun khi thiếu echo hoặc đang chờ người");
}

static void t13() {
  sim::Params p; p.fireX = 100;
  Config cfg; cfg.panLimitDeg = 15;
  sim::World w = makeWorld(p, cfg);
  bool moved = false, pumpAtLimit = true;
  w.hook = [&](sim::World& x) {
    if (!moved && x.out.state == ST_AIM) {   // lửa "nhảy" sang phải 25°, có vật chắn để siêu âm còn hợp lệ
      moved = true; const double d = x.dist();
      x.p.fireX = x.x + d * cos(x.th - 25 * sim::PI / 180); x.p.fireY = x.y + d * sin(x.th - 25 * sim::PI / 180);
      x.p.obstacles.push_back({x.x + 30 * cos(x.th), x.y + 30 * sin(x.th), 4});
    }
  };
  w.runUntil([](sim::World& x) { return x.sawReason(R_PAN_LIMIT); }, 15000);
  pumpAtLimit = w.out.pump;
  CHECK(moved, "đã vào AIM");
  CHECK(w.sawReason(R_PAN_LIMIT), "servo tới biên phải bàn giao cho thân xe");
  CHECK(!pumpAtLimit, "bơm tắt khi bàn giao");
  CHECK(w.out.state == ST_ALIGN, "chuyển về ALIGN");
}

static void t14() {
  sim::Params p; p.occludeReportsNegative = true;  // bộ nhận diện báo "không có lửa" khi bị nước che
  sim::World w = makeWorld(p);
  bool vetoDuringBlind = false;
  w.hook = [&](sim::World& x) {
    if (x.out.state == ST_SPRAY && x.out.camVeto) vetoDuringBlind = true;
  };
  w.runUntil([](sim::World& x) { return x.judge.firstPumpOff != 0; }, 60000);
  const uint32_t len = w.judge.firstPumpOff - w.judge.firstPumpOn;
  printf("    nhịp đầu dài %u ms\n", len);
  CHECK(len >= 1980 && len <= 2020, "nhịp phun giữ đủ 2 s dù camera bị che");
  CHECK(!vetoDuringBlind, "ảnh bị che không được dùng để phủ quyết");
  // Ngay sau nhịp: camera vẫn báo âm tính do nước, không được kết luận đã dập
  w.run(300);
  CHECK(!w.out.camVeto, "ảnh chụp trong 0,5 s sau khi phun không được dùng");
}

static void t15() {
  sim::Params p; p.smokeEnabled = false; p.fireHealthMs = 3500;
  sim::World w = makeWorld(p);
  uint32_t pulseEnd = 0;
  w.camFilter = [&](CameraPacket&) {
    if (!pulseEnd) return true;
    return (int32_t)(w.now - (pulseEnd + 1600)) >= 0;  // camera mất tới 1,6 s sau nhịp
  };
  w.hook = [&](sim::World& x) { if (!pulseEnd && x.judge.firstPumpOff) pulseEnd = x.judge.firstPumpOff; };
  w.runUntil([](sim::World& x) { return x.judge.pumpStarts >= 2; }, 30000);
  CHECK(w.judge.pumpStarts >= 2, "phải có nhịp thứ hai khi camera trở lại");
  if (w.judge.starts.size() >= 2) {
    const uint32_t gap = w.judge.starts[1] - pulseEnd;
    printf("    khoảng nghỉ thực tế %u ms (tối thiểu 1000)\n", gap);
    CHECK(gap >= 1600, "không mở nhịp kế chỉ vì hết 1 s nghỉ");
  }
  CHECK(w.judge.violations() == 0, "không vi phạm khóa an toàn");
}

static void t16() {
  sim::Params p; p.fireHealthMs = 1e9;
  Config cfg; cfg.budgetMs = 3000;
  sim::World w = makeWorld(p, cfg);
  w.run(40000);
  printf("    tổng thời gian bơm %u ms (ngân sách 3000)\n", w.judge.pumpMs);
  CHECK(w.judge.pumpMs <= 3020, "không vượt ngân sách");
  CHECK(w.out.block & B_BUDGET, "báo hết ngân sách");
  const int startsBefore = w.judge.pumpStarts;
  w.core.requestMode(MODE_MANUAL, w.now); w.core.requestMode(MODE_AUTO, w.now);
  w.run(15000);
  CHECK(w.judge.pumpStarts == startsBefore, "đổi chế độ không cấp ngân sách mới");
  // Lái tay bấm bơm cũng không được
  w.core.requestMode(MODE_MANUAL, w.now);
  uint32_t s = 1;
  w.hook = [&](sim::World& x) { x.core.onManual(man(s, 0, 0, s > 2), x.now); ++s; };
  w.run(1000);
  CHECK(w.judge.pumpStarts == startsBefore, "bơm tay cũng bị chặn khi hết ngân sách");
  w.hook = nullptr;
  CHECK(w.core.refillBudget(), "nạp lại ngân sách ở chế độ tay khi bơm tắt");
  CHECK(w.core.budgetUsedMs() == 0, "ngân sách về 0");
}

static void t18() {
  const State targets[] = {ST_ALIGN, ST_APPROACH, ST_AIM, ST_SPRAY, ST_REST};
  for (State tgt : targets) {
    sim::Params p; p.fireX = 70; p.fireY = 60;
    sim::World w = makeWorld(p);
    bool hit = false; bool safeNow = false;
    w.hook = [&](sim::World& x) {
      if (!hit && x.out.state == tgt) {
        hit = true; x.core.estop(x.now);
        const Output& o = x.core.output();
        safeNow = !o.pump && !o.left && !o.right;
      }
    };
    w.runUntil([&](sim::World&) { return hit; }, 60000);
    w.run(2000);
    printf("    dừng khẩn tại %-8s: %s\n", stateName(tgt), hit ? "đã tới" : "KHÔNG TỚI");
    CHECK(hit, "phải tới được trạng thái cần thử");
    CHECK(safeNow, "output an toàn ngay khi gọi estop()");
    CHECK(w.out.state == ST_ESTOP && !w.out.pump && !w.out.left && !w.out.right, "giữ ESTOP");
    CHECK(!w.core.requestMode(MODE_AUTO, w.now), "không đổi chế độ khi đang ESTOP");
    CHECK(w.judge.vEstop == 0, "không bơm khi ESTOP");
  }
  // Dừng khẩn khi đang bơm tay
  Core c; uint32_t t = 0;
  c.onManual(man(1, 0, 0), t); c.step(t); t += 20;
  c.onManual(man(2, 0, 0, true), t); CHECK(c.step(t).pump, "bơm tay chạy");
  c.estop(t); CHECK(!c.output().pump, "estop tắt bơm tay ngay");
  t += 20; c.onManual(man(3, 0, 0, true), t); CHECK(!c.step(t).pump, "ESTOP bỏ qua lệnh tay");
  c.clearEstop(t); t += 20; c.onManual(man(4, 200, 200, true), t);
  CHECK(!c.step(t).pump && c.output().left == 0, "sau khi bỏ ESTOP phải về trung tính mới lái");
}

static void t20() {
  sim::Params p; p.fireHealthMs = 1500; p.smokeDecayS = 60;  // khói tan rất chậm
  sim::World w = makeWorld(p);
  w.runUntil([](sim::World& x) { return !x.fireAlive; }, 60000);
  const int starts = w.judge.pumpStarts;
  w.run(10000);
  printf("    khói còn %.0f ADC trên nền, nhịp phun sau khi tắt lửa: %d\n", w.smoke, w.judge.pumpStarts - starts);
  CHECK(!w.fireAlive, "lửa đã tắt");
  CHECK(w.smoke > 150, "khói vẫn còn (điều kiện của ca thử)");
  CHECK(w.judge.pumpStarts == starts, "chỉ còn khói thì không phun tiếp");
  CHECK(w.out.state == ST_IDLE || w.out.state == ST_SUSPECT, "dừng ở IDLE/SUSPECT");
}

static void t21() {
  const double taus[2] = {0.15, 0.6};
  for (double tau : taus) {
    sim::Params p; p.tau = tau;
    sim::World w = makeWorld(p);
    w.runUntil([](sim::World& x) { return x.judge.pumpStarts >= 1; }, 60000);
    printf("    tau=%.2fs: tốc độ THẬT lúc bắt đầu phun %.2f cm/s\n", tau, w.judge.maxSpeedAtStart);
    CHECK(w.judge.vSettle == 0, "phun chỉ sau settleMs kể từ lệnh bánh cuối");
    if (tau > 0.5)
      printf("    -> với quán tính lớn, settleMs=500 chưa đủ: phải ĐO thời gian trôi trên xe thật\n");
  }
}

// ---------------------------------------------------------------- ca thử logic thuần
static void t07() {
  Core c; c.requestMode(MODE_AUTO, 0);
  c.onCamera(cam(1, 1, true), 1000);
  // tuổi = 60 (laptop) + (now-1000) + 100 (trễ mạng tối đa) ; hạn 1500
  CHECK(c.step(2339).camVote, "1 ms trước hạn: còn hiệu lực");
  CHECK(c.step(2340).camVote, "đúng hạn 1500 ms: còn hiệu lực");
  CHECK(!c.step(2341).camVote, "1 ms sau hạn: hết hiệu lực");
  CHECK(c.output().block & B_CAM_STALE, "báo B_CAM_STALE");
}

static void t08() {
  Core c; c.requestMode(MODE_AUTO, 0);
  c.onCamera(cam(1, 1, true, 0, 1401), 5000);
  CHECK(!c.step(5000).camVote, "gói vừa nhận nhưng ảnh đã 1401 ms + 100 ms trễ mạng: không tính");
  c.onCamera(cam(1, 2, true, 0, 1400), 5020);
  CHECK(c.step(5020).camVote, "ảnh 1400 + 100 = 1500 ms: còn tính");
}

static void t09() {
  Core c;
  CHECK(c.onCamera(cam(7, 10, true), 0), "gói đầu");
  CHECK(!c.onCamera(cam(7, 10, true), 10), "gói lặp bị bỏ");
  CHECK(!c.onCamera(cam(7, 9, true), 20), "gói đảo thứ tự bị bỏ");
  CHECK(c.onCamera(cam(7, 11, true), 30), "gói mới hơn được nhận");
  CHECK(c.onCamera(cam(99, 1, true), 40), "laptop khởi động lại (phiên mới) seq=1 được nhận");
  CHECK(!c.onCamera(cam(7, 12, true), 50), "gói trễ của phiên cũ bị bỏ");
  Core d;
  CHECK(d.onCamera(cam(5, 0xFFFFFFFEu, true), 0), "gần tràn");
  CHECK(d.onCamera(cam(5, 0xFFFFFFFFu, true), 10), "max");
  CHECK(d.onCamera(cam(5, 0u, true), 20), "tràn số về 0 vẫn nhận");
  CHECK(!d.onCamera(cam(5, 0xFFFFFFFFu, true), 30), "sau tràn, gói cũ bị bỏ");
  CameraPacket bad = cam(5, 1, true, NAN);
  CHECK(!d.onCamera(bad, 40), "dữ liệu NaN bị bỏ");
}

static void t10() {
  Core c; c.requestMode(MODE_AUTO, 0);
  uint32_t t = 0, seq = 1;
  // Pha 1: lửa ở cảm biến TRÁI + khói; camera nhìn thẳng (pan 0) báo "không lửa".
  for (; t < 600; t += 20) {
    c.onFlame(flame(2000, 3600, 3700), t); c.onSmoke(smoke(600, true), t);
    if (t % 120 == 0) c.onCamera(cam(1, seq++, false), t);
    c.step(t);
  }
  printf("    pha 1: sec=%d votes=%u veto=%d st=%s\n", c.output().flameSector, c.output().votes,
         c.output().camVeto, stateName(c.output().state));
  CHECK(c.output().votes == 2, "lửa trái + khói = 2 phương thức");
  CHECK(!c.output().camVeto, "camera nhìn thẳng, lửa bên trái: không được phủ quyết");
  CHECK(c.output().state == ST_ALIGN, "vẫn xoay thân về phía lửa");
  // Pha 2: thân đã quay, lửa ở cảm biến GIỮA, camera nhìn đúng hướng vẫn không thấy lửa.
  for (; t < 1600; t += 20) {
    c.onFlame(flame(3700, 2000, 3700), t); c.onSmoke(smoke(600, true), t);
    if (t % 120 == 0) c.onCamera(cam(1, seq++, false), t);
    c.step(t);
  }
  printf("    pha 2: sec=%d votes=%u veto=%d st=%s L=%d R=%d\n", c.output().flameSector, c.output().votes,
         c.output().camVeto, stateName(c.output().state), c.output().left, c.output().right);
  CHECK(c.output().camVeto, "camera nhìn đúng vùng, ảnh tốt, không lửa: phủ quyết");
  CHECK(c.output().state == ST_SUSPECT && c.output().left == 0 && !c.output().pump, "bị phủ quyết thì đứng yên, không bơm");
}

static void t11() {
  Core c; c.requestMode(MODE_AUTO, 0);
  c.onSmoke(smoke(900, false), 0);
  const Output& o = c.step(0);
  CHECK(!o.smokeVote, "MQ-2 chưa sẵn sàng không tạo phiếu khói");
  CHECK(o.block & B_SMOKE_UNKNOWN, "báo B_SMOKE_UNKNOWN");
  c.onSmoke(smoke(900, true), 20);
  CHECK(c.step(20).smokeVote, "sẵn sàng + vượt ngưỡng thì có phiếu");
  CHECK(!c.step(1100).smokeVote, "mẫu MQ-2 quá 1 s thì hết phiếu");
}

static void t17() {
  Core c; uint32_t t = 0;
  c.onManual(man(1, 0, 0), t); c.step(t);
  t = 100; c.onManual(man(2, 200, 180), t);
  CHECK(c.step(t).left == 200, "lái tay bình thường");
  CHECK(c.step(600).left == 200, "đúng 500 ms vẫn giữ");
  CHECK(c.step(601).left == 0, "quá 500 ms: dừng");
  CHECK(c.output().block & B_MANUAL_LINK, "báo mất tay cầm");
  CHECK(!c.onManual(man(2, 200, 180), 700), "gói cũ phát lại bị bỏ");
  c.onManual(man(3, 200, 180), 800);
  CHECK(c.step(800).left == 0, "mạng hồi phục với lệnh đang lái: chưa chạy");
  c.onManual(man(4, 0, 0), 820); c.step(820);
  c.onManual(man(5, 150, 150), 840);
  CHECK(c.step(840).left == 150, "về trung tính rồi mới lái lại");
  // Bơm tay giới hạn 3 s mỗi lần nhấn
  t = 900; uint32_t s = 6; uint32_t on = 0;
  for (; t < 5000; t += 20) { c.onManual(man(s++, 0, 0, true), t); if (c.step(t).pump) on += 20; }
  printf("    giữ nút bơm 4,1 s -> bơm chạy %u ms\n", on);
  CHECK(on <= 3020, "bơm tay tự ngắt sau 3 s, phải nhả nút mới bơm lại");
}

static void unitFlameDebounce() {
  Core c; uint32_t t = 0; c.requestMode(MODE_AUTO, 0);
  feedFlame(c, t, 180, flame(4000, 2500, 4000));
  CHECK(!c.output().flameVote, "lửa < 200 ms chưa tính");
  feedFlame(c, t, 60, flame(4000, 2500, 4000));
  CHECK(c.output().flameVote, "lửa >= 200 ms thì tính");
  feedFlame(c, t, 900, flame(4000, 3500, 4000));
  CHECK(c.output().flameVote, "tắt < 1 s vẫn giữ (chống nhấp nháy)");
  feedFlame(c, t, 200, flame(4000, 3500, 4000));
  CHECK(!c.output().flameVote, "tắt > 1 s thì bỏ");
  // Mất dữ liệu cảm biến lửa
  feedFlame(c, t, 300, flame(4000, 2500, 4000));
  CHECK(c.output().flameVote, "bật lại");
  CHECK(!c.step(t + 400).flameVote, "không có mẫu mới quá 300 ms thì không tính");
}

static void unitWrap() {
  // Toàn bộ T07 nhưng millis() sắp tràn
  Core c; c.requestMode(MODE_AUTO, 0);
  const uint32_t t0 = 0xFFFFFF00u;
  c.onCamera(cam(1, 1, true), t0);
  CHECK(c.step(t0 + 1340).camVote, "qua mốc tràn millis vẫn đúng hạn");
  CHECK(!c.step(t0 + 1341).camVote, "qua mốc tràn millis hết hạn đúng lúc");
}

// 300 cảnh ngẫu nhiên (hạt giống cố định): vị trí lửa, motor lệch, độ trượt, quán tính,
// trễ mạng, mất gói camera.
// Khóa an toàn phải đúng 100%; tỷ lệ dập được chỉ để tham khảo.
static void r01() {
  std::mt19937 rng(2026);
  std::uniform_real_distribution<double> U(0, 1);
  int ok = 0, viol = 0, misses = 0; const int N = 300;
  uint32_t worst = 0;
  for (int i = 0; i < N; ++i) {
    sim::Params p;
    const double ang = (U(rng) * 2 - 1) * 80 * sim::PI / 180, d = 60 + U(rng) * 100;
    p.fireX = d * cos(ang); p.fireY = d * sin(ang);
    p.leftScale = 0.6 + 0.4 * U(rng); p.rightScale = 0.6 + 0.4 * U(rng);
    p.turnEff = 0.3 + 0.65 * U(rng); p.tau = 0.1 + 0.2 * U(rng);
    p.camTransit = 40 + (uint32_t)(U(rng) * 60);
    const double loss = 0.3 * U(rng);           // mất 0–30% gói camera
    sim::World w = makeWorld(p);
    w.trace = false;
    w.camFilter = [&](CameraPacket&) { return U(rng) >= loss; };
    w.runUntil([](sim::World& x) { return !x.fireAlive; }, 60000);
    if (!w.fireAlive) { ++ok; if (w.now - 1000 > worst) worst = w.now - 1000; }
    viol += w.judge.violations(); misses += w.judge.misses;
  }
  printf("    dập được %d/%d cảnh, chậm nhất %u ms, vi phạm khóa an toàn %d, phun trượt %d\n",
         ok, N, worst, viol, misses);
  CHECK(viol == 0, "không vi phạm khóa an toàn ở mọi cảnh");
  CHECK(ok >= N * 95 / 100, "dập được >= 95% cảnh trong miền tham số đã khai báo");
}

static void unitManualReconnect() {
  Core c;
  CHECK(c.onManual(man(5000, 0, 0), 10), "phiên cũ gửi lệnh trung tính");
  CHECK(c.onManual(man(5001, 120, 120), 20), "phiên cũ lái được");
  CHECK(c.step(20).left == 120, "lệnh bánh phiên cũ có hiệu lực");
  CHECK(!c.onManual(man(1, 0, 0), 520), "phiên cũ còn hạn thì bỏ số thứ tự lùi");
  CHECK(!c.onManual(man(2, 120, 120), 521), "lệnh phiên mới có ga phải chờ về tâm");
  CHECK(c.onManual(man(3, 0, 0), 522), "sau khi hết hạn, nhận phiên mới ở vị trí trung tính");
  CHECK(c.step(522).left == 0, "về tâm giữ bánh đứng yên");
  CHECK(c.onManual(man(4, 120, 120), 523), "phiên mới nhận số thứ tự tăng");
  CHECK(c.step(523).left == 120, "phiên mới lái được khi gạt lại");
  CHECK(!c.onManual(man(4, 255, 255), 524), "vẫn bỏ gói trùng trong phiên mới");
}

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) if (!strcmp(argv[i], "-v")) g_verbose = true;
  const Case cases[] = {
    {"T01", "Lửa trước mặt, đủ cảm biến", t01},
    {"T02", "Lửa bên trái / phải", t02},
    {"T03", "Motor một bên yếu hơn", t03},
    {"T04", "Đổi ma sát / độ trượt khi xoay", t04},
    {"T05", "Vật chắn trước, lửa lệch phía sau", t05},
    {"T06", "Chỉ một phương thức báo cháy", t06},
    {"T07", "Camera quá hạn 1,5 s (trước/tại/sau mốc)", t07},
    {"T08", "Gói mới chứa ảnh cũ", t08},
    {"T09", "Gói lặp, đảo thứ tự, laptop khởi động lại, tràn seq", t09},
    {"T10", "Camera nhìn lệch vùng lửa", t10},
    {"T11", "MQ-2 chưa sấy / chưa lấy nền", t11},
    {"T12", "Chưa từng có echo: hết hạn thì chờ người xác nhận", t12},
    {"T31", "Mất echo ngắn khi căn vòi: tiếp tục sau khi có số đo", t31},
    {"T32", "Mất echo kéo dài khi căn vòi: chờ người xác nhận", t32},
    {"T13", "Servo tới giới hạn", t13},
    {"T14", "Nước che ảnh trong lúc phun", t14},
    {"T15", "Ảnh chưa phục hồi sau 1 s nghỉ", t15},
    {"T16", "Hết ngân sách bơm", t16},
    {"T17", "Mất tay cầm quá 0,5 s", t17},
    {"T18", "Dừng khẩn ở mọi trạng thái", t18},
    {"T20", "Lửa tắt nhưng khói còn", t20},
    {"T21", "Ngắt motor nhưng xe còn trôi", t21},
    {"U01", "Lọc nhiễu cảm biến lửa 200 ms / 1 s", unitFlameDebounce},
    {"U02", "millis() tràn số", unitWrap},
    {"U03", "Mở lại app nhận lệnh tay sau khi về tâm", unitManualReconnect},
    {"R01", "300 cảnh ngẫu nhiên", r01},
    {"T23", "Vật chắn đường tới lửa: đi vòng rồi dập", t23},
    {"T24", "Tường kín: hết lượt đi vòng thì chờ người", t24},
    {"T25", "Làm mượt bánh, dừng khẩn vẫn cắt ngay", t25},
    {"T26", "Siêu âm hỏng giữa lúc đi vòng", t26},
    {"T27", "fireNearAdc chưa hiệu chuẩn: an toàn dù không dập", t27},
    {"T28", "Vật chắn cao che cả camera: xoay tìm tại chỗ rồi báo người", t28},
    {"T29", "Lửa sau lưng xe, chỉ có khói: xoay tìm rồi dập", t29},
    {"T30", "Khói rất dày: không xoay tìm, báo người", t30},
    {"R02", "200 cảnh vật chắn ngẫu nhiên (vật THẤP hơn camera)", r02},
  };
  int passed = 0, n = 0;
  for (const Case& k : cases) {
    ++n; g_caseFail = 0;
    printf("[%s] %s\n", k.id, k.name);
    k.fn();
    printf("  => %s\n", g_caseFail ? "KHÔNG ĐẠT" : "ĐẠT");
    if (!g_caseFail) ++passed;
  }
  printf("[T19] Pin yếu / reset / treo     => CHƯA CHẠY (cần thử watchdog trên ESP32 thật)\n");
  printf("[T22] Vật cản phía sau / bên hông => CHƯA CHẠY (xe chỉ có một siêu âm phía trước)\n");
  printf("\nTổng: %d/%d ca đạt, %d/%d kiểm tra đạt\n", passed, n, g_check - g_fail, g_check);
  return g_fail ? 1 : 0;
}
