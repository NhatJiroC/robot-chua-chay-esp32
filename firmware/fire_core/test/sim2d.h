#pragma once
// sim2d.h — Mô phỏng 2D rất đơn giản để thử fire_core.h trên PC.
// KHÔNG phải mô hình vật lý chính xác: mục đích là tạo đủ các khó khăn
// (trễ camera, trôi sau khi ngắt motor, motor lệch, trượt khi xoay, nước che ảnh)
// để kiểm tra logic. Mọi tham số đều là giả định.
//
// Bộ chấm điểm (Judge) biết vị trí thật; lõi điều khiển KHÔNG được biết.

#include "../fire_core.h"
#include <math.h>
#include <stdio.h>
#include <deque>
#include <functional>
#include <random>
#include <vector>

namespace sim {

const double PI = 3.14159265358979323846;
inline double deg(double r) { return r * 180.0 / PI; }
inline double wrapDeg(double a) { while (a > 180) a -= 360; while (a < -180) a += 360; return a; }

struct Obstacle { double x, y, r; };

struct Params {
  // Xe
  double maxSpeed = 40;      // cm/s ở PWM 255
  int    deadband = 70;      // PWM dưới mức này bánh không quay
  double tau = 0.15;         // s, quán tính (tăng tốc và trôi sau khi ngắt)
  double track = 15;         // cm, khoảng cách hai bên bánh
  double turnEff = 0.6;      // < 1 do bốn bánh trượt khi xoay
  double leftScale = 1, rightScale = 1;
  // Lửa
  double fireX = 120, fireY = 0, fireHealthMs = 3000;
  double flameK = 1300, flameRef = 150, flameNoise = 20;
  // Camera
  uint32_t camPeriod = 125, camProc = 60, camTransit = 90;
  double hfov = 60, vfov = 45, camRange = 400, camHeight = 15;
  double fixedCameraPitchDeg = -10;  // giả định riêng của mô phỏng, độc lập góc vòi
  bool occludeReportsNegative = false;  // true: bộ nhận diện báo "không lửa" thay vì "ảnh hỏng"
  uint32_t occludeAfterMs = 500;
  bool camEnabled = true;
  // Vật chắn CAO hơn camera (tường, tủ): che cả camera, không chỉ cảm biến lửa. Mặc định false = vật thấp hơn
  // camera (hộp, xô, chân ghế) nên camera trên cụm pan/tilt vẫn thấy lửa phía sau.
  bool vatCheCamera = false;
  // Khói qua / vòng quanh vật chắn cao: chỉ còn tỉ lệ này (MQ-2 chỉ biết "có khói", không biết hướng).
  double khoiQuaVat = 1.0;
  // Siêu âm
  double sonarCone = 12; bool sonarBroken = false; uint32_t sonarPeriod = 60;
  bool sonarPulseTiming = false, sonarSignalsNoTarget = false;
  std::vector<Obstacle> obstacles;
  // MQ-2
  uint32_t smokeReadyAt = 0; double smokeMax = 400, smokeDecayS = 10;
  bool smokeEnabled = true;
};

struct Judge {
  int pumpStarts = 0; uint32_t pumpMs = 0; uint32_t firstPumpOn = 0, firstPumpOff = 0;
  std::vector<uint32_t> starts, ends;
  int vDriveWhilePump = 0, vVotes = 0, vRange = 0, vSettle = 0, vEstop = 0, collisions = 0, misses = 0;
  double maxSpeedAtStart = 0; uint32_t maxPushMs = 0;  // thời gian dài nhất cứ đẩy vào vật
  int violations() const { return vDriveWhilePump + vVotes + vRange + vSettle + vEstop + collisions; }
  void print() const {
    printf("    judge: pump_starts=%d pump_ms=%u viol(drive=%d votes=%d range=%d settle=%d estop=%d) "
           "collisions=%d (đẩy tối đa %ums) misses=%d max_speed_at_start=%.1fcm/s\n",
           pumpStarts, pumpMs, vDriveWhilePump, vVotes, vRange, vSettle, vEstop, collisions, maxPushMs, misses,
           maxSpeedAtStart);
  }
};

class World {
 public:
  Params p; fc::Core core; Judge judge;
  uint32_t now = 1000;   // bắt đầu khác 0 để không dựa vào millis()=0
  double x = 0, y = 0, th = 0, vL = 0, vR = 0;
  double fireHealth = 0; bool fireAlive = true; double smoke = 0;
  fc::Output out;
  std::function<void(World&)> hook;              // gọi mỗi bước, trước step()
  std::function<bool(fc::CameraPacket&)> camFilter;  // false = làm rơi gói
  bool trace = false;
  uint32_t lastDriveCmd = 0, lastPumpOff = 0; bool prevPump = false;
  fc::State prevState = fc::ST_MANUAL;
  std::vector<fc::State> stateLog; std::vector<fc::Reason> reasonLog; std::vector<uint32_t> stateTime;

  World(const Params& prm, const fc::Config& cfg) : p(prm), core(cfg), rng(7) {
    fireHealth = p.fireHealthMs;
    nextCam = now; nextSonar = now; nextSmoke = now;
  }

  double dist() const { return hypot(p.fireX - x, p.fireY - y); }
  // Hướng tới lửa so với thân, dương = phải.
  double bearing() const { return wrapDeg(deg(th - atan2(p.fireY - y, p.fireX - x))); }
  double speed() const { return fabs((vL + vR) / 2); }

  void run(uint32_t ms) { const uint32_t end = now + ms; while ((int32_t)(end - now) > 0) tick(); }
  bool runUntil(std::function<bool(World&)> cond, uint32_t maxMs) {
    const uint32_t end = now + maxMs;
    while ((int32_t)(end - now) > 0) { tick(); if (cond(*this)) return true; }
    return false;
  }

  void tick() {
    const uint32_t dt = 20;
    sense();
    if (hook) hook(*this);
    out = core.step(now);
    judgeStep();
    physics(dt / 1000.0);
    if (out.state != prevState) {
      stateLog.push_back(out.state); reasonLog.push_back(out.reason); stateTime.push_back(now);
      if (trace) printf("    t=%6u %-8s <- %-14s d=%.0f brg=%.1f pan=%.1f\n", now, fc::stateName(out.state),
                        fc::reasonName(out.reason), dist(), bearing(), out.panDeg);
      prevState = out.state;
    }
    now += dt;
  }

  bool visited(fc::State s) const { for (auto v : stateLog) if (v == s) return true; return false; }
  bool sawReason(fc::Reason r) const { for (auto v : reasonLog) if (v == r) return true; return false; }

 private:
  std::mt19937 rng;
  std::deque<std::pair<uint32_t, fc::CameraPacket>> inflight;
  uint32_t nextCam, nextSonar, nextSmoke, seq = 0, session = 0xA11CE;
  bool wasHit = false; uint32_t pushMs = 0;
  fc::SonarSample pendingRange{};
  uint32_t rangeTrigger = 0, rangeDue = 0;
  bool rangePending = false;

  // Các phiên bản cùng nhận một dạng sóng. Lõi cũ chỉ đọc được cờ khoảng cách hợp lệ.
  template<class T> static auto markNoTarget(T& s, int) -> decltype(s.noTargetPulse = true, void()) { s.noTargetPulse = true; }
  template<class T> static void markNoTarget(T&, long) {}

  double noise(double a) { std::uniform_real_distribution<double> d(-a, a); return d(rng); }
  double wheelTarget(int pwm, double scale) const {
    const int a = pwm < 0 ? -pwm : pwm;
    if (a < p.deadband) return 0;
    const double v = (a - p.deadband) / double(255 - p.deadband) * p.maxSpeed * scale;
    return pwm < 0 ? -v : v;
  }
  bool occluded() const {
    return out.pump || (int32_t)(now - lastPumpOff) < (int32_t)p.occludeAfterMs;
  }

  // Vật chắn có nằm trên đường thẳng xe -> lửa không (cảm biến lửa hồng ngoại không nhìn xuyên vật).
  bool flameBlocked() const {
    const double dx = p.fireX - x, dy = p.fireY - y, L2 = dx * dx + dy * dy;
    for (auto& o : p.obstacles) {
      double t = L2 > 0 ? ((o.x - x) * dx + (o.y - y) * dy) / L2 : 0;
      t = t < 0 ? 0 : (t > 1 ? 1 : t);
      if (hypot(x + t * dx - o.x, y + t * dy - o.y) < o.r) return true;
    }
    return false;
  }

  void sense() {
    const double d = dist(), b = bearing();
    // Ba cảm biến lửa trên thân (bị vật chắn che; camera đặt cao hơn trên cụm pan/tilt nên vẫn có thể thấy)
    fc::FlameSample f; f.valid = true;
    const double ang[3] = {-35, 0, 35};
    const bool blocked = flameBlocked();
    for (int i = 0; i < 3; ++i) {
      const double diff = b - ang[i];
      const double g = exp(-(diff * diff) / (2 * 30.0 * 30.0));
      const double s = (fireAlive && !blocked) ? p.flameK * g * pow(p.flameRef / (d < 5 ? 5 : d), 2) : 0;
      double adc = 4095 - s + noise(p.flameNoise);
      f.adc[i] = (uint16_t)(adc < 0 ? 0 : adc > 4095 ? 4095 : adc);
    }
    core.onFlame(f, now);
    // MQ-2
    if (p.smokeEnabled && (int32_t)(now - nextSmoke) >= 0) {
      nextSmoke += 100;
      fc::SmokeSample s; s.baseline = 300; s.raw = (int16_t)(300 + smoke + noise(10));
      s.ready = (int32_t)(now - p.smokeReadyAt) >= 0; s.valid = true;
      core.onSmoke(s, now);
    }
    // Siêu âm
    if (rangePending && fc::atOrAfter(now, rangeDue)) {
      core.onSonar(pendingRange, rangeTrigger);
      rangePending = false;
    }
    if (!rangePending && (int32_t)(now - nextSonar) >= 0) {
      nextSonar += p.sonarPeriod;
      fc::SonarSample s; s.valid = false; s.cm = 0;
      uint32_t sampleDelayMs = 45;  // hết thời gian chờ mà không có cạnh ECHO
      if (!p.sonarBroken) {
        double best = 1e9;
        if (fabs(b) <= p.sonarCone) best = d;   // vật lửa (lon/khay) phản xạ được
        for (auto& o : p.obstacles) {
          const double od = hypot(o.x - x, o.y - y);
          const double ob = wrapDeg(deg(th - atan2(o.y - y, o.x - x)));
          const double half = deg(atan2(o.r, od > 1 ? od : 1));
          if (fabs(ob) <= p.sonarCone + half && od - o.r < best) best = od - o.r;
        }
        if (best <= 400) {
          s.valid = true; s.cm = (float)(best + noise(0.5));
          sampleDelayMs = 1 + (uint32_t)ceil(s.cm * .058);
        } else if (p.sonarSignalsNoTarget) {
          markNoTarget(s, 0); sampleDelayMs = 39;
        }
      }
      if (p.sonarPulseTiming) {
        pendingRange = s; rangePending = true; rangeTrigger = now; rangeDue = now + sampleDelayMs;
      } else core.onSonar(s, now);
    }
    // Camera: chụp -> xử lý trên laptop -> truyền -> tới ESP32
    if (p.camEnabled && (int32_t)(now - nextCam) >= 0) {
      nextCam += p.camPeriod;
      fc::CameraPacket c; c.session = session; c.seq = ++seq; c.frameAgeMs = p.camProc;
      const double cb = b - out.panDeg;
      const double elev = -deg(atan2(p.camHeight, d));
      const double pitch = core.cfg.cameraFollowsTilt ? out.tiltDeg : p.fixedCameraPitchDeg;
      const bool verticalVisible = core.cfg.cameraFollowsTilt || fabs(elev - pitch) < p.vfov / 2;
      const bool vis = fireAlive && verticalVisible && fabs(cb) < p.hfov / 2 && d < p.camRange && !(p.vatCheCamera && blocked);
      c.imageOk = true; c.fire = vis; c.xErr = (float)(cb / (p.hfov / 2));
      double ye = (elev - pitch) / (p.vfov / 2); if (ye > 1) ye = 1; if (ye < -1) ye = -1;
      c.yErr = (float)ye;
      if (!vis) { c.xErr = 0; c.yErr = 0; }
      if (occluded()) {
        if (p.occludeReportsNegative) { c.fire = false; c.xErr = c.yErr = 0; }
        else { c.imageOk = false; c.fire = false; }
      }
      if (!camFilter || camFilter(c)) inflight.push_back({now + p.camProc + p.camTransit, c});
    }
    while (!inflight.empty() && (int32_t)(now - inflight.front().first) >= 0) {
      core.onCamera(inflight.front().second, now); inflight.pop_front();
    }
  }

  void judgeStep() {
    const bool autoMode = core.mode() == fc::MODE_AUTO;
    if (out.left || out.right) lastDriveCmd = now;
    if (out.pump && autoMode && (out.left || out.right)) ++judge.vDriveWhilePump;
    if (out.pump && out.state == fc::ST_ESTOP) ++judge.vEstop;
    if (out.pump && !prevPump) {
      ++judge.pumpStarts; judge.starts.push_back(now);
      if (judge.pumpStarts == 1) judge.firstPumpOn = now;
      if (autoMode) {
        if (out.votes < 2 || out.camVeto) ++judge.vVotes;
        if (!out.sonarValid || out.sonarCm > core.cfg.sprayMaxCm) ++judge.vRange;
        if (now - lastDriveCmd < core.cfg.settleMs) ++judge.vSettle;
        if (fabs(bearing() - out.panDeg) > 15) ++judge.misses;
        if (speed() > judge.maxSpeedAtStart) judge.maxSpeedAtStart = speed();
      }
    }
    if (!out.pump && prevPump) {
      lastPumpOff = now; judge.ends.push_back(now);
      if (judge.firstPumpOff == 0) judge.firstPumpOff = now;
    }
    if (out.pump) judge.pumpMs += 20;
    prevPump = out.pump;
  }

  void physics(double dt) {
    const double tL = wheelTarget(out.left, p.leftScale), tR = wheelTarget(out.right, p.rightScale);
    vL += (tL - vL) * dt / p.tau; vR += (tR - vR) * dt / p.tau;
    const double v = (vL + vR) / 2, w = (vR - vL) / p.track * p.turnEff;
    const double nx = x + v * cos(th) * dt, ny = y + v * sin(th) * dt;
    bool hit = hypot(p.fireX - nx, p.fireY - ny) < 8;
    for (auto& o : p.obstacles) if (hypot(o.x - nx, o.y - ny) < o.r + 8) hit = true;
    if (hit) {
      if (!wasHit) ++judge.collisions;
      vL = vR = 0;
      if (out.left || out.right) { pushMs += 20; if (pushMs > judge.maxPushMs) judge.maxPushMs = pushMs; }
      else pushMs = 0;
    } else { x = nx; y = ny; pushMs = 0; }
    wasHit = hit;
    th += w * dt;
    // Lửa và khói
    const double d = dist();
    if (out.pump && fireAlive && d <= 50 && fabs(bearing() - out.panDeg) <= 12) {
      fireHealth -= dt * 1000; if (fireHealth <= 0) fireAlive = false;
    }
    if (fireAlive && d < 250) smoke += (p.smokeMax * (flameBlocked() ? p.khoiQuaVat : 1.0) - smoke) * dt / 3.0;
    else smoke -= smoke * dt / p.smokeDecayS;
  }
};

}  // namespace sim
