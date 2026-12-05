// Desktop test of the actual ESP32 output mapping and HIL protocol, without GPIO.
#include <cstdio>
#include <initializer_list>
#include <Arduino.h>
inline double ledcSetup(int, unsigned, int) { return 50; }
inline void ledcAttachPin(int, int) {}
inline void ledcWrite(int, uint32_t) {}
inline void ledcDetachPin(int) {}
#include "../robot_config.h"
#include "../hil_node.h"
#include "../actuators.h"

static int failures = 0;
#define CHECK(expr) do { if (!(expr)) { std::printf("FAIL line %d: %s\n", __LINE__, #expr); ++failures; } } while (0)

static void measuredWheelMapping() {
  act::Actuators hw;
  fc::Output manual;
  manual.state = fc::ST_MANUAL;
  char reply[80], line[32];
  const auto command = [&](const char* text) {
    std::snprintf(line, sizeof line, "%s", text);
    hw.command(line, 0, manual, reply, sizeof reply);
  };
  command("H MASK 1");
  command("H MAP 0 1 1");
  CHECK(strstr(reply, "HMAP 1*") != nullptr);
  command("H PWMMAX 200");
  command("H ON");
  manual.left = 255; manual.right = 255;
  hw.apply(manual, 20, true, 20, false);
  CHECK(hw.outA == -200 && hw.outB == -200);
  manual.left = 100; manual.right = -100;
  hw.apply(manual, 40, true, 20, false);
  CHECK(hw.outA == -100 && hw.outB == 100);
  manual.left = -120; manual.right = -120;
  hw.apply(manual, 50, true, 20, false);
  CHECK(hw.outA == 120 && hw.outB == 120);
  manual.left = 0; manual.right = 0;
  hw.apply(manual, 60, true, 20, false);
  CHECK(hw.outA == 0 && hw.outB == 0 && !hw.pumpOut);
}

enum class SprayEnd { Continuous, Extinguished, Flicker, TargetMoved, EchoLost, EchoGap,
                      TooNear, LinkLost, Dry, CameraLost, OldCamera, Estop, Manual };

static void wetAuto(SprayEnd end) {
  auto cfg = fc::robotConfigV526(); cfg.camTransitMaxMs = 0;
  fc::HilNode n(cfg); act::Actuators hw; char reply[80];
  n.core.configureServos(0, 0, -14, -6, -10, 0);
  n.mountCommand("H MOUNT -10 1 20", true, reply, sizeof reply);
  n.waterCommand(end == SprayEnd::Dry ? "H WATER 0" : "H WATER 1", true, hw.dryMaxMs, reply, sizeof reply);
  hw.hwOn = true; hw.outputMask = 23;
  n.core.requestMode(fc::MODE_AUTO, 0);
  uint32_t start = 0, frames = 0;
  bool enteredAim = false;
  for (uint32_t t = 0; t <= 68000; t += 20) {
    const uint32_t elapsed = start ? t - start : 0;
    const bool trigger = start && elapsed >= 40000;
    const bool link = end != SprayEnd::LinkLost || !trigger;
    const bool miss = trigger && (end == SprayEnd::Extinguished || end == SprayEnd::Flicker && elapsed % 7000 < 1000);
    const bool present = !miss;
    const float x = end == SprayEnd::TargetMoved && trigger ? .5f : 0.f;
    n.core.cfg.permitAutoPump = link && end != SprayEnd::Dry;
    n.core.onFlame({{4095, (uint16_t)(start ? 4095 : 400), 4095}, true}, t);
    n.core.onSmoke({100, 100, true, true}, t);
    const bool echoGap = end == SprayEnd::EchoGap && elapsed >= 41000 && elapsed < 41700;
    n.core.onSonar({end == SprayEnd::TooNear && trigger ? 14.f : 20.f,
                    !(end == SprayEnd::EchoLost && trigger) && !echoGap}, t);
    if (t % 100 == 0 && !(end == SprayEnd::CameraLost && trigger)) {
      const uint32_t age = end == SprayEnd::OldCamera && trigger ? elapsed - 39900 : 0;
      n.core.onCamera({1, ++frames, true, present, x, 0, age}, t);
    }
    if (trigger && end == SprayEnd::Estop) n.core.estop(t);
    if (trigger && end == SprayEnd::Manual) n.core.requestMode(fc::MODE_MANUAL, t);
    const auto& o = n.core.step(t);
    hw.apply(o, t, link, 20, n.core.cfg.fixedCameraPitchCalibrated);
    if (end == SprayEnd::Dry) {
      CHECK(!hw.pumpOut && o.budgetLeftMs == cfg.budgetMs);
      enteredAim |= o.state == fc::ST_AIM && (o.block & fc::B_AUTO_PUMP_OFF);
      continue;
    }
    if (hw.pumpOut) {
      if (!start) { start = t; CHECK(o.aimFrames >= cfg.aimStableFrames); }
      CHECK(!hw.outA && !hw.outB);
      CHECK(o.budgetLeftMs == UINT32_MAX);
      if (elapsed >= 65000) {
        CHECK(end == SprayEnd::Continuous || end == SprayEnd::Flicker || end == SprayEnd::EchoGap);
        std::printf("Continuous wet spray 65 s: pump output never dropped\n");
        return;
      }
    } else if (start) {
      if (end == SprayEnd::Estop) CHECK(o.state == fc::ST_ESTOP && elapsed == 40000);
      else if (end == SprayEnd::Manual) CHECK(o.state == fc::ST_MANUAL && elapsed == 40000);
      else CHECK(o.state == fc::ST_REST);
      if (end == SprayEnd::Extinguished)
        CHECK(elapsed >= 43000 && elapsed < 43200 && o.reason == fc::R_FIRE_EXTINGUISHED);
      else if (end == SprayEnd::TargetMoved)
        CHECK(elapsed >= 41500 && elapsed < 41700 && o.reason == fc::R_MISALIGNED);
      else if (end == SprayEnd::EchoLost)
        CHECK(elapsed >= 40960 && elapsed <= 41020 && o.reason == fc::R_SONAR_INVALID);
      else if (end == SprayEnd::CameraLost || end == SprayEnd::OldCamera)
        CHECK(elapsed >= 44800 && elapsed <= 45020 && o.reason == fc::R_SPRAY_CAMERA_LOST);
      else if (end == SprayEnd::TooNear) CHECK(elapsed == 40000 && o.reason == fc::R_OUT_OF_RANGE);
      else if (end == SprayEnd::LinkLost) CHECK(elapsed == 40000 && !hw.hwOn);
      else CHECK(end == SprayEnd::Estop || end == SprayEnd::Manual);
      return;
    }
  }
  CHECK(end == SprayEnd::Dry && enteredAim);
}

static void resumesApproachOnFreshEvidence() {
  auto cfg = fc::robotConfigV526(); cfg.camTransitMaxMs = 0;
  fc::Core core(cfg);
  core.configureServos(0, 0, -14, -6, -10, 0);
  core.requestMode(fc::MODE_AUTO, 0);
  uint32_t firstMove = 0, seq = 0;
  bool stopped = false, resumed = false, stoppedForEcho = false;
  for (uint32_t t = 0; t < 2500; t += 20) {
    const uint32_t elapsed = firstMove ? t - firstMove : 0;
    const bool dropped = elapsed >= 100 && elapsed < 460;
    const bool echoLost = elapsed >= 560 && elapsed < 780;
    const bool reached = elapsed >= 900;
    core.onFlame({{4095, 400, 4095}, true}, t);
    core.onSonar({reached ? 20.f : 85.f, !echoLost}, t);
    core.onCamera({1, ++seq, true, !dropped, 0, 0, 0}, t);
    const auto& o = core.step(t);
    if (o.left > 0 && o.right > 0 && !firstMove) firstMove = t;
    if (dropped) {
      CHECK(!o.left && !o.right && o.state == fc::ST_APPROACH && o.reason == fc::R_RECHECK_EVIDENCE);
      stopped = true;
    } else if (echoLost) {
      CHECK(!o.left && !o.right);
      stoppedForEcho = true;
    } else if (stopped && o.left > 0 && o.right > 0) resumed = true;
    if (reached && o.state == fc::ST_AIM) {
      CHECK(firstMove && stopped && resumed && stoppedForEcho && !o.left && !o.right && !o.pump);
      return;
    }
  }
  CHECK(false);
}

static void wetAutoApproachesBeforePumping() {
  auto cfg = fc::robotConfigV526(); cfg.camTransitMaxMs = 0;
  fc::HilNode node(cfg); act::Actuators hw; char reply[100];
  node.core.configureServos(0, 0, -14, -6, -10, 0);
  node.mountCommand("H MOUNT -10 1 20", true, reply, sizeof reply);
  node.waterCommand("H WATER 1", true, hw.dryMaxMs, reply, sizeof reply);
  hw.hwOn = true; hw.outputMask = 23;
  node.core.requestMode(fc::MODE_AUTO, 0);
  bool advanced = false, pumped = false;
  uint32_t lastDrive = 0, seq = 0;
  for (uint32_t now = 0; now <= 12000; now += 20) {
    const float cm = now < 1000 ? 90.f : fc::clampf(90.f - (now-1000) * .01f, 20.f, 90.f);
    node.core.onSonar({cm, true}, now);
    node.core.onFlame({{4095, 400, 4095}, true}, now);
    node.core.onSmoke({100, 100, true, true}, now);
    if (now % 100 == 0) node.core.onCamera({1, ++seq, true, true, 0, 0, 0}, now);
    const auto& o = node.core.step(now);
    hw.apply(o, now, true, 20, node.core.cfg.fixedCameraPitchCalibrated);
    if (o.left || o.right) {
      advanced = true; lastDrive = now;
      CHECK(o.left > 0 && o.right > 0 && !hw.pumpOut);
    }
    if (cm > 25.f) CHECK(!o.pump && !hw.pumpOut);
    if (hw.pumpOut) {
      CHECK(advanced && now - lastDrive >= cfg.settleMs);
      CHECK(cm >= 15.f && cm <= 25.f && !hw.outA && !hw.outB);
      pumped = true;
    }
  }
  CHECK(advanced && pumped);
  std::printf("AUTO sees fire at 90 cm, advances with pump OFF, settles in measured range, then pumps\n");
}

// V5.27 (xe thật 05/12/2026): vòi cố định, chưa có mốc, nhóm tải đầy đủ 23. Bơm thật phải bật ở 40..50 cm,
// hai servo không nhận xung nào suốt AUTO (servo 360° sẽ quay mãi nếu nhận xung).
static void fixedNozzlePumpsWithoutMountAndServosStayStill() {
  auto cfg = fc::robotConfigV527(); cfg.camTransitMaxMs = 0;
  fc::HilNode node(cfg); act::Actuators hw; char reply[100];
  node.core.configureServos(0, 0, -14, -6, -10, 0);
  node.waterCommand("H WATER 1", true, hw.dryMaxMs, reply, sizeof reply);
  hw.hwOn = true; hw.outputMask = 23;
  node.core.requestMode(fc::MODE_AUTO, 0);
  bool pumped = false, servoPulse = false; float pumpCm = -1;
  uint32_t seq = 0;
  float cm = 90.f;
  for (uint32_t now = 0; now <= 20000 && !pumped; now += 20) {
    node.core.onSonar({cm, true}, now);
    node.core.onFlame({{4095, (uint16_t)(cm <= 60.f ? 2900 : 4095), 4095}, true}, now);
    node.core.onSmoke({300, 100, true, true}, now);
    if (now % 100 == 0) node.core.onCamera({1, ++seq, true, true, 0, -0.5f, 0}, now);
    const auto& o = node.core.step(now);
    hw.apply(o, now, true, 20, node.core.cfg.fixedCameraPitchCalibrated, node.core.cfg.fixedNozzle);
    if (o.left > 0 && o.right > 0) cm -= 0.1f;
    servoPulse |= hw.panUs != 0 || hw.tiltUs != 0;
    if (cm > 50.f) CHECK(!hw.pumpOut);
    if (hw.pumpOut) { pumped = true; pumpCm = cm; }
  }
  CHECK(pumped && pumpCm >= 40.f && pumpCm <= 50.f);
  CHECK(!servoPulse);
  std::printf("V5.27 fixed nozzle: pump pin ON at %.1f cm without a mount, no servo pulse in AUTO\n", pumpCm);
}

int main() {
  measuredWheelMapping();
  resumesApproachOnFreshEvidence();
  wetAutoApproachesBeforePumping();
  fixedNozzlePumpsWithoutMountAndServosStayStill();
  fc::HilNode node(fc::robotConfigV526());
  act::Actuators hw;
  char reply[220];
  auto mount = [&](const char* line, bool off = true) {
    node.mountCommand(line, off, reply, sizeof reply);
    return strstr(reply, "HMOUNT 1*") != nullptr;
  };
  auto water = [&](const char* line, bool off = true) {
    node.waterCommand(line, off, hw.dryMaxMs, reply, sizeof reply);
    return strstr(reply, "HWATER 1*") != nullptr;
  };
  node.core.configureServos(0, 0, -14, -6, -10, 0);
  CHECK(mount("H MOUNT OFF"));
  CHECK(mount("H MOUNT -10 1 20"));
  CHECK(!mount("H MOUNT -10 -1 20", false));
  CHECK(node.core.cfg.fixedCameraPitchCalibrated && node.core.cfg.fixedCameraPitchSign == 1);
  for (const char* bad : {"H MOUNT nan 1 20", "H MOUNT -15 1 20", "H MOUNT -10 0 20",
       "H MOUNT -10 1 30", "H MOUNT -10 1 20 extra"}) {
    CHECK(!mount(bad)); CHECK(!node.core.cfg.fixedCameraPitchCalibrated);
  }
  CHECK(mount("H MOUNT -10 1 20"));
  CHECK(!water("H WATER 1", false)); CHECK(!water("H WATER 9"));
  CHECK(water("H WATER 1")); CHECK(hw.dryMaxMs == 0 && node.core.cfg.continuousWetPump);
  hw.hwOn = true; hw.outputMask = 23; hw.tiltHold = true;
  uint32_t seq = 0;
  auto button = [&](uint32_t now, bool pressed) {
    node.core.onManual({++seq, 0, 0, 0, 0, pressed}, now);
    const auto& o = node.core.step(now);
    hw.apply(o, now, true, 20, node.core.cfg.fixedCameraPitchCalibrated);
    CHECK(!hw.outA && !hw.outB);
    return hw.pumpOut;
  };
  CHECK(!button(0, false));
  for (uint32_t t=20; t<=65000; t+=20) CHECK(button(t, true));
  CHECK(node.core.output().budgetLeftMs == UINT32_MAX && node.core.budgetUsedMs() == 0);
  CHECK(!button(65020, false)); CHECK(button(65040, true)); CHECK(!button(65060, false));
  CHECK(button(65080, true));
  node.core.estop(65100); hw.apply(node.core.step(65100), 65100, true, 20, true);
  CHECK(!hw.pumpOut && !hw.outA && !hw.outB);
  node.core.clearEstop(65120); node.core.step(65120); hw.hwOn = false;
  CHECK(water("H WATER 0")); CHECK(hw.dryMaxMs == 300 && !node.waterMode);
  hw.hwOn = true;
  CHECK(!button(65140, false));
  for (uint32_t t=65160; t<=65540; t+=20) CHECK(button(t, true) == (t < 65460));
  // Test real actuator gating independently of the computed preview angles.
  fc::Output preview; preview.state = fc::ST_AIM; preview.tiltDeg = -12; preview.pump = true;
  hw.apply(preview, 65560, true, 20, false); CHECK(!hw.tiltUs && !hw.pumpOut);
  preview.pump = false;
  hw.apply(preview, 65580, true, 20, true); CHECK(hw.tiltUs > 0);
  preview.pump = true;
  hw.apply(preview, 65600, true, 20, true); CHECK(hw.pumpOut);
  hw.apply(preview, 65620, false, 20, true); CHECK(!hw.hwOn && !hw.pumpOut && !hw.tiltUs);
  node.core.requestMode(fc::MODE_AUTO, 65640); node.core.step(65640);
  CHECK(!mount("H MOUNT -10 1 20")); CHECK(!water("H WATER 1"));
  for (auto end : {SprayEnd::Continuous, SprayEnd::Extinguished, SprayEnd::Flicker, SprayEnd::TargetMoved,
                   SprayEnd::EchoLost, SprayEnd::EchoGap, SprayEnd::TooNear, SprayEnd::LinkLost, SprayEnd::Dry,
                   SprayEnd::CameraLost, SprayEnd::OldCamera, SprayEnd::Estop, SprayEnd::Manual}) wetAuto(end);
  std::printf("Mount, wet/dry manual pump, watchdog and output interlocks: %d failure(s)\n", failures);
  return failures != 0;
}
