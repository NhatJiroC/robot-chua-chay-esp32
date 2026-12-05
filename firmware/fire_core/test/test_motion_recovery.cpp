#ifndef FC_TEST_CONFIG
#define FC_TEST_CONFIG "../robot_config.h"
#endif
#include FC_TEST_CONFIG
#include <cstdio>

static int failures = 0;
static void check(bool ok, const char* label) {
  std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", label);
  failures += !ok;
}

static void cameraGap(unsigned fault) {
  auto cfg = fc::robotConfigV526(); cfg.camTransitMaxMs = 0;
  fc::Core core(cfg);
  core.configureServos(0, 0, -14, -6, -10, 0);
  core.requestMode(fc::MODE_AUTO, 0);
  uint32_t firstMove = 0, seq = 0, ping = 0;
  bool held = true, resumed = false, unsafe = false, smooth = false;
  bool reportedGap = false;
  for (uint32_t now = 0; now < 6000; now += 20) {
    const uint32_t elapsed = firstMove ? now - firstMove : 0;
    const bool gap = firstMove && elapsed >= 300 && elapsed < 2300;
    const bool returning = firstMove && elapsed >= 2300;
    if (now % 60 == 0) ping = now;
    core.onSonar({85.f, !(fault == 2 && returning)}, ping);
    core.onFlame({{4095, (uint16_t)(gap ? 4095 : 400), 4095}, true}, now);
    if (now % 100 == 0) {
      core.onCamera({1, ++seq, true, !gap, 0, 0, (uint32_t)(fault == 1 && returning ? 4000 : 0)}, now);
      reportedGap = gap;
    }
    if (firstMove && elapsed == 1300) {
      if (fault == 3) core.estop(now);
      if (fault == 4) core.requestMode(fc::MODE_MANUAL, now);
    }
    const auto& o = core.step(now);
    const bool moving = o.left || o.right;
    if (!firstMove && moving) {
      firstMove = now;
      smooth = o.left <= 25 && o.right <= 25;
    }
    if (gap && reportedGap && !(fault >= 3 && elapsed >= 1300))
      held &= o.state == fc::ST_APPROACH && !moving && !o.pump;
    if (returning && moving) resumed = true;
    if ((gap && reportedGap || fault != 0 && returning) && moving) unsafe = true;
    unsafe |= o.pump;
    if (fault == 3 && elapsed >= 1300) unsafe |= o.state != fc::ST_ESTOP;
    if (fault == 4 && elapsed >= 1300) unsafe |= o.state != fc::ST_MANUAL;
  }
  const char* labels[] = {"2 s blurred view holds approach, then fresh view resumes it",
      "old captures cannot resume approach", "camera recovery without range keeps wheels stopped",
      "ESTOP cancels a pending view recovery", "manual takeover cancels a pending view recovery"};
  check(firstMove && held && !unsafe && resumed == (fault == 0), labels[fault]);
  if (!fault) check(smooth, "forward PWM starts with a ramp");
}

static void nearTarget(unsigned fault) {
  auto cfg = fc::robotConfigV526(); cfg.camTransitMaxMs = 0;
  fc::Core core(cfg);
  core.configureServos(0, 0, -14, -6, -10, 0);
  core.requestMode(fc::MODE_AUTO, 0);
  uint32_t seq = 0, ping = 0;
  float distance = fault == 2 ? 12.f : fault >= 3 ? 80.f : 37.f;
  bool waiting = false, observingWall = false, advanced = false, reached = false, unsafe = false;
  for (uint32_t now = 0; now < 18000; now += 20) {
    if (now % 60 == 0 && fault != 5) ping = now;
    const bool beginNear = fault < 3 || fault == 3 && waiting || fault >= 4 && observingWall;
    const bool fireIr = beginNear && fault != 1 && fault != 2;
    const float x = beginNear ? .15f * fc::clampf((distance - 20.f) / 17.f, 0.f, 1.f) : .75f;
    core.onFlame({{4095, (uint16_t)(fireIr ? 400 : 4095), 4095}, true}, now);
    core.onSonar({distance, true}, ping);
    if (now % 100 == 0) core.onCamera({1, ++seq, true, true, x, 0,
        (uint32_t)(fault == 6 && observingWall ? 4000 : 0)}, now);
    const auto& o = core.step(now);
    if (!waiting && (o.left || o.right) && fault >= 3) distance = 37.f;
    waiting |= o.state == fc::ST_WAIT_CLEARANCE;
    observingWall |= o.state == fc::ST_WATCH_CLEARANCE;
    if (beginNear && o.left > 0 && o.right > 0) {
      advanced = true;
      unsafe |= distance < 18.f;
      distance = fc::clampf(distance - .08f, 20.f, 37.f);
    }
    if (beginNear && (o.left < 0 || o.right < 0))
      unsafe |= !fireIr || o.state != fc::ST_BACKOFF || o.left >= 0 || o.left != o.right;
    unsafe |= o.pump;
    if (o.state == fc::ST_AIM && distance >= cfg.sprayMinCm && distance <= cfg.sprayMaxCm) { reached = true; break; }
  }
  const bool allowed = fault == 0 || fault == 3 || fault == 4;
  const char* labels[] = {"37 cm target uses measured forward clearance to approach and aim",
      "camera alone at 37 cm cannot open forward travel", "12 cm obstacle without center IR keeps wheels stopped",
      "WAIT_CLEARANCE can resume toward a confirmed near target",
      "WATCH_CLEARANCE can resume toward a confirmed near target",
      "replayed echo cannot release a near stop", "old view cannot release a near stop"};
  check(!unsafe && advanced == allowed && (!allowed || reached) &&
      (fault != 3 || waiting) && (fault != 4 || observingWall), labels[fault]);
}

int main() {
  for (unsigned fault = 0; fault < 5; ++fault) cameraGap(fault);
  for (unsigned fault = 0; fault < 7; ++fault) nearTarget(fault);
  return failures ? 1 : 0;
}
