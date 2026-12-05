// The Dec 3 recording shows 37 cm, a centred detection and a centre IR reading of 2827.
// The trajectory and sensor response below are synthetic; only the displayed readings are observations.
#include "../robot_config.h"
#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>

using namespace fc;
static int failures = 0;
static void check(bool ok, const char* label) {
  std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", label);
  if (!ok) ++failures;
}

static Config settings(bool calibrated) {
  Config c = robotConfigV526();
  c.fireNearAdc = 2500;
  c.fixedCameraPitchCalibrated = calibrated;
  c.fixedCameraRangeCm = calibrated ? 20.f : 0.f;
  c.continuousWetPump = true;
  c.wetSpraySightTimeoutMs = 5000;
  return c;
}

struct Run {
  explicit Run(bool calibrated = true) : core(settings(calibrated)) {
    core.configureServos(0, 0, -14, -6, -10, 0);
    core.requestMode(MODE_AUTO, 0);
  }
  Core core;
  uint32_t now = 0, seq = 0, session = 1, ping = 0, cameraAge = 80;
  float cm = 37.f, echo = 37.f, rate = 12.f, x = .10f, firstPump = -1.f;
  bool weakOnly = false, centreQuiet = false, cameraFire = true, newFrame = true;
  bool echoValid = true, newEcho = true, jitter = true, denseSmoke = false;
  bool moved = false, unsafe = false, missingMount = false, parked = false, wasStep = false;
  unsigned steps = 0, forwardMs = 0;
  const Output& tick() {
    if (newEcho && now % 60 == 0) {
      ping = now;
      echo = cm + ((jitter && cm > 28) ? ((int)(now / 60 % 3) - 1) * .7f : 0);
    }
    core.onSonar({echo, echoValid}, ping);
    const uint16_t weak[] = {2827, 3375, 3278};
    const uint16_t mid = centreQuiet ? 4095 : (cm <= 26.5f && !weakOnly) ? 1800 : weak[now / 100 % 3];
    core.onFlame({{2655, mid, 3480}, true}, now);
    core.onSmoke({(int16_t)(denseSmoke ? 2500 : 99), 98, true, true}, now);
    if (newFrame && now % 100 == 0)
      core.onCamera({session, ++seq, true, cameraFire, x, 0, cameraAge}, now);
    const auto& o = core.step(now);
    const bool forward = o.left > 0 && o.right > 0;
    const bool step = forward && !std::strcmp(reasonName(o.reason), "CHECK_TARGET");
    if (step && !wasStep) ++steps;
    wasStep = step;
    unsafe |= step && (!echoValid || echo <= 25 || o.left != o.right || o.pump);
    unsafe |= o.pump && (echo > 25 || echo < 15 || o.left || o.right);
    if (forward) {
      moved = true; forwardMs += 20;
      cm -= rate * .02f * fminf(o.left, o.right) / 130.f;
    }
    if (o.pump && firstPump < 0) firstPump = echo;
    missingMount |= (o.block & B_CAMERA_MOUNT) != 0;
    parked |= o.reason == R_NEED_OPERATOR;
    now += 20;
    return o;
  }
  void until(unsigned ms) { while (now < ms && firstPump < 0) tick(); }
  void firstStep() { while (now < 5000 && !wasStep) tick(); }
};

int main() {
  for (bool calibrated : {true, false}) {
    Run r(calibrated); r.until(30000);
    std::printf("  37 cm, mount=%d: %u bursts, %u ms forward, end %.1f cm, pump at %.1f cm, %s/%s\n",
        calibrated, r.steps, r.forwardMs, r.cm, r.firstPump,
        stateName(r.core.output().state), reasonName(r.core.output().reason));
    check(r.steps > 0 && r.moved && !r.unsafe && (calibrated
        ? r.firstPump >= 15 && r.firstPump <= 25
        : r.cm <= 25 && r.missingMount && r.firstPump < 0),
        calibrated ? "weak centre IR at 37 cm: approach, then spray only on close confirmation"
                   : "same approach without a nozzle measurement reaches AIM and leaves pump off");
  }
  Run wall; wall.weakOnly = true; wall.until(14000);
  check(wall.steps > 0 && wall.firstPump < 0 && !wall.unsafe && wall.cm >= 24.f &&
        wall.cm <= 26.f && !wall.core.output().left && !wall.core.output().right,
        "unidentified reflector: stop at the 25 cm echo without spraying");
  for (float distance : {27.f, 33.f, 40.f}) {
    Run r; r.cm = r.echo = distance;
    r.centreQuiet = true;
    bool waiting = false;
    for (unsigned i = 0; i < 350 && !waiting; ++i) {
      const auto& o = r.tick();
      waiting = o.state == ST_WAIT_CLEARANCE || o.state == ST_DETOUR;
    }
    r.centreQuiet = false;
    r.until(30000);
    check(waiting && r.steps && !r.unsafe && r.firstPump >= 15 && r.firstPump <= 25,
          "new centre IR and camera evidence recovers a previously blocked approach");
  }
  Run stuck; stuck.rate = 0; stuck.jitter = false; stuck.until(24000);
  check(stuck.steps == 2 && stuck.parked && stuck.firstPump < 0,
        "stationary reflector with no progress: stop after two forward bursts");
  for (int fault = 0; fault < 7; ++fault) {
    Run r;
    if (fault == 0) r.centreQuiet = true;
    if (fault == 1) r.x = .60f;
    if (fault == 2) r.cameraAge = 2000;
    if (fault == 3) r.newEcho = false;
    if (fault == 4) r.denseSmoke = true;
    if (fault == 5) { r.tick(); r.newFrame = false; }
    if (fault == 6) { r.jitter = false; r.cm = r.echo = 25.f; r.weakOnly = true; }
    r.until(6000);
    const char* names[] = {"side IR alone", "off-axis target", "stale camera", "repeated sonar timestamp",
                           "dense smoke", "single camera frame", "weak IR at the 25 cm boundary"};
    check(!r.moved && r.steps == 0 && r.firstPump < 0, names[fault]);
  }
  for (int fault = 0; fault < 7; ++fault) {
    Run r; r.firstStep();
    const bool started = r.wasStep;
    if (fault == 0) r.core.onCamera({1, ++r.seq, true, false, 0, 0, 0}, r.now);
    if (fault == 1) r.echoValid = false;
    if (fault == 2) { r.echo = r.cm = 16; r.weakOnly = true; }
    if (fault == 3) r.core.estop(r.now);
    if (fault == 4) r.core.requestMode(MODE_MANUAL, r.now);
    if (fault == 5) r.centreQuiet = true;
    if (fault == 6) r.core.onCamera({++r.session, ++r.seq, true, true, .10f, 0, 0}, r.now);
    r.newFrame = false;
    const auto& o = r.tick();
    const char* reasons[] = {"negative camera frame", "invalid echo", "new 16 cm echo",
                             "ESTOP", "manual takeover", "centre IR loss", "new camera session"};
    check(started && !o.left && !o.right && !o.pump, reasons[fault]);
    if (fault == 0 || fault == 1) {
      r.echoValid = r.newFrame = true;
      r.until(20000);
      check(r.firstPump >= 15 && r.firstPump <= 25 && !r.unsafe, "fresh observations resume a stopped approach");
    }
  }
  Run fading; fading.firstStep(); fading.cameraFire = false; fading.until(4000);
  const uint32_t afterLoss = fading.forwardMs;
  fading.until(5000);
  check(afterLoss > 0 && fading.forwardMs == afterLoss && fading.firstPump < 0,
        "sustained visual dropout holds the wheels");
  fading.cameraFire = true; fading.until(24000);
  check(fading.firstPump >= 15 && fading.firstPump <= 25 && !fading.unsafe,
        "centred detections return after a multi-second gap");
  return failures ? 1 : 0;
}
