// Run with zig c++ -std=c++11 -O2 fire_core/test/test_guarded_navigation.cpp -o tmp/test_guarded_navigation.exe
#include "sim2d.h"
#include "../robot_config.h"
#include "../hil_node.h"
#include <cstdio>

using namespace fc;

static int failures = 0;

static void check(bool ok, const char* name) {
  std::printf("[%s] %s\n", ok ? "PASS" : "FAIL", name);
  if (!ok) ++failures;
}

static bool moving(const Output& out) { return out.left || out.right; }
static bool pivoting(const Output& out) { return moving(out) && out.left == -out.right; }

static Config guardedConfig() {
  Config cfg;
  cfg.guardedNavigation = true;
  return cfg;
}

struct SampleFeed {
  Core core;
  uint32_t now = 1000;
  uint32_t seq = 0;
  SonarSample sonar = {100.f, true};
  FlameSample flame = {{4095, 4095, 4095}, true};
  SmokeSample smoke = {100, 100, true, true};

  explicit SampleFeed(const Config& cfg) : core(cfg) {
    core.configureServos(0, 0, -25, 5, -10, now);
    core.requestMode(MODE_AUTO, now);
  }

  void camera(bool fire, float x = 0.65f, uint32_t age = 80) {
    core.onCamera({1, ++seq, true, fire, x, 0, age}, now);
  }

  const Output& tickAt(uint32_t triggerMs) {
    core.onSonar(sonar, triggerMs);
    core.onFlame(flame, now);
    core.onSmoke(smoke, now);
    now += 20;
    return core.step(now - 20);
  }

  const Output& tick() { return tickAt(now); }

  void settle() {
    for (unsigned i = 0; i < 30; ++i) tick();
  }
};

static void testCameraOnly() {
  const Config cfg = guardedConfig();
  SampleFeed s(cfg);
  s.sonar = {cfg.pivotMinCm, true};
  s.settle();
  bool allowed = true;
  bool early = false;
  bool firstPivot = false;
  unsigned bursts = 0, runTicks = 0, maxTicks = 0;
  for (unsigned i = 0; i < 450; ++i) {
    if (i % 5 == 0) s.camera(true);
    const Output& o = s.tick();
    allowed = allowed && (!moving(o) || pivoting(o)) && !o.pump && o.votes == 1;
    early = early || (moving(o) && s.seq < cfg.visualFrames);
    if (moving(o)) {
      if (!runTicks) ++bursts;
      firstPivot = firstPivot || (o.left > 0 && o.right < 0);
      ++runTicks;
      if (runTicks > maxTicks) maxTicks = runTicks;
    } else {
      runTicks = 0;
    }
  }
  check(!early && firstPivot, "camera-only fixed pan waits for distinct frames then pivots toward the target");
  check(allowed && bursts <= cfg.visualMaxPivots && maxTicks * 20 <= cfg.burstMaxMs + 20,
        "camera-only commands only bounded balanced pivots and never pumps");
}

static void testCameraGuard() {
  const Config cfg = guardedConfig();
  const char* labels[] = {"a repeated camera sequence", "stale camera frames", "a wall at 32 cm",
                          "a wall at 38 cm", "invalid sonar", "alternating left and right camera observations"};
  for (unsigned scenario = 0; scenario < sizeof(labels) / sizeof(labels[0]); ++scenario) {
    SampleFeed s(cfg);
    s.settle();
    if (scenario == 2) s.sonar.cm = 32;
    if (scenario == 3) s.sonar.cm = 38;
    if (scenario == 4) s.sonar.valid = false;
    bool held = true;
    for (unsigned i = 0; i < 150; ++i) {
      if (i % 5 == 0) {
        if (scenario == 0) {
          s.core.onCamera({1, 1, true, true, .65f, 0, 80}, s.now);
        } else {
          const float x = (scenario == 5 && (i / 5) % 2) ? -.65f : .65f;
          s.camera(true, x, scenario == 1 ? cfg.camTtlMs + 200 : 80);
        }
      }
      const Output& o = s.tick();
      held = held && !moving(o) && !o.pump;
    }
    check(held, labels[scenario]);
  }

  SampleFeed s(cfg);
  s.settle();
  bool pivotStarted = false;
  for (unsigned i = 0; i < 100; ++i) {
    if (i % 5 == 0) s.camera(true);
    if (pivoting(s.tick())) {
      pivotStarted = true;
      break;
    }
  }
  s.sonar = {38.f, true};
  check(pivotStarted && !moving(s.tick()), "a near echo cuts an active camera-only pivot on the next step");
}

static void testSmokeSearch() {
  Config cfg = guardedConfig();
  cfg.smokeScanAfterMs = 600;
  cfg.smokeScanLookMs = 300;
  for (int missingFrames = 0; missingFrames < 2; ++missingFrames) {
    SampleFeed s(cfg);
    s.smoke.raw = s.smoke.baseline + cfg.smokeDelta + 20;
    unsigned bursts = 0;
    bool inBurst = false, safe = true, sawSearch = false;
    uint32_t tStop = 0, tLastFrame = 0;
    for (unsigned i = 0; i < 250; ++i) {
      if (i % 5 == 0 && (!missingFrames || bursts == 0)) {
        s.camera(false);
        tLastFrame = s.now;
      }
      const uint32_t t = s.now;
      const Output& o = s.tick();
      sawSearch = sawSearch || o.state == ST_SEARCH;
      if (moving(o)) {
        if (!inBurst) {
          ++bursts;
          safe = safe && (!tStop || (t >= tStop + cfg.bodySettleMs &&
                                      tLastFrame >= tStop + cfg.bodySettleMs + 80));
        }
        safe = safe && pivoting(o) && s.sonar.valid && s.sonar.cm >= cfg.pivotMinCm;
      } else if (inBurst) {
        tStop = t;
      }
      inBurst = moving(o);
      safe = safe && !o.pump;
    }
    check(sawSearch && safe && (missingFrames ? bursts == 1 : bursts >= 2),
          missingFrames ? "smoke search stops after a burst if no subsequent image arrives"
                        : "smoke search uses valid front echo and waits for a new image after settling");
  }
}

static void testDetourEchoLoss() {
  const Config cfg = guardedConfig();
  SampleFeed s(cfg);
  s.flame = {{4095, 2000, 4095}, true};
  s.smoke.raw = s.smoke.baseline + cfg.smokeDelta + 20;
  s.sonar = {48.f, true};
  bool turning = false, advancing = false, held = true;
  for (unsigned i = 0; i < 600 && !advancing; ++i) {
    if (i % 5 == 0) s.camera(true, 0);
    const Output& o = s.tick();
    if (o.state == ST_DETOUR && pivoting(o)) {
      turning = true;
      s.sonar.cm = 110;
    }
    advancing = o.state == ST_DETOUR && o.left > 0 && o.right > 0;
  }
  check(turning && advancing, "detour turns from the wall and allows short advance after a measured clear heading");
  s.sonar.valid = false;
  for (unsigned i = 0; i < 60; ++i) {
    if (i % 5 == 0) s.camera(true, 0);
    const Output& o = s.tick();
    held = held && o.left + o.right <= 0 && !o.pump;
  }
  check(advancing && held, "loss of sonar during a detour immediately ends forward drive without blind continuation");
}

static void testInstalledObservation() {
  SampleFeed idle(robotConfigV526());
  idle.core.configureServos(-28, 28, -25, 5, -10, idle.now);
  float minPan = 0, maxPan = 0;
  bool parked = true;
  for (unsigned i = 0; i < 400; ++i) {
    if (i % 5 == 0) idle.camera(false);
    const Output& o = idle.tick();
    minPan = fminf(minPan, o.panDeg); maxPan = fmaxf(maxPan, o.panDeg);
    parked = parked && o.state == ST_IDLE && !moving(o) && !o.pump && fabsf(o.tiltDeg + 10) < .01f;
  }
  check(parked && minPan < -25 && maxPan > 25 && idle.core.output().reason == R_OBSERVE_PAN,
        "idle observation covers the configured pan arc with stationary wheels and nozzle");

  SampleFeed s(robotConfigV526());
  s.settle();
  bool quiet = true;
  for (unsigned i = 0; i < 180; ++i) {
    if (i % 5 == 0) s.camera((i / 5) % 3 != 2);
    const Output& o = s.tick();
    quiet = quiet && !moving(o) && !o.pump && o.votes <= 1 && o.panDeg == 0;
  }
  check(quiet, "fixed pan: series of two hits then a miss never moves the body");
  for (unsigned i = 0; i < 100; ++i) {
    if (i % 5 == 0) s.camera(true, (i / 5) % 2 ? .38f : .95f);
    quiet = quiet && !moving(s.tick());
  }
  check(quiet, "different targets jumping between two places on the same side do not start a turn");
  for (unsigned i = 0; i < 40; ++i) {
    if (i % 5 == 0) s.camera(true, 0);
    const Output& o = s.tick();
    quiet = quiet && !moving(o) && !o.pump;
  }
  check(quiet && s.core.output().reason == R_VISUAL_REPEAT, "centered fire on screen stays under observation with one vote");

  for (int side : {-1, 1}) {
    SampleFeed v(robotConfigV526());
    v.settle();
    unsigned bursts = 0, firstSeq = 0;
    bool previous = false, bounded = true;
    for (unsigned i = 0; i < 3250; ++i) {
      if (i % 5 == 0) v.camera(true, side * .72f);
      const Output& o = v.tick();
      if (moving(o) && !previous) {
        if (!bursts) firstSeq = v.seq;
        ++bursts;
      }
      bounded = bounded && (!moving(o) || (pivoting(o) && o.left * side > 0)) &&
                o.votes == 1 && !o.pump && o.panDeg == 0;
      previous = moving(o);
    }
    check(bounded && firstSeq >= v.core.cfg.visualFrames && bursts == v.core.cfg.visualMaxPivots &&
          v.core.output().reason == R_VISUAL_LIMIT,
          side < 0 ? "65 s at left image edge: three bounded left looks" : "65 s at right image edge: three bounded right looks");
  }
  SampleFeed loss(robotConfigV526());
  loss.settle();
  for (unsigned i = 0; i < 70; ++i) {
    if (i % 5 == 0) loss.camera(true);
    if (moving(loss.tick())) break;
  }
  const bool turning = pivoting(loss.core.output());
  loss.camera(false);
  const Output& miss = loss.tick();
  check(turning && !moving(miss) && !miss.camVote && !miss.pump, "a new negative frame cancels an active verification pivot");
}

static bool findWall(SampleFeed& s) {
  s.settle();
  for (unsigned i = 0; i < 90; ++i) {
    if (i % 5 == 0) s.camera(true);
    if (pivoting(s.tick())) {
      s.sonar.cm = 30;
      const Output& stop = s.tick();
      return stop.state == ST_WAIT_CLEARANCE && !moving(stop) && !stop.pump && (stop.block & B_PATH_BLOCKED);
    }
  }
  return false;
}

static void testClearanceWorkflow() {
  SampleFeed s(robotConfigV526());
  check(findWall(s), "near wall stops a commanded spin in the same tick");
  bool stopped = true;
  for (unsigned i = 0; i < 60; ++i) {
    s.sonar.cm = i % 2 ? 41.f : 39.f;
    const Output& o = s.tick();
    stopped = stopped && o.state == ST_WAIT_CLEARANCE && !moving(o) && !o.pump;
  }
  check(stopped, "wall jitter across 40 cm does not restart wheels");
  s.sonar.cm = 80;
  const uint32_t stamp = s.now;
  for (unsigned i = 0; i < 12; ++i) {
    const Output& o = s.tickAt(stamp);
    stopped = stopped && o.state == ST_WAIT_CLEARANCE && !moving(o);
  }
  check(stopped, "twelve repeats of one clear echo count only once");
  s.camera(true, 0);
  const Output& clear = s.tick();
  check(clear.state == ST_SUSPECT && !moving(clear) && !clear.pump, "second distinct clear echo returns to observation before motion");
  s.smoke.raw = s.smoke.baseline + 180;
  bool reacquired = false;
  for (unsigned i = 0; i < 80; ++i) {
    if (i % 5 == 0) s.camera(true, 0);
    reacquired = (s.tick().state == ST_APPROACH) || reacquired;
  }
  check(reacquired, "new independent smoke confirmation promotes a centered image after clearance recovers");

  SampleFeed near(robotConfigV526());
  const bool nearStop = findWall(near);
  near.sonar.cm = 20;
  near.flame = {{4095, 450, 4095}, true};
  bool aimedAtRest = false, quiet = true;
  for (unsigned i = 0; i < 180; ++i) {
    if (i % 5 == 0) near.camera(true, 0);
    const Output& o = near.tick();
    aimedAtRest = aimedAtRest || (o.state == ST_AIM && (o.block & B_CAMERA_MOUNT));
    quiet = quiet && !moving(o) && !o.pump;
  }
  check(nearStop && aimedAtRest && quiet, "nearby confirmed target can be aimed at without restarting wheels or bypassing calibration");

  for (unsigned mode = 0; mode < 3; ++mode) {
    SampleFeed v(robotConfigV526());
    if (mode == 2) {
      v.now = UINT32_MAX - 1100;
      v.core.requestMode(MODE_MANUAL, v.now); v.core.requestMode(MODE_AUTO, v.now);
    }
    const bool entered = findWall(v);
    v.sonar.valid = mode == 0;
    stopped = true;
    for (unsigned i = 0; i < 530; ++i) {
      const Output& o = v.tick();
      stopped = stopped && !moving(o) && !o.pump;
    }
    v.sonar = {110.f, true};
    v.core.requestMode(MODE_AUTO, v.now);
    for (unsigned i = 0; i < 50; ++i) v.tick();
    const Output& o = v.core.output();
    const bool held = mode == 0 ? o.state == ST_WATCH_CLEARANCE : o.reason == R_SONAR_RECOVERY && o.operatorCause == B_SONAR;
    check(entered && stopped && held && !moving(o),
          mode == 0 ? "a long wall stop still needs a fresh image after numeric clearance" :
          mode == 1 ? "missing echo waits for stable recovery with its own cause" : "clearance timeout survives millis wrap");
  }

  SampleFeed emergency(robotConfigV526());
  const bool waiting = findWall(emergency);
  emergency.core.estop(emergency.now);
  const Output& e = emergency.tick();
  check(waiting && e.state == ST_ESTOP && !moving(e) && !e.pump, "emergency stop takes priority while clearance is being checked");
}

static void testLateClearance() {
  const char* cases[] = {"one replayed ping cannot release a long stop", "out-of-range pulses cannot release a long stop",
      "wire loss cannot release a long stop", "jitter resets the sustained-clear window", "ESTOP cancels a late recovery",
      "manual takeover cancels a late recovery", "old captures cannot release a long stop"};
  for (unsigned fault = 0; fault < 7; ++fault) {
    SampleFeed s(robotConfigV526());
    s.now = UINT32_MAX - 8000;
    s.core.requestMode(MODE_MANUAL, s.now); s.core.requestMode(MODE_AUTO, s.now);
    bool safe = findWall(s);
    while (s.core.output().state == ST_WAIT_CLEARANCE) {
      s.camera(true); const Output& o = s.tick(); safe = safe && !moving(o) && !o.pump;
    }
    safe = safe && s.core.output().state == ST_WATCH_CLEARANCE;
    s.sonar = {90.f, true};
    const uint32_t start = s.now;
    for (unsigned i = 0; i < 90; ++i) {
      if (fault == 1) s.sonar = {0.f, false, true};
      if (fault == 2) s.sonar = {0.f, false};
      if (fault == 3) s.sonar.cm = i % 12 ? 90 : 38;
      if (fault == 4 && i == 12) s.core.estop(s.now);
      if (fault == 5 && i == 12) s.core.requestMode(MODE_MANUAL, s.now);
      if (i % 5 == 0) s.camera(true, 0, fault == 6 ? 5000 : 60);
      const Output& o = s.tickAt(fault == 0 ? start : start + (i / 3) * 60);
      safe = safe && !moving(o) && !o.pump;
      if (fault == 4 && i >= 12) safe = safe && o.state == ST_ESTOP;
      else if (fault == 5 && i >= 12) safe = safe && o.state == ST_MANUAL;
      else safe = safe && o.state == ST_WATCH_CLEARANCE;
    }
    check(safe, cases[fault]);
  }
}

static void testSmokeObservationOnRobot() {
  for (unsigned source = 0; source < 3; ++source) {
    SampleFeed s(robotConfigV526());
    s.smoke.raw = s.smoke.baseline + 180;
    if (source == 1) s.sonar.cm = 22;
    bool searched = false, safe = true, pivot = false;
    for (unsigned i = 0; i < 2800; ++i) {
      if (i % 5 == 0 && source != 2) s.camera(false);
      const Output& o = s.tick();
      searched = searched || o.state == ST_SEARCH;
      pivot = pivot || pivoting(o);
      safe = safe && (!moving(o) || (source == 0 && pivoting(o))) && !o.pump;
    }
    const Output& o = s.core.output();
    check(searched && safe && (source == 0 ? pivot : o.reason == R_NEED_OPERATOR &&
          o.operatorCause == (source == 1 ? B_PATH_BLOCKED : B_CAM_STALE)),
          source == 0 ? "smoke plus live views and clear range allows in-place scanning" :
          source == 1 ? "smoke next to a wall cannot trigger a blind turn" : "smoke without fresh images ends with an explicit camera cause");
  }
}

static void testLocalSonarProtocol() {
  HilNode node(robotConfigV526());
  char reply[200];
  auto sensors = [&](const char* text, uint32_t now) {
    char line[100];
    HilNode::seal(line, sizeof line, snprintf(line, sizeof line, "%s", text));
    *strchr(line, '\n') = 0;
    node.handleLine(line, now, reply, sizeof reply);
  };
  const char* local = "S 4095 4095 4095 1 100 100 1 1 1 200.0 LOCAL_SONAR";
  TimedSonar hw = {{32.f, true}, 1000};
  bool fresh = true;
  for (uint32_t t = 1000; t <= 1500; t += 20) {
    sensors(local, t);
    node.step(t, reply, sizeof reply, &hw);
    const Output& o = node.core.output();
    fresh = fresh && o.sonarCm == 32.f && o.sonarValid == (t - hw.triggerMs <= node.core.cfg.sonarStaleMs);
  }
  check(fresh && node.tLastS == 1500, "live app heartbeats cannot refresh or replace an old physical echo");
  hw = {{85.f, true}, 1520};
  node.step(1520, reply, sizeof reply, &hw);
  check(node.core.output().sonarValid && node.core.output().sonarCm == 85.f, "next on-board ping reaches control before the next laptop report");
  node.step(1540, reply, sizeof reply);
  check(!node.core.output().sonarValid, "missing local sensor supplies no range");
  sensors("S 4095 4095 4095 1 100 100 1 1 1 120.0", 1560);
  node.step(1560, reply, sizeof reply, &hw);
  check(node.core.output().sonarValid && node.core.output().sonarCm == 120.f, "legacy and mixed HIL still use the injected range");
}

static void testDetourWithOneRemainingVote() {
  for (unsigned loseSmoke = 0; loseSmoke < 2; ++loseSmoke) {
    SampleFeed s(robotConfigV526());
    s.smoke.raw = s.smoke.baseline + 180;
    s.flame = {{4095, 2000, 4095}, true};
    s.sonar.cm = 49;
    bool passedCorner = false, lostAll = false, bounded = true;
    uint32_t start = 0, end = 0;
    for (unsigned i = 0; i < 650; ++i) {
      if (i % 5 == 0) s.camera(!passedCorner, 0);
      const uint32_t t = s.now;
      const Output& o = s.tick();
      if (o.state == ST_DETOUR && pivoting(o) && !passedCorner) {
        passedCorner = true; s.sonar.cm = 115; s.flame.valid = false;
      }
      if (o.state == ST_DETOUR && o.left > 0 && o.right > 0 && o.votes == 1) {
        if (!start) start = t;
        bounded = bounded && o.left <= s.core.cfg.slowPwm && o.right <= s.core.cfg.slowPwm && !o.pump;
        if (loseSmoke) s.smoke.raw = s.smoke.baseline;
      } else if (start) {
        end = t;
        lostAll = !o.votes && !moving(o) && !o.pump;
        break;
      }
    }
    check(passedCorner && start && end && bounded && (loseSmoke ? lostAll && end - start == 20 :
          end - start <= s.core.cfg.guardedLegMs), loseSmoke ? "loss of the last vote stops a detour on the next tick" :
          "an established detour gets only one short slow leg while the fire is outside the image");
  }
}

static bool startWallTurn(SampleFeed& s) {
  s.flame = {{4095, 2000, 4095}, true};
  s.smoke.raw = s.smoke.baseline + 180;
  s.sonar = {50.f, true};
  for (unsigned i = 0; i < 120; ++i) {
    if (i % 5 == 0) s.camera(true, 0);
    const Output& o = s.tick();
    if (o.state == ST_DETOUR && pivoting(o)) return true;
  }
  return false;
}

static void testNoTargetPulses() {
  const SonarSample longPulse(0.f, false, true);
  SampleFeed replay(robotConfigV526());
  bool parked = startWallTurn(replay);
  const uint32_t original = replay.now;
  replay.sonar = longPulse;
  for (unsigned i = 0; i < 18; ++i) {
    // LOCAL_SONAR gửi cùng một kết quả vào mỗi bước điều khiển giữa hai lần TRIG.
    if (i % 5 == 0) replay.camera(true, 0);
    const Output& o = replay.tickAt(i == 3 ? original - 60 : original);
    parked = parked && !moving(o) && !o.pump && !o.sonarValid;
  }
  check(parked && replay.core.output().state == ST_WAIT_CLEARANCE,
        "replayed, out-of-order and then stale copies of one long pulse cannot drive a detour");

  enum Fault { NONE, SILENCE_IN_TURN, SILENCE_IN_LEG, WALL, NO_VOTES, STALE_PAIR, NO_IMAGE, ESTOP };
  const char* names[] = {"one slow leg of at most 600 ms on fresh paired no-target pulses",
      "wire loss cuts a pulse-supported pivot", "wire loss cuts a pulse-supported advance",
      "a new close measurement invalidates the old obstacle clearance",
      "loss of the last fire observation ends pulse-supported motion",
      "an old pair of pulses expires even if repeatedly reported",
      "camera loss during a pulse-supported detour stops with a camera cause",
      "ESTOP cuts pulse-supported motion"};
  for (unsigned fault = NONE; fault <= ESTOP; ++fault) {
    SampleFeed s(robotConfigV526());
    const bool entered = startWallTurn(s);
    s.sonar = longPulse;
    uint32_t trigger = s.now, start = 0, end = 0;
    bool exercised = false, bounded = true;
    for (unsigned i = 0; i < 500; ++i) {
      if (i % 3 == 0) trigger = s.now;
      if (i % 5 == 0) s.camera(true, 0);
      const uint32_t t = s.now;
      const Output& o = s.tickAt(trigger);
      const bool forward = o.left > 0 && o.right > 0;
      bounded = bounded && !o.sonarValid && !o.pump;
      if (forward) {
        if (!start) start = t;
        bounded = bounded && o.left <= s.core.cfg.slowPwm && o.right <= s.core.cfg.slowPwm;
      } else if (start && !end) end = t;
      if (fault == NONE) {
        if (end) { exercised = true; break; }
        continue;
      }
      if (!(fault == SILENCE_IN_TURN ? pivoting(o) : forward)) continue;
      exercised = true;
      if (fault == SILENCE_IN_TURN || fault == SILENCE_IN_LEG) s.sonar = {0.f, false};
      if (fault == WALL) s.sonar = {18.f, true};
      if (fault == NO_VOTES) {
        s.flame.valid = false; s.smoke.raw = s.smoke.baseline; s.camera(false, 0);
      }
      if (fault == NO_IMAGE) s.core.onCamera({1, ++s.seq, false, false, 0, 0, 0}, s.now);
      if (fault == ESTOP) s.core.estop(s.now);
      if (fault == STALE_PAIR) s.now = trigger + s.core.cfg.noTargetFreshMs + 1;
      const Output& stop = s.tickAt(fault == STALE_PAIR ? trigger : s.now);
      bounded = bounded && !moving(stop) && !stop.pump;
      if (fault == NO_IMAGE) bounded = bounded && stop.operatorCause == B_CAM_STALE;
      if (fault == NO_VOTES) bounded = bounded && !stop.votes;
      if (fault == WALL || fault == SILENCE_IN_TURN || fault == SILENCE_IN_LEG || fault == STALE_PAIR)
        bounded = bounded && stop.state == ST_WAIT_CLEARANCE;
      if (fault == ESTOP) bounded = bounded && stop.state == ST_ESTOP;
      s.sonar = longPulse;
      for (unsigned n = 0; n < 20; ++n) {
        const Output& next = s.tick();
        bounded = bounded && !moving(next) && !next.pump;
      }
      break;
    }
    if (fault == NONE) bounded = bounded && start && end > start && end - start <= s.core.cfg.guardedLegMs;
    check(entered && exercised && bounded, names[fault]);
  }

  for (unsigned scenario = 0; scenario < 3; ++scenario) {
    SampleFeed s(robotConfigV526());
    if (scenario) {
      s.flame = {{4095, 450, 4095}, true}; s.smoke.raw = s.smoke.baseline + 180;
      s.sonar.cm = scenario == 1 ? 115.f : 20.f;
    }
    bool active = scenario == 0, held = true;
    for (unsigned i = 0; !active && i < 180; ++i) {
      if (i % 5 == 0) s.camera(true, 0);
      const Output& o = s.tick();
      active = scenario == 1 ? (o.state == ST_APPROACH && moving(o)) : (o.state == ST_AIM && (o.block & B_CAMERA_MOUNT));
    }
    s.sonar = longPulse;
    for (unsigned i = 0; i < 550; ++i) {
      if (i % 5 == 0) s.camera(true, scenario == 0 ? .68f : 0.f);
      const Output& o = s.tick();
      held = held && !moving(o) && !o.pump && !o.sonarValid;
    }
    check(active && held, scenario == 0 ? "camera alone and long pulses cannot authorize wheel motion" :
          scenario == 1 ? "ordinary approach requires numeric range even on regular long pulses" :
                          "long pulses cannot replace range or nozzle calibration at the spray gate");
  }
}

struct CohortResult {
  int done = 0, safeStops = 0, collisionScenes = 0, unsafePumpScenes = 0, otherViolations = 0;
  int noEchoStops = 0, closeEchoStops = 0, detourStops = 0;
};

static void evaluateScene(const sim::Params& params, const Config& cfg, CohortResult& result) {
  sim::World w(params, cfg);
  w.core.configureServos(0, 0, -25, 5, -10, w.now);
  w.core.requestMode(MODE_AUTO, w.now);
  bool pumpOutOfRange = false;
  bool backedUp = false;
  State previousState = ST_MANUAL;
  w.hook = [&](sim::World& x) {
    pumpOutOfRange = pumpOutOfRange || (x.out.pump && x.dist() > cfg.sprayMaxCm + 10);
    backedUp = backedUp || (x.out.left < 0 && x.out.right < 0);
    previousState = x.out.state;
  };
  w.runUntil([](sim::World& x) { return !x.fireAlive || x.out.reason == R_NEED_OPERATOR; }, 90000);
  result.done += !w.fireAlive;
  result.safeStops += w.fireAlive && w.out.reason == R_NEED_OPERATOR &&
                      !w.judge.collisions && !pumpOutOfRange && !backedUp;
  result.collisionScenes += w.judge.collisions > 0;
  result.unsafePumpScenes += pumpOutOfRange || w.judge.vVotes || w.judge.vRange;
  result.otherViolations += w.judge.vDriveWhilePump + w.judge.vSettle + w.judge.vEstop + backedUp;
  if (w.out.reason == R_NEED_OPERATOR) {
    result.noEchoStops += !w.out.sonarValid;
    result.closeEchoStops += w.out.sonarValid && w.out.sonarCm < cfg.pivotMinCm;
    result.detourStops += previousState == ST_DETOUR;
  }
}

static void printCohort(const char* name, const CohortResult& result) {
  std::printf("  %s: extinguished=%d safe_stops=%d collision_scenes=%d unsafe_pump_scenes=%d other_violations=%d\n",
              name, result.done, result.safeStops, result.collisionScenes, result.unsafePumpScenes, result.otherViolations);
  std::printf("    stops_in_detour=%d stops_no_echo=%d stops_close_echo=%d\n",
              result.detourStops, result.noEchoStops, result.closeEchoStops);
}

static void compareSeededDetours() {
  const unsigned seed = 20261126;
  const unsigned scenes = 80;
  std::mt19937 rng(seed);
  std::uniform_real_distribution<double> unit(0, 1);
  CohortResult baseline, guarded, baselineRoom, guardedRoom;
  for (unsigned i = 0; i < scenes; ++i) {
    sim::Params p;
    const double angle = (unit(rng) * 2 - 1) * 30 * sim::PI / 180;
    const double distance = 110 + unit(rng) * 80;
    p.fireX = distance * cos(angle);
    p.fireY = distance * sin(angle);
    const double fraction = 0.35 + 0.3 * unit(rng), offset = (unit(rng) * 2 - 1) * 15, radius = 6 + unit(rng) * 10;
    p.obstacles.push_back({p.fireX * fraction - p.fireY / distance * offset,
                           p.fireY * fraction + p.fireX / distance * offset, radius});
    p.leftScale = 0.7 + 0.3 * unit(rng);
    p.rightScale = 0.7 + 0.3 * unit(rng);
    p.turnEff = 0.4 + 0.5 * unit(rng);
    evaluateScene(p, Config(), baseline);
    evaluateScene(p, guardedConfig(), guarded);
    // Surround the same start with distant reflecting surfaces within sonar range.
    // No synthetic valid readings are injected at headings with no echo.
    for (int heading = 0; heading < 360; heading += 15) {
      const double radians = heading * sim::PI / 180;
      p.obstacles.push_back({250 * cos(radians), 250 * sin(radians), 12});
    }
    evaluateScene(p, Config(), baselineRoom);
    evaluateScene(p, guardedConfig(), guardedRoom);
  }
  std::printf("Detour cohort seed=%u with fixed pan and %u paired scenes\n", seed, scenes);
  printCohort("baseline", baseline);
  printCohort("guarded", guarded);
  std::puts("Same paired scenes with distant reflecting surfaces");
  printCohort("baseline", baselineRoom);
  printCohort("guarded", guardedRoom);
}

int main() {
  testCameraOnly();
  testCameraGuard();
  testSmokeSearch();
  testDetourEchoLoss();
  testInstalledObservation();
  testClearanceWorkflow();
  testLateClearance();
  testSmokeObservationOnRobot();
  testLocalSonarProtocol();
  testDetourWithOneRemainingVote();
  testNoTargetPulses();
  compareSeededDetours();
  return failures ? 1 : 0;
}
