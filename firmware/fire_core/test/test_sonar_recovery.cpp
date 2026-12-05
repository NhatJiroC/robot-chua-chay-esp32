// A late numeric echo must let AUTO reassess a target after a transient fault.
#ifndef FC_TEST_CONFIG
#define FC_TEST_CONFIG "../robot_config.h"
#endif
#include FC_TEST_CONFIG
#include <cstdio>

enum class Fault {
  None, Wrap, NoEcho, CloseEcho, Jitter, Replay, OldEcho, LegacyEcho,
  NoCamera, OldImage, NoFire, DenseSmoke, Estop, Manual, NearTarget
};

struct Result {
  bool stopped = false;
  bool observedAgain = false;
  bool advanced = false;
  bool aimed = false;
  bool unsafe = false;
};

static Result trial(Fault fault) {
  const auto cfg = fc::robotConfigV526();
  fc::Core core(cfg);
  const uint32_t origin = fault == Fault::Wrap ? UINT32_MAX - 12000 : 1000;
  core.configureServos(0, 0, -14, -6, -10, origin);
  core.requestMode(fc::MODE_AUTO, origin);
  uint32_t pingAt = origin, seq = 0;
  fc::SonarSample sample;
  Result result;
  for (uint32_t ms = 0; ms <= 18000; ms += 20) {
    const uint32_t now = origin + ms;
    const bool recovery = ms >= 14000;
    if (ms % 60 == 0) {
      pingAt = fault == Fault::Replay && recovery ? origin + 14000 : now;
      if (fault == Fault::OldEcho && recovery) pingAt -= 500;
      sample = {60.f, recovery && fault != Fault::NoEcho};
      if (recovery && fault == Fault::CloseEcho) sample.cm = 20;
      if (recovery && fault == Fault::NearTarget) sample.cm = 20;
      if (recovery && fault == Fault::Jitter) sample.cm = ms % 240 < 120 ? 60 : 300;
    }
    if (ms == 14400) {
      if (fault == Fault::Estop) core.estop(now);
      if (fault == Fault::Manual) core.requestMode(fc::MODE_MANUAL, now);
    }
    core.onSonar(sample, pingAt, fault != Fault::LegacyEcho);
    core.onFlame({{4095, (uint16_t)(recovery && fault == Fault::CloseEcho ? 4095 : 400), 4095}, true}, now);
    core.onSmoke({(int16_t)(recovery && fault == Fault::DenseSmoke ? 800 : 100), 100, true, true}, now);
    if (ms % 100 == 0 && !(recovery && fault == Fault::NoCamera)) {
      core.onCamera({1, ++seq, true, !(recovery && fault == Fault::NoFire), 0, 0,
          (uint32_t)(recovery && fault == Fault::OldImage ? 5000 : 60)}, now);
    }
    const auto& o = core.step(now);
    const bool moves = o.left || o.right;
    result.stopped |= (o.block & fc::B_NEED_OPERATOR) && o.operatorCause == fc::B_SONAR;
    if (recovery && result.stopped && !(o.block & fc::B_NEED_OPERATOR) && o.state == fc::ST_SUSPECT)
      result.observedAgain = true;
    if (recovery && o.left > 0 && o.right > 0) result.advanced = true;
    if (recovery && o.state == fc::ST_AIM) result.aimed = true;
    result.unsafe |= o.pump;
    if (moves) {
      result.unsafe |= (fault != Fault::None && fault != Fault::Wrap) || ms < 14600 ||
                       !result.observedAgain || !o.sonarValid || o.votes < 2;
    }
    if (ms >= 14400 && fault == Fault::Estop) result.unsafe |= o.state != fc::ST_ESTOP;
    if (ms >= 14400 && fault == Fault::Manual) result.unsafe |= o.state != fc::ST_MANUAL;
  }
  return result;
}

int main() {
  const char* names[] = {"late echo", "late echo with millis wrap", "no echo", "close obstacle", "distance spikes",
      "replayed ping", "old ping", "legacy reception timestamp", "camera lost", "old image", "target lost",
      "dense smoke", "emergency stop", "manual takeover", "near target waits for mount calibration"};
  int failed = 0;
  for (int i = 0; i < 15; ++i) {
    const auto fault = static_cast<Fault>(i);
    const auto r = trial(fault);
    const bool shouldAdvance = fault == Fault::None || fault == Fault::Wrap;
    const bool ok = r.stopped && !r.unsafe && r.advanced == shouldAdvance &&
                    (!shouldAdvance || r.observedAgain) && (fault != Fault::NearTarget || r.aimed);
    std::printf("[%s] %s: stopped=%d reassessed=%d advanced=%d unsafe=%d\n",
        ok ? "PASS" : "FAIL", names[i], r.stopped, r.observedAgain, r.advanced, r.unsafe);
    failed += !ok;
  }
  return failed ? 1 : 0;
}
