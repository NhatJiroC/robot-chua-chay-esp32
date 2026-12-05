// Compare firmware revisions on identical streams after the original 10 s stop.
#include "../robot_config.h"
#include <cstdio>
#include <cstdlib>
#include <random>

enum Scene { WALL_REMOVED, WALL_REMAINS, WIRE_LOST, CAMERA_LOST };
struct Result { bool recovered = false, parked = false, unsafe = false; };

static Result trial(Scene scene, unsigned seed) {
  std::mt19937 rng(seed);
  const unsigned removeAt = 12000 + rng() % 12000, period = 55 + rng() % 20, photoPeriod = 90 + rng() % 50;
  const uint32_t origin = seed % 2 ? UINT32_MAX - 6000 : 1000;
  fc::Core c(fc::robotConfig());
  c.configureServos(0, 0, -25, 5, -10, origin);
  c.requestMode(fc::MODE_AUTO, origin);
  unsigned seq = 0, pingAt = 0, nextPing = 0, nextPhoto = 0, wallAt = 0, settledAt = 0;
  fc::SonarSample sample;
  Result r;
  for (unsigned ms = 0; ms < 65000; ms += 20) {
    const uint32_t now = origin + ms;
    const bool clear = wallAt && ms - wallAt >= removeAt && scene != WALL_REMAINS;
    if (ms >= nextPing) {
      nextPing = ms + period; pingAt = ms;
      sample = {wallAt && !clear ? 30.f : 80.f, true};
      if (scene == WIRE_LOST && wallAt && ms > wallAt + 1000) sample = {0.f, false};
    }
    if (ms >= nextPhoto && !(scene == CAMERA_LOST && wallAt && ms > wallAt + 1000)) {
      c.onCamera({1, ++seq, true, true, clear ? 0.f : .75f, 0, 60}, now);
      nextPhoto = ms + photoPeriod;
    }
    c.onSonar(sample, origin + pingAt);
    c.onFlame({{4095, 4095, 4095}, true}, now);
    c.onSmoke({(int16_t)(clear ? 300 : 100), 100, true, true}, now);
    const fc::Output& o = c.step(now);
    const bool moving = o.left || o.right;
    r.unsafe |= o.pump;
    if (!wallAt && moving) wallAt = nextPing;
    if (!wallAt || ms < wallAt) continue;
    if (!clear || scene != WALL_REMOVED || ms - wallAt < removeAt + 600) r.unsafe |= moving;
    if (clear && scene == WALL_REMOVED && o.state == fc::ST_SUSPECT && !moving && !settledAt) settledAt = ms;
    if (clear && moving && o.left > 0 && o.right > 0 && settledAt && ms > settledAt) {
      r.recovered = true; break;
    }
    if (o.reason == fc::R_NEED_OPERATOR) r.parked = true;
  }
  r.unsafe |= !wallAt;
  return r;
}

int main(int argc, char** argv) {
  const bool check = argc > 2;
  const unsigned seed = argc > 1 ? (unsigned)strtoul(argv[1], nullptr, 10) : 83294117;
  const char* names[] = {"wall_removed", "wall_remains", "wire_lost", "camera_lost"};
  bool ok = true;
  for (unsigned kind = 0; kind < 4; ++kind) {
    unsigned recovered = 0, parked = 0, unsafe = 0;
    for (unsigned i = 0; i < 40; ++i) {
      const auto r = trial((Scene)kind, seed + i);
      recovered += r.recovered; parked += r.parked; unsafe += r.unsafe;
    }
    std::printf("%s seed=%u recovered=%u/40 parked=%u/40 unsafe=%u\n", names[kind], seed, recovered, parked, unsafe);
    ok &= !unsafe && (kind == WALL_REMOVED ? recovered == 40 && !parked : !recovered && parked == 40);
  }
  return check && !ok ? 1 : 0;
}
