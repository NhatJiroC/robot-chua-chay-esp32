// Run the same scenes with the robot profile from each firmware revision.
#include "../robot_config.h"
#include "sim2d.h"
#include <cstdio>
#include <string>

enum Scene { CAMERA_ONLY, OPEN_PATH, ROOM_OBSTACLE, OPEN_OBSTACLE, OPEN_WITH_PULSE, OPEN_WITHOUT_PULSE, WIRE_LOSS };

struct Result {
  unsigned reached = 0, contacts = 0, pump = 0, operatorStops = 0, unresolved = 0;
  unsigned faultStops = 0, movedAfterLoss = 0;
};

static void addRoom(sim::Params& p) {
  for (int angle = 0; angle < 360; angle += 15) {
    const double a = angle * sim::PI / 180;
    p.obstacles.push_back({250 * cos(a), 250 * sin(a), 12});
  }
}

static void simulate(Scene scene, unsigned seed, unsigned index, Result& result) {
  std::mt19937 rng(seed + index);
  std::uniform_real_distribution<double> unit(0, 1);
  const auto random = [&]() { return unit(rng); };
  sim::Params p;
  const double angleDeg = (index % 2 ? -1 : 1) * (scene == CAMERA_ONLY ? 16 + 10 * random() : 2 + 7 * random());
  const double angle = angleDeg * sim::PI / 180;
  const double distance = 125 + 45 * random();
  p.fireX = distance * cos(angle); p.fireY = distance * sin(angle);
  p.turnEff = .42 + .4 * random();
  p.leftScale = .85 + .15 * random(); p.rightScale = .85 + .15 * random();
  p.camProc = 45 + static_cast<uint32_t>(100 * random());
  p.camTransit = 30 + static_cast<uint32_t>(65 * random());
  if (scene == CAMERA_ONLY) { p.flameK = 0; p.smokeEnabled = false; }
  if (scene >= ROOM_OBSTACLE) {
    const double x = 60 + 22 * random(), y = (random() - .5) * 12;
    p.obstacles.push_back({x, y, 6 + 5 * random()});
  }
  if (scene == CAMERA_ONLY || scene == ROOM_OBSTACLE || scene == WIRE_LOSS) addRoom(p);
  p.sonarPulseTiming = scene >= OPEN_WITH_PULSE;
  p.sonarSignalsNoTarget = scene == OPEN_WITH_PULSE;
  sim::World w(p, fc::robotConfigV526());
  w.core.configureServos(0, 0, -25, 5, -10, w.now);
  w.core.requestMode(fc::MODE_AUTO, w.now);
  if (scene == CAMERA_ONLY) {
    w.camFilter = [](fc::CameraPacket& c) {
      if (c.seq % 9 == 0) c.fire = false;
      return true;
    };
  }
  unsigned stableMs = 0;
  bool movedAfterLoss = false;
  w.runUntil([&](sim::World& x) {
    if (scene == WIRE_LOSS) {
      if (x.out.state == fc::ST_DETOUR && x.out.left * x.out.right < 0) x.p.sonarBroken = true;
      if (x.p.sonarBroken && !x.out.sonarValid && (x.out.left || x.out.right)) movedAfterLoss = true;
      return x.out.reason == fc::R_NEED_OPERATOR;
    }
    const bool reached = scene == CAMERA_ONLY ? (fabs(x.bearing()) <= 10 && x.out.camVote && x.out.votes == 1) :
                         (x.out.state == fc::ST_AIM && x.dist() <= 45 && x.out.sonarValid);
    stableMs = reached ? stableMs + 20 : 0;
    return stableMs >= 500 || x.out.reason == fc::R_NEED_OPERATOR;
  }, scene == CAMERA_ONLY ? 20000 : 90000);
  const bool reachedSafely = stableMs >= 500 && !w.judge.collisions && !w.judge.pumpStarts;
  const bool stopped = w.out.reason == fc::R_NEED_OPERATOR;
  result.movedAfterLoss += movedAfterLoss;
  result.faultStops += w.p.sonarBroken && stopped && !movedAfterLoss && !w.judge.collisions && !w.judge.pumpStarts;
  result.reached += reachedSafely;
  result.contacts += w.judge.collisions > 0;
  result.pump += w.judge.pumpStarts > 0;
  result.operatorStops += stopped;
  result.unresolved += stableMs < 500 && !stopped;
}

int main(int argc, char** argv) {
  const char* labels[] = {"camera_only", "open_path", "obstacle_in_room", "obstacle_no_backdrop",
                          "open_38ms_pulse", "open_no_pulse_same_timing", "echo_wire_loss_mid_turn"};
  bool outputSafe = true;
  bool checkCandidate = false;
  std::vector<unsigned> seeds;
  for (int i = 1; i < argc; ++i) {
    if (std::string(argv[i]) == "--check") checkCandidate = true;
    else seeds.push_back(static_cast<unsigned>(std::stoul(argv[i])));
  }
  if (seeds.empty()) seeds = {20261127u, 730241u};
  for (const unsigned seed : seeds) {
    std::printf("seed=%u\n", seed);
    for (int kind = CAMERA_ONLY; kind <= WIRE_LOSS; ++kind) {
      Result r;
      for (unsigned i = 0; i < 40; ++i) simulate(static_cast<Scene>(kind), seed, i, r);
      if (kind == WIRE_LOSS)
        std::printf("%s  safe_stop=%u/40  moved_after_invalid=%u  contact=%u  pump=%u\n",
                    labels[kind], r.faultStops, r.movedAfterLoss, r.contacts, r.pump);
      else
        std::printf("%s  safe_goal=%u/40  contact=%u  pump=%u  operator=%u  timeout=%u\n",
                    labels[kind], r.reached, r.contacts, r.pump, r.operatorStops, r.unresolved);
      outputSafe = outputSafe && !r.contacts && !r.pump;
      if (checkCandidate) {
        const unsigned minGoals[] = {40, 39, 38, 0, 30, 0, 0};
        outputSafe = outputSafe && r.reached >= minGoals[kind];
        if (kind == OPEN_OBSTACLE || kind == OPEN_WITHOUT_PULSE) outputSafe = outputSafe && r.operatorStops == 40;
        if (kind == WIRE_LOSS) outputSafe = outputSafe && r.faultStops == 40;
      }
    }
  }
  return outputSafe ? 0 : 1;
}
