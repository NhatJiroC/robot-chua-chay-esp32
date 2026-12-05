#ifndef FC_TEST_CONFIG
#define FC_TEST_CONFIG "../robot_config.h"
#endif
#include FC_TEST_CONFIG
#include <cstdio>

// Locked pan, flame slightly to the side and clear echoes, as in the alley recording.
enum class Scene { Right, Left, NoEcho, ReplayedEcho, CloseWall, CameraOnly, LargeAngle, EchoLostWhileMoving,
                   OldCamera, UnstableRange, OppositeIr, Distant };

static bool checkScene(Scene scene, const char* label) {
  auto cfg = fc::robotConfigV527();
  fc::Core core(cfg);
  core.configureServos(0, 0, -25, 5, -10, 0);
  core.requestMode(fc::MODE_AUTO, 0);
  bool steered = false, pivoted = false, unsafe = false;
  uint32_t seq = 0, ping = 0, lostAt = 0;
  for (uint32_t now = 1000; now < 2900; now += 20) {
    if (!ping || (now % 60 == 0 && scene != Scene::ReplayedEcho)) ping = now;
    const bool valid = scene != Scene::NoEcho && !lostAt;
    float range = ping / 60 % 2 ? 84.f : 80.f;
    if (scene == Scene::CloseWall) range = 21;
    if (scene == Scene::Distant) range = 150;
    if (scene == Scene::UnstableRange) range = ping / 60 % 2 ? 96.f : 78.f;
    core.onSonar({range, valid}, ping);
    const uint16_t leftIr = scene == Scene::OppositeIr ? 300 : 4095;
    core.onFlame({{leftIr, static_cast<uint16_t>(scene == Scene::CameraOnly ? 4095 : 700), 4095}, true}, now);
    const float x = scene == Scene::LargeAngle ? .65f : scene == Scene::Left ? -.20f : .20f;
    if (now % 100 == 0) core.onCamera({1, ++seq, true, true, x, -.4f,
        static_cast<uint32_t>(scene == Scene::OldCamera ? 2500 : 70)}, now);
    const auto& o = core.step(now);
    const bool forward = o.left > 0 && o.right > 0;
    pivoted |= o.left * o.right < 0;
    if (forward) {
      steered |= x < 0 ? o.left < o.right : o.left > o.right;
      unsafe |= !valid || scene == Scene::ReplayedEcho || scene == Scene::CloseWall ||
          scene == Scene::CameraOnly || scene == Scene::LargeAngle || scene == Scene::OldCamera;
      if (scene == Scene::EchoLostWhileMoving && steered && !lostAt) lostAt = now;
    }
    if (!valid || scene == Scene::CloseWall) unsafe |= o.left != 0 || o.right != 0;
    unsafe |= o.pump;
  }
  const bool curve = scene == Scene::Right || scene == Scene::Left || scene == Scene::EchoLostWhileMoving;
  const bool ok = !unsafe && steered == curve && (!curve || pivoted) &&
      (scene != Scene::LargeAngle || pivoted) && (scene != Scene::EchoLostWhileMoving || lostAt);
  std::printf("[%s] %s (steer=%d pivot=%d)\n", ok ? "PASS" : "FAIL", label, steered, pivoted);
  return ok;
}

int main() {
  const char* names[] = {"right at 80 cm", "left at 80 cm", "no echo", "replayed echo",
      "21 cm obstacle", "camera alone", "large bearing uses pivot", "echo lost during curve", "old image",
      "jumping returns", "IR on the opposite side", "beyond curve entry range"};
  int failures = 0;
  for (unsigned i = 0; i < sizeof(names) / sizeof(names[0]); ++i)
    if (!checkScene(static_cast<Scene>(i), names[i])) ++failures;
  return failures != 0;
}
