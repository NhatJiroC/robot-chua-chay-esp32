#pragma once
#include <stdint.h>

namespace fc {
// Active buzzer: reduce sound duration, not the peak acoustic volume.
class QuietBuzzer {
 public:
  static const uint32_t PULSE_MS = 20, INTERVAL_MS = 2000;
  bool on = false;
  uint32_t count = 0;

  bool step(uint32_t now, bool enabled, bool alarm) {
    if (!enabled || !alarm) { on = false; return false; }
    if (on && (uint32_t)(now - started_) < PULSE_MS) return true;
    on = false;
    if (!haveStarted_ || (uint32_t)(now - started_) >= INTERVAL_MS) {
      started_ = now; haveStarted_ = true; on = true; ++count;
    }
    return on;
  }
  void off() { on = false; }  // preserve cooldown against sensor chatter

 private:
  bool haveStarted_ = false;
  uint32_t started_ = 0;
};

// Deterministic policy checks, callable while all physical outputs are OFF.
inline bool quietBuzzerSelfTest() {
  QuietBuzzer q;
  if (q.step(0, false, true) || q.step(100, true, false) || q.count) return false;
  if (!q.step(101, true, true) || q.count != 1) return false;
  if (!q.step(120, true, true) || q.step(121, true, true)) return false;
  if (q.step(500, true, false) || q.step(501, true, true)) return false;
  if (!q.step(2101, true, true) || q.count != 2) return false;
  q.off();
  if (q.on || q.step(2102, true, true)) return false;
  QuietBuzzer wrap;
  if (!wrap.step(0xfffffff0u, true, true)) return false;
  if (wrap.step(0x10u, true, true)) return false;
  return wrap.step(0x7d0u, true, true) && wrap.count == 2;
}
}  // namespace fc
