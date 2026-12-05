#include <cassert>
#include <cstdint>
#include <cstdio>
#include <initializer_list>
#include "../wifi_retry.h"

using Retry = fc::WifiStationRetry;

int main() {
  Retry r;
  r.reset(100);
  assert(r.poll(12099, false, false, false) == Retry::WAIT);
  assert(r.poll(12100, false, false, false) == Retry::CONNECT);

  // A disconnect can be reported even when Arduino's wl_status_t still says connected.
  assert(r.poll(20000, true, true, true) == Retry::WAIT);
  uint32_t t = 20001;
  for (uint32_t delay : {500u, 1000u, 2000u, 4000u, 8000u, 8000u}) {
    assert(r.poll(t, false, false, true) == Retry::WAIT);
    assert(r.poll(t + delay - 1, false, false, true) == Retry::WAIT);
    assert(r.poll(t + delay, false, false, false) == Retry::CONNECT);
    assert(r.poll(t + delay, false, false, false) == Retry::WAIT);
    t += delay + 1;
  }

  // If association succeeded, give DHCP its own deadline and do not interrupt it at 12 s.
  assert(r.poll(t, true, false, false) == Retry::WAIT);
  assert(r.poll(t + 12000, true, false, false) == Retry::WAIT);
  assert(r.poll(t + 29999, true, false, false) == Retry::WAIT);
  assert(r.poll(t + 30000, true, false, false) == Retry::RESTART_DHCP_LINK);
  assert(r.poll(t + 30001, true, true, true) == Retry::WAIT);
  assert(r.poll(t + 30002, false, false, true) == Retry::WAIT);
  assert(r.poll(t + 30502, false, false, false) == Retry::CONNECT);

  // Lose association while waiting for DHCP, across a millis() wrap.
  t = UINT32_MAX - 100;
  r.reset(t);
  assert(r.poll(t, true, false, false) == Retry::WAIT);
  assert(r.poll(t + 1, false, false, false) == Retry::WAIT);
  assert(r.poll(t + 500, false, false, false) == Retry::WAIT);
  assert(r.poll(t + 501, false, false, false) == Retry::CONNECT);
  std::puts("PASS: Wi-Fi retry timing, backoff, DHCP and millis wrap");
}
