#pragma once
#include <stdint.h>

namespace fc {

// Chạy ở loop(). Chỉ mất IP khi vẫn còn liên kết với AP thì dành thời gian cho DHCP.
class WifiStationRetry {
 public:
  enum Action { WAIT, CONNECT, RESTART_DHCP_LINK };

  void reset(uint32_t now) {
    since_ = now;
    delay_ = FIRST_RETRY_MS;
    awaitingResult_ = true;
    waitingForIp_ = false;
  }

  Action poll(uint32_t now, bool associated, bool hasIp, bool linkChanged) {
    if (hasIp) {
      reset(now);
      return WAIT;
    }
    if (associated) {
      if (!waitingForIp_) {
        waitingForIp_ = true;
        since_ = now;
      }
      if (now - since_ < 30000) return WAIT;
      reset(now);
      return RESTART_DHCP_LINK;
    }
    if (waitingForIp_ || (linkChanged && awaitingResult_)) {
      waitingForIp_ = false;
      awaitingResult_ = false;
      since_ = now;
    }
    // WiFi.begin() hoặc esp_wifi_connect() đã khởi động một lượt. Nếu SDK
    // không phát sự kiện kết thúc, vẫn thử lại mà không chủ động cắt liên kết.
    if (now - since_ < (awaitingResult_ ? 12000u : delay_)) return WAIT;
    since_ = now;
    awaitingResult_ = true;
    if (delay_ < 8000) delay_ *= 2;
    return CONNECT;
  }

 private:
  static const uint32_t FIRST_RETRY_MS = 500;
  uint32_t since_ = 0, delay_ = FIRST_RETRY_MS;
  bool awaitingResult_ = true, waitingForIp_ = false;
};

}  // namespace fc
