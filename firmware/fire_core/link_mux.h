#pragma once
// link_mux.h — Chọn MỘT nguồn lệnh khi ESP32 chính nghe cả USB lẫn Wi-Fi (UDP).
// Không gọi Serial/millis/WiFi: fire_core.ino đưa từng dòng ĐÃ KIỂM TRA MÃ vào accept().
//
// Quy tắc (12/11/2026):
// - Nguồn đang gửi dòng S (nhịp tim, ~50 lần/giây) là CHỦ. Chủ giữ quyền tới khi im S quá TAKEOVER_MS;
//   khi đó nguồn khác gửi S sẽ thành chủ mới. Hai app không bao giờ cùng lái một xe.
// - Dòng khác (A/M/C/H) chỉ nhận từ chủ, hoặc khi chưa/không còn chủ (vd. bắt tay lúc mới nối).
// - LUÔN nhận từ bất kỳ nguồn nào: V (hỏi phiên bản), A ESTOP (dừng khẩn), H OFF (tắt tải).
//   Ai cũng dừng được xe; không ai lái được xe khi người khác đang lái.
// - Mất liên lạc vẫn do lõi tự xử lý (thiếu S quá linkTimeoutMs -> tắt tải), không phụ thuộc tệp này.

#include <stdint.h>
#include <string.h>

namespace fc {

// SRC_WIFI_KHAC: một máy Wi-Fi KHÁC (đúng khoá) trong khi app hiện tại còn đang gửi — chỉ dừng được xe.
enum LinkSrc : uint8_t { SRC_NONE = 0, SRC_USB = 1, SRC_WIFI = 2, SRC_WIFI_KHAC = 3 };

class LinkMux {
 public:
  static const uint32_t TAKEOVER_MS = 500;
  LinkSrc owner = SRC_NONE;
  uint32_t tOwner = 0;      // lần cuối chủ gửi S
  uint32_t rejected = 0;    // số dòng bị bỏ vì không phải chủ

  // line: dòng đã cắt "*XX" (riêng "V" có thể không có mã). Trả về true nếu được xử lý.
  bool accept(LinkSrc src, const char* line, uint32_t now) {
    if (alwaysAllowed(line)) return true;
    // Máy Wi-Fi khác không bao giờ lái được, kể cả khi chưa có chủ: nó phải đợi app hiện tại im 500 ms
    // để wifi_link.h nhận nó làm app hiện tại (SRC_WIFI) trước đã.
    if (src == SRC_WIFI_KHAC) { ++rejected; return false; }
    const bool vacant = owner == SRC_NONE || (uint32_t)(now - tOwner) > TAKEOVER_MS;
    if (line[0] == 'S' && (line[1] == ' ' || line[1] == 0)) {
      if (owner == src || vacant) { owner = src; tOwner = now; return true; }
      ++rejected;
      return false;
    }
    if (owner == src || vacant) return true;
    ++rejected;
    return false;
  }

  static bool word(const char* line, const char* w) {
    const size_t n = strlen(w);
    return !strncmp(line, w, n) && (line[n] == 0 || line[n] == ' ' || line[n] == '*');
  }
  static bool alwaysAllowed(const char* line) {
    return word(line, "V") || word(line, "A ESTOP") || word(line, "H OFF");
  }
};

}  // namespace fc
