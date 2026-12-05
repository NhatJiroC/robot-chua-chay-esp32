#pragma once
// wifi_link.h — Đường Wi-Fi (UDP) cho ESP32 chính, chở NGUYÊN các dòng giao thức hil_node.h
// (cùng mã kiểm tra *XX). ESP32 là MÁY KHÁCH Wi-Fi (vào điểm phát điện thoại/router), không tự
// phát sóng: đo 12/11/2026 cho thấy ESP32 tự phát Wi-Fi phục vụ rất tệ khi đang bận việc khác.
//
// Gói UDP (cả hai chiều):  "#<mac16> <seq> <dòng>\n<dòng>\n..."
//   mac16 = 16 ký tự hex đầu của HMAC-SHA256(khoá, mọi byte SAU "#<mac16> ") — khoá KHÔNG bao giờ được gửi.
//   seq   = số tăng dần của bên gửi (app dùng mili-giây Unix). Gói có seq không lớn hơn gói hợp lệ trước đó
//           bị bỏ: không phát lại được gói cũ đã bắt được.
// Một app tại một thời điểm: máy đang gửi là "app hiện tại" (SRC_WIFI). Máy khác dù đúng khoá là SRC_WIFI_KHAC:
//   LinkMux chỉ cho nó dừng khẩn / tắt tải / hỏi V cho tới khi app hiện tại im quá 500 ms.
// Giới hạn việc mỗi lần poll(): tối đa 4 gói, 8 dòng/gói, 3 ms — ngập gói không làm trễ vòng điều khiển.
// Cấu hình CHỈ qua USB, khi tải đang TẮT (fire_core.ino kiểm tra):
//   "H WIFI <tên_hex> <mật_khẩu_hex|-> <khoá>"   lưu NVS "fcwifi" rồi nối lại;  "H WIFI OFF" xoá, tắt Wi-Fi
// Trạng thái N giữ các trường cũ; sau lý do mất Wi-Fi và số lượt thử nối là
// tổng gói nhận hợp lệ, gói gửi thành công cục bộ, lỗi gửi, số lần mở cổng UDP.
// Tên mạng nội bộ: firecore.local (mDNS bật trong tác vụ sự kiện Wi-Fi, không chặn loop()).

#include <WiFi.h>
#include <atomic>
#include <esp_wifi.h>
#include <lwip/sockets.h>
#include <errno.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include "mbedtls/md.h"
#include "hil_node.h"
#include "link_mux.h"
#include "wifi_retry.h"

class WifiLink {
 public:
  static const uint16_t PORT = 4210;
  static const uint32_t PEER_TTL_MS = 3000;    // không nhận gói nào 3 s -> ngừng gửi ra Wi-Fi
  static const uint32_t FLUSH_MS = 10;         // gom các dòng tối đa 10 ms vào một gói
  static const int MAX_PACKETS = 4, MAX_LINES = 8;
  static const uint32_t POLL_BUDGET_MS = 3;
  bool enabled = false;
  uint32_t badPkt = 0, replayed = 0, oversize = 0, rxPackets = 0, txPackets = 0, txFail = 0, peerSwitches = 0;

  void begin() {
    Preferences p;
    p.begin("fcwifi", true);
    String ssid = p.getString("ssid", ""), pass = p.getString("pass", ""), key = p.getString("key", "");
    p.end();
    if (ssid.isEmpty() || !validKey(key.c_str())) { WiFi.mode(WIFI_OFF); return; }
    start(ssid.c_str(), pass.c_str(), key.c_str());
  }

  // Đọc tối đa MAX_PACKETS gói; gọi onLine(nguồn, dòng) cho từng dòng của gói hợp lệ.
  void poll(void (*onLine)(fc::LinkSrc, char*)) {
    if (!enabled) return;
    const uint32_t t0 = millis();
    const bool changed = linkChanged_.exchange(false);
    const int bits = WiFi.getStatusBits();
    const bool hasIp = (bits & STA_HAS_IP_BIT) != 0;
    if (changed || (!hasIp && udpFd_ >= 0)) {
      closeUdp();
      tRetry_ = t0 - 1000;  // cả khi mất và lấy lại IP giữa hai lần poll()
    }
    if (!(bits & STA_STARTED_BIT)) return;
    const auto action = stationRetry_.poll(t0, (bits & STA_CONNECTED_BIT) != 0, hasIp, changed);
    if (!hasIp) {
      if (action != fc::WifiStationRetry::WAIT) {
        ++staRetries_;
        if (action == fc::WifiStationRetry::RESTART_DHCP_LINK) WiFi.reconnect();
        else esp_wifi_connect();   // dùng cấu hình hiện tại, không ngắt một lần nối đang chạy
      }
      return;
    }
    if (udpFd_ < 0) {
      if ((uint32_t)(t0 - tRetry_) < 1000) return;
      tRetry_ = t0;
      if (!bindUdp()) return;
      lastEmptyMs_ = t0 - 1;
    }
    // Sau khi đã đọc hết, chỉ thăm socket rỗng một lần mỗi ms. Khi vẫn còn
    // dữ liệu thì poll kế tiếp được đọc ngay, trong ngân sách của vòng điều khiển.
    if (lastEmptyMs_ == t0) return;
    for (int k = 0; k < MAX_PACKETS && (uint32_t)(millis() - t0) < POLL_BUDGET_MS; ++k) {
      sockaddr_in from{};
      socklen_t fromLen = sizeof from;
      const int len = lwip_recvfrom(udpFd_, pkt_, sizeof pkt_, MSG_DONTWAIT, (sockaddr*)&from, &fromLen);
      if (len < 0) {
        const int error = errno;
        lastEmptyMs_ = t0;
        if (error != EWOULDBLOCK && error != EAGAIN && error != EINTR && error != ENOBUFS && error != ENOMEM) {
          closeUdp();
          tRetry_ = t0;
        }
        break;
      }
      if (len >= (int)sizeof pkt_) { ++oversize; continue; }
      if (!len) continue;
      pkt_[len] = 0;
      uint64_t seq = 0;
      char* p = open(pkt_, (size_t)len, seq);
      if (!p) { ++badPkt; continue; }
      const IPAddress ip(from.sin_addr.s_addr);
      const uint16_t port = ntohs(from.sin_port);
      const uint32_t now = millis();
      const bool same = peerPort_ && ip == peerIp_ && port == peerPort_;
      const bool idle = !peerPort_ || (uint32_t)(now - tPeer_) > fc::LinkMux::TAKEOVER_MS;
      fc::LinkSrc src = fc::SRC_WIFI_KHAC;
      if (same || idle) {
        if (seq > lastSeq_) {
          lastSeq_ = seq;
          if (!same) { peerIp_ = ip; peerPort_ = port; outLen_ = 0; urgent_ = false; ++peerSwitches; }
          tPeer_ = now;
          src = fc::SRC_WIFI;
          ++rxPackets;
        } else {
          // seq cũ (gói phát lại, hoặc máy mới có đồng hồ chậm): KHÔNG bỏ cả gói — vẫn xử lý ở quyền
          // SRC_WIFI_KHAC để A ESTOP / H OFF đã ký đúng luôn tới được xe; lệnh lái thì LinkMux bỏ.
          ++replayed;
        }
      }
      for (int lines = 0; *p && lines < MAX_LINES; ++lines) {
        char* nl = strchr(p, '\n');
        if (nl) *nl = 0;
        const size_t n = strlen(p);
        if (n && p[n - 1] == '\r') p[n - 1] = 0;
        if (*p) onLine(src, p);
        if (!nl) break;
        p = nl + 1;
      }
    }
  }

  bool hasPeer() const { return enabled && peerPort_ && (uint32_t)(millis() - tPeer_) < PEER_TTL_MS; }

  // Xếp các dòng gửi ra (đã có "*XX\n") vào gói; gói được ký và gửi ở flush().
  void queue(const char* b, int n) {
    if (n <= 0 || !hasPeer()) return;
    if (outLen_ && outLen_ + (size_t)n > sizeof out_) send();
    if (!outLen_) {
      outLen_ = (size_t)snprintf(out_, sizeof out_, "#0000000000000000 %llu ", (unsigned long long)++txSeq_);
      headLen_ = outLen_;
    }
    if (outLen_ + (size_t)n > sizeof out_) return;
    memcpy(out_ + outLen_, b, (size_t)n);
    outLen_ += (size_t)n;
    if (b[0] == 'V' || b[0] == 'K' || b[0] == 'E') urgent_ = true;
  }
  void flush(uint32_t now) {
    if (outLen_ > headLen_ && (urgent_ || (uint32_t)(now - tFlush_) >= FLUSH_MS)) { send(); tFlush_ = now; }
  }

  int status(char* buf, unsigned n, unsigned owner, uint32_t rejected) {
    const int st = !enabled ? 0 : ((WiFi.getStatusBits() & STA_HAS_IP_BIT) ? 2 : 1);
    const String ip = st == 2 ? WiFi.localIP().toString() : String("-");
    const int rssi = st == 2 ? WiFi.RSSI() : 0;
    return fc::HilNode::seal(buf, n, snprintf(buf, n, "N %d %s %d %u %d %lu %lu %u %lu %lu %lu %lu %lu", st, ip.c_str(), rssi, owner,
                                              hasPeer() ? 1 : 0, (unsigned long)(badPkt + replayed + oversize),
                                              (unsigned long)rejected, (unsigned)lastDisconnect_.load(),
                                              (unsigned long)staRetries_, (unsigned long)rxPackets, (unsigned long)txPackets,
                                              (unsigned long)txFail, (unsigned long)socketOpens_));
  }

  // line đã cắt "*XX". Trả về độ dài phản hồi (0 nếu không phải lệnh H WIFI). Gọi khi tải đang TẮT.
  int command(const char* line, char* reply, unsigned n) {
    if (!fc::LinkMux::word(line, "H WIFI")) return 0;
    char a[72] = "", b[132] = "", k[20] = "";
    bool ok = false;
    if (!strcmp(line, "H WIFI OFF")) {
      Preferences p;
      ok = p.begin("fcwifi", false) && p.clear();
      p.end();
      stop();
    } else if (sscanf(line, "H WIFI %71s %131s %19s", a, b, k) == 3 && validKey(k)) {
      char ssid[33], pass[64];
      if (unhex(a, ssid, sizeof ssid) >= 1 && unhex(b, pass, sizeof pass) >= 0) {
        Preferences p;
        ok = p.begin("fcwifi", false);
        if (ok) {
          p.clear();                    // không để cấu hình cũ lẫn với mới nếu ghi dở
          ok = p.putString("ssid", ssid) > 0 && (!pass[0] || p.putString("pass", pass) > 0) && p.putString("key", k) > 0;
          if (!ok) p.clear();
          p.end();
        }
        if (ok) start(ssid, pass, k);
        memset(pass, 0, sizeof pass);
      }
    }
    return fc::HilNode::seal(reply, n, snprintf(reply, n, "K WIFI %d", ok ? 1 : 0));
  }

 private:
  int udpFd_ = -1;
  fc::WifiStationRetry stationRetry_;
  IPAddress peerIp_;
  uint16_t peerPort_ = 0;
  uint32_t tPeer_ = 0, tFlush_ = 0, tRetry_ = 0, lastEmptyMs_ = 0;
  uint32_t staRetries_ = 0, socketOpens_ = 0;
  uint64_t lastSeq_ = 0, txSeq_ = 0;
  char key_[17] = "";
  char pkt_[700];
  char out_[1400];
  size_t outLen_ = 0, headLen_ = 0;
  bool urgent_ = false;
  static bool eventSet_;
  static std::atomic<uint8_t> lastDisconnect_;
  static std::atomic<bool> linkChanged_;

  void closeUdp() {
    if (udpFd_ >= 0) lwip_close(udpFd_);
    udpFd_ = -1;
    peerPort_ = 0;
    outLen_ = 0;
    urgent_ = false;
  }
  bool bindUdp() {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_port = htons(PORT);
    address.sin_addr.s_addr = htonl(INADDR_ANY);
    udpFd_ = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (udpFd_ < 0) return false;
    if (lwip_fcntl(udpFd_, F_SETFL, O_NONBLOCK) < 0 ||
        lwip_bind(udpFd_, (sockaddr*)&address, sizeof address) < 0) {
      closeUdp();
      return false;
    }
    ++socketOpens_;
    return true;
  }

  static void onGotIp(arduino_event_id_t, arduino_event_info_t info) {
    if (info.got_ip.ip_changed) linkChanged_.store(true);
    static bool mdns = false;            // chạy trong tác vụ sự kiện Wi-Fi, không phải loop()
    if (!mdns) mdns = MDNS.begin("firecore");
  }
  static void onDisconnect(arduino_event_id_t, arduino_event_info_t info) {
    linkChanged_.store(true);
    // Không ghi đè nguyên nhân bằng sự kiện rời mạng do chính lần thử nối lại tạo ra.
    const uint8_t reason = info.wifi_sta_disconnected.reason;
    if (reason != WIFI_REASON_ASSOC_LEAVE) lastDisconnect_.store(reason);
  }
  void start(const char* ssid, const char* pass, const char* key) {
    strlcpy(key_, key, sizeof key_);
    if (!eventSet_) {
      WiFi.onEvent(onGotIp, ARDUINO_EVENT_WIFI_STA_GOT_IP);
      WiFi.onEvent(onDisconnect, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
      WiFi.onEvent([](arduino_event_id_t) { linkChanged_.store(true); }, ARDUINO_EVENT_WIFI_STA_LOST_IP);
      eventSet_ = true;
    }
    closeUdp();
    stationRetry_.reset(millis());
    tRetry_ = millis() - 1000;
    staRetries_ = 0;
    lastDisconnect_.store(0);
    WiFi.persistent(false);  // mã cấu hình đã lưu trong Preferences, kết nối lại chỉ dùng RAM
    WiFi.disconnect(true);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);          // chế độ ngủ của modem thêm hàng trăm ms trễ cho mỗi lệnh
    WiFi.setAutoReconnect(false);   // loop() điều phối các lần thử lại
    WiFi.begin(ssid, pass);
    enabled = true;
    peerPort_ = 0; outLen_ = 0; lastSeq_ = 0;
  }
  void stop() {
    closeUdp();
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    enabled = false; peerPort_ = 0; outLen_ = 0; key_[0] = 0; lastSeq_ = 0;
  }
  bool mac16(const char* data, size_t n, char out[17]) const {
    uint8_t h[32];
    const mbedtls_md_info_t* md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!md || mbedtls_md_hmac(md, (const unsigned char*)key_, strlen(key_), (const unsigned char*)data, n, h) != 0)
      return false;
    static const char hx[] = "0123456789abcdef";
    for (int i = 0; i < 8; ++i) { out[2 * i] = hx[h[i] >> 4]; out[2 * i + 1] = hx[h[i] & 15]; }
    out[16] = 0;
    return true;
  }
  // Kiểm "#<mac16> <seq> ", trả về con trỏ tới phần dòng lệnh (nullptr nếu sai).
  char* open(char* p, size_t len, uint64_t& seq) const {
    if (!key_[0] || len < 21 || p[0] != '#' || p[17] != ' ') return nullptr;
    char want[17];
    if (!mac16(p + 18, len - 18, want)) return nullptr;
    uint8_t diff = 0;
    for (int i = 0; i < 16; ++i) {
      char c = p[1 + i];
      if (c >= 'A' && c <= 'F') c = (char)(c - 'A' + 'a');
      diff |= (uint8_t)(c ^ want[i]);
    }
    if (diff) return nullptr;
    char* end = nullptr;
    seq = strtoull(p + 18, &end, 10);
    if (end == p + 18 || *end != ' ' || !seq) return nullptr;
    return end + 1;
  }
  void send() {
    char m[17];
    if (outLen_ > headLen_ && mac16(out_ + 18, outLen_ - 18, m)) {
      memcpy(out_ + 1, m, 16);
      sockaddr_in to{};
      to.sin_family = AF_INET;
      to.sin_addr.s_addr = (uint32_t)peerIp_;
      to.sin_port = htons(peerPort_);
      const int sent = lwip_sendto(udpFd_, out_, outLen_, MSG_DONTWAIT, (sockaddr*)&to, sizeof to);
      if (sent == (int)outLen_) ++txPackets; else ++txFail;
    }
    outLen_ = 0;
    urgent_ = false;
  }
  static bool validKey(const char* k) {
    const size_t n = strlen(k);
    if (n < 8 || n > 16) return false;
    for (size_t i = 0; i < n; ++i)
      if (!((k[i] >= '0' && k[i] <= '9') || (k[i] >= 'a' && k[i] <= 'z') || (k[i] >= 'A' && k[i] <= 'Z'))) return false;
    return true;
  }
  static int hexv(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
  }
  // "-" = chuỗi rỗng (Wi-Fi không mật khẩu). Trả về số byte, -1 nếu sai.
  static int unhex(const char* h, char* out, size_t cap) {
    if (!strcmp(h, "-")) { out[0] = 0; return 0; }
    const size_t n = strlen(h);
    if (n % 2 || n / 2 >= cap) return -1;
    for (size_t i = 0; i < n / 2; ++i) {
      const int a = hexv(h[2 * i]), b = hexv(h[2 * i + 1]);
      if (a < 0 || b < 0 || (a == 0 && b == 0)) return -1;
      out[i] = (char)(a * 16 + b);
    }
    out[n / 2] = 0;
    return (int)(n / 2);
  }
};
bool WifiLink::eventSet_ = false;
std::atomic<uint8_t> WifiLink::lastDisconnect_{0};
std::atomic<bool> WifiLink::linkChanged_{false};
