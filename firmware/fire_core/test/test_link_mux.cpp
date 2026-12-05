// Kiểm thử link_mux.h trên PC: zig c++ -std=c++17 -I . test/test_link_mux.cpp -o tmp/test_link_mux.exe
#include <cstdio>
#include "link_mux.h"

static int dat = 0, hong = 0;
static void kiem(bool ok, const char* ten) {
  if (ok) { ++dat; std::printf("  DAT   %s\n", ten); } else { ++hong; std::printf("  HONG  %s\n", ten); }
}

int main() {
  using namespace fc;
  {
    LinkMux m;
    kiem(m.accept(SRC_WIFI, "V", 0), "V luon duoc nhan");
    kiem(m.accept(SRC_WIFI, "H MASK 1", 10), "chua co chu: nhan dong cau hinh (bat tay)");
    kiem(m.accept(SRC_WIFI, "S 1 2 3 1 0 0 0 0 1 50.0", 20) && m.owner == SRC_WIFI, "S dau tien -> Wi-Fi lam chu");
    kiem(!m.accept(SRC_USB, "S 1 2 3 1 0 0 0 0 1 50.0", 40), "USB gui S khi Wi-Fi dang lai -> bo");
    kiem(!m.accept(SRC_USB, "M 1 100 100 0 0 0", 45), "USB gui M khi khong phai chu -> bo");
    kiem(!m.accept(SRC_USB, "A AUTO", 46), "USB gui A AUTO khi khong phai chu -> bo");
    kiem(m.accept(SRC_USB, "A ESTOP", 50), "USB dung khan luon duoc nhan");
    kiem(m.accept(SRC_USB, "H OFF", 51), "USB tat tai luon duoc nhan");
    kiem(m.owner == SRC_WIFI, "dung khan khong doi chu");
    kiem(m.accept(SRC_WIFI, "M 2 120 120 0 0 0", 60), "chu Wi-Fi gui M duoc nhan");
    kiem(m.accept(SRC_WIFI, "S 1 2 3 1 0 0 0 0 1 50.0", 500), "chu tiep tuc gui S");
    kiem(!m.accept(SRC_USB, "S 1 2 3 1 0 0 0 0 1 50.0", 1000), "USB S sau 500 ms (chu im 500 ms) -> chua gianh duoc");
    kiem(m.accept(SRC_USB, "S 1 2 3 1 0 0 0 0 1 50.0", 1001) && m.owner == SRC_USB, "chu im > 500 ms -> USB gianh quyen");
    kiem(!m.accept(SRC_WIFI, "S 1 2 3 1 0 0 0 0 1 50.0", 1010), "Wi-Fi quay lai khi USB dang lai -> bo");
    kiem(m.rejected == 5, "dem dong bi bo = 5");
  }
  {
    LinkMux m;
    kiem(LinkMux::alwaysAllowed("A ESTOP"), "A ESTOP khop");
    kiem(!LinkMux::alwaysAllowed("A ESTOPX"), "A ESTOPX khong khop");
    kiem(!LinkMux::alwaysAllowed("H OFFSET 1"), "H OFFSET khong phai H OFF");
    kiem(!LinkMux::alwaysAllowed("VX"), "VX khong phai V");
    kiem(!m.accept(SRC_USB, "SX 1", 0) || m.owner == SRC_NONE, "SX khong phai dong S");
    kiem(m.accept(SRC_USB, "S 1 2 3 1 0 0 0 0 1 50.0", 4294967000u) && m.owner == SRC_USB, "gan tran millis");
    kiem(m.accept(SRC_USB, "S 1 2 3 1 0 0 0 0 1 50.0", 200u), "millis tran so van giu chu (cach 496 ms)");
    kiem(!m.accept(SRC_WIFI, "S 1 2 3 1 0 0 0 0 1 50.0", 300u), "sau tran so Wi-Fi khong gianh khi USB moi gui");
  }
  {
    LinkMux m;
    kiem(m.accept(SRC_WIFI, "S 1 2 3 1 0 0 0 0 1 50.0", 100) && m.owner == SRC_WIFI, "app Wi-Fi lam chu");
    kiem(!m.accept(SRC_WIFI_KHAC, "S 1 2 3 1 0 0 0 0 1 50.0", 120), "may Wi-Fi khac gui S -> bo");
    kiem(!m.accept(SRC_WIFI_KHAC, "H ON", 121), "may Wi-Fi khac bat tai -> bo");
    kiem(!m.accept(SRC_WIFI_KHAC, "A CLEAR", 122), "may Wi-Fi khac go dung khan -> bo");
    kiem(m.accept(SRC_WIFI_KHAC, "A ESTOP", 123), "may Wi-Fi khac van dung khan duoc");
    kiem(m.accept(SRC_WIFI_KHAC, "H OFF", 124), "may Wi-Fi khac van tat tai duoc");
    kiem(m.owner == SRC_WIFI, "chu khong doi");
  }
  {
    LinkMux m;   // chua co chu nao (vd. app hien tai moi bat tay, chua gui S)
    kiem(!m.accept(SRC_WIFI_KHAC, "S 1 2 3 1 0 0 0 0 1 50.0", 10) && m.owner == SRC_NONE, "chua co chu: may khac gui S van bi bo");
    kiem(!m.accept(SRC_WIFI_KHAC, "H ON", 11), "chua co chu: may khac bat tai van bi bo");
    kiem(!m.accept(SRC_WIFI_KHAC, "M 1 100 100 0 0 0", 12), "chua co chu: may khac lai van bi bo");
    kiem(m.accept(SRC_WIFI_KHAC, "A ESTOP", 13), "chua co chu: may khac dung khan duoc");
    kiem(m.accept(SRC_WIFI, "S 1 2 3 1 0 0 0 0 1 50.0", 5000) && m.owner == SRC_WIFI, "het han: app hien tai lam chu");
    kiem(!m.accept(SRC_WIFI_KHAC, "S 1 2 3 1 0 0 0 0 1 50.0", 9000), "chu im 4 s: may khac van khong gianh qua mux");
  }
  std::printf("\nKET QUA: %d dat, %d hong\n", dat, hong);
  return hong ? 1 : 0;
}
