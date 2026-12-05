#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cấu hình Wi-Fi cho ESP32 điều khiển — CHỈ QUA DÂY USB, làm một lần (firmware có wifi_link.h).

    .venv\\Scripts\\python cau_hinh_wifi_xe.py COM10        nối xe vào Wi-Fi (điểm phát điện thoại / router)
    .venv\\Scripts\\python cau_hinh_wifi_xe.py COM10 xem    xem xe đang ở mạng nào
    .venv\\Scripts\\python cau_hinh_wifi_xe.py COM10 tat    xoá Wi-Fi trên xe (về như bản cũ, chỉ USB)

- Bạn tự gõ tên và mật khẩu Wi-Fi. Mật khẩu chỉ đi qua dây USB vào chip, KHÔNG lưu trên máy tính.
- Một khoá ngẫu nhiên được tạo cho gói UDP (máy khác cùng Wi-Fi không gửi lệnh cho xe được).
  Khoá và địa chỉ lưu ở wifi_xe.json cạnh app; app chạy qua Wi-Fi bằng:  python app_dieu_khien.py --wifi
- Đóng app điều khiển trước (cổng COM chỉ một chương trình dùng được)."""
import getpass
import json
import os
import re
import secrets
import sys
import time

GOC = os.path.dirname(os.path.abspath(__file__))
TEP = os.path.join(GOC, "wifi_xe.json")
for s in (sys.stdout, sys.stderr):
    try:
        s.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass


def co_ma(s):
    x = 0
    for c in s.encode("ascii"):
        x ^= c
    return "%s*%02X\n" % (s, x)


def mo(cong):
    import serial
    sp = serial.Serial()
    sp.port, sp.baudrate, sp.timeout = cong, 115200, 0.1
    sp.dtr = sp.rts = False                 # không reset ESP32
    sp.open()
    time.sleep(0.3)
    sp.reset_input_buffer()
    return sp


def doc_dong(sp, giay, khop):
    het, dem = time.time() + giay, b""
    while time.time() < het:
        dem += sp.read(4096)
        while b"\n" in dem:
            d, dem = dem.split(b"\n", 1)
            d = d.decode("ascii", "replace").strip()
            if re.match(khop, d):
                return d
    return None


def cho_n(sp, giay):
    """Đợi dòng N (mỗi giây). Trả về dòng cuối cùng thấy được."""
    het, cuoi = time.time() + giay, None
    while time.time() < het:
        d = doc_dong(sp, 1.5, r"^N ")
        if d:
            cuoi = d
            p = d.split("*")[0].split()
            print("   Wi-Fi: %s" % {"0": "tắt", "1": "đang nối…", "2": "đã nối"}.get(p[1], p[1]) +
                  ("  IP %s  sóng %s dBm" % (p[2], p[3]) if p[1] == "2" else ""), flush=True)
            if p[1] == "2":
                return d
    return cuoi


def main():
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    cong, viec = sys.argv[1], (sys.argv[2] if len(sys.argv) > 2 else "noi")
    try:
        sp = mo(cong)
    except Exception as e:
        sys.exit("Không mở được %s: %s (đóng app điều khiển / Serial Monitor trước)" % (cong, e))
    sp.write(b"V\n")
    v = doc_dong(sp, 2, r"^V ")
    if not v:
        sys.exit("%s không trả lời như fire_core (chưa nạp firmware, sai cổng?)" % cong)
    print("Xe: %s" % v[2:])

    if viec == "xem":
        d = cho_n(sp, 4)
        print("   (không thấy dòng N: firmware chưa có Wi-Fi hoặc Wi-Fi đang tắt)" if not d else "")
        return
    if viec == "tat":
        sp.write(co_ma("H WIFI OFF").encode())
        k = doc_dong(sp, 3, r"^K WIFI ")
        print("Đã xoá Wi-Fi trên xe." if k and k.startswith("K WIFI 1") else "Xe không xác nhận (%s)" % k)
        return

    cfg = {}
    if os.path.exists(TEP):
        try:
            cfg = json.load(open(TEP, encoding="utf-8"))
        except Exception:
            cfg = {}
    khoa = cfg.get("khoa") if re.fullmatch(r"[A-Za-z0-9]{8,16}", cfg.get("khoa", "")) else secrets.token_hex(6)
    print("Nhập Wi-Fi mà xe sẽ vào (điểm phát điện thoại hoặc router, băng 2,4 GHz).")
    ten = input("  Tên Wi-Fi: ").strip()
    if not ten or len(ten.encode("utf-8")) > 32:
        sys.exit("Tên Wi-Fi rỗng hoặc dài quá 32 byte")
    mk = getpass.getpass("  Mật khẩu (không hiện khi gõ; Wi-Fi không mật khẩu thì Enter): ")
    if len(mk.encode("utf-8")) > 63:
        sys.exit("Mật khẩu dài quá 63 byte")
    lenh = "H WIFI %s %s %s" % (ten.encode("utf-8").hex(), mk.encode("utf-8").hex() or "-", khoa)
    mk = None
    sp.write(co_ma(lenh).encode())
    lenh = None
    k = doc_dong(sp, 3, r"^K WIFI ")
    if not k or not k.startswith("K WIFI 1"):
        sys.exit("Xe không nhận cấu hình (%s). Firmware có wifi_link.h chưa? App khác đang lái xe qua Wi-Fi?" % k)
    print("Xe đã lưu Wi-Fi, đang nối (tối đa 25 s)…")
    d = cho_n(sp, 25)
    ip = None
    if d and d.split()[1] == "2":
        ip = d.split()[2]
    cfg.update(khoa=khoa, dia_chi="firecore.local:4210", ip=ip, luc=time.strftime("%Y-%m-%d %H:%M:%S"))
    with open(TEP, "w", encoding="utf-8") as fh:
        json.dump(cfg, fh, ensure_ascii=False, indent=1)
    if ip:
        print("\nXONG. Xe ở %s (tên mạng firecore.local). Khoá đã lưu vào wifi_xe.json." % ip)
        print("Chạy app qua Wi-Fi:  .venv\\Scripts\\python app_dieu_khien.py --wifi --cua-so")
    else:
        print("\nXe chưa nối được Wi-Fi sau 25 s: kiểm tra tên/mật khẩu, điểm phát phải là 2,4 GHz. Khoá vẫn đã lưu.")


if __name__ == "__main__":
    main()
