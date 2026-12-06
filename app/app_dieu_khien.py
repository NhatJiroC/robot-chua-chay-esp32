#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""App dieu khien robot chua chay V2 — dung cho XE THAT (ESP32 fire_core.ino, FC_HIL=1).

Ban V1 chi XEM duoc: khong gui dong S nen firmware coi la mat lien lac sau 200 ms va
khong bao gio bat tai. Ban nay la cau noi day du giua nguoi van hanh va loi:

  ESP32 (cam bien that)  --R-->  app  --S-->  ESP32 (fire_core)   moi 20 ms
  bo nhan dien lua (UDP)  ------>  app  --C-->  ESP32               (tuy chon)
  tay cam / trinh duyet  ------>  app  --M-->  ESP32               (che do tay)
  ESP32  --O/P/K/V/E-->  app  -->  giao dien web + nhat ky

Moi quyet dinh chua chay van nam trong fire_core. App khong tu nghi ra so lieu:
cam bien that cu qua 300 ms thi bao loi cam bien cho loi (khong tu dien so gia).

KHOA AN TOAN (khong co nut nao tren giao dien go duoc):
  * Ban phim lai banh. Nut giu de moi ong tren giao dien co trong che do co nuoc khi xe dung yen.
  * Servo tay (them 12/11/2026) CHI tu tay cam: giu LB + can phai, nhom tai co servo, tai dang BAT, Thu cong.
    Kieu nhan-tha nhu cong cu cu (H PTAP / H TTAP, 1500 +-46..56 us): moi lenh ESP32 chi giu 200 ms, app
    gia han moi 50 ms khi con giu can; tha can / tha LB / mat lien lac -> servo ngat xung. Can phai chi
    tac dung truc lech nhieu hon. Pan giu goc (ho so da xac minh + --cho-pan) thi dung panRate trong dong M.
  * Bom tay bang LB + RB khi banh va servo dung yen. Mac dinh thu kho toi da 0,3 s, hai lan bat dau cach nhau 1 s.
    Khi bo V5.20 xac nhan co nuoc, giu nut bom hoac LB + RB de bom lien tuc toi khi tha.
    Tha nut de cat bom. Moi nhip can mot lan nhan moi.
  * Tai that mac dinh TAT (--tai tat). Muon bat phai chon --tai luc chay VA bam
    "Bat tai" tren giao dien (hoac A tren tay cam). Khong bao gio tu bat lai sau khi
    mat USB, ESP32 reset hay dung khan.
  * Servo de (pan) chi mo khi ho so ghi pan_control da xac minh VA co co --cho-pan.
  * Bom chi co trong --tai day-du; mac dinh chay kho (H DRY tu cau hinh, 300 ms).
  * Dung khan gui lap lai cho toi khi loi xac nhan ESTOP; kem H OFF.
  * Tai dang bat ma khong con ai giam sat (khong co trinh duyet hoi trang thai trong
    2 s va tay cam chua bat) -> dung khan.
  * Doi che do khong tu go dung khan: phai bam "Go dung khan" co y.

Chay:
    python app_dieu_khien.py --cong COM10                    (xe that, tai TAT, chi xem + cam bien)
    python app_dieu_khien.py --cong COM10 --tai motor        (cho phep banh)
    python app_dieu_khien.py --cong COM10 --tai day-du       (banh + servo + bom kho + coi)
    python app_dieu_khien.py --pc-core ..\\pc_core\\pc_core_visual.exe   (loi that tren PC, cam bien gia)
    python app_dieu_khien.py --gia-lap                       (khong can gi, de thu giao dien)
"""
import argparse
import collections
import hashlib
import hmac
import ipaddress
import json
import math
import os
import queue
import re
import secrets
import socket
import subprocess
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse, parse_qs

GOC = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, GOC)
from operator_input import GamepadSource, PanHoldControl, PumpPulseControl, deadzone  # noqa: E402
from nhan_dien_lua import BoNhanDien  # noqa: E402  (thuat toan nhan dien lua dung chung voi mo phong / phan train)
TRANG = os.path.join(GOC, "giao_dien")
PHIEN_BAN_APP = "APP_DIEU_KHIEN_V2.27"

# ── Bang ten, lay dung tu fire_core.h ──────────────────────────────────────────
TEN_TRANG_THAI = ["MANUAL", "IDLE", "SUSPECT", "ALIGN", "APPROACH", "AIM", "SPRAY", "REST", "ESTOP",
                  "DETOUR",   # firmware HIL V5.8+: đi vòng vật chắn (thêm cuối để giữ số cũ)
                  "SEARCH", "WAIT_CLEARANCE", "WATCH_CLEARANCE", "BACKOFF",
                  "PATROL"]   # firmware V5.28: không có lửa -> xoay thân nhìn quanh / đi tuần
ST_MANUAL, ST_SPRAY, ST_ESTOP, ST_DETOUR, ST_SEARCH = 0, 6, 8, 9, 10
TEN_LY_DO = [
    "NONE", "BOOT", "ESTOP", "ESTOP_CLEARED", "MODE_MANUAL", "MODE_AUTO",
    "EVIDENCE_1", "EVIDENCE_2", "EVIDENCE_LOST", "NO_EVIDENCE", "ALIGNED",
    "MISALIGNED", "IN_RANGE", "OUT_OF_RANGE", "SONAR_INVALID", "APPROACH_TIMEOUT",
    "PAN_LIMIT", "AIM_TIMEOUT", "PULSE_START", "PULSE_END", "REST_DONE",
    "EPISODE_DONE", "BUDGET_EMPTY", "MANUAL_TIMEOUT", "MANUAL_ARMED", "NO_PROGRESS",
    "TILT_LIMIT", "PATH_BLOCKED", "DETOUR_CLEAR", "DETOUR_DONE", "NEED_OPERATOR",
    "SMOKE_ONLY", "SMOKE_NO_FIRE", "DENSE_SMOKE",
    "OBSERVE_PAN", "VISUAL_REPEAT", "VISUAL_LIMIT", "CHECK_CLEARANCE",
    "RECHECK_EVIDENCE", "SPRAY_TARGET_LOST", "SONAR_RECOVERY",
    "FIRE_EXTINGUISHED", "SPRAY_CAMERA_LOST", "TOO_NEAR", "CHECK_TARGET",
    "PATROL_SPIN", "PATROL_DRIVE", "PATROL_WALL"]
BIT_CHAN = [
    ("Dừng khẩn", True), ("Chưa ở chế độ tự động", True), ("Chưa đủ số phương thức", True),
    ("Camera phủ quyết: nhìn đúng hướng, ảnh tốt, không thấy lửa", True),
    ("Chưa có khoảng cách siêu âm hợp lệ", True), ("Chưa vào tầm phun", True),
    ("Thân xe chưa căn hướng", True), ("Xe chưa hết trôi", True), ("Chưa ngắm trúng", True),
    ("Hết ngân sách bơm", True), ("Đang nghỉ giữa hai nhịp", True),
    ("MQ-2 chưa sấy xong", False), ("Không có ảnh còn hạn", False),
    ("Mất tay cầm hoặc cần chưa về trung tính", True),
    ("Mục tiêu ngoài tầm ngắm dọc", True),
    ("Khoảng hở phía trước chưa đủ cho thao tác đang xét", True),
    ("Xe đã dừng và cần người kiểm tra trước khi giao lại cho AUTO", True),
    ("Khói rất dày: xe không xoay tìm, cần người kiểm tra", True),
    ("Có khói, đã hết lượt dò mà camera chưa thấy lửa", True),
    ("Chưa hiệu chuẩn mốc camera–vòi • khóa bơm tự động", True),
    ("Xe ở gần hơn cự ly đã hiệu chuẩn cho vòi", True),
    ("AUTO chưa có tải bơm và chế độ có nước", True),
    # firmware V5.29: ảnh trôi NGƯỢC lệnh xoay (bánh trái/phải đổi chỗ, app gửi H MAP cũ) -> dừng, chờ người
    ("Bánh quay ngược lệnh xoay • kiểm tra swap trong hw_config.json", True)]
BIT_PHIEU = ["Hồng ngoại", "Khói MQ-2", "Camera", "Camera phủ quyết", "Có hướng", "Siêu âm hợp lệ"]
MQ_TRANG_THAI = {1: "đang làm nóng", 2: "đang lấy nền", 3: "sẵn sàng"}

# Nhom tai -> H MASK (actuators.h): 1 motor, 2 hai servo, 4 bom, 8 chi pan, 16 coi
NHOM_TAI = {
    "tat": (None, "Tải thật TẮT — chỉ đọc cảm biến và xem lõi"),
    "motor": (1, "Chỉ bánh (servo, bơm khoá)"),
    "motor-coi": (17, "Bánh + còi (servo, bơm khoá)"),
    "day-du": (23, "Bánh + hai servo + bơm + còi"),
}
HW_DEFAULT = {"swap": 0, "invL": 0, "invR": 0, "pwmmax": 200, "dry_ms": 300, "pan_enabled": 0,
              "pan_lim": 30.0, "tilt_lim": 15.0, "pan_sign": 1, "tilt_sign": 1, "pan_trim": 0.0, "tilt_trim": 0.0,
              # V2.24 (xe that 05/12): gat can phai sang trai thi de quay sang phai -> mac dinh dao chieu can ngang.
              # Dat "manual_pan_invert": false trong hardware_defaults (robot_profile.json) hoac hw_config.json de tra lai.
              "manual_pan_invert": True}
TOC_DO_TAY = 200

R_CU_S = 0.30          # dong R cu hon -> cam bien khong hop le (giong virtual_env.REAL_STALE_S)
O_MAT_S = 0.50         # khong co dong O -> coi nhu mat loi
UI_MAT_S = 2.0         # tai bat ma khong ai giam sat qua 2 s -> dung khan
WEB_LAI_HET_S = 0.30   # lenh lai tu trinh duyet het han (nguoi nha phim / mat mang)
CAM_TOI_DA_MS = 1000   # ket qua nhan dien cu hon -> bo
# V2.20 (video xe that 01/12/2026): IR khong con bi che toan bo cho toi khi camera xac nhan.
IR_GIU_SAU_CAMERA_S = 3.0   # sau lan camera xac nhan lua cuoi (luc chup), IR that duoc gui cho loi them chung nay
IR_CUA_SO_S = 1.0           # cua so xet IR chap chon
IR_BIEN_DO = 150            # mot lan doi chieu phai lon hon muc nay (ADC)
IR_SO_LAN_DAO = 2           # >= so lan doi chieu nay trong cua so: lua that chap chon (nang / den dung yen)
IR_NGUONG_BAT = 3500        # nhu robotConfig().flameOnAdc
IR_NGHI_ADC = 3000          # camera "nghi" + cam bien IR dung huong manh hon muc nay -> tinh nhu camera thay lua
# Module lua tren xe chi co 3 chan (DO, GND, VCC): ESP32 doc ngo ra SO cua LM393. Lua manh lam DO nam im o muc thap
# (vd 82) - khong chap chon - nen chi xet chap chon thi bi coi nhu nang. Kenh vua o muc "chua bao" (>= IR_CAO) trong
# IR_KHOI_PHAT_S gan day roi moi bao: co gi do vua XUAT HIEN -> gui so that. Bao lien tuc lau hon (nang chieu) -> giu lai.
IR_CAO = 3800
IR_KHOI_PHAT_S = 10.0
IR_GOC_BIEN = 17.5          # |huong| <= muc nay: cam bien GIUA (cam bien trai/phai dat -35 / +35 do)
# V2.25 / firmware V5.27 (05/12): "50 cm là đã trúng trọn" -> H SPRAY 40 50.
# V2.26 / firmware V5.28 (05/12, video 18:06 + 18:23): người dùng tính tầm bắn hiệu quả 46..60 cm -> H SPRAY 46 60.
# Đổi trong robot_profile.json: "spray_range_cm": {"min": 46, "max": 60} (10 <= min, min + 5 <= max <= 80).
TAM_PHUN_MAC_DINH = (46.0, 60.0)
# V2.26 / V5.28: nước rơi lệch trái tâm ảnh. Đo từ video 18:06 ở ~46 cm: x = -0.23, y = +0.03 (thang -1..1 của gói C,
# x dương = phải, y dương = trên). App gửi H AIM, lõi căn lửa vào điểm này; giao diện vẽ dấu "tâm vòi" màu cam.
# Đổi trong robot_profile.json: "aim_point": {"x": -0.23, "y": 0.03} (|x|, |y| <= 0.8).
TAM_VOI_MAC_DINH = (-0.23, 0.03)
# V2.26 / V5.28: không có lửa thì 0 đứng yên, 1 xoay thân nhìn quanh, 2 xoay nhìn + đi tuần (gặp tường lùi một chút rồi quay).
# Đổi trong robot_profile.json: "patrol_mode": 2.
TUAN_TRA_MAC_DINH = 2
NGUONG_GAN_MAC_DINH = (2500, 1000)   # H NEAR <adc> <ms> khi ho so chua co flame_sensors (so tam tu video 01/12)
CUA_SO_KHOI = 20       # trung vi 20 mau R (1 s): khoi phai giu hon nua giay moi tinh
NGUONG_KHOI_MV = 10
NGUONG_KHOI_DAY_MV = 120
SERVO_LECH_MIN_US, SERVO_LECH_MAX_US = 46, 56   # servo nhan-tha: 1500 +-46..56 us (firmware nhan 1444..1556)
BOM_TAY_S, BOM_TAY_NGHI_S = 0.3, 1.0            # bom tay: mot nhip toi da 0,3 s, nghi >= 1 s giua hai lan
BOM_MOI_CU_S, BOM_MOI_S = 6.0, 20.0


def dong_co_ma(s):
    """Them *XX (XOR moi byte truoc dau *) nhu giao thuc yeu cau. Dong 'V' gui tran."""
    if s == "V":
        return "V\n"
    x = 0
    for b in s.encode("ascii"):
        x ^= b
    return "%s*%02X\n" % (s, x)


def kiem_ma(s):
    """Tra ve phan noi dung neu ma kiem tra dung, nguoc lai None."""
    i = s.rfind("*")
    if i < 0 or len(s) - i != 3:
        return None
    than, ma = s[:i], s[i + 1:]
    x = 0
    for b in than.encode("ascii", "ignore"):
        x ^= b
    return than if "%02X" % x == ma.upper() else None


def doc_phien_ban(s):
    m = re.search(r"FIRE_CORE_HIL_V(\d+)\.(\d+)", s or "")
    return (int(m.group(1)), int(m.group(2))) if m else None


def mq_dung_duoc(r):
    """Giong sensor_dashboard.mq_usable.
    Firmware moi (mV): nen o day thang (chan ~0 V) la binh thuong voi module tren xe -> chi can san sang.
    Firmware cu (so ADC 11 dB): ADC sat dat khong chung nhan duoc khong khi sach."""
    if not r or r["mq_state"] != 3:
        return False
    if r.get("mv"):
        return 0 < r["mq_base"] < 3000
    return r["mq_raw"] >= 20 and r["mq"] >= 20 and 20 <= r["mq_base"] < 3845


def mq_lam_nong_con(r):
    """Giay lam nong con lai: firmware moi gui truc tiep; ban cu tinh tu dong ho ESP32."""
    if r["mq_state"] != 1:
        return 0
    return r["warm_s"] if r.get("mv") else max(0, 120 - r["t"] // 1000)


def doc_dong_r(p):
    """Giong sensor_dashboard.parse_real: tu choi goi R sai truoc khi thanh dau vao dieu khien."""
    if len(p) < 11:
        raise ValueError("thieu truong")
    r = dict(zip(("t", "L", "M", "R", "mq_raw", "mq", "mq_base", "mq_state", "sonar_ok"), map(int, p[1:10])))
    r["sonar"] = float(p[10])
    if len(p) == 16:
        raise ValueError("thieu do rong xung sieu am")
    if len(p) >= 17:
        long_pulse, width = int(p[15]), int(p[16])
        if (long_pulse not in (0, 1) or not 0 <= width <= 45000 or
                (long_pulse and (r["sonar_ok"] or not 36000 <= width <= 40000))):
            raise ValueError("xung sieu am khong hop le")
        r["sonar_ngoai_tam"], r["sonar_xung_us"] = bool(long_pulse), width
    # firmware 11/11/2026: them <mqMv> <mqAtt> <mqWarmS> <mqLost>; MQ-2 tinh bang mV tai GPIO35
    r["mv"] = len(p) >= 15 and p[11] == "1"
    if r["mv"]:
        r["att"], r["warm_s"], r["lost"] = int(p[12]), int(p[13]), p[14] == "1"
        if r["att"] not in (0, 11) or not 0 <= r["warm_s"] <= 600:
            raise ValueError("truong MQ-2 moi sai")
    if (r["t"] < 0 or any(not 0 <= r[k] <= 4095 for k in ("L", "M", "R", "mq_raw", "mq", "mq_base"))
            or r["mq_state"] not in (1, 2, 3) or r["sonar_ok"] not in (0, 1)
            or not math.isfinite(r["sonar"]) or (r["sonar_ok"] and r["sonar"] <= 0)):
        raise ValueError("gia tri ngoai khoang")
    return r


# ── Duong truyen ──────────────────────────────────────────────────────────────
class Duong:
    """Goc chung: mot luong doc dua tung dong vao hang doi; gui co khoa (hai luong
    cung ghi vao COM se tron byte va co the lam mat lenh dung khan)."""
    ten = "?"
    co_tai_that = False     # chi ESP32 that moi co dong P/R va lenh H
    gom_lenh = False

    def __init__(self):
        self.rx = queue.Queue(maxsize=2000)
        self.khoa_gui = threading.Lock()
        self.song = True
        self.noi_lai = False
        self.loi = ""

    def dua_vao(self, d):
        try:
            self.rx.put_nowait(d)
        except queue.Full:
            pass

    def gui(self, s, *kem):
        with self.khoa_gui:
            if not self.song:
                return False
            try:
                if kem and self.gom_lenh:
                    self._ghi("".join(dong_co_ma(d) for d in (s, *kem)).encode("ascii"))
                else:
                    for d in (s, *kem):
                        self._ghi(dong_co_ma(d).encode("ascii"))
                return True
            except Exception as e:
                self.hong(e)
                return False

    def hong(self, e):
        if self.song:
            self.song, self.loi = False, str(e)

    def dong(self):
        self.song = False


class DuongCom(Duong):
    co_tai_that = True

    def __init__(self, cong, baud=115200):
        super().__init__()
        import serial                                   # pyserial
        self.ten = cong
        # KHONG keo DTR/RTS: tren DevKit RTS noi EN, DTR noi IO0 -> se reset hoac vao che do nap.
        self.sp = serial.Serial()
        self.sp.port, self.sp.baudrate, self.sp.timeout = cong, baud, 0
        self.sp.write_timeout = 1.0
        self.sp.dtr = False
        self.sp.rts = False
        self.sp.open()
        self.sp.reset_input_buffer()
        threading.Thread(target=self._doc, daemon=True).start()

    def _ghi(self, b):
        if self.sp.write(b) != len(b):
            raise IOError("ghi COM khong du")

    def _doc(self):
        dem = b""
        while self.song:
            try:
                with self.khoa_gui:           # CP210x tren Windows treo neu doc/ghi chong nhau
                    k = self.sp.read(4096) if self.song else b""
            except Exception as e:
                self.hong(e)
                return
            if not k:
                time.sleep(0.004)
                continue
            dem += k
            while b"\n" in dem:
                d, dem = dem.split(b"\n", 1)
                self.dua_vao(d.decode("ascii", "replace").strip())
            if len(dem) > 4096:
                dem = b""

    def dong(self):
        super().dong()
        try:
            self.sp.close()
        except Exception:
            pass


TEP_WIFI_XE = os.path.join(GOC, "wifi_xe.json")   # khoa + dia chi, do cau_hinh_wifi_xe.py tao (KHONG co mat khau)
CONG_UDP_XE = 4210                                 # wifi_link.h WifiLink::PORT
IM_LANG_WIFI_S = 2.0                               # khong nhan goi nao 2 s -> coi nhu mat duong truyen


def goi_udp(khoa, seq, than):
    """'#<mac16> <seq> <than>': mac16 = 16 hex dau cua HMAC-SHA256(khoa, '<seq> <than>'). Khoa khong bao gio duoc gui."""
    ky = b"%d " % seq + than
    return b"#" + hmac.new(khoa, ky, hashlib.sha256).hexdigest()[:16].encode() + b" " + ky


def mo_goi_udp(khoa, d):
    """Tra ve (seq, than) neu goi dung chu ky, None neu sai."""
    if len(d) < 21 or d[:1] != b"#" or d[17:18] != b" ":
        return None
    ky = d[18:]
    if not hmac.compare_digest(d[1:17].lower(), hmac.new(khoa, ky, hashlib.sha256).hexdigest()[:16].encode()):
        return None
    seq, _, than = ky.partition(b" ")
    return (int(seq), than) if seq.isdigit() and int(seq) > 0 else None


class DuongUdp(Duong):
    """ESP32 chinh qua Wi-Fi (UDP, fire_core/wifi_link.h): cung cac dong lenh co ma *XX nhu COM.
    Moi goi ky HMAC (goi_udp) va mang seq tang dan (mili-giay) de xe bo goi cu bi phat lai.
    Goi sai chu ky hoac khong tu dung dia chi:cong cua xe bi bo. UDP khong bao loi khi mat song,
    nen im lang IM_LANG_WIFI_S giay = mat duong truyen (app tat tai va thu noi lai, nhu rut USB)."""
    co_tai_that = True
    gom_lenh = True   # WifiLink nhận tối đa 8 dòng/gói; một nhịp lái dùng tối đa 4 dòng.

    def __init__(self, dich, khoa):
        super().__init__()
        host, _, cong = dich.rpartition(":") if dich.count(":") == 1 else (dich, "", "")
        host = host or dich
        self.addr = (socket.gethostbyname(host), int(cong or CONG_UDP_XE))
        self.khoa = khoa.encode("ascii")
        self.seq = 0
        self.ten = "Wi-Fi %s" % (host if host == self.addr[0] else "%s (%s)" % (host, self.addr[0]))
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if hasattr(socket, "SIO_UDP_CONNRESET"):      # Windows: dung bao loi gia khi xe chua mo cong
            self.s.ioctl(socket.SIO_UDP_CONNRESET, False)
        self.s.bind(("0.0.0.0", 0))
        self.s.settimeout(0.2)
        self.t_nhan, self.goi_sai, self.goi_cu, self.seq_nhan = 0.0, 0, 0, 0
        threading.Thread(target=self._doc, daemon=True).start()

    def _ghi(self, b):                                 # goi duoi khoa_gui: seq tang dan khong trung
        self.seq = max(self.seq + 1, time.time_ns() // 1_000_000)
        self.s.sendto(goi_udp(self.khoa, self.seq, b), self.addr)

    def _doc(self):
        while self.song:
            try:
                d, nguon = self.s.recvfrom(4096)
            except socket.timeout:
                d = None
            except OSError as e:
                if not self.song:
                    return
                if getattr(e, "winerror", None) == 10054:
                    d = None
                else:
                    self.hong(e)
                    return
            now = time.time()
            if d is not None:
                mo = mo_goi_udp(self.khoa, d) if nguon == self.addr else None
                if mo is None:
                    self.goi_sai += 1
                elif mo[0] <= self.seq_nhan:
                    self.goi_cu += 1                 # gói cũ bị phát lại (vd. dòng P hw=0 cũ): bỏ
                else:
                    # ESP32 khởi động lại thì seq của nó về 1 -> gói bị bỏ -> im lặng 2 s -> nối lại phiên mới
                    self.seq_nhan = mo[0]
                    self.t_nhan = now
                    for dong in mo[1].split(b"\n"):
                        dong = dong.decode("ascii", "replace").strip()
                        if dong:
                            self.dua_vao(dong)
            if self.t_nhan and now - self.t_nhan > IM_LANG_WIFI_S:
                self.hong("không nhận được gì qua Wi-Fi %.1f s" % (now - self.t_nhan))
                return

    def dong(self):
        super().dong()
        try:
            self.s.close()
        except Exception:
            pass


TIM_XE_CHO_S = 1.5        # thoi gian cho xe tra loi khi do tim tren mang Wi-Fi
NHUONG_PHIEN_S = 0.6      # > LinkMux::TAKEOVER_MS (500 ms): xe nhan socket moi cua app lam "app hien tai"


def mang_cuc_bo():
    """IPv4 cua may nay tren cac mang rieng (10/8, 172.16/12, 192.168/16); bo loopback, 169.254 va trung lap.
    Diem phat Android doi dai dia chi moi lan bat lai (vd 10.A.B.x -> 10.C.D.x), nen phai hoi lai moi lan."""
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ips.add(info[4][0])
    except OSError:
        pass
    try:                                               # IP cua duong ra mac dinh (khong gui goi nao)
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("10.255.255.255", 1))
            ips.add(s.getsockname()[0])
        finally:
            s.close()
    except OSError:
        pass
    ra = []
    for ip in sorted(ips):
        try:
            a = ipaddress.IPv4Address(ip)
        except ValueError:
            continue
        if a.is_private and not a.is_loopback and not a.is_link_local:
            ra.append(ip)
    return ra


def dich_do_tim(goi_y=(), may=None):
    """Thu tu hoi: IP goi y (lan truoc) -> broadcast tung mang /24 -> moi may trong cac /24 do (tru chinh may nay)."""
    may = mang_cuc_bo() if may is None else may
    ds, mang = [], []
    for ip in goi_y:
        if ip and ip not in ds:
            ds.append(ip)
    for ip in may:
        net = ipaddress.IPv4Network("%s/24" % ip, strict=False)
        mang.append((ip, net))
        b = str(net.broadcast_address)
        if b not in ds:
            ds.append(b)
    for ip, net in mang:
        for h in net.hosts():
            h = str(h)
            if h != ip and h not in ds:
                ds.append(h)
    return ds


def tim_xe_wifi(khoa, cong=CONG_UDP_XE, goi_y=(), may=None, cho_s=TIM_XE_CHO_S):
    """Tim ESP32 chinh tren mang Wi-Fi hien tai khi ten firecore.local khong phan giai duoc.
    Gui cau hoi phien ban 'V' co chu ky HMAC cua xe (chi doc, khong dung tai) toi IP goi y, broadcast va
    moi may trong cac mang /24 cua may nay; chi goi tra loi dung chu ky + 'V FIRE_CORE...' duoc nhan,
    nen may khac cung Wi-Fi khong gia mao duoc. Tra ve IP xe hoac None.
    Xe chi tra loi 'app hien tai': neu mot app khac dang lai xe thi khong tim duoc (giu IP cu)."""
    khoa_b = khoa.encode("ascii") if isinstance(khoa, str) else khoa
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            s.ioctl(socket.SIO_UDP_CONNRESET, False)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        s.bind(("0.0.0.0", 0))
        s.settimeout(0.05)
        goi = goi_udp(khoa_b, time.time_ns() // 1_000_000, b"V\n")   # cung mot seq: xe chi nhan goi dau
        ds = dich_do_tim(goi_y, may)
        het = time.time() + cho_s
        i = 0
        while time.time() < het:
            for _ in range(32):                           # gui tung dot, xen ke voi doc tra loi
                if i >= len(ds):
                    break
                try:
                    s.sendto(goi, (ds[i], int(cong)))
                except OSError:
                    pass
                i += 1
            try:
                d, nguon = s.recvfrom(4096)
            except (socket.timeout, OSError):
                continue
            mo = mo_goi_udp(khoa_b, d)
            if mo and any(x.strip().startswith(b"V FIRE_CORE") for x in mo[1].split(b"\n")):
                time.sleep(NHUONG_PHIEN_S)           # de socket that cua app duoc xe nhan ngay
                return nguon[0]
        return None
    finally:
        s.close()


def luu_wifi_xe(tep=None, **cap_nhat):
    """Ghi de mot so truong cua wifi_xe.json (vd ip, camera_url), giu nguyen khoa va cac truong khac."""
    tep = tep or TEP_WIFI_XE
    try:
        with open(tep, encoding="utf-8") as fh:
            cfg = json.load(fh)
    except Exception:
        cfg = {}
    cfg.update(cap_nhat)
    cfg["luc"] = time.strftime("%Y-%m-%d %H:%M:%S")
    tam = tep + ".tmp"
    with open(tam, "w", encoding="utf-8") as fh:
        json.dump(cfg, fh, ensure_ascii=False, indent=2)
    os.replace(tam, tep)


def la_camera(ip, cong=80, cho_s=0.6):
    """True neu http://ip:cong/status la trang trang thai ESP32-CAM cua du an (camera_test.ino: co
    'camera_ok' va 'sensor_pid'). Chi doc trang trang thai o cong 80, khong cham luong anh o cong 81."""
    d = b""
    try:
        with socket.create_connection((ip, cong), timeout=cho_s) as s:
            s.settimeout(cho_s)
            s.sendall(b"GET /status HTTP/1.0\r\nHost: %s\r\n\r\n" % ip.encode("ascii"))
            while len(d) < 8192:
                k = s.recv(2048)
                if not k:
                    break
                d += k
                if b'"camera_ok"' in d and b'"sensor_pid"' in d:
                    return True
    except (OSError, ValueError):
        return False
    return b'"camera_ok"' in d and b'"sensor_pid"' in d


def tim_camera_wifi(goi_y=(), may=None, cong=80, cho_s=3.0):
    """Tim ESP32-CAM tren cac mang /24 cua may nay (song song, toi da cho_s giay). Tra ve IP hoac None."""
    import concurrent.futures
    for ip in goi_y:
        if ip and la_camera(ip, cong):
            return ip
    ds = [ip for ip in dich_do_tim((), may) if not ip.endswith(".255")]
    ex = concurrent.futures.ThreadPoolExecutor(max_workers=64)
    try:
        viec = {ex.submit(la_camera, ip, cong, 0.5): ip for ip in ds}
        try:
            for f in concurrent.futures.as_completed(viec, timeout=cho_s):
                if f.result():
                    return viec[f]
        except concurrent.futures.TimeoutError:
            pass
        return None
    finally:
        ex.shutdown(wait=False, cancel_futures=True)


def kiem_camera_wifi(cfg, luu=None, tim=None, kiem=None):
    """Luc mo app qua Wi-Fi: dia chi camera trong wifi_xe.json con tra loi thi giu; khong thi do tim
    ESP32-CAM tren mang, ghi dia chi moi (luu) va dung no. Khong tim thay thi giu dia chi cu."""
    tim, kiem = tim or tim_camera_wifi, kiem or la_camera
    url = cfg.get("camera_url") or "http://esp32cam.local:81/stream"
    host = urlparse(url).hostname or ""
    try:
        ip = socket.gethostbyname(host) if host else ""
    except OSError:
        ip = ""
    if ip and kiem(ip):
        return url
    print(" Camera: %s khong tra loi, dang do tim ESP32-CAM tren Wi-Fi ..." % (host or url), flush=True)
    moi = tim(goi_y=[ip] if ip else [])
    if not moi:
        print(" Camera: chua tim thay (camera co dien chua?), tam dung dia chi cu.", flush=True)
        return url
    url_moi = "http://%s:81/stream" % moi
    if luu:
        try:
            luu(url_moi)
        except OSError:
            pass
    print(" Camera: tim thay %s (da ghi vao wifi_xe.json)" % url_moi, flush=True)
    return url_moi


def tao_duong_wifi(dich, khoa, ip_du_phong="", luu=None, tim=None, do_tim=True):
    """Ham tao DuongUdp cho vong noi lai.
    do_tim (che do wifi_xe.json): dia chi trong tep chi la GOI Y. Diem phat dien thoai doi dai dia chi moi lan
    bat lai va thuong khong phan giai ten .local, nen moi lan noi: hoi xe o dia chi goi y / IP lan truoc truoc,
    khong tra loi thi do tim ca mang (tim_xe_wifi); thay thi ghi IP moi (luu) va dung no; khong thay thi
    thu dia chi cu nhu V2.20. do_tim=False (dia chi go tay --wifi IP:cong): dung dung dia chi do."""
    host, _, cong = dich.rpartition(":") if dich.count(":") == 1 else (dich, "", "")
    host, cong = host or dich, cong or str(CONG_UDP_XE)
    nho = {"ip": ip_du_phong}
    tim = tim or tim_xe_wifi

    def tao():
        if not do_tim:
            try:
                return DuongUdp(dich, khoa)
            except socket.gaierror:
                if not nho["ip"]:
                    raise
                return DuongUdp("%s:%s" % (nho["ip"], cong), khoa)
        try:
            ip_ten = socket.gethostbyname(host)
        except OSError:
            ip_ten = ""
        goi_y = []
        for x in (ip_ten, nho["ip"]):
            if x and x not in goi_y:
                goi_y.append(x)
        ip = tim(khoa, int(cong), goi_y=goi_y)
        if ip:
            if ip != nho["ip"] and luu:
                try:
                    luu(ip)
                except OSError:
                    pass
            nho["ip"] = ip
            return DuongUdp("%s:%s" % (ip, cong), khoa)
        if ip_ten:
            return DuongUdp("%s:%s" % (ip_ten, cong), khoa)
        if nho["ip"]:
            return DuongUdp("%s:%s" % (nho["ip"], cong), khoa)
        raise OSError("không tìm thấy xe trên Wi-Fi (xe có điện chưa? máy này có cùng Wi-Fi với xe không?)")
    return tao


def la_ip(s):
    try:
        ipaddress.IPv4Address(s)
        return True
    except ValueError:
        return False


def doc_wifi_xe():
    try:
        with open(TEP_WIFI_XE, encoding="utf-8") as fh:
            return json.load(fh)
    except Exception:
        return {}


class DuongPcCore(Duong):
    """fire_core chay tren PC (pc_core.exe) qua stdin/stdout. Khong co tai that."""

    def __init__(self, exe):
        super().__init__()
        self.ten = "pc_core"
        self.p = subprocess.Popen([exe], stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        threading.Thread(target=self._doc, daemon=True).start()

    def _ghi(self, b):
        self.p.stdin.write(b)
        self.p.stdin.flush()

    def _doc(self):
        for d in self.p.stdout:
            self.dua_vao(d.decode("ascii", "replace").strip())
        self.hong("pc_core da thoat")

    def dong(self):
        super().dong()
        try:
            self.p.stdin.close()
            self.p.terminate()
        except Exception:
            pass


class DuongGiaLap(Duong):
    """Khong co phan cung: bat chuoc giao thuc ESP32 HIL de thu toan bo giao dien,
    ke ca bat/tat tai, dong P, dong R va mat lien lac. KHONG phai mo phong loi that."""
    co_tai_that = True
    firmware = "FIRE_CORE_HIL_V5.29"

    def __init__(self):
        super().__init__()
        self.ten = "giả lập"
        self.t0 = time.time() - 108     # nhu ESP32 da chay 108 s: MQ-2 con 12 s lam nong, dem nguoc khop firmware
        self.che_do, self.estop, self.hw, self.mask = 0, False, False, 7
        self.pan_pin, self.tilt_pin = 13, 14
        self.sens_ms, self.tS, self.tM, self.LR, self.armed = 0, 0.0, 0.0, (0, 0), False
        self.ns, self.bom_tong, self.t_auto = 20000, 0, 0.0
        self.lua = False
        self.tap = {"PTAP": (0, 0.0), "TTAP": (0, 0.0)}   # servo nhan-tha: (xung us, het han)
        self.bom_tay, self.t_bom_tay = False, 0.0
        self.wet = self.mount = False
        self.near = None
        self.spray = (46.0, 60.0)        # V5.28 robotConfig: tầm phun 46..60 cm, vòi cố định (cờ 512)
        self.aim, self.patrol = (-0.23, 0.03), 2   # V5.28: H AIM, H PATROL
        self.dry_ms = 300
        threading.Thread(target=self._chay, daemon=True).start()
        self.dua_vao("V " + self.firmware + " boot reset=POWERON")

    def _ghi(self, b):
        s = b.decode("ascii").strip()
        if s == "V":
            return self.dua_vao("V " + self.firmware)
        than = kiem_ma(s)
        if than is None:
            return
        p = than.split()
        now = time.time()
        if p[0] == "S":
            self.tS = now
            self.lua = getattr(self, "gia_lua", False)
        elif p[0] == "M":
            self.tM = now
            L, R = int(p[2]), int(p[3])
            bom = len(p) > 6 and p[6] != "0"
            if L == 0 and R == 0 and not bom:
                self.armed = True
            self.LR = (L, R) if self.armed else (0, 0)
            if bom and self.armed and not self.bom_tay:
                self.t_bom_tay = now                       # dau nhip de tinh gioi han kho/co nuoc
            self.bom_tay = bool(bom and self.armed)
        elif p[0] == "A":
            w, ok = p[1], True
            if w == "ESTOP":
                self.estop, self.hw = True, False      # firmware 12/11: dừng khẩn chốt tải tắt
            elif w == "CLEAR":
                self.estop, self.che_do = False, 0
            elif w in ("AUTO", "MANUAL"):
                ok = not self.estop
                if ok:
                    self.che_do, self.t_auto, self.armed = (1 if w == "AUTO" else 0), now, False
            elif w == "REFILL":
                ok = self.che_do == 0
                if ok:
                    self.ns = 20000
            self.dua_vao(dong_co_ma("K %s %d" % (w, ok)).strip())
        elif p[0] == "H":
            w = p[1] if len(p) > 1 else "?"
            if w == "SENS":
                if len(p) > 2 and p[2] == "BASE":
                    self.t_nen = now           # gia lap: lay nen 5 s
                    return self.dua_vao(dong_co_ma("K HSENSBASE %d" % int(now - self.t0 >= 120)).strip())
                self.sens_ms = int(p[2]) if len(p) > 2 and p[2].isdigit() else 0
                return self.dua_vao(dong_co_ma("K HSENS 1").strip())
            ok = True
            if w == "ON":
                self.hw = True
            elif w == "OFF":
                self.hw = False
            elif w == "MASK":
                self.hw, self.mask = False, int(p[2])
            elif w == "PINS":
                ok = not self.hw and p[2:] in (["13", "14"], ["14", "13"])
                if ok:
                    self.pan_pin, self.tilt_pin = map(int, p[2:])
            elif w == "WATER":
                ok = not self.hw and not self.che_do and not self.estop and p[2:] in (["0"], ["1"])
                if ok:
                    self.wet = p[2] == "1"
                    self.dry_ms = 0 if self.wet else 300
            elif w == "DRY":
                self.dry_ms = int(p[2])
            elif w == "MOUNT":
                ok = not self.hw and not self.che_do and not self.estop
                if ok:
                    self.mount = p[2:] != ["OFF"]
            elif w == "NEAR":
                # giong hil_node.h nearCommand (V5.23): tai TAT, Thu cong, 0..4095 va 0..5000 ms
                ok = (not self.hw and not self.che_do and not self.estop and len(p) == 4
                      and p[2].isdigit() and p[3].isdigit() and int(p[2]) <= 4095 and int(p[3]) <= 5000)
                if ok:
                    self.near = (int(p[2]), int(p[3]))
            elif w == "SPRAY":
                # giong hil_node.h sprayCommand (V5.27): tai TAT, Thu cong, 10 <= min, min + 5 <= max <= 80
                try:
                    lo, hi = float(p[2]), float(p[3])
                    ok = (len(p) == 4 and not self.hw and not self.che_do and not self.estop
                          and lo >= 10 and lo + 5 <= hi <= 80)
                except (IndexError, ValueError):
                    ok = False
                if ok:
                    self.spray, self.mount = (lo, hi), False
            elif w == "AIM":
                # giong hil_node.h aimCommand (V5.28): tai TAT, Thu cong, |x|, |y| <= 0.8
                try:
                    x, y = float(p[2]), float(p[3])
                    ok = (len(p) == 4 and not self.hw and not self.che_do and not self.estop
                          and abs(x) <= 0.8 and abs(y) <= 0.8)
                except (IndexError, ValueError):
                    ok = False
                if ok:
                    self.aim = (x, y)
            elif w == "PATROL":
                # giong hil_node.h patrolCommand (V5.28): Thu cong, 0..2
                ok = len(p) == 3 and not self.che_do and not self.estop and p[2] in ("0", "1", "2")
                if ok:
                    self.patrol = int(p[2])
            elif w in ("PTAP", "TTAP") and len(p) > 3:
                # giong actuators.h: 0 0 ngat; khac thi chi khi tai BAT, Thu cong, nhom co servo, 1444..1556 us, <=200 ms
                us, ms = int(p[2]), int(p[3])
                if us == 0 and ms == 0:
                    self.tap[w] = (0, 0.0)
                else:
                    ok = (self.hw and self.che_do == 0 and not self.estop and bool(self.mask & (10 if w == "PTAP" else 2))
                          and 1444 <= us <= 1556 and 20 <= ms <= 200)
                    if ok:
                        self.tap[w] = (us, now + ms / 1000)
            self.dua_vao(dong_co_ma("K H%s %d" % (w, ok)).strip())

    def _chay(self):
        tO = tP = tR = 0.0
        while self.song:
            time.sleep(0.01)
            now = time.time()
            t = now - self.t0
            link = now - self.tS <= 0.2
            if self.hw and not link:
                self.hw = False                     # firmware 12/11: mất S > 200 ms chốt tải tắt
                self.dua_vao(dong_co_ma("E link tai tat sau %d ms khong co S" % int((now - self.tS) * 1000)).strip())
            if now - tO >= 0.02:
                tO = now
                L = R = pump = 0
                tt, ly_do, votes, flags, block = 0, 4, 0, 0, (1 << 1)
                if self.estop:
                    tt, ly_do, block = 8, 2, 1
                elif self.che_do == 0:
                    if now - self.tM > 0.5:
                        self.armed, self.LR, self.bom_tay = False, (0, 0), False
                    L, R = self.LR
                    block = (1 << 1) | (0 if self.armed else 1 << 13)
                    if self.bom_tay and (self.wet or now - self.t_bom_tay < self.dry_ms/1000 and self.ns > 0):
                        pump = 1
                        if not self.wet:
                            self.ns = max(0, self.ns - 20)
                elif not self.lua:
                    tt, ly_do, block = 1, 9, (1 << 2)
                else:
                    pha = (now - self.t_auto) % 20
                    bang = [(3, 2, 7, 2, 1 | 4 | 16, (1 << 5) | (1 << 6)), (6, 4, 10, 2, 1 | 4 | 16 | 32, (1 << 5)),
                            (10, 5, 12, 3, 1 | 2 | 4 | 16 | 32, (1 << 8)), (12, 6, 18, 3, 1 | 2 | 16 | 32, 0),
                            (20, 7, 19, 2, 1 | 2 | 16 | 32, (1 << 10))]
                    for han, *v in bang:
                        if pha < han:
                            tt, ly_do, votes, flags, block = v
                            break
                    if tt == 4:
                        L = R = 90
                    if tt == ST_SPRAY and not self.mount:
                        tt, ly_do, block = 5, 12, 1 << 19
                    elif tt == ST_SPRAY and not (self.hw and link and self.wet and (self.mask & 6) == 6):
                        tt, ly_do, block = 5, 12, 1 << 21
                    elif tt == ST_SPRAY and (self.wet or self.ns > 0):
                        pump = 1
                flags |= (64 if self.mount else 0) | (384 if self.wet else 0) |                     (512 if (doc_phien_ban(self.firmware) or (0, 0)) >= (5, 27) else 0)
                hw_on = self.hw and link and not self.estop
                if hw_on and pump and self.mask & 4:
                    self.bom_tong += 20
                self.outA = L if hw_on and self.mask & 1 else 0
                self.outB = R if hw_on and self.mask & 1 else 0
                self.pumpOut = 1 if hw_on and pump and self.mask & 4 else 0
                # sector giong fire_core.h: -1 khong co lua, 0 trai, 1 giua, 2 phai
                self.dua_vao(dong_co_ma("O %d %d %d %.1f %.1f %d %d %d %d %d %d %d %d %d 3 1 0" % (
                    int(t * 1000), L, R, 0.0, -10.0, pump, tt, ly_do, votes, flags, 1 if self.lua and flags & 1 else -1, block,
                    120 if self.lua else -1, 0xFFFFFFFF if self.wet else self.ns)).strip())
            if now - tP >= 0.1:
                tP = now
                xung = [0, 0]
                for i, w in enumerate(("PTAP", "TTAP")):
                    us, het = self.tap[w]
                    if us and (now >= het or not self.hw or not link or self.estop or self.che_do != 0 or
                               getattr(self, "pumpOut", 0)):
                        self.tap[w] = (0, 0.0)       # het han 200 ms / tat tai / dung khan / Tu dong / dang bom
                    xung[i] = self.tap[w][0]
                self.dua_vao(dong_co_ma("P %d %d %d %d %d %d %d %d %d - %d 1 %d %d 0 0 0" % (
                    int(t * 1000), int(self.hw), int(link), getattr(self, "outA", 0), getattr(self, "outB", 0),
                    xung[0], xung[1], getattr(self, "pumpOut", 0), self.bom_tong, self.mask,
                    self.pan_pin, self.tilt_pin)).strip())
            if self.sens_ms and now - tR >= self.sens_ms / 1000:
                tR = now
                nong = t < 120         # giong MQ2_WARMUP_MS cua firmware
                lay_nen = now - getattr(self, "t_nen", -99) < 5
                co = getattr(self, "gia_lua", False)
                mq = 140 + (300 if co else 0) + int(4 * math.sin(t * 1.7))    # mV tai GPIO35, giong xe that
                st = 1 if nong else (2 if lay_nen else 3)
                self.dua_vao(dong_co_ma("R %d %d %d %d %d %d %d %d 1 %.1f 1 0 %d 0" % (
                    int(t * 1000), 4095, 1400 if co else 4095 - int(20 * abs(math.sin(t))), 4095, mq, mq,
                    0 if nong else 140, st, 35.0 if co else 120.0 + 3 * math.sin(t / 3),
                    max(0, int(120 - t)) if nong else 0)).strip())


# ── Tay cam ───────────────────────────────────────────────────────────────────
class TayCam:
    """Quy tac (so_do_he_thong/HOAT_DONG_COT_LOI.md muc 6): A bat lai tay (can va LB phai o tam), GIU LB moi lai,
    tha LB hoac tha can la banh ve 0, B dung khan. Mat tay cam khi dang bat -> dung khan.
    Y/X doi cap toc do. Chay trong luong rieng; app chi doc ket qua."""
    CAP = [0.45, 0.70, 1.0]

    def __init__(self, chi_so=0, toc_do=TOC_DO_TAY):
        self.chi_so = chi_so
        self.toc_do = max(1, min(255, toc_do))
        self.pwm_khoi_dong = min(75, self.toc_do)  # Mốc thử cho motor TT, điều chỉnh sau khi đo trên xe.
        self.co, self.ten = False, "không có"
        self.truc = [0.0, 0.0]
        self.phai = [0.0, 0.0]            # can phai: ngang = de (pan), doc = servo tren (tilt)
        self.rb = False                   # RB: mot nhip bom ngan
        self.nut = {"A": False, "B": False, "X": False, "Y": False, "RB": False}   # chi de giao dien ve nut dang nhan
        self.giu = False
        self.cap = 1
        self.luc_doc = 0.0
        self.su_kien = queue.Queue()      # "BAT", "DUNG", "MAT"
        threading.Thread(target=self._chay, daemon=True).start()

    def _chay(self):
        try:
            nguon = GamepadSource(self.chi_so, os.path.join(GOC, "gamepad_config.json"),
                                  alternate_controls=False)
            if nguon.error:
                self.ten = "không dùng được tay cầm: " + nguon.error
                return
        except Exception as e:
            self.ten = "không dùng được pygame: %s" % e
            return
        thiet_bi, nut_truoc = "", frozenset()
        while True:
            time.sleep(0.02)
            mau = nguon.poll()
            if thiet_bi and (not mau.connected or mau.token != thiet_bi):
                self.co, self.ten = False, "mất kết nối"
                self.truc, self.phai, self.giu, self.rb = [0.0, 0.0], [0.0, 0.0], False, False
                self.nut = dict.fromkeys(self.nut, False)
                self.su_kien.put("MAT")
                thiet_bi = ""
            if not mau.connected:
                continue
            nut = mau.buttons
            canh = nut - nut_truoc if thiet_bi else frozenset()
            thiet_bi, nut_truoc = mau.token, nut
            xoay, tien, pan = mau.axes
            # Giao diện lưu hai trục dọc theo tọa độ màn hình (lên là âm).
            self.truc, self.phai = [xoay, -tien], [pan, -mau.tilt]
            self.giu, self.rb = "hold" in nut, "pump" in nut
            self.nut = {"A": "enable" in nut, "B": "stop" in nut, "X": "gear_down" in nut,
                        "Y": "gear_up" in nut, "RB": self.rb}
            self.co, self.ten, self.luc_doc = True, mau.name, mau.at
            if "stop" in canh:
                self.su_kien.put("DUNG")
            if "enable" in canh:
                self.su_kien.put("BAT")
            if "gear_up" in canh:
                self.cap = min(len(self.CAP) - 1, self.cap + 1)
            if "gear_down" in canh:
                self.cap = max(0, self.cap - 1)

    def trung_tinh(self):
        return not self.giu and not self.rb and all(abs(v) < 0.15 for v in self.truc + self.phai)

    def _con_moi(self):
        return self.co and self.giu and 0 <= time.monotonic() - self.luc_doc <= 0.2

    def servo(self):
        """(pan, tilt) -100..100 tu can phai; tilt duong = day can len. Chi truc lech nhieu hon co tac dung
        (gat doc khong keo theo de). Khong giu LB, du lieu cu qua 200 ms hoac mat tay cam -> (0, 0)."""
        if not self._con_moi():
            return 0, 0
        x, y = deadzone(self.phai[0], 0.2), -deadzone(self.phai[1], 0.2)
        if abs(x) >= abs(y):
            y = 0.0
        else:
            x = 0.0
        return int(round(x * 100)), int(round(y * 100))

    def bom(self):
        """RB dang nhan (kem giu LB)."""
        return self._con_moi() and self.rb

    def banh(self):
        """(trai, phai). Khong giu LB, du lieu cu qua 200 ms hoac mat tay cam -> 0."""
        if not self._con_moi():
            return 0, 0
        toi_da = self.pwm_khoi_dong + (self.toc_do - self.pwm_khoi_dong) * self.CAP[self.cap]
        return tron_banh(self.truc[0], -self.truc[1], toi_da, pwm_khoi_dong=self.pwm_khoi_dong)



def doc_tam_phun(v):
    """robot_profile.json -> spray_range_cm {"min", "max"} cho H SPRAY (firmware V5.27+). Sai/thiếu -> 46..60 cm."""
    try:
        lo, hi = float(v["min"]), float(v["max"])
    except (TypeError, KeyError, ValueError):
        return TAM_PHUN_MAC_DINH
    return (lo, hi) if 10 <= lo and lo + 5 <= hi <= 80 else TAM_PHUN_MAC_DINH


def doc_tam_voi(v):
    """robot_profile.json -> aim_point {"x", "y"} cho H AIM (firmware V5.28). Sai/thiếu -> -0.23, +0.03."""
    try:
        x, y = float(v["x"]), float(v["y"])
    except (TypeError, KeyError, ValueError):
        return TAM_VOI_MAC_DINH
    return (x, y) if abs(x) <= 0.8 and abs(y) <= 0.8 else TAM_VOI_MAC_DINH


def doc_tuan_tra(v):
    """robot_profile.json -> patrol_mode 0/1/2 cho H PATROL (firmware V5.28). Sai/thiếu -> 2."""
    return v if isinstance(v, int) and not isinstance(v, bool) and 0 <= v <= 2 else TUAN_TRA_MAC_DINH


class TayServoBom:
    """Can phai -> servo nhan-tha (H PTAP de / H TTAP servo tren), RB -> mot nhip bom ngan.

    Dung lai PanHoldControl / PumpPulseControl cua operator_input.py (cong cu cu da thu tren xe):
    - servo: can lech ngoai vung chet -> xung 1500 +-46..56 us, lenh het han sau 200 ms tren ESP32, gia han
      moi 50 ms khi con giu; tha can -> "0 0". Vua duoc phep thi phai ve tam mot lan moi chay.
    - bom: canh len cua RB khi banh va servo dung yen, gioi han nhip theo che do kho/co nuoc.
    `quyen` = {"pan", "tilt", "bom"}: nhom tai + tai dang BAT + Thu cong (App.quyen_tay)."""
    KHONG = {"pan": False, "tilt": False, "bom": False}

    def __init__(self, dao_pan=False, dao_tilt=False):
        self.pan = PanHoldControl(min_us=SERVO_LECH_MIN_US, max_us=SERVO_LECH_MAX_US, reverse_lockout=False, command="PTAP")
        self.tilt = PanHoldControl(min_us=SERVO_LECH_MIN_US, max_us=SERVO_LECH_MAX_US, reverse_lockout=False, command="TTAP")
        self.pan.invert, self.tilt.invert = bool(dao_pan), bool(dao_tilt)
        self.bom = PumpPulseControl(duration=BOM_TAY_S, cooldown=BOM_TAY_NGHI_S)

    def buoc(self, now, pan, tilt, rb, quyen, L=0, R=0, pan_goc=False):
        """-> (cac dong H can gui, panRate cho dong M, bom 0/1). pan_goc: servo de giu goc (H PAN 1) thi
        lai bang panRate trong dong M (firmware tu cong goc, co gioi han), khong dung PTAP."""
        lenh = self.pan.update(0 if pan_goc else pan, now, quyen["pan"] and not pan_goc)
        lenh += self.tilt.update(tilt, now, quyen["tilt"])
        dung_yen = not (L or R or pan or tilt)
        bom = self.bom.update(rb, now, quyen["bom"], dung_yen)
        return lenh, (pan if pan_goc and quyen["pan"] else 0), int(bom)

    def tha(self, now, rb=False):
        """Ngoai lai tay / dung khan / tat tai: ngat servo, huy bom. `rb` that de lan bom sau can bam lai."""
        self.bom.cancel()
        return self.buoc(now, 0, 0, rb, self.KHONG)[0]

    def dang(self):
        return {"pan": self.pan.pulse is not None, "tilt": self.tilt.pulse is not None, "bom": self.bom.active}


def tron_banh(xoay, tien, toi_da, pwm_khoi_dong=0):
    """Can mem (expo 0,35) va vung chet 0,15; ket qua trong +-toi_da."""
    if toi_da <= 0:
        return 0, 0
    def mem(v):
        v = 0.0 if abs(v) < 0.15 else max(-1.0, min(1.0, v))
        return 0.65 * v ** 3 + 0.35 * v
    x, y = mem(xoay), mem(tien)
    L, R = (y + 0.8 * x) * toi_da, (y - 0.8 * x) * toi_da
    k = max(1.0, abs(L) / toi_da, abs(R) / toi_da)
    def pwm(v):
        v /= k
        if not pwm_khoi_dong or abs(v) < 0.5:
            return int(round(v))
        minimum = min(pwm_khoi_dong, toi_da)
        return int(math.copysign(round(minimum + (toi_da - minimum) * abs(v) / toi_da), v))
    return pwm(L), pwm(R)


# ── Camera: ket qua tu bo nhan dien ngoai (test_lua.py) qua UDP JSON ──────────
class CameraUdp:
    """Bo nhan dien NGOAI tien trinh (cau_noi_nhan_dien.py hoac chuong trinh khac) gui JSON toi 127.0.0.1:<cong>:
    ket qua {"ok":1,"fire":1,"x":-0.2,"y":0.1,"age_ms":80[,"box","tt","conf","canh"]} -> khi_co(dict);
    goi trang thai {"t":"trang_thai",...} cung di qua khi_co. Giong virtual_env --detector udp."""

    def __init__(self, cong, khi_co):
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.bind(("127.0.0.1", cong))
        self.khi_co = khi_co
        threading.Thread(target=self._chay, daemon=True).start()

    def _chay(self):
        while True:
            d, _ = self.s.recvfrom(4096)
            try:
                r = json.loads(d.decode("utf-8"))
                if isinstance(r, dict):
                    self.khi_co(r)
            except Exception:
                pass


# ── Bo nhan dien KET-HOP (thu muc thu-nhan-dien-lua: YOLO + MAU) ──────────────────
THU_MUC_NHAN_DIEN_THU = (r"D:\loc\thu-nhan-dien-lua", r"D:\files\thu-nhan-dien-lua\thu-nhan-dien-lua")


CAM_HFOV_DEG = 60.0   # như fire_core.h camHfovDeg (cấu hình bộ nhận diện ghi 65°: chưa thống nhất, xem tài liệu)


def ir_chap_chon(mau, nguong_bat=IR_NGUONG_BAT, bien_do=IR_BIEN_DO, so_lan=IR_SO_LAN_DAO):
    """Mot kenh IR trong cua so ngan -> True neu giong lua that. Ham thuan, kiem thu duoc.
    Lua that lam ADC nhay len xuong lien tuc (video 01/12: 500..4000); nang / den chieu dung yen (73..150), xe xoay
    lam so doi mot chieu. Dem so lan DOI CHIEU co bien do >= bien_do; can it nhat so_lan lan va co mau <= nguong_bat."""
    if len(mau) < 4 or min(mau) > nguong_bat:
        return False
    dao, huong, moc = 0, 0, mau[0]
    for v in mau[1:]:
        if huong >= 0 and v <= moc - bien_do:
            dao += huong > 0
            huong, moc = -1, v
        elif huong <= 0 and v >= moc + bien_do:
            dao += huong < 0
            huong, moc = 1, v
        elif (huong > 0 and v > moc) or (huong < 0 and v < moc):
            moc = v
    return dao >= so_lan


def goc_anh(ex):
    """Toa do ngang chuan hoa trong anh (-1..1, phai duong) -> goc so voi truc camera, do."""
    return math.degrees(math.atan(ex * math.tan(math.radians(CAM_HFOV_DEG / 2))))


def huong_khoi(khoi, pan_deg):
    """Khung khói chuẩn hoá [x0, y0, x1, y1, điểm] -> [{box, diem, huong_deg}]. Hướng so với THÂN xe (dương = phải)
    = góc pan lúc này + góc tâm khung trong ảnh. Gần đúng (pan lúc nhận gói, không bù trễ ảnh): chỉ để báo người."""
    out = []
    for k in khoi:
        try:
            x0, y0, x1, y1, d = (float(v) for v in k[:5])
        except (TypeError, ValueError):
            continue
        ex = (x0 + x1) - 1.0                                 # tâm khung, -1..1 (phải dương)
        goc = math.degrees(math.atan(ex * math.tan(math.radians(CAM_HFOV_DEG / 2))))
        out.append({"box": [x0, y0, x1, y1], "diem": d, "huong_deg": round(float(pan_deg) + goc, 1)})
    return out


def tim_nhan_dien(thu_muc="", python=""):
    """(thu muc, python) cua bo nhan dien KET-HOP. Thu muc: tham so -> bien moi truong FIRE_NHAN_DIEN -> vi tri quen
    tren laptop / may ban. Python: tham so -> .venv-train / .venv cua thu muc do (co torch + ultralytics) -> Python
    cua app (chi chay duoc che do MAU; KET-HOP se bao loi nap model, hien tren giao dien). Khong thay -> ("", "")."""
    ung = [thu_muc] if thu_muc else [os.environ.get("FIRE_NHAN_DIEN", "")] + list(THU_MUC_NHAN_DIEN_THU)
    goc = next((p for p in ung if p and os.path.exists(os.path.join(p, "app_xe", "nhan_dien.py"))), "")
    if not goc:
        return "", ""
    if not python:
        python = next((p for p in (os.path.join(goc, v, "Scripts", "python.exe") for v in (".venv-train", ".venv"))
                       if os.path.exists(p)), sys.executable)
    return goc, python


def chon_camera(a):
    """Giai --camera auto (sua a.camera tai cho), tra (thu muc, python) cua bo KET-HOP ("" neu khong dung).
    Xe that (--cong / --wifi) -> ket-hop neu tim thay thu muc nhan dien, khong thi 'khong' (bo HSV noi-bo chi hop
    anh mo phong: camera that khong co kinh loc IR, anh gan nhu xam). Gia lap / pc_core -> noi-bo."""
    if getattr(a, "camera", "auto") not in ("auto", "ket-hop"):
        return "", ""
    goc, python = tim_nhan_dien(getattr(a, "nhan_dien_thu_muc", ""), getattr(a, "nhan_dien_python", ""))
    if a.camera == "auto":
        a.camera = ("ket-hop" if goc else "khong") if (getattr(a, "cong", "") or getattr(a, "wifi", "")) else "noi-bo"
    return (goc, python) if a.camera == "ket-hop" else ("", "")


class NhanDienCamera:
    """--camera noi-bo: chay nhan_dien_lua.BoNhanDien ngay tren tung khung moi cua CamTiepSong (app la nguoi xem
    DUY NHAT cua ESP32-CAM, nen khong co chuong trinh nao khac tranh luong). Ket qua di dung duong cua bo nhan dien
    ngoai: khi_co(ok, fire, x, y, tuoi_ms, box). Chi xu ly khung MOI NHAT: may cham thi bo khung, khong xep hang.
    Camera im -> khong co ket qua -> loi tu coi anh qua han (camTtlMs), khong tu dien so."""

    def __init__(self, cam, khi_co):
        self.cam, self.khi_co = cam, khi_co
        self.bo = BoNhanDien()
        self.so_kq, self.so_bo_qua, self.ms_xu_ly, self.kq = 0, 0, 0.0, None
        self._t_kq = []
        threading.Thread(target=self._chay, daemon=True).start()

    def _chay(self):
        da_xu_ly = (None, -1)               # (the_he, so_khung) cua khung da xu ly
        while True:
            with self.cam.khoa:
                self.cam.khoa.wait_for(lambda: self.cam.khung is not None and
                                       (self.cam.the_he, self.cam.so_khung) != da_xu_ly, timeout=1.0)
                if self.cam.khung is None or (self.cam.the_he, self.cam.so_khung) == da_xu_ly:
                    continue
                if self.cam.the_he == da_xu_ly[0]:
                    self.so_bo_qua += max(0, self.cam.so_khung - da_xu_ly[1] - 1)
                else:
                    self.bo.reset()          # doi camera: khong giu dich cua camera cu
                jpg, t_khung = self.cam.khung, self.cam.t_khung
                da_xu_ly = (self.cam.the_he, self.cam.so_khung)
            t0 = time.time()
            try:
                kq = self.bo.nhan_dien_jpeg(jpg)
            except Exception as e:           # khong de mot khung la lam chet luong nhan dien
                kq = {"ok": 0, "fire": 0, "x": 0.0, "y": 0.0, "box": None, "ly_do": "loi: %s" % e}
            now = time.time()
            self.ms_xu_ly = (now - t0) * 1000 if not self.so_kq else 0.8 * self.ms_xu_ly + 0.2 * (now - t0) * 1000
            self.so_kq += 1
            self.kq = kq
            self._t_kq = [t for t in self._t_kq if now - t < 2.0] + [now]
            # tuoi = luc khung toi laptop -> luc gui (khong biet luc camera chup: phan do cong --tre-mang-ms)
            self.khi_co(kq["ok"], kq["fire"], kq["x"], kq["y"], int((now - t_khung) * 1000), kq.get("box"))

    def trang_thai(self, now):
        return {"so_kq": self.so_kq, "so_bo_qua": self.so_bo_qua, "ms_xu_ly": round(self.ms_xu_ly, 1),
                "fps": round(len([t for t in self._t_kq if now - t < 2.0]) / 2.0, 1),
                "ly_do": (self.kq or {}).get("ly_do", "")}


# ── Anh camera tren xe: app doc luong MJPEG cua ESP32-CAM roi phat lai cho giao dien ──
class MucTieuHienThi:
    """Giữ dấu mục tiêu vừa thấy cho HUD. Truy cập dưới khóa camera của app."""

    GIU_S = 1.2
    MOI_S = 0.45

    def __init__(self):
        self.nguon, self.luc_anh, self.dich = None, -1.0, None
        self.thay_moi = False

    def nhan(self, nguon, luc_doi, now, tuoi_ms, ok, lua, x, y):
        luc_anh = now - tuoi_ms / 1000
        if not 0 <= tuoi_ms <= self.GIU_S * 1000 or luc_anh < luc_doi:
            return
        if nguon != self.nguon:
            self.nguon, self.luc_anh, self.dich = nguon, -1.0, None
        if luc_anh <= self.luc_anh:
            return
        self.luc_anh, self.thay_moi = luc_anh, bool(ok and lua)
        if self.thay_moi:
            self.dich = (luc_anh, x, y)

    def trang_thai(self, nguon, now):
        if nguon != self.nguon or self.dich is None:
            return None
        luc_anh, x, y = self.dich
        if not 0 <= now - luc_anh <= self.GIU_S:
            return None
        return {"x": x, "y": y, "giu": not self.thay_moi or now - luc_anh > self.MOI_S}


TIMEOUT_CAM_S = 12      # > 8 s han gui mot khung cua firmware V18 (camera_test.ino STREAM_FRAME_DEADLINE_US)
# Camera tren xe gan lat trai-phai (xac nhan 05/12/2026: lua that ben trai hien ben phai anh, IR phai bao manh nhat).
# Lat lai ngay khi nhan khung: anh tren giao dien, bo nhan dien (doc /api/cam) va goc lua gui xe (dong C) cung chieu that.
# Tat bang camera_config.json {"lat_ngang": false} canh app_dieu_khien.py neu doi cach gan camera.
CAM_LAT_NGANG_MAC_DINH = True


def doc_cam_lat_ngang(goc=None):
    p = os.path.join(goc or os.path.dirname(os.path.abspath(__file__)), "camera_config.json")
    try:
        with open(p, encoding="utf-8") as fh:
            v = json.load(fh).get("lat_ngang", CAM_LAT_NGANG_MAC_DINH)
        return bool(v)
    except (OSError, ValueError, AttributeError):
        return CAM_LAT_NGANG_MAC_DINH


def lat_ngang_jpg(jpg):
    """Lat trai-phai mot khung JPEG. Loi giai ma -> giu nguyen khung (khong lam mat anh)."""
    try:
        import cv2
        import numpy as np
        a = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if a is None:
            return jpg
        ok, out = cv2.imencode(".jpg", cv2.flip(a, 1), [int(cv2.IMWRITE_JPEG_QUALITY), 90])
        return out.tobytes() if ok else jpg
    except Exception:
        return jpg


class CamTiepSong:
    """App la noi doc DUY NHAT luong ESP32-CAM (ESP32-CAM thuong chi phat cho mot noi xem) va do tuoi
    tung khung hinh. Giao dien lay anh qua /api/cam; anh dung hinh > 1 s thi giao dien bao do,
    khong de nguoi lai tuong anh con chay. Chi noi dia chi trong mang cuc bo."""

    def __init__(self, url=""):
        self.khoa = threading.Condition()
        self.url, self.the_he, self.luc_doi = "", 0, time.time()
        self.khung, self.t_khung, self.so_khung = None, 0.0, 0
        self.lat_ngang = doc_cam_lat_ngang()
        self.trang_thai, self.loi = "tat", ""
        self._t_fps = []
        self.so_noi = 0                 # so lan mo ket noi toi camera (tang nhanh = luong hay dut)
        self._r = None                  # ket noi dang doc, de dat() cat ngay khi doi camera
        threading.Thread(target=self._chay, daemon=True).start()
        if url:
            self.dat(url)

    @staticmethod
    def hop_le(url):
        u = urlparse(url)
        if u.scheme not in ("http", "https") or not u.hostname:
            return False
        h = u.hostname
        if h == "localhost" or h.endswith(".local"):
            return True
        try:
            ip = ipaddress.ip_address(h)
        except ValueError:
            return False
        return ip.is_private or ip.is_loopback or ip.is_link_local

    def dat(self, url):
        url = (url or "").strip()
        if url and not self.hop_le(url):
            return False, "chỉ nối camera trong mạng cục bộ (192.168.x.x, 10.x.x.x, …, *.local)"
        with self.khoa:
            self.url, self.the_he = url, self.the_he + 1
            self.luc_doi = time.time()
            self.khung, self.t_khung, self._t_fps = None, 0.0, []
            self.trang_thai, self.loi = ("dang_noi" if url else "tat"), ""
            r, self._r = self._r, None
            self.khoa.notify_all()
        if r is not None:          # cat luot doc dang chan (toi 12 s) de doi camera ngay
            try:
                r.close()
            except Exception:
                pass
        return True, ""

    def _chay(self):
        while True:
            with self.khoa:
                url, the_he = self.url, self.the_he
            if not url:
                time.sleep(0.2)
                continue
            r = None
            try:
                # Firmware V18 cho mot khung gui toi 8 s (STREAM_FRAME_DEADLINE_US) va chi co MOT luong phat o cong 81.
                # Timeout ngan hon 8 s lam app bo ket noi giua lan ket, roi lan noi lai phai xep hang sau luong cu
                # dang treo tren camera -> vong noi/het gio lien tuc, gan nhu khong nhan duoc khung. Cho 12 s.
                with self.khoa:
                    self.so_noi += 1
                r = urllib.request.urlopen(urllib.request.Request(url, headers={"User-Agent": "robot-chua-chay"}),
                                           timeout=TIMEOUT_CAM_S)
                with self.khoa:
                    if self.the_he != the_he:
                        continue           # da doi camera trong luc dang noi (finally van dong r)
                    self._r = r
                buf = b""
                while True:
                    with self.khoa:
                        if self.the_he != the_he:
                            break
                    c = r.read1(16384) if hasattr(r, "read1") else r.read(4096)
                    if not c:
                        raise IOError("camera đóng luồng ảnh")
                    buf += c
                    while True:                       # tach JPEG theo dau SOI/EOI
                        a = buf.find(b"\xff\xd8")
                        if a < 0:
                            buf = buf[-1:]
                            break
                        b = buf.find(b"\xff\xd9", a + 2)
                        if b < 0:
                            buf = buf[a:] if len(buf) - a < 2_000_000 else b""
                            break
                        self._co_khung(buf[a:b + 2], the_he)
                        buf = buf[b + 2:]
            except Exception as e:
                with self.khoa:
                    doi_camera = self.the_he != the_he
                    if not doi_camera and self.url:
                        self.trang_thai, self.loi = "loi", (str(e) or type(e).__name__)[:120]
                if not doi_camera:
                    time.sleep(1)
            finally:
                # luon dong ket noi (ca khi loi): socket bo lai se giu luong phat duy nhat cua camera
                with self.khoa:
                    if self._r is r:
                        self._r = None
                if r is not None:
                    try:
                        r.close()
                    except Exception:
                        pass

    def _co_khung(self, jpg, the_he):
        if self.lat_ngang:
            jpg = lat_ngang_jpg(jpg)
        now = time.time()
        with self.khoa:
            if self.the_he != the_he:
                return
            self.khung, self.t_khung = jpg, now
            self.so_khung += 1
            self.trang_thai, self.loi = "song", ""
            self._t_fps = [t for t in self._t_fps if now - t < 2.0] + [now]
            self.khoa.notify_all()

    def trang_thai_web(self, now):
        with self.khoa:
            return {"url": self.url, "trang_thai": self.trang_thai, "loi": self.loi,
                    "khung_tuoi_ms": int((now - self.t_khung) * 1000) if self.t_khung else -1,
                    "fps": round(len([t for t in self._t_fps if now - t < 2.0]) / 2.0, 1),
                    "so_khung": self.so_khung, "so_noi": self.so_noi}

    def phat(self, wfile, con_chay):
        """Gui luong multipart toi mot trinh xem cho toi khi trinh xem dong hoac app dung.
        Dau phan cach gui NGAY sau moi anh: trinh duyet chi ve mot phan khi thay dau phan cach ke tiep,
        nen lam vay anh hien ngay (khong tre mot khung) va khung cuoi van hien khi camera mat."""
        da_gui, dau = -1, True
        wfile.write(b"--khung\r\n")
        while con_chay():
            with self.khoa:
                # cho khung moi toi da 1 s; het 1 s ma camera im lang thi gui lai khung cuoi: trinh duyet ve
                # no ra (giao dien da bao "dung hinh" theo khung_tuoi_ms) va ghi loi -> biet trinh xem da dong
                self.khoa.wait_for(lambda: self.khung is not None and self.so_khung != da_gui, timeout=1.0)
                if self.khung is None:
                    continue
                jpg, da_gui, t_k = self.khung, self.so_khung, self.t_khung
            # X-Khung-Ms: tuoi that cua khung (tu luc app nhan tu ESP32-CAM). Trinh duyet bo qua; cau noi nhan dien
            # dung no lam moc thoi gian, de khung cu gui lai khong thanh 'anh moi'
            tuoi = int(max(0.0, time.time() - t_k) * 1000) if t_k else 0
            phan = (b"Content-Type: image/jpeg\r\nX-Khung-Ms: %d\r\nContent-Length: %d\r\n\r\n" % (tuoi, len(jpg)) +
                    jpg + b"\r\n--khung\r\n")
            wfile.write(phan * 2 if dau else phan)     # khung dau gui hai lan de trinh duyet ve ngay
            dau = False
            wfile.flush()


# ── Nhat ky phien ─────────────────────────────────────────────────────────────
class NhatKy:
    """Moi dong vao/ra (tru S lap lai) ghi kem thoi diem, de doi chieu sau su co."""

    def __init__(self, thu_muc):
        os.makedirs(thu_muc, exist_ok=True)
        self.duong_dan = os.path.join(thu_muc, "app_%s_%x.log" % (time.strftime("%Y%m%d_%H%M%S"), time.time_ns()))
        self.f = open(self.duong_dan, "a", encoding="utf-8", buffering=1)
        self.t0 = time.time()
        self.khoa = threading.Lock()

    def ghi(self, huong, s):
        with self.khoa:
            if self.f.closed:
                return
            try:
                self.f.write("%.3f %s %s\n" % (time.time() - self.t0, huong, s))
            except Exception:
                pass

    def dong(self):
        with self.khoa:
            self.f.close()


# ── Loi app ───────────────────────────────────────────────────────────────────
class App:
    nguong_gan = NGUONG_GAN_MAC_DINH   # H NEAR (adc, ms); _nap_ho_so đọc từ robot_profile.json -> flame_sensors
    tam_phun = TAM_PHUN_MAC_DINH       # H SPRAY (min, max) cm; _nap_ho_so đọc robot_profile.json -> spray_range_cm
    tam_voi = TAM_VOI_MAC_DINH         # H AIM (x, y) chỗ nước rơi trên ảnh; robot_profile.json -> aim_point
    tuan_tra = TUAN_TRA_MAC_DINH       # H PATROL 0/1/2; robot_profile.json -> patrol_mode

    def __init__(self, a, tao_duong, tay):
        self.a = a
        self.tao_duong = tao_duong
        self.tay = tay
        self.khoa = threading.Lock()
        self.khoa_lai = threading.RLock()
        self.phien_lai = secrets.randbits(40)
        self.web_seq = -1
        self.t_doi_che_do = 0.0
        self.t_ack_che_do = self.t_gui_lai_tay = 0.0
        self.cho_ban_giao = False
        self.doi_dung = 0
        self.lenh_che_do = "MANUAL"
        self.web_san_sang = self.can_san_sang = self.tay_da_xac_nhan = False
        self.web_bom_duoc = False
        self.lenh_moc, self.chi_tiet_moc = "H MOUNT OFF", "Chưa nạp hồ sơ tải."
        self.nhip_bom_ms = self.dau_nhip_bom_ms = 0
        self.log = NhatKy(os.path.join(GOC, "logs", "app"))
        self.mask = NHOM_TAI[a.tai][0]
        self.ho_so, self.hwcfg, self.ly_do_khoa_tai = None, dict(HW_DEFAULT), ""
        self._nap_ho_so()
        self.duong = None
        self.phien_ban, self.so_lan_reset, self.ly_do_reset, self.t_V = "", 0, "", 0.0
        self.da_noi_xe = False          # da bat tay voi xe it nhat mot lan trong phien app nay
        self.O, self.P, self.Rr = {}, {}, None
        self.tO = self.tP = self.tR = 0.0
        self.Nw, self.tN = None, 0.0           # dong N: trang thai Wi-Fi cua ESP32 chinh (wifi_link.h)
        self.ack, self.ack_dem = {}, {}
        self.khoa_cau_hinh_tai = threading.Lock()
        self.tai_san_sang = False           # da cau hinh xong va ESP32 xac nhan mask + tai TAT
        self.tai_yeu_cau = False            # nguoi van hanh da bat tai
        self.ly_do_tat_tai = ""
        self.che_do_yeu_cau = "MANUAL"
        self.cho_xac_nhan_dung = 0.0        # >0: dang gui lai ESTOP cho toi khi loi xac nhan
        self.cho_tat_tai, self.t_gui_tat = 0.0, 0.0   # >0: dang gui lai H OFF cho toi khi dong P bao hw=0
        self.hw_da_bat = False              # ESP32 da bao hw=1 sau lan bat tai gan nhat
        self.canh_bao = {}                  # ma -> (muc, chu)
        self.nhat_ky = []
        self.dem = {"dong_hong": 0, "estop": 0, "mat_usb": 0, "r_hong": 0}
        self.luc_ui = 0.0
        self.web = {"L": 0, "R": 0, "bom": False, "t": 0.0}
        self.tay_bat = False
        dao_tilt = getattr(a, "tilt_dao_chieu", False) or self.hwcfg.get("manual_tilt_invert", False)
        dao_pan = getattr(a, "pan_dao_chieu", False) or bool(self.hwcfg.get("manual_pan_invert", False))
        self.sb = TayServoBom(dao_pan, dao_tilt)
        self.sb_bom_truoc = 0
        self.seq = 0
        self.M_truoc = None
        self.cam_session = secrets.randbelow(2 ** 31 - 1) + 1
        self.cam_seq, self.cam_cuoi = 0, None
        self.t_cam_lua = None          # luc CHUP cua anh cuoi camera bao lua (de giu IR that them IR_GIU_SAU_CAMERA_S)
        self.t_nghi_ir = 0.0           # lan cuoi "camera nghi + IR dung huong" duoc tinh la camera thay lua
        self.ir_lich_su = collections.deque(maxlen=120)   # (luc, L, M, R) cua cac dong R gan day
        self.ir_t_cao = [None, None, None]                 # lan cuoi moi kenh o muc "chua bao lua" (>= IR_CAO)
        self.cam_dich = MucTieuHienThi()
        self.cam = CamTiepSong(a.xem_camera or "")      # anh camera tren xe
        self.khoa_cam = threading.Lock()
        if getattr(a, "camera", "") == "auto":
            chon_camera(a)                              # App dung truc tiep (kiem thu): giai auto nhu chay_app
        # --camera noi-bo: bo HSV nhan_dien_lua.py (chi hop anh mo phong) chay ngay tren khung camera app vua nhan
        self.nd = NhanDienCamera(self.cam, self.khi_co_camera) if getattr(a, "camera", "") == "noi-bo" else None
        # --camera ket-hop / udp: bo nhan dien tien trinh rieng; nd_ngoai = goi trang thai gan nhat, cam_tt = 0/1/2
        self.nd_ngoai, self.cam_tt, self.cau_noi = None, None, None
        self.cam_khoi = None    # (lúc nhận, [{box, diem, huong_deg}]) khói camera thấy — chỉ để báo người, không vào dòng C
        self.gia_lua = False
        # lich su cam bien cho bieu do (60 s o 20 Hz) va thong ke phien
        self.ls, self.ls_seq = collections.deque(maxlen=1400), 0
        self.mq_gan = []
        self.t_bat_dau = time.time()
        self.phien = {"so_auto": 0, "ly_do_estop": [], "bom_tong_ms": 0, "thoi_gian_trang_thai": {}}
        self._t_tt = (None, time.time())
        self.chay = True
        threading.Thread(target=self._giu_ket_noi, daemon=True).start()
        threading.Thread(target=self._vong, daemon=True).start()

    # ── tien ich
    def ghi(self, s, muc="tin"):
        with self.khoa:
            self.nhat_ky.append({"t": time.strftime("%H:%M:%S"), "muc": muc, "s": s})
            del self.nhat_ky[:-60]
        self.log.ghi("#", s)

    def gui(self, s, *kem, ket_noi=None):
        d = self.duong
        if d is None or not d.song or (ket_noi is not None and d is not ket_noi):
            return False
        ok = d.gui(s, *kem)
        for dong in (s, *kem):
            if dong[0] != "S" and not (dong[0] == "M" and dong.split()[2:] == (self.M_truoc or "").split()[2:]):
                self.log.ghi(">", dong)
        return ok

    def canh(self, ma, chu=None, muc="loi"):
        with self.khoa:
            if chu is None:
                self.canh_bao.pop(ma, None)
            else:
                self.canh_bao[ma] = (muc, chu)

    def _nap_ho_so(self):
        self.dau_ho_so = self._dau_tep_ho_so()
        try:
            from robot_profile import RobotProfile, ServoAxis, pan_position_allowed, fixed_camera_mount
            self.ho_so = RobotProfile.load(os.path.join(GOC, self.a.ho_so))
        except Exception as e:
            self.ly_do_khoa_tai = "Không đọc được hồ sơ %s: %s" % (self.a.ho_so, e)
            self.mask = None
            return
        cfg = dict(HW_DEFAULT)
        cfg.update(self.ho_so.data.get("hardware_defaults", {}))
        p = os.path.join(GOC, self.a.hw_config)
        if os.path.exists(p):
            with open(p, encoding="utf-8") as fh:
                cfg.update(json.load(fh))
        if self.ho_so.data.get("simulation_only"):
            self.ly_do_khoa_tai, self.mask = "Hồ sơ chỉ dùng cho mô phỏng, không bật tải thật", None
            return
        cfg["pan_enabled"] = int(bool(cfg.get("pan_enabled")) and pan_position_allowed(self.ho_so) and self.a.cho_pan)
        if self.a.bom_co_nuoc:
            cfg["dry_ms"] = 2500      # firmware cu dung H DRY; V5.17 dung H WATER de dat tran sau cung
        self.hwcfg = cfg
        # V2.20: ngưỡng "tiếng dội là lửa" đo trên xe (H NEAR, firmware V5.23+). Sai / thiếu -> số tạm từ video 01/12.
        fs = self.ho_so.data.get("flame_sensors") or {}
        try:
            adc = int(fs.get("fire_near_adc", NGUONG_GAN_MAC_DINH[0]))
            giu = int(fs.get("fire_near_hold_ms", NGUONG_GAN_MAC_DINH[1]))
            self.nguong_gan = (adc, giu) if 0 <= adc <= 4095 and 0 <= giu <= 5000 else NGUONG_GAN_MAC_DINH
        except (TypeError, ValueError):
            self.nguong_gan = NGUONG_GAN_MAC_DINH
        self.tam_phun = doc_tam_phun(self.ho_so.data.get("spray_range_cm"))
        self.tam_voi = doc_tam_voi(self.ho_so.data.get("aim_point"))
        self.tuan_tra = doc_tuan_tra(self.ho_so.data.get("patrol_mode"))
        try:
            self.truc = {k: ServoAxis(self.ho_so, cfg, k) for k in ("pan", "tilt")}
            self.lenh_moc, self.chi_tiet_moc = fixed_camera_mount(self.ho_so, cfg)
        except Exception as e:
            self.ly_do_khoa_tai, self.mask = "Hiệu chuẩn servo không hợp lệ: %s" % e, None

    def _dau_tep_ho_so(self):
        """Thời điểm sửa của hồ sơ và hw_config.json (None nếu chưa có tệp)."""
        dau = []
        for ten in (self.a.ho_so, self.a.hw_config):
            try:
                dau.append(os.path.getmtime(os.path.join(GOC, ten)))
            except OSError:
                dau.append(None)
        return tuple(dau)

    def _doc_lai_ho_so_neu_doi(self):
        """V2.27 (video 06/12): sửa "swap" trong hw_config.json lúc app đang mở thì app cũ vẫn gửi H MAP cũ sau khi xe
        reset -> lệnh quay phải thành quay trái. Mỗi lần nối lại xe (tải luôn TẮT lúc này), tệp đã đổi thì đọc lại."""
        if self.dau_ho_so == self._dau_tep_ho_so():
            return
        cu = {k: self.hwcfg.get(k) for k in ("swap", "invL", "invR")}
        self.mask, self.ly_do_khoa_tai = NHOM_TAI[self.a.tai][0], ""
        self._nap_ho_so()
        moi = {k: self.hwcfg.get(k) for k in ("swap", "invL", "invR")}
        self.ghi("Đã đọc lại %s và %s (tệp đổi sau khi mở app)%s" % (
            self.a.ho_so, self.a.hw_config,
            "" if cu == moi else ": bánh swap/invL/invR %s -> %s" % (
                "/".join(str(int(bool(cu[k]))) for k in cu), "/".join(str(int(bool(moi[k]))) for k in moi))), "canh")

    # ── ket noi, bat tay, tu noi lai
    def _giu_ket_noi(self):
        cho = 0.0
        while self.chay:
            d = self.duong
            if d is not None and d.song:
                time.sleep(0.2)
                continue
            if d is not None:
                self.dem["mat_usb"] += 1
                self.ghi("Mất đường truyền %s: %s. Tải coi như TẮT, phải bật lại có ý." % (d.ten, d.loi), "loi")
                self.canh("duong", "Mất đường truyền tới %s — đang thử nối lại%s" % (d.ten, (
                    ". Xe chỉ nghe MỘT app: nếu đang mở app khác (cửa sổ APP_DIEU_KHIEN khác, máy khác) thì tắt bớt; "
                    "không thì kiểm tra xe còn điện và cùng Wi-Fi") if isinstance(d, DuongUdp) else ""))
                self._mat_tai("mất đường truyền")
                d.dong()
                self.duong = None
                for ma in ("o", "r", "r_cu", "tai"):
                    self.canh(ma)
            if time.time() < cho:
                time.sleep(0.2)
                continue
            try:
                moi = self.tao_duong()
            except Exception as e:
                self.canh("duong", "Không mở được đường truyền: %s" % e)
                cho = time.time() + 1.5
                continue
            self.phien_ban, self.O, self.P, self.Rr, self.tO, self.tP, self.tR = "", {}, {}, None, 0.0, 0.0, 0.0
            self.Nw, self.tN = None, 0.0
            self.dong_dau = True               # mo cong giua luong: dong dau thuong bi cat doi
            moi.noi_lai = self.da_noi_xe
            self.duong = moi
            self.ghi("Mở đường truyền %s" % moi.ten)
            if self._bat_tay():
                self.da_noi_xe = True
                self.canh("duong")
                self._khoi_dong_sau_noi(moi)
            else:
                self.canh("duong", "%s mở được nhưng không thấy fire_core trả lời (sai cổng, chưa nạp FC_HIL=1?)" % moi.ten)
                if moi.song:
                    moi.hong("không nhận được phiên bản ESP32 trong lúc bắt tay")
                moi.dong()
                cho = time.time() + (0.5 if isinstance(moi, DuongUdp) else 2.0)

    def _bat_tay(self, han=6.0):
        t_het = time.time() + han
        while time.time() < t_het and self.duong and self.duong.song:
            self.gui("V")
            t1 = time.time() + 0.5
            while time.time() < t1:
                if self.phien_ban and time.time() - self.t_V < 6:
                    return True
                time.sleep(0.02)
        return False

    def _khoi_dong_sau_noi(self, ket_noi):
        """Sau moi lan noi/reset: tai TAT, ve tay, bat dong R, cau hinh tai (van TAT)."""
        if self.duong is not ket_noi or not ket_noi.song:
            return
        self.tai_san_sang = False
        if ket_noi.co_tai_that:
            self.gui("H OFF", ket_noi=ket_noi)
        self._gui_che_do("MANUAL", ket_noi)
        if not ket_noi.co_tai_that:
            return
        pb = doc_phien_ban(self.phien_ban)
        if not pb or pb < (5, 1):
            self.canh("pb", "Firmware %s quá cũ — cần FIRE_CORE_HIL_V5.1 trở lên" % (self.phien_ban or "?"))
            return
        self.canh("pb")
        self._doc_lai_ho_so_neu_doi()
        if self.ho_so is not None and not self.ly_do_khoa_tai:
            from robot_profile import fixed_camera_mount
            self.lenh_moc, self.chi_tiet_moc = fixed_camera_mount(self.ho_so, self.hwcfg, pb)
            if pb >= (5, 27):
                # V5.27: vòi cố định, ngắm bằng thân -> mốc cam–vòi không dùng (mốc cũ đo theo tầm 15..25 cm sẽ bị bo từ chối).
                self.lenh_moc, self.chi_tiet_moc = "H MOUNT OFF", "Không cần với firmware V5.27 (vòi cố định)."
        self.ack.pop("HSENS", None)
        t_gui = time.time()
        for _ in range(3):
            if not self.gui("H SENS %d" % self.a.chu_ky_r, ket_noi=ket_noi):
                return
            if self._cho(lambda: "HSENS" in self.ack or self.tR > t_gui, 0.7, ket_noi=ket_noi):
                break
        if self.duong is not ket_noi or not ket_noi.song:
            return
        if self.tR > t_gui or self.ack.get("HSENS") == "1":
            self.canh("r")
        elif self.ack.get("HSENS") == "0":
            self.canh("r", "ESP32 từ chối bật cảm biến thật")
        elif self.tO and time.time() - self.tO <= O_MAT_S:
            self.canh("r", "Chưa nhận được xác nhận bật cảm biến từ ESP32", "canh")
        if self.mask is None or self.cau_hinh_tai(ket_noi):
            self.canh("reset")

    def _cho(self, dk, han, *, ket_noi=None):
        t = time.time() + han
        while time.time() < t:
            if ket_noi is not None and (self.duong is not ket_noi or not ket_noi.song):
                return False
            if dk():
                return True
            time.sleep(0.02)
        return False

    def cau_hinh_tai(self, ket_noi=None):
        """Gui toan bo cau hinh khi tai TAT, cho ESP32 xac nhan tung lenh va dong P bao dung mask."""
        ket_noi = ket_noi or self.duong
        with self.khoa_cau_hinh_tai:
            if self.duong is not ket_noi or ket_noi is None or not ket_noi.song:
                return False
            return self.tai_san_sang or self._gui_cau_hinh_tai(ket_noi)

    def _gui_cau_hinh_tai(self, ket_noi):
        c, m = self.hwcfg, self.mask
        pb = doc_phien_ban(self.phien_ban) or (0, 0)
        chan = self.ho_so.servo_pins
        dry_ms = round(1000 * BOM_TAY_S) if pb >= (5, 17) else c["dry_ms"]
        dong = ["H OFF", "H MASK %d" % m, "H PINS %d %d" % (chan["pan"], chan["tilt"]),
                "H MAP %d %d %d" % (c["swap"], c["invL"], c["invR"]), "H PWMMAX %d" % c["pwmmax"],
                "H DRY %d" % dry_ms, "H TRIM 0 0", "H LIM %.4f %.4f" % (c["pan_lim"], c["tilt_lim"]),
                "H SIGN %d %d" % (c["pan_sign"], c["tilt_sign"]), "H TRIM %.4f %.4f" % (c["pan_trim"], c["tilt_trim"]),
                self.truc["pan"].config_line("pan"), self.truc["tilt"].config_line("tilt"),
                "H FIX %.4f" % self.truc["pan"].fixed, "H PAN %d" % c["pan_enabled"]]
        can = ["HOFF", "HMASK", "HPINS", "HMAP", "HPWMMAX", "HDRY", "HLIM", "HSIGN", "HTRIM", "HFIX", "HPAN"]
        if pb >= (5, 6):
            # Nhom tai co servo: servo tren o Thu cong theo kieu nhan-tha (H TTAP tu tay cam), khong tu giu xung
            # goc; Tu dong van theo goc cua loi. Chi cau hinh duoc khi tai TAT.
            dong += ["H THOLD %d" % (1 if m & 2 else 0), "H TTAP 0 0", "H PTAP 0 0"]
            can += ["HTHOLD", "HTTAP", "HPTAP"]
        wet = bool(self.a.bom_co_nuoc and m & 4)
        if pb >= (5, 27):
            # Trước H MOUNT: H SPRAY xóa mốc cũ trên bo (mốc được kiểm theo tầm phun).
            dong.append("H SPRAY %g %g" % self.tam_phun)
            can.append("HSPRAY")
        if pb >= (5, 28):
            # V5.28: chỗ nước rơi trên ảnh và hành vi khi không có lửa (đổi trong robot_profile.json, không cần nạp lại).
            dong += ["H AIM %.3f %.3f" % self.tam_voi, "H PATROL %d" % self.tuan_tra]
            can += ["HAIM", "HPATROL"]
        if pb >= (5, 17):
            dong += [self.lenh_moc, "H WATER %d" % wet]
            can += ["HMOUNT", "HWATER"]
        if pb >= (5, 23):
            dong.append("H NEAR %d %d" % self.nguong_gan)
            can.append("HNEAR")
        def xong():
            return (all(self.ack.get(k) == "1" for k in can) and self.ack_dem.get("HCAL", 0) >= 2
                    and (pb < (5, 17) or (self.tO > t_gui and bool(self.O.get("flags", 0) & 64) == (self.lenh_moc != "H MOUNT OFF")
                                           and bool(self.O.get("flags", 0) & 128) == wet
                                           and (pb < (5, 20) or bool(self.O.get("flags", 0) & 256) == wet)))
                    and self.tP > t_gui and self.P.get("mask") == m and self.P.get("hw") == 0
                    and self.P.get("pan_gpio") == chan["pan"]
                    and self.P.get("tilt_gpio") in (None, chan["tilt"]))
        wifi = isinstance(ket_noi, DuongUdp)
        for k in can + ["HCAL"]:
            self.ack.pop(k, None)
            self.ack_dem.pop(k, None)
        t_gui = time.time()
        if wifi:
            # Mất một ACK UDP không được hủy cả bản cấu hình; các lệnh này đều idempotent khi tải TẮT.
            het_han = time.time() + 8.0
            for d in dong:
                k = "H" + d.split()[1]
                for _ in range(4):
                    dem = self.ack_dem.get(k, 0)
                    self.ack.pop(k, None)
                    if not self.gui(d, ket_noi=ket_noi):
                        return False
                    self._cho(lambda k=k, dem=dem: self.ack_dem.get(k, 0) > dem
                              and self.ack.get(k) in ("0", "1"), 0.4, ket_noi=ket_noi)
                    if self.ack.get(k) == "1" or time.time() >= het_han:
                        break
                if self.ack.get(k) != "1":
                    break
                time.sleep(0.01)
        else:
            for d in dong:
                if not self.gui(d, ket_noi=ket_noi):
                    return False
                time.sleep(0.01)
        if self._cho(xong, 1.25 if wifi else 2.5, ket_noi=ket_noi):
            wet = wet and pb >= (5, 17)
            moi_s = BOM_MOI_S if pb >= (5, 18) else BOM_MOI_CU_S
            cooldown = 0.0 if pb >= (5, 18) else moi_s + 1
            if pb >= (5, 20):
                moi_s = None
            self.sb.bom = PumpPulseControl(duration=moi_s, cooldown=cooldown, wet=True) if wet else PumpPulseControl()
            self.tai_san_sang = True
            self.canh("tai")
            self.ghi("Đã cấu hình tải với MASK %d, PWM ≤ %d, giới hạn bơm %d ms, pan %s. Tải đang TẮT." % (
                m, c["pwmmax"], round(1000 * moi_s) if wet and moi_s is not None else 0 if wet else dry_ms,
                "BẬT" if c["pan_enabled"] else "khoá"))
            # V2.27: ghi rõ sơ đồ bánh đã gửi để đối chiếu khi xe quay ngược (video 06/12).
            self.ghi("Sơ đồ bánh: swap=%d invL=%d invR=%d (%s). Thử ở Thủ công: phím D / cần trái gạt phải -> xe quay PHẢI."
                     % (c["swap"], c["invL"], c["invR"], self.a.hw_config))
            return True
        if self.duong is ket_noi and ket_noi.song and self.tO and time.time() - self.tO <= O_MAT_S:
            thieu = [k for k in can if self.ack.get(k) != "1"] + ([] if self.ack_dem.get("HCAL", 0) >= 2 else ["HCAL"])
            self.canh("tai", "ESP32 chưa xác nhận cấu hình tải (%s) — không cho bật tải" % (", ".join(thieu) or "dòng P"))
        self.gui("H OFF", ket_noi=ket_noi)
        return False

    # ── xu ly dong vao
    def _xu_ly(self, d):
        if d.startswith("V "):
            self.log.ghi("<", d)                  # ly do reset (reset=...) phai con trong nhat ky
            moi = d[2:].strip()
            ket_noi = self.duong
            wifi = isinstance(ket_noi, DuongUdp)
            # Bao boot cua ESP32 co the den sau phan hoi V dau tien. Chi tinh la reset
            # khi da nhan trang thai tu xe hoac dang quay lai mot ket noi truoc.
            dang_nhan = bool(self.O) if wifi else bool(self.phien_ban)
            if "boot" in moi and (dang_nhan or (wifi and ket_noi.noi_lai)):
                # ESP32 tu khoi dong lai giua phien: moi cau hinh H da mat
                self.so_lan_reset += 1
                m = re.search(r"reset=(\w+)", moi)
                self.ly_do_reset = m.group(1) if m else "?"
                chu = "ESP32 vừa KHỞI ĐỘNG LẠI (%s)%s" % (
                    self.ly_do_reset, " — sụt nguồn, kiểm tra pin/dây trước khi chạy tiếp" if self.ly_do_reset == "BROWNOUT" else "")
                self.ghi(chu, "loi")
                self.canh("reset", chu)
                self._mat_tai("ESP32 khởi động lại")
                self.O, self.P, self.tO, self.tP = {}, {}, 0.0, 0.0
                self.phien_ban, self.t_V = moi.split(" boot")[0], time.time()
                if dang_nhan and ket_noi:           # ket noi moi se cau hinh sau bat tay
                    threading.Thread(target=self._khoi_dong_sau_noi, args=(ket_noi,), daemon=True).start()
                return
            self.phien_ban, self.t_V = moi.split(" boot")[0], time.time()
            return
        than = kiem_ma(d)
        dau, self.dong_dau = getattr(self, "dong_dau", False), False
        if than is None:
            if not dau:
                self.dem["dong_hong"] += 1
            return
        p = than.split()
        now = time.time()
        if p[0] == "O" and len(p) >= 15:
            try:
                o = {"ms": int(p[1]), "L": int(p[2]), "R": int(p[3]), "pan": float(p[4]), "tilt": float(p[5]),
                     "pump": int(p[6]), "tt": int(p[7]), "ly_do": int(p[8]), "votes": int(p[9]), "flags": int(p[10]),
                     "sector": int(p[11]), "block": int(p[12]), "cam_age": int(p[13]), "ngan_sach": int(p[14]),
                     "so_anh_ngam": int(p[15]) if len(p) > 15 else 0,
                     "ly_do_cho_nguoi": int(p[18]) if len(p) > 18 else 0}
            except ValueError:
                self.dem["dong_hong"] += 1
                return
            truoc = self.O.get("tt")
            # Một gói O lặp không được gia hạn quyền lái. millis() quay vòng ở 32 bit.
            if self.O and not 0 < ((o["ms"] - self.O["ms"]) & 0xFFFFFFFF) < 0x80000000:
                return
            self.O, self.tO = o, now
            if truoc != o["tt"]:
                tt0, t0 = self._t_tt
                if tt0 is not None:
                    k = TEN_TRANG_THAI[tt0] if 0 <= tt0 < len(TEN_TRANG_THAI) else str(tt0)
                    self.phien["thoi_gian_trang_thai"][k] = round(self.phien["thoi_gian_trang_thai"].get(k, 0) + now - t0, 1)
                self._t_tt = (o["tt"], now)
                if truoc is not None and truoc in (ST_MANUAL, ST_ESTOP) and 1 <= o["tt"] <= 7:
                    self.phien["so_auto"] += 1
            if truoc is not None and truoc != o["tt"]:
                self.log.ghi("<", than)
                self.ghi("Lõi: %s → %s (%s)" % (TEN_TRANG_THAI[truoc] if truoc < len(TEN_TRANG_THAI) else truoc,
                                                 TEN_TRANG_THAI[o["tt"]] if o["tt"] < len(TEN_TRANG_THAI) else o["tt"],
                                                 TEN_LY_DO[o["ly_do"]] if o["ly_do"] < len(TEN_LY_DO) else o["ly_do"]))
            elif int(now * 5) != int((now - 0.02) * 5):
                self.log.ghi("<", than)           # ghi O 5 lan/giay
            if o["tt"] == ST_ESTOP and self.cho_xac_nhan_dung:
                self.cho_xac_nhan_dung = 0.0
                self.canh("estop")
            return
        self.log.ghi("<", than)
        if p[0] == "P" and len(p) >= 11:
            try:
                truoc_p = self.P
                ms = int(p[1])
                if not 0 <= ms <= 0xFFFFFFFF:
                    raise ValueError("timestamp")
                if "ms" in truoc_p and not 0 < ((ms - truoc_p["ms"]) & 0xFFFFFFFF) < 0x80000000:
                    return
                self.P = {"ms": ms, "hw": int(p[2]), "link": int(p[3]), "A": int(p[4]), "B": int(p[5]), "pan_us": int(p[6]),
                          "tilt_us": int(p[7]), "pump": int(p[8]), "bom_tong_ms": int(p[9]),
                          "mask": int(p[11]) if len(p) > 11 else None,
                          "pan_gpio": int(p[13]) if len(p) > 13 else None,
                          "tilt_gpio": int(p[14]) if len(p) > 14 else None,
                          "coi": int(p[15]) if len(p) > 15 else 0,
                          "bao_coi": int(p[16]) if len(p) > 16 else 0,
                          "luot_coi": int(p[17]) if len(p) > 17 else 0}
                self.tP = now
                if self.P["pump"] and not truoc_p.get("pump"):
                    self.dau_nhip_bom_ms = truoc_p.get("bom_tong_ms", self.P["bom_tong_ms"])
                if self.P["pump"] or truoc_p.get("pump"):
                    self.nhip_bom_ms = max(0, self.P["bom_tong_ms"] - self.dau_nhip_bom_ms)
                self.phien["bom_tong_ms"] = max(self.phien["bom_tong_ms"], self.P["bom_tong_ms"])
            except ValueError:
                self.dem["dong_hong"] += 1
        elif p[0] == "R":
            try:
                self.Rr, self.tR = doc_dong_r(p), now
            except ValueError:
                self.dem["r_hong"] += 1
                return
            r = self.Rr
            self.ir_lich_su.append((now, r["L"], r["M"], r["R"]))
            for i, k in enumerate(("L", "M", "R")):
                if r[k] >= IR_CAO:
                    self.ir_t_cao[i] = now
            self.canh("r")
            self.mq_gan.append(r["mq"])
            del self.mq_gan[:-CUA_SO_KHOI]
            self._ghi_ls(now, r["L"], r["M"], r["R"], r["mq_raw"], r["mq_base"] if r["mq_state"] == 3 else None,
                         r["sonar"] if r["sonar_ok"] else None)
        elif p[0] == "K" and len(p) >= 3:
            self.ack[p[1]] = p[2]
            self.ack_dem[p[1]] = self.ack_dem.get(p[1], 0) + 1
            if p[1] == self.lenh_che_do:
                self.t_ack_che_do = now if p[2] == "1" else 0.0
            if p[1] in ("AUTO", "MANUAL", "CLEAR", "REFILL", "HON") and p[2] == "0":
                self.ghi("Lõi TỪ CHỐI lệnh %s" % p[1], "loi")
            elif p[1] == "ESTOP":
                self.cho_xac_nhan_dung = 0.0
                self.canh("estop")
        elif p[0] == "E":
            if self.tai_yeu_cau and p[1:4] == ["link", "tai", "tat"]:
                self._mat_tai("ESP32 báo quá hạn nhận lệnh từ app")
            self.ghi("Lỗi từ lõi: %s" % " ".join(p[1:]), "loi")
        elif p[0] == "N" and len(p) >= 8:
            try:
                self.Nw = {"trang_thai": int(p[1]), "ip": p[2], "rssi": int(p[3]), "chu": int(p[4]),
                           "co_app": int(p[5]), "sai_khoa": int(p[6]), "bi_bo": int(p[7])}
                if len(p) >= 10:
                    self.Nw.update(ly_do_mat=int(p[8]), so_lan_thu_noi=int(p[9]))
                self.tN = now
            except ValueError:
                self.dem["dong_hong"] += 1

    def _ghi_ls(self, now, L, M, R, mq, nen, sonar):
        with self.khoa:
            self.ls_seq += 1
            self.ls.append((self.ls_seq, round(now - self.t_bat_dau, 2), L, M, R, mq, nen,
                            None if sonar is None else round(sonar, 1), self.O.get("tt", -1), self.O.get("pump", 0)))

    def lich_su(self, tu):
        with self.khoa:
            mau = [x for x in self.ls if x[0] > tu]
            return {"seq": self.ls_seq, "bay_gio": round(time.time() - self.t_bat_dau, 2),
                    "nguong_khoi": self.nguong_khoi(), "don_vi_khoi": "mV" if self.Rr and self.Rr.get("mv") else "ADC",
                    "mau": mau}

    def nguong_khoi(self):
        return max(10, self.a.nguong_khoi_mv) if self.Rr and self.Rr.get("mv") else 150

    # ── dong S: cam bien that (hoac gia khi khong co ESP32)
    def _khoi_cho_loi(self, r):
        """Quy doi muc tang mV so voi nen sang phieu khoi cua loi.

        Trung vi 20 mau loai xung don le. Muc 150 bat phieu khoi, muc 600 bao
        khoi day. Nguong khoi day toi thieu 120 mV giu dung y nghia khi tang do
        nhay. Gioi han so co dau 16 bit de goi S khong tran o nen hoac tin hieu cao.
        """
        if not r.get("mv"):
            return r["mq"], r["mq_base"]
        mau = sorted(self.mq_gan[-CUA_SO_KHOI:]) or [r["mq"]]
        threshold = max(10, self.a.nguong_khoi_mv)
        delta = mau[len(mau) // 2] - r["mq_base"]
        value = int(round(delta * 150.0 / threshold))
        dense_threshold = max(NGUONG_KHOI_DAY_MV, threshold * 4)
        if delta < dense_threshold:
            value = min(value, 599)
        return max(-32768, min(32767, value)), 0

    def _ir_gui(self, now):
        """(L, M, R) gửi cho lõi. V2.20: kênh nào CHẬP CHỜN như lửa thật, hoặc VỪA chuyển từ "chưa báo" sang báo trong
        IR_KHOI_PHAT_S (lửa mạnh làm DO nằm im ở mức thấp), thì gửi số thật ngay, không chờ camera. Kênh báo liên tục
        lâu hơn mà không chập chờn (nắng) bị giữ ở 4095 — trừ khi camera vừa xác nhận lửa trong IR_GIU_SAU_CAMERA_S.
        (V2.19 che cả ba kênh tới khi camera xác nhận trong 1 s: IR đọc 82 trước mũi xe mà lõi vẫn 0 phiếu.)"""
        r = self.Rr
        if r is None:
            return (4095, 4095, 4095)
        tho = (r["L"], r["M"], r["R"])
        d = self.duong
        if not d or not d.co_tai_that or isinstance(d, DuongGiaLap) or getattr(self.a, "ir_doc_lap", False):
            return tho
        t_cam = getattr(self, "t_cam_lua", None)
        if t_cam is not None and 0 <= now - t_cam <= IR_GIU_SAU_CAMERA_S:
            return tho
        mau = [m for m in getattr(self, "ir_lich_su", ()) if 0 <= now - m[0] <= IR_CUA_SO_S]
        t_cao = getattr(self, "ir_t_cao", (None, None, None))
        def cho_qua(i):
            vua_xuat_hien = t_cao[i] is not None and 0 <= now - t_cao[i] <= IR_KHOI_PHAT_S
            return vua_xuat_hien or ir_chap_chon([m[i + 1] for m in mau])
        return tuple(tho[i] if cho_qua(i) else 4095 for i in range(3))

    def _ir_cho_camera(self, now):
        """Cho giao diện: IR thấy gì đó (<= ngưỡng) nhưng cả ba kênh đang bị giữ lại vì đứng yên như nắng."""
        r = self.Rr
        if r is None:
            return False
        gui = self._ir_gui(now)
        return min(gui) >= 4095 and min(r["L"], r["M"], r["R"]) <= IR_NGUONG_BAT

    def _nghi_hop_ir(self, ex, now):
        """Camera đang "nghi" có hộp lửa ở ex (-1..1): cảm biến IR đúng hướng (đã qua lọc nắng) có thấy lửa mạnh không."""
        if self.Rr is None or now - self.tR > R_CU_S:
            return False
        adc = self._ir_gui(now)
        pan = float(self.O.get("pan", 0.0)) if 0 <= now - self.tO <= O_MAT_S else 0.0
        huong = pan + goc_anh(ex)
        i = 0 if huong < -IR_GOC_BIEN else 2 if huong > IR_GOC_BIEN else 1
        return adc[i] <= IR_NGHI_ADC and adc[i] <= min(adc) + 300

    def _dong_s(self, now):
        if self.duong.co_tai_that:
            if isinstance(self.duong, DuongGiaLap):
                self.duong.gia_lua = self.gia_lua
            r = self.Rr
            if r is None or now - self.tR > R_CU_S:
                # khong co cam bien hop le: bao loi cho loi, KHONG tu dien so
                return "S 4095 4095 4095 0 0 0 0 0 0 0.0"
            mq_ok = mq_dung_duoc(r)
            khoi, nen = self._khoi_cho_loi(r)
            # Kênh IR đứng yên (nắng) giữ ở mức không thấy lửa; kênh chập chờn như lửa gửi số thật (xem _ir_gui).
            adc = self._ir_gui(now)
            # Bo thật dùng lần phát siêu âm gốc. Firmware cũ đọc mười số đầu như trước.
            nguon_echo = " LOCAL_SONAR" if isinstance(self.duong, (DuongCom, DuongUdp)) else ""
            return "S %d %d %d 1 %d %d %d %d %d %.1f%s" % (
                *adc, khoi, nen, int(mq_ok), int(mq_ok),
                r["sonar_ok"], r["sonar"] if r["sonar_ok"] else 0.0, nguon_echo)
        # pc_core: cam bien gia co dinh, nut "Lua gia" tren giao dien. Lua gia cach 30 cm ngay truoc mat: cam bien
        # lua GIUA phai thay lua gan (400 < fireNearAdc 1000). Tu HIL V5.8, echo 30 cm ma cam bien giua yeu (vd 1500)
        # bi coi la VAT CHAN (di vong, khong phun).
        if int(now * 20) != int((now - 0.02) * 20):
            self._ghi_ls(now, 4095, 400 if self.gia_lua else 4095, 4095, 840 if self.gia_lua else 300, 300,
                         30.0 if self.gia_lua else 150.0)
        if self.gia_lua:
            return "S 4095 400 4095 1 840 300 1 1 1 30.0"
        return "S 4095 4095 4095 1 300 300 1 1 1 150.0"

    def _camera_gia(self, now):
        """Chi khi khong co ESP32 that va khong co bo nhan dien that: camera gia theo nut Lua gia."""
        if self.a.camera in ("udp", "ket-hop") or (self.duong.co_tai_that and not isinstance(self.duong, DuongGiaLap)):
            return
        if self.cam_cuoi and now - self.cam_cuoi[0] < 1.0:      # dang co ket qua that (camera da noi): khong tron
            return
        if now - getattr(self, "_t_cam_gia", 0) >= 0.125:
            self._t_cam_gia = now
            with self.khoa_cam:
                self.cam_seq += 1
                self.gui("C %d %d 1 %d %.3f 0.000 80" % (self.cam_session, self.cam_seq, int(self.gia_lua), 0.0))

    def nguon_camera(self, now):
        """'noi-bo' / 'udp' / 'ket-hop' khi dang co ket qua that (< 1 s); 'giả' khi chay gia lap; con lai theo --camera."""
        d = self.duong
        if self.cam_cuoi and now - self.cam_cuoi[0] < 1.0 and self.a.camera in ("noi-bo", "udp", "ket-hop"):
            return self.a.camera
        if (not d or not d.co_tai_that or isinstance(d, DuongGiaLap)) and self.a.camera not in ("udp", "ket-hop"):
            return "giả"
        return self.a.camera

    def khi_co_goi_nhan_dien(self, r):
        """Goi tu bo nhan dien ngoai (CameraUdp): trang thai hoac ket qua."""
        if r.get("t") == "trang_thai":
            self.nd_ngoai = dict(r, luc=time.time())
            return
        try:
            ok, lua = int(r.get("ok", 1)), int(r.get("fire", 0))
            x, y, tuoi = float(r.get("x", 0)), float(r.get("y", 0)), int(r.get("age_ms", 80))
        except (TypeError, ValueError):
            return
        self.cam_tt = r.get("tt")
        # V2.20: bộ nhận diện đang "nghi" (chưa đủ 2 s / 6 mẫu / 60 %) nhưng có hộp LỬA, và cảm biến IR đúng hướng
        # (đã qua lọc nắng) thấy lửa mạnh: hai cảm biến độc lập cùng chỉ một chỗ -> tính như camera thấy lửa.
        nghi = r.get("nghi")
        if not ok and r.get("tt") == 1 and isinstance(nghi, list) and len(nghi) == 2:
            try:
                nx, ny = float(nghi[0]), float(nghi[1])
            except (TypeError, ValueError):
                nx = ny = None
            if nx is not None and -1.0 <= nx <= 1.0 and -1.0 <= ny <= 1.0 and self._nghi_hop_ir(nx, time.time()):
                ok, lua, x, y = 1, 1, nx, ny
                self.t_nghi_ir = time.time()
        self.khi_co_camera(ok, lua, x, y, tuoi, r.get("box"))
        khoi = r.get("khoi")
        if isinstance(khoi, list):
            self.cam_khoi = (time.time(), huong_khoi(khoi, (self.O or {}).get("pan", 0.0)))

    def khoi_moi(self, now):
        """Khói camera thấy trong 1,5 s gần nhất (để giao diện vẽ và báo hướng)."""
        if not self.cam_khoi or now - self.cam_khoi[0] > 1.5:
            return []
        return self.cam_khoi[1]

    def khi_co_camera(self, ok, lua, x, y, tuoi, box=None):
        """Ket qua nhan dien (trong app hoac UDP ngoai) -> dong C. Goi tu luong khac luong chinh."""
        tuoi += self.a.tre_mang_ms
        if tuoi > CAM_TOI_DA_MS or not (-1.5 <= x <= 1.5 and -1.5 <= y <= 1.5):
            return
        with self.khoa_cam:              # seq phai tang dung thu tu: luong nhan dien, luong UDP, camera gia
            now = time.time()
            self.cam_seq += 1
            self.cam_cuoi = (now, ok, lua, x, y, tuoi, box)
            if ok and lua:
                self.t_cam_lua = now - tuoi / 1000.0
            with self.cam.khoa:
                nguon = (self.cam_session, self.cam.the_he)
                if self.cam.khung is not None:
                    self.cam_dich.nhan(nguon, self.cam.luc_doi, now, tuoi, ok, lua, x, y)
            d = self.duong
            if d and (not isinstance(d, DuongUdp) or self.phien_ban):
                self.gui("C %d %d %d %d %.3f %.3f %d" % (self.cam_session, self.cam_seq, ok, lua, x, y, tuoi), ket_noi=d)

    # ── vong chinh 50 Hz
    def _vong(self):
        t_ke = time.monotonic()
        while self.chay:
            t_ke += 0.02
            ngu = t_ke - time.monotonic()
            if ngu > 0:
                time.sleep(ngu)
            else:
                t_ke = time.monotonic()
            now = time.time()
            d = self.duong
            if d is None or not d.song:
                continue
            while True:
                try:
                    self._xu_ly(d.rx.get_nowait())
                except queue.Empty:
                    break
            if not self.phien_ban or d is not self.duong or not d.song:
                continue
            s = self._dong_s(now)
            self._camera_gia(now)
            self._xu_ly_tay_cam()
            with self.khoa_lai:
                now = time.time()  # dòng O vừa được đọc ở trên có thể mới hơn mốc đầu vòng
                lenh = self._lenh_tay(now)
                if self.gui(s, *lenh, ket_noi=d) and lenh and lenh[-1].startswith("M "):
                    self.M_truoc = lenh[-1]
            self._canh_gac(now)

    def _xu_ly_tay_cam(self):
        while True:
            try:
                ev = self.tay.su_kien.get_nowait()
            except queue.Empty:
                return
            if ev == "DUNG":
                self.dung_khan("nút B trên tay cầm")
            elif ev == "MAT" and self.tay_bat:
                self.dung_khan("mất tay cầm khi đang lái")
            elif ev == "BAT":
                if not self.tay.trung_tinh():
                    self.ghi("Tay cầm: thả cần và LB về tâm rồi mới bấm A", "canh")
                    continue
                # A = y dinh ro rang cua nguoi lai: go dung khan, ve tay, bat tai duoc phep
                self.tay_bat = True
                self._gui_che_do("CLEAR" if self.O.get("tt") == ST_ESTOP else "MANUAL")
                self.ghi("Tay cầm: bật lái tay (giữ LB để lái)")
                if self.mask is not None and not self.tai_yeu_cau:
                    threading.Thread(target=self._bat_tai_tu_tay_cam, daemon=True).start()

    def _bat_tai_tu_tay_cam(self):
        if not self._cho(lambda: self.tay_bat and self._tay_xac_nhan(time.time()), 1.5):
            return self.ghi("Tay cầm: lõi chưa về Thủ công, chưa bật tải", "loi")
        ok, loi = self.bat_tai()
        if not ok:
            self.ghi("Tay cầm: không bật tải — %s" % loi, "loi")

    def _xoa_lenh_lai(self):
        self.phien_lai += 1
        self.web_san_sang = self.can_san_sang = self.tay_da_xac_nhan = False
        self.web_seq = -1
        self.web = {"L": 0, "R": 0, "bom": False, "t": 0.0}
        self.sb_bom_truoc = 0
        self.web_bom_duoc = False
        for dong in self.sb.tha(time.time(), self.tay.rb):
            self.gui(dong)

    def _gui_che_do(self, ten, ket_noi=None):
        with self.khoa_lai:
            self._xoa_lenh_lai()
            self.che_do_yeu_cau = "MANUAL" if ten == "CLEAR" else ten
            self.cho_ban_giao = self.che_do_yeu_cau == "MANUAL"
            self.lenh_che_do = ten
            self.t_doi_che_do = self.t_gui_lai_tay = time.time()
            self.t_ack_che_do = 0.0
            self.ack.pop(ten, None)
            return self.gui("A " + ten, ket_noi=ket_noi)

    def che_do_thuc(self, now):
        if not (self.duong and self.duong.song and self.O and 0 <= now - self.tO <= O_MAT_S):
            return None
        tt = self.O["tt"]
        if tt == ST_ESTOP:
            return "ESTOP"
        return ("MANUAL" if tt == ST_MANUAL else "AUTO") if 0 <= tt < len(TEN_TRANG_THAI) else None

    def _tay_xac_nhan(self, now):
        return (self.che_do_yeu_cau == "MANUAL" and self.t_ack_che_do >= self.t_doi_che_do > 0
                and self.tO > self.t_ack_che_do and self.che_do_thuc(now) == "MANUAL")

    def quyen_tay(self):
        """Servo / bom tay duoc phep luc nay: nhom tai co, tai dang BAT va ESP32 bao hw=1, loi o Thu cong,
        tay cam da bat (A), firmware co H PTAP/TTAP (>= V5.6)."""
        m = self.mask
        now = time.time()
        ok = (m is not None and self.tai_yeu_cau and self.P.get("hw") == 1 and self.P.get("link") == 1
              and 0 <= now - self.tP <= O_MAT_S and self._tay_xac_nhan(now) and self.can_san_sang
              and self.tay_bat and self.tay.co and (doc_phien_ban(self.phien_ban) or (0, 0)) >= (5, 6))
        return {"pan": bool(ok and m & 10), "tilt": bool(ok and m & 2), "bom": bool(ok and m & 4)}

    def _lenh_tay(self, now):
        if not self._tay_xac_nhan(now):
            if self.tay_da_xac_nhan:
                self._xoa_lenh_lai()
            return self.sb.tha(now, self.tay.rb)
        self.tay_da_xac_nhan = True
        self.cho_ban_giao = False
        pan_m = bom = 0
        if self.tay_bat and self.tay.co:
            mau_moi = 0 <= time.monotonic() - self.tay.luc_doc <= .2
            self.can_san_sang = mau_moi and (self.can_san_sang or self.tay.trung_tinh())
            L, R = self.tay.banh() if self.can_san_sang else (0, 0)
            pan, tilt = self.tay.servo() if self.can_san_sang else (0, 0)
            quyen = self.quyen_tay()
            quyen["bom"] &= not (self.P.get("A") or self.P.get("B"))
            lenh, pan_m, bom = self.sb.buoc(now, pan, tilt, self.tay.bom(), quyen, L, R,
                                            pan_goc=bool(self.hwcfg.get("pan_enabled")))
        else:
            web = self.web
            fresh = self.web_san_sang and 0 <= time.monotonic() - web["t"] <= WEB_LAI_HET_S
            L, R = (web["L"], web["R"]) if fresh else (0, 0)
            wet = bool(self.O["flags"] & 128 and self.tai_yeu_cau and self.P.get("hw") and self.P.get("link")
                       and self.mask is not None and self.mask & 4 and 0 <= now - self.tP <= O_MAT_S)
            quyen = dict(TayServoBom.KHONG, bom=wet and not (self.P.get("A") or self.P.get("B")))
            if not fresh or not quyen["bom"] or L or R:
                self.web_bom_duoc = False
            lenh, pan_m, bom = self.sb.buoc(now, 0, 0, self.web_bom_duoc and web["bom"], quyen, L, R)
        if bom and not self.sb_bom_truoc:
            self.ghi("Bơm tay ON liên tục đến khi thả nút" if self.sb.bom.duration is None
                     else "Bơm tay bắt đầu, giới hạn %.1f s" % self.sb.bom.duration)
        self.sb_bom_truoc = bom
        self.seq = (self.seq + 1) & 0xFFFFFFFF   # lõi so seq 32 bit; quay vòng 16 bit làm mất lệnh lái sau ~1,8 h
        m = "M %d %d %d %d 0 %d" % (self.seq, L, R, pan_m, bom)   # tiltRate 0: servo tren di bang H TTAP
        return [*lenh, m]

    def ghi_tom_tat(self):
        p = self.log.duong_dan.replace(".log", "_tomtat.json")
        try:
            with open(p, "w", encoding="utf-8") as fh:
                json.dump(self.tom_tat(), fh, ensure_ascii=False, indent=2)
            return p
        except Exception:
            return None

    def _canh_gac(self, now):
        if self.lenh_che_do == "MANUAL" and self.t_doi_che_do and not self.t_ack_che_do:
            with self.khoa_lai:
                wait = now - self.t_doi_che_do
                if self.lenh_che_do == "MANUAL" and not self.t_ack_che_do and 0 < wait < 1.2 and now - self.t_gui_lai_tay > .3:
                    self.t_gui_lai_tay = now
                    self.gui("A MANUAL")
        if (self.cho_ban_giao and self.che_do_yeu_cau == "MANUAL" and self.tai_yeu_cau and not self._tay_xac_nhan(now)
                and now - self.t_doi_che_do >= 1.2):
            self.dung_khan("lõi chưa xác nhận bàn giao lái tay")
        if now - getattr(self, "_t_tom_tat", 0) >= 10:     # dong cua so cmd dot ngot van con so lieu phien
            self._t_tom_tat = now
            self.ghi_tom_tat()
        d = self.duong
        if self.tO and now - self.tO > O_MAT_S:
            self.canh("o", "Không nhận dòng O từ lõi %.1f s" % (now - self.tO))
        else:
            self.canh("o")
        if d.co_tai_that:
            if self.tO and now - self.tO <= O_MAT_S and (self.Rr is None or now - self.tR > R_CU_S):
                self.canh("r_cu", "Cảm biến thật không có số mới — lõi đang nhận \"cảm biến không hợp lệ\"", "canh")
            else:
                self.canh("r_cu")
            r = self.Rr
            if r is not None and r.get("mv") and r.get("lost") and r["mq_state"] == 3:
                self.canh("mq", "MQ-2 trong không khí sạch thấp hơn ngưỡng đo của ESP32 (bình thường với module này). "
                                "Vẫn báo khói khi tăng ≥ %d mV, nhưng không phân biệt được với hở dây AO — "
                                "thử bằng gas bật lửa trước khi chạy." % self.nguong_khoi(), "canh")
            elif r is not None and r["mq_state"] == 3 and not mq_dung_duoc(r):
                self.canh("mq", "MQ-2 đọc %d (gần 0 V) dù đã sấy xong — mất nguồn 5 V, lỏng dây AO hoặc mất GND chung. "
                                "Lõi đang coi khói là KHÔNG hợp lệ." % r["mq_raw"], "canh")
            else:
                self.canh("mq")
        # dung khan chua duoc xac nhan: gui lai moi 200 ms
        if self.cho_xac_nhan_dung and now - self.cho_xac_nhan_dung > 0.2:
            self.cho_xac_nhan_dung = now
            self.gui("A ESTOP")
            if d.co_tai_that:
                self.gui("H OFF")
            self.canh("estop", "Lõi CHƯA xác nhận dừng khẩn — đang gửi lại. Nếu xe còn chạy: NGẮT NGUỒN.")
        # tai bat ma khong ai giam sat
        hw_dang_bat = self.che_do_yeu_cau != "ESTOP" and (
            self.tai_yeu_cau or (self.P.get("hw") == 1 and now - self.tP < 0.5))
        if hw_dang_bat and not (self.tay_bat and self.tay.co) and self.luc_ui and now - self.luc_ui > UI_MAT_S:
            self.dung_khan("giao diện giám sát mất %.1f s và tay cầm chưa bật" % (now - self.luc_ui))
        if hw_dang_bat and not self.luc_ui and not (self.tay_bat and self.tay.co):
            self.dung_khan("không có ai giám sát")
        # tai da bat: ESP32 phai bao hw=1, neu khong la co gi sai
        if self.tai_yeu_cau and self.P.get("hw") == 1 and now - self.tP < 0.5:
            self.hw_da_bat = True
        if self.tai_yeu_cau and self.tP and now - getattr(self, "t_bat_tai", now) > 1.0 and self.P.get("hw") != 1:
            if self.hw_da_bat:
                self._mat_tai("ESP32 báo đầu ra tải đã tắt")
            else:
                self.ghi("ESP32 không báo tải BẬT sau lệnh H ON — tắt tải", "loi")
                self._mat_tai("ESP32 không xác nhận H ON")
            self.gui("H OFF")
        # tat tai chua duoc xac nhan: gui lai H OFF moi 200 ms toi khi dong P moi bao hw=0
        if self.cho_tat_tai and d.co_tai_that:
            if self.tP > self.cho_tat_tai and self.P.get("hw") == 0:
                self.cho_tat_tai = 0.0
                self.canh("tat_tai")
            elif now - self.t_gui_tat > 0.2:
                self.t_gui_tat = now
                self.gui("H OFF")
                if now - self.cho_tat_tai > 1.0:
                    self.canh("tat_tai", "ESP32 CHƯA xác nhận tắt tải — đang gửi lại. Nếu xe còn chạy: DỪNG KHẨN / ngắt nguồn.")

    # ── lenh cua nguoi van hanh
    def _mat_tai(self, ly_do):
        if self.tai_yeu_cau:
            self.ly_do_tat_tai = ly_do
            self.ghi("Tải TẮT: %s" % ly_do, "loi")
        self.tai_yeu_cau = False
        self.tay_bat = False
        with self.khoa_lai:
            self.doi_dung += 1
            self._xoa_lenh_lai()
        self.tai_san_sang = False if ly_do in ("mất đường truyền", "ESP32 khởi động lại") else self.tai_san_sang

    def dung_khan(self, ly_do):
        with self.khoa_lai:
            self.dem["estop"] += 1
            self.phien["ly_do_estop"].append("%s %s" % (time.strftime("%H:%M:%S"), ly_do))
            self.ghi("DỪNG KHẨN: %s" % ly_do, "loi")
            if self.duong and self.duong.co_tai_that:
                self.gui("H OFF")
            self.gui("A ESTOP")
            self.gui("A ESTOP")
            self._mat_tai("dừng khẩn")
            self.che_do_yeu_cau = "ESTOP"
            self.lenh_che_do = "ESTOP"
            if self.O.get("tt") != ST_ESTOP:
                self.cho_xac_nhan_dung = time.time()
        return True, ""

    def bat_tai(self):
        doi_dung = self.doi_dung
        if self.mask is None:
            return False, self.ly_do_khoa_tai or "App chạy với --tai tat: không có tải nào được phép"
        ket_noi = self.duong
        if not (ket_noi and ket_noi.song and ket_noi.co_tai_that):
            return False, "Không có ESP32"
        if self.che_do_yeu_cau == "MANUAL" and not self._tay_xac_nhan(time.time()):
            self._cho(lambda: self._tay_xac_nhan(time.time()) or self.che_do_yeu_cau != "MANUAL"
                      or self.doi_dung != doi_dung or self.O.get("tt") == ST_ESTOP, 1.2, ket_noi=ket_noi)
        now = time.time()
        loi = None
        if self.O.get("tt") == ST_ESTOP:
            loi = "Đang dừng khẩn — gỡ dừng khẩn trước"
        elif not self._tay_xac_nhan(now):
            loi = "Chờ ESP32 xác nhận Thủ công trước khi bật tải"
        elif now - self.tO > O_MAT_S:
            loi = "Không có dòng O từ lõi"
        elif self.Rr is None or now - self.tR > R_CU_S:
            loi = "Cảm biến thật chưa có số mới"
        elif self.tay_bat and not self.tay.trung_tinh():
            loi = "Thả LB và cần về tâm"
        if loi:
            return False, loi
        if not self.tai_san_sang and not self.cau_hinh_tai(ket_noi):
            return False, "ESP32 chưa xác nhận cấu hình tải"
        self.ack.pop("HON", None)
        with self.khoa_lai:
            if (self.doi_dung != doi_dung or not self._tay_xac_nhan(time.time())
                    or self.duong is not ket_noi or self.cho_xac_nhan_dung or self.cho_tat_tai):
                return False, "Trạng thái xe đã thay đổi trong lúc cấu hình tải"
            if self.tay_bat and self.tay.co and not self.tay.trung_tinh():
                return False, "Thả hai cần, LB và RB trước khi bật tải"
            self._xoa_lenh_lai()
            self.can_san_sang = self.tay_bat and self.tay.co and self.tay.trung_tinh()
            if not self.gui("H ON", ket_noi=ket_noi):
                return False, "Mất đường truyền tới ESP32"
            self.t_bat_tai = time.time()
            self.tai_yeu_cau = True
            self.ly_do_tat_tai = ""
            self.hw_da_bat = False
        if (not self._cho(lambda: self.ack.get("HON") == "1", 1.0, ket_noi=ket_noi)
                or not self.tai_yeu_cau or self.doi_dung != doi_dung):
            self._mat_tai("ESP32 không trả K HON 1")
            self.gui("H OFF", ket_noi=ket_noi)
            return False, "ESP32 không xác nhận H ON"
        self.ghi("TẢI THẬT BẬT (MASK %d). SPACE hoặc nút B để dừng khẩn." % self.mask, "canh")
        return True, ""

    def tat_tai(self):
        with self.khoa_lai:
            self.gui("H OFF")
            self._mat_tai("người vận hành tắt")
            self.cho_tat_tai = self.t_gui_tat = time.time()
        self.ghi("Tải thật TẮT")
        return True, ""

    def lenh(self, ten):
        tt = self.O.get("tt")
        if ten == "ESTOP":
            return self.dung_khan("nút trên giao diện")
        if ten == "TAI_TAT":
            return self.tat_tai()
        if ten == "TAI_BAT":
            return self.bat_tai()
        if ten == "MQ_NEN":
            return self.lay_nen_mq()
        if ten in ("NUOC_CO", "NUOC_TAT"):
            if self.mask is None or not (self.mask & 4) or (doc_phien_ban(self.phien_ban) or (0, 0)) < (5, 17):
                return False, "Mồi ống cần nhóm tải có bơm và bo chính V5.17 trở lên"
            with self.khoa_cau_hinh_tai:
                d = self.duong
                now = time.time()
                if (not self._tay_xac_nhan(now) or self.tai_yeu_cau or self.P.get("hw") != 0
                        or not 0 <= now - self.tP <= O_MAT_S):
                    return False, "Chọn Thủ công và tắt tải trước khi đổi chế độ nước"
                self.tai_san_sang = False
                self.a.bom_co_nuoc = ten == "NUOC_CO"
                ok = self._gui_cau_hinh_tai(d)
            return ok, "" if ok else "ESP32 chưa xác nhận cấu hình bơm"
        if ten in ("LUA_GIA_BAT", "LUA_GIA_TAT"):
            if self.duong and self.duong.co_tai_that and not isinstance(self.duong, DuongGiaLap):
                return False, "Xe thật dùng cảm biến thật, không có lửa giả"
            self.gia_lua = ten == "LUA_GIA_BAT"
            return True, ""
        if ten not in ("AUTO", "MANUAL", "CLEAR", "REFILL"):
            return False, "lệnh không hợp lệ"
        if ten in ("AUTO", "MANUAL") and tt == ST_ESTOP:
            return False, "Đang dừng khẩn — bấm \"Gỡ dừng khẩn\" trước"
        if ten == "CLEAR" and self.tay_bat and not self.tay.trung_tinh():
            return False, "Thả LB và cần về tâm trước khi gỡ dừng khẩn"
        if ten == "REFILL" and tt != ST_MANUAL:
            return False, "Chỉ nạp lại ngân sách bơm ở Thủ công"
        if ten == "REFILL":
            self.ack.pop(ten, None)
            sent = self.gui("A REFILL")
        else:
            sent = self._gui_che_do(ten)
        if not sent:
            return False, "Không gửi được — mất đường truyền"
        if ten == "CLEAR":
            self.canh("estop")
        self.ghi("Gửi lệnh A %s" % ten)
        if self._cho(lambda: ten in self.ack, 0.6):
            return (True, "") if self.ack[ten] == "1" else (False, "Lõi từ chối %s" % ten)
        return False, "Lõi chưa xác nhận %s" % ten

    def lay_nen_mq(self):
        """H SENS BASE: firmware lay 100 mau moi (khoang 5 s) lam nen MQ-2. Chi khi tai TAT, khong khi sach."""
        d, r, now = self.duong, self.Rr, time.time()
        if not (d and d.song and d.co_tai_that):
            return False, "Không có ESP32"
        if self.tai_yeu_cau or (self.P.get("hw") == 1 and now - self.tP < 0.5):
            return False, "Tắt tải thật trước: motor/bơm chạy làm lệch nền MQ-2"
        if self.O.get("tt") not in (ST_MANUAL, ST_ESTOP):
            return False, "Chỉ lấy nền ở Thủ công hoặc khi đang dừng khẩn"
        if r is None or now - self.tR > R_CU_S:
            return False, "Chưa có số MQ-2 mới"
        if r["mq_state"] == 1:
            return False, "MQ-2 đang làm nóng, còn %d s" % mq_lam_nong_con(r)
        if not r.get("mv") and r["mq_raw"] < 20:
            return False, "MQ-2 đang đọc gần 0 V — sửa nguồn/dây AO trước khi lấy nền"
        self.ack.pop("HSENSBASE", None)
        self.gui("H SENS BASE")
        if not self._cho(lambda: "HSENSBASE" in self.ack, 1.0):
            return False, "ESP32 chưa xác nhận H SENS BASE"
        if self.ack["HSENSBASE"] != "1":
            return False, "ESP32 từ chối: chưa đủ 120 s kể từ khi khởi động"
        self.ghi("Đang lấy lại nền MQ-2 (khoảng 5 s). Giữ không khí sạch, không bật tải.")
        return True, ""

    def kiem_tra(self, now):
        """Bang 'Kiem tra truoc khi chay': moi muc (ten, muc, chi tiet). muc: dat | canh | loi | bo."""
        d, r, o = self.duong, self.Rr, self.O
        that = bool(d and d.co_tai_that and not isinstance(d, DuongGiaLap))
        ds = []

        def them(ten, muc, chi_tiet=""):
            ds.append({"ten": ten, "muc": muc, "chi_tiet": chi_tiet})
        song = bool(d and d.song and self.phien_ban and self.tO and now - self.tO <= O_MAT_S)
        them("Liên lạc với lõi", "dat" if song else "loi",
             ("%s · %s" % (d.ten, self.phien_ban)) if song else "không có dòng O")
        if self.dem["dong_hong"]:
            them("Đường truyền sạch", "canh", "%d dòng hỏng mã kiểm tra" % self.dem["dong_hong"])
        else:
            them("Đường truyền sạch", "dat", "0 dòng hỏng")
        if self.so_lan_reset:
            them("ESP32 ổn định", "loi" if self.ly_do_reset == "BROWNOUT" else "canh",
                 "đã khởi động lại %d lần (%s)" % (self.so_lan_reset, self.ly_do_reset))
        else:
            them("ESP32 ổn định", "dat", "không khởi động lại")
        if not (d and d.co_tai_that):
            them("Cảm biến thật", "bo", "không có ESP32 — cảm biến giả")
        elif r is None or now - self.tR > R_CU_S:
            them("Cảm biến thật", "loi", "không có dòng R mới")
        else:
            bao_hoa = [k for k in ("L", "M", "R") if r[k] < 50]
            them("Cảm biến lửa", "canh" if bao_hoa else "dat",
                 ("%s gần 0: lửa rất gần, nắng/đèn mạnh hoặc chập" % "/".join(bao_hoa)) if bao_hoa
                 else "%d / %d / %d" % (r["L"], r["M"], r["R"]))
            dv = " mV" if r.get("mv") else ""
            if r["mq_state"] == 1:
                them("Khói MQ-2", "canh", "đang làm nóng, còn %d s" % mq_lam_nong_con(r))
            elif r["mq_state"] == 2:
                them("Khói MQ-2", "canh", "đang lấy nền")
            elif mq_dung_duoc(r) and r.get("lost"):
                them("Khói MQ-2", "canh", "nền ở đáy thang đo (chân ~0 V) — vẫn báo khói khi tăng ≥ %d%s; "
                     "thử gas trước khi chạy để chắc dây AO còn nối" % (self.nguong_khoi(), dv))
            elif mq_dung_duoc(r):
                them("Khói MQ-2", "dat", "%d%s, nền %d%s · báo khói khi vượt nền %d%s" % (
                    r["mq"], dv, r["mq_base"], dv, self.nguong_khoi(), dv))
            else:
                them("Khói MQ-2", "loi", "đọc %d — mất nguồn hoặc lỏng dây AO" % r["mq_raw"])
            if r["sonar_ok"]:
                them("Siêu âm", "dat", "%.0f cm" % r["sonar"])
            elif r.get("sonar_ngoai_tam"):
                them("Siêu âm", "canh", "Xung ngoài tầm %.1f ms. Chưa đo được khoảng cách phía trước." % (r["sonar_xung_us"] / 1000))
            elif r.get("sonar_xung_us"):
                them("Siêu âm", "canh", "Đã nhận xung %.1f ms sai thời điểm hoặc độ rộng." % (r["sonar_xung_us"] / 1000))
            else:
                them("Siêu âm", "canh", "Chưa nhận được phép đo hợp lệ từ HC-SR04.")
        if self.a.camera == "ket-hop" and that:
            if self.cau_noi is not None and self.cau_noi.poll() is not None:
                self.cau_noi_loi = "cầu nối đã dừng (mã %s) — xem logs/nhan_dien/cau_noi_*.log" % self.cau_noi.returncode
            s = self.nd_ngoai
            tt_ten = {2: "đã xác nhận lửa", 1: "đang nghi", 0: "không thấy lửa"}
            t = (now - self.cam_cuoi[0]) if self.cam_cuoi else None
            if not s or now - s["luc"] > 3:
                them("Camera nhận diện", "canh", "bộ nhận diện KẾT HỢP chưa chạy / không trả lời" +
                     ((" — " + self.cau_noi_loi) if getattr(self, "cau_noi_loi", "") else ""))
            elif s.get("nap") == "loi":
                them("Camera nhận diện", "loi", "lỗi bộ nhận diện: %s" % (s.get("thong_bao") or s.get("loi") or "?")[:120])
            elif s.get("nap") != "san_sang":
                them("Camera nhận diện", "canh", "đang nạp model %s…" % (s.get("che_do") or ""))
            elif t is None or t >= 1:
                them("Camera nhận diện", "canh", "%s sẵn sàng nhưng chưa có ảnh — bấm 'Nối camera'. Tự động KHÔNG phun nếu thiếu camera"
                     % (s.get("che_do") or "KẾT HỢP"))
            else:
                # du_phong: may nay khong nap duoc YOLO -> cau noi tam dung MAU cua bo nhan dien (canh bao, khong 'dat')
                them("Camera nhận diện", "canh" if s.get("du_phong") else "dat", "%s · %s · %.1f khung/s · %.0f ms/khung%s" % (
                    s.get("che_do") or "KẾT HỢP", tt_ten.get(self.cam_tt, "?"), s.get("fps", 0), s.get("ms", 0),
                    (" — " + s["du_phong"]) if s.get("du_phong") else ""))
        elif self.a.camera in ("udp", "noi-bo") and that:
            t = (now - self.cam_cuoi[0]) if self.cam_cuoi else None
            if t is not None and t < 1:
                chi_tiet = "kết quả cách đây %d ms" % (t * 1000)
                if self.nd:
                    s = self.nd.trang_thai(now)
                    chi_tiet += " · %.1f khung/s · xử lý %.0f ms" % (s["fps"], s["ms_xu_ly"])
                    if not self.cam_cuoi[1]:
                        chi_tiet += " · ảnh không dùng được (%s)" % (s["ly_do"] or "?")
                them("Camera nhận diện", "dat" if self.cam_cuoi[1] else "canh", chi_tiet)
            elif self.a.camera == "udp":
                them("Camera nhận diện", "canh", "chưa nhận gói UDP nào từ bộ nhận diện ngoài")
            else:
                them("Camera nhận diện", "canh", "chưa có ảnh camera — bấm 'Nối camera'. Tự động KHÔNG phun nếu thiếu camera")
        elif that:
            them("Camera nhận diện", "bo", "không dùng — lõi cần đủ 2 trong: lửa, khói")
        if song and o.get("flags", 0) & 512:
            them("Mốc camera–vòi", "dat", "không cần — vòi cố định, xe ngắm bằng thân; phun khi lửa nằm ở "
                 + ("dấu tâm vòi (x %+.2f, y %+.2f) " % self.tam_voi
                    if (doc_phien_ban(self.phien_ban) or (0, 0)) >= (5, 28) else "giữa ảnh ")
                 + "và cách %g–%g cm (gần hơn thì lùi)." % self.tam_phun)
        elif that or (self.mask is not None and self.mask & 2):
            ready = bool(song and o.get("flags", 0) & 64)
            detail = self.chi_tiet_moc
            if (doc_phien_ban(self.phien_ban) or (0, 0)) < (5, 17):
                detail += " Áp dụng mốc đã đo cần ESP32 chính V5.17."
            elif self.mask is None and self.lenh_moc != "H MOUNT OFF" and not ready:
                detail += " Mở app ở mục điều khiển để gửi mốc sang bo."
            elif not ready and self.lenh_moc != "H MOUNT OFF":
                detail += " Đang chờ bo xác nhận."
            them("Mốc camera–vòi", "dat" if ready else "canh", detail)
        if self.mask is None:
            them("Tải thật", "bo", self.ly_do_khoa_tai or "app chạy với --tai tat")
        elif self.tai_san_sang:
            them("Tải thật", "dat", "%s · %s" % (NHOM_TAI[self.a.tai][1],
                                                 "đang BẬT" if self.tai_yeu_cau else "đã cấu hình, đang tắt"))
        else:
            them("Tải thật", "loi", "ESP32 chưa xác nhận cấu hình tải")
        ns = o.get("ngan_sach", 0)
        if o.get("flags", 0) & 256:
            them("Bơm có nước", "dat", "Giữ nút để bơm liên tục. AUTO phun tới khi ảnh xác nhận hết lửa.")
        else:
            them("Ngân sách bơm", "dat" if ns > 0 else "canh",
                 ("%.1f s" % (ns / 1000)).replace(".", ",") if ns > 0 else "hết — bấm Nạp lại bơm ở Thủ công")
        them("Người giám sát", "dat" if self.tay.co else "canh",
             ("tay cầm %s" % self.tay.ten) if self.tay.co else "không có tay cầm — dừng khẩn bằng SPACE / nút đỏ")
        return ds

    def tom_tat(self):
        now = time.time()
        tg = dict(self.phien["thoi_gian_trang_thai"])
        tt0, t0 = self._t_tt
        if tt0 is not None:
            k = TEN_TRANG_THAI[tt0] if 0 <= tt0 < len(TEN_TRANG_THAI) else str(tt0)
            tg[k] = round(tg.get(k, 0) + now - t0, 1)
        return {"app": PHIEN_BAN_APP, "bat_dau": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t_bat_dau)),
                "thoi_gian_s": round(now - self.t_bat_dau, 1), "duong": self.duong.ten if self.duong else None,
                "firmware": self.phien_ban, "nhom_tai": self.a.tai, "so_lan_reset_esp32": self.so_lan_reset,
                "ly_do_reset": self.ly_do_reset, "so_lan_vao_tu_dong": self.phien["so_auto"],
                "dung_khan": self.phien["ly_do_estop"], "bom_that_tong_ms": self.phien["bom_tong_ms"],
                "thoi_gian_theo_trang_thai_s": tg, "dem": dict(self.dem)}

    def lai_web(self, x, y, phien, seq, bom=False):
        with self.khoa_lai:
            if self.tay_bat and self.tay.co:
                return False, "Tay cầm đang lái"
            now = time.time()
            if not self._tay_xac_nhan(now) or phien != self.phien_lai or type(seq) is not int or seq <= self.web_seq:
                return False, "Chờ phiên lái tay mới từ ESP32"
            self.web_seq = seq
            if not x and not y and not bom:
                self.web_san_sang = True
            if not self.web_san_sang:
                return False, "Thả hết phím hoặc nút lái rồi bấm lại"
            L, R = tron_banh(x, y, min(max(1, self.a.toc_do), self.hwcfg["pwmmax"]))
            tick = time.monotonic()
            if tick - self.web["t"] > WEB_LAI_HET_S:
                self.web_bom_duoc = False
            if bom and not self.web["bom"] and not (x or y):
                self.web_bom_duoc = True
            elif not bom:
                self.web_bom_duoc = False
            self.web = {"L": L, "R": R, "bom": bom, "t": tick}
            return True, ""

    # ── trang thai cho giao dien
    def trang_thai(self):
        now = time.time()
        self.luc_ui = now
        o, P, r = dict(self.O), dict(self.P), self.Rr
        tt = o.get("tt", -1)
        block = o.get("block", 0)
        flags = o.get("flags", 0)
        d = self.duong
        pb = doc_phien_ban(self.phien_ban) or (0, 0)
        ho_tro_moi = pb >= (5, 17)
        bom_lien_tuc = pb >= (5, 18)
        moi_s = BOM_MOI_S if bom_lien_tuc else BOM_MOI_CU_S
        dry_ms = round(1000 * (moi_s if flags & 128 else BOM_TAY_S)) if ho_tro_moi else self.hwcfg["dry_ms"]
        if flags & 256:
            dry_ms = 0
        with self.khoa:
            canh = [{"ma": k, "muc": v[0], "chu": v[1]} for k, v in self.canh_bao.items()]
            nk = list(self.nhat_ky[-25:])
        with self.khoa_cam, self.cam.khoa:
            cam_dich = self.cam_dich.trang_thai((self.cam_session, self.cam.the_he), now)
            cam_web = self.cam.trang_thai_web(now)
        return {
            "app": PHIEN_BAN_APP, "duong": d.ten if d else "—", "noi": bool(d and d.song and self.phien_ban),
            # "gia" theo cach chay app, khong theo duong hien tai: dang noi lai xe that (d = None) van la xe that
            "co_tai_that": bool(d and d.co_tai_that), "gia": bool(self.a.gia_lap or self.a.pc_core),
            "wifi": bool(self.a.wifi),
            "nguong_lua_adc": 3500 if not (self.a.gia_lap or self.a.pc_core)
                and (doc_phien_ban(self.phien_ban) or (0, 0)) >= (5, 10) else 3000,
            "ir_cho_camera": self._ir_cho_camera(now),
            "ir_gui": list(self._ir_gui(now)) if self.Rr is not None else None,   # V2.20: số IR lõi đang nhận
            "nghi_ir": 0 <= now - self.t_nghi_ir <= 1.5,                           # camera "nghi" + IR đúng hướng
            "nguong_gan": list(self.nguong_gan),
            "phien_ban": self.phien_ban, "so_lan_reset": self.so_lan_reset, "ly_do_reset": self.ly_do_reset,
            "tre_O_ms": int((now - self.tO) * 1000) if self.tO else -1,
            "trang_thai": tt, "ten_trang_thai": TEN_TRANG_THAI[tt] if 0 <= tt < len(TEN_TRANG_THAI) else "—",
            "ten_ly_do": TEN_LY_DO[o.get("ly_do", 0)] if o.get("ly_do", 0) < len(TEN_LY_DO) else "?",
            "L": o.get("L", 0), "R": o.get("R", 0), "pan": o.get("pan", 0.0), "tilt": o.get("tilt", 0.0),
            "pump": o.get("pump", 0), "votes": o.get("votes", 0), "sector": o.get("sector", 0),
            "cam_age": o.get("cam_age", -1), "ngan_sach": o.get("ngan_sach", 0), "so_anh_ngam": o.get("so_anh_ngam", 0),
            "chan_mask": block, "ly_do_cho_nguoi": o.get("ly_do_cho_nguoi", 0),
            "chan": [{"ten": BIT_CHAN[i][0], "that": BIT_CHAN[i][1]} for i in range(len(BIT_CHAN)) if block & (1 << i)],
            "phieu": [{"ten": BIT_PHIEU[i], "bat": bool(flags & (1 << i))} for i in range(len(BIT_PHIEU))],
            "che_do_yeu_cau": self.che_do_yeu_cau,
            "che_do_thuc": self.che_do_thuc(now), "tay_xac_nhan": self._tay_xac_nhan(now),
            "phien_lai": self.phien_lai, "web_san_sang": self.web_san_sang, "can_san_sang": self.can_san_sang,
            "moc_voi": self.chi_tiet_moc, "moc_da_nhan": bool(flags & 64),
            # V2.27: firmware V5.27+ (vòi cố định) gửi H MOUNT OFF -> không cần mốc camera–vòi, bơm AUTO không khóa vì mốc
            "can_moc": self.lenh_moc != "H MOUNT OFF",
            "banh": {k: int(bool(self.hwcfg.get(k))) for k in ("swap", "invL", "invR")},
            "bom_co_nuoc": bool(flags & 128), "nhip_bom_ms": self.nhip_bom_ms,
            "ho_tro_moi": ho_tro_moi, "ho_tro_bom_lien_tuc": bom_lien_tuc,
            "bom_lien_tuc": bool(flags & 256), "ho_tro_bom_giu": pb >= (5, 20),
            "tai": {"nhom": self.a.tai, "mo_ta": NHOM_TAI[self.a.tai][1], "mask": self.mask,
                    "khoa": self.ly_do_khoa_tai, "san_sang": self.tai_san_sang, "yeu_cau": self.tai_yeu_cau,
                    "ly_do_tat": self.ly_do_tat_tai,
                    "P_tuoi_ms": int((now - self.tP) * 1000) if self.tP else -1, "P": P,
                    "pwmmax": self.hwcfg["pwmmax"], "dry_ms": dry_ms, "pan": self.hwcfg["pan_enabled"]},
            "cam_bien": None if r is None else dict(r, tuoi_ms=int((now - self.tR) * 1000),
                                                     mq_ten=("KHÔNG dùng được" if r["mq_state"] == 3 and not mq_dung_duoc(r)
                                                             else MQ_TRANG_THAI.get(r["mq_state"], "?")),
                                                     mq_dung_duoc=mq_dung_duoc(r),
                                                     mq_con_s=mq_lam_nong_con(r),
                                                     mq_don_vi="mV" if r.get("mv") else "ADC",
                                                     mq_nguong=self.nguong_khoi()),
            "camera": {"nguon": self.nguon_camera(now),
                       "tuoi_ms": int((now - self.cam_cuoi[0]) * 1000) + self.cam_cuoi[5] if self.cam_cuoi else -1,
                       # ket qua bo nhan dien gan nhat (de ve khung lua tren anh); None khi chua co
                       "ok": bool(self.cam_cuoi and self.cam_cuoi[1]),
                       "lua": bool(self.cam_cuoi and self.cam_cuoi[2]),
                       "x": round(self.cam_cuoi[3], 3) if self.cam_cuoi else None,
                       "y": round(self.cam_cuoi[4], 3) if self.cam_cuoi else None,
                       "box": self.cam_cuoi[6] if self.cam_cuoi else None,
                       "dich_hien_thi": cam_dich,
                       # V2.26: chỗ nước rơi trên ảnh (dấu "tâm vòi"); chỉ khi bo V5.28+ đang dùng nó
                       "tam_voi": list(self.tam_voi) if pb >= (5, 28) else None,
                       "tt": self.cam_tt,
                       # khói camera thấy (KẾT HỢP/YOLO): khung chuẩn hoá + hướng so với THÂN xe (độ, dương = phải)
                       "khoi": self.khoi_moi(now),
                       "nhan_dien": self.nd.trang_thai(now) if self.nd else None,
                       "nhan_dien_ngoai": None if not self.nd_ngoai else dict(
                           {k: v for k, v in self.nd_ngoai.items() if k != "luc"},
                           tuoi_s=round(now - self.nd_ngoai["luc"], 1))},
            "gia_lua": self.gia_lua,
            "tay": {"ten": self.tay.ten, "co": self.tay.co, "bat": self.tay_bat, "giu": self.tay.giu,
                    "truc": [round(v, 2) for v in self.tay.truc], "phai": [round(v, 2) for v in self.tay.phai],
                    "cap": int(TayCam.CAP[self.tay.cap] * 100), "nut": dict(self.tay.nut),
                    # nhom tai nay co servo / bom khong (de giao dien ghi "khoa"), va luc nay co duoc dung khong
                    "co_servo": self.mask is not None and bool(self.mask & 10),
                    "co_bom": self.mask is not None and bool(self.mask & 4),
                    "quyen": self.quyen_tay(), "dang": self.sb.dang()},
            "canh_bao": canh, "nhat_ky": nk, "dem": dict(self.dem), "nhat_ky_tep": os.path.relpath(self.log.duong_dan, GOC),
            "kiem_tra": self.kiem_tra(now), "xem_camera": self.a.xem_camera or "", "xem_cam": cam_web,
            "wifi_xe": dict(self.Nw, tuoi_ms=int((now - self.tN) * 1000)) if self.Nw else None,
            "phien": {"thoi_gian_s": int(now - self.t_bat_dau), "so_auto": self.phien["so_auto"],
                      "so_estop": len(self.phien["ly_do_estop"]), "bom_tong_ms": self.phien["bom_tong_ms"]},
        }

    def bat_cau_noi(self, thu_muc, python, url, cong_udp, che_do="", thu_muc_log=""):
        """Chay cau_noi_nhan_dien.py bang Python cua thu muc nhan dien. Ong stdin giu mo: app thoat (ke ca bi
        tat dot ngot) thi ong dong va cau noi tu thoat, khong bo lai tien trinh YOLO chay ngam."""
        tep_log = thu_muc_log or os.path.join(GOC, "logs", "nhan_dien")
        lenh = [python, "-X", "utf8", os.path.join(GOC, "cau_noi_nhan_dien.py"), "--thu-muc", thu_muc, "--url", url,
                "--udp", "127.0.0.1:%d" % cong_udp, "--theo-doi-stdin", "--thu-muc-log", tep_log] + \
               (["--che-do", che_do] if che_do else [])
        os.makedirs(tep_log, exist_ok=True)
        self.cau_noi_log = open(os.path.join(tep_log, "cau_noi_%s.log" % time.strftime("%Y%m%d_%H%M%S")), "w",
                                encoding="utf-8", errors="replace")
        self.cau_noi_loi = ""
        try:
            self.cau_noi = subprocess.Popen(lenh, stdin=subprocess.PIPE, stdout=self.cau_noi_log, stderr=subprocess.STDOUT,
                                            cwd=thu_muc, env=dict(os.environ, PYTHONIOENCODING="utf-8"),
                                            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
            self.ghi("Bộ nhận diện KẾT HỢP: %s (Python %s)" % (thu_muc, python))
        except OSError as e:
            self.cau_noi, self.cau_noi_loi = None, "không chạy được %s: %s" % (python, e)
            self.ghi("Bộ nhận diện KẾT HỢP: " + self.cau_noi_loi, "loi")

    def tat_cau_noi(self):
        p, self.cau_noi = self.cau_noi, None
        if p is not None and p.poll() is None:
            try:
                p.stdin.close()
                p.wait(timeout=3)
            except Exception:
                p.kill()

    def dung_han(self):
        self.ghi("Thoát app: dừng khẩn và tắt tải")
        self.tat_cau_noi()
        self.dung_khan("thoát app")
        time.sleep(0.15)
        self.chay = False
        if self.duong:
            if self.duong.co_tai_that:
                self.gui("H SENS 0")
            self.duong.dong()
        p = self.ghi_tom_tat()
        self.log.dong()
        print("Tom tat phien: %s" % (p or "khong ghi duoc"))


# ── May chu web ───────────────────────────────────────────────────────────────
def tao_handler(app, token, cong_web, cho_lan):
    host_ok = {"127.0.0.1:%d" % cong_web, "localhost:%d" % cong_web}

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _tra(self, code, kieu, than):
            self.send_response(code)
            self.send_header("Content-Type", kieu)
            self.send_header("Content-Length", str(len(than)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Frame-Options", "DENY")
            self.send_header("Referrer-Policy", "no-referrer")
            self.end_headers()
            self.wfile.write(than)

        def _json(self, d, code=200):
            return self._tra(code, "application/json; charset=utf-8", json.dumps(d, ensure_ascii=False).encode("utf-8"))

        def _may_noi_bo(self):
            return self.client_address[0] in ("127.0.0.1", "::1")

        def _host_hop_le(self):
            # chong DNS rebinding: trang khac khong mao danh duoc 127.0.0.1
            h = self.headers.get("Host", "")
            return h in host_ok or (cho_lan and h.split(":")[0] not in ("", "localhost") and
                                    re.fullmatch(r"[\d.]+:\d+", h) is not None)

        def _co_token(self):
            return secrets.compare_digest(self.headers.get("X-Token", ""), token)

        def do_GET(self):
            if not self._host_hop_le():
                return self._tra(403, "text/plain", b"host")
            u = urlparse(self.path)
            if u.path == "/api/trang_thai":
                if not self._co_token():
                    return self._json({"loi": "token"}, 403)
                return self._json(app.trang_thai())
            if u.path == "/api/lich_su":
                if not self._co_token():
                    return self._json({"loi": "token"}, 403)
                try:
                    tu = int(parse_qs(u.query).get("tu", ["0"])[0])
                except ValueError:
                    tu = 0
                return self._json(app.lich_su(tu))
            if u.path == "/api/cam":
                # <img> khong gui duoc X-Token nen ma nam trong ?t=
                if not secrets.compare_digest(parse_qs(u.query).get("t", [""])[0], token):
                    return self._tra(403, "text/plain", b"token")
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=khung")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Frame-Options", "DENY")
                self.end_headers()
                try:
                    app.cam.phat(self.wfile, lambda: app.chay)
                except Exception:
                    pass
                return
            if u.path in ("/", "/index.html"):
                # may khac trong mang LAN phai mo dung duong dan co ?t=<token> in tren man hinh
                if not self._may_noi_bo() and parse_qs(u.query).get("t", [""])[0] != token:
                    return self._tra(403, "text/plain; charset=utf-8", "Cần đường dẫn có mã ?t=… in trên cửa sổ app".encode())
                with open(os.path.join(TRANG, "index.html"), encoding="utf-8") as fh:
                    html = fh.read().replace("__TOKEN__", token)
                return self._tra(200, "text/html; charset=utf-8", html.encode("utf-8"))
            # icon app (chi dung cac tep icon co ten co dinh trong giao_dien/, khong doc tep nao khac)
            m = re.fullmatch(r"/(icon(?:-\d{2,3})?\.(svg|png|ico))", u.path)
            if m and os.path.exists(os.path.join(TRANG, m.group(1))):
                kieu = {"svg": "image/svg+xml", "png": "image/png", "ico": "image/x-icon"}[m.group(2)]
                with open(os.path.join(TRANG, m.group(1)), "rb") as fh:
                    return self._tra(200, kieu, fh.read())
            return self._tra(404, "text/plain", b"?")

        def do_POST(self):
            if not self._host_hop_le() or not self._co_token():
                return self._json({"ok": False, "loi": "token"}, 403)
            n = min(int(self.headers.get("Content-Length") or 0), 4096)
            try:
                d = json.loads(self.rfile.read(n) or b"{}")
            except Exception:
                d = {}
            try:
                if self.path == "/api/lenh":
                    ok, loi = app.lenh(str(d.get("a", "")).upper())
                elif self.path == "/api/lai":
                    x, y = float(d["x"]), float(d["y"])
                    if not (-1 <= x <= 1 and -1 <= y <= 1) or type(d.get("bom", False)) is not bool:
                        raise ValueError("Giá trị cần lái không hợp lệ")
                    ok, loi = app.lai_web(x, y, d.get("phien"), d.get("seq"), d.get("bom", False))
                elif self.path == "/api/camera":
                    url = str(d.get("url", ""))[:300]
                    ok, loi = app.cam.dat(url)
                    if ok:
                        app.ghi("Camera: nối %s" % url if url else "Camera: ngắt")
                else:
                    return self._json({"ok": False, "loi": "?"}, 404)
            except Exception as e:
                ok, loi = False, str(e)
            return self._json({"ok": ok, "loi": loi})
    return H


CHIP_USB_ESP32 = ("CP210", "SILICON LABS", "CH340", "CH910", "CH343", "CH9102")


def tim_cong():
    """--cong auto: tim cong USB-UART cua ESP32 chinh (CP210x/CH34x). FTDI (ESP32-CAM) bi bo qua.
    Moi lan noi lai deu tim lai, vi rut cam USB co the doi so COM."""
    from serial.tools import list_ports
    ung = [c.device for c in list_ports.comports()
           if any(k in ("%s %s %s" % (c.description, c.manufacturer, c.hwid)).upper() for k in CHIP_USB_ESP32)]
    if not ung:
        raise IOError("không thấy cổng CP210x/CH34x nào — kiểm tra cáp USB")
    if len(ung) > 1:
        raise IOError("có nhiều cổng ESP32 (%s) — chạy với --cong <tên cổng>" % ", ".join(ung))
    return ung[0]


def tim_trinh_duyet_app():
    """Edge (co san tren Windows) hoac Chrome, de mo giao dien thanh CUA SO RIENG (--app): khong thanh dia chi,
    khong tab — nhu mot app tren may, khong phai trang web trong trinh duyet."""
    goc = [os.environ.get("ProgramFiles(x86)", ""), os.environ.get("ProgramFiles", ""), os.environ.get("LOCALAPPDATA", "")]
    for duoi in (r"Microsoft\Edge\Application\msedge.exe", r"Google\Chrome\Application\chrome.exe"):
        for g in goc:
            f = os.path.join(g, duoi)
            if g and os.path.exists(f):
                return f
    return None


def mo_cua_so(url, khi_dong, luc_ui):
    """Mo cua so app. Dong cua so = thoat app (goi khi_dong): app dung khan, tat tai roi moi thoat.
    Edge giao cua so cho tien trinh khac roi tu thoat ngay, nen KHONG cho tien trinh Edge; thay vao do
    cua so hoi trang thai ~7 lan/giay: 4 s khong ai hoi (sau khi da tung hoi) = cua so da dong.
    Tra ve True neu mo duoc cua so rieng; False neu phai mo bang trinh duyet mac dinh."""
    exe = tim_trinh_duyet_app()
    if exe:
        ho_so = os.path.join(GOC, ".cua_so_app")          # ho so rieng, khong dung chung voi trinh duyet cua ban
        subprocess.Popen([exe, "--app=" + url, "--user-data-dir=" + ho_so, "--no-first-run", "--no-default-browser-check",
                          "--window-size=1400,940", "--disable-features=Translate,msEdgeSidebarV2",
                          # thu nho cua so lau thi Edge giam nhip hen gio cua trang -> app tuong mat giam sat:
                          "--disable-background-timer-throttling", "--disable-renderer-backgrounding",
                          "--disable-backgrounding-occluded-windows"],
                         stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    else:
        import webbrowser
        webbrowser.open(url)

    def canh():
        t0 = time.time()
        while luc_ui() == 0:
            if time.time() - t0 > 60:
                return                      # cua so khong mo duoc: de app chay, thoat bang Ctrl+C
            time.sleep(0.5)
        while True:
            time.sleep(0.5)
            if time.time() - luc_ui() > 4:
                print("Cua so app da dong -> dung khan, tat tai va thoat.")
                khi_dong()
                return
    threading.Thread(target=canh, daemon=True).start()
    return bool(exe)


def ip_lan():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "?"


def main():
    for s in (sys.stdout, sys.stderr):        # cua so cmd cp1252 khong in duoc tieng Viet -> app chet khi khoi dong
        try:
            s.reconfigure(encoding="utf-8", errors="replace")
        except Exception:
            pass
    ap = tao_tham_so()
    a = ap.parse_args()
    if a.tai != "tat" and a.pc_core:
        ap.error("pc_core khong co tai that; bo --tai")
    if a.bom_co_nuoc and a.tai != "day-du":
        ap.error("--bom-co-nuoc chi co nghia voi --tai day-du")
    chay_app(a)


def tao_tham_so():
    ap = argparse.ArgumentParser(description="App dieu khien robot chua chay V2")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--cong", help="cong COM cua ESP32 chinh (firmware FC_HIL=1), vi du COM10")
    g.add_argument("--pc-core", help="duong dan pc_core.exe: loi that tren PC, cam bien gia")
    g.add_argument("--gia-lap", action="store_true", help="khong can phan cung, de thu giao dien")
    g.add_argument("--wifi", nargs="?", const="tep", metavar="HOST[:CONG]",
                   help="ESP32 chinh qua Wi-Fi (UDP). Khong ghi dia chi: lay trong wifi_xe.json (firecore.local:4210)")
    ap.add_argument("--wifi-khoa", default="", help="khoa goi UDP cua xe (mac dinh lay trong wifi_xe.json)")
    ap.add_argument("--tai", choices=list(NHOM_TAI), default="tat",
                    help="nhom tai THAT duoc phep bat (van phai bam Bat tai). Mac dinh: tat")
    ap.add_argument("--ho-so", default="robot_profile.json", help="ho so robot (chan servo, hieu chuan)")
    ap.add_argument("--hw-config", default="hw_config.json", help="ket qua --check-motors cua virtual_env")
    ap.add_argument("--cho-pan", action="store_true", help="cho servo de neu ho so da xac minh giu goc")
    ap.add_argument("--bom-co-nuoc", action="store_true", help="dau hut da ngap nuoc: V5.20 cho giu bom lien tuc toi khi tha")
    ap.add_argument("--camera", choices=["auto", "ket-hop", "noi-bo", "udp", "khong"], default="auto",
                    help="auto (mac dinh): xe that -> ket-hop neu tim thay thu muc nhan dien, gia lap -> noi-bo; "
                         "ket-hop: bo YOLO + MAU cua thu muc thu-nhan-dien-lua (tien trinh rieng, lay anh tu app); "
                         "noi-bo: bo HSV nhan_dien_lua.py (chi hop anh mo phong); udp: bo ngoai tu gui toi "
                         "127.0.0.1:<--cong-udp>; khong: khong nhan dien")
    ap.add_argument("--nhan-dien-thu-muc", default="", help="thu muc thu-nhan-dien-lua (mac dinh tu tim: D:\\loc\\..., "
                    "D:\\files\\thu-nhan-dien-lua\\..., bien moi truong FIRE_NHAN_DIEN)")
    ap.add_argument("--nhan-dien-python", default="", help="Python co torch + ultralytics (mac dinh .venv-train cua thu muc do)")
    ap.add_argument("--nhan-dien-che-do", choices=["KET-HOP", "YOLO", "MAU"], default=None,
                    help="mac dinh theo cau_hinh_app.json cua thu muc nhan dien")
    ap.add_argument("--cong-udp", type=int, default=5005)
    ap.add_argument("--tre-mang-ms", type=int, default=30, help="cong them vao tuoi anh")
    ap.add_argument("--xem-camera", default="", help="dia chi luong anh de hien tren giao dien, vd http://192.168.4.1:81/stream")
    ap.add_argument("--chu-ky-r", type=int, default=50, help="chu ky dong R cam bien that, ms (20..1000)")
    ap.add_argument("--nguong-khoi-mv", type=int, default=NGUONG_KHOI_MV,
                    help="MQ-2 bang mV: muc tang tren nen de bao khoi tai GPIO35, giu ~0,5 s (mac dinh 10, toi thieu 10)")
    ap.add_argument("--cong-web", type=int, default=8787)
    ap.add_argument("--lan", action="store_true", help="cho dien thoai cung mang mo giao dien (can ma)")
    ap.add_argument("--cua-so", action="store_true",
                    help="mo giao dien thanh cua so app rieng (khong qua trinh duyet); dong cua so la thoat app")
    ap.add_argument("--tay-cam-index", type=int, default=0)
    ap.add_argument("--toc-do", type=int, default=TOC_DO_TAY, help="PWM toi da khi lai tay (1-255, gioi han theo ho so xe)")
    ap.add_argument("--ir-doc-lap", action="store_true", help="cho phep tinh tin hieu IR tu bo cam bien doc lap khi thu trong nha")
    ap.add_argument("--pan-dao-chieu", action="store_true", help="servo de quay nguoc can phai (lap nguoc)")
    ap.add_argument("--tilt-dao-chieu", action="store_true", help="servo tren quay nguoc can phai (lap nguoc)")
    return ap


def chay_app(a):
    if a.cong:
        try:
            import serial  # noqa: F401
        except ImportError:
            sys.exit("Thieu pyserial. Cai: pip install pyserial")
        tao = (lambda: DuongCom(tim_cong())) if a.cong.lower() == "auto" else (lambda: DuongCom(a.cong))  # noqa: E731
    elif a.wifi:
        cfg = doc_wifi_xe()
        khoa = a.wifi_khoa or cfg.get("khoa", "")
        if not re.fullmatch(r"[A-Za-z0-9]{8,16}", khoa):
            sys.exit("Chua co khoa Wi-Fi cua xe. Cam USB va chay: python cau_hinh_wifi_xe.py COMxx")
        dich = cfg.get("dia_chi", "firecore.local:%d" % CONG_UDP_XE) if a.wifi == "tep" else a.wifi
        # V2.21: diem phat doi dai dia chi -> tu do tim xe/camera va ghi dia chi moi vao wifi_xe.json
        def luu_ip(ip, dich=dich):
            cap = {"ip": ip}
            ten, _, cong = dich.rpartition(":")
            if la_ip(ten):                              # dia_chi la IP cung (goi tu V2.19/V2.20): sua luon
                cap["dia_chi"] = "%s:%s" % (ip, cong)
            luu_wifi_xe(**cap)
        tao = tao_duong_wifi(dich, khoa, cfg.get("ip", "") if a.wifi == "tep" else "",
                             luu=luu_ip if a.wifi == "tep" else None, do_tim=a.wifi == "tep")
        if a.wifi == "tep" and not a.xem_camera:
            a.xem_camera = kiem_camera_wifi(cfg, luu=lambda url: luu_wifi_xe(camera_url=url))
    elif a.pc_core:
        if not os.path.exists(a.pc_core):
            sys.exit("Khong thay %s" % a.pc_core)
        tao = lambda: DuongPcCore(a.pc_core)  # noqa: E731
    else:
        tao = DuongGiaLap

    nd_thu_muc, nd_python = chon_camera(a)
    if a.camera == "ket-hop" and not nd_thu_muc:
        sys.exit("Khong thay thu muc nhan dien (co app_xe/nhan_dien.py). Dung --nhan-dien-thu-muc <duong dan>")
    tay = TayCam(a.tay_cam_index, a.toc_do)
    app = App(a, tao, tay)
    if a.camera in ("udp", "ket-hop"):
        try:
            CameraUdp(a.cong_udp, app.khi_co_goi_nhan_dien)
        except OSError as e:
            sys.exit("Khong mo duoc UDP %d: %s" % (a.cong_udp, e))

    token = secrets.token_urlsafe(12)
    srv = ThreadingHTTPServer(("0.0.0.0" if a.lan else "127.0.0.1", a.cong_web), tao_handler(app, token, a.cong_web, a.lan))
    if a.camera == "ket-hop":
        # cau noi lay anh tu app (app la nguoi xem duy nhat cua ESP32-CAM), gui ket qua ve CameraUdp
        app.bat_cau_noi(nd_thu_muc, nd_python, "http://127.0.0.1:%d/api/cam?t=%s" % (a.cong_web, token),
                        a.cong_udp, a.nhan_dien_che_do)
    print("=" * 64)
    print(" %s" % PHIEN_BAN_APP)
    if a.wifi:
        ten_duong = "Wi-Fi " + (a.wifi if a.wifi != "tep" else "theo wifi_xe.json")
    else:
        ten_duong = a.cong or a.pc_core or "gia lap"
    print(" Duong      : %s" % ten_duong)
    print(" Tai that   : %s — %s" % (a.tai, NHOM_TAI[a.tai][1]))
    if app.ly_do_khoa_tai:
        print(" KHOA TAI   : %s" % app.ly_do_khoa_tai)
    print(" Nhan dien  : %s" % {"udp": "bo ngoai qua UDP 127.0.0.1:%d" % a.cong_udp,
                                  "ket-hop": "KET-HOP (YOLO + MAU) %s, Python %s" % (nd_thu_muc, nd_python),
                                  "noi-bo": "HSV trong app (nhan_dien_lua.py, chi hop anh mo phong)",
                                  "khong": "KHONG — chua tim thay thu muc nhan dien; Tu dong se khong phun"}[a.camera])
    print(" Camera     : %s" % (a.xem_camera or "chua noi (bam 'Noi camera' tren giao dien)"))
    print(" Giao dien  : http://127.0.0.1:%d" % a.cong_web)
    if a.lan:
        print(" Dien thoai : http://%s:%d/?t=%s" % (ip_lan(), a.cong_web, token))
    print(" Nhat ky    : %s" % app.log.duong_dan)
    print(" %s (app se dung khan va tat tai truoc khi thoat)." % (
        "Dong cua so app hoac Ctrl+C de dung" if a.cua_so else "Ctrl+C de dung"))
    print("=" * 64)
    if a.cua_so:
        if not mo_cua_so("http://127.0.0.1:%d" % a.cong_web, srv.shutdown, lambda: app.luc_ui):
            print(" Khong thay Edge/Chrome de mo cua so rieng -> da mo bang trinh duyet mac dinh.")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        print("\nDang dung...")
    finally:
        app.dung_han()


if __name__ == "__main__":
    main()
