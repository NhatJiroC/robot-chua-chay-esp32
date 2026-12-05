"""Thu kha nang nhan dien lua tu luong MJPEG cua ESP32-CAM.

QUAN TRONG: tat "Bat xem truc tiep" tren trang web TRUOC khi chay script.
May chu cong 81 cua firmware xu ly tuan tu mot yeu cau mot luc; trinh duyet
dang xem thi Python se cho mai khong duoc phuc vu.

Che do, bam M de doi:
  MAU  - HSV + theo doi nhieu vung + bien doi bien sau chuan hoa kich thuoc.
         Chay ngay, khong can model. Diem MAU khong phai xac suat.
  YOLO - model YOLO duoc chon bang --model duong/dan/best.pt
         Chi lop "fire" moi tinh la lua; "smoke" dem rieng.
  KET-HOP - them --ket-hop: cay quyet dinh YOLO + MAU cung vung,
         kiem tra chuyen dong toan canh, sau do xac nhan theo thoi gian.

Script khoi dong o trang thai CHUA GAN NHAN. Khung chua gan nhan khong duoc
tinh vao TP/FP/TN/FN. Bam G de khai bao trong khung hinh dang co lua hay khong.

Phim tat:
  M  doi che do          G  doi nhan that (chua gan -> co lua -> khong)
  S  luu anh GOC         R  bat dau dot do moi
  [ ]  chinh nguong      Q  thoat

Quy trinh do: xem BAN-GIAO-CODEX.md muc "Quy trinh do".
"""
import argparse
import csv
import json
import math
import threading
import time
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np
import requests

STREAM_MAC_DINH = "http://192.168.4.1:81/stream"
GOC_MO_ONG_KINH = 65.0            # do. CHUA hieu chuan, xem muc 6 ban giao.
GIAY_COI_LA_MAT_KET_NOI = 2.0


class DocLuong:
    """Doc MJPEG trong luong rieng va chi giu khung moi nhat.

    Giu khung cu lai se lam do tre cong don theo thoi gian, nen khung moi
    luon ghi de khung chua kip xu ly.
    """

    def __init__(self, url):
        self.url = url
        self.khung = None
        self.so_khung = 0
        self.luc_co_khung = 0.0
        self.giay_nguon = time.time()   # Luong truc tiep: nguon == dong ho that.
        self.so_lan_noi = 0        # Tang moi lan mo lai ket noi.
        self.loi = None
        self.chay = True
        self._khoa = threading.Lock()
        threading.Thread(target=self._vong_lap, daemon=True).start()

    def _nhan_anh(self, jpeg):
        anh = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if anh is None:
            return
        with self._khoa:
            self.khung = anh
            self.so_khung += 1
            self.luc_co_khung = time.time()
            # Luong truc tiep: moc nguon CHINH LA luc nhan duoc khung nay.
            self.giay_nguon = self.luc_co_khung
            self.loi = None

    def _ghi_loi(self, loi):
        with self._khoa:
            self.loi = str(loi)[:70]

    def _rut_het_anh(self, dem):
        """Rut MOI anh hoan chinh dang nam trong bo dem, khong chi mot anh.

        Mot chunk mang nhieu khung la chuyen binh thuong khi anh nho (4 KB).
        Chi lay mot anh moi chunk se lam bo dem phinh dan va anh tre dan.
        """
        while True:
            dau = dem.find(b"\xff\xd8")                 # JPEG bat dau FFD8
            if dau == -1:
                if len(dem) > 2_000_000:
                    dem.clear()
                return
            if dau > 0:
                del dem[:dau]                            # Bo rac truoc SOI.
            cuoi = dem.find(b"\xff\xd9", 2)              # va ket thuc FFD9
            if cuoi == -1:
                if len(dem) > 2_000_000:
                    dem.clear()
                return
            jpeg = bytes(dem[:cuoi + 2])
            del dem[:cuoi + 2]
            self._nhan_anh(jpeg)

    def _vong_lap(self):
        while self.chay:
            try:
                with self._khoa:
                    self.so_lan_noi += 1
                with requests.get(self.url, stream=True, timeout=10) as phan_hoi:
                    phan_hoi.raise_for_status()
                    dem = bytearray()
                    for mieng in phan_hoi.iter_content(chunk_size=8192):
                        if not self.chay:
                            return
                        dem.extend(mieng)
                        self._rut_het_anh(dem)
                # iter_content ket thuc binh thuong nghia la bo da dong luong.
                self._ghi_loi("Bo dong luong (EOF) - dang noi lai")
            except Exception as loi:
                self._ghi_loi(loi)
            if self.chay:
                time.sleep(1.0)

    def lay(self):
        with self._khoa:
            anh = None if self.khung is None else self.khung.copy()
            return (anh, self.so_khung, self.luc_co_khung, self.so_lan_noi,
                    self.loi, self.giay_nguon)

    def dung(self):
        self.chay = False


# Kept in small modules so detection, confirmation and scoring can be tested separately.
from fire_data import DocThuMuc, ThongKe
from fire_color import LocMau
from fire_confirmation import XacNhanChay, MultiSourceConfirmation, same_source
from fire_fusion import DecisionTreeFusion


def kiem_tra_vat_ly(anh, hop, dung_ir=True):
    """Color/contrast evidence only; RGB is not a calibrated IR sensor.

    Missing samples are unknown, never a successful physical confirmation.
    This lightweight heuristic complements YOLO but is not proof of flame.
    The dung_ir argument is retained for old callers and does not change gates.
    """
    x, y, w, h = (int(v) for v in hop)
    cao, rong = anh.shape[:2]
    x0, y0 = max(0, x), max(0, y)
    x1, y1 = min(rong, x + w), min(cao, y + h)
    metrics = {"v_lech": 0.0, "s_tb": 0.0, "ir_vanh": 0.0,
               "trang_thai": "khong_du_mau", "ly_do": "hop_qua_nho"}
    if x1 - x0 < 4 or y1 - y0 < 4:
        return False, metrics
    hsv = cv2.cvtColor(anh[y0:y1, x0:x1], cv2.COLOR_BGR2HSV)
    mask = LocMau._mat_na_hsv(hsv)
    points = mask > 0
    if int(np.count_nonzero(points)) < 12:
        metrics["ly_do"] = "thieu_diem_sang"
        return False, metrics
    spread = float(hsv[:, :, 2][points].std())
    saturation = float(hsv[:, :, 1][points].mean())
    accepted = spread > 10.0 and saturation > 4.0
    metrics.update(v_lech=round(spread, 1), s_tb=round(saturation, 1),
                   trang_thai="dat" if accepted else "loai",
                   ly_do="co_chuyen_sac" if accepted else "sang_deu_hoac_it_mau")
    return accepted, metrics


def chon_muc_tieu(hop_lua, hop_truoc, rong_khung, diem_la_xac_suat=True):
    """Prefer a matched current source; a new source confirms independently."""
    if not hop_lua:
        return None
    matched = [p for p in hop_lua if hop_truoc is not None
               and same_source(hop_truoc, p[0], rong_khung)]
    options = matched or hop_lua
    if diem_la_xac_suat:
        return max(options, key=lambda p: p[1])[0]
    # MAU scores are shape-change strength. A tiny reflection can change more
    # than a whole flame; use current spatial support as well as that strength.
    return max(options, key=lambda p: p[1] * math.sqrt(p[0][2] * p[0][3]))[0]


class LocYolo:
    def __init__(self, duong_dan, nguong=0.35):
        from ultralytics import YOLO
        self.model = YOLO(duong_dan)
        self.nguong = nguong
        self.ten_lop = self.model.names
        print(f"Cac lop trong model: {self.ten_lop}")
        # Lan suy luan dau tien ton vai giay vi phai khoi dong (do duoc 3.4s
        # va 5.5s o hai lan khac nhau). Chay truoc mot lan tren anh den de
        # ms_xu_ly cua khung dau khong lech han so voi phan con lai, va de
        # khong phai cho khi bat dau hien hinh. KHONG phai de cuu mau do tre:
        # vong lap goi tim() truoc khi xu ly phim, nen lan suy luan nguoi da
        # xong truoc khi dong ho do tre kip bat dau.
        bat_dau = time.time()
        self.model.predict(np.zeros((480, 640, 3), np.uint8),
                           imgsz=640, conf=self.nguong, verbose=False)
        print(f"Lam nong model xong sau {time.time() - bat_dau:.1f}s")

    def dat_lai(self):
        pass        # YOLO khong giu lich su giua cac khung.

    def tim(self, anh, nguong=None):
        ket_qua = self.model.predict(anh, imgsz=640,
                                    conf=self.nguong if nguong is None else nguong,
                                    verbose=False)[0]
        ra = []
        for hop in ket_qua.boxes:
            x1, y1, x2, y2 = (int(v) for v in hop.xyxy[0])
            ten = str(self.ten_lop[int(hop.cls[0])]).lower()
            ra.append(((x1, y1, x2 - x1, y2 - y1), float(hop.conf[0]), ten))
        return ra, {"nhap_nhay_trong": 0.0, "nhap_nhay_ngoai": 0.0,
                    "v_lech": 0.0, "s_tb": 0.0, "ir_vanh": 0.0,
                    "ty_le_dao_dong": 0.0, "dao_dong_ngoai": 0.0,
                    "ty_le_phu": 0.0, "phu_ca_khung": 0, "dt_dao_dong": 1}

    def mo_ta_nguong(self):
        return f"conf={self.nguong:.2f}"


LOP_LUA_MAC_DINH = ("fire", "flame", "flames", "lua")


class NgamMuc:
    """Bien toa do khung hinh thanh lenh goc cho servo, co chong rung.

    Robot "loan" phan lon KHONG phai vi nhan dien sai, ma vi bam theo tung
    khung mot. Ba co che chong lai:

      1. VUNG CHET: lech duoi `vung_chet_do` thi khong ra lenh. Thieu cai nay
         thi servo rung lien tuc quanh diem can bang.
      2. LAM MUOT: goc lenh di chuyen tu tu ve goc do duoc, khong nhay.
         Mot khung nhieu khong keo duoc ca co cau quay theo.
      3. GIU HUONG: mat muc tieu thi GIU nguyen huong `giay_giu`, khong quay
         ve 0 va khong quet loan. Lua bi khoi che vai khung la chuyen thuong.

    Lop nay chi tinh goc. KHONG dieu khien bom, khong gui lenh.
    """

    def __init__(self, goc_mo=65.0, vung_chet_do=3.0, he_so_muot=0.35,
                 giay_giu=2.0):
        self.goc_mo = goc_mo
        self.vung_chet_do = vung_chet_do
        self.he_so_muot = he_so_muot
        self.giay_giu = giay_giu
        self.dat_lai()

    def dat_lai(self):
        self.goc_lenh = 0.0
        self.luc_thay_cuoi = None
        self.dang_giu = False

    def nap(self, hop, rong_khung, giay_nguon):
        """Tra ve (goc_lenh, trang_thai). trang_thai: bam / vung_chet / giu / mat."""
        if hop is not None:
            cx = hop[0] + hop[2] / 2.0
            goc_do = (cx - rong_khung / 2.0) / rong_khung * self.goc_mo
            self.luc_thay_cuoi = giay_nguon
            self.dang_giu = False
            if abs(goc_do - self.goc_lenh) < self.vung_chet_do:
                return self.goc_lenh, "vung_chet"
            self.goc_lenh += (goc_do - self.goc_lenh) * self.he_so_muot
            return self.goc_lenh, "bam"

        if self.luc_thay_cuoi is None:
            return self.goc_lenh, "mat"
        if giay_nguon - self.luc_thay_cuoi <= self.giay_giu:
            self.dang_giu = True
            return self.goc_lenh, "giu"
        return self.goc_lenh, "mat"


def ve_canh_bao(anh, giay, dang_lan=False):
    """Ve bang canh bao chay: tam giac canh bao + chu, nhap nhay.

    Nhap nhay theo dong ho nen o fps thap no van chop deu, khong bi dung hinh.
    """
    cao, rong = anh.shape[:2]
    sang = (int(giay * 2.5) % 2) == 0          # Chop khoang 1.25 lan/giay
    do = (0, 0, 255) if sang else (0, 0, 150)
    cao_bang = max(44, cao // 9)

    phu = anh.copy()
    cv2.rectangle(phu, (0, 0), (rong, cao_bang), do, -1)
    cv2.addWeighted(phu, 0.80, anh, 0.20, 0, anh)
    cv2.rectangle(anh, (0, 0), (rong - 1, cao - 1), do, 5)

    # Tam giac canh bao
    g = cao_bang - 12
    tx, ty = 12, 6
    tam = np.array([[tx + g // 2, ty], [tx, ty + g], [tx + g, ty + g]], np.int32)
    cv2.fillPoly(anh, [tam], (0, 215, 255))
    cv2.polylines(anh, [tam], True, (0, 0, 0), 2)
    # Dau cham than
    cv2.line(anh, (tx + g // 2, ty + int(g * 0.34)),
             (tx + g // 2, ty + int(g * 0.68)), (0, 0, 0), max(2, g // 10))
    cv2.circle(anh, (tx + g // 2, ty + int(g * 0.82)), max(2, g // 12), (0, 0, 0), -1)

    chu = "CANH BAO NGUON LUA"
    co = max(0.6, cao_bang / 52.0)
    (rc, _), _ = cv2.getTextSize(chu, cv2.FONT_HERSHEY_SIMPLEX, co, 2)
    x = max(tx + g + 12, (rong - rc) // 2)
    y = ty + int(g * 0.72)
    cv2.putText(anh, chu, (x, y), cv2.FONT_HERSHEY_SIMPLEX, co, (0, 0, 0), 4)
    cv2.putText(anh, chu, (x, y), cv2.FONT_HERSHEY_SIMPLEX, co, (255, 255, 255), 2)
    return cao_bang


def keu_bip():
    """Keu mot tieng ngan tren Windows. Khong co thi im lang, khong bao loi."""
    try:
        import winsound
        winsound.Beep(1800, 180)
    except Exception:
        pass


def la_lua(ten, tap_lop=LOP_LUA_MAC_DINH):
    """Khop CHINH XAC ten lop, khong dung chuoi con.

    Chuoi con lam "fire extinguisher" bi tinh la lua. Model hien tai chi co
    smoke/fire nen khong anh huong, nhung doi model khac thi se sai ngam.
    """
    return ten in tap_lop


def main():
    bo_doc = argparse.ArgumentParser(description=__doc__)
    bo_doc.add_argument("--stream", default=STREAM_MAC_DINH)
    bo_doc.add_argument("--model", default=None,
                        help="Duong dan best.pt cua YOLOv8 fire/smoke")
    bo_doc.add_argument("--nguong", type=float, default=0.35)
    bo_doc.add_argument("--ket-hop", action="store_true",
                        help="Cay quyet dinh YOLO + MAU cung vung; can --model")
    bo_doc.add_argument("--nguong-yeu", type=float, default=0.20,
                        help="Nguong lay de xuat YOLO cho nhanh MAU ho tro")
    bo_doc.add_argument("--nguong-manh", type=float, default=0.65,
                        help="Nguong YOLO khong can dieu kien mau trong cay")
    bo_doc.add_argument("--dien-tich", type=int, default=25,
                        help="Dien tich toi thieu cua vung lua, don vi diem anh")
    bo_doc.add_argument("--khung-xac-nhan", type=int, default=4,
                        help="So khung lien tiep phai thay lua moi bao. "
                             "O 2 fps, 4 khung da la ~2 giay tre.")
    bo_doc.add_argument("--log", default="nhat_ky_nhan_dien.csv")
    bo_doc.add_argument("--ghi-khung", default=None, metavar="THU_MUC",
                        help="Luu moi khung goc vao thu muc nay de phat lai sau")
    bo_doc.add_argument("--phat-lai", default=None, metavar="THU_MUC",
                        help="Doc khung tu thu muc thay vi tu camera")
    bo_doc.add_argument("--nhanh", action="store_true",
                        help="Khi phat lai: chay het toc do, khong giu nhip goc")
    bo_doc.add_argument("--giay-xac-nhan", type=float, default=2.0,
                        help="Phai thay lua lien tuc bao nhieu giay moi bao "
                             "CHAY. 0 = bao ngay khi thay (hanh vi cu).")
    bo_doc.add_argument("--bo-qua-kiem-vat-ly", action="store_true",
                        help="Khong kiem tra dac trung vat ly tren hop YOLO. "
                             "Chi dung de doi chieu.")
    bo_doc.add_argument("--keu", action="store_true",
                        help="Keu bip moi lan bat dau bao chay (Windows)")
    bo_doc.add_argument("--bo-qua-ir", action="store_true",
                        help="Tuong thich lenh cu; RGB khong duoc coi la phep do IR.")
    bo_doc.add_argument("--vung-chet", type=float, default=3.0,
                        help="Lech duoi bao nhieu do thi khong ra lenh quay")
    bo_doc.add_argument("--he-so-muot", type=float, default=0.35,
                        help="0.1 rat muot nhung cham, 1.0 bam ngay nhung rung")
    bo_doc.add_argument("--khung-toi-thieu", type=int, default=6,
                        help="So khung co phat hien toi thieu truoc khi bao "
                             "CHAY. Chan truong hop fps qua thap khien '2 giay' "
                             "chi la vai mau.")
    bo_doc.add_argument("--ty-le-cua-so", type=float, default=0.6,
                        help="Ty le khung phai co phat hien trong cua so do")
    bo_doc.add_argument("--giay-nha", type=float, default=3.0,
                        help="Mat lua bao lau thi ha bao dong")
    bo_doc.add_argument("--khung-giu", type=int, default=3,
                        help="Sau khi da bao, giu them bao nhieu khung truot "
                             "moi tat. 0 = tat ngay khi truot mot khung.")
    bo_doc.add_argument("--khoang-ngat-dot", type=int, default=0,
                        help="So khung khong bao duoc phep xen giua ma van coi "
                             "la cung mot dot bao nham. 0 = suon len nao cung "
                             "la dot moi.")
    bo_doc.add_argument("--lop-lua", default=",".join(LOP_LUA_MAC_DINH),
                        help="Ten cac lop tinh la lua, ngan bang dau phay. "
                             "Khop chinh xac, khong phai chuoi con.")
    bo_doc.add_argument("--tong-ket", default="tong_ket_theo_dot.csv",
                        help="Moi dot do mot dong: ma tran, do tre, dot nham")
    tham_so = bo_doc.parse_args()
    if not 0 < tham_so.nguong <= 1:
        bo_doc.error("--nguong phai trong (0, 1]")
    if tham_so.dien_tich < 1 or tham_so.khung_xac_nhan < 1 or tham_so.khung_toi_thieu < 1:
        bo_doc.error("Dien tich va so khung toi thieu phai lon hon 0")
    if tham_so.ket_hop:
        if not tham_so.model:
            bo_doc.error("--ket-hop can --model; MAU rieng khong duoc tu xac nhan trong cay")
        if not (0 < tham_so.nguong_yeu <= tham_so.nguong <= tham_so.nguong_manh <= 1):
            bo_doc.error("Can 0 < nguong-yeu <= nguong <= nguong-manh <= 1")
        if tham_so.bo_qua_kiem_vat_ly:
            bo_doc.error("--bo-qua-kiem-vat-ly chi dung doi chieu YOLO rieng, khong dung voi --ket-hop")

    tap_lop_lua = tuple(t.strip().lower() for t in tham_so.lop_lua.split(",") if t.strip())
    loc_mau = LocMau(tham_so.dien_tich, tham_so.khung_xac_nhan,
                     tham_so.khung_giu, not tham_so.bo_qua_ir)
    loc_yolo = None
    if tham_so.model:
        try:
            loc_yolo = LocYolo(tham_so.model, tham_so.nguong)
            print(f"Da nap model: {tham_so.model}")
            khop = [t for t in loc_yolo.ten_lop.values()
                    if la_lua(str(t).lower(), tap_lop_lua)]
            print(f"Lop duoc tinh la lua: {khop or 'KHONG CO - kiem tra --lop-lua'}")
        except Exception as loi:
            raise SystemExit(f"Khong nap duoc model da yeu cau: {loi}") from loi

    che_do = "KET-HOP" if tham_so.ket_hop else ("YOLO" if loc_yolo else "MAU")

    def tao_cay():
        # Keep weak proposals available when the normal threshold changes.
        return DecisionTreeFusion(
            low_threshold=min(tham_so.nguong_yeu, loc_yolo.nguong),
            normal_threshold=loc_yolo.nguong,
            strong_threshold=max(tham_so.nguong_manh, loc_yolo.nguong))

    cay = tao_cay() if tham_so.ket_hop else None

    def mo_ta_che_do():
        if che_do == "KET-HOP":
            return (f"yeu={cay.low_threshold:.2f},thuong={cay.normal_threshold:.2f},"
                    f"manh={cay.strong_threshold:.2f}")
        return (loc_yolo if che_do == "YOLO" else loc_mau).mo_ta_nguong()
    nhan_that = None              # CHUA GAN NHAN - khung nay khong vao thong ke.
    ma_dot = 1
    thong_ke = ThongKe(tham_so.khoang_ngat_dot)
    thong_ke_phat_hien = ThongKe(tham_so.khoang_ngat_dot)
    xac_nhan = MultiSourceConfirmation(tham_so.giay_xac_nhan, tham_so.ty_le_cua_so,
                           tham_so.giay_nha,
                           khung_toi_thieu=tham_so.khung_toi_thieu)
    ngam = NgamMuc(GOC_MO_ONG_KINH, tham_so.vung_chet, tham_so.he_so_muot)
    nguon_truoc = None
    thu_muc_anh = Path("dataset")
    thu_muc_anh.mkdir(exist_ok=True)

    if tham_so.phat_lai:
        doc = DocThuMuc(tham_so.phat_lai, tham_so.nhanh)
    else:
        doc = DocLuong(tham_so.stream)
        print(f"Dang doc {tham_so.stream} ... bam G de gan nhan, Q de thoat.")

    thu_muc_ghi = tep_nhan = None
    so_da_ghi = 0
    if tham_so.ghi_khung:
        thu_muc_ghi = Path(tham_so.ghi_khung)
        # Ghi chong len thu muc cu lam hong CA hai tap: anh cu con lai nhung
        # nhan.csv bi mo bang "w" nen mat nhan cua chung, va lan phat lai sau
        # se glob ca anh cu lan moi. Tu choi, khong tu xoa du lieu cua nguoi dung.
        if thu_muc_ghi.exists():
            da_co = list(thu_muc_ghi.glob("*.jpg"))
            if da_co or (thu_muc_ghi / "nhan.csv").exists():
                raise SystemExit(
                    f"'{thu_muc_ghi}' da co {len(da_co)} anh va/hoac nhan.csv.\n"
                    "Ghi them vao day se lam hong anh xa anh-nhan.\n"
                    "Hay dung mot thu muc moi, vi du: --ghi-khung "
                    f"{thu_muc_ghi.parent / (thu_muc_ghi.name + '_2')}")
        thu_muc_ghi.mkdir(parents=True, exist_ok=True)
        # Ghi nhan kem khung. Thieu file nay thi luc phat lai phai bam G/R lai
        # dung thoi diem bang tay, va phep so sanh het chinh xac.
        tep_nhan = open(thu_muc_ghi / "nhan.csv", "w", newline="", encoding="utf-8")
        ghi_nhan_csv = csv.writer(tep_nhan)
        ghi_nhan_csv.writerow(["so_khung", "nhan_that", "ma_dot"])
        print(f"Dang ghi khung goc + nhan vao {thu_muc_ghi}")
    moc_ghi = time.time()

    # Khi phat lai, nhan va moc dot duoc ap tu dong tu nhan.csv da ghi.
    nhan_ghi, dot_ghi_truoc = None, None
    if tham_so.phat_lai:
        duong_nhan = Path(tham_so.phat_lai) / "nhan.csv"
        if duong_nhan.exists():
            nhan_ghi = {}
            with duong_nhan.open(encoding="utf-8") as f:
                for hang in csv.DictReader(f):
                    nhan_ghi[int(hang["so_khung"])] = (
                        None if hang["nhan_that"] == "" else int(hang["nhan_that"]),
                        int(hang["ma_dot"]))
            print(f"Ap nhan tu dong cho {len(nhan_ghi)} khung.")
        else:
            print("Khong co nhan.csv - phai bam G/R bang tay khi phat lai.")

    tep_log = open(tham_so.log, "w", newline="", encoding="utf-8")
    ghi_log = csv.writer(tep_log)
    ghi_log.writerow(["thoi_gian", "ma_dot", "che_do", "nguong", "nhan_that",
                      "bao_lua", "ket_qua", "co_khoi", "do_tin", "cx", "cy",
                      "goc_lech_do", "ms_xu_ly", "fps",
                      "dang_chay", "goc_lenh", "trang_ngam",
                      "giay_cua_so", "so_mau", "ty_le_cua_so", "gon",
                      "dang_lan", "nhap_nhay_trong", "nhap_nhay_ngoai", "v_lech", "s_tb", "ir_vanh",
                      "ty_le_phu", "phu_ca_khung",
                      "dt_dao_dong", "phien_ban_log", "ket_qua_phat_hien",
                      "xac_nhan_moi", "bao_giu", "target_id", "doi_muc_tieu",
                      "reset_nguon", "so_hop_tho", "so_hop_sau_loc", "ly_do_loc",
                      "ms_tong_xu_ly", "ty_le_dao_dong", "so_ung_vien",
                      "vung_cat_mep_chua_du_bang_chung", "so_khung_nguon", "giay_nguon",
                      "loai_diem", "kiem_tra_tung_vung", "muc_tieu_da_xac_nhan",
                      "so_nguon_xac_nhan_hien_tai", "so_nguon_giu", "chi_tiet_nguon",
                      "so_vung_cho", "trang_thai_canh", "ly_do_canh",
                      "chi_tiet_cay", "cau_hinh_cay"])

    tep_tk = open(tham_so.tong_ket, "w", newline="", encoding="utf-8")
    ghi_tk = csv.writer(tep_tk)
    ghi_tk.writerow(["ma_dot", "ly_do_ket_thuc", "che_do", "nguong",
                     "bat_dau", "ket_thuc", "giay_quan_sat_nguon",
                     "fps_tb", "TP", "FP", "TN", "FN", "recall_%", "ty_le_nham_%",
                     "so_dot_nham", "giay_khong_lua", "dot_nham_moi_phut",
                     "so_mau_do_tre", "do_tre_tb_s", "cac_mau_do_tre_s", "phien_ban_log",
                     "TP_phat_hien", "FP_phat_hien", "TN_phat_hien", "FN_phat_hien",
                     "recall_phat_hien_%", "nham_phat_hien_%"])

    # Cau hinh duoc chot NGAY KHI dot bat dau. Doc lai luc ket thuc se lay
    # nham gia tri moi, vi nguoi dung doi che do/nguong TRUOC khi dot khep lai.
    dot_che_do = che_do
    dot_nguong = mo_ta_che_do()
    dot_da_chot = set()

    nguon_hien_tai = time.time()
    chay_truoc = False          # De chi keu mot tieng luc BAT DAU bao chay.
    khung_cuoi, noi_cuoi, dem_fps, fps = -1, 0, 0, 0.0
    moc_fps = moc_khung_truoc = time.time()
    da_bao_mat_ket_noi = False

    def chot_dot(ly_do):   # doc nguon_hien_tai qua closure

        """Ghi mot dong tong ket cho dot hien tai.

        Dung dot_che_do/dot_nguong da ghi tu luc dot BAT DAU, chu khong doc
        che_do hien tai: nguoi dung doi cau hinh truoc roi moi khep dot, doc
        lai se gan du lieu cu voi cau hinh moi.

        Moi ma_dot chi ghi mot lan, dot_da_chot chan ghi trung.
        """
        if ma_dot in dot_da_chot:
            return
        dot_da_chot.add(ma_dot)
        tt = thong_ke.tom_tat()
        ghi_tk.writerow([
            ma_dot, ly_do, dot_che_do, dot_nguong,
            datetime.fromtimestamp(thong_ke.luc_bat_dau).isoformat(timespec="seconds"),
            datetime.now().isoformat(timespec="seconds"),
            f"{thong_ke.giay_quan_sat():.1f}",
            f"{thong_ke.fps_trung_binh():.2f}",
            thong_ke.o["TP"], thong_ke.o["FP"], thong_ke.o["TN"], thong_ke.o["FN"],
            f"{tt['recall']:.1f}", f"{tt['ty_le_nham']:.1f}",
            thong_ke.dot_bao_nham, f"{thong_ke.giay_khong_lua:.1f}",
            f"{tt['dot_nham_moi_phut']:.2f}",
            tt["so_lan_do_tre"], f"{tt['do_tre_tb']:.2f}",
            ";".join(f"{d:.2f}" for d in thong_ke.do_tre), 3,
            thong_ke_phat_hien.o["TP"], thong_ke_phat_hien.o["FP"],
            thong_ke_phat_hien.o["TN"], thong_ke_phat_hien.o["FN"],
            f"{thong_ke_phat_hien.tom_tat()['recall']:.1f}",
            f"{thong_ke_phat_hien.tom_tat()['ty_le_nham']:.1f}"])
        tep_tk.flush()

    def dot_moi(ly_do):
        """Khep dot cu (voi cau hinh cu) roi mo dot moi (voi cau hinh moi)."""
        nonlocal ma_dot, dot_che_do, dot_nguong, cay
        chot_dot(ly_do)
        ma_dot += 1
        nguon_ht = nguon_hien_tai
        thong_ke.dat_lai(nguon_ht)
        thong_ke_phat_hien.dat_lai(nguon_ht)
        thong_ke_phat_hien.bat_dau_pha(nhan_that, nguon_ht)
        thong_ke.bat_dau_pha(nhan_that, nguon_ht)  # Giu nhan, bat lai dong ho.
        loc_mau.dat_lai()
        xac_nhan.dat_lai()
        ngam.dat_lai()
        if loc_yolo:
            loc_yolo.dat_lai()
        if cay is not None:
            cay = tao_cay()
        dot_che_do = che_do
        dot_nguong = mo_ta_che_do()
        print(f"--- Dot do {ma_dot} ({ly_do}) | {dot_che_do} {dot_nguong} ---")

    try:
        while True:
            anh, so_khung, luc_co_khung, so_lan_noi, loi, nguon_khung = doc.lay()
            nguon_hien_tai = nguon_khung
            if getattr(doc, "het", False):      # Phat lai xong thi tu ket thuc.
                print("Phat lai xong.")
                break

            # Ket noi lai = luong moi: lich su loc cu khong con y nghia.
            reconnect = so_lan_noi != noi_cuoi
            source_gap = (so_khung != khung_cuoi and nguon_truoc is not None
                          and (nguon_khung < nguon_truoc
                               or nguon_khung - nguon_truoc > GIAY_COI_LA_MAT_KET_NOI))
            if reconnect or source_gap:
                noi_cuoi = so_lan_noi
                loc_mau.dat_lai()
                xac_nhan.dat_lai()
                ngam.dat_lai()
                if loc_yolo:
                    loc_yolo.dat_lai()
                if cay is not None:
                    cay.dat_lai()

            if anh is None:
                bang = np.zeros((240, 540, 3), np.uint8)
                cv2.putText(bang, loi if loi else "Dang cho khung hinh...",
                            (10, 108), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1)
                cv2.putText(bang, "Da bam 'Dung xem' tren trang web chua?",
                            (10, 138), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 200, 255), 1)
                cv2.imshow("Thu nhan dien lua", bang)
                if cv2.waitKey(100) & 0xFF in (ord("q"), 27):
                    break
                continue

            cu = time.time() - luc_co_khung
            if so_khung == khung_cuoi:
                if cu > GIAY_COI_LA_MAT_KET_NOI:
                    if not da_bao_mat_ket_noi:
                        loc_mau.dat_lai()      # Mat luong: xoa lich su.
                        xac_nhan.dat_lai()
                        ngam.dat_lai()
                        if cay is not None:
                            cay.dat_lai()
                        da_bao_mat_ket_noi = True
                    canh = anh.copy()
                    phu = canh.copy()
                    cv2.rectangle(phu, (0, 0), (canh.shape[1], 46), (0, 0, 140), -1)
                    canh = cv2.addWeighted(phu, 0.75, canh, 0.25, 0)
                    cv2.putText(canh, f"MAT KET NOI {cu:.0f}s", (8, 20),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
                    cv2.putText(canh, (loi or "khong co khung moi")[:48], (8, 38),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.4, (255, 255, 255), 1)
                    cv2.imshow("Thu nhan dien lua", canh)
                if cv2.waitKey(30) & 0xFF in (ord("q"), 27):
                    break
                continue
            khung_cuoi = so_khung
            da_bao_mat_ket_noi = False
            anh_goc = anh.copy()       # Ban sach de gan nhan, truoc moi lenh ve.

            if nhan_ghi is not None:
                muc = nhan_ghi.get(so_khung)
                if muc is not None:
                    nhan_moi, dot_ghi = muc
                    if dot_ghi_truoc is None:
                        dot_ghi_truoc = dot_ghi
                    elif dot_ghi != dot_ghi_truoc:
                        dot_ghi_truoc = dot_ghi
                        dot_moi("phat lai: dot moi")
                    if nhan_moi != nhan_that:
                        nhan_that = nhan_moi
                        # Truth labels score predictions; never reset inference.
                        thong_ke.bat_dau_pha(nhan_that, nguon_khung)
                        thong_ke_phat_hien.bat_dau_pha(nhan_that, nguon_khung)

            if thu_muc_ghi is not None:
                so_da_ghi += 1
                ms = int((time.time() - moc_ghi) * 1000)
                cv2.imwrite(str(thu_muc_ghi / f"{so_da_ghi:06d}_{ms}.jpg"), anh_goc)
                ghi_nhan_csv.writerow([so_da_ghi,
                                       "" if nhan_that is None else nhan_that,
                                       ma_dot])
                tep_nhan.flush()

            bo_loc = loc_yolo if che_do != "MAU" else loc_mau
            bat_dau = time.time()
            chi_cay = {"decisions": [], "pending_boxes": [], "scene": {},
                       "reset_source": False}
            if che_do == "MAU":
                phat_hien, chi_so = bo_loc.tim(anh, giay_nguon=nguon_khung)
            elif che_do == "KET-HOP":
                _, chi_so = loc_mau.tim(anh_goc, giay_nguon=nguon_khung)
                phat_hien, _ = loc_yolo.tim(anh_goc, nguong=cay.low_threshold)
            else:
                phat_hien, chi_so = bo_loc.tim(anh)
            ms_xu_ly = (time.time() - bat_dau) * 1000

            hop_lua = [p for p in phat_hien if la_lua(p[2], tap_lop_lua)]
            # Contrast/color is an extra heuristic, not calibrated physics.
            chi_vl = {}
            hop_lua_tho = list(hop_lua)
            ly_do_loc = []
            kiem_vung = []
            if che_do == "KET-HOP":
                hop_lua, chi_cay = cay.tim(anh_goc, hop_lua_tho, chi_so, nguon_khung)
                kiem_vung = chi_cay["decisions"]
                ly_do_loc = [str(v.get("branch", "")) + ":" + str(v.get("reason", ""))
                             for v in kiem_vung]
                if (chi_cay.get("reset_source", False)
                    or chi_cay.get("scene", {}).get("status") in ("moving", "exposure_jump")):
                    # Uncompensated camera motion invalidates location history.
                    # No shape evidence or target ID is carried across a scan.
                    loc_mau.dat_lai()
                    xac_nhan.dat_lai()
                    ngam.dat_lai()
                    chi_cay["reset_source"] = True
            elif che_do == "YOLO" and not tham_so.bo_qua_kiem_vat_ly:
                giu = []
                for pd in hop_lua:
                    dat, cv_ = kiem_tra_vat_ly(anh_goc, pd[0],
                                               not tham_so.bo_qua_ir)
                    chi_vl = cv_
                    kiem_vung.append({"box": pd[0], "score": pd[1], **cv_})
                    ly_do_loc.append(cv_["trang_thai"] + ":" + cv_["ly_do"])
                    if dat:
                        giu.append(pd)
                hop_lua = giu
            hop_khoi = [p for p in phat_hien if not la_lua(p[2], tap_lop_lua)]
            bao_lua = bool(hop_lua)   # Thay lua o khung nay (chua phai bao chay)

            dang_chay, hop_tot, chi_tg = xac_nhan.nap_many(
                hop_lua, nguon_khung, anh.shape[1], heuristic_scores=che_do == "MAU")
            selected_quality = next((v for v in kiem_vung if tuple(v["box"]) == hop_tot), None)
            if selected_quality:
                chi_so.update({k: selected_quality[k] for k in ["v_lech", "s_tb", "ir_vanh"]
                               if k in selected_quality})

            bay_gio = time.time()
            # giay_troi tinh tren truc NGUON (ms trong ten tep khi phat lai),
            # khong phai dong ho PC, de --nhanh khong lam doi so dot/phut.
            nguon = nguon_khung
            giay_troi = 0.0 if nguon_truoc is None else min(5.0, max(0.0, nguon - nguon_truoc))
            nguon_truoc = nguon
            moc_khung_truoc = bay_gio
            ket_qua = thong_ke.nap(nhan_that, dang_chay, giay_troi, nguon)
            ket_qua_phat_hien = thong_ke_phat_hien.nap(nhan_that, bao_lua, giay_troi, nguon)
            ms_tong_xu_ly = (time.time() - bat_dau) * 1000

            cao, rong = anh.shape[:2]
            goc_lech = cx = cy = do_tin = 0.0
            for pending in chi_cay["pending_boxes"]:
                x, y, w, h = (int(v) for v in pending["box"])
                cv2.rectangle(anh, (x, y), (x+w, y+h), (160, 160, 160), 1)
                cv2.putText(anh, "CHO KIEM TRA", (x, max(12, y-5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.35, (180, 180, 180), 1)
            for (x, y, w, h), diem, ten in hop_khoi:
                cv2.rectangle(anh, (x, y), (x + w, y + h), (200, 200, 200), 1)
                cv2.putText(anh, f"{ten} {diem:.2f}", (x, max(10, y - 4)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (200, 200, 200), 1)
            # Mau hop PHAI phan biet "dang nghi" voi "da bao chay". Truoc day
            # hop luon do nen nguoi xem tuong da bao dong, trong khi tang xac
            # nhan van dang giu.
            for hop, diem, ten in hop_lua:
                confirmed_here = hop in chi_tg["confirmed_boxes"]
                x, y, w, h = (int(v) for v in hop)
                mau_hop = (0, 0, 255) if confirmed_here else (0, 190, 255)
                day = 3 if confirmed_here else 1
                cv2.rectangle(anh, (x, y), (x + w, y + h), mau_hop, day)
                nhan_hop = ("XAC NHAN" if confirmed_here else "nghi")
                if che_do != "MAU":
                    nhan_hop += f" {diem:.2f}"
                cv2.putText(anh, nhan_hop, (x, max(12, y - 5)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.45, mau_hop, 1)
            goc_lenh, trang_ngam = ngam.nap(hop_tot, rong, nguon_khung)
            if hop_tot is not None:
                (x, y, w, h), do_tin, _ = next(p for p in hop_lua if p[0] == hop_tot)
                cx, cy = x + w / 2, y + h / 2
                goc_lech = (cx - rong / 2) / rong * GOC_MO_ONG_KINH
                cv2.line(anh, (int(cx), 0), (int(cx), cao), (0, 255, 255), 1)
            # Vach xanh la HUONG LENH gui cho servo, khac vach vang la vi tri
            # do duoc. Hai vach lech nhau chinh la phan chong rung dang lam viec.
            x_lenh = int(rong / 2 + goc_lenh / GOC_MO_ONG_KINH * rong)
            if trang_ngam != "mat":
                cv2.line(anh, (x_lenh, cao - 30), (x_lenh, cao), (0, 255, 0), 2)
                cv2.putText(anh, f"{goc_lenh:+.0f}d {trang_ngam}",
                            (max(2, x_lenh - 42), cao - 36),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 255, 0), 1)

            dem_fps += 1
            if bay_gio - moc_fps >= 1.0:
                fps = dem_fps / (bay_gio - moc_fps)
                dem_fps, moc_fps = 0, bay_gio

            tt = thong_ke.tom_tat()
            tt_phat_hien = thong_ke_phat_hien.tom_tat()
            nhan_chu = ("CHUA GAN NHAN" if nhan_that is None
                        else "CO LUA" if nhan_that else "KHONG CO LUA")
            cv2.line(anh, (rong // 2, 0), (rong // 2, cao), (90, 90, 90), 1)
            if dang_chay:
                trang_thai = (f"GIU CANH BAO ({chi_tg['giay_da_bao']:.0f}s)"
                              if chi_tg["bao_giu"] else f"XAC NHAN LUA ({chi_tg['giay_da_bao']:.0f}s)")
                if chi_tg["dang_lan"]:
                    trang_thai += " - HOP TANG"
            elif hop_lua:
                trang_thai = (f"thay lua {chi_tg['giay_cua_so']:.1f}s "
                              f"({chi_tg['ty_le_cua_so']:.0%}) "
                              f"{chi_tg['so_mau']}/{tham_so.khung_toi_thieu} khung"
                              + ("" if chi_tg["gon"] else " - nhay lung tung")
                              + ("" if chi_tg["du_mau"] else " - chua du mau")
                              + ("" if chi_tg["du_gio"] else " - chua du gio")
                              + ("" if chi_tg["du_ty_le"] else " - thua nhip"))
            else:
                trang_thai = ("vung nghi - chua du bang chung" if chi_cay["pending_boxes"]
                              else "khong thay lua")
            if che_do == "KET-HOP":
                trang_thai += " | canh: " + chi_cay.get("scene", {}).get("status", "unknown")
            canh_fps = ""
            if 0 < fps < 3.0:
                # Duoi 3 khung/giay thi moi phep do theo thoi gian deu yeu, va
                # khong the do duoc tan so nhap nhay cua ngon lua (1-20 Hz).
                canh_fps = "  << FPS QUA THAP"
            dong = [
                f"dot {ma_dot} | {che_do} {mo_ta_che_do()} | {fps:4.1f} fps"
                f" | {ms_xu_ly:5.1f} ms{canh_fps}",
                trang_thai,
                f"NHAN: {nhan_chu}  (G de doi)"
                + (f" | goc lech {goc_lech:+5.1f} do" if hop_tot is not None else ""),
                f"phat hien {tt_phat_hien['recall']:5.1f}% | bao {tt['recall']:5.1f}% | bao nham {tt['ty_le_nham']:5.1f}%"
                f"  {tt['dot_nham_moi_phut']:4.1f} dot/phut",
                f"tre tu moc gan nhan {tt['do_tre_tb']:4.1f}s ({tt['so_lan_do_tre']} lan) | "
                f"TP{thong_ke.o['TP']} FP{thong_ke.o['FP']} "
                f"TN{thong_ke.o['TN']} FN{thong_ke.o['FN']}",
            ]
            lui = (max(44, cao // 9) + 6) if dang_chay else 0
            for i, chu in enumerate(dong):
                vi_tri = (6, 16 + lui + i * 15)
                mau = (0, 160, 255) if (i == 0 and canh_fps) else (0, 255, 0)
                if i == 1:
                    mau = ((0, 0, 255) if dang_chay else
                           (0, 200, 255) if hop_lua else (150, 150, 150))
                elif i == 2:
                    mau = (120, 180, 255) if nhan_that is None else (0, 255, 255)
                cv2.putText(anh, chu, vi_tri, cv2.FONT_HERSHEY_SIMPLEX, 0.42,
                            (0, 0, 0), 3)
                cv2.putText(anh, chu, vi_tri, cv2.FONT_HERSHEY_SIMPLEX, 0.42, mau, 1)

            ghi_log.writerow([datetime.now().isoformat(timespec="milliseconds"),
                              ma_dot, che_do, mo_ta_che_do(),
                              "" if nhan_that is None else nhan_that,
                              int(bao_lua), ket_qua, int(bool(hop_khoi)),
                              f"{do_tin:.3f}", f"{cx:.0f}", f"{cy:.0f}",
                              f"{goc_lech:.2f}", f"{ms_xu_ly:.1f}", f"{fps:.2f}",
                              int(dang_chay), f"{goc_lenh:.2f}", trang_ngam,
                              chi_tg["giay_cua_so"],
                              chi_tg["so_mau"],
                              chi_tg["ty_le_cua_so"], chi_tg["gon"],
                              chi_tg["dang_lan"],
                              f"{chi_so['nhap_nhay_trong']:.3f}",
                              f"{chi_so['nhap_nhay_ngoai']:.3f}",
                              chi_so["v_lech"], chi_so["s_tb"], chi_so["ir_vanh"],
                              chi_so["ty_le_phu"], chi_so["phu_ca_khung"],
                              chi_so["dt_dao_dong"], 3, ket_qua_phat_hien,
                              chi_tg["moi_xac_nhan"], chi_tg["bao_giu"], chi_tg["target_id"],
                              chi_tg["doi_muc_tieu"], int(reconnect or source_gap or chi_tg["reset_khoang_nguon"]
                                                        or chi_cay.get("reset_source", False)),
                              len(hop_lua_tho), len(hop_lua), "|".join(ly_do_loc),
                              f"{ms_tong_xu_ly:.2f}", chi_so.get("ty_le_dao_dong", 0.0),
                              chi_so.get("so_ung_vien", len(phat_hien)),
                              chi_so.get("boundary_uncertain", 0), so_khung, f"{nguon:.6f}",
                              "model_confidence" if che_do != "MAU" else "heuristic",
                              json.dumps(kiem_vung, ensure_ascii=False, separators=(",", ":")),
                              int(chi_tg["selected_confirmed"]), len(chi_tg["confirmed_boxes"]),
                              chi_tg["held_sources"],
                              json.dumps(chi_tg["source_details"], ensure_ascii=False, separators=(",", ":")),
                              len(chi_cay["pending_boxes"]),
                              chi_cay.get("scene", {}).get("status", "not_used"),
                              chi_cay.get("scene", {}).get("reason", ""),
                              json.dumps(chi_cay["decisions"], ensure_ascii=False, separators=(",", ":")),
                              json.dumps({"low_threshold": cay.low_threshold,
                                          "normal_threshold": cay.normal_threshold,
                                          "strong_threshold": cay.strong_threshold}
                                         if che_do == "KET-HOP" else {}, separators=(",", ":"))])
            tep_log.flush()

            if dang_chay:
                ve_canh_bao(anh, bay_gio, bool(chi_tg["dang_lan"]))
                if not chay_truoc and tham_so.keu:
                    keu_bip()
            chay_truoc = dang_chay
            cv2.imshow("Thu nhan dien lua", anh)
            phim = cv2.waitKey(1) & 0xFF
            if phim in (ord("q"), 27):
                break
            if phim == ord("g"):
                nhan_that = 1 if nhan_that is None else (0 if nhan_that else 1)
                thong_ke.bat_dau_pha(nhan_that, nguon_hien_tai)
                thong_ke_phat_hien.bat_dau_pha(nhan_that, nguon_hien_tai)
                print(f"Nhan that -> {'CO LUA' if nhan_that else 'KHONG CO LUA'}")
            if phim == ord("r"):
                dot_moi("bam R")
            if phim == ord("m"):
                if loc_yolo:
                    cac_che_do = ["KET-HOP", "YOLO", "MAU"] if cay is not None else ["YOLO", "MAU"]
                    che_do = cac_che_do[(cac_che_do.index(che_do)+1) % len(cac_che_do)]
                    dot_moi(f"doi sang {che_do}")
                else:
                    print("Chua co model, khong doi duoc che do.")
            if phim == ord("s"):
                nhan_ten = "chuagan" if nhan_that is None else f"nhan{nhan_that}"
                ten = thu_muc_anh / f"{datetime.now():%Y%m%d-%H%M%S-%f}_{nhan_ten}.jpg"
                cv2.imwrite(str(ten), anh_goc)       # Anh GOC, chua ve gi len.
                print(f"Da luu anh goc {ten}")
            if phim in (ord("["), ord("]")):
                buoc = -5 if phim == ord("[") else 5
                loc_mau.dien_tich_toi_thieu = max(5, loc_mau.dien_tich_toi_thieu + buoc)
                if loc_yolo:
                    loc_yolo.nguong = min(0.9, max(0.05, loc_yolo.nguong
                                                   + (0.05 if buoc > 0 else -0.05)))
                dot_moi(f"doi nguong -> {bo_loc.mo_ta_nguong()}")
    finally:
        doc.dung()
        chot_dot("ket thuc")
        if tep_nhan is not None:
            tep_nhan.close()
        tep_tk.close()
        tep_log.close()
        cv2.destroyAllWindows()
        tt = thong_ke.tom_tat()
        print(f"\nDot cuoi ({ma_dot}): {thong_ke.o}")
        print(f"  trang thai bao theo nhan : {tt['recall']:.1f}%")
        print(f"  phat hien tung khung theo nhan : {thong_ke_phat_hien.tom_tat()['recall']:.1f}%")
        print(f"  bao nham theo khung: {tt['ty_le_nham']:.1f}%")
        print(f"  dot bao nham/phut : {tt['dot_nham_moi_phut']:.2f}")
        print(f"  tre tu moc gan nhan  : {tt['do_tre_tb']:.2f}s "
              f"tren {tt['so_lan_do_tre']} lan")
        print(f"Nhat ky tung khung: {tham_so.log}")
        print(f"Tong ket theo dot : {tham_so.tong_ket}")


if __name__ == "__main__":
    main()
