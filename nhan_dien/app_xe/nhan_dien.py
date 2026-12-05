"""Chạy bộ nhận diện lửa có sẵn (test_lua.py + fire_*.py) trong một luồng riêng.

Không viết lại thuật toán: lớp này gọi đúng các lớp LocMau, LocYolo,
DecisionTreeFusion, MultiSourceConfirmation, NgamMuc và giữ đúng thứ tự xử lý
của vòng lặp chính trong test_lua.py (KET-HOP / YOLO / MAU, đặt lại lịch sử khi
nối lại luồng, khi khoảng nguồn > 2 s hoặc khi camera quay).

Phần gán nhãn, thống kê TP/FP và cửa sổ OpenCV của test_lua.py không có ở đây;
muốn đo đạc thì vẫn dùng các file CHAY_*.cmd cũ.
"""
import csv
import json
import math
import queue
import threading
import time
from dataclasses import dataclass, field, replace
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from fire_color import LocMau
from fire_confirmation import MultiSourceConfirmation
from fire_fusion import DecisionTreeFusion
from test_lua import LocYolo, NgamMuc, kiem_tra_vat_ly, la_lua

GIAY_COI_LA_MAT_KET_NOI = 2.0
CAC_CHE_DO = ("KET-HOP", "YOLO", "MAU")


@dataclass
class HopLua:
    hop: tuple            # (x, y, w, h) theo điểm ảnh gốc
    diem: float
    xac_nhan: bool        # đã qua tầng xác nhận theo thời gian ở chính khung này
    nhanh: str = ""
    ly_do: str = ""
    target_id: int = 0


@dataclass
class KetQua:
    so_khung: int = 0
    giay_nguon: float = 0.0
    luc: float = 0.0                       # đồng hồ PC lúc có kết quả
    anh: object = None                     # ảnh BGR gốc, chưa vẽ gì
    rong: int = 0
    cao: int = 0
    che_do: str = "MAU"
    mo_ta_nguong: str = ""
    hop_lua: list = field(default_factory=list)
    hop_cho: list = field(default_factory=list)     # [(hop, ly_do)] vùng chờ kiểm tra (cây)
    hop_khoi: list = field(default_factory=list)    # [(hop, diem)]
    dang_chay: bool = False
    bao_giu: bool = False
    trang_thai: int = 0                    # 0 không thấy · 1 nghi · 2 đã xác nhận (hộp hiện tại)
    hop_tot: tuple = None
    do_tin: float = 0.0
    goc_lech: float = None                 # độ, dương = lửa lệch phải
    goc_doc: float = None                  # độ, dương = lửa cao hơn tâm
    goc_lenh: float = 0.0                  # hướng lệnh đã chống rung của NgamMuc
    trang_ngam: str = "mat"
    giay_cua_so: float = 0.0
    so_mau: int = 0
    giay_da_bao: float = 0.0
    dt_vung: float = 0.0                   # phần nghìn diện tích khung
    dang_lan: bool = False
    canh: str = ""
    ly_do_canh: str = ""
    chi_tiet_cay: list = field(default_factory=list)
    chi_tiet_nguon: list = field(default_factory=list)
    cau_hinh_cay: dict = field(default_factory=dict)
    du_mau: bool = False
    du_gio: bool = False
    du_ty_le: bool = False
    ty_le_cua_so: float = 0.0
    so_hop_tho: int = 0
    so_nguon_xac_nhan: int = 0
    target_id: int = 0
    ten_model: str = None
    trang_thai_nap: str = "dang_nap"
    trung_khung: bool = False
    fps: float = 0.0
    ms_xu_ly: float = 0.0
    mat_ket_noi: bool = False
    tuoi_khung: float = 0.0
    loi: str = None


class BoNhanDien:
    """Luồng nhận diện. UI chỉ đọc ket_qua() và gửi lệnh qua các hàm công khai."""

    def __init__(self, cau_hinh, tao_nguon, thu_muc_goc, thu_muc_log=None):
        self.ch = dict(cau_hinh["nhan_dien"])
        self.goc_mo = float(cau_hinh["camera"]["goc_mo_ngang"])
        self.tao_nguon = tao_nguon            # hàm trả về bộ đọc có .lay() và .dung()
        self.goc = Path(thu_muc_goc)
        self.thu_muc_log = Path(thu_muc_log) if thu_muc_log else self.goc / "logs"
        self.tap_lop = tuple(str(t).lower() for t in self.ch["lop_lua"])
        self.che_do = str(self.ch["che_do"]).upper()
        if self.che_do not in CAC_CHE_DO:
            self.che_do = "KET-HOP"
        self.trang_thai_nap = "dang_nap"       # dang_nap · san_sang · loi
        self.thong_bao_nap = "Đang nạp bộ nhận diện…"
        self.ten_model = None
        self.loc_yolo = None
        self.cay = None
        self._kq = KetQua(che_do=self.che_do)
        self._khoa = threading.Lock()
        self._lenh = queue.Queue()
        self.chay = True
        self.nguon = None
        self._khung_da_xu_ly = None
        self._luong = threading.Thread(target=self._vong_lap, name="nhan-dien", daemon=True)
        self._luong.start()

    # ------------------------------------------------------------ công khai
    def ket_qua(self):
        with self._khoa:
            return self._kq

    def doi_che_do(self, che_do=None):
        """Queue a mode choice; model loading happens only on the worker."""
        if che_do is not None and che_do not in CAC_CHE_DO:
            raise ValueError(f"Chế độ không hợp lệ: {che_do}")
        self._lenh.put(("doi_che_do", che_do))

    def chinh_nguong(self, buoc):
        self._lenh.put(("nguong", buoc))

    def luu_anh(self):
        self._lenh.put(("luu_anh",))

    def dung(self):
        self.chay = False
        if self.nguon is not None:
            try:
                self.nguon.dung()
            except Exception:
                pass
        if threading.current_thread() is not self._luong:
            self._luong.join(timeout=1.0)

    # ------------------------------------------------------------ nạp
    def _duong_model(self):
        for khoa in ("model", "model_du_phong"):
            ten = self.ch.get(khoa)
            if not ten:
                continue
            p = Path(ten)
            if not p.is_absolute():
                p = self.goc / p
            if p.is_file():
                return p
        return None

    def _nap(self):
        self.loc_mau = LocMau(int(self.ch["dien_tich"]), int(self.ch["khung_xac_nhan"]),
                              int(self.ch["khung_giu"]), True)
        self.xac_nhan = MultiSourceConfirmation(float(self.ch["giay_xac_nhan"]),
                                                float(self.ch["ty_le_cua_so"]),
                                                float(self.ch["giay_nha"]),
                                                khung_toi_thieu=int(self.ch["khung_toi_thieu"]))
        self.ngam = NgamMuc(self.goc_mo, float(self.ch["vung_chet"]), float(self.ch["he_so_muot"]))
        self._chuyen_che_do(self.che_do)

    def _chuyen_che_do(self, che_do):
        self.che_do = che_do
        self._dat_lai_lich_su()
        self.cay = None
        self.trang_thai_nap = "dang_nap"
        self.thong_bao_nap = f"Đang nạp chế độ {che_do}…"
        self._xoa_quan_sat(self.thong_bao_nap)
        try:
            if che_do in ("KET-HOP", "YOLO") and self.loc_yolo is None:
                duong = self._duong_model()
                if duong is None:
                    raise FileNotFoundError("Không thấy model YOLO đã cấu hình")
                self.loc_yolo = LocYolo(str(duong), float(self.ch["nguong"]))
                self.ten_model = str(duong)
            self.cay = self._tao_cay() if che_do == "KET-HOP" else None
        except Exception as loi:
            self.trang_thai_nap = "loi"
            self.thong_bao_nap = f"Không chạy được {che_do}: {loi}. Chọn MÀU nếu cần thử riêng."
            self._xoa_quan_sat(self.thong_bao_nap)
            return
        self.trang_thai_nap = "san_sang"
        self.thong_bao_nap = ""
        self._xoa_quan_sat()

    def _tao_cay(self):
        thuong = self.loc_yolo.nguong
        return DecisionTreeFusion(low_threshold=min(float(self.ch["nguong_yeu"]), thuong),
                                  normal_threshold=thuong,
                                  strong_threshold=max(float(self.ch["nguong_manh"]), thuong))

    def mo_ta_nguong(self):
        if self.che_do == "KET-HOP" and self.cay is not None:
            return (f"yếu {self.cay.low_threshold:.2f} · thường {self.cay.normal_threshold:.2f}"
                    f" · mạnh {self.cay.strong_threshold:.2f}")
        if self.che_do == "YOLO" and self.loc_yolo is not None:
            return f"conf {self.loc_yolo.nguong:.2f}"
        if hasattr(self, "loc_mau"):
            return f"diện tích ≥ {self.loc_mau.dien_tich_toi_thieu}"
        return ""

    def _dat_lai_lich_su(self):
        self._khung_da_xu_ly = None
        self.loc_mau.dat_lai()
        self.xac_nhan.dat_lai()
        self.ngam.dat_lai()
        if self.loc_yolo:
            self.loc_yolo.dat_lai()
        if self.cay is not None:
            self.cay.dat_lai()

    # ------------------------------------------------------------ lệnh từ UI
    def _xu_ly_lenh(self, anh_goc):
        while True:
            try:
                lenh = self._lenh.get_nowait()
            except queue.Empty:
                return
            if lenh[0] == "doi_che_do":
                vong = list(CAC_CHE_DO)
                moi = lenh[1] if len(lenh) > 1 and lenh[1] is not None else vong[(vong.index(self.che_do)+1) % len(vong)]
                self._chuyen_che_do(moi)
            elif lenh[0] == "nguong":
                buoc = lenh[1]
                self.loc_mau.dien_tich_toi_thieu = max(5, self.loc_mau.dien_tich_toi_thieu + 5 * buoc)
                if self.loc_yolo:
                    self.loc_yolo.nguong = min(0.9, max(0.05, self.loc_yolo.nguong + 0.05 * buoc))
                    if self.che_do == "KET-HOP":
                        self.cay = self._tao_cay()
                self._dat_lai_lich_su()
                self._xoa_quan_sat()
            elif lenh[0] == "luu_anh" and anh_goc is not None:
                thu_muc = self.goc / "dataset"
                thu_muc.mkdir(exist_ok=True)
                ten = thu_muc / f"{datetime.now():%Y%m%d-%H%M%S-%f}_app.jpg"
                cv2.imwrite(str(ten), anh_goc)

    # ------------------------------------------------------------ log
    def _mo_log(self):
        if not self.ch.get("ghi_log", True):
            return None, None
        try:
            self.thu_muc_log.mkdir(parents=True, exist_ok=True)
            tep = open(self.thu_muc_log / f"app_nhan_dien_{datetime.now():%Y%m%d_%H%M%S}.csv",
                       "w", newline="", encoding="utf-8")
        except OSError:
            return None, None
        ghi = csv.writer(tep)
        ghi.writerow(["thoi_gian", "so_khung", "giay_nguon", "che_do", "nguong", "so_hop_lua",
                      "dang_chay", "bao_giu", "trang_thai", "do_tin", "goc_lech", "goc_doc",
                      "goc_lenh", "trang_ngam", "giay_cua_so", "so_mau", "canh", "ms_xu_ly", "fps",
                      "ly_do_canh", "so_hop_tho", "so_vung_cho", "so_nguon_xac_nhan",
                      "target_id", "chi_tiet_cay", "chi_tiet_nguon", "cau_hinh_cay", "ten_model"])
        return tep, ghi

    # ------------------------------------------------------------ vòng lặp
    def _cong_bo(self, **thay):
        with self._khoa:
            kq = KetQua(**{**self._kq.__dict__, **thay})
            self._kq = kq

    def _xoa_quan_sat(self, loi=None, anh=None, mat_ket_noi=False):
        """An error/reset cannot keep an old confirmed box or aiming angle."""
        cao, rong = anh.shape[:2] if anh is not None else (0, 0)
        with self._khoa:
            self._kq = KetQua(che_do=self.che_do, anh=anh, rong=rong, cao=cao,
                              luc=time.time(), loi=loi, mat_ket_noi=mat_ket_noi,
                              ten_model=self.ten_model, trang_thai_nap=self.trang_thai_nap,
                              mo_ta_nguong=self.mo_ta_nguong())

    def _vong_lap(self):
        try:
            self._nap()
        except Exception as loi:
            self.trang_thai_nap = "loi"
            self.thong_bao_nap = f"Lỗi khởi tạo nhận diện: {loi}"
            self._xoa_quan_sat(self.thong_bao_nap)
            return
        if not self.chay:
            return
        tep_log, ghi_log = self._mo_log()
        try:
            self.nguon = self.tao_nguon()
        except Exception as loi:
            self.trang_thai_nap = "loi"
            self.thong_bao_nap = f"Không mở được nguồn hình: {loi}"
            self._xoa_quan_sat(self.thong_bao_nap, mat_ket_noi=True)
            if tep_log is not None:
                tep_log.close()
            return
        khung_cuoi, noi_cuoi = -1, None
        nguon_truoc = None
        da_bao_mat = False
        dem_fps, moc_fps, fps = 0, time.time(), 0.0
        try:
            while self.chay:
                # Recovery and explicit mode changes work without a new frame.
                self._xu_ly_lenh(self.ket_qua().anh)
                if not self.chay:
                    break
                anh, so_khung, luc_co_khung, so_lan_noi, loi, nguon_khung = self.nguon.lay()
                if getattr(self.nguon, "het", False):
                    # Phát lại xong: mở lại từ đầu (bộ đọc ghi rõ đây là nguồn mới).
                    try:
                        self.nguon.dung()
                    except Exception:
                        pass
                    self.nguon = self.tao_nguon()
                    khung_cuoi, noi_cuoi = -1, None
                    nguon_truoc = None
                    self._dat_lai_lich_su()
                    self._xoa_quan_sat()
                    time.sleep(.005)
                    continue
                if noi_cuoi is None:
                    noi_cuoi = so_lan_noi
                reconnect = so_lan_noi != noi_cuoi
                source_gap = (so_khung != khung_cuoi and nguon_truoc is not None
                              and (nguon_khung < nguon_truoc
                                   or nguon_khung - nguon_truoc > GIAY_COI_LA_MAT_KET_NOI))
                if reconnect or source_gap:
                    noi_cuoi = so_lan_noi
                    self._dat_lai_lich_su()
                    khung_cuoi = -1

                if anh is None:
                    if not da_bao_mat:
                        self._dat_lai_lich_su()
                        da_bao_mat = True
                    self._xoa_quan_sat(loi or "Đang chờ khung hình…", mat_ket_noi=True)
                    time.sleep(0.05)
                    continue

                tuoi = time.time() - luc_co_khung
                if so_khung == khung_cuoi:
                    if tuoi > GIAY_COI_LA_MAT_KET_NOI:
                        if not da_bao_mat:
                            self._dat_lai_lich_su()
                            da_bao_mat = True
                        self._xoa_quan_sat(loi or "Không có khung hình mới", anh=anh,
                                          mat_ket_noi=True)
                        self._cong_bo(tuoi_khung=tuoi)
                    time.sleep(0.005)
                    continue
                khung_cuoi = so_khung
                da_bao_mat = False
                kq = self._xu_ly(anh, so_khung, nguon_khung)
                if kq.trung_khung:
                    continue
                nguon_truoc = nguon_khung

                dem_fps += 1
                bay_gio = time.time()
                if bay_gio - moc_fps >= 1.0:
                    fps = dem_fps / (bay_gio - moc_fps)
                    dem_fps, moc_fps = 0, bay_gio
                kq.fps = fps
                kq.tuoi_khung = tuoi
                kq.loi = loi or kq.loi
                kq.luc = bay_gio
                with self._khoa:
                    self._kq = kq
                if ghi_log is not None:
                    ghi_log.writerow([datetime.now().isoformat(timespec="milliseconds"), so_khung,
                                      f"{nguon_khung:.3f}", kq.che_do, kq.mo_ta_nguong,
                                      len(kq.hop_lua), int(kq.dang_chay), int(kq.bao_giu),
                                      kq.trang_thai, f"{kq.do_tin:.3f}",
                                      "" if kq.goc_lech is None else f"{kq.goc_lech:.2f}",
                                      "" if kq.goc_doc is None else f"{kq.goc_doc:.2f}",
                                      f"{kq.goc_lenh:.2f}", kq.trang_ngam, kq.giay_cua_so,
                                      kq.so_mau, kq.canh, f"{kq.ms_xu_ly:.1f}", f"{fps:.2f}",
                                      kq.ly_do_canh, kq.so_hop_tho, len(kq.hop_cho),
                                      kq.so_nguon_xac_nhan, kq.target_id,
                                      json.dumps(kq.chi_tiet_cay, ensure_ascii=False),
                                      json.dumps(kq.chi_tiet_nguon, ensure_ascii=False),
                                      json.dumps(kq.cau_hinh_cay), kq.ten_model or ""])
                    if so_khung % 20 == 0:
                        tep_log.flush()
        except Exception as loi:
            self.trang_thai_nap = "loi"
            self.thong_bao_nap = f"Bộ nhận diện dừng vì lỗi: {loi}"
            self._dat_lai_lich_su()
            self._xoa_quan_sat(self.thong_bao_nap, mat_ket_noi=True)
            import traceback
            traceback.print_exc()
        finally:
            if tep_log is not None:
                tep_log.close()
            if self.nguon is not None:
                try:
                    self.nguon.dung()
                except Exception:
                    pass

    def _xu_ly(self, anh_goc, so_khung, nguon_khung):
        """Một khung, đúng thứ tự của test_lua.main()."""
        che_do = self.che_do
        bat_dau = time.time()
        cu = self._khung_da_xu_ly
        if cu is not None:
            if (anh_goc.shape[:2] != (cu.cao, cu.rong)
                    or so_khung < cu.so_khung or nguon_khung < cu.giay_nguon
                    or nguon_khung-cu.giay_nguon > GIAY_COI_LA_MAT_KET_NOI):
                self._dat_lai_lich_su()
            elif so_khung == cu.so_khung or abs(float(nguon_khung)-cu.giay_nguon) <= 1e-9:
                return replace(cu, trung_khung=True)
        if self.trang_thai_nap != "san_sang":
            cao, rong = anh_goc.shape[:2]
            return KetQua(so_khung=so_khung, giay_nguon=nguon_khung, anh=anh_goc,
                          rong=rong, cao=cao, che_do=che_do, loi=self.thong_bao_nap,
                          ten_model=self.ten_model, trang_thai_nap=self.trang_thai_nap)
        chi_cay = {"decisions": [], "pending_boxes": [], "scene": {}, "reset_source": False}
        if che_do == "MAU":
            phat_hien, chi_so = self.loc_mau.tim(anh_goc, giay_nguon=nguon_khung)
        elif che_do == "KET-HOP":
            _, chi_so = self.loc_mau.tim(anh_goc, giay_nguon=nguon_khung)
            phat_hien, _ = self.loc_yolo.tim(anh_goc, nguong=self.cay.low_threshold)
        else:
            phat_hien, chi_so = self.loc_yolo.tim(anh_goc)
        hop_lua = [p for p in phat_hien if la_lua(p[2], self.tap_lop)]
        so_hop_tho = len(hop_lua)
        if che_do == "KET-HOP":
            hop_lua, chi_cay = self.cay.tim(anh_goc, list(hop_lua), chi_so, nguon_khung)
            if (chi_cay.get("reset_source", False)
                    or chi_cay.get("scene", {}).get("status") in ("moving", "exposure_jump")):
                self.loc_mau.dat_lai()
                self.xac_nhan.dat_lai()
                self.ngam.dat_lai()
        elif che_do == "YOLO":
            hop_lua = [pd for pd in hop_lua if kiem_tra_vat_ly(anh_goc, pd[0], True)[0]]
        hop_khoi = [(p[0], p[1]) for p in phat_hien if not la_lua(p[2], self.tap_lop)]

        cao, rong = anh_goc.shape[:2]
        dang_chay, hop_tot, chi_tg = self.xac_nhan.nap_many(
            hop_lua, nguon_khung, rong, heuristic_scores=che_do == "MAU")
        goc_lenh, trang_ngam = self.ngam.nap(hop_tot, rong, nguon_khung)

        xac_nhan_hop = [tuple(b) for b in chi_tg.get("confirmed_boxes", [])]
        cac_hop = []
        for h, diem, _ in hop_lua:
            hop = tuple(float(v) for v in h)
            nhanh = next((d for d in chi_cay["decisions"] if tuple(d["box"]) == hop), {})
            nguon = next((d for d in chi_tg.get("target_ids", []) if tuple(d["box"]) == hop), {})
            cac_hop.append(HopLua(hop, float(diem), hop in xac_nhan_hop,
                                 nhanh.get("branch", ""), nhanh.get("reason", ""),
                                 int(nguon.get("target_id", 0))))
        do_tin = 0.0
        goc_lech = goc_doc = None
        dt_vung = 0.0
        if hop_tot is not None:
            khop = next((p for p in hop_lua if tuple(float(v) for v in p[0]) == tuple(hop_tot)), None)
            x, y, w, h = hop_tot
            do_tin = float(khop[1]) if khop else 0.0
            cx, cy = x + w / 2, y + h / 2
            goc_lech = (cx - rong / 2) / rong * self.goc_mo
            goc_mo_doc = self.goc_mo * cao / rong
            goc_doc = (cao / 2 - cy) / cao * goc_mo_doc
            dt_vung = 1000.0 * w * h / (rong * cao)

        if dang_chay and chi_tg.get("selected_confirmed"):
            trang_thai = 2
        elif hop_lua or dang_chay or chi_cay.get("pending_boxes"):
            trang_thai = 1
        else:
            trang_thai = 0
        hop_cho = [(tuple(p["box"]), p.get("reason", "")) for p in chi_cay.get("pending_boxes", [])]
        kq = KetQua(
            so_khung=so_khung, giay_nguon=nguon_khung, anh=anh_goc, rong=rong, cao=cao,
            che_do=che_do, mo_ta_nguong=self.mo_ta_nguong(), hop_lua=cac_hop, hop_cho=hop_cho,
            hop_khoi=hop_khoi, dang_chay=bool(dang_chay), bao_giu=bool(chi_tg.get("bao_giu")),
            trang_thai=trang_thai, hop_tot=None if hop_tot is None else tuple(hop_tot),
            do_tin=do_tin, goc_lech=goc_lech, goc_doc=goc_doc, goc_lenh=float(goc_lenh),
            trang_ngam=trang_ngam, giay_cua_so=float(chi_tg.get("giay_cua_so", 0.0)),
            so_mau=int(chi_tg.get("so_mau", 0)), giay_da_bao=float(chi_tg.get("giay_da_bao", 0.0)),
            dt_vung=dt_vung, dang_lan=bool(chi_tg.get("dang_lan", 0)),
            canh=chi_cay.get("scene", {}).get("status", "") if che_do == "KET-HOP" else "",
            ly_do_canh=chi_cay.get("scene", {}).get("reason", ""),
            chi_tiet_cay=chi_cay["decisions"], chi_tiet_nguon=chi_tg.get("source_details", []),
            cau_hinh_cay={"low_threshold": self.cay.low_threshold,
                          "normal_threshold": self.cay.normal_threshold,
                          "strong_threshold": self.cay.strong_threshold} if che_do == "KET-HOP" else {},
            du_mau=bool(chi_tg.get("du_mau")), du_gio=bool(chi_tg.get("du_gio")),
            du_ty_le=bool(chi_tg.get("du_ty_le")), ty_le_cua_so=float(chi_tg.get("ty_le_cua_so", 0.)),
            so_hop_tho=so_hop_tho, so_nguon_xac_nhan=len(xac_nhan_hop),
            target_id=int(chi_tg.get("target_id", 0)), ten_model=self.ten_model,
            trang_thai_nap=self.trang_thai_nap,
            ms_xu_ly=(time.time()-bat_dau)*1000)
        self._khung_da_xu_ly = kq
        return kq


# ---------------------------------------------------------------- nguồn giả lập
class CameraGiaLap:
    """Nguồn hình tổng hợp để chạy app khi chưa có camera. Ngọn lửa vẽ bằng OpenCV.

    Chỉ để thử giao diện; đừng dùng nó để đánh giá bộ nhận diện.
    """

    def __init__(self, rong=640, cao=480, fps=12):
        self.rong, self.cao, self.chu_ky = rong, cao, 1.0 / fps
        self.so_khung = 0
        self.so_lan_noi = 1
        self.het = False
        self._bat_dau = time.time()
        self._luc_truoc = 0.0
        self._anh = None
        self._rng = np.random.default_rng(3)
        nen = np.zeros((cao, rong, 3), np.uint8)
        for y in range(cao):
            v = 38 + int(30 * y / cao)
            nen[y, :] = (v + 6, v + 2, v)
        cv2.rectangle(nen, (0, int(cao * .62)), (rong, cao), (34, 32, 30), -1)
        self._nen = nen

    def _ve(self, t):
        anh = self._nen.copy()
        cx = int(self.rong * (0.56 + 0.06 * math.sin(t * 0.25)))
        day = int(self.cao * 0.70)
        if (t % 40) < 30:          # 30 s có lửa, 10 s không
            for lop, (mau, rong, cao) in enumerate([((40, 120, 255), 46, 150), ((90, 200, 255), 30, 110),
                                                    ((220, 245, 255), 14, 60)]):
                pts = []
                for i in range(24):
                    a = math.pi * 2 * i / 24
                    r = 1 + 0.18 * self._rng.standard_normal()
                    x = cx + math.sin(a) * rong * r * (0.6 + 0.4 * (math.cos(a) < 0))
                    y = day - cao * 0.5 - math.cos(a) * cao * 0.5 * r
                    pts.append((int(x), int(y)))
                cv2.fillPoly(anh, [np.array(pts, np.int32)], mau, lineType=cv2.LINE_AA)
            anh = cv2.GaussianBlur(anh, (5, 5), 0)
        nhieu = self._rng.integers(0, 6, anh.shape, dtype=np.uint8)
        return cv2.add(anh, nhieu)

    def lay(self):
        bay_gio = time.time()
        if bay_gio - self._luc_truoc >= self.chu_ky or self._anh is None:
            self._luc_truoc = bay_gio
            self._anh = self._ve(bay_gio - self._bat_dau)
            self.so_khung += 1
        else:
            time.sleep(0.004)
        return self._anh.copy(), self.so_khung, self._luc_truoc, self.so_lan_noi, None, self._luc_truoc

    def dung(self):
        self.het = False
