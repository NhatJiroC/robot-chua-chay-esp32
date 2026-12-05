"""Recorded-frame input and evaluation counters for the fire module.

The reader preserves source IDs/timestamps. Ground truth belongs only to
ThongKe; none of its methods reset or influence a detector.
"""
import math
import re
import time
import warnings
from pathlib import Path

import cv2


class DocThuMuc:
    """Replay ``<original_id>_<source_milliseconds>.jpg`` in source order.

    Scheduling starts at the first recorded timestamp, but returned timestamps
    retain their original values. Invalid metadata is rejected rather than
    silently replacing source time with the processing clock.
    """

    _TEN_TEP = re.compile(r"^([0-9]+)_([0-9]+)$")

    def __init__(self, thu_muc, nhanh=False):
        paths = list(Path(thu_muc).glob("*.jpg"))
        if not paths:
            raise SystemExit(f"Khong co khung nao trong {thu_muc}")
        parsed = []
        for path in paths:
            match = self._TEN_TEP.fullmatch(path.stem)
            if match is None or int(match[1]) < 1:
                raise ValueError(f"Ten anh phai la <id_duong>_<ms_nguon>.jpg: {path.name}")
            parsed.append((int(match[1]), int(match[2]), path))
        parsed.sort(key=lambda item: item[0])
        for previous, current in zip(parsed, parsed[1:]):
            if current[0] <= previous[0]:
                raise ValueError(f"ID anh bi trung: {current[2].name}")
            if current[1] <= previous[1]:
                raise ValueError(f"Moc ms nguon phai tang dan: {current[2].name}")

        self.cac_id = [item[0] for item in parsed]
        self.moc = [item[1] for item in parsed]
        self.tep = [item[2] for item in parsed]
        self.vi_tri = 0
        self.co_moc_that = True
        self.giay_nguon = self.moc[0] / 1000.0
        self.khung = None
        self.so_khung = 0
        self.luc_co_khung = time.time()
        self.so_lan_noi = 1
        self.loi = None
        self.tep_loi = []
        self.nhanh = nhanh
        self.het = False
        self.bat_dau = time.monotonic()
        self._da_dung = False
        print(f"Phat lai {len(self.tep)} khung tu {thu_muc}"
              + (" (toc do toi da)" if nhanh else ""))

    @staticmethod
    def _ms(tep):
        match = DocThuMuc._TEN_TEP.fullmatch(Path(tep).stem)
        if match is None or int(match[1]) < 1:
            raise ValueError(f"Ten anh khong co ID/moc ms hop le: {Path(tep).name}")
        return int(match[2])

    def _snapshot(self, loi=None):
        return (None if self.khung is None else self.khung.copy(),
                self.so_khung, self.luc_co_khung, self.so_lan_noi,
                loi, self.giay_nguon)

    def lay(self):
        if self._da_dung:
            self.het = True
            return self._snapshot("Da dung phat lai")
        while self.vi_tri < len(self.tep):
            if not self.nhanh:
                target = (self.moc[self.vi_tri] - self.moc[0]) / 1000.0
                remaining = target - (time.monotonic() - self.bat_dau)
                if remaining > 0:
                    time.sleep(min(remaining, 0.5))
                    # Keep UI responsive while waiting, without inventing a
                    # new frame ID or a new source timestamp.
                    if target - (time.monotonic() - self.bat_dau) > 0.001:
                        return self._snapshot()
            index = self.vi_tri
            self.vi_tri += 1
            image = cv2.imread(str(self.tep[index]), cv2.IMREAD_COLOR)
            if image is None:
                self.loi = f"Bo qua anh hong: {self.tep[index].name}"
                self.tep_loi.append(str(self.tep[index]))
                warnings.warn(self.loi, RuntimeWarning, stacklevel=2)
                # In fast playback continue to the next decodable frame in
                # this same call. No old image is relabeled as a new frame.
                continue
            self.khung = image
            self.so_khung = self.cac_id[index]
            self.giay_nguon = self.moc[index] / 1000.0
            self.luc_co_khung = time.time()
            warning = self.loi
            self.loi = None
            return self._snapshot(warning)
        # Only the call AFTER the last returned valid frame reports EOF.
        self.het = True
        return self._snapshot("Het khung")

    def dung(self):
        self._da_dung = True
        self.het = True


class ThongKe:
    """Score labels without changing inference state.

    ``so_khung_xu_ly`` remains the labeled sample count for compatibility.
    ``tong_khung_xu_ly`` counts every processed frame and is used for FPS.
    Negative observed time requires two negative endpoints and no source gap.
    """

    def __init__(self, khung_ngat_dot=0, giay_mat_nguon=2.0):
        if int(khung_ngat_dot) != khung_ngat_dot or khung_ngat_dot < 0:
            raise ValueError("khung_ngat_dot phai la so nguyen khong am")
        if not math.isfinite(giay_mat_nguon) or giay_mat_nguon <= 0:
            raise ValueError("giay_mat_nguon phai lon hon 0")
        self.khung_ngat_dot = int(khung_ngat_dot)
        self.giay_mat_nguon = float(giay_mat_nguon)
        self.dat_lai()

    def dat_lai(self, giay_nguon=None):
        self.o = {"TP": 0, "FP": 0, "TN": 0, "FN": 0}
        self.so_khung_xu_ly = 0
        self.so_khung_co_nhan = 0
        self.tong_khung_xu_ly = 0
        self.khung_im_lang = 10 ** 9
        self.bao_truoc = False
        self.dot_bao_nham = 0
        self.giay_khong_lua = 0.0
        self.giay_gian_doan = 0.0
        self.so_khoang_ngat = 0
        self.so_moc_thoi_gian_loi = 0
        self.so_mau_do_tre_bi_ngat = 0
        self.do_tre = []
        self.cho_do_tre = None
        self.luc_bat_dau = time.time()
        self.nguon_bat_dau = giay_nguon
        self.nguon_cuoi = giay_nguon
        self._nguon_khung_truoc = None
        self._nhan_khung_truoc = None
        self._nhan_pha = None
        self._thoi_gian_hop_le = True

    def giay_quan_sat(self):
        if not self._thoi_gian_hop_le:
            return float("nan")
        if self.nguon_bat_dau is None or self.nguon_cuoi is None:
            return 0.0
        return max(0.0, self.nguon_cuoi - self.nguon_bat_dau)

    def fps_trung_binh(self):
        seconds = self.giay_quan_sat()
        return self.tong_khung_xu_ly / seconds if seconds > 0 else float("nan")

    def bat_dau_pha(self, nhan_that, giay_nguon=None):
        if nhan_that not in (None, 0, 1):
            raise ValueError("Nhan that phai la None, 0 hoac 1")
        # This affects scoring only. In particular do not overwrite the last
        # processed label/time: a transition is not a negative interval.
        self._nhan_pha = nhan_that
        self.bao_truoc = False
        self.khung_im_lang = 10 ** 9
        if self.nguon_bat_dau is None and giay_nguon is not None:
            self.nguon_bat_dau = giay_nguon
        self.cho_do_tre = giay_nguon if nhan_that == 1 else None

    def nap(self, nhan_that, bao_lua, giay_troi, giay_nguon=None):
        if nhan_that not in (None, 0, 1):
            raise ValueError("Nhan that phai la None, 0 hoac 1")
        timestamp = time.time() if giay_nguon is None else float(giay_nguon)
        if not math.isfinite(timestamp):
            raise ValueError("Moc thoi gian nguon khong hop le")
        if not math.isfinite(float(giay_troi)) or giay_troi < 0:
            raise ValueError("Khoang thoi gian khong hop le")
        if nhan_that != self._nhan_pha:
            self.bat_dau_pha(nhan_that, timestamp)
        previous = self._nguon_khung_truoc
        interval = (timestamp - previous) if previous is not None else 0.0
        # Without an explicit source time retain the legacy interval input,
        # but never infer an interval before the first processed frame.
        if giay_nguon is None and previous is not None:
            interval = float(giay_troi)
        discontinuity = interval < 0 or interval > self.giay_mat_nguon
        if previous is not None and timestamp < previous:
            self._thoi_gian_hop_le = False
            self.so_moc_thoi_gian_loi += 1
            discontinuity = True
        if discontinuity:
            self.so_khoang_ngat += 1
            self.giay_gian_doan += max(0.0, interval)
            self.bao_truoc = False
            self.khung_im_lang = 10 ** 9
            if self.cho_do_tre is not None:
                self.so_mau_do_tre_bi_ngat += 1
                self.cho_do_tre = None
        if self.nguon_bat_dau is None:
            self.nguon_bat_dau = timestamp
        self.nguon_cuoi = timestamp
        self.tong_khung_xu_ly += 1
        if nhan_that == 0 and self._nhan_khung_truoc == 0 and not discontinuity:
            self.giay_khong_lua += max(0.0, interval)
        self._nguon_khung_truoc = timestamp
        self._nhan_khung_truoc = nhan_that
        if nhan_that is None:
            return "CHUA_GAN"

        self.so_khung_xu_ly += 1
        self.so_khung_co_nhan += 1
        bao_lua = bool(bao_lua)
        if nhan_that == 0:
            if bao_lua:
                if not self.bao_truoc and self.khung_im_lang > self.khung_ngat_dot:
                    self.dot_bao_nham += 1
                self.khung_im_lang = 0
            else:
                self.khung_im_lang += 1
        if nhan_that == 1 and bao_lua and self.cho_do_tre is not None:
            self.do_tre.append(max(0.0, timestamp - self.cho_do_tre))
            self.cho_do_tre = None
        self.bao_truoc = bao_lua
        result = ("TP" if bao_lua and nhan_that else
                  "FP" if bao_lua and not nhan_that else
                  "FN" if nhan_that else "TN")
        self.o[result] += 1
        return result

    def tom_tat(self):
        positive = self.o["TP"] + self.o["FN"]
        negative = self.o["FP"] + self.o["TN"]
        return {
            "recall": 100.0 * self.o["TP"] / positive if positive else float("nan"),
            "ty_le_nham": 100.0 * self.o["FP"] / negative if negative else float("nan"),
            "dot_nham_moi_phut": (self.dot_bao_nham / (self.giay_khong_lua / 60.0)
                                   if self.giay_khong_lua > 5 else float("nan")),
            "do_tre_tb": sum(self.do_tre) / len(self.do_tre) if self.do_tre else float("nan"),
            "so_lan_do_tre": len(self.do_tre),
            "tong_khung": self.tong_khung_xu_ly,
            "khung_co_nhan": self.so_khung_co_nhan,
            "giay_gian_doan": self.giay_gian_doan,
            "so_mau_do_tre_bi_ngat": self.so_mau_do_tre_bi_ngat,
            "thoi_gian_hop_le": int(self._thoi_gian_hop_le),
        }
