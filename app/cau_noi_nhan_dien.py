#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Cầu nối: chạy bộ nhận diện lửa của thư mục thu-nhan-dien-lua (YOLO + MÀU, cây KẾT HỢP, xác nhận theo thời gian)
trên ảnh mà app_dieu_khien.py đang xem, rồi gửi kết quả về app qua UDP để app đổi thành dòng C cho lõi.

App tự chạy tệp này (--camera ket-hop / auto) bằng Python của thư mục nhận diện (.venv-train có torch + ultralytics).
Chạy tay để thử:
    <python> cau_noi_nhan_dien.py --thu-muc D:\\loc\\thu-nhan-dien-lua --url http://127.0.0.1:8787/api/cam?t=<mã>

Chế độ KẾT HỢP trên xe dùng thêm phép nhận diện cục bộ khi mất một mục tiêu vừa xác nhận.
ESP32-CAM chỉ phục vụ MỘT người xem nên ảnh lấy từ app (app là người xem duy nhất), không đọc thẳng camera.

Đổi kết quả của bộ nhận diện sang ngữ nghĩa dòng C (fire_core.h CameraPacket):
  trạng thái 2 (đã xác nhận: đủ 2 s, 6 mẫu, 60 %) → ok=1, fire=1, x/y = tâm hộp (x phải +, y lên +, −1…1)
  trạng thái 1 (đang nghi)                       → ok=0: TRUNG TÍNH — chưa tính phiếu, cũng không phủ quyết
  trạng thái 0 (ảnh tốt, không thấy lửa)         → ok=1, fire=0 (lõi chỉ phủ quyết khi đủ các điều kiện của nó)
  camera đang quay / đổi sáng mạnh / vừa dừng    → ok=0 (cây KẾT HỢP đang tạm dừng: moving, exposure_jump, settling)
  chưa nạp xong model, lỗi, mất ảnh              → không gửi gì: lõi tự coi ảnh quá hạn sau 1,5 s
Gói kết quả: {"ok","fire","x","y","age_ms","box","tt","conf","canh"} (+ "nghi": [x, y] khi đang nghi có hộp lửa, V2.20); mỗi giây thêm gói trạng thái {"t":"trang_thai",…}.
"""
import argparse
import hashlib
import json
import os
import re
import socket
import sys
import threading
import time
import types
import urllib.request
from pathlib import Path

import cv2
import numpy as np

TUOI_KHUNG = re.compile(rb"X-Khung-Ms:\s*(\d+)", re.I)     # app ghi tuổi khung vào đầu mỗi phần MJPEG
DO_DAI = re.compile(rb"Content-Length:\s*(\d+)\s*\r\n\r\n$", re.I)
# fire_fusion.py tạm dừng cây quyết định ở các trạng thái cảnh này (paused): ảnh chưa dùng được → trung tính, không phủ quyết
CANH_TAM_DUNG = ("moving", "exposure_jump", "settling")


class NguonTuApp:
    """Đọc luồng MJPEG của app (/api/cam). Giao diện như DocLuong của test_lua.py: .lay() trả
    (ảnh BGR, số khung, lúc có khung, số lần nối, lỗi, giây nguồn). Chỉ giữ khung MỚI NHẤT.
    App gửi lại khung cuối mỗi giây khi camera im (và gửi khung đầu hai lần): khung trùng nội dung KHÔNG được
    tính là khung mới, nếu không camera đứng hình vẫn thành 'bằng chứng mới'."""

    def __init__(self, url):
        self.url = url
        self.khung, self.so_khung, self.luc_co_khung, self.giay_nguon = None, 0, 0.0, time.time()
        self.so_lan_noi, self.loi, self.chay = 0, None, True
        self._bam_cuoi = None
        self._khoa = threading.Lock()
        threading.Thread(target=self._vong_lap, daemon=True).start()

    def _nhan(self, jpg, tuoi_ms=None):
        bam = hashlib.blake2b(jpg, digest_size=16).digest()
        if bam == self._bam_cuoi:
            return                                   # khung gửi lại / khung đầu gửi đôi
        anh = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if anh is None:
            return
        now = time.time()
        with self._khoa:
            self._bam_cuoi = bam
            self.khung, self.so_khung = anh, self.so_khung + 1
            self.luc_co_khung = now
            # mốc nguồn = lúc app nhận khung từ ESP32-CAM (app ghi X-Khung-Ms); không có thì lấy lúc nhận ở đây
            self.giay_nguon = now - (tuoi_ms / 1000.0 if tuoi_ms is not None else 0.0)
            self.loi = None

    def _vong_lap(self):
        while self.chay:
            with self._khoa:
                self.so_lan_noi += 1
            try:
                with urllib.request.urlopen(self.url, timeout=15) as r:
                    dem = bytearray()
                    while self.chay:
                        mieng = r.read1(16384)
                        if not mieng:
                            break
                        dem.extend(mieng)
                        while True:
                            a = dem.find(b"\xff\xd8")
                            if a < 0:
                                if len(dem) > 2_000_000:
                                    dem.clear()
                                break
                            dau = bytes(dem[max(0, a - 256):a])        # đầu phần MJPEG của khung này
                            m_dai = DO_DAI.search(dau)
                            if m_dai:                                    # có Content-Length: cắt đúng độ dài
                                cuoi = a + int(m_dai.group(1))
                                if len(dem) < cuoi:
                                    break
                            else:                                        # không có: cắt tới dấu kết thúc JPEG
                                b = dem.find(b"\xff\xd9", a + 2)
                                if b < 0:
                                    break
                                cuoi = b + 2
                            m = TUOI_KHUNG.search(dau)
                            jpg = bytes(dem[a:cuoi])
                            del dem[:cuoi]
                            self._nhan(jpg, int(m.group(1)) if m else None)
                with self._khoa:
                    self.loi = "app đóng luồng ảnh — đang nối lại"
            except Exception as e:
                with self._khoa:
                    self.loi = str(e)[:80]
            if self.chay:
                time.sleep(1.0)

    def lay(self):
        with self._khoa:
            anh = None if self.khung is None else self.khung.copy()
            return anh, self.so_khung, self.luc_co_khung, self.so_lan_noi, self.loi, self.giay_nguon

    def dung(self):
        self.chay = False


def doi_sang_dong_c(kq, now=None):
    """KetQua của BoNhanDien → gói kết quả cho app (None = không gửi). Hàm thuần, kiểm thử được."""
    now = time.time() if now is None else now
    if kq is None or kq.anh is None or kq.mat_ket_noi or kq.trang_thai_nap != "san_sang" or not kq.rong:
        return None
    goi = {"ok": 1, "fire": 0, "x": 0.0, "y": 0.0, "box": None, "tt": int(kq.trang_thai),
           "conf": round(float(kq.do_tin), 3), "canh": kq.canh or "",
           "age_ms": int(round(max(0.0, now - float(kq.giay_nguon)) * 1000))}
    if kq.canh in CANH_TAM_DUNG:
        goi["ok"] = 0                                        # camera đang quay / đổi sáng / vừa dừng: cây đang tạm dừng
    elif kq.trang_thai == 2 and kq.hop_tot is not None:
        x, y, w, h = (float(v) for v in kq.hop_tot)
        W, H = float(kq.rong), float(kq.cao)
        goi.update(fire=1, x=round((x + w / 2 - W / 2) / (W / 2), 4), y=round((H / 2 - (y + h / 2)) / (H / 2), 4),
                   box=[round(x / W, 4), round(y / H, 4), round((x + w) / W, 4), round((y + h) / H, 4)])
    elif kq.trang_thai == 1:
        goi["ok"] = 0                                        # đang nghi: trung tính với lõi
        # V2.20: kèm tâm hộp LỬA đang nghi (không phải khói) để app so với cảm biến IR đúng hướng.
        hop = kq.hop_tot
        if hop is None:
            cac = [(float(getattr(h, "diem", h[1] if isinstance(h, (tuple, list)) else 0.0)),
                    getattr(h, "hop", h[0] if isinstance(h, (tuple, list)) else None)) for h in (getattr(kq, "hop_lua", None) or [])]
            cac = [c for c in cac if c[1] is not None]
            hop = max(cac, key=lambda c: c[0])[1] if cac else None
        if hop is not None:
            x, y, w, h = (float(v) for v in hop)
            W, H = float(kq.rong), float(kq.cao)
            goi["nghi"] = [round((x + w / 2 - W / 2) / (W / 2), 4), round((H / 2 - (y + h / 2)) / (H / 2), 4)]
    # Khói YOLO thấy (chỉ chế độ KẾT HỢP / YOLO): tối đa 3 khung điểm cao nhất, toạ độ chuẩn hoá [x0, y0, x1, y1, điểm].
    # Chỉ để BÁO HƯỚNG khói cho người vận hành (khói bốc cao hơn tường thấy được khi lửa bị che); không vào dòng C.
    W, H = float(kq.rong), float(kq.cao)
    khoi = sorted(getattr(kq, "hop_khoi", None) or [], key=lambda hd: -float(hd[1]))[:3]
    goi["khoi"] = [[round(float(h[0]) / W, 4), round(float(h[1]) / H, 4), round((float(h[0]) + float(h[2])) / W, 4),
                    round((float(h[1]) + float(h[3])) / H, 4), round(float(d), 3)] for h, d in khoi]
    return goi


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--thu-muc", required=True, help="thư mục thu-nhan-dien-lua (có app_xe/nhan_dien.py)")
    ap.add_argument("--url", required=True, help="luồng ảnh của app: http://127.0.0.1:<cổng>/api/cam?t=<mã>")
    ap.add_argument("--udp", default="127.0.0.1:5005", help="nơi app nhận kết quả")
    ap.add_argument("--che-do", choices=["KET-HOP", "YOLO", "MAU"], default=None, help="mặc định theo cau_hinh_app.json")
    ap.add_argument("--model", default="", help="tệp .pt thay cho 'model' trong cau_hinh_app.json (để thử model mới)")
    ap.add_argument("--thu-muc-log", default="", help="nhật ký CSV của bộ nhận diện (mặc định logs/nhan_dien của sim)")
    ap.add_argument("--theo-doi-stdin", action="store_true", help="thoát khi app đóng ống stdin (app tự bật)")
    a = ap.parse_args()

    thu_muc = Path(a.thu_muc).resolve()
    if not (thu_muc / "app_xe" / "nhan_dien.py").exists():
        sys.exit("Không thấy %s\\app_xe\\nhan_dien.py" % thu_muc)
    sys.path.insert(0, str(thu_muc))
    try:
        import requests  # noqa: F401  (test_lua.py import ở đầu tệp; cầu nối không dùng DocLuong)
    except ImportError:
        sys.modules["requests"] = types.ModuleType("requests")
    from app_xe.cau_hinh import MAC_DINH, _tron
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from bam_lua_tren_xe import BoNhanDienXe
    import copy
    cau_hinh = copy.deepcopy(MAC_DINH)
    tep = thu_muc / "cau_hinh_app.json"
    if tep.exists():                                  # đọc, KHÔNG ghi tệp mẫu vào thư mục của người dùng
        with open(tep, encoding="utf-8-sig") as f:
            _tron(cau_hinh, json.load(f))
    if a.che_do:
        cau_hinh["nhan_dien"]["che_do"] = a.che_do
    if a.model:
        if not Path(a.model).is_file():
            sys.exit("Không thấy model %s" % a.model)
        cau_hinh["nhan_dien"]["model"] = str(Path(a.model).resolve())
    thu_muc_log = Path(a.thu_muc_log) if a.thu_muc_log else Path(__file__).resolve().parent / "logs" / "nhan_dien"
    thu_muc_log.mkdir(parents=True, exist_ok=True)

    host, _, cong = a.udp.rpartition(":")
    dich = (host or "127.0.0.1", int(cong))
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def gui(d):
        try:
            s.sendto(json.dumps(d, ensure_ascii=False).encode("utf-8"), dich)
        except OSError:
            pass

    if a.theo_doi_stdin:
        def canh_stdin():
            try:
                sys.stdin.read()
            except Exception:
                pass
            os._exit(0)                                  # app đã thoát (ống stdin đóng)
        threading.Thread(target=canh_stdin, daemon=True).start()

    bo = BoNhanDienXe(cau_hinh, lambda: NguonTuApp(a.url), thu_muc, thu_muc_log=thu_muc_log)
    print("Cau noi nhan dien: %s, che do %s -> UDP %s:%d" % (thu_muc, bo.che_do, dich[0], dich[1]), flush=True)
    khung_cuoi, t_tt, du_phong = -1, 0.0, ""
    while True:
        time.sleep(0.01)
        # KET-HOP / YOLO không nạp được (Python này thiếu torch / ultralytics, thiếu model) mà người dùng không ép
        # chế độ: tạm dùng MÀU của chính bộ này (không phải HSV mô phỏng) và báo rõ, thay vì để xe không có camera
        if (not a.che_do and not du_phong and bo.che_do != "MAU" and bo.trang_thai_nap == "loi"
                and str(bo.thong_bao_nap).startswith("Không chạy được")):
            du_phong = "%s không nạp được (%s) → tạm dùng MÀU" % (bo.che_do, str(bo.thong_bao_nap)[:160])
            print(du_phong, flush=True)
            bo.doi_che_do("MAU")
        kq = bo.ket_qua()
        now = time.time()
        if now - t_tt >= 1.0:
            t_tt = now
            gui({"t": "trang_thai", "nap": bo.trang_thai_nap, "thong_bao": bo.thong_bao_nap, "che_do": bo.che_do,
                 "model": bo.ten_model or "", "fps": round(float(kq.fps), 1), "ms": round(float(kq.ms_xu_ly), 1),
                 "loi": kq.loi or "", "mat_anh": bool(kq.mat_ket_noi), "du_phong": du_phong})
        if kq.so_khung == khung_cuoi or kq.trung_khung:
            continue
        khung_cuoi = kq.so_khung
        goi = doi_sang_dong_c(kq, now)
        if goi is not None:
            gui(goi)


if __name__ == "__main__":
    main()
