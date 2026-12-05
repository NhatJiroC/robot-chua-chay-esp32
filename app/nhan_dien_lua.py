#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Nhận diện lửa trên ảnh — MỘT thuật toán dùng chung cho:
  * app_dieu_khien.py: ảnh THẬT của ESP32-CAM (app là người xem duy nhất, chạy ngay trên khung vừa nhận);
  * virtual_env.py (BuiltinDetector): ảnh mô phỏng 640×480;
  * learning/sim_env.py (candidates) và learning/vision_model.py: ảnh huấn luyện 160×120.

Tham số: nhan_dien_lua.json cạnh tệp này (thiếu khoá nào thì dùng MAC_DINH). Đổi ngưỡng ở MỘT chỗ đó.

Đầu ra theo hợp đồng dòng C của lõi (fire_core.h CameraPacket):
  ok   1 = ảnh dùng được (đủ sáng, đủ nét). 0 = trung tính: lõi không tính phiếu, không phủ quyết.
  fire 1 = thấy lửa. ok=1, fire=0 là ảnh tốt mà không thấy lửa (chỉ trường hợp này được phủ quyết).
  x, y vị trí lửa trong ảnh −1…1: x dương = PHẢI, y dương = LÊN.
  box  [x0, y0, x1, y1] theo tỉ lệ 0…1 của ảnh (để vẽ khung), conf 0…1, area = phần diện tích ảnh.
"""
import json
import os

import cv2
import numpy as np

from image_target_lock import ImageTargetLock

GOC = os.path.dirname(os.path.abspath(__file__))
TEP_THAM_SO = os.path.join(GOC, "nhan_dien_lua.json")

MAC_DINH = {
    # mặt nạ màu lửa: đỏ–cam–vàng đủ sáng, đủ đậm. Ngưỡng sáng THÍCH ỨNG theo phơi sáng của khung:
    # V ≥ max(v_san, min(v_min, v_ti_le × trung vị V của khung)) — lửa sáng gấp nhiều lần NỀN dù camera phơi sáng
    # thế nào; ảnh sáng dùng v_min chặt (tâm đích đúng, ít bắt quầng), ảnh tối tự hạ theo, không dưới v_san.
    # (Bám theo nền chứ không theo điểm sáng nhất: khung không có lửa thì ngưỡng không tụt theo vật cam mờ.)
    "v_min": 155, "v_ti_le": 0.0, "v_san": 110, "s_min": 65, "h_duoi": 36, "h_tren": 170,
    # lõi trắng-nóng (V rất cao, S thấp) CHỈ được tính khi dính vào vùng màu lửa: nối lưỡi lửa với lõi để một ngọn
    # không vỡ thành nhiều đích, nhưng đèn / cửa sổ trắng đứng riêng không bị coi là lửa
    "v_trang": 240, "trang_can_ke_px": 3,
    "dong_kin_px": 3,                       # đóng hình thái học 3×3: nối các mảnh của cùng ngọn lửa
    # bỏ đốm nhỏ: diện tích ≥ max(px tối thiểu, tỉ lệ × diện tích ảnh)  (= 3 px ở 160×120, 12 px ở 640×480)
    "vung_min_px": 3, "vung_min_ti_le": 4e-5,
    "conf_day_ti_le": 9.8e-4,               # diện tích (tỉ lệ ảnh) cho conf = 1 (= 300 px ở 640×480)
    # ảnh dùng được: độ nét Laplacian trên ảnh xám 160×120 làm mờ 3×3 (nước che ống kính → mờ), đủ sáng
    "net_min": 11.0, "sang_tb_min": 12.0,
    # giữ đích ổn định giữa các khung (ImageTargetLock)
    "khoa_nhay_max": 0.45, "khoa_nha_sau": 3,
}


def tai_tham_so(tep=TEP_THAM_SO):
    """MAC_DINH + các khoá trong tệp json. Không có tệp thì dùng mặc định; tệp hỏng thì BÁO LỖI (không lặng lẽ
    chạy bằng số khác với số người đã chỉnh)."""
    ts = dict(MAC_DINH)
    try:
        with open(tep, encoding="utf-8-sig") as f:
            doc = json.load(f)
    except FileNotFoundError:
        return ts
    except ValueError as e:
        raise ValueError("%s hỏng: %s" % (tep, e))
    ts.update({k: v for k, v in doc.items() if k in MAC_DINH})
    return ts


def nguong_sang(v, ts):
    """Ngưỡng V của khung: v_min cố định khi v_ti_le = 0; còn lại max(v_san, min(v_min, v_ti_le × trung vị V))."""
    if not ts["v_ti_le"]:
        return ts["v_min"]
    hist = cv2.calcHist([v], [0], None, [256], [0, 256]).ravel()
    trung_vi = int(np.searchsorted(np.cumsum(hist), 0.5 * hist.sum()))
    return max(ts["v_san"], min(ts["v_min"], ts["v_ti_le"] * trung_vi))


def mat_na(bgr, ts=None):
    """Mặt nạ 0/1 các điểm ảnh 'màu lửa' (đã nối lõi trắng và đóng kín)."""
    ts = ts or tai_tham_so()
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    h, s, v = hsv[:, :, 0], hsv[:, :, 1], hsv[:, :, 2]
    v_nguong = nguong_sang(v, ts)
    mau = ((v >= v_nguong) & (s >= ts["s_min"]) & ((h <= ts["h_duoi"]) | (h >= ts["h_tren"]))).astype(np.uint8)
    trang = (v >= ts["v_trang"]).astype(np.uint8)
    k = int(ts["trang_can_ke_px"])
    if k > 0:
        gan_mau = cv2.dilate(mau, np.ones((2 * k + 1, 2 * k + 1), np.uint8))
        m = mau | (trang & gan_mau)
    else:
        m = mau
    d = int(ts["dong_kin_px"])
    if d > 1:
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((d, d), np.uint8))
    return m


def ung_vien(bgr, ts=None):
    """Các vùng lửa: [{x, y, area (px), area_ti_le, box (0…1), box_px (x0,y0,x1,y1)}], x phải +, y lên +."""
    ts = ts or tai_tham_so()
    m = mat_na(bgr, ts)
    h, w = bgr.shape[:2]
    vung_min = max(int(ts["vung_min_px"]), ts["vung_min_ti_le"] * w * h)
    n, _, stats, cent = cv2.connectedComponentsWithStats(m)
    ra = []
    for i in range(1, n):
        bx, by, bw, bh, area = (int(v) for v in stats[i])
        if area < vung_min:
            continue
        ra.append(dict(x=(cent[i][0] - w / 2) / (w / 2), y=(h / 2 - cent[i][1]) / (h / 2), area=area,
                       area_ti_le=area / float(w * h), box=[bx / w, by / h, (bx + bw) / w, (by + bh) / h],
                       box_px=(bx, by, bx + bw, by + bh)))
    return ra


def anh_dung_duoc(bgr, ts=None):
    """(ok, lý do). Không đen và đủ nét."""
    ts = ts or tai_tham_so()
    xam = cv2.resize(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY), (160, 120), interpolation=cv2.INTER_AREA)
    if float(xam.mean()) < ts["sang_tb_min"]:
        return False, "toi"
    net = cv2.Laplacian(cv2.GaussianBlur(xam, (3, 3), 0), cv2.CV_64F).var()
    if net <= ts["net_min"]:
        return False, "mo"
    return True, ""


class BoNhanDien:
    """Nhận diện từng khung, giữ đích ổn định qua các khung. Mỗi nguồn ảnh (camera, cảnh mô phỏng) một bộ."""

    def __init__(self, ts=None):
        self.ts = ts or tai_tham_so()
        self.khoa_dich = ImageTargetLock(self.ts["khoa_nhay_max"], int(self.ts["khoa_nha_sau"]))

    def reset(self):
        self.khoa_dich.reset()

    def nhan_dien(self, bgr):
        ok, ly_do = anh_dung_duoc(bgr, self.ts)
        cs = ung_vien(bgr, self.ts) if ok else []
        chon = self.khoa_dich.select(cs, usable=ok)
        kq = {"ok": int(ok), "fire": 0, "x": 0.0, "y": 0.0, "box": None, "conf": 0.0, "area": 0.0, "ly_do": ly_do}
        if chon:
            kq.update(fire=1, x=float(chon["x"]), y=float(chon["y"]), box=chon["box"], area=chon["area_ti_le"],
                      conf=round(min(1.0, chon["area_ti_le"] / self.ts["conf_day_ti_le"]), 2))
        return kq

    def nhan_dien_jpeg(self, jpg):
        """Giải mã JPEG (khung ESP32-CAM) rồi nhận diện; JPEG hỏng → ok=0."""
        img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return {"ok": 0, "fire": 0, "x": 0.0, "y": 0.0, "box": None, "conf": 0.0, "area": 0.0, "ly_do": "jpeg"}
        return self.nhan_dien(img)
