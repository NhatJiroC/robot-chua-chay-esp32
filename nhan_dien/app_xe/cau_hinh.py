"""Cấu hình app. Đọc từ cau_hinh_app.json cạnh chay_app.py; thiếu khóa nào thì lấy mặc định.

Lần chạy đầu tiên sẽ ghi file mẫu đầy đủ để bạn sửa tay.
"""
import copy
import json
from pathlib import Path

MAC_DINH = {
    "camera": {
        "stream": "http://192.168.4.1:81/stream",
        # Góc mở ngang của ống kính, độ. Chưa hiệu chuẩn (giống test_lua.py).
        "goc_mo_ngang": 65.0,
    },
    "nhan_dien": {
        # KET-HOP cần model; lỗi nạp được hiển thị, chỉ đổi MAU khi người dùng chọn.
        "che_do": "KET-HOP",
        "model": "huan_luyen/runs/lua_nho_v1/weights/best.pt",
        "model_du_phong": "best.pt",
        "nguong_yeu": 0.20,
        "nguong": 0.35,
        "nguong_manh": 0.65,
        "dien_tich": 25,
        "khung_xac_nhan": 4,
        "khung_giu": 3,
        "giay_xac_nhan": 2.0,
        "ty_le_cua_so": 0.6,
        "giay_nha": 3.0,
        "khung_toi_thieu": 6,
        "vung_chet": 3.0,
        "he_so_muot": 0.35,
        "lop_lua": ["fire", "flame", "flames", "lua"],
        "ghi_log": True,
        "keu_khi_xac_nhan": False,
    },
    "robot": {
        # ESP32 trung tâm. Để tu_dong_ip = true thì app tự học IP từ gói telemetry đầu tiên.
        "ip": "192.168.4.2",
        "cong_gui": 4210,
        "cong_nhan": 4211,
        "tu_dong_ip": True,
        "tan_so_dieu_khien": 30,
        "tan_so_camera": 10,
        "giay_mat_telemetry": 1.5,
    },
    "lai": {
        "vung_chet_can": 0.08,
        "he_so_so": [0.35, 0.65, 1.0],
        "so_mac_dinh": 2,
        "toc_do_servo_ngang": 90.0,
        "toc_do_servo_doc": 60.0,
        "gioi_han_servo_ngang": [-60.0, 60.0],
        "gioi_han_servo_doc": [-30.0, 30.0],
        "nguong_rt": 0.5,
        "chan_tien_cm": 18,
        "banh_coi_la_dung": 5,
        "ngan_sach_bom_s": 20.0,
    },
    "giao_dien": {
        "toan_man_hinh": False,
        "rong_cua_so": 0,
        "cao_cua_so": 0,
        "fps": 30,
    },
}


def _tron(goc, moi):
    for khoa, gia_tri in moi.items():
        if isinstance(gia_tri, dict) and isinstance(goc.get(khoa), dict):
            _tron(goc[khoa], gia_tri)
        else:
            goc[khoa] = gia_tri
    return goc


def doc_cau_hinh(duong_dan):
    duong_dan = Path(duong_dan)
    cau_hinh = copy.deepcopy(MAC_DINH)
    if duong_dan.exists():
        try:
            with duong_dan.open(encoding="utf-8") as f:
                _tron(cau_hinh, json.load(f))
        except (OSError, ValueError) as loi:
            print(f"[cau hinh] Khong doc duoc {duong_dan}: {loi} - dung mac dinh")
    else:
        try:
            with duong_dan.open("w", encoding="utf-8") as f:
                json.dump(MAC_DINH, f, ensure_ascii=False, indent=2)
            print(f"[cau hinh] Da tao file mau {duong_dan}")
        except OSError:
            pass
    return cau_hinh
