"""Launcher for the complete offline Windows package."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile

APP = Path(__file__).resolve().parent
ROOT = APP.parent
PAIR = APP / "wifi_xe.json"
sys.path.insert(0, str(APP))


def nhap_ghep_doi(source):
    path = Path(str(source).strip().strip('"'))
    if path.is_dir():
        path = path / "wifi_xe.json" if (path / "wifi_xe.json").is_file() else path / "app/wifi_xe.json"
    if not path.is_file():
        raise ValueError("Chưa tìm thấy app\\wifi_xe.json trong thư mục đã chọn.")
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    if not isinstance(data, dict) or not isinstance(data.get("khoa"), str) or not re.fullmatch(r"[A-Za-z0-9]{8,16}", data["khoa"]):
        raise ValueError("Tệp đã chọn chưa có khóa ghép đôi hợp lệ của xe.")
    # Only persist fields used to connect this same robot and camera.
    fields = {k: data[k] for k in ("khoa", "dia_chi", "ip", "camera_url")
              if k in data and isinstance(data[k], str) and data[k]}
    if path.resolve() != PAIR:
        with tempfile.TemporaryDirectory(dir=APP) as staging:
            tmp = Path(staging) / "wifi_xe.json"
            tmp.write_text(json.dumps(fields, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            os.replace(tmp, PAIR)
    print("Đã nhập khóa ghép đôi và địa chỉ từ app cũ.")


def ghep_doi():
    print("\n1. Nhập cấu hình từ app đang chạy được trên cùng xe")
    print("2. Ghép Wi-Fi mới qua USB của ESP32 chính")
    print("0. Quay lại")
    choice = input("Chọn: ").strip()
    if choice == "1":
        path = input("Dán đường dẫn thư mục Robot_WiFi cũ hoặc tệp wifi_xe.json (Enter để hủy): ").strip()
        if path:
            nhap_ghep_doi(path)
    elif choice == "2":
        from cong_usb import chon_cong
        print("Đóng app đang lái xe, tắt tải và cắm USB của ESP32 chính.")
        print("Bước này lưu mạng 2,4 GHz và khóa ghép đôi lên bo.")
        port = chon_cong()
        if port:
            subprocess.run([sys.executable, "-B", "-X", "utf8", str(APP / "cau_hinh_wifi_xe.py"), port], check=True)
    elif choice not in ("0", ""):
        raise ValueError("Chọn 0, 1 hoặc 2.")


def lenh_app(mode):
    cmd = [sys.executable, "-B", "-X", "utf8", str(APP / "app_dieu_khien.py")]
    if mode == "mo-phong":
        return cmd + ["--gia-lap", "--tai", "day-du", "--camera", "noi-bo"]
    pump = [] if mode == "xem" else ["--bom-co-nuoc"]
    return cmd + pump + ["--wifi", "--tai", "tat" if mode == "xem" else "day-du", "--camera", "ket-hop",
                  "--nhan-dien-thu-muc", str(ROOT / "nhan_dien"), "--nhan-dien-python", sys.executable,
                  "--nhan-dien-che-do", "KET-HOP"]


def main():
    ap = argparse.ArgumentParser(description="Robot chữa cháy — ESP32 V5.28, app V2.26")
    action = ap.add_mutually_exclusive_group()
    action.add_argument("--nhap", metavar="THU_MUC_HOAC_TEP", help="nhập cấu hình Wi-Fi của chính xe từ app cũ")
    action.add_argument("--che-do", choices=("xem", "lai", "mo-phong"))
    ap.add_argument("--khong-cua-so", action="store_true", help="chạy máy chủ app trong terminal")
    ap.add_argument("--cong-web", type=int, help="cổng giao diện")
    ap.add_argument("--cong-udp", type=int, help="cổng nội bộ của bộ nhận diện")
    a = ap.parse_args()
    if a.nhap:
        nhap_ghep_doi(a.nhap)
        return 0
    mode = a.che_do
    while not mode:
        print("\nROBOT CHỮA CHÁY  •  ESP32 V5.28  •  APP V2.26")
        print("1. Xem camera, nhận diện lửa và cảm biến")
        print("2. Điều khiển xe qua Wi-Fi")
        print("3. Thử app bằng mô phỏng trên laptop")
        print("4. Ghép Wi-Fi hoặc nhập cấu hình từ app cũ")
        print("0. Thoát")
        value = input("Chọn: ").strip()
        if value in ("0", ""):
            return 0
        mode = {"1": "xem", "2": "lai", "3": "mo-phong"}.get(value)
        if value == "4" or (mode in ("xem", "lai") and not PAIR.is_file()):
            if value != "4":
                print("Laptop này cần nhập cấu hình của xe hoặc ghép qua USB trước khi kết nối.")
            try:
                ghep_doi()
            except (OSError, ValueError, subprocess.CalledProcessError) as e:
                print(e)
            mode = None
        elif not mode:
            print("Chọn một mục từ 0 đến 4.")
    if mode != "mo-phong" and not PAIR.is_file():
        raise ValueError("Mở MO_ROBOT_WIFI.cmd và chọn mục 4 để ghép xe.")
    cmd = lenh_app(mode)
    if not a.khong_cua_so:
        cmd.append("--cua-so")
    for flag, port in (("--cong-web", a.cong_web), ("--cong-udp", a.cong_udp)):
        if port is not None:
            cmd.extend((flag, str(port)))
    env = dict(os.environ, YOLO_OFFLINE="true", YOLO_AUTOINSTALL="false", PYGAME_HIDE_SUPPORT_PROMPT="1",
               YOLO_CONFIG_DIR=str(ROOT / "data/Ultralytics"))
    return subprocess.run(cmd, cwd=ROOT, env=env).returncode


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (OSError, ValueError) as err:
        sys.exit(str(err))
    except (KeyboardInterrupt, EOFError):
        sys.exit(0)
