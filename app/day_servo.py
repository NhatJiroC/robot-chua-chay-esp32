"""Dạy servo bằng tay cầm: lái đế ngang (pan) và servo dọc (tilt) tới giới hạn thật trên xe rồi bấm lưu.

Vì sao: servo SG90 không báo góc, và ống nước chặn một phía của đế ngang. Người đứng cạnh xe nhìn được
chỗ ống bắt đầu căng; công cụ này ghi lại đúng xung (µs) ở đó, để firmware không bao giờ vượt qua.

An toàn:
  • Chỉ servo chạy: mask 2, lõi ở MANUAL, firmware khóa bánh và bơm. Thấy bánh/bơm có xung là tắt ngay.
  • Mỗi lần chỉ một trục phát xung; servo nhích chậm (tối đa ~20°/s khi đẩy hết cần).
  • Cần firmware FIRE_CORE_HIL_V5.26+ (lệnh H JOGWIN). Thoát luôn trả vùng thử về ±60 µs và tắt tải.
  • Ghi hồ sơ có sao lưu; chỉ ghi trục đã lưu đủ ba mốc. Không bật servo đế cho AUTO (việc đó cần xác minh riêng).

Điều khiển (tay cầm Xbox hoặc bàn phím):
  X / N      chọn trục NGANG (đế)           Y / D      chọn trục DỌC (vòi)
  Cần trái   nhích liên tục                  D-pad / mũi tên   nhích 5 µs
  LB / 1     lưu giới hạn TRÁI (ngang) hoặc THẤP NHẤT (dọc)
  RB / 2     lưu giới hạn PHẢI (ngang) hoặc CAO NHẤT (dọc)
  A  / 0     lưu vị trí GIỮA: thẳng trước mặt (ngang) hoặc nằm ngang (dọc)
  START / S  lưu vào hồ sơ và thoát          B / Esc    thoát, không ghi gì
"""
import argparse
import json
import queue
import re
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot_profile import RobotProfile, ServoAxis, DEFAULT_PROFILE  # noqa: E402

US_MIN, US_MAX = 600, 2400          # firmware chấp nhận 500..2500; chừa biên
NOMINAL_US_PER_DEG = 11.111111      # SG90 danh định; chỉ dùng để hiển thị và giới hạn độ
MARGIN_US = 15                      # lùi vào trong so với điểm người dùng lưu
MAX_RATE_US_S = 220                 # đẩy hết cần ≈ 20°/s
STEP_US = 5
JOG_WINDOW_US = 900                 # H JOGWIN khi dạy; mặc định firmware 60
LIM_CAP = {"pan": 80.0, "tilt": 45.0}   # trần của H LIM trong firmware
LABEL = {"pan": {"lo": "trái", "hi": "phải", "mid": "thẳng trước mặt", "ten": "NGANG"},
         "tilt": {"lo": "thấp nhất", "hi": "cao nhất", "mid": "nằm ngang", "ten": "DỌC"}}


class TeachError(ValueError):
    pass


def clamp(v, lo=US_MIN, hi=US_MAX):
    return max(lo, min(hi, v))


class Teach:
    """Trạng thái dạy, không đụng phần cứng (để kiểm thử được)."""

    def __init__(self, start=None):
        start = start or {"pan": 1500, "tilt": 1500}
        self.us = {k: float(clamp(v)) for k, v in start.items()}
        self.axis = "pan"
        self.marks = {"pan": {}, "tilt": {}}
        self.touched = set()            # trục đã được chạm cần: chưa chạm thì chưa phát xung

    def select(self, axis):
        self.axis = axis

    def jog(self, rate, dt):
        if abs(rate) > 0:
            self.touched.add(self.axis)
            self.us[self.axis] = clamp(self.us[self.axis] + max(-1., min(1., rate)) * MAX_RATE_US_S * dt)

    def step(self, n):
        self.touched.add(self.axis)
        self.us[self.axis] = clamp(self.us[self.axis] + n * STEP_US)

    def mark(self, which):
        if self.axis not in self.touched:
            raise TeachError("Chưa lái trục %s: đẩy cần trước rồi mới lưu" % LABEL[self.axis]["ten"])
        self.marks[self.axis][which] = int(round(self.us[self.axis]))
        return self.marks[self.axis][which]

    def pulse(self):
        return int(round(self.us[self.axis]))


def axis_result(marks):
    """Ba mốc (µs) -> cấu hình trục. Thiếu mốc -> None; mốc vô lý -> TeachError."""
    if not all(k in marks for k in ("lo", "hi", "mid")):
        return None
    lo, hi, mid = marks["lo"], marks["hi"], marks["mid"]
    if (hi - mid) * (lo - mid) >= 0:
        raise TeachError("Hai giới hạn phải nằm ở hai phía của vị trí giữa (đang là %d / %d / %d µs)" % (lo, mid, hi))
    sign = 1 if hi > mid else -1
    min_us, max_us = min(lo, hi) + MARGIN_US, max(lo, hi) - MARGIN_US
    if not min_us < mid < max_us:
        raise TeachError("Vị trí giữa quá sát một giới hạn (cần cách hơn %d µs)" % MARGIN_US)
    return {"center_us": mid, "min_us": min_us, "max_us": max_us, "sign": sign,
            "deg_hi": round((abs(hi - mid) - MARGIN_US) / NOMINAL_US_PER_DEG, 1),
            "deg_lo": round((abs(lo - mid) - MARGIN_US) / NOMINAL_US_PER_DEG, 1),
            "marks_us": {"lo": lo, "hi": hi, "mid": mid}}


def apply_to_profile(profile_path, results, record_path, now=None):
    """Ghi kết quả vào robot_profile.json (+ hw_config.json nếu file đó ghi đè sign/lim). Có sao lưu."""
    path = Path(profile_path)
    data = json.loads(path.read_text(encoding="utf-8-sig"))
    stamp = str(time.time_ns())
    notes = []
    hw_path = path.with_name(data.get("hardware_config_file", "hw_config.json"))
    hw = json.loads(hw_path.read_text(encoding="utf-8-sig")) if hw_path.exists() else None
    for name, r in results.items():
        axis = data["servo"].setdefault("axes", {}).setdefault(name, {})
        old_sign = (hw or {}).get(name + "_sign", data["hardware_defaults"].get(name + "_sign", 1))
        axis.update(center_us=r["center_us"], min_us=r["min_us"], max_us=r["max_us"])
        axis["taught_limits"] = {"marks_us": r["marks_us"], "deg_lo": r["deg_lo"], "deg_hi": r["deg_hi"],
                                 "source": str(record_path), "at": now or time.strftime("%Y-%m-%dT%H:%M:%S%z")}
        lim = min(LIM_CAP[name], max(r["deg_lo"], r["deg_hi"]))
        data["hardware_defaults"][name + "_sign"] = r["sign"]
        data["hardware_defaults"][name + "_lim"] = lim
        if hw is not None:
            for key in (name + "_sign", name + "_lim"):
                if key in hw:
                    hw[key] = data["hardware_defaults"][key]
        if r["sign"] != old_sign:
            notes.append("Chiều %s đổi từ %+d thành %+d theo mốc vừa dạy." % (LABEL[name]["ten"], old_sign, r["sign"]))
        if name == "tilt" and data["servo"].pop("fixed_camera_mount", None) is not None:
            notes.append("Đã bỏ mốc camera–vòi cũ vì tâm servo dọc đổi: cần đo lại mốc.")
    check = RobotProfile(data)
    for name in ("pan", "tilt"):
        ServoAxis(check, dict(data["hardware_defaults"], **(hw or {})), name)   # cấu hình vô lý -> ném lỗi, chưa ghi gì
    backup = path.with_name(path.stem + ".before_day_servo_" + stamp + path.suffix)
    backup.write_bytes(path.read_bytes())
    tmp = path.with_suffix("." + stamp + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    out = {"profile": str(path), "backup": str(backup), "notes": notes}
    if hw is not None:
        hb = hw_path.with_name(hw_path.stem + ".before_day_servo_" + stamp + ".json")
        hb.write_bytes(hw_path.read_bytes())
        ht = hw_path.with_suffix("." + stamp + ".tmp")
        ht.write_text(json.dumps(hw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        ht.replace(hw_path)
        out["hw_backup"] = str(hb)
    return out


class Board:
    """Phiên USB chỉ-servo với ESP32 chính. link: hil_serial.SerialLink hoặc bản giả trong kiểm thử."""

    def __init__(self, link, pins, log=print):
        self.link, self.pins, self.log = link, pins, log
        self.replies, self.ph, self.t_ph, self.version = [], None, 0., None
        self._stop = threading.Event()
        self._hb = None

    def drain(self):
        while True:
            try:
                line = self.link.rx.get_nowait()
            except queue.Empty:
                return
            self.replies.append(line)
            m = re.match(r"V FIRE_CORE_HIL_V5\.(\d+)", line)
            if m:
                self.version = int(m.group(1))
            p = line.split()
            if p[:1] == ["P"] and len(p) >= 13:
                self.ph = dict(hw=int(p[2]), link=int(p[3]), A=int(p[4]), B=int(p[5]), pan_us=int(p[6]),
                               tilt_us=int(p[7]), pump=int(p[8]), mask=int(p[11]))
                self.t_ph = time.monotonic()
                if self.ph["A"] or self.ph["B"] or self.ph["pump"]:
                    self.link.send("H OFF")
                    raise RuntimeError("Bánh hoặc bơm có xung trong lúc dạy servo: đã tắt tải")

    def wait(self, test, timeout=3., what="ESP32 chưa xác nhận"):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self.drain()
            if test():
                return
            time.sleep(.01)
        raise RuntimeError(what)

    def _heartbeat(self):
        while not self._stop.is_set():
            try:
                self.link.send("S 4095 4095 4095 1 300 300 0 1 0 0")
            except Exception:
                return
            self._stop.wait(.02)

    def start(self):
        s = self.link.send
        s("H OFF"); s("A CLEAR"); s("A MANUAL"); s("V")
        self.wait(lambda: self.version is not None, 5, "Không đọc được phiên bản firmware qua USB")
        if self.version < 26:
            raise RuntimeError("Firmware V5.%d chưa có lệnh H JOGWIN: cần nạp V5.26 trở lên" % self.version)
        s("H MASK 2"); s("H PINS %d %d" % (self.pins["pan"], self.pins["tilt"])); s("H TRIM 0 0")
        s("H LIM %g %g" % (LIM_CAP["pan"], LIM_CAP["tilt"])); s("H JOGWIN %d" % JOG_WINDOW_US)
        s("H CAL P 1500 %.6f 0 %d %d" % (NOMINAL_US_PER_DEG, US_MIN, US_MAX))
        s("H CAL T 1500 %.6f 0 %d %d" % (NOMINAL_US_PER_DEG, US_MIN, US_MAX))
        self.wait(lambda: all(k in self.replies for k in ("K HMASK 1", "K HPINS 1", "K HJOGWIN 1")) and
                  self.replies.count("K HCAL 1") >= 2 and self.ph and self.ph["mask"] == 2 and self.ph["hw"] == 0,
                  3, "ESP32 không nhận cấu hình dạy servo (mask 2 / JOGWIN / CAL)")
        self._hb = threading.Thread(target=self._heartbeat, daemon=True)
        self._hb.start()
        s("H ON")
        self.wait(lambda: self.ph and self.ph["hw"] == 1 and self.ph["link"] == 1 and self.ph["mask"] == 2,
                  3, "ESP32 không bật tải chỉ-servo")

    def hold(self, axis, us):
        self.link.send("H SERVO %s %d 400" % ("P" if axis == "pan" else "T", us))

    def check_alive(self):
        self.drain()
        if time.monotonic() - self.t_ph > 1.0:
            raise RuntimeError("Mất bản tin trạng thái từ ESP32 hơn 1 giây")

    def stop(self):
        """Luôn gọi khi thoát: tắt tải, trả vùng thử về mặc định, xác nhận không còn xung."""
        ok = False
        try:
            self.link.send("H OFF"); self.link.send("A MANUAL")
            self.wait(lambda: self.ph and self.ph["hw"] == 0, 2)
            self.link.send("H JOGWIN 60")
            self.wait(lambda: "K HJOGWIN 1" in self.replies[-20:] and self.ph and not self.ph["pan_us"]
                      and not self.ph["tilt_us"], 2)
            ok = True
        except Exception as e:
            self.log("CẢNH BÁO: chưa xác nhận tắt hẳn (%s). Rút nguồn servo nếu còn giữ lực." % e)
        self._stop.set()
        if self._hb:
            self._hb.join(timeout=.5)
        return ok


class Inputs:
    """Tay cầm (pygame) và bàn phím (msvcrt). Trả (lệnh rời rạc, tốc độ cần)."""
    BTN = {0: "mid", 1: "quit", 2: "pan", 3: "tilt", 4: "lo", 5: "hi", 7: "save"}
    KEY = {b"n": "pan", b"d": "tilt", b"1": "lo", b"2": "hi", b"0": "mid", b"s": "save", b"\x1b": "quit"}

    def __init__(self):
        self.joy, self.prev, self.prev_hat = None, set(), (0, 0)
        try:
            import os
            os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
            import pygame
            pygame.init(); pygame.joystick.init()
            self.pg = pygame
            if pygame.joystick.get_count():
                self.joy = pygame.joystick.Joystick(0); self.joy.init()
        except Exception:
            self.pg = None
        try:
            import msvcrt
            self.kb = msvcrt
        except ImportError:
            self.kb = None

    @property
    def name(self):
        return self.joy.get_name() if self.joy else "không có tay cầm (dùng bàn phím)"

    def read(self, axis):
        cmds, rate = [], 0.
        if self.joy:
            self.pg.event.pump()
            down = {i for i in range(self.joy.get_numbuttons()) if self.joy.get_button(i)}
            cmds += [self.BTN[i] for i in sorted(down - self.prev) if i in self.BTN]
            self.prev = down
            v = self.joy.get_axis(0) if axis == "pan" else -self.joy.get_axis(1)   # đẩy lên = tăng
            rate = 0. if abs(v) < .25 else (abs(v) - .25) / .75 * (1 if v > 0 else -1)
            if self.joy.get_numhats():
                h = self.joy.get_hat(0)
                if h != self.prev_hat:
                    d = h[0] if axis == "pan" else h[1]
                    if d:
                        cmds.append(("step", d))
                self.prev_hat = h
        while self.kb and self.kb.kbhit():
            k = self.kb.getch()
            if k in (b"\xe0", b"\x00"):
                k2 = self.kb.getch()
                d = {b"K": -1, b"M": 1, b"P": -1, b"H": 1}.get(k2)
                if d and ((axis == "pan") == (k2 in (b"K", b"M"))):
                    cmds.append(("step", d))
            elif k.lower() in self.KEY:
                cmds.append(self.KEY[k.lower()])
        return cmds, rate


def run(board, teach, inputs, out=sys.stdout, now=time.monotonic):
    """Vòng dạy. Trả 'save' hoặc 'quit'."""
    last, last_send, msg = now(), 0., ""
    while True:
        t = now(); dt, last = t - last, t
        board.check_alive()
        cmds, rate = inputs.read(teach.axis)
        for c in cmds:
            if c in ("pan", "tilt"):
                teach.select(c); msg = "Đang dạy trục " + LABEL[c]["ten"]
            elif isinstance(c, tuple):
                teach.step(c[1])
            elif c in ("lo", "hi", "mid"):
                try:
                    us = teach.mark(c); msg = "Đã lưu %s = %d µs" % (LABEL[teach.axis][c], us)
                except TeachError as e:
                    msg = str(e)
            elif c in ("save", "quit"):
                return c
        teach.jog(rate, dt)
        if teach.axis in teach.touched and t - last_send >= .1:
            board.hold(teach.axis, teach.pulse()); last_send = t
        m = teach.marks[teach.axis]
        lab = LABEL[teach.axis]
        out.write("\r[%s] %4d µs (≈%+5.1f° so với 1500) | %s=%s %s=%s %s=%s | %s   " % (
            lab["ten"], teach.pulse(), (teach.pulse() - 1500) / NOMINAL_US_PER_DEG,
            lab["lo"], m.get("lo", "—"), lab["mid"], m.get("mid", "—"), lab["hi"], m.get("hi", "—"), msg[:60]))
        out.flush()
        time.sleep(.02)



def servo_type_blocker(profile):
    """Công cụ này coi xung = góc (servo 180°). Servo quay liên tục 360° thì xung = TỐC ĐỘ: giữ một xung lệch tâm là
    quay mãi, quấn đứt ống. Video 05/12: lệnh tay chỉ ±56 µs (≈ ±5° nếu là servo 180°) mà đế quay 50–60°, cụm trên lật
    tới gần 90° -> hai servo đang chạy như loại 360°. Chỉ cho chạy khi hồ sơ ghi đế là servo góc đã kiểm, hoặc
    người dùng khẳng định đã thay servo 180° (--servo-180)."""
    control = profile.servo.get("pan_control", {})
    if control.get("kind") == "position" and control.get("position_verified") is True:
        return None
    return ("Hồ sơ chưa xác nhận servo là loại quay theo góc (pan_control.kind = %s). Video 05/12 cho thấy servo đang "
            "chạy như loại quay liên tục 360°: với loại này công cụ sẽ làm đế quay mãi và quấn ống. Chỉ chạy lại với "
            "--servo-180 sau khi đã thay bằng servo 180° (SG90/MG90S loại 180°)." % control.get("kind", "?"))


def main():
    ap = argparse.ArgumentParser(description="Dạy giới hạn servo ngang/dọc bằng tay cầm qua USB")
    ap.add_argument("--port", default="auto", help="cổng USB của ESP32 chính (mặc định tự tìm CP210x/CH34x)")
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--servo-180", action="store_true",
                    help="đã thay cả hai servo bằng loại 180° quay theo góc (không phải loại 360°)")
    ap.add_argument("--log-dir", default=str(Path(__file__).resolve().parent / "logs" / "day_servo"))
    a = ap.parse_args()
    from hieu_chuan_servo import calibration_port
    from hil_serial import SerialLink
    profile = RobotProfile.load(a.profile)
    chan = None if a.servo_180 else servo_type_blocker(profile)
    if chan:
        print("DỪNG:", chan)
        return 2
    port = calibration_port(a.port)
    print(__doc__[__doc__.index("Điều khiển"):])
    print("Trước khi chạy: đóng app Wi-Fi, tắt nguồn bánh/bơm, xoay tay đế và vòi về gần giữa.")
    inputs = Inputs()
    print("Tay cầm:", inputs.name, "| cổng:", port)
    start = {k: int(profile.data["servo"].get("axes", {}).get(k, {}).get("center_us", 1500)) for k in ("pan", "tilt")}
    teach = Teach(start)
    link = SerialLink(port)
    board = Board(link, profile.servo_pins)
    result, err = "quit", None
    try:
        board.start()
        print("Sẵn sàng. X/N = ngang, Y/D = dọc; LB/1, RB/2, A/0 để lưu mốc; START/S lưu và thoát; B/Esc thoát.")
        result = run(board, teach, inputs)
    except KeyboardInterrupt:
        result = "quit"
    except Exception as e:
        err = str(e)
    finally:
        off = board.stop()
        link.close()
    print()
    folder = Path(a.log_dir); folder.mkdir(parents=True, exist_ok=True)
    record = folder / (time.strftime("%Y%m%d_%H%M%S") + "_day_servo.json")
    rec = {"port": port, "firmware_minor": board.version, "marks_us": teach.marks, "result": result,
           "error": err, "off_confirmed": off}
    record.write_text(json.dumps(rec, ensure_ascii=False, indent=2), encoding="utf-8")
    print("Nhật ký:", record)
    if err:
        print("DỪNG:", err)
        return 1
    if result != "save":
        print("Đã thoát, không ghi hồ sơ.")
        return 0
    results = {}
    for name in ("pan", "tilt"):
        try:
            r = axis_result(teach.marks[name])
        except TeachError as e:
            print("Trục %s không ghi: %s" % (LABEL[name]["ten"], e)); continue
        if r is None:
            print("Trục %s chưa đủ 3 mốc, bỏ qua." % LABEL[name]["ten"]); continue
        results[name] = r
        print("Trục %s: %s %.1f°, %s %.1f° (ước lượng theo SG90 danh định), giữa %d µs, chiều %+d" % (
            LABEL[name]["ten"], LABEL[name]["lo"], r["deg_lo"], LABEL[name]["hi"], r["deg_hi"], r["center_us"], r["sign"]))
    if not results:
        return 0
    info = apply_to_profile(a.profile, results, record)
    print("Đã ghi hồ sơ:", info["profile"], "| sao lưu:", info["backup"])
    for n in info["notes"]:
        print("Lưu ý:", n)
    print("Mở lại app để gửi giới hạn mới cho xe. Servo đế trong AUTO vẫn tắt cho tới khi được bật riêng.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
