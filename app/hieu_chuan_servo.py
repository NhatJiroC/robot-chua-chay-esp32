"""Bounded servo-only probes and import of real angle measurements.

No encoder: only the operator's measurements can mark an axis as calibrated.
Probe commands never enable motor or pump. Import does not open any COM port.
"""
import argparse
import json
import math
from pathlib import Path
import queue
import sys
import threading
import time

sys.path.insert(0, str(Path(__file__).resolve().parent))
from robot_profile import RobotProfile, ServoAxis, fit_servo_samples, fixed_camera_mount, DEFAULT_PROFILE


class ProbeCancelled(Exception):
    pass


def apply_measurements(profile_path, measurements_path=None, enable_pan_small=False, mount=None):
    profile = RobotProfile.load(profile_path)
    data = profile.data
    measured = json.loads(Path(measurements_path).read_text(encoding="utf-8-sig")) if measurements_path else {}
    ref = measured.get("fixed_camera_mount") if mount is None else mount
    axes = measured.get("axes", {})
    if (not axes and ref is None) or any(name not in ("pan", "tilt") for name in axes):
        raise ValueError("Need measured axes.pan, axes.tilt or fixed_camera_mount")
    fitted = {}
    for name, samples in axes.items():
        fit = fit_servo_samples(samples)
        axis = data["servo"].setdefault("axes", {}).setdefault(name, {})
        axis.update({k: v for k, v in fit.items() if k != "sign"})
        axis.setdefault("min_us", 1000); axis.setdefault("max_us", 2000)
        data["hardware_defaults"][name + "_sign"] = fit["sign"]
        data["hardware_defaults"][name + "_trim"] = 0
        if name == "pan":
            axis["fixed_deg"] = fit["home_deg"]
        else:
            data["servo"].pop("fixed_camera_mount", None)
            axis["position_hold_verified"] = measured.get("position_hold_verified", {}).get("tilt") is True
            axis["mechanical_free"] = measured.get("mechanical_free", {}).get("tilt") is True
            pulses = [s["pulse_us"] for s in fit["samples"]]
            axis.update(min_us=math.ceil(min(pulses)), max_us=math.floor(max(pulses)))
        # Measuring +/-5 does not certify the full mechanical travel or enable pan.
        axis["travel_verified"] = False
        axis["measurement_source"] = str(Path(measurements_path).resolve())
        axis["measured_at"] = time.strftime("%Y-%m-%dT%H:%M:%S%z")
        fitted[name] = fit
    if enable_pan_small:
        if "pan" not in fitted:
            raise ValueError("Need measured pan samples to enable small pan travel")
        if not (measured.get('position_hold_verified',{}).get('pan') is True and
                measured.get('mechanical_free',{}).get('pan') is True):
            raise ValueError('Need operator confirmation: pan holds its position while pulsed and mechanics are free')
        f = fitted["pan"]
        span = min(abs(s["pulse_us"] - f["center_us"]) for s in f["samples"] if s["pulse_us"] != f["center_us"])
        data["hardware_defaults"]["pan_lim"] = min(5.0, span / f["us_per_degree"])
        data["hardware_defaults"]["pan_enabled"] = 1
        data["servo"]["axes"]["pan"]["travel_verified"] = "only_measured_small_range"
        data['servo']['axes']['pan'].update(min_us=int(min(s['pulse_us'] for s in f['samples'])),
                                           max_us=int(max(s['pulse_us'] for s in f['samples'])))
        data['servo'].setdefault('pan_control',{}).update(
            kind='position',position_verified=True,output_locked=False,mechanical_inspection_required=False,
            reason='Measured pulse/angle samples and operator position-hold/mechanical-free confirmation',
            verification_source=str(Path(measurements_path).resolve()))
    if ref is not None:
        data["servo"]["fixed_camera_mount"] = ref
    check = RobotProfile(data)
    for name in ("pan", "tilt"):
        ServoAxis(check, data["hardware_defaults"], name)
    path = Path(profile_path)
    # Existing hardware overrides must not silently undo a freshly measured sign/trim.
    hw_path = path.with_name(data.get('hardware_config_file','hw_config.json'))
    hw = {}
    if hw_path.exists():
        hw = json.loads(hw_path.read_text(encoding="utf-8-sig"))
        for name in fitted:
            for suffix in ("_sign", "_trim"):
                hw[name + suffix] = data["hardware_defaults"][name + suffix]
        if enable_pan_small:
            hw.update(pan_enabled=1, pan_lim=data["hardware_defaults"]["pan_lim"])
    if ref is not None:
        command, detail = fixed_camera_mount(check, dict(data["hardware_defaults"], **hw))
        if command == "H MOUNT OFF":
            raise ValueError(detail)
    stamp = str(time.time_ns())
    backup = path.with_name(path.stem + ".before_measurement_" + stamp + path.suffix)
    backup.write_bytes(path.read_bytes())
    temp = path.with_suffix("." + stamp + ".tmp")
    temp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    temp.replace(path)
    if hw_path.exists() and fitted:
        hw_backup = hw_path.with_name(hw_path.stem + ".before_measurement_" + stamp + ".json")
        hw_backup.write_bytes(hw_path.read_bytes())
        hw_temp = hw_path.with_suffix("." + stamp + ".tmp")
        hw_temp.write_text(json.dumps(hw, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
        hw_temp.replace(hw_path)
    print(json.dumps({"profile_updated": str(path.resolve()), "backup": str(backup), "fitted": fitted,
                      "pan_small_range_enabled": enable_pan_small}, ensure_ascii=False, indent=2))


def wizard(profile, axes, port, log_dir, enable_pan_small=False, pan_free=False):
    print("Hieu chuan servo: motor/bom khoa. Quy uoc pan phai +, tilt len +. Nhan Ctrl+C de thoat.")
    print("Dung thuoc do goc, chon moc thang cho pan va mat ngang cho tilt. Khong do duoc thi dung; khong nhap so uoc chung.")
    measured = {"axes": {},'position_hold_verified':{},'mechanical_free':{}}
    if 'pan' in axes and not pan_free:
        raise ValueError('Xac nhan de thong thoang bang --pan-free truoc bai do; khong tu bo khoa co khi')
    port = calibration_port(port)
    for axis in axes:
        points = []
        for pulse in (1500, 1444, 1556):
            input("\n[%s] Enter de phat %d us trong 2 giay. Lan ve tam dau tien co the quay nhieu: " % (axis, pulse))
            probe(port, axis, pulse, 2, log_dir, profile, pan_free=pan_free)
            if input('Trong luc CON PHAT XUNG, servo da toi vi tri roi dung yen? (c/k): ').strip().lower() != 'c':
                raise ValueError('Chua xac nhan servo giu goc; khong ap dung mo hinh goc, khong mo khoa AUTO')
            while True:
                text = input("Goc DO THAT sau luot nay (do; trai/cui xuong ghi so am): ").strip()
                try:
                    angle = float(text.replace(",", "."))
                    if not -90 <= angle <= 90: raise ValueError()
                    break
                except ValueError:
                    print("Nhap goc -90..90. Neu gia da bi xech sau khi tat xung, can do lai luot nay.")
            points.append({"pulse_us": pulse, "angle_deg": angle})
        fit_servo_samples(points)  # reject stationary/continuous or inconsistent measurements
        measured["axes"][axis] = points
        measured['position_hold_verified'][axis]=True
        measured['mechanical_free'][axis] = input("Trong doan vua do, gia va day deu thong thoang? (c/k): ").strip().lower() == 'c'
    if "tilt" in axes and input("Da do goc voi tai tam anh, tai diem phia tren va cu ly? (c/k): ").strip().lower() == 'c':
        ref = {}
        for key, label in (("center_tilt_deg", "Goc voi tai tam anh (do)"),
                           ("upper_tilt_deg", "Goc voi tai diem phia tren (do)"),
                           ("distance_cm", "Cu ly tu sieu am toi bia (15-25 cm, nen do o 20 cm)")):
            ref[key] = float(input(label + ": ").strip().replace(",", "."))
        measured["fixed_camera_mount"] = ref
    path = Path(log_dir) / (time.strftime("%Y%m%d_%H%M%S") + "_measured_angles.json")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(measured, ensure_ascii=False, indent=2), encoding="utf-8")
    apply_measurements(profile, path, enable_pan_small)


def calibration_port(requested):
    from serial.tools import list_ports
    candidates = [p.device for p in list_ports.comports() if p.vid in (0x10C4, 0x1A86)]
    if requested.lower() == "auto":
        if len(candidates) == 1:
            return candidates[0]
        if not candidates:
            raise RuntimeError("Chưa thấy cổng USB CP210x/CH34x của ESP32 chính")
        raise RuntimeError("Có nhiều cổng USB phù hợp. Chọn cổng của ESP32 chính bằng --port trong số " + ", ".join(candidates))
    for name in candidates:
        if name.upper() == requested.upper():
            return name
    raise RuntimeError("Cổng %s chưa được nhận là CP210x/CH34x của ESP32 chính" % requested)


def probe(port, axis, pulse, seconds, log_dir, profile_path=DEFAULT_PROFILE, cancel_event=None, on_stage=None, pan_free=False):
    from hil_serial import SerialLink
    profile = RobotProfile.load(profile_path)
    pins = profile.servo_pins
    if axis == "pan" and profile.servo.get("pan_control", {}).get("mechanical_inspection_required") and not pan_free:
        raise RuntimeError("PAN DANG KHOA: da bao ket cung; tat nguon 5 V va kiem tra gia/day/co khi truoc khi thu lai")
    port = calibration_port(port)
    if not 1440 <= pulse <= 1560 or not .2 <= seconds <= 3:
        raise ValueError("First probes must be 1440..1560 us and 0.2..3 seconds")
    link = SerialLink(port)
    stop = threading.Event()
    reports, replies = [], []
    ph = None
    def drain():
        nonlocal ph
        while True:
            try: line = link.rx.get_nowait()
            except queue.Empty: break
            replies.append(line)
            parts = line.split()
            if parts[:1] == ["P"] and len(parts) >= 13:
                ph = dict(hw=int(parts[2]), link=int(parts[3]), A=int(parts[4]), B=int(parts[5]),
                          pan_us=int(parts[6]), tilt_us=int(parts[7]), pump=int(parts[8]), mask=int(parts[11]),
                          pan_gpio=int(parts[13]) if len(parts) > 13 else -1,
                          tilt_gpio=int(parts[14]) if len(parts) > 14 else -1)
                reports.append(dict(ph))
                if ph["A"] or ph["B"] or ph["pump"]:
                    link.send("H OFF")
                    raise RuntimeError("Unexpected motor/pump output; stopped")
                other = "tilt_us" if axis == "pan" else "pan_us"
                if ph["hw"] and (ph["mask"] != 2 or ph[other]):
                    link.send("H OFF")
                    raise RuntimeError("Wrong mask or other servo active; stopped")
    def check_cancel():
        if cancel_event is not None and cancel_event.is_set():
            raise ProbeCancelled("Nguoi dung dung bai thu")
    def stage(name):
        if on_stage:
            on_stage(name)
    def wait_for(test, timeout=2, cancellable=True):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if cancellable:
                check_cancel()
            drain()
            if test(): return
            time.sleep(.01)
        raise RuntimeError("ESP32 did not confirm safe configuration")
    def heartbeat():
        while not stop.is_set():
            try: link.send("S 4095 4095 4095 1 300 300 0 1 0 0")
            except Exception: stop.set(); return
            stop.wait(.02)
    worker = None
    result = {"port": port, "axis": axis, "requested_pulse_us": pulse, "seconds": seconds,
              "gpio": pins[axis], "measured_angle_deg": None, "probe_only": True}
    try:
        link.send("H OFF"); link.send("A CLEAR"); link.send("A MANUAL"); link.send("V")
        wait_for(lambda: any(s.startswith(("V FIRE_CORE_HIL_V5.1", "V FIRE_CORE_HIL_V5.2", "V FIRE_CORE_HIL_V5.3", "V FIRE_CORE_HIL_V5.4", "V FIRE_CORE_HIL_V5.5", "V FIRE_CORE_HIL_V5.6", "V FIRE_CORE_HIL_V5.7")) for s in replies), 5)
        link.send("H MASK 2")
        link.send("H PINS %d %d" % (pins["pan"], pins["tilt"]))
        link.send("H TRIM 0 0")
        link.send("H LIM 5 5")
        link.send("H CAL P 1500 11.111111 0 1000 2000")
        link.send("H CAL T 1500 11.111111 -10 1000 2000")
        wait_for(lambda: "K HMASK 1" in replies and "K HPINS 1" in replies and ph and ph["mask"] == 2 and ph["hw"] == 0 and
                 ph["pan_gpio"] == pins["pan"] and ph["tilt_gpio"] == pins["tilt"])
        worker = threading.Thread(target=heartbeat, daemon=True); worker.start()
        link.send("H ON")
        wait_for(lambda: ph and ph["hw"] == 1 and ph["mask"] == 2 and ph["link"] == 1)
        link.send("H SERVO %s %d %d" % ("P" if axis == "pan" else "T", pulse, round(seconds * 1000)))
        wait_for(lambda: "K HSERVO 1" in replies)
        stage("pulse")
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            check_cancel()
            drain(); time.sleep(.01)
        result["target_pulse_seen"] = any(r[axis + "_us"] == pulse for r in reports)
        if not result["target_pulse_seen"]:
            raise RuntimeError("Requested servo pulse was not reported")
        result["ok"] = True
    except BaseException as e:
        result["ok"] = False; result["error"] = str(e); result["cancelled"] = isinstance(e, ProbeCancelled)
        raise
    finally:
        try:
            stage("stopping")
            link.send("H OFF"); link.send("A MANUAL")
            wait_for(lambda: ph and ph["hw"] == 0 and not ph["pan_us"] and not ph["tilt_us"], cancellable=False)
            result["off_confirmed"] = True
        except Exception as e:
            result["off_confirmed"] = False; result["off_error"] = str(e)
        stop.set()
        if worker: worker.join(timeout=.5)
        result["checksum_errors"] = link.bad_rx
        result["serial_startup_fragment"] = link.startup_fragment
        result["reports"] = reports
        link.close()
        folder = Path(log_dir); folder.mkdir(parents=True, exist_ok=True)
        path = folder / (time.strftime("%Y%m%d_%H%M%S") + "_%s_%dus.json" % (axis, pulse))
        path.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding="utf-8")
        print("PROBE_LOG", path.resolve())
        stage("off" if result["off_confirmed"] else "off_unconfirmed")
    if not result["off_confirmed"]:
        raise RuntimeError("OFF was not confirmed; inspect PROBE_LOG")
    if result["checksum_errors"]:
        raise RuntimeError("OFF confirmed, but invalid serial lines were detected; inspect PROBE_LOG")
    print("SERVO_PROBE_OK; motor/pump OFF; selected axis OFF after probe. Real angle still needs measurement.")


def main():
    if hasattr(sys.stdout, "reconfigure"): sys.stdout.reconfigure(encoding="utf-8")
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--profile", default=str(DEFAULT_PROFILE))
    ap.add_argument("--apply", help="JSON containing three real pulse/angle pairs for each axis")
    ap.add_argument("--mount", type=float, nargs=3, metavar=("CENTER_DEG", "UPPER_DEG", "CM"),
                    help="offline: nozzle angles at image centre and above it, at the same measured distance (15-25 cm for V5.24)")
    ap.add_argument("--wizard", choices=("pan", "tilt", "all"), help="guided probes; asks for measured angles")
    ap.add_argument("--enable-pan-small", action="store_true", help="enable only measured pan travel up to +/-5 degrees after fitting")
    ap.add_argument('--pan-free',action='store_true',help='operator confirms pan mechanics/wires are free for the isolated probe')
    ap.add_argument("--axis", choices=("pan", "tilt"))
    ap.add_argument("--pulse", type=int, default=1500)
    ap.add_argument("--seconds", type=float, default=2)
    ap.add_argument("--port", default="auto", help="USB port of the main board; auto selects a single CP210x/CH34x")
    ap.add_argument("--log-dir", default=str(Path(__file__).with_name("logs") / "servo_calibration"))
    a = ap.parse_args()
    if a.apply or a.mount:
        if a.axis or a.wizard: ap.error("Use offline measurements separately from probes")
        ref = dict(zip(("center_tilt_deg", "upper_tilt_deg", "distance_cm"), a.mount)) if a.mount else None
        apply_measurements(a.profile, a.apply, a.enable_pan_small, ref)
    elif a.wizard:
        if a.axis: ap.error("Choose --wizard or --axis")
        wizard(a.profile, ("pan", "tilt") if a.wizard == "all" else (a.wizard,), a.port, a.log_dir, a.enable_pan_small, a.pan_free)
    elif a.axis:
        probe(a.port, a.axis, a.pulse, a.seconds, a.log_dir, a.profile, pan_free=a.pan_free)
    else:
        ap.print_help()


if __name__ == "__main__":
    main()
