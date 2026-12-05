"""Nominal component model and interpretation of ESP32 output telemetry.

P reports describe requested electrical outputs, not measured wheel speed,
servo position or water flow. Never label these estimates as encoder feedback.
"""
import copy
import hashlib
import json
import math
from pathlib import Path

DEFAULT_PROFILE = Path(__file__).with_name("robot_profile.json")

# Canonical JSON hashes of the unmodified portable releases for this vehicle.
# A user's measured or rewired profile must keep its own mapping.
LEGACY_STOCK_PROFILES = {
    "b4611ddb059d8703906d8e8ffb31042093077410ce9145a6e918b37501da14c1",  # initial laptop bundle
    "d452072d5c813492fee6e4f4a7bdabb31125135681d088e3dc4906f07bc8aa88",  # app V2.2
    "740fd645b0322fdb087f9808e0e2f4d28c5dd635a318fd38e76c818aa9b89b90",  # app V2.3
}

def pan_position_allowed(profile):
    """A commissioning record is required; observed motion is not angle feedback."""
    if profile.data.get('simulation_only'):
        return True
    control = profile.servo.get("pan_control", {})
    return (control.get("kind") == "position" and control.get("position_verified") is True
            and not control.get("output_locked", True))


def clamp(value, limit):
    return max(-limit, min(limit, value))


def fixed_camera_mount(profile, cfg, firmware=(5, 24)):
    """Return the firmware command and the reason shown in the app for this exact profile."""
    off = "H MOUNT OFF"
    tilt = profile.servo.get("axes", {}).get("tilt", {})
    if tilt.get("measured") is not True or tilt.get("position_hold_verified") is not True or tilt.get("mechanical_free") is not True:
        return off, "Cần đo ba cặp xung–góc và xác nhận servo trên giữ được từng góc, hành trình thông thoáng."
    ref = profile.servo.get("fixed_camera_mount")
    if not ref:
        return off, "Đã đo servo trên. Cần đo góc vòi tại tâm ảnh, một điểm phía trên và cự ly."
    try:
        fit = fit_servo_samples(tilt["samples"])
        axis = ServoAxis(profile, cfg, "tilt")
        center, upper, distance = (ref[k] for k in ("center_tilt_deg", "upper_tilt_deg", "distance_cm"))
        if not all(type(v) in (int, float) and math.isfinite(v) for v in (center, upper, distance)):
            raise ValueError()
        lo, hi = axis.bounds()
        pulses = [p["pulse_us"] for p in fit["samples"]]
        if (profile.data.get("simulation_only") or axis.sign != fit["sign"] or axis.trim != 0 or
                abs(axis.home - fit["home_deg"]) > .001 or abs(axis.center - fit["center_us"]) > .001 or
                abs(axis.factor - fit["us_per_degree"]) > .001 or
                axis.min_us < min(pulses) or axis.max_us > max(pulses) or
                not (lo <= center <= hi and lo <= upper <= hi and abs(upper - center) >= 2)):
            raise ValueError()
    except (KeyError, TypeError, ValueError, OverflowError):
        return off, "Kiểm tra lại góc đã đo, chiều servo, giới hạn xung và số đo cự ly."
    if firmware < (5, 24):
        if 15 <= distance < 25:
            return off, "Mốc %.1f cm cần firmware V5.24 trên ESP32 chính để bật bơm AUTO." % distance
        if not 25 <= distance <= 35:
            return off, "Firmware trên xe nhận mốc trong khoảng 25–35 cm."
    elif not 15 <= distance <= 25:
        return off, "Mốc %.1f cm nằm ngoài tầm phun 15–25 cm. Đo lại mốc camera–vòi ở 20 cm." % distance
    sign = 1 if upper > center else -1
    return "H MOUNT %.4f %d %.4f" % (center, sign, distance), "Tâm ảnh %.1f°, cự ly %.1f cm." % (center, distance)


class ServoAxis:
    """Same transform as servo_geometry.h: logical angle <-> electrical pulse."""
    def __init__(self, profile, cfg, name):
        s = profile.servo
        data = s.get("axes", {}).get(name, {})
        self.center = float(data.get("center_us", s["pulse_center_us"]))
        self.factor = float(data.get("us_per_degree", s["pulse_us_per_degree"]))
        self.home = float(data.get("home_deg", 0 if name == "pan" else s["tilt_home_deg"]))
        self.min_us, self.max_us = int(data.get("min_us", 1000)), int(data.get("max_us", 2000))
        self.fixed = float(data.get("fixed_deg", self.home))
        self.sign, self.trim, self.limit = cfg[name + "_sign"], cfg[name + "_trim"], cfg[name + "_lim"]
        self.measured = bool(data.get("measured", False))
        values = (self.center, self.factor, self.home, self.fixed, self.trim, self.limit)
        if (not all(math.isfinite(x) for x in values) or self.sign not in (-1, 1) or
                not 500 <= self.min_us < self.max_us <= 2500 or not self.min_us <= self.center <= self.max_us or
                not 2 <= self.factor <= 30 or not 0 <= self.limit <= 80 or abs(self.trim) > self.limit or
                abs(self.home) > 90 or abs(self.fixed) > 90):
            raise ValueError("Invalid servo calibration for " + name)

    def angle(self, pulse):
        return self.home + self.sign * ((pulse - self.center) / self.factor - self.trim)

    def bounds(self):
        qlo = max(-self.limit, (self.min_us - self.center) / self.factor)
        qhi = min(self.limit, (self.max_us - self.center) / self.factor)
        ends = [self.home + self.sign * (q - self.trim) for q in (qlo, qhi)]
        return min(ends), max(ends)

    def pulse(self, angle):
        q = clamp(self.sign * (angle - self.home) + self.trim, self.limit)
        return max(self.min_us, min(self.max_us, self.center + q * self.factor))

    def target(self, angle):
        return self.angle(self.pulse(angle))

    def config_line(self, name):
        return "H CAL %s %.4f %.6f %.4f %d %d" % (
            "P" if name == "pan" else "T", self.center, self.factor, self.home, self.min_us, self.max_us)


def fit_servo_samples(samples, center_us=1500):
    """Fit measured angles; never manufactures measurements from nominal specs."""
    try:
        points = [(float(p["pulse_us"]), float(p["angle_deg"])) for p in samples]
    except (KeyError, TypeError, ValueError) as e:
        raise ValueError("Enter actual pulse_us and angle_deg measurements; null is not a measurement") from e
    if len(points) < 3 or not all(math.isfinite(x) and math.isfinite(y) and 500 <= x <= 2500 and abs(y) <= 90 for x, y in points):
        raise ValueError("Need at least three finite measured pulse/angle pairs")
    if len({x for x, _ in points}) != len(points) or max(x for x, _ in points) - min(x for x, _ in points) < 80:
        raise ValueError("Measurement pulses must be distinct and span at least 80 us")
    if not min(x for x, _ in points) < center_us < max(x for x, _ in points):
        raise ValueError("Measure on both sides of the centre pulse")
    mx, my = sum(x for x, _ in points) / len(points), sum(y for _, y in points) / len(points)
    slope = sum((x - mx) * (y - my) for x, y in points) / sum((x - mx) ** 2 for x, _ in points)
    if abs(slope) < 1e-6 or not 2 <= abs(1 / slope) <= 30:
        raise ValueError("Servo did not move or measurements do not match a positional servo")
    home = my + slope * (center_us - mx)
    residual = max(abs(y - (my + slope * (x - mx))) for x, y in points)
    if residual > 2:
        raise ValueError("Measured angles are inconsistent (residual > 2 degrees); repeat measurement")
    return {"center_us": center_us, "us_per_degree": abs(1 / slope), "home_deg": home,
            "sign": 1 if slope > 0 else -1, "measured": True, "max_residual_deg": residual,
            "samples": [{"pulse_us": x, "angle_deg": y} for x, y in points]}


class RobotProfile:
    def __init__(self, data, path=None):
        self.data = copy.deepcopy(data)
        self.path = str(path) if path else None
        self.diameter_mm = float(data["wheel_diameter_mm"])
        self.voltage = float(data["motor"]["supply_voltage_v"])
        self.deadband = int(data["motor"]["pwm_deadband"])
        self.load_factor = float(data["motor"]["load_factor"])
        self.points = [(float(v), float(rpm)) for v, rpm in data["motor"]["no_load_rpm_points"]]
        self.servo = self.data["servo"]
        self.servo_pins = self.servo.get("gpio_map", {"pan": 13, "tilt": 14})
        if (self.servo_pins.get("pan"), self.servo_pins.get("tilt")) not in ((13, 14), (14, 13)):
            raise ValueError("Servo pins must be GPIO13/14 in either order")
        self.servo_rate = 60.0 / float(self.servo["seconds_per_60_degrees"])
        self.timeout = float(data["telemetry_timeout_ms"]) / 1000
        dynamics = data["dynamics"]
        values = [self.diameter_mm, self.voltage, self.load_factor, self.servo_rate, self.timeout]
        values += [float(dynamics[k]) for k in ("motor_response_seconds", "wheel_track_cm", "turn_efficiency")]
        values += [float(self.servo["pulse_us_per_degree"])]
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError("Profile dimensions, voltage, scales and timing must be positive and finite")
        if not 0 <= self.deadband < 255:
            raise ValueError("Invalid PWM deadband")
        if (len(self.points) < 2 or self.points[0] != (0, 0) or
                any(not math.isfinite(v) or not math.isfinite(r) or v < 0 or r < 0 for v, r in self.points) or
                any(b[0] <= a[0] or b[1] < a[1] for a, b in zip(self.points, self.points[1:]))):
            raise ValueError("RPM curve must start at zero and increase with voltage")

    @classmethod
    def load(cls, path=None):
        path = Path(path) if path else DEFAULT_PROFILE
        data = json.loads(path.read_text(encoding="utf-8-sig"))
        if "manual_tilt_invert" not in data["hardware_defaults"]:
            packed = json.dumps(data, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()
            if hashlib.sha256(packed).hexdigest() in LEGACY_STOCK_PROFILES:
                data["hardware_defaults"]["manual_tilt_invert"] = True
                if data["servo"]["gpio_map"]["pan"] == 14:
                    data["servo"]["gpio_map"] = {
                        "pan": 13, "tilt": 14, "pan_observed_by_user": True, "tilt_observed_by_user": True,
                        "wiring_swap_status": "current_robot_pan13_tilt14",
                        "source": "Thử riêng trên xe ngày 25/11/2026. GPIO13 quay đế ngang, GPIO14 điều khiển servo trên.",
                    }
        return cls(data, path.resolve())

    def rpm_at_voltage(self, voltage):
        if voltage <= 0:
            return 0.0
        lo, hi = self.points[-2:]
        for a, b in zip(self.points, self.points[1:]):
            if voltage <= b[0]:
                lo, hi = a, b
                break
        return lo[1] + (voltage - lo[0]) * (hi[1] - lo[1]) / (hi[0] - lo[0])

    def rpm_for_pwm(self, pwm, scale=1.0):
        if not math.isfinite(pwm) or not math.isfinite(scale) or scale < 0:
            raise ValueError("Invalid PWM or motor scale")
        magnitude = min(255.0, abs(pwm))
        if magnitude < self.deadband or magnitude == 0:
            return 0.0
        rpm = self.rpm_at_voltage(self.voltage * magnitude / 255.0) * self.load_factor * scale
        return -rpm if pwm < 0 else rpm

    def speed_for_pwm(self, pwm, scale=1.0):
        return self.rpm_for_pwm(pwm, scale) * math.pi * (self.diameter_mm / 10) / 60

    def metadata(self):
        return {"path": self.path, "name": self.data["name"], "wheel_diameter_mm": self.diameter_mm,
                "motor_supply_voltage_v": self.voltage, "full_pwm_rpm_estimate": self.rpm_for_pwm(255),
                "full_pwm_cm_s_estimate": self.speed_for_pwm(255), "speed_is_measured": False,
                "servo_position_is_measured": False, "notes": self.data["notes"],
                "parameters": copy.deepcopy(self.data)}


class OutputMirror:
    """Resolve the outputs used by the virtual plant without changing core O data."""
    def __init__(self, profile, hardware_config):
        self.profile, self.cfg = profile, hardware_config
        if (any(hardware_config[k] not in (-1, 1) for k in ("pan_sign", "tilt_sign")) or
                any(hardware_config[k] not in (0, 1, False, True) for k in ("swap", "invL", "invR")) or
                not 0 <= hardware_config["pwmmax"] <= 255):
            raise ValueError("Invalid hardware mapping, servo sign or PWM limit")
        self.pan = 0.0
        self.axes = {name: ServoAxis(profile, hardware_config, name) for name in ("pan", "tilt")}
        self.pan = self.axes["pan"].home if self.cfg["pan_enabled"] else self.axes["pan"].fixed
        self.tilt = self.axes["tilt"].home

    def _logical_target(self, command):
        pan, tilt = self.axes["pan"], self.axes["tilt"]
        return (pan.target(command["pan"]) if self.cfg["pan_enabled"] else pan.fixed,
                tilt.target(command["tilt"]))

    def resolve(self, command, physical=None, age_s=None, hardware=False, motors_only=False, dt=.02, motors_pan=False):
        p, c = self.profile, self.cfg
        left = right = 0
        pump = False
        pan, tilt = self.pan, self.tilt
        servo_source = "held_estimate"
        source = "core_limited"
        move_pan = move_tilt = False
        fresh = physical is not None and age_s is not None and 0 <= age_s <= p.timeout
        if not hardware:
            left, right = clamp(command["L"], c["pwmmax"]), clamp(command["R"], c["pwmmax"])
            pan, tilt = self._logical_target(command)
            move_pan = move_tilt = True
            pump = bool(command["pump"])
            servo_source = "virtual_command"
        elif not fresh:
            source = "telemetry_stale_stop"
        elif not physical["hw"] or not physical["link"]:
            source = "hardware_off_stop" if not physical["hw"] else "link_lost_stop"
        elif (motors_only and physical.get("mask") != 1) or (motors_pan and physical.get("mask") != 9):
            source = "mask_mismatch_stop"
        else:
            source = "esp32_applied_pwm"
            if physical.get("mask", 0) & 1 and physical.get("pwm_ok") == 1:
                a, b = physical["A"], physical["B"]
                left, right = (b, a) if c["swap"] else (a, b)
                left *= -1 if c["invL"] else 1
                right *= -1 if c["invR"] else 1
            if motors_only:
                pan, tilt = self._logical_target(command)
                move_pan = move_tilt = True
                pump = bool(command["pump"])
                servo_source = "virtual_only_motor_test"
            elif motors_pan:
                _, tilt = self._logical_target(command)
                move_tilt = True
                if physical["pan_us"]:
                    pan = self.axes["pan"].angle(physical["pan_us"])
                    move_pan = True
                pump = bool(command["pump"])
                servo_source = "pan_pwm_estimate_tilt_and_water_virtual"
            else:
                if physical.get("mask", 0) & 2:
                    if physical["pan_us"] and c["pan_enabled"]:
                        pan = self.axes["pan"].angle(physical["pan_us"])
                        move_pan = True
                    # No pulse cannot return a camera to its mounting angle.
                    # Preserve its last estimate, including a manual pan offset.
                    if physical["tilt_us"]:
                        tilt = self.axes["tilt"].angle(physical["tilt_us"])
                        move_tilt = True
                    servo_source = "servo_pwm_estimate"
                    if physical["pan_us"] and not c["pan_enabled"]:
                        servo_source = "manual_pan_angle_unknown_tilt_pwm_estimate"
                pump = bool(physical.get("mask", 0) & 4 and physical["pump"])
        step = p.servo_rate * max(0.0, dt)
        if move_pan:
            self.pan += clamp(pan - self.pan, step)
        if move_tilt:
            self.tilt += clamp(tilt - self.tilt, step)
        return {"L": left, "R": right, "pan": self.pan, "tilt": self.tilt, "pump": int(pump),
                "source": source, "servo_source": servo_source, "telemetry_fresh": fresh,
                "telemetry_age_ms": round(age_s * 1000, 1) if age_s is not None else None,
                "speed_is_measured": False}
