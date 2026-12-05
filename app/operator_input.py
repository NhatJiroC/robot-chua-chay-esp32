"""Read operator input only; this module never opens COM or drives hardware."""
import ctypes
from dataclasses import dataclass, field
import json
import math
import os
from pathlib import Path
import time


@dataclass
class PadState:
    connected: bool = False
    token: str = ""
    name: str = ""
    axes: tuple = (0., 0., 0.)  # turn, forward (positive ahead), pan
    buttons: frozenset = field(default_factory=frozenset)  # hold, enable, stop
    at: float = 0.
    raw_buttons: tuple = ()
    tilt: float = 0.  # right-stick vertical, positive up; kept separate for compatibility


@dataclass
class DriveResult:
    left: int = 0
    right: int = 0
    pan_rate: int = 0
    event: str = ""
    status: str = "Chua nhan tay cam"
    gear: str = ""
    tilt_rate: int = 0


def deadzone(value, threshold=.2):
    if not math.isfinite(value):
        raise ValueError("Non-finite stick value")
    value = max(-1., min(1., value))
    if abs(value) <= threshold:
        return 0.
    return math.copysign((abs(value) - threshold) / (1 - threshold), value)


PAN_TAP_SECONDS = .2


class MomentaryPanGate:
    """One short pulse train per push; release cancels, holding never repeats.

    Pulse offset follows stick magnitude, not a target angle. The servo's actual
    neutral, speed and type are still unmeasured; this is only a manual probe.
    """
    def __init__(self):
        self.latched = False

    @staticmethod
    def pulse_for_rate(pan_rate):
        strength = min(1., abs(pan_rate) / 80.)
        offset = round(12 + 18 * strength * strength)
        return 1500 + (offset if pan_rate > 0 else -offset) if pan_rate else 0

    def step(self, pan_rate, busy=False, source="", pulse=None):
        target = self.pulse_for_rate(pan_rate)
        if not target:
            self.latched = False
            return None, bool(busy and source == "gamepad")
        if busy:
            # Small stick fluctuations must not cancel a pulse in the same
            # direction; reversing does cancel and still requires centre first.
            reverse = pulse is not None and (pulse - 1500) * pan_rate <= 0
            return None, bool(source == "gamepad" and reverse)
        if self.latched:
            return None, False
        self.latched = True
        return target, False


GEARS = (("CHAM", .45), ("VUA", .70), ("NHANH", 1.))


class PumpPulseControl:
    """Hold to pump. A wet control can use duration=None for a continuous hold."""
    def __init__(self, duration=.3, cooldown=1., *, wet=False):
        continuous = duration is None and wet and cooldown == 0
        if not continuous and (duration is None or not 0 < duration <= (20. if wet else .3)
                               or (cooldown < duration and not (wet and cooldown == 0))):
            raise ValueError("Invalid pump pulse duration/cooldown")
        self.duration, self.cooldown = duration, cooldown
        self.pressed = self.active = False
        self.deadline = self.next_start = 0.

    def cancel(self):
        self.active = False  # holding the button must not restart after a stop

    def update(self, pressed, now, enabled, stationary=True):
        edge = bool(pressed and not self.pressed)
        self.pressed = bool(pressed)
        if not enabled or not stationary or not pressed:
            self.active = False
            return False
        if edge and now >= self.next_start:
            self.active = True
            self.deadline = None if self.duration is None else now + self.duration
            self.next_start = now + self.cooldown
        if self.deadline is not None and now >= self.deadline:
            self.active = False
        return self.active


class PanHoldControl:
    """Hold to send PWM, release to detach; each MCU lease expires after 200 ms.

    Refresh the short firmware lease while input is held. A stalled PC cannot
    leave an indefinite pulse running, and steady input does not stop every 200 ms.

    Tuy chon (mac dinh giu nguyen hanh vi cu):
      neutral, min_us, max_us  xung = neutral +/- (min_us + (max_us-min_us) * muc_can^2)
      reverse_lockout          True: doi chieu dot ngot thi ngat va bat ve tam (cu)
                               False: doi chieu thi gui ngay xung chieu moi (day-quay, tha-dung)
    """
    def __init__(self, neutral=1500, min_us=12, max_us=30, reverse_lockout=True, command='PTAP'):
        if not (0 < min_us <= max_us) or not (1000 <= neutral - max_us and neutral + max_us <= 2000):
            raise ValueError("Invalid pan pulse range")
        if command not in ('PTAP', 'TTAP'):
            raise ValueError('Invalid servo hold command')
        self.command = command
        self.neutral, self.min_us, self.max_us = int(neutral), min_us, max_us
        self.reverse_lockout = reverse_lockout
        self.invert = False        # True: đảo chiều cần so với xung (servo lắp ngược)
        self.ready = False
        self.pulse = None
        self.next_refresh = 0.

    def pulse_for_rate(self, rate):
        if not rate:
            return 0
        if getattr(self, "invert", False):
            rate = -rate
        strength = min(1., abs(rate) / 80.)
        offset = round(self.min_us + (self.max_us - self.min_us) * strength * strength)
        return self.neutral + (offset if rate > 0 else -offset)

    def update(self, rate, now, enabled):
        if not enabled or not rate:
            commands = ["H %s 0 0" % self.command] if self.pulse is not None else []
            self.pulse = None
            self.ready = bool(enabled and not rate)
            return commands
        if not self.ready:
            return []
        target = self.pulse_for_rate(rate)
        if self.reverse_lockout and self.pulse is not None and (self.pulse - self.neutral) * (target - self.neutral) < 0:
            self.pulse = None
            self.ready = False
            return ["H %s 0 0" % self.command]
        if self.pulse != target or now >= self.next_refresh:
            self.pulse = target
            self.next_refresh = now + .05
            return ["H %s %d %d" % (self.command, target, round(PAN_TAP_SECONDS * 1000))]
        return []


class PadDrive:
    """Neutral + deliberate A arming; hold LB to move; disconnect/focus loss stops.

    Tuy chon lai muot (mac dinh TAT de giu dung hanh vi cu va cac bai kiem tra):
      expo        0..1: can nhe -> chinh xac hon (out = (1-e)x + e x^3)
      accel       PWM/giay khi TANG toc; giam toc/dung/doi chieu luon tuc thi
      turn_gain   he so xoay tai cho; khi dang chay nhanh xoay diu lai (vong cung)
      gears       True: Y tang cap, X giam cap (CHAM/VUA/NHANH = % khoang min..max PWM)
      radial      vung chet tron cho can trai (khong bi "bat" truc khi day cheo)
    """
    def __init__(self, max_pwm=160, zone=.2, timeout=.2, min_pwm=75,
                 expo=0., accel=0., turn_gain=1., gears=False, gear=1, radial=False, pan_needs_hold=True):
        if not 0 < max_pwm <= 255 or not 0 <= zone < 1 or not 0 <= min_pwm <= 255:
            raise ValueError("Invalid gamepad speed/deadzone")
        if not 0 <= expo <= 1 or accel < 0 or not 0 < turn_gain <= 1 or not 0 <= gear < len(GEARS):
            raise ValueError("Invalid gamepad shaping")
        self.expo, self.accel, self.turn_gain, self.radial = expo, accel, turn_gain, radial
        # False: can phai dieu khien de ngay khi da bam A, KHONG can giu LB (tha can = dung).
        self.pan_needs_hold = pan_needs_hold
        self.gears, self.gear = gears, gear
        self.cur = [0., 0.]; self.last_t = None
        self.max_pwm, self.zone, self.timeout = max_pwm, zone, timeout
        # PWM nho nhat khi can da ra khoi vung chet: motor TT khong quay duoi nguong
        # khoi dong (~70). Anh xa |can| (0..1] -> [min_pwm, max_pwm]; 0 van la 0.
        self.min_pwm = min(min_pwm, max_pwm)
        self.token = ""
        self.ready = self.armed = False
        self.previous = frozenset()

    def update(self, state, now, focused=True):
        out = DriveResult()
        prev_cur, self.cur = self.cur, [0., 0.]   # moi lan thoat som deu ve 0; chi nhanh lai moi giu lai
        cur_kept = prev_cur
        valid = (state.connected and state.token and 0 <= now - state.at <= self.timeout and
                 len(state.axes) == 3 and all(math.isfinite(v) for v in state.axes) and math.isfinite(state.tilt))
        if not valid:
            out.event = "stop" if self.token else ""
            self.token = ""; self.ready = self.armed = False; self.previous = frozenset()
            return out
        changed = state.token != self.token
        if changed:
            out.event = "stop" if self.token else ""
            self.token = state.token; self.ready = self.armed = False
            self.previous = state.buttons  # held buttons at connect are not presses
        edges = state.buttons - self.previous
        self.previous = state.buttons
        if "stop" in state.buttons:
            out.event = "stop" if "stop" in edges or changed else out.event
            self.ready = self.armed = False
            out.status = "DUNG KHAN: tha can/LB, bam A de lai tay"
            return out
        if not focused:
            out.event = "stop" if self.armed else out.event
            self.ready = self.armed = False
            out.status = "Bam vao cua so robot; tha can/LB ve tam"
            return out
        turn, forward, pan = (deadzone(v, self.zone) for v in state.axes)
        tilt = deadzone(state.tilt, self.zone)
        if getattr(self, "right_axis_lock", False) and pan and tilt:
            # cần phải: chỉ trục lệch nhiều hơn có tác dụng (gạt dọc không kéo theo đế)
            if abs(pan) >= abs(tilt): tilt = 0.
            else: pan = 0.
        neutral = not (turn or forward or pan or tilt or "hold" in state.buttons or "pump" in state.buttons)
        if neutral:
            self.ready = True
        if not self.ready:
            out.status = "Tha can va LB ve tam truoc khi bat lai tay"
            return out
        if "enable" in edges and neutral:
            self.armed = True; out.event = "enable"
        if not self.armed:
            out.status = "Bam A/nut 1 de bat che do lai tay"
            return out
        self.cur = cur_kept
        if self.gears:
            if "gear_up" in edges: self.gear = min(len(GEARS) - 1, self.gear + 1)
            if "gear_down" in edges: self.gear = max(0, self.gear - 1)
            out.gear = GEARS[self.gear][0]
        out.status = "LB/LT + can trai: banh; can phai: 2 servo; RB: bom 0.3s; B: dung"
        if self.gears:
            out.status += "; Y/X doi cap " + out.gear
        if "hold" not in state.buttons:
            if turn or forward or (pan and self.pan_needs_hold):
                out.status = ">>> CHUA GIU LB/LT: xe se khong chay <<<"
            if not self.pan_needs_hold:
                out.pan_rate = round(80 * pan)
                out.tilt_rate = round(80 * tilt)
            self.cur = [0., 0.]
            return out
        if self.radial:
            turn, forward = self._radial(state.axes[0], state.axes[1])
        if self.expo:
            turn, forward = self._shape(turn), self._shape(forward)
        if self.turn_gain < 1:
            # xoay tai cho diu hon; dang chay nhanh thi re vong cung, khong quay gat
            turn *= self.turn_gain * (1 - .35 * abs(forward))
        left, right = forward + turn, forward - turn
        divisor = max(1., abs(left), abs(right))
        top = self.min_pwm + (self.max_pwm - self.min_pwm) * (GEARS[self.gear][1] if self.gears else 1.)
        out.left = self._pwm(left / divisor, top)
        out.right = self._pwm(right / divisor, top)
        if self.accel:
            out.left, out.right = self._ramp(out.left, out.right, now)
        out.pan_rate = round(80 * pan)
        out.tilt_rate = round(80 * tilt)
        return out

    def _shape(self, v):
        return (1 - self.expo) * v + self.expo * v * v * v

    def _radial(self, x, y):
        x, y = max(-1., min(1., x)), max(-1., min(1., y))
        m = math.hypot(x, y)
        if m <= self.zone:
            return 0., 0.
        k = min(1., (m - self.zone) / (1 - self.zone)) / m
        return x * k, y * k

    def _ramp(self, left, right, now):
        """Chi gioi han khi TANG toc cung chieu. Giam/dung/doi chieu: tuc thi (an toan)."""
        dt = 0. if self.last_t is None else max(0., min(.1, now - self.last_t))
        self.last_t = now
        res = []
        for i, t in enumerate((left, right)):
            c = self.cur[i]
            if c * t < 0:
                c = 0.                    # doi chieu: ve 0 ngay, roi tang lai tu nguong motor
            if t == 0 or abs(t) <= abs(c):
                c = float(t)
            elif c == 0:
                c = math.copysign(min(abs(t), self.min_pwm), t)   # khoi hanh dung tu nguong motor
            else:
                c = math.copysign(min(abs(t), abs(c) + self.accel * dt), t)
            self.cur[i] = c
            res.append(int(round(c)))
        return res[0], res[1]


    def _pwm(self, v, top=None):
        if abs(v) < 1e-6:
            return 0
        top = self.max_pwm if top is None else top
        return int(math.copysign(round(self.min_pwm + (top - self.min_pwm) * min(1., abs(v))), v))


class KeyboardInput:
    """Physical Windows key state, gated to this app; works independently of IME."""
    motion = "wasdjlikp"
    hotkeys = "qtm chfrgzv".replace(" ", "") + " "
    def __init__(self):
        self.available = os.name == "nt"
        self.focused = False
        self.held = set(); self.edges = set(); self.previous = set()
        self.motion_ready = False
        if self.available:
            from ctypes import wintypes
            self.user32 = ctypes.WinDLL("user32", use_last_error=True)
            self.user32.GetForegroundWindow.restype = wintypes.HWND
            self.user32.GetWindowThreadProcessId.argtypes = (wintypes.HWND, ctypes.POINTER(wintypes.DWORD))
            self.user32.GetAsyncKeyState.argtypes = (ctypes.c_int,)
            self.user32.GetAsyncKeyState.restype = ctypes.c_short

    def poll(self):
        if not self.available:
            return
        from ctypes import wintypes
        pid = wintypes.DWORD()
        hwnd = self.user32.GetForegroundWindow()
        if hwnd:
            self.user32.GetWindowThreadProcessId(hwnd, ctypes.byref(pid))
        self.focused = pid.value == os.getpid()
        down = {k for k in set(self.motion + self.hotkeys)
                if self.user32.GetAsyncKeyState(32 if k == " " else ord(k.upper())) & 0x8000}
        self.edges = down - self.previous if self.focused else set()
        self.previous = down
        if not self.focused:
            self.motion_ready = False
        elif not (down & set(self.motion)):
            self.motion_ready = True
        self.held = down & set(self.motion) if self.focused and self.motion_ready else set()


class GamepadSource:
    def __init__(self, index=0, config_path=None, *, alternate_controls=True):
        self.index = index
        self.alternate_controls = alternate_controls
        self.config = {"turn_axis": 0, "forward_axis": 1, "pan_axis": None, "tilt_axis": None,
                       "hold_button": 4, "enable_button": 0, "stop_button": 1,
                       "gear_up_button": 3, "gear_down_button": 2, "pump_button": 5}
        if config_path and Path(config_path).exists():
            self.config.update(json.loads(Path(config_path).read_text(encoding="utf-8-sig")))
        self.joy = self.controller = None
        self.next_scan = 0.
        self.name = ""
        self.error = ""
        self.pg = None
        try:
            os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
            os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")
            import pygame
            from pygame._sdl2 import controller
            self.pg, self.sdl = pygame, controller
            pygame.display.init(); pygame.joystick.init(); controller.init()
        except Exception as e:
            self.error = str(e)

    def _close_device(self):
        try:
            if self.controller: self.controller.quit()
            if self.joy: self.joy.quit()
        except Exception:
            pass
        self.joy = self.controller = None

    def poll(self, now=None):
        now = time.monotonic() if now is None else now
        if self.pg is None or self.error:
            return PadState(at=now)
        p = self.pg
        try:
            events = p.event.get()
            if self.joy and any(e.type == p.JOYDEVICEREMOVED and e.instance_id == self.joy.get_instance_id() for e in events):
                self._close_device(); self.next_scan = now + .5
            if self.joy is None and now >= self.next_scan:
                self.next_scan = now + 1
                if p.joystick.get_count() > self.index:
                    self.joy = p.joystick.Joystick(self.index)
                    self.name = self.joy.get_name()
                    if self.sdl.is_controller(self.index): self.controller = self.sdl.Controller(self.index)
            if self.joy is None:
                return PadState(at=now)
            buttons = set()
            if self.controller:
                c = self.controller
                if not c.attached():
                    self._close_device(); return PadState(at=now)
                turn = c.get_axis(p.CONTROLLER_AXIS_LEFTX) / 32768.
                forward = -c.get_axis(p.CONTROLLER_AXIS_LEFTY) / 32768.
                pan = c.get_axis(p.CONTROLLER_AXIS_RIGHTX) / 32768.
                tilt = -c.get_axis(p.CONTROLLER_AXIS_RIGHTY) / 32768.
                if self.alternate_controls:
                    if c.get_button(p.CONTROLLER_BUTTON_DPAD_LEFT): pan = -1.
                    if c.get_button(p.CONTROLLER_BUTTON_DPAD_RIGHT): pan = 1.
                for name, button in (("hold", p.CONTROLLER_BUTTON_LEFTSHOULDER),
                                     ("enable", p.CONTROLLER_BUTTON_A), ("stop", p.CONTROLLER_BUTTON_B),
                                     ("pump", p.CONTROLLER_BUTTON_RIGHTSHOULDER),
                                     ("gear_up", p.CONTROLLER_BUTTON_Y), ("gear_down", p.CONTROLLER_BUTTON_X)):
                    if c.get_button(button): buttons.add(name)
                if self.alternate_controls and c.get_axis(p.CONTROLLER_AXIS_TRIGGERLEFT) > 16000:
                    buttons.add("hold")
            else:
                j, cfg = self.joy, self.config
                def axis(i): return j.get_axis(i) if i is not None and 0 <= i < j.get_numaxes() else 0.
                turn, forward = axis(cfg["turn_axis"]), -axis(cfg["forward_axis"])
                pan = axis(cfg["pan_axis"])
                tilt = -axis(cfg['tilt_axis'])
                if cfg["pan_axis"] is None:
                    pan = float(j.get_hat(0)[0]) if j.get_numhats() else 0.
                for name in ("hold", "enable", "stop", "gear_up", "gear_down", "pump"):
                    i = cfg.get(name + "_button", -1)
                    if i is None: continue
                    if 0 <= i < j.get_numbuttons() and j.get_button(i): buttons.add(name)
            raw = tuple(i + 1 for i in range(self.joy.get_numbuttons()) if self.joy.get_button(i))
            return PadState(True, str(self.joy.get_instance_id()) + self.joy.get_guid(), self.name,
                            (turn, forward, pan), frozenset(buttons), now, raw, tilt=tilt)
        except Exception as e:
            self._close_device()
            self.next_scan = now + 1
            self.last_read_error = str(e)
            return PadState(at=now)

    def close(self):
        self._close_device()
        if self.pg:
            self.sdl.quit(); self.pg.joystick.quit(); self.pg.display.quit()


def keyboard_motion(held):
    forward = 0 if "w" in held and "s" in held else (180 if "w" in held else 0) - (160 if "s" in held else 0)
    turn = (170 if "d" in held else 0) - (170 if "a" in held else 0)
    left, right = forward + turn, forward - turn
    divisor = max(1., abs(left) / 200, abs(right) / 200)
    return (round(left / divisor), round(right / divisor),
            80 * (("l" in held) - ("j" in held)),
            80 * (("i" in held) - ("k" in held)), int("p" in held))
