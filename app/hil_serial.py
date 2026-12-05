"""Serial framing shared by the simulator and the stand-alone calibration tool."""
import queue
import threading
import time


def seal(line):
    """Thêm mã kiểm tra *XX (XOR các byte) như hil_node.h."""
    x = 0
    for ch in line.encode("ascii"):
        x ^= ch
    return "%s*%02X" % (line, x)


def unseal(line):
    """Trả về dòng đã bỏ *XX nếu đúng, None nếu sai. Dòng 'V ...' không có mã."""
    if line.startswith("V "):
        return line
    i = line.rfind("*")
    if i < 0 or len(line) - i != 3:
        return None
    x = 0
    for ch in line[:i].encode("ascii", "replace"):
        x ^= ch
    try:
        return line[:i] if int(line[i + 1:], 16) == x else None
    except ValueError:
        return None


class Link:
    """Kênh theo dòng văn bản tới fire_core (ESP32 qua Serial hoặc pc_core)."""
    def __init__(self):
        self.rx = queue.Queue()
        self.alive = True
        self.bad_rx = 0

    def put_rx(self, raw):
        line = unseal(raw)
        if line is None:
            self.bad_rx += 1
        else:
            self.rx.put(line)

    def send(self, line):
        raise NotImplementedError

    def close(self):
        self.alive = False


class SerialLink(Link):
    def __init__(self, port, baud=115200):
        super().__init__()
        self.rx_synced = False
        self.startup_fragment = None
        self.last_error = ""
        import serial  # pyserial
        # Không kéo DTR/RTS khi mở cổng: trên ESP32 DevKit RTS nối EN, DTR nối IO0,
        # kéo lên sẽ giữ chip ở trạng thái reset hoặc vào chế độ nạp.
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, baud, 0
        self.ser.write_timeout = 1.0  # bounded, with margin for Windows USB-driver delays
        self.ser.dtr = False
        self.ser.rts = False
        self.ser.open()
        self.ser.reset_input_buffer()  # discard buffered telemetry from the previous session
        self.lock = threading.Lock()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self):
        buf = b""
        while self.alive:
            try:
                # Poll available bytes without leaving an overlapped read pending
                # while another thread writes (some CP210x drivers stall on that).
                with self.lock:
                    if not self.alive:
                        return
                    chunk = self.ser.read(4096)
            except Exception as e:  # rút cáp, reset...
                if self.alive:
                    self.fail(e)
                return
            if not chunk:
                time.sleep(.005)
                continue
            buf += chunk
            while b"\n" in buf:
                line, buf = buf.split(b"\n", 1)
                self.put_serial_line(line.decode("ascii", "replace").strip())
            time.sleep(.001)

    def put_serial_line(self, line):
        # Opening an already-streaming port can start in the middle of one P/O line.
        # Preserve that fragment for diagnostics; subsequent bad lines still count.
        if not self.rx_synced:
            self.rx_synced = True
            if unseal(line) is None:
                self.startup_fragment = line[:160]
                return
        self.put_rx(line)

    def send(self, line):
        with self.lock:
            if not self.alive:
                return False
            data = ((line if line == "V" else seal(line)) + "\n").encode("ascii")
            try:
                if self.ser.write(data) != len(data):
                    raise IOError("Incomplete serial write")
            except Exception as e:
                self.fail(e)
                return False
            return True

    def fail(self, error):
        self.last_error = str(error)
        self.close()  # release the port; never replay a partially written command
        self.rx.put("E serial " + self.last_error)

    def close(self):
        super().close()
        try:
            self.ser.close()
        except Exception:
            pass
