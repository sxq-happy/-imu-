import ctypes
from ctypes import wintypes
import json
import os
import queue
import re
import sys
import threading
import time
import webbrowser
import winreg
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

BAUD_RATE = 115200
HTTP_HOST = "127.0.0.1"
HTTP_PORT = 8765

k32 = ctypes.WinDLL("kernel32", use_last_error=True)
INVALID_HANDLE_VALUE = wintypes.HANDLE(-1).value

k32.CreateFileW.argtypes = [
    wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD,
    ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, wintypes.HANDLE
]
k32.CreateFileW.restype = wintypes.HANDLE
k32.CloseHandle.argtypes = [wintypes.HANDLE]
k32.CloseHandle.restype = wintypes.BOOL
k32.ReadFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
k32.ReadFile.restype = wintypes.BOOL
k32.WriteFile.argtypes = [wintypes.HANDLE, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
k32.WriteFile.restype = wintypes.BOOL
k32.PurgeComm.argtypes = [wintypes.HANDLE, wintypes.DWORD]
k32.PurgeComm.restype = wintypes.BOOL
k32.GetCommState.argtypes = [wintypes.HANDLE, ctypes.c_void_p]
k32.GetCommState.restype = wintypes.BOOL
k32.SetCommState.argtypes = [wintypes.HANDLE, ctypes.c_void_p]
k32.SetCommState.restype = wintypes.BOOL
k32.SetCommTimeouts.argtypes = [wintypes.HANDLE, ctypes.c_void_p]
k32.SetCommTimeouts.restype = wintypes.BOOL


class DCB(ctypes.Structure):
    _fields_ = [
        ("DCBlength", wintypes.DWORD),
        ("BaudRate", wintypes.DWORD),
        ("flags", wintypes.DWORD),
        ("wReserved", wintypes.WORD),
        ("XonLim", wintypes.WORD),
        ("XoffLim", wintypes.WORD),
        ("ByteSize", wintypes.BYTE),
        ("Parity", wintypes.BYTE),
        ("StopBits", wintypes.BYTE),
        ("XonChar", ctypes.c_char),
        ("XoffChar", ctypes.c_char),
        ("ErrorChar", ctypes.c_char),
        ("EofChar", ctypes.c_char),
        ("EvtChar", ctypes.c_char),
        ("wReserved1", wintypes.WORD),
    ]


class COMMTIMEOUTS(ctypes.Structure):
    _fields_ = [
        ("ReadIntervalTimeout", wintypes.DWORD),
        ("ReadTotalTimeoutMultiplier", wintypes.DWORD),
        ("ReadTotalTimeoutConstant", wintypes.DWORD),
        ("WriteTotalTimeoutMultiplier", wintypes.DWORD),
        ("WriteTotalTimeoutConstant", wintypes.DWORD),
    ]


DATA_RE = re.compile(
    r"Roll:\s*([-\d.]+)\s+Pitch:\s*([-\d.]+)\s+Yaw:\s*([-\d.]+)\s*\|\s*"
    r"Acc\(g\):\s*([-\d.]+)\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)\s*\|\s*"
    r"Gyr:\s*([-\d.]+)\s*,\s*([-\d.]+)\s*,\s*([-\d.]+)"
    r"(?:\s*\|\s*Step:\s*([-\d]+)/([-\d]+))?"
)


def list_serial_ports():
    """Fast (<1ms) registry scan of all active Windows COM ports, prioritizing CH340/USB."""
    ports = []
    try:
        key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, r"HARDWARE\DEVICEMAP\SERIALCOMM")
        i = 0
        while True:
            try:
                dev_name, com_name, _ = winreg.EnumValue(key, i)
                is_ch340 = ("CH341" in dev_name.upper()) or ("CH340" in dev_name.upper()) or ("VCP" in dev_name.upper())
                ports.append({"port": com_name, "device": dev_name, "priority": 0 if is_ch340 else 1})
                i += 1
            except OSError:
                break
        winreg.CloseKey(key)
    except Exception:
        pass
    ports.sort(key=lambda x: (x["priority"], int(re.sub(r"\D", "", x["port"]) or 999)))
    return ports


def pick_best_port(preferred: str = "") -> str:
    env_port = os.environ.get("IMU_COM", "").strip()
    if env_port:
        return env_port
    ports = list_serial_ports()
    if preferred and any(p["port"].upper() == preferred.upper() for p in ports):
        return preferred.upper()
    if ports:
        return ports[0]["port"]
    return preferred or "COM36"


class SerialHub:
    def __init__(self, baud: int):
        self.baud = baud
        self.com_port = pick_best_port()
        self.manual_port = False
        self.handle = None
        self.lock = threading.Lock()
        self.clients = set()
        self.clients_lock = threading.Lock()
        self.connected = False
        self.last_error = ""
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def switch_port(self, new_port: str):
        self.manual_port = bool(new_port and new_port.upper() != "AUTO")
        if self.manual_port:
            self.com_port = new_port.upper()
        else:
            self.com_port = pick_best_port()
        self._close()

    def _open(self) -> bool:
        if not self.manual_port:
            self.com_port = pick_best_port(self.com_port)
        h = k32.CreateFileW(
            f"\\\\.\\{self.com_port}",
            0xC0000000,
            0,
            None,
            3,
            0,
            None,
        )
        if h == INVALID_HANDLE_VALUE:
            err = ctypes.get_last_error()
            if err == 5:
                self.last_error = f"{self.com_port} 被其他串口助手占用，请先关闭其他串口软件"
            else:
                self.last_error = f"等待连接 {self.com_port} (err={err})"
            return False

        dcb = DCB()
        dcb.DCBlength = ctypes.sizeof(DCB)
        k32.GetCommState(h, ctypes.byref(dcb))
        dcb.BaudRate = self.baud
        dcb.ByteSize = 8
        dcb.Parity = 0
        dcb.StopBits = 0
        k32.SetCommState(h, ctypes.byref(dcb))

        to = COMMTIMEOUTS(20, 0, 100, 0, 200)
        k32.SetCommTimeouts(h, ctypes.byref(to))
        k32.PurgeComm(h, 0x000F)

        with self.lock:
            self.handle = h
            self.connected = True
            self.last_error = ""
        self._broadcast({"type": "status", "connected": True, "port": self.com_port})
        return True

    def _close(self):
        with self.lock:
            if self.handle is not None:
                k32.CloseHandle(self.handle)
                self.handle = None
            was_conn = self.connected
            self.connected = False
        if was_conn:
            self._broadcast({"type": "status", "connected": False, "port": self.com_port})

    def send_cmd(self, text: str) -> bool:
        data = text.encode("ascii", errors="ignore")
        with self.lock:
            if self.handle is None:
                return False
            written = wintypes.DWORD(0)
            ok = k32.WriteFile(self.handle, data, len(data), ctypes.byref(written), None)
            return bool(ok and written.value == len(data))

    def subscribe(self) -> queue.Queue:
        q = queue.Queue(maxsize=64)
        with self.clients_lock:
            self.clients.add(q)
        return q

    def unsubscribe(self, q: queue.Queue):
        with self.clients_lock:
            self.clients.discard(q)

    def _broadcast(self, payload: dict):
        msg = f"data: {json.dumps(payload, ensure_ascii=False)}\n\n".encode("utf-8")
        with self.clients_lock:
            dead = []
            for q in self.clients:
                try:
                    if q.full():
                        q.get_nowait()
                    q.put_nowait(msg)
                except Exception:
                    dead.append(q)
            for q in dead:
                self.clients.discard(q)

    def _handle_line(self, line: str):
        line = line.strip()
        if not line:
            return
        m = DATA_RE.search(line)
        if m:
            g = m.groups()
            vals = [float(x) for x in g[:9]]
            step_cur = int(g[9]) if g[9] is not None else None
            step_tgt = int(g[10]) if g[10] is not None else None
            self._broadcast({
                "type": "imu",
                "roll": vals[0],
                "pitch": vals[1],
                "yaw": vals[2],
                "ax": vals[3],
                "ay": vals[4],
                "az": vals[5],
                "gx": vals[6],
                "gy": vals[7],
                "gz": vals[8],
                "step_cur": step_cur,
                "step_tgt": step_tgt,
                "ts": time.time(),
            })
        else:
            self._broadcast({"type": "log", "text": line, "ts": time.time()})

    def _loop(self):
        buf = ctypes.create_string_buffer(1024)
        rn = wintypes.DWORD(0)
        pending = b""
        while self.running:
            if not self.connected:
                if not self._open():
                    self._broadcast({
                        "type": "status",
                        "connected": False,
                        "port": self.com_port,
                        "error": self.last_error,
                    })
                    time.sleep(0.8)
                    continue
                pending = b""

            ok = k32.ReadFile(self.handle, buf, 1024, ctypes.byref(rn), None)
            if not ok:
                self._close()
                time.sleep(0.5)
                continue
            if rn.value > 0:
                pending += buf.raw[: rn.value]
                while b"\n" in pending:
                    raw_line, pending = pending.split(b"\n", 1)
                    self._handle_line(raw_line.decode("utf-8", errors="replace"))


BASE_DIR = os.path.dirname(os.path.abspath(__file__))
INDEX_PATH = os.path.join(BASE_DIR, "index.html")
HUB = SerialHub(BAUD_RATE)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _send_json(self, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        parsed = urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            with open(INDEX_PATH, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if parsed.path == "/ports":
            self._send_json({
                "current": HUB.com_port,
                "connected": HUB.connected,
                "ports": list_serial_ports(),
            })
            return

        if parsed.path == "/set_port":
            qs = parse_qs(parsed.query)
            p = qs.get("port", ["AUTO"])[0]
            HUB.switch_port(p)
            self._send_json({"ok": True, "port": HUB.com_port})
            return

        if parsed.path == "/events":
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()

            init_msg = json.dumps({
                "type": "status",
                "connected": HUB.connected,
                "port": HUB.com_port,
                "error": HUB.last_error,
            }, ensure_ascii=False)
            self.wfile.write(f"data: {init_msg}\n\n".encode("utf-8"))
            self.wfile.flush()

            q = HUB.subscribe()
            try:
                while True:
                    try:
                        msg = q.get(timeout=2.0)
                        self.wfile.write(msg)
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": keepalive\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                HUB.unsubscribe(q)
            return

        if parsed.path == "/cmd":
            qs = parse_qs(parsed.query)
            c = qs.get("c", [""])[0]
            ok = HUB.send_cmd(c) if c else False
            self._send_json({"ok": ok, "cmd": c})
            return

        self.send_response(404)
        self.end_headers()


if __name__ == "__main__":
    server = ThreadingHTTPServer((HTTP_HOST, HTTP_PORT), Handler)
    url = f"http://{HTTP_HOST}:{HTTP_PORT}"
    print(f"[IMU Monitor] Serving {url}  (Auto Serial: {HUB.com_port} @ {BAUD_RATE})", flush=True)
    if "--open" in sys.argv:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()
    server.serve_forever()
