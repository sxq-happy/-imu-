import ctypes
from ctypes import wintypes
import json
import os
import queue
import re
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import subprocess

def detect_ch340_port(default_port: str = "COM36") -> str:
    env_port = os.environ.get("IMU_COM", "").strip()
    if env_port:
        return env_port
    try:
        out = subprocess.check_output(
            ["powershell", "-NoProfile", "-Command",
             "(Get-WmiObject Win32_PnPEntity | Where-Object { $_.Name -match 'CH340.*\\(COM\\d+\\)' } | Select-Object -First 1).Name"],
            timeout=3, text=True, stderr=subprocess.DEVNULL
        )
        m = re.search(r"COM\d+", out)
        if m:
            return m.group(0)
    except Exception:
        pass
    return default_port

PORT_NAME = detect_ch340_port("COM37")
BAUD_RATE = 115200
HTTP_HOST = "127.0.0.1"
HTTP_PORT = 8765

k32 = ctypes.WinDLL("kernel32", use_last_error=True)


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


class SerialHub:
    def __init__(self, com_port: str, baud: int):
        self.com_port = com_port
        self.baud = baud
        self.handle = None
        self.lock = threading.Lock()
        self.clients = set()
        self.clients_lock = threading.Lock()
        self.connected = False
        self.last_error = ""
        self.running = True
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _open(self) -> bool:
        h = k32.CreateFileW(
            f"\\\\.\\{self.com_port}",
            0xC0000000,  # GENERIC_READ | GENERIC_WRITE
            0,
            None,
            3,  # OPEN_EXISTING
            0,
            None,
        )
        if h == wintypes.HANDLE(-1).value:
            self.last_error = f"无法打开 {self.com_port} (err={ctypes.get_last_error()})"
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
                    time.sleep(1.0)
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
HUB = SerialHub(PORT_NAME, BAUD_RATE)


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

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
            body = json.dumps({"ok": ok, "cmd": c}).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_response(404)
        self.end_headers()


if __name__ == "__main__":
    print(f"[IMU Monitor] Serving http://{HTTP_HOST}:{HTTP_PORT}  (Serial: {PORT_NAME} @ {BAUD_RATE})", flush=True)
    server = ThreadingHTTPServer((HTTP_HOST, HTTP_PORT), Handler)
    server.serve_forever()
