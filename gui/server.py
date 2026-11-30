#!/usr/bin/env python3
"""Local HTTP + SSE + Serial bridge for the ESP32-S3 SCS225 3D Digital Twin GUI."""

from __future__ import annotations

import argparse
from collections import deque
from http import HTTPStatus
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import queue
import re
import sys
import threading
import time
import urllib.parse
import webbrowser

try:
    import serial
    import serial.tools.list_ports
except ImportError as exc:  # pragma: no cover
    print(f"ERROR: pyserial is required ({exc}). Run with PlatformIO Python.", file=sys.stderr)
    sys.exit(1)

ROOT_DIR = Path(__file__).resolve().parent
STATIC_DIR = ROOT_DIR / "static"

TELEM_RE = re.compile(
    r"^TELEM\s+bus=(\d+)\s+armed=(\d+)\s+torque=(\d+)\s+fault=(\d+)\s+src=(\d+)\s+"
    r"slow=(\d+)\s+nr=(\d+)\s+mask=([0-9A-Fa-f]+)\s+"
    r"m=([-\d,]+)\s+t=([-\d.,]+)\s+min=([-\d,]+)\s+max=([-\d,]+)\s+pp=([-\d,]+)"
)
ARM_STATUS_RE = re.compile(
    r"^ARM\s+armed=(\d+)\s+torque=(\d+)\s+fault=(\d+)\s+source=(\d+)\s+slow=(\d+)\s+neutralRequired=(\d+)"
)
ID_STATUS_RE = re.compile(
    r"^ID(\d+)\s+measured=(-?\d+)\s+target=([-\d.]+)\s+valid=(\d+)\s+age=(\d+)\s+state=([0-9A-Fa-f]+)\s+comm=(\d+)"
    r".*?range=(-?\d+)\.\.(-?\d+)"
)
SCAN_ID_RE = re.compile(
    r"^ID\s+(\d+):\s+(OK|ERROR)\s+EEPROM\s+range=(-?\d+)\.\.(-?\d+)\s+position=(-?\d+)\s+"
    r"state=([0-9A-Fa-f]+)\s+comm=(\d+)\s+effective=(-?\d+)\.\.(-?\d+)"
)
RAW_FK_RE = re.compile(
    r"Raw Servos\s*:\s*\[J1:(-?\d+),\s*J2:(-?\d+),\s*J3:(-?\d+),\s*J4:(-?\d+),\s*Gripper:(-?\d+)\]"
)
AUTO_ROW_RE = re.compile(
    r"^\|\s*([^|]+?)\s*\|\s*[\d.]+\s*\|\s*[-\d.]+\s*\|\s*[-\d.]+\s*\|\s*[-\d.]+\s*\|\s*[-\d.]+\s*\|\s*(-?\d+),(-?\d+),(-?\d+),(-?\d+),(-?\d+)\s*\|"
)

JOINT_IDS = [1, 2, 3, 4, 6]
ID_TO_INDEX = {jid: idx for idx, jid in enumerate(JOINT_IDS)}


def default_state() -> dict:
    return {
        "connected": False,
        "port": None,
        "baud": 115200,
        "telemSupported": True,
        "pollHz": 10.0,
        "polling": True,
        "lastUpdateMs": 0,
        "bus": False,
        "armed": False,
        "torque": True,
        "fault": False,
        "source": 0,
        "slow": True,
        "neutralRequired": True,
        "validMask": 0,
        "measured": [-1, -1, -1, -1, -1],
        "target": [503.0, 1006.0, 599.0, 755.0, 800.0],
        "effMin": [0, 555, 220, 476, 350],
        "effMax": [1023, 1023, 1023, 1023, 800],
        "ppStep": -1,
        "ppState": 0,
        "error": None,
    }


class SerialBridge:
    def __init__(self) -> None:
        self._lock = threading.RLock()
        self._tx_lock = threading.Lock()
        self._ser: serial.Serial | None = None
        self._stop_event = threading.Event()
        self._rx_thread: threading.Thread | None = None
        self._poll_thread: threading.Thread | None = None
        self._state = default_state()
        self._logs: deque[dict] = deque(maxlen=400)
        self._seq = 0
        self._subscribers: set[queue.Queue[str]] = set()
        self._sub_lock = threading.Lock()
        self._last_state_push = 0.0
        self._last_poll_sent = 0.0

    def list_ports(self) -> list[dict]:
        ports = []
        for p in serial.tools.list_ports.comports():
            desc = p.description or ""
            hwid = p.hwid or ""
            likely = any(
                key in (desc + " " + hwid).upper()
                for key in ("CP210", "CH340", "CH343", "FT232", "FTDI", "USB", "ESP32", "JTAG")
            )
            ports.append(
                {
                    "device": p.device,
                    "description": desc,
                    "hwid": hwid,
                    "likelyEsp": likely,
                }
            )
        ports.sort(key=lambda item: (not item["likelyEsp"], item["device"]))
        return ports

    def get_snapshot(self) -> dict:
        with self._lock:
            return {
                "state": dict(self._state),
                "logs": list(self._logs),
            }

    def subscribe(self) -> queue.Queue[str]:
        q: queue.Queue[str] = queue.Queue(maxsize=200)
        with self._sub_lock:
            self._subscribers.add(q)
        return q

    def unsubscribe(self, q: queue.Queue[str]) -> None:
        with self._sub_lock:
            self._subscribers.discard(q)

    def _emit(self, event_name: str, payload: dict) -> None:
        msg = f"event: {event_name}\ndata: {json.dumps(payload, ensure_ascii=False)}\n\n"
        with self._sub_lock:
            dead = []
            for q in self._subscribers:
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    dead.append(q)
            for q in dead:
                self._subscribers.discard(q)

    def _add_log(self, text: str, kind: str = "rx") -> None:
        with self._lock:
            self._seq += 1
            entry = {
                "id": self._seq,
                "ts": round(time.time() * 1000),
                "kind": kind,
                "text": text,
            }
            self._logs.append(entry)
        self._emit("log", entry)

    def _push_state(self, force: bool = False) -> None:
        now = time.monotonic()
        if not force and (now - self._last_state_push) < 0.04:
            return
        self._last_state_push = now
        with self._lock:
            snapshot = dict(self._state)
        self._emit("state", snapshot)

    def connect(self, port: str, baud: int = 115200) -> tuple[bool, str]:
        self.disconnect()
        try:
            ser = serial.Serial()
            ser.port = port
            ser.baudrate = baud
            ser.timeout = 0.05
            ser.write_timeout = 0.5
            # Prevent auto-reset on ESP32 DevKit boards when opening COM port.
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.dtr = False
            ser.rts = False
        except Exception as exc:
            msg = f"Không mở được cổng {port}: {exc}"
            with self._lock:
                self._state["error"] = msg
            self._push_state(force=True)
            return False, msg

        with self._lock:
            self._ser = ser
            self._stop_event.clear()
            self._state = default_state()
            self._state["connected"] = True
            self._state["port"] = port
            self._state["baud"] = baud
            self._state["lastUpdateMs"] = int(time.time() * 1000)

        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._rx_thread.start()
        self._poll_thread.start()
        self._add_log(f"Connected {port} @ {baud} baud", kind="sys")
        self._push_state(force=True)
        # Probe current state immediately.
        self.send_command("telem", log_tx=False)
        return True, f"Connected {port}"

    def disconnect(self) -> None:
        self._stop_event.set()
        ser = None
        with self._lock:
            ser = self._ser
            self._ser = None
        if ser is not None:
            try:
                ser.close()
            except Exception:
                pass
        if self._rx_thread and self._rx_thread.is_alive():
            self._rx_thread.join(timeout=0.5)
        if self._poll_thread and self._poll_thread.is_alive():
            self._poll_thread.join(timeout=0.5)
        self._rx_thread = None
        self._poll_thread = None
        with self._lock:
            was_connected = self._state["connected"]
            port = self._state["port"]
            self._state["connected"] = False
            self._state["port"] = None
        if was_connected:
            self._add_log(f"Disconnected {port}", kind="sys")
            self._push_state(force=True)

    def set_polling(self, enabled: bool, hz: float | None = None) -> None:
        with self._lock:
            self._state["polling"] = bool(enabled)
            if hz is not None:
                self._state["pollHz"] = max(1.0, min(20.0, float(hz)))
        self._push_state(force=True)

    def send_command(self, cmd: str, log_tx: bool = True) -> tuple[bool, str]:
        clean = cmd.replace("\r", "").replace("\n", "").strip()
        if not clean:
            return False, "Empty command"
        with self._lock:
            ser = self._ser
        if ser is None or not ser.is_open:
            return False, "Serial port not connected"
        try:
            with self._tx_lock:
                ser.write((clean + "\n").encode("utf-8"))
                ser.flush()
            if log_tx:
                self._add_log(clean, kind="tx")
            return True, "OK"
        except Exception as exc:
            msg = f"Serial write error: {exc}"
            self._add_log(msg, kind="err")
            self.disconnect()
            return False, msg

    def _rx_loop(self) -> None:
        buf = bytearray()
        while not self._stop_event.is_set():
            with self._lock:
                ser = self._ser
            if ser is None or not ser.is_open:
                break
            try:
                chunk = ser.read(256)
            except Exception as exc:
                if not self._stop_event.is_set():
                    self._add_log(f"Serial read error: {exc}", kind="err")
                    with self._lock:
                        self._state["error"] = str(exc)
                        self._state["connected"] = False
                    self._push_state(force=True)
                break
            if not chunk:
                continue
            buf.extend(chunk)
            while b"\n" in buf:
                raw_line, _, rest = buf.partition(b"\n")
                buf = bytearray(rest)
                line = raw_line.decode("utf-8", errors="replace").strip("\r\x00 ")
                if line:
                    self._handle_line(line)

    def _poll_loop(self) -> None:
        while not self._stop_event.is_set():
            with self._lock:
                connected = self._state["connected"]
                polling = self._state["polling"]
                telem_supported = self._state["telemSupported"]
                hz = self._state["pollHz"]
            if not connected:
                break
            if polling:
                interval = (1.0 / hz) if telem_supported else max(0.45, 1.0 / min(hz, 2.5))
                now = time.monotonic()
                if now - self._last_poll_sent >= interval:
                    self._last_poll_sent = now
                    cmd = "telem" if telem_supported else "status"
                    self.send_command(cmd, log_tx=False)
            self._stop_event.wait(0.03)

    def _handle_line(self, line: str) -> None:
        # Suppress noisy high-frequency TELEM echo in the user log console; parse silently.
        m = TELEM_RE.match(line)
        if m:
            bus, armed, torque, fault, src, slow, nr, mask_hex, m_str, t_str, min_str, max_str, pp_str = m.groups()
            with self._lock:
                self._state["telemSupported"] = True
                self._state["bus"] = bus == "1"
                self._state["armed"] = armed == "1"
                self._state["torque"] = torque == "1"
                self._state["fault"] = fault == "1"
                self._state["source"] = int(src)
                self._state["slow"] = slow == "1"
                self._state["neutralRequired"] = nr == "1"
                self._state["validMask"] = int(mask_hex, 16)
                self._state["measured"] = [int(x) for x in m_str.split(",")]
                self._state["target"] = [float(x) for x in t_str.split(",")]
                self._state["effMin"] = [int(x) for x in min_str.split(",")]
                self._state["effMax"] = [int(x) for x in max_str.split(",")]
                pp_parts = [int(x) for x in pp_str.split(",")]
                self._state["ppStep"] = pp_parts[0]
                self._state["ppState"] = pp_parts[1] if len(pp_parts) > 1 else 0
                self._state["lastUpdateMs"] = int(time.time() * 1000)
                self._state["error"] = None
            self._push_state()
            return

        if "Unknown command: 'telem'" in line:
            with self._lock:
                self._state["telemSupported"] = False
            self._add_log("Firmware chưa có lệnh 'telem' — tự chuyển sang poll 'status'", kind="sys")
            self._push_state(force=True)
            return

        state_changed = False
        m_arm = ARM_STATUS_RE.match(line)
        if m_arm:
            armed, torque, fault, src, slow, nr = m_arm.groups()
            with self._lock:
                self._state["armed"] = armed == "1"
                self._state["torque"] = torque == "1"
                self._state["fault"] = fault == "1"
                self._state["source"] = int(src)
                self._state["slow"] = slow == "1"
                self._state["neutralRequired"] = nr == "1"
                self._state["lastUpdateMs"] = int(time.time() * 1000)
            state_changed = True

        m_id = ID_STATUS_RE.match(line)
        if m_id:
            jid, meas, tgt, valid, _age, state_hex, _comm, rmin, rmax = m_id.groups()
            idx = ID_TO_INDEX.get(int(jid))
            if idx is not None:
                with self._lock:
                    self._state["measured"][idx] = int(meas)
                    self._state["target"][idx] = float(tgt)
                    if valid == "1" and state_hex == "00":
                        self._state["validMask"] |= (1 << idx)
                    else:
                        self._state["validMask"] &= ~(1 << idx)
                    if int(rmax) > int(rmin):
                        self._state["bus"] = True
                    self._state["lastUpdateMs"] = int(time.time() * 1000)
                state_changed = True

        m_scan = SCAN_ID_RE.match(line)
        if m_scan:
            jid, ok_str, _emin, _emax, pos, _state_hex, _comm, eff_min, eff_max = m_scan.groups()
            idx = ID_TO_INDEX.get(int(jid))
            if idx is not None:
                with self._lock:
                    self._state["measured"][idx] = int(pos)
                    self._state["effMin"][idx] = int(eff_min)
                    self._state["effMax"][idx] = int(eff_max)
                    if ok_str == "OK":
                        self._state["validMask"] |= (1 << idx)
                    else:
                        self._state["validMask"] &= ~(1 << idx)
                    self._state["bus"] = self._state["validMask"] == 0x1F
                    self._state["lastUpdateMs"] = int(time.time() * 1000)
                state_changed = True

        m_raw = RAW_FK_RE.search(line)
        if m_raw:
            vals = [int(v) for v in m_raw.groups()]
            with self._lock:
                if not self._state["armed"]:
                    self._state["measured"] = vals
                self._state["lastUpdateMs"] = int(time.time() * 1000)
            state_changed = True

        m_auto_row = AUTO_ROW_RE.match(line)
        if m_auto_row:
            vals = [int(v) for v in m_auto_row.groups()[1:]]
            with self._lock:
                self._state["measured"] = vals
                self._state["source"] = 2
                self._state["lastUpdateMs"] = int(time.time() * 1000)
            state_changed = True

        if line.startswith("ARM FAULT"):
            with self._lock:
                self._state["fault"] = True
                self._state["armed"] = False
                self._state["source"] = 0
            state_changed = True
        elif line.startswith("ARM STOP"):
            with self._lock:
                self._state["source"] = 0
            state_changed = True
        elif line.startswith("ARM enabled"):
            with self._lock:
                self._state["armed"] = True
                self._state["fault"] = False
                self._state["source"] = 1
            state_changed = True

        # Avoid cluttering logs with periodic status lines when fallback polling is active.
        if not (not self._state["telemSupported"] and self._state["polling"] and (m_arm or m_id)):
            self._add_log(line, kind="rx")
        if state_changed:
            self._push_state()


BRIDGE = SerialBridge()


class AppHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(STATIC_DIR), **kwargs)

    def log_message(self, format: str, *args) -> None:  # noqa: A002
        return

    def _send_json(self, data: dict | list, status: int = HTTPStatus.OK) -> None:
        raw = json.dumps(data, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self) -> dict:
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0 or length > 65536:
            return {}
        body = self.rfile.read(length)
        return json.loads(body.decode("utf-8"))

    def do_GET(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path == "/api/ports":
            self._send_json({"ports": BRIDGE.list_ports()})
            return
        if parsed.path == "/api/state":
            self._send_json(BRIDGE.get_snapshot())
            return
        if parsed.path == "/api/events":
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream; charset=utf-8")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("Connection", "keep-alive")
            self.end_headers()

            q = BRIDGE.subscribe()
            try:
                snap = BRIDGE.get_snapshot()
                init_msg = f"event: snapshot\ndata: {json.dumps(snap, ensure_ascii=False)}\n\n"
                self.wfile.write(init_msg.encode("utf-8"))
                self.wfile.flush()
                while True:
                    try:
                        msg = q.get(timeout=10.0)
                        self.wfile.write(msg.encode("utf-8"))
                        self.wfile.flush()
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                        self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                BRIDGE.unsubscribe(q)
            return

        if parsed.path == "/":
            self.path = "/index.html"
        super().do_GET()

    def do_POST(self) -> None:
        parsed = urllib.parse.urlparse(self.path)
        try:
            data = self._read_json()
        except Exception:
            self._send_json({"ok": False, "error": "Invalid JSON"}, status=HTTPStatus.BAD_REQUEST)
            return

        if parsed.path == "/api/connect":
            port = str(data.get("port", "")).strip()
            baud = int(data.get("baud", 115200))
            if not port:
                self._send_json({"ok": False, "error": "Missing port"}, status=HTTPStatus.BAD_REQUEST)
                return
            ok, msg = BRIDGE.connect(port, baud)
            self._send_json({"ok": ok, "message": msg}, status=HTTPStatus.OK if ok else HTTPStatus.CONFLICT)
            return

        if parsed.path == "/api/disconnect":
            BRIDGE.disconnect()
            self._send_json({"ok": True})
            return

        if parsed.path == "/api/poll":
            BRIDGE.set_polling(bool(data.get("enabled", True)), data.get("hz"))
            self._send_json({"ok": True})
            return

        if parsed.path == "/api/cmd":
            cmd = str(data.get("cmd", ""))
            ok, msg = BRIDGE.send_command(cmd)
            self._send_json({"ok": ok, "message": msg}, status=HTTPStatus.OK if ok else HTTPStatus.BAD_REQUEST)
            return

        self._send_json({"ok": False, "error": "Not found"}, status=HTTPStatus.NOT_FOUND)


def main() -> None:
    parser = argparse.ArgumentParser(description="ESP32-S3 SCS225 3D Digital Twin Server")
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()

    if not STATIC_DIR.is_dir():
        print(f"Missing static directory: {STATIC_DIR}", file=sys.stderr)
        sys.exit(1)

    server = ThreadingHTTPServer((args.host, args.port), AppHandler)
    actual_port = server.server_address[1]
    url = f"http://{args.host}:{actual_port}/"
    print(f"SCS225 3D Digital Twin GUI running at {url}")
    print("Close PlatformIO Serial Monitor before clicking Connect on COM port.")
    if not args.no_browser:
        threading.Timer(0.4, lambda: webbrowser.open(url)).start()

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down...")
    finally:
        BRIDGE.disconnect()
        server.server_close()


if __name__ == "__main__":
    main()
