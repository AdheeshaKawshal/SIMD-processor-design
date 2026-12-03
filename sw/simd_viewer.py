#!/usr/bin/env python3
"""
SIMD processor viewer (web version): a tiny local server that reads the Zybo's UART and serves the page
sw/simd_viewer.html. The page parses the '@' lines printed by sw/test.c and draws the inputs, the program,
the hardware results and the expected values, and for test 15 (64 x 64 in 16 x 16 tiles) a tile explorer.

    pip install pyserial
    python sw/simd_viewer.py --port COM11            # then reset / run the program on the board
    python sw/simd_viewer.py                         # no port: choose it in the page, or open a saved log there

The page can also open a saved log file by itself (no serial port needed). Close any other serial terminal
before connecting: only one program can own the COM port.
"""
import argparse
import json
import os
import threading
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

HERE = os.path.dirname(os.path.abspath(__file__))


class Bridge:
    """serial port -> list of text lines (read by the page with /api/lines)"""

    def __init__(self):
        self.lines = []
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread = None
        self.connected = False
        self.status = "not connected"

    def connect(self, port, baud):
        if serial is None:
            self.status = "pyserial is not installed:  pip install pyserial"
            return
        self.disconnect()
        self.stop.clear()
        self.status = "connecting to %s ..." % port
        self.thread = threading.Thread(target=self._run, args=(port, baud), daemon=True)
        self.thread.start()

    def disconnect(self):
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=2)
        self.thread = None
        self.connected = False
        self.status = "not connected"

    def clear(self):
        with self.lock:
            self.lines = []

    def _run(self, port, baud):
        try:
            with serial.Serial(port, baud, timeout=0.3) as ser:
                ser.reset_input_buffer()
                self.connected = True
                self.status = "listening on %s at %d baud: reset or run the program on the board" % (port, baud)
                buf = b""
                while not self.stop.is_set():
                    data = ser.read(4096)
                    if not data:
                        continue
                    buf += data
                    parts = buf.split(b"\n")
                    buf = parts.pop()
                    with self.lock:
                        self.lines.extend(p.decode("utf-8", "replace").rstrip("\r") for p in parts)
        except Exception as e:                                   # port busy, unplugged ...
            self.status = "serial error: %s" % e
        finally:
            self.connected = False


bridge = Bridge()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *args):                                # keep the console quiet
        pass

    def _send(self, body, ctype="application/json"):
        if isinstance(body, (dict, list)):
            body = json.dumps(body)
        data = body if isinstance(body, bytes) else body.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", ctype + "; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        u = urlparse(self.path)
        q = parse_qs(u.query)
        if u.path in ("/", "/index.html"):
            with open(os.path.join(HERE, "simd_viewer.html"), "rb") as f:
                self._send(f.read(), "text/html")
        elif u.path == "/api/ports":
            ports = []
            if serial is not None:
                ports = [{"device": p.device, "description": p.description}
                         for p in serial.tools.list_ports.comports()]
            self._send({"ports": ports, "pyserial": serial is not None})
        elif u.path == "/api/connect":
            bridge.connect(q.get("port", [""])[0], int(q.get("baud", ["115200"])[0]))
            self._send({"ok": True})
        elif u.path == "/api/disconnect":
            bridge.disconnect()
            self._send({"ok": True})
        elif u.path == "/api/clear":
            bridge.clear()
            self._send({"ok": True})
        elif u.path == "/api/lines":
            start = int(q.get("from", ["0"])[0])
            with bridge.lock:
                start = min(start, len(bridge.lines))
                out = bridge.lines[start:]
                nxt = len(bridge.lines)
            self._send({"lines": out, "next": nxt, "connected": bridge.connected, "status": bridge.status})
        else:
            self.send_error(404)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--port", help="serial port to connect to at start, e.g. COM11")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--http", type=int, default=8765, help="port of the local web page")
    ap.add_argument("--no-browser", action="store_true")
    args = ap.parse_args()

    if args.port:
        bridge.connect(args.port, args.baud)
    srv = ThreadingHTTPServer(("127.0.0.1", args.http), Handler)
    url = "http://127.0.0.1:%d/" % args.http
    print("viewer: %s   (Ctrl+C to stop)" % url)
    if not args.no_browser:
        webbrowser.open(url)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        bridge.disconnect()


if __name__ == "__main__":
    main()
