"""Serve a local dashboard for MercuryBench USB telemetry."""

import argparse
from collections import deque
from dataclasses import dataclass, field
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
from queue import SimpleQueue
from secrets import randbelow
from threading import Event, Lock, Thread
import time
from urllib.parse import parse_qs, urlsplit

from telemetry import live_samples, simulated_samples


ASSET_DIRECTORY = Path(__file__).resolve().parent / "web"
ASSETS = {
    "/": ("index.html", "text/html"),
    "/dashboard.css": ("dashboard.css", "text/css"),
    "/dashboard.js": ("dashboard.js", "text/javascript"),
    "/trajectory.js": ("trajectory.js", "text/javascript"),
}
SERVO_MIN_US = 1000
SERVO_MAX_US = 2000
SERVO_REPLY_TIMEOUT = 2.0


@dataclass
class ServoRequest:
    pulse_us: int
    verb: str
    identifier: int = field(default_factory=lambda: 1 + randbelow(999_999_999))
    done: Event = field(default_factory=Event)
    sent: bool = False
    status: str = "timeout"


class TelemetryBuffer:
    def __init__(self, port):
        self.mode = "simulation" if port is None else "usb"
        self.port = port
        self.instance = str(time.monotonic_ns())
        self.stream = 0
        self.sequence = 0
        self.state = "stopped"
        self.detail = None
        self.frames = deque(maxlen=320)
        self.lock = Lock()
        self.session = None
        self.requests = SimpleQueue()
        self.servo = None

    def start(self):
        with self.lock:
            if self.session is None:
                self.session = Event()
                self.frames.clear()
                self.stream += 1
                self.state = "connecting"
                self.detail = None
                self.requests.put(self.session)

    def finish(self):
        with self.lock:
            if self.session is not None:
                self.state = "finishing"
                self.session.set()
                self.resolve_servo("interrupted")

    def ended(self, session):
        with self.lock:
            if self.session is session:
                self.session = None
                self.state = "stopped"
                self.detail = None
                self.resolve_servo("interrupted")

    def append(self, session, sample):
        with self.lock:
            if self.session is not session or session.is_set():
                return
            if self.frames and sample["t_ms"] < self.frames[-1]["t_ms"]:
                self.frames.clear()
                self.stream += 1
                self.resolve_servo("interrupted")
            self.sequence += 1
            self.frames.append({"sequence": self.sequence, **sample})
            self.state = "streaming"
            self.detail = None

    def disconnected(self, session, error):
        with self.lock:
            if self.session is session and not session.is_set():
                self.state = "waiting"
                self.detail = str(error)
                self.resolve_servo("interrupted")

    def request_servo(self, pulse_us, live=False):
        with self.lock:
            if self.mode != "usb" or self.state != "streaming" or not self.frames[-1].get("servo_gp6"):
                return "unavailable"
            verb = "SERVO"
            if live:
                frame = self.frames[-1]
                if frame.get("servo_live"):
                    verb = "LIVE"
                elif frame.get("servo_tracking"):
                    verb = "SET"
                else:
                    return "unavailable"
            if self.servo is not None:
                return "busy"
            request = self.servo = ServoRequest(pulse_us, verb)
        request.done.wait(SERVO_REPLY_TIMEOUT)
        with self.lock:
            if self.servo is request:
                self.resolve_servo("timeout")
            return request.status

    def resolve_servo(self, status):
        # All callers hold the telemetry lock.
        if self.servo is not None:
            self.servo.status = status
            self.servo.done.set()
            self.servo = None

    def send_servo_request(self, connection):
        with self.lock:
            request = self.servo
            if request is None or request.sent:
                return
            command = f"{request.verb} {request.identifier} {request.pulse_us}\n".encode("ascii")
            if connection.write(command) != len(command):
                raise OSError("Incomplete GP6 command written to USB")
            request.sent = True

    def read_servo_reply(self, line):
        try:
            reply = json.loads(line)
        except ValueError:
            return
        if not isinstance(reply, dict) or reply.get("reply") != "servo_gp6":
            return
        with self.lock:
            request = self.servo
            if request is not None and request.sent and reply.get("id") == request.identifier:
                self.resolve_servo("ok" if reply.get("status") == "ok" else "device_error")

    def snapshot(self, after):
        with self.lock:
            return {
                "mode": self.mode,
                "port": self.port,
                "instance": self.instance,
                "stream": self.stream,
                "state": self.state,
                "detail": self.detail,
                "frames": [frame for frame in self.frames if frame["sequence"] > after],
            }


def read_session(buffer, stop):
    simulation_base = 0
    while not stop.is_set():
        if buffer.port:
            samples = live_samples(buffer.port, stop, buffer.send_servo_request, buffer.read_servo_reply)
        else:
            samples = simulated_samples()
        try:
            for sample in samples:
                if stop.is_set():
                    return
                buffer.append(stop, {**sample, "t_ms": sample["t_ms"] + simulation_base})
            if not buffer.port:
                simulation_base += sample["t_ms"] + 100
                stop.wait(0.1)
        except OSError as error:
            buffer.disconnected(stop, error)
            stop.wait(1.0)
        finally:
            samples.close()


def read_source(buffer):
    while (session := buffer.requests.get()) is not None:
        try:
            read_session(buffer, session)
        finally:
            buffer.ended(session)


def dashboard_handler(buffer):
    class DashboardHandler(BaseHTTPRequestHandler):
        def is_local(self):
            port = self.server.server_port
            return self.headers.get("Host") in {f"127.0.0.1:{port}", f"localhost:{port}"}

        def do_GET(self):
            if not self.is_local():
                self.send_error(403)
                return
            url = urlsplit(self.path)
            if url.path == "/api/telemetry":
                try:
                    after = int(parse_qs(url.query).get("after", ["0"])[0])
                except ValueError:
                    self.send_error(400, "Invalid telemetry cursor")
                    return
                body = json.dumps(buffer.snapshot(after), separators=(",", ":")).encode()
                self.respond(body, "application/json")
            elif url.path == "/api/simulated-flight":
                body = json.dumps(list(simulated_samples(realtime=False)), separators=(",", ":")).encode()
                self.respond(body, "application/json")
            elif url.path in ASSETS:
                filename, content_type = ASSETS[url.path]
                self.respond((ASSET_DIRECTORY / filename).read_bytes(), content_type)
            else:
                self.send_error(404)

        def do_POST(self):
            origin = self.headers.get("Origin")
            if not self.is_local() or origin not in {None, f"http://{self.headers.get('Host')}"}:
                self.send_error(403)
                return
            if self.path not in {"/api/stream", "/api/servo"}:
                self.send_error(404)
                return
            try:
                size = int(self.headers.get("Content-Length", "0"))
                if not 0 < size <= 64 or self.headers.get_content_type() != "application/json":
                    raise ValueError
                payload = json.loads(self.rfile.read(size))
                if not isinstance(payload, dict):
                    raise ValueError
            except ValueError:
                self.send_error(400, "Expected a JSON command")
                return
            if self.path == "/api/servo":
                pulse_us = payload.get("pulse_us")
                if type(pulse_us) is not int or not SERVO_MIN_US <= pulse_us <= SERVO_MAX_US:
                    self.send_error(400, f"Expected an integer pulse from {SERVO_MIN_US} to {SERVO_MAX_US} microseconds")
                    return
                live = payload.get("live", False)
                if type(live) is not bool:
                    self.send_error(400, "Expected a boolean live flag")
                    return
                status = buffer.request_servo(pulse_us, live)
                body = json.dumps({"status": status}).encode()
                codes = {"ok": 200, "unavailable": 409, "busy": 409, "interrupted": 409,
                         "device_error": 502, "timeout": 504}
                self.respond(body, "application/json", codes[status])
                return
            commands = {"start": buffer.start, "finish": buffer.finish}
            action = payload.get("action")
            if action not in ("start", "finish"):
                self.send_error(400, "Expected a start or finish action")
                return
            commands[action]()
            self.respond(b"{}", "application/json")

        def respond(self, body, content_type, status=200):
            self.send_response(status)
            self.send_header("Content-Type", f"{content_type}; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Security-Policy", "default-src 'self'; frame-ancestors 'none'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def log_message(self, *_args):
            pass

    return DashboardHandler


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument("--port", metavar="DEVICE", help="MercuryBench serial device")
    source.add_argument("--simulate", action="store_true", help="loop a synthetic telemetry profile")
    parser.add_argument("--http-port", type=int, default=8765, help="localhost HTTP port")
    args = parser.parse_args()
    if not 0 <= args.http_port <= 65535:
        parser.error("--http-port must be between 0 and 65535")

    buffer = TelemetryBuffer(None if args.simulate else args.port or "/dev/cu.usbmodem83101")
    try:
        server = ThreadingHTTPServer(("127.0.0.1", args.http_port), dashboard_handler(buffer))
    except OSError as error:
        parser.exit(1, f"Cannot start the dashboard: {error}\n")
    with server:
        worker = Thread(target=read_source, args=(buffer,), daemon=True)
        worker.start()
        print(f"Mercury dashboard · http://127.0.0.1:{server.server_port}", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            buffer.finish()
            buffer.requests.put(None)
            worker.join(timeout=1)


if __name__ == "__main__":
    main()
