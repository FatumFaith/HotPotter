#!/usr/bin/env python3
"""Gemini 305 MJPEG viewer; capture runs in a separate Orbbec SDK process."""
import argparse
import json
import logging
from pathlib import Path
import signal
import struct
import subprocess
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlsplit

ROOT = Path(__file__).resolve().parent
LOG = logging.getLogger("hotpotter")


def read_exact(stream, size):
    chunks = bytearray()
    while len(chunks) < size:
        chunk = stream.read(size - len(chunks))
        if not chunk:
            raise EOFError("Capture stream closed")
        chunks.extend(chunk)
    return bytes(chunks)


class Camera:
    def __init__(self):
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.frame = None
        self.frame_id = 0
        self.received = 0
        self.error = "正在连接相机"
        self.process = None
        self.write_lock = threading.Lock()
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        while not self.stop.is_set():
            process = None
            try:
                process = subprocess.Popen([str(ROOT / "build/camera_capture")],
                                           stdout=subprocess.PIPE, stdin=subprocess.PIPE)
                self.process = process
                while not self.stop.is_set():
                    lengths = struct.unpack("<4I", read_exact(process.stdout, 16))
                    if not 0 < lengths[0] < 65536 or any(n > 8_000_000 for n in lengths):
                        raise ValueError("Invalid capture packet")
                    metadata, color, depth, raw = [read_exact(process.stdout, n) for n in lengths]
                    metadata = json.loads(metadata)
                    if len(raw) != metadata["width"] * metadata["height"] * 2:
                        raise ValueError("Invalid depth frame size")
                    with self.condition:
                        self.frame = (metadata, color, depth, raw)
                        self.frame_id += 1
                        self.received = time.monotonic()
                        self.error = ""
                        self.condition.notify_all()
            except (OSError, EOFError, ValueError) as error:
                if not self.stop.is_set():
                    LOG.warning("Capture interrupted: %s; retrying", error)
                with self.condition:
                    self.error = "相机连接中断，正在重连"
                    self.received = 0
                    self.condition.notify_all()
            finally:
                if process:
                    if process.poll() is None:
                        process.terminate()
                        try:
                            process.wait(timeout=4)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.wait()
                    process.stdout.close()
                    if process.stdin:
                        try:
                            process.stdin.close()
                        except OSError:
                            pass
                self.process = None
            self.stop.wait(2)

    def send_command(self, line):
        """把一条参数指令写进采集进程的 stdin；进程不在就返回 False。"""
        process = self.process
        if not process or process.stdin is None or process.poll() is not None:
            return False
        try:
            with self.write_lock:
                process.stdin.write((line + "\n").encode())
                process.stdin.flush()
            return True
        except (OSError, ValueError):
            return False

    def camera_params(self):
        with self.condition:
            meta = self.frame[0] if self.frame else {}
        return meta.get("camera", {})

    def status(self):
        with self.condition:
            age = (time.monotonic() - self.received) * 1000 if self.received else None
            result = dict(self.frame[0]) if self.frame else {}
            result.update(connected=age is not None and age < 2000,
                          frame_age_ms=round(age) if age is not None else None,
                          error=self.error, total_frames=self.frame_id)
            return result

    def close(self):
        self.stop.set()
        if self.process and self.process.poll() is None:
            self.process.terminate()
        with self.condition:
            self.condition.notify_all()
        self.thread.join(timeout=6)


class Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *args):
        pass

    def send_bytes(self, content, content_type, status=200):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(content)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(content)

    def send_json(self, data, status=200):
        self.send_bytes(json.dumps(data, ensure_ascii=False).encode(), "application/json; charset=utf-8", status)

    def do_GET(self):
        try:
            self.handle_get()
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass

    def handle_get(self):
        camera = self.server.camera
        url = urlsplit(self.path)
        if url.path in ("/", "/index.html"):
            self.send_bytes((ROOT / "web/index.html").read_bytes(), "text/html; charset=utf-8")
        elif url.path == "/api/status":
            self.send_json(camera.status())
        elif url.path == "/api/depth":
            query = parse_qs(url.query)
            try:
                x, y = float(query.get("x", ["0.5"])[0]), float(query.get("y", ["0.5"])[0])
                if not (0 <= x <= 1 and 0 <= y <= 1):
                    raise ValueError()
            except ValueError:
                self.send_json({"error": "x and y must be between 0 and 1"}, 400)
                return
            with camera.condition:
                frame, received = camera.frame, camera.received
            if frame is None or not received or time.monotonic() - received > 2:
                self.send_json({"error": "Camera not streaming"}, 503)
                return
            meta, _, _, raw = frame
            px, py = min(int(x * meta["width"]), meta["width"] - 1), min(int(y * meta["height"]), meta["height"] - 1)
            value = struct.unpack_from("<H", raw, (py * meta["width"] + px) * 2)[0]
            # 0 表示无回波；0xFFFF 是超出量程的哨兵值，两者都不是真实距离
            valid = value not in (0, 0xFFFF)
            self.send_json({"x": px, "y": py,
                            "distance_mm": round(value * meta["depth_scale_mm"], 1) if valid else None,
                            "sequence": meta["sequence"]})
        elif url.path == "/api/camera":
            query = parse_qs(url.query)
            if not query:
                self.send_json(camera.camera_params())
                return
            sent = []
            for key in ("auto_exposure", "auto_wb"):
                if key in query:
                    value = query[key][0].strip().lower()
                    if value not in ("on", "off", "1", "0"):
                        self.send_json({"error": f"{key} must be on/off"}, 400)
                        return
                    if camera.send_command(f"{key} {'on' if value in ('on', '1') else 'off'}"):
                        sent.append(key)
            for key in ("exposure", "gain", "wb"):
                if key in query:
                    try:
                        value = int(float(query[key][0]))
                    except ValueError:
                        self.send_json({"error": f"{key} must be a number"}, 400)
                        return
                    if camera.send_command(f"{key} {value}"):
                        sent.append(key)
            self.send_json({"ok": bool(sent), "applied": sent})
        elif url.path in ("/snapshot/color.jpg", "/snapshot/depth.jpg"):
            with camera.condition:
                frame = camera.frame
            if not frame or not camera.status()["connected"]:
                self.send_json({"error": "Camera not streaming"}, 503)
                return
            self.send_bytes(frame[1 if "color" in url.path else 2], "image/jpeg")
        elif url.path in ("/stream/color", "/stream/depth"):
            index = 1 if url.path.endswith("color") else 2
            self.connection.settimeout(5)
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "close")
            self.end_headers()
            last = 0
            while not camera.stop.is_set():
                with camera.condition:
                    camera.condition.wait_for(lambda: camera.frame_id != last or camera.stop.is_set(), timeout=2)
                    if camera.stop.is_set():
                        break
                    if not camera.frame or camera.frame_id == last:
                        continue
                    last, frame = camera.frame_id, camera.frame
                    if not camera.received:
                        continue
                    jpeg = frame[index]
                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + str(len(jpeg)).encode() + b"\r\n\r\n" + jpeg + b"\r\n")
                self.wfile.flush()
            self.close_connection = True
        else:
            self.send_json({"error": "Not found"}, 404)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8765)
    args = parser.parse_args()
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(message)s")
    camera = Camera()
    server = ThreadingHTTPServer((args.host, args.port), Handler)
    server.daemon_threads = True
    server.camera = camera
    camera.thread.start()
    def shutdown(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    LOG.info("Viewer at http://%s:%s", args.host, args.port)
    try:
        server.serve_forever()
    finally:
        camera.close()
        server.server_close()


if __name__ == "__main__":
    main()
