#!/usr/bin/env python3
"""Live camera feed from Reachy Mini, straight from libcamera via GStreamer.

Runs on the robot and serves an MJPEG stream you can watch in any browser:

    /venvs/apps_venv/bin/python stream.py   # then open http://reachy-mini.local:8081
    /venvs/apps_venv/bin/python stream.py --size 1920x1080 --port 8081

Uses libcamerasrc, the same camera path the daemon uses, so it works with
Pollen's own libcamera build (Picamera2's apt bindings don't match it).
The apps venv already has the GStreamer Python bindings (gi).

No daemon involved: stop it first (sudo systemctl stop reachy-mini-daemon),
since only one program can hold the camera.
"""

import argparse
import io
import logging
import socketserver
from http import server
from threading import Condition

import gi

gi.require_version("Gst", "1.0")
from gi.repository import Gst  # noqa: E402

PAGE = """<html><head><title>Reachy camera</title>
<style>body{margin:0;background:#111;display:flex;justify-content:center;align-items:center;height:100vh}
img{max-width:100%;max-height:100%}</style></head>
<body><img src="/stream.mjpg"></body></html>"""


class FrameBuffer(io.BufferedIOBase):
    """The encoder writes one JPEG per frame here; HTTP clients wait for the next one."""

    def __init__(self):
        self.frame = None
        self.condition = Condition()

    def write(self, buf):
        with self.condition:
            self.frame = buf
            self.condition.notify_all()


class Handler(server.BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/":
            body = PAGE.encode()
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/stream.mjpg":
            self.send_response(200)
            self.send_header("Cache-Control", "no-cache, private")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=FRAME")
            self.end_headers()
            try:
                while True:
                    with frames.condition:
                        frames.condition.wait()
                        frame = frames.frame
                    self.wfile.write(b"--FRAME\r\nContent-Type: image/jpeg\r\n")
                    self.wfile.write(f"Content-Length: {len(frame)}\r\n\r\n".encode())
                    self.wfile.write(frame + b"\r\n")
            except (BrokenPipeError, ConnectionResetError):
                logging.info("Viewer %s disconnected", self.client_address[0])
        elif self.path == "/snapshot.jpg":
            with frames.condition:
                frames.condition.wait()
                frame = frames.frame
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(frame)))
            self.end_headers()
            self.wfile.write(frame)
        else:
            self.send_error(404)

    def log_message(self, fmt, *args):
        pass  # keep the terminal quiet


class Server(socketserver.ThreadingMixIn, server.HTTPServer):
    allow_reuse_address = True
    daemon_threads = True


frames = FrameBuffer()

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--size", default="1280x720", help="WIDTHxHEIGHT")
    ap.add_argument("--port", type=int, default=8081)
    args = ap.parse_args()
    width, height = map(int, args.size.lower().split("x"))
    logging.basicConfig(level=logging.INFO, format="%(message)s")

    Gst.init(None)
    # Hardware JPEG encoder if this image has it, software otherwise.
    encoder = "v4l2jpegenc" if Gst.ElementFactory.find("v4l2jpegenc") else "jpegenc quality=80"
    pipeline = Gst.parse_launch(
        "libcamerasrc ! "
        f"video/x-raw,width={width},height={height},framerate=30/1 ! "
        f"videoconvert ! queue max-size-buffers=2 leaky=downstream ! {encoder} ! "
        "appsink name=sink emit-signals=true max-buffers=2 drop=true sync=false"
    )

    def on_sample(sink):
        buf = sink.emit("pull-sample").get_buffer()
        ok, info = buf.map(Gst.MapFlags.READ)
        if ok:
            frames.write(bytes(info.data))
            buf.unmap(info)
        return Gst.FlowReturn.OK

    pipeline.get_by_name("sink").connect("new-sample", on_sample)
    try:
        if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
            raise SystemExit("Couldn't start the camera. Is the daemon (or rpicam) still running?")
        logging.info("Streaming %dx%d with %s on http://<robot>:%d  (Ctrl-C to stop)",
                     width, height, encoder.split()[0], args.port)
        Server(("", args.port), Handler).serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        pipeline.set_state(Gst.State.NULL)
