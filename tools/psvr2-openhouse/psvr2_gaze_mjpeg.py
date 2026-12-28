#!/usr/bin/env python3
"""Loopback-only MJPEG bridge from Monado's PSVR2GZ0 shared eye-camera file."""
import io, os, struct, sys, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
from PIL import Image

GAZE_PATH = os.environ.get("PSVR2_GAZE_SHARE_PATH", f"/run/user/{os.getuid()}/psvr2-gaze.bin")
PORT = int(os.environ.get("PSVR2_GAZE_MJPEG_PORT", "8788"))
HDR_FMT = "<8sIIIIIIQQ16s"
HDR_SIZE = struct.calcsize(HDR_FMT)
assert HDR_SIZE == 64


def read_frame():
    fd = os.open(GAZE_PATH, os.O_RDONLY | os.O_NOFOLLOW | os.O_CLOEXEC)
    try:
        for _ in range(5):
            raw = os.pread(fd, HDR_SIZE + 80256, 0)
            if len(raw) < HDR_SIZE:
                return None
            magic, ver, hsz, w, h, fsz, pix_off, seq1, ts_ns, _ = struct.unpack(HDR_FMT, raw[:HDR_SIZE])
            if magic != b"PSVR2GZ0" or ver != 1 or hsz != 64 or (seq1 & 1):
                time.sleep(0.001)
                continue
            start = hsz + pix_off
            end = start + w * h
            if end > len(raw):
                return None
            # Re-read sequence to ensure tear-free seqlock snapshot
            seq2 = struct.unpack_from("<Q", os.pread(fd, 8, 32), 0)[0]
            if seq2 != seq1:
                continue
            arr = np.frombuffer(raw[start:end], dtype=np.uint8).reshape((h, w))
            return seq1, arr
        return None
    finally:
        os.close(fd)


def encode_jpeg(arr, crop):
    w = arr.shape[1]
    if crop == "left":
        view = arr[:, : w // 2]
    elif crop == "right":
        view = arr[:, w // 2 :]
    else:
        view = arr
    # Encode as RGB (yuvj420p) for broad OpenCvSharp/FFmpeg/IPCameraCapture compatibility.
    rgb = np.repeat(view[:, :, None], 3, axis=2)
    buf = io.BytesIO()
    Image.fromarray(rgb, mode="RGB").save(buf, format="JPEG", quality=85)
    return buf.getvalue()


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        print(f"[mjpeg] {self.client_address[0]} - {fmt % args}", flush=True)

    def do_GET(self):
        if self.path == "/health":
            res = read_frame()
            if res is None:
                self.send_response(503)
                self.end_headers()
                self.wfile.write(b"no frame\n")
            else:
                seq, arr = res
                body = f"ok seq={seq} shape={arr.shape[1]}x{arr.shape[0]}\n".encode()
                self.send_response(200)
                self.send_header("Content-Type", "text/plain")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            return

        if self.path in ("/left.jpg", "/right.jpg", "/full.jpg"):
            crop = self.path[1:-4]
            res = read_frame()
            if res is None:
                self.send_response(503)
                self.end_headers()
                return
            _, arr = res
            jpg = encode_jpeg(arr, crop)
            self.send_response(200)
            self.send_header("Content-Type", "image/jpeg")
            self.send_header("Content-Length", str(len(jpg)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(jpg)
            return

        if self.path not in ("/left.mjpg", "/right.mjpg", "/full.mjpg"):
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(
                b"<h3>PSVR2 Gaze MJPEG (127.0.0.1 only)</h3>"
                b"<ul><li><a href=/left.mjpg>/left.mjpg</a> (200x200 RGB)</li>"
                b"<li><a href=/right.mjpg>/right.mjpg</a> (200x200 RGB)</li>"
                b"<li><a href=/full.mjpg>/full.mjpg</a> (400x200 RGB)</li>"
                b"<li><a href=/health>/health</a></li></ul>"
            )
            return

        crop = self.path[1:-5]  # left, right, full
        ua = self.headers.get("User-Agent", "-")
        print(f"[mjpeg] OPEN {self.path} from {self.client_address[0]} UA={ua}", flush=True)
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.send_header("Expires", "0")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        last_seq = -1
        sent = 0
        try:
            while True:
                res = read_frame()
                if res is not None:
                    seq, arr = res
                    if seq != last_seq:
                        last_seq = seq
                        jpg = encode_jpeg(arr, crop)
                        self.wfile.write(
                            b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                            + str(len(jpg)).encode()
                            + b"\r\n\r\n"
                            + jpg
                            + b"\r\n"
                        )
                        self.wfile.flush()
                        sent += 1
                        continue
                time.sleep(0.008)
        except (BrokenPipeError, ConnectionResetError):
            print(f"[mjpeg] CLOSE {self.path} sent={sent} frames", flush=True)
            return


if __name__ == "__main__":
    srv = ThreadingHTTPServer(("127.0.0.1", PORT), Handler)
    print(f"Serving PSVR2 gaze MJPEG on http://127.0.0.1:{PORT}/ (from {GAZE_PATH})", flush=True)
    srv.serve_forever()
