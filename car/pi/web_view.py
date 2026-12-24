"""A tiny web page that shows the newest camera picture as live video.

    web_view.start(8080)      once, at the start
    web_view.show(frame)      for every picture

It runs in its own thread and only sends about 10 pictures a second, so it
never holds up the lane detection. Open http://<pi address>:8080 in a browser.
"""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2

PAGE = b"""<html><head><title>Car camera</title></head>
<body style="background:#222;color:#eee;font-family:sans-serif;text-align:center">
<h3>Car camera (green = lines found, yellow = lane centre)</h3>
<img src="/stream" style="width:90%;max-width:960px">
</body></html>"""

newest = None               # The newest picture, shared with the web server


def show(frame):
    global newest
    newest = frame.copy()


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "text/html")
            self.end_headers()
            self.wfile.write(PAGE)
            return
        # A stream of JPEG pictures, which every browser shows as live video
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                if newest is not None:
                    jpeg = cv2.imencode(".jpg", newest, [cv2.IMWRITE_JPEG_QUALITY, 70])[1]
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                                     + jpeg.tobytes() + b"\r\n")
                time.sleep(0.1)
        except (BrokenPipeError, ConnectionResetError):
            pass                     # The browser tab was closed

    def log_message(self, *args):
        pass                         # Keep the terminal quiet


def start(port):
    """Start the web page in the background. Returns False if the port is taken."""
    try:
        server = ThreadingHTTPServer(("", port), Handler)
    except OSError:
        return False
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, daemon=True).start()
    return True
