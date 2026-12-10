#!/usr/bin/env python3
"""QNX DriveSafe SDV Host Cockpit Server — proxies QNX 8.0 target :9200 to :8888."""

import http.server
import os
import urllib.request
import urllib.parse

HOST = "127.0.0.1"
PORT = 8888
QNX_TARGET_URL = os.environ.get("QNX_TARGET_URL", "http://127.0.0.1:9200")
BASE_DIR = os.path.dirname(os.path.abspath(__file__))


class DriveSafeHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, format, *args):
        pass

    def _proxy(self, path: str):
        try:
            with urllib.request.urlopen(f"{QNX_TARGET_URL}{path}", timeout=2.0) as resp:
                data = resp.read()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
        except Exception as exc:
            err = f'{{"error":"QNX DriveSafe unreachable","detail":"{str(exc).replace(chr(34), chr(39))}"}}'.encode()
            self.send_response(502)
            self.send_header("Content-Type", "application/json")
            self.end_headers()
            self.wfile.write(err)

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path == "/api/sdv":
            self._proxy("/")
            return

        if parsed.path == "/api/cmd":
            qs = urllib.parse.parse_qs(parsed.query)
            act = qs.get("action", ["cruise"])[0]
            if act not in ("obstacle", "fault", "cruise"):
                act = "cruise"
            self._proxy(f"/cmd?action={act}")
            return

        if parsed.path in ("/", "/index.html"):
            with open(os.path.join(BASE_DIR, "index.html"), "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.end_headers()
            self.wfile.write(body)
            return

        self.send_response(404)
        self.end_headers()


if __name__ == "__main__":
    srv = http.server.ThreadingHTTPServer((HOST, PORT), DriveSafeHandler)
    print(f"QNX DriveSafe SDV Cockpit on http://{HOST}:{PORT} -> {QNX_TARGET_URL}")
    srv.serve_forever()
