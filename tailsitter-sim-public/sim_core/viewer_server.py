#!/usr/bin/env python3
"""3D view. Receives states from jsbsim_bridge.py over UDP and serves http://localhost:8010
   viewer_server.py aircraft/<name>/generated"""
import http.server, os, queue, socket, sys, threading
ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "viewer")
AIRCRAFT = os.path.abspath(sys.argv[1])
clients, lock = set(), threading.Lock()
out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)


def receive():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind(("127.0.0.1", 9010))
    while True:
        d = s.recv(4096)
        with lock:
            for q in clients:
                try: q.put_nowait(d)
                except queue.Full: pass


class H(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map, ".js": "text/javascript"}

    def __init__(self, *a, **k): super().__init__(*a, directory=ROOT, **k)
    def log_message(self, *a): pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store"); super().end_headers()

    def do_POST(self):
        # keyboard commands for pilot.py; the custom header keeps other web pages out
        n = int(self.headers.get("Content-Length") or 0)
        ok = self.path == "/cmd" and self.headers.get("X-Tailsitter-Sim") == "1" and n < 1000
        if ok: out.sendto(self.rfile.read(n), ("127.0.0.1", 9011))
        self.send_response(204 if ok else 403); self.end_headers()

    def do_GET(self):
        if self.path in ("/mesh.json", "/mesh.bin"):
            d = open(AIRCRAFT + self.path, "rb").read()
            self.send_response(200); self.send_header("Content-Length", str(len(d))); self.end_headers(); self.wfile.write(d); return
        if self.path != "/stream": return super().do_GET()
        self.send_response(200); self.send_header("Content-Type", "text/event-stream"); self.end_headers()
        q = queue.Queue(300)
        with lock: clients.add(q)
        try:
            while True:
                try: self.wfile.write(b"data: " + q.get(timeout=5) + b"\n\n")
                except queue.Empty: self.wfile.write(b": waiting\n\n")
                self.wfile.flush()
        except OSError: pass
        finally:
            with lock: clients.discard(q)


threading.Thread(target=receive, daemon=True).start()
print("Viewer on http://localhost:8010", flush=True)
http.server.ThreadingHTTPServer(("127.0.0.1", 8010), H).serve_forever()
