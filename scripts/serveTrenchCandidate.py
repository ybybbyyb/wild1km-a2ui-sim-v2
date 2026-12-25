#!/usr/bin/env python3
"""
Standalone HTTP preview server for A2UI-Solid-Trench-Candidate.
Serves dist/ strictly on 127.0.0.1 starting at port 5394 (fallback 5394..5404)
so the official port 5294 service remains untouched, and NEVER opens a desktop browser.
"""

from __future__ import annotations

import functools
import http.server
import pathlib
import socketserver
import sys

ROOT = pathlib.Path(__file__).resolve().parent.parent
DIST_DIR = ROOT / "dist"
HOST = "127.0.0.1"
PORT_RANGE = range(5394, 5405)


class TrenchCandidateHandler(http.server.SimpleHTTPRequestHandler):
    def end_headers(self) -> None:
        self.send_header("X-Kosmo", "A2UI-Solid-Trench-Candidate")
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def log_message(self, format: str, *args: object) -> None:
        sys.stderr.write(f"[trench-preview] {self.address_string()} - {format % args}\n")


def main() -> int:
    if not DIST_DIR.is_dir() or not (DIST_DIR / "trench_candidate.html").is_file():
        sys.stderr.write(
            "Missing dist/trench_candidate.html. Run `npm run build` first.\n"
        )
        return 1

    handler = functools.partial(TrenchCandidateHandler, directory=str(DIST_DIR))
    socketserver.TCPServer.allow_reuse_address = True

    httpd = None
    bound_port = None
    for port in PORT_RANGE:
        try:
            httpd = socketserver.TCPServer((HOST, port), handler)
            bound_port = port
            break
        except OSError:
            continue

    if httpd is None or bound_port is None:
        sys.stderr.write("No free port available in 5394..5404 on 127.0.0.1\n")
        return 1

    url = f"http://{HOST}:{bound_port}/trench_candidate.html"
    print(f"Serving dist/ for A2UI-Solid trench candidate (non-desktop, Ctrl+C to stop):")
    print(f"  {url}")
    sys.stdout.flush()

    try:
      httpd.serve_forever()
    except KeyboardInterrupt:
      pass
    finally:
      httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
