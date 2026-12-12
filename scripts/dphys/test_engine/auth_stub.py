# SPDX-FileCopyrightText: masterkiga
# SPDX-License-Identifier: MIT
"""Test-only stand-in for the Customers session API, bound to 127.0.0.1.

GET /api/session with the one test bearer token (read from a file) answers as
the service account named on the command line; every other request is 401/404.
It exists so a private, non-production AARNN web UI can authorise the Webots
controller's simulation ingress exactly as production does (role
service_account + ingress allow-list + exact brain grant).
"""
import json, sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

port, token_file, principal = int(sys.argv[1]), sys.argv[2], sys.argv[3]
token = open(token_file).read().strip()
hits = {"ok": 0, "denied": 0}


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body):
        data = json.dumps(body).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        auth = self.headers.get("Authorization", "")
        if self.path.split("?")[0] != "/api/session":
            return self._send(404, {"error": "not found"})
        if auth != "Bearer " + token:
            hits["denied"] += 1
            return self._send(401, {"authenticated": False})
        hits["ok"] += 1
        if hits["ok"] in (1, 10, 100, 1000):
            print(f"session ok count={hits['ok']} denied={hits['denied']}", flush=True)
        self._send(200, {"authenticated": True, "user": principal, "role": "service_account",
                         "groups": [], "is_admin": False,
                         "service_access": {"aarnn": "use"}})

    def do_POST(self):
        self._send(404, {"error": "not found"})


print(f"auth stub on 127.0.0.1:{port} principal={principal}", flush=True)
ThreadingHTTPServer(("127.0.0.1", port), H).serve_forever()
