from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import subprocess
import threading
import time

ARM_DIR = "/home/er/buck-e-capstone/arm"
BASE_IP = "172.30.30.59"
PORT = 5055

# Start in FAKE mode. REAL mode requires a server restart
# and a fresh one-time authorization on the arm Pi.
MODE = os.environ.get("BUCKE_MODE", "FAKE").upper()
if MODE not in ("FAKE", "REAL"):
    raise SystemExit("BUCKE_MODE must be FAKE or REAL")

ARM_AUTH = "/tmp/bucke-arm-enable-once"
LOG = "/home/er/bucke-communication/last_run.log"

lock = threading.Lock()
state = {
    "status": "IDLE",
    "mode": MODE,
    "returncode": None
}

def execute_cycle():
    command = [
        "/usr/bin/python3", "-u", "-m",
        "bucke_arm_test3.mounted_cycle",
        "--execute" if MODE == "REAL" else "--fake"
    ]

    try:
        print("Starting:", " ".join(command), flush=True)

        with open(LOG, "w") as output:
            result = subprocess.run(
                command,
                cwd=ARM_DIR,
                stdout=output,
                stderr=subprocess.STDOUT
            )

        with open(LOG) as output:
            text = output.read()

        print(text, flush=True)

        successful = (
            result.returncode == 0
            and "Cycle completed." in text
        )

        with lock:
            state["status"] = "COMPLETE" if successful else "FAILED"
            state["returncode"] = result.returncode

    except Exception as error:
        print("ARM ERROR:", error, flush=True)
        with lock:
            state["status"] = "FAILED"
            state["returncode"] = -1

class Handler(BaseHTTPRequestHandler):

    def send_json(self, code, data):
        body = json.dumps(data).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/health":
            self.send_json(200, {
                "server": "ONLINE",
                "mode": MODE
            })
        elif self.path == "/status":
            if self.client_address[0] != BASE_IP:
                self.send_json(403, {"error": "FORBIDDEN"})
                return
            with lock:
                self.send_json(200, dict(state))
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/pickup":
            self.send_error(404)
            return

        if self.client_address[0] != BASE_IP:
            self.send_json(403, {"error": "FORBIDDEN"})
            return

        with lock:
            if state["status"] != "IDLE":
                self.send_json(409, {
                    "error": "ATTEMPT_ALREADY_STARTED",
                    "status": state["status"]
                })
                return

            if MODE == "REAL":
                try:
                    age = time.time() - os.path.getmtime(ARM_AUTH)
                    if age < 0 or age > 60:
                        raise RuntimeError("Authorization expired")
                    os.remove(ARM_AUTH)
                except (OSError, RuntimeError):
                    self.send_json(403, {
                        "error": "LOCAL_ARM_AUTHORIZATION_REQUIRED"
                    })
                    return

            state["status"] = "RUNNING"

        threading.Thread(
            target=execute_cycle,
            daemon=True
        ).start()

        self.send_json(202, {
            "status": "RUNNING",
            "mode": MODE
        })

print("Buck-E arm server:", MODE, "mode", flush=True)
print("Listening on port", PORT, flush=True)

ThreadingHTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
