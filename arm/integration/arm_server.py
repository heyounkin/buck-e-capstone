from http.server import BaseHTTPRequestHandler, HTTPServer
import subprocess
import json

ARM_DIR = "/home/er/buck-e-capstone/arm"

class ArmHandler(BaseHTTPRequestHandler):

    def send_json(self, code, data):
        body = json.dumps(data).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/health":
            self.send_json(200, {"status": "READY", "mode": "FAKE"})
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/pickup":
            self.send_error(404)
            return

        # Only accept test requests from the base Pi.
        if self.client_address[0] != "172.30.30.59":
            self.send_json(403, {"status": "REJECTED"})
            return

        print("START_PICKUP received!", flush=True)

        try:
            result = subprocess.run(
                ["python3", "-u", "-m", "bucke_arm.full_cycle", "--fake"],
                cwd=ARM_DIR,
                capture_output=True,
                text=True,
                timeout=30
            )

            print(result.stdout, flush=True)

            if result.returncode == 0 and "Cycle completed." in result.stdout:
                self.send_json(200, {
                    "status": "COMPLETE",
                    "mode": "FAKE"
                })
            else:
                print(result.stderr, flush=True)
                self.send_json(500, {
                    "status": "FAILED",
                    "mode": "FAKE"
                })

        except Exception as error:
            print("ERROR:", error, flush=True)
            self.send_json(500, {
                "status": "FAILED",
                "mode": "FAKE"
            })

print("Buck-E arm simulation server running on port 5055")
HTTPServer(("0.0.0.0", 5055), ArmHandler).serve_forever()
