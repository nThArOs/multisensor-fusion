import http.client
import json
import pathlib
import subprocess
import sys
import tempfile
import threading
import unittest

from helpers import payload

from perception_alerts import contract
from perception_alerts.platform_server import make_server
from perception_alerts.store import Store

JSON = {"Content-Type": "application/json"}
TOKEN = {**JSON, contract.TOKEN_HEADER: "secret"}
PACKAGE = pathlib.Path(__file__).parents[1]
STATUS = {"drone_id": "drone1", "position": None, "yaw": None, "detector": "ok",
          "sensors": {"camera": "ok", "pose": "absent"}, "pending_uploads": 0}


class ServerCase(unittest.TestCase):
    token = ""

    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = pathlib.Path(temporary.name)
        self.store = Store(self.path)
        self.server = make_server(self.store, port=0, token=self.token)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()
        self.addCleanup(self.server.server_close)
        self.addCleanup(self.server.shutdown)

    def request(self, method, path, body=None, headers=None):
        connection = http.client.HTTPConnection(*self.server.server_address, timeout=10)
        connection.request(method, path, body, headers or {})
        answer = connection.getresponse()
        data = answer.read()
        connection.close()
        return answer.status, data

    def send(self, message, headers=JSON, route="alerts"):
        body = message if isinstance(message, str) else json.dumps(message)
        return self.request("POST", f"/api/v1/{route}", body, headers)[0]

    def decide(self, headers=JSON, alert=1, body='{"decision": "confirmed"}'):
        return self.request("POST", f"/api/v1/alerts/{alert}/decision", body, headers)[0]


class PlatformTest(ServerCase):
    def setUp(self):
        super().setUp()
        self.assertEqual(self.send(payload()), 200)

    def test_get(self):
        status, page = self.request("GET", "/")
        self.assertEqual(status, 200)
        self.assertIn(b"Valider", page)
        self.assertNotIn(b"innerHTML", page)
        data = json.loads(self.request("GET", "/api/v1/alerts")[1])
        self.assertEqual(data["alerts"][0]["target"], "car")
        self.assertEqual(data["alerts"][0]["position"], {"x": 0.0, "y": 0.0, "z": 0.7})
        self.assertEqual(data["drones"], [])
        for kind in ("image?v=1", "frame"):
            status, image = self.request("GET", f"/api/v1/alerts/1/{kind}")
            self.assertEqual((status, image[:2]), (200, b"\xff\xd8"))
        self.assertEqual(self.request("GET", "/api/v1/map"), (200, b"[]"))
        # alerts.json garde la forme lue par eval_alerts.py.
        saved = json.loads((self.path / "alerts.json").read_text(encoding="utf-8"))["alerts"]
        self.assertEqual((saved[0]["target"], saved[0]["position"]), ("car", [0.0, 0.0, 0.7]))

    def test_unknown_position(self):
        self.assertEqual(self.send(payload(x=None)), 200)
        alert = self.store.alerts()[1]
        self.assertEqual((alert["position"], alert["position_source"]), (None, "none"))

    def test_upsert_is_idempotent_and_ignores_older_versions(self):
        newer = payload(frames=5)
        for _ in range(2):
            self.assertEqual(self.send(newer), 200)
        self.assertEqual(self.send({**newer, "sightings": 4, "score": 0.1}), 200)
        self.assertEqual(len(self.store.alerts()), 2)
        self.assertEqual(self.store.alerts()[1]["sightings"], 5)
        self.assertEqual(self.store.alerts()[1]["score"], 0.5)
        self.assertEqual(self.store.alerts()[1]["image_version"], 1)

    def test_invalid_fields_are_refused(self):
        good = payload()
        for field, value in (("drone_id", "../x"), ("uuid", "1"), ("target", "a/b"),
                             ("class_id", -1), ("score", 2), ("score", True), ("sightings", 0),
                             ("position", {"x": 1}), ("position", None), ("position_source", "gps"),
                             ("position", {"x": float("nan"), "y": 0, "z": 0}),
                             ("stamp", "now"), ("stamp", 10 ** 400), ("box", [1, 1, 1]),
                             ("crop", "???"), ("crop", "aGVsbG8="), ("crop", None),
                             ("frame", 3)):
            self.assertEqual(self.send({**good, field: value}), 400, (field, value))
        missing = dict(good)
        del missing["crop"]
        for body in (missing, "[1]", "{", "[" * 100_000):
            self.assertEqual(self.send(body), 400)
        self.assertEqual(self.send({**STATUS, "sensors": {"camera": "bof"}}, route="status"), 400)
        self.assertEqual(len(self.store.alerts()), 1)

    def test_size_limits(self):
        self.assertEqual(self.send(" " * (contract.MAX_ALERT_BODY + 1)), 413)
        self.assertEqual(self.send(" " * 5000, route="status"), 413)
        self.assertEqual(self.decide(body=" " * 2000), 413)

    def test_silent_drone_is_flagged(self):
        self.assertEqual(self.send(STATUS, route="status"), 200)
        drone = self.store.drones()[0]
        self.assertTrue(drone["online"])
        self.assertEqual(drone["sensors"]["pose"], "absent")
        self.store.offline_after_s = -1
        self.assertFalse(self.store.drones()[0]["online"])

    def test_unknown_paths_and_traversal(self):
        for path in ("/api/v1/alerts/9/image", "/api/v1/alerts/../alerts.json/image",
                     "/alerts.json", "/../alerts.json", "/api/v1/alerts/1%2F..%2F1/image",
                     "/api/alerts"):
            self.assertEqual(self.request("GET", path)[0], 404, path)

    def test_cross_site_requests_refused(self):
        for send in (self.decide, lambda h: self.send(payload(), h)):
            self.assertEqual(send({"Content-Type": "text/plain"}), 415)
            self.assertEqual(send({}), 415)
            self.assertEqual(send({**JSON, "Origin": "http://evil.example"}), 403)
            self.assertEqual(send({**JSON, "Origin": "null"}), 403)
            self.assertEqual(send({**JSON, "Host": "evil.example"}), 403)
        self.assertEqual(
            self.request("GET", "/api/v1/alerts", headers={"Host": "evil.example"})[0], 403)
        self.assertEqual([a["status"] for a in self.store.alerts()], ["pending"])

    def test_decision_persisted_and_never_reopened(self):
        self.assertEqual(self.decide(body="{}"), 400)
        self.assertEqual(self.decide(body="[1]"), 400)
        self.assertEqual(self.decide(body='{"decision": "maybe"}'), 400)
        self.assertEqual(self.decide(alert=9), 404)
        origin = f"http://127.0.0.1:{self.server.server_address[1]}"
        self.assertEqual(self.decide({**JSON, "Origin": origin}), 200)
        self.assertEqual(self.decide(), 409)
        first = self.store.alerts()[0]
        same = {**payload(frames=9, score=0.99), "uuid": first["uuid"]}
        self.assertEqual(self.send(same), 200)
        reloaded = Store(self.path).alerts()
        self.assertEqual((reloaded[0]["status"], reloaded[0]["sightings"], reloaded[0]["score"]),
                         ("confirmed", 3, 0.5))
        self.assertEqual(list(self.path.rglob("*.tmp")), [])

    def test_feedback(self):
        self.assertEqual(self.send(payload(x=20.0)), 200)
        self.store.decide(1, "confirmed")
        self.store.decide(2, "rejected")
        for decision, label in (("confirmed", "0 0.500000 0.500000 0.400000 0.400000\n"),
                                ("rejected", "")):
            folder = self.path / "feedback" / decision / "car"
            self.assertEqual(len(list(folder.glob("*.jpg"))), 1)
            self.assertEqual(next(folder.glob("*.txt")).read_text(), label)


class TokenTest(ServerCase):
    token = "secret"

    def test_drone_routes_require_the_token(self):
        for message, route in ((payload(), "alerts"), (STATUS, "status")):
            self.assertEqual(self.send(message, route=route), 401)
            self.assertEqual(self.send(message, {**JSON, contract.TOKEN_HEADER: "faux"}, route),
                             401)
            self.assertEqual(self.send(message, TOKEN, route), 200)
        self.assertEqual(self.request("GET", "/api/v1/alerts")[0], 200)  # opérateur


class ExposureTest(unittest.TestCase):
    def test_refuses_to_listen_beyond_loopback_without_token(self):
        for host in ("0.0.0.0", "", "192.168.0.10"):
            with self.assertRaisesRegex(ValueError, "jeton"):
                make_server(None, host=host, port=0)

    def test_runs_as_a_module_without_ros(self):
        code = ("import sys, perception_alerts.platform_server; "
                "assert not {'rclpy', 'cv2', 'numpy', 'yaml'} & set(sys.modules)")
        subprocess.run([sys.executable, "-c", code], cwd=PACKAGE, check=True)
        with tempfile.TemporaryDirectory() as directory:
            run = subprocess.run(
                [sys.executable, "-m", "perception_alerts.platform_server", "--host", "0.0.0.0",
                 "--output-dir", directory, "--token", ""], cwd=PACKAGE, capture_output=True,
                timeout=30)
        self.assertNotEqual(run.returncode, 0)
        self.assertNotIn(b"Traceback", run.stderr)


if __name__ == "__main__":
    unittest.main()
