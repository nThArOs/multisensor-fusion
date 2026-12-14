"""Vraie liaison HTTP : boîte d'envoi du drone vers la plateforme."""
import pathlib
import socket
import tempfile
import threading
import time
import unittest

from helpers import payload

from perception_alerts.platform_server import make_server
from perception_alerts.store import Store
from perception_alerts.uplink import Outbox, Uplink


def free_port():
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


class LinkTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.path = pathlib.Path(temporary.name)
        self.port = free_port()
        self.messages = []

    def platform(self, token="secret"):
        store = Store(self.path / "platform")
        server = make_server(store, port=self.port, token=token)
        threading.Thread(target=server.serve_forever, daemon=True).start()
        self.addCleanup(server.server_close)
        self.addCleanup(server.shutdown)
        return store

    def drone(self, name="drone1", token="secret"):
        uplink = Uplink(f"http://127.0.0.1:{self.port}", token, self.path / name,
                        log=self.messages.append, backoff_s=(0.05, 0.2))
        uplink.start()
        self.addCleanup(uplink.close)
        return uplink

    def wait(self, condition):
        deadline = time.monotonic() + 20
        while not condition():
            self.assertLess(time.monotonic(), deadline, self.messages)
            time.sleep(0.02)

    def test_outage_restart_and_recovery(self):
        first = self.drone()
        message = payload()
        started = time.monotonic()
        first.send_alert(message)
        self.assertLess(time.monotonic() - started, 1.0)  # ne bloque pas l'appelant
        self.wait(lambda: self.messages)  # plateforme injoignable, signalé
        first.close()
        self.assertEqual(len(first.outbox), 1)

        second = self.drone()  # le drone redémarre, la plateforme est toujours absente
        second.send_alert(payload(x=30.0))
        store = self.platform()
        self.wait(lambda: len(second.outbox) == 0)
        self.assertEqual([a["uuid"] for a in store.alerts()][0], message["uuid"])
        self.assertEqual(len(store.alerts()), 2)

    def test_duplicates_two_drones_and_decision_preserved(self):
        store = self.platform()
        one, two = self.drone("drone1"), self.drone("drone2")
        first, other = payload("drone1"), payload("drone2")
        # Même uuid chez deux drones : deux alertes distinctes.
        other["uuid"] = first["uuid"]
        for _ in range(2):  # livraison en double
            one.send_alert(first)
            self.wait(lambda: len(one.outbox) == 0)
        two.send_alert(other)
        self.wait(lambda: len(two.outbox) == 0)
        self.assertEqual([a["drone_id"] for a in store.alerts()], ["drone1", "drone2"])

        store.decide(1, "rejected")
        one.send_alert({**first, "sightings": 40, "score": 0.9})
        self.wait(lambda: len(one.outbox) == 0)
        alert = store.alerts()[0]
        self.assertEqual((alert["status"], alert["sightings"]), ("rejected", 3))

        one.set_status({"drone_id": "drone1", "position": None, "yaw": None, "sensors": {},
                        "detector": "absent", "pending_uploads": 0})
        self.wait(lambda: store.drones())

    def test_wrong_token_keeps_alerts(self):
        store = self.platform()
        uplink = self.drone(token="faux")
        uplink.send_alert(payload())
        self.wait(lambda: any("jeton" in m for m in self.messages))
        self.assertEqual((len(uplink.outbox), store.alerts()), (1, []))

    def test_refused_payload_does_not_block_the_queue(self):
        store = self.platform()
        uplink = self.drone()
        uplink.send_alert({**payload(), "score": 7})
        uplink.send_alert(payload(x=30.0))
        self.wait(lambda: len(uplink.outbox) == 0)
        self.assertEqual(len(store.alerts()), 1)


class OutboxTest(unittest.TestCase):
    def test_coalesced_and_bounded(self):
        with tempfile.TemporaryDirectory() as directory:
            box = Outbox(directory, max_items=3, max_bytes=100, log=lambda text: None)
            box.put("a", b"1")
            box.put("b", b"2")
            path, data = box.oldest()
            box.put("a", b"3")  # remplacée pendant son envoi : passe en fin de file
            box.done(path, data)
            self.assertEqual(box.oldest()[1], b"2")
            self.assertEqual(len(box), 2)
            box.done(*box.oldest())
            self.assertEqual(box.oldest()[1], b"3")
            box.done(*box.oldest())
            box.put("a", b"1")
            box.put("b", b"2")
            box.put("c", b"4")
            box.put("d", b"5")
            self.assertEqual((len(box), box.oldest()[1]), (3, b"2"))  # « a » abandonnée
            box.put("e", b"x" * 99)
            self.assertEqual(len(box), 2)

    def test_leftovers_and_foreign_files(self):
        with tempfile.TemporaryDirectory() as directory:
            path = pathlib.Path(directory)
            (path / "000000000000_a.json.tmp").write_bytes(b"coupe")
            (path / "notes.json").write_bytes(b"{}")
            box = Outbox(directory)
            box.put("b", b"1")
            self.assertEqual((len(box), box.oldest()[1]), (1, b"1"))
            self.assertEqual(list(path.glob("*.tmp")), [])

    def test_bad_url(self):
        with tempfile.TemporaryDirectory() as directory:
            with self.assertRaises(ValueError):
                Uplink("127.0.0.1:8080", "", directory)


if __name__ == "__main__":
    unittest.main()
