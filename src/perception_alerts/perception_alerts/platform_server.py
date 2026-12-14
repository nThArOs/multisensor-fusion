"""Plateforme de contrôle : reçoit les alertes des drones et les fait valider sur une page web.

Sans ROS : python3 -m perception_alerts.platform_server

Les routes des drones exigent le jeton partagé dès qu'un jeton est configuré, et le serveur refuse
d'écouter au-delà de la machine locale sans jeton. La page et les routes de l'opérateur n'ont pas
d'authentification. Les POST sont protégés contre les requêtes venues d'un autre site.
"""
import argparse
import hmac
import json
import os
import pathlib
import re
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from perception_alerts import contract
from perception_alerts.store import Store
from perception_alerts.worldmap import load_map

PAGE = pathlib.Path(__file__).with_name("index.html")
LOOPBACK = ("127.0.0.1", "localhost")
TOKEN_VARIABLE = "MSF_ALERTS_TOKEN"
MAX_DRAIN = 8 * 1024 * 1024  # au-delà, la connexion est coupée sans lire le corps refusé
IMAGE = re.compile(r"/api/v1/alerts/([0-9]{1,9})/(image|frame)")
DECISION = re.compile(r"/api/v1/alerts/([0-9]{1,9})/decision")
DRONE_ROUTES = {
    contract.API + "/alerts": contract.MAX_ALERT_BODY,
    contract.API + "/status": contract.MAX_STATUS_BODY,
}
CSP = ("default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'; "
       "img-src 'self'; connect-src 'self'; base-uri 'none'; form-action 'none'; "
       "frame-ancestors 'none'")


class Handler(BaseHTTPRequestHandler):
    timeout = 10  # s : un client muet ne garde pas son fil indéfiniment

    def log_message(self, *args):
        pass  # la page interroge en boucle : le journal serait illisible

    def _send(self, status, body, content_type="application/json"):
        if not isinstance(body, bytes):
            body = json.dumps(body).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", CSP)
        self.end_headers()
        self.wfile.write(body)

    def _host_allowed(self):
        """En écoute locale, refuse un nom d'hôte étranger (DNS rebinding)."""
        if not self.server.loopback_only:
            return True
        host = re.sub(r":[0-9]+$", "", self.headers.get("Host", ""))
        return host.lower() in LOOPBACK

    def do_GET(self):
        if not self._host_allowed():
            return self._send(403, {"error": "hôte refusé"})
        path = self.path.split("?", 1)[0]
        store = self.server.store
        if path == "/":
            return self._send(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        if path == contract.API + "/alerts":
            return self._send(200, {"run": self.server.run, "alerts": store.alerts(),
                                    "drones": store.drones()})
        if path == contract.API + "/map":
            return self._send(200, self.server.layout)
        match = IMAGE.fullmatch(path)
        if match:
            source = store.image_path if match.group(2) == "image" else store.frame_path
            image = source(int(match.group(1)))
            if image.is_file():
                return self._send(200, image.read_bytes(), "image/jpeg")
        return self._send(404, {"error": "introuvable"})

    def _refusal(self, length):
        """(code, raison) d'un POST à refuser d'après ses seuls en-têtes, ou None."""
        if not self._host_allowed():
            return 403, "hôte refusé"
        # Un autre site ne peut pas envoyer du JSON sans pré-vérification CORS, jamais accordée.
        if self.headers.get_content_type() != "application/json":
            return 415, "application/json attendu"
        origin = self.headers.get("Origin")
        if origin is not None and origin != f"http://{self.headers.get('Host')}":
            return 403, "origine refusée"
        if self.path in DRONE_ROUTES:
            limit = DRONE_ROUTES[self.path]
            if self.server.token:
                sent = self.headers.get(contract.TOKEN_HEADER, "")
                if not hmac.compare_digest(sent.encode("utf-8"), self.server.token.encode()):
                    return 401, "jeton absent ou faux"
        elif DECISION.fullmatch(self.path):
            limit = contract.MAX_DECISION_BODY
        else:
            return 404, "introuvable"
        if length > limit:
            return 413, "corps trop long"
        return None

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", ""))
        except ValueError:
            length = -1
        if length < 0:
            return self._send(400, {"error": "Content-Length absent ou invalide"})
        refusal = self._refusal(length)
        if refusal:
            # Lire le corps avant de refuser : fermer sans le lire peut couper la réponse.
            remaining = length if length <= MAX_DRAIN else 0
            while remaining:
                chunk = self.rfile.read(min(remaining, 65536))
                if not chunk:
                    break
                remaining -= len(chunk)
            return self._send(refusal[0], {"error": refusal[1]})
        body = self.rfile.read(length)
        if len(body) != length:
            return self._send(400, {"error": "corps incomplet"})
        try:
            message = json.loads(body)
        except (ValueError, RecursionError):
            return self._send(400, {"error": "JSON invalide"})
        try:
            if self.path == contract.API + "/alerts":
                alert = self.server.store.upsert(contract.parse_alert(message))
                return self._send(200, {"id": alert["id"], "status": alert["status"]})
            if self.path == contract.API + "/status":
                self.server.store.report(contract.parse_status(message))
                return self._send(200, {})
            return self._decide(int(DECISION.fullmatch(self.path).group(1)), message)
        except ValueError as error:
            return self._send(400, {"error": str(error)})
        except OSError as error:
            print(f"Écriture impossible : {error}", file=sys.stderr, flush=True)
            return self._send(500, {"error": "écriture impossible"})

    def _decide(self, alert_id, message):
        decision = message.get("decision") if isinstance(message, dict) else None
        if decision not in contract.DECISIONS:
            return self._send(400, {"error": 'attendu : {"decision": "confirmed" ou "rejected"}'})
        try:
            alert = self.server.store.decide(alert_id, decision)
        except KeyError:
            return self._send(404, {"error": "alerte inconnue"})
        except ValueError as error:
            return self._send(409, {"error": str(error)})
        return self._send(200, alert)


def make_server(store, host="127.0.0.1", port=8080, token="", layout=()):
    """Serveur prêt à tourner (serve_forever). ValueError si l'exposer serait sans protection."""
    loopback = host in LOOPBACK
    if token and not (token.isascii() and token.isprintable()):
        raise ValueError("jeton : caractères ASCII imprimables seulement")
    if not loopback and not token:
        raise ValueError(f"écouter sur '{host}' demande un jeton partagé (--token ou variable "
                         f"{TOKEN_VARIABLE})")
    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    server.store, server.token, server.layout = store, token, list(layout)
    server.run = str(time.time_ns())  # la page oublie ses cartes quand le serveur est relancé
    server.loopback_only = loopback
    return server


def main(argv=None):
    parser = argparse.ArgumentParser(description="Plateforme de validation des alertes de drones.")
    parser.add_argument("--host", default="127.0.0.1", help="adresse d'écoute")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--output-dir", default="~/perception_alerts",
                        help="alerts.json, crops/, frames/, feedback/")
    parser.add_argument("--token", default=os.environ.get(TOKEN_VARIABLE, ""),
                        help=f"jeton des drones ; préférer la variable {TOKEN_VARIABLE}")
    parser.add_argument("--world", default="", help="monde SDF dont les rues servent de carte")
    args = parser.parse_args(argv)

    layout = []
    if args.world:
        try:
            layout = load_map(args.world)
        except (OSError, SyntaxError, ValueError) as error:  # ParseError est une SyntaxError
            print(f"Carte sans fond : {args.world} illisible ({error})", file=sys.stderr)
    output = os.path.expanduser(args.output_dir)
    try:
        server = make_server(Store(output), args.host, args.port, args.token, layout)
    except (OSError, ValueError, KeyError, TypeError) as error:
        sys.exit(f"Plateforme non démarrée : {error}")
    print(f"Validation sur http://{args.host}:{args.port}/ (résultats dans {output})", flush=True)
    if not server.loopback_only:
        print("Attention : la page et les décisions sont sans authentification, toute machine "
              "qui atteint ce port peut décider.", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
