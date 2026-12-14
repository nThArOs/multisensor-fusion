"""Liaison du drone vers la plateforme : boîte d'envoi sur disque et fils d'envoi.

Les alertes attendent sur disque jusqu'à ce que la plateforme les accepte : elles survivent à une
coupure et à un redémarrage du drone. Le battement de coeur, lui, n'est jamais mis en attente.
Rien ici ne bloque l'appelant sur le réseau.
"""
import http.client
import json
import os
import pathlib
import threading
import urllib.error
import urllib.parse
import urllib.request

from perception_alerts.contract import API, TOKEN_HEADER
from perception_alerts.fileio import write_atomic

# La plateforme ne l'acceptera jamais : le garder bloquerait la file.
REFUSED = (400, 413, 422)


class Outbox:
    """Un fichier par alerte, « <rang>_<uuid>.json », la version la plus récente seulement.

    Bornée : au-delà de max_items ou max_bytes, les plus anciennes sont abandonnées.
    """

    def __init__(self, directory, max_items=500, max_bytes=200_000_000, log=print):
        self.directory = pathlib.Path(directory)
        self.directory.mkdir(parents=True, exist_ok=True)
        self.max_items, self.max_bytes, self.log = max_items, max_bytes, log
        self._lock = threading.Lock()
        for leftover in self.directory.glob("*.tmp"):  # écriture interrompue
            leftover.unlink(missing_ok=True)

    def _files(self):
        # Un fichier étranger au dossier ne doit ni partir ni bloquer le classement.
        return sorted(self.directory.glob("[0-9]" * 12 + "_*.json"))

    def _path(self, files, key):
        """Chemin d'un envoi placé en fin de file."""
        rank = int(files[-1].name[:12]) + 1 if files else 0
        return self.directory / f"{rank:012d}_{key}.json"

    def __len__(self):
        with self._lock:
            return len(self._files())

    def put(self, key, data):
        with self._lock:
            files = self._files()
            path = next((f for f in files if f.stem.split("_", 1)[-1] == key), None)
            if path is None:
                path = self._path(files, key)
                files.append(path)
            write_atomic(path, data)
            sizes = [f.stat().st_size for f in files]
            while len(files) > 1 and (len(files) > self.max_items or sum(sizes) > self.max_bytes):
                self.log(f"Boîte d'envoi pleine : {files[0].name} abandonnée")
                files.pop(0).unlink()
                sizes.pop(0)

    def oldest(self):
        """(chemin, contenu) du plus ancien envoi, ou None."""
        with self._lock:
            files = self._files()
            return (files[0], files[0].read_bytes()) if files else None

    def done(self, path, data):
        """Retire l'envoi. Remplacé entre-temps par une version plus récente, il passe en fin de
        file : une alerte sans cesse mise à jour ne doit pas retenir les autres."""
        with self._lock:
            if not path.exists():
                return
            if path.read_bytes() == data:
                path.unlink()
            else:
                os.replace(path, self._path(self._files(), path.stem.split("_", 1)[1]))


class _NoRedirect(urllib.request.HTTPRedirectHandler):
    def redirect_request(self, *args):
        return None  # le jeton ne doit pas suivre une redirection


class Uplink:
    def __init__(self, url, token, directory, log=print, timeout_s=10.0, backoff_s=(1.0, 30.0),
                 **bounds):
        parts = urllib.parse.urlsplit(url)
        if parts.scheme not in ("http", "https") or not parts.netloc:
            raise ValueError(f"platform_url : http://hôte:port attendu, reçu '{url}'")
        if token and not (token.isascii() and token.isprintable()):
            raise ValueError("token : caractères ASCII imprimables seulement")
        self.url, self.token, self.log = url.rstrip("/"), token, log
        self.timeout, self.backoff = timeout_s, backoff_s
        self.outbox = Outbox(directory, log=log, **bounds)
        # Liaison directe : un proxy de l'environnement détournerait même l'adresse locale.
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}), _NoRedirect)
        self._stop, self._wake, self._beat = (threading.Event() for _ in range(3))
        self._status = None
        self._down = False
        self._threads = [threading.Thread(target=f, daemon=True)
                         for f in (self._send_alerts, self._send_status)]

    def start(self):
        for thread in self._threads:
            thread.start()

    def close(self):
        self._stop.set()
        self._wake.set()
        self._beat.set()
        for thread in self._threads:
            if thread.is_alive():
                thread.join(timeout=2.0)

    def send_alert(self, payload):
        """False si l'alerte n'a pas pu être écrite : à représenter plus tard."""
        try:
            self.outbox.put(payload["uuid"], json.dumps(payload).encode("utf-8"))
        except OSError as error:
            self.log(f"Alerte non mise en boîte d'envoi : {error}")
            return False
        self._wake.set()
        return True

    def set_status(self, status):
        """Envoyé une seule fois : un drone bloqué doit apparaître silencieux."""
        self._status = status
        self._beat.set()

    def _post(self, path, data):
        """Code HTTP de la réponse, ou None si la plateforme est injoignable."""
        headers = {"Content-Type": "application/json"}
        if self.token:
            headers[TOKEN_HEADER] = self.token
        request = urllib.request.Request(self.url + API + path, data, headers, method="POST")
        try:
            with self._opener.open(request, timeout=self.timeout) as answer:
                answer.read()
                return answer.status
        except urllib.error.HTTPError as error:
            error.close()
            return error.code
        except (OSError, http.client.HTTPException):
            return None

    def _send_alerts(self):
        delay = self.backoff[0]
        while not self._stop.is_set():
            self._wake.clear()
            try:
                item = self.outbox.oldest()
                if item is None:
                    self._wake.wait()
                    continue
                path, data = item
                status = self._post("/alerts", data)
                if status == 200 or status in REFUSED:
                    if status != 200:
                        self.log(f"Alerte refusée par la plateforme (HTTP {status}), abandonnée")
                    self.outbox.done(path, data)
                    delay = self.backoff[0]
                    if self._down:
                        self.log("Plateforme de nouveau joignable")
                        self._down = False
                    continue
                if not self._down:
                    reason = "injoignable" if status is None else f"répond HTTP {status}"
                    hint = " (vérifier le jeton)" if status == 401 else ""
                    self.log(f"Plateforme {reason}{hint} : les alertes attendent sur disque")
                    self._down = True
            except Exception as error:  # ce fil ne doit pas mourir
                self.log(f"Envoi impossible : {error}")
            self._stop.wait(delay)
            delay = min(2 * delay, self.backoff[1])

    def _send_status(self):
        refused = None  # sans alerte en attente, seul le battement révèle un mauvais réglage
        while not self._stop.is_set():
            self._beat.wait()
            self._beat.clear()
            status, self._status = self._status, None
            if status is not None and not self._stop.is_set():
                try:
                    code = self._post("/status", json.dumps(status).encode("utf-8"))
                    if code not in (None, 200) and code != refused:
                        hint = " (vérifier le jeton)" if code == 401 else ""
                        self.log(f"Battement de coeur refusé : HTTP {code}{hint}")
                    refused = None if code == 200 else code or refused
                except Exception as error:  # ce fil ne doit pas mourir
                    self.log(f"Battement de coeur non envoyé : {error}")
