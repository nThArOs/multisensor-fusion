"""Écriture de fichiers résistante à un arrêt brutal. Utilisée par le drone et la plateforme."""
import os


def write_atomic(path, data):
    """Un arrêt brutal laisse l'ancien fichier ou le nouveau, jamais un bout.

    fsync : sans lui, une coupure d'alimentation peut laisser un nouveau fichier vide.
    """
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + ".tmp")
    with open(temporary, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(temporary, path)
