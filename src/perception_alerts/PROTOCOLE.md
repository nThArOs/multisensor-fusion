# Protocole drone - plateforme, version 1

Le drone parle à la plateforme en HTTP + JSON. La plateforme ne connaît ni ROS ni le modèle de
drone : tout programme qui respecte ce document peut lui envoyer des alertes. La liaison est à sens
unique, à l'initiative du drone : la plateforme n'appelle jamais le drone et ne le commande pas.

```
drone (alert_node)                                     plateforme (platform_server)
  capteurs -> détection -> déduplication
      -> boîte d'envoi sur disque  -- POST /api/v1/alerts -->  alerts.json, images  <-- page web
      -> état à 1 Hz               -- POST /api/v1/status -->  liste des drones     <-- opérateur
```

## Version

La version est dans le chemin (`/api/v1`). Un changement incompatible donne `/api/v2`. Dans la
version 1, la plateforme ignore les champs qu'elle ne connaît pas : en ajouter reste compatible.

## Jeton et transport

Les deux routes des drones exigent l'en-tête `X-Drone-Token: <jeton>` dès qu'un jeton est configuré
sur la plateforme (`--token` ou variable `MSF_ALERTS_TOKEN`). Sans jeton, la plateforme refuse de
démarrer si elle écoute ailleurs que sur `127.0.0.1` ou `localhost`. Le jeton est commun à tous les
drones et circule en clair : hors d'une machine seule, passer par un réseau chiffré (VPN, tunnel).

Tout `POST` porte `Content-Type: application/json` et `Content-Length`. Aucune redirection n'est
suivie.

## `POST /api/v1/alerts`

Crée ou met à jour une alerte, identifiée par le couple `drone_id` + `uuid`. L'envoi est
idempotent : le répéter ne change rien. Chaque message est un état complet (avec ses images).

Corps de 6 Mio au plus. Tous les champs sont obligatoires.

| Champ | Type | Contenu |
|---|---|---|
| `drone_id` | texte | `[A-Za-z0-9_-]`, 1 à 32 caractères |
| `uuid` | texte | 32 chiffres hexadécimaux minuscules, choisis par le drone |
| `target` | texte | Nom de la cible, `[A-Za-z0-9_-]`, 1 à 64 caractères |
| `class_id` | entier ou null | Indice de la cible (0 à 999) dans les cibles actives, pour les annotations de réentraînement |
| `score` | nombre | 0 à 1, meilleur score obtenu |
| `sightings` | entier | Nombre d'images où l'objet a été vu ; ne diminue jamais |
| `position` | objet ou null | `{"x": , "y": , "z": }` en mètres, dans le repère du monde (z vers le haut) |
| `position_source` | texte | `pose` (calculée depuis la pose) ou `none` (inconnue, `position` null) |
| `stamp` | nombre | Instant de la dernière observation, en secondes, horloge du drone |
| `box` | 4 nombres | `[cx, cy, largeur, hauteur]` de la cible dans la vignette, entre 0 et 1 |
| `crop` | texte | Vignette, JPEG en base64, 2 Mio au plus une fois décodée |
| `frame` | texte ou null | Image complète, mêmes règles |

```json
{"drone_id": "drone1", "uuid": "3f2b8c0e9a6d4f1b8e2c7a5d9b0e1f42", "target": "car",
 "class_id": 0, "score": 0.82, "sightings": 4, "position": {"x": 12.4, "y": -3.1, "z": 0.7},
 "position_source": "pose", "stamp": 134.2, "box": [0.5, 0.5, 0.5, 0.5],
 "crop": "/9j/4AAQ...", "frame": null}
```

Réponse `200` : `{"id": 7, "status": "pending"}`, où `status` vaut `pending`, `confirmed` ou
`rejected`. Une alerte déjà décidée n'est plus jamais modifiée ni rouverte. Un message dont
`sightings` est inférieur à la valeur connue est plus ancien : il est ignoré (`200`).

Toutes les positions de tous les drones doivent être dans le même repère. Avec de vrais drones,
c'est au côté drone de convertir son GNSS vers une origine commune.

## `POST /api/v1/status`

Battement de coeur, environ une fois par seconde. Corps de 4096 octets au plus. Un drone sans
nouvelles depuis 5 s est signalé « silencieux ». Il n'est pas mis en file d'attente.

| Champ | Type | Contenu |
|---|---|---|
| `drone_id` | texte | Comme ci-dessus |
| `position` | objet ou null | Position du drone, null si la pose n'est pas `ok` |
| `yaw` | nombre ou null | Cap en radians, sens trigonométrique depuis l'axe x |
| `sensors` | objet | `{nom: "ok" \| "stale" \| "absent"}`, 16 entrées au plus. Le drone de ce paquet envoie `camera`, `camera_info`, `pose`, et `rangefinder` si le profil le déclare |
| `detector` | texte | `ok` ou `absent` (modèle manquant ou inutilisable) |
| `pending_uploads` | entier | Alertes en attente dans la boîte d'envoi |

`absent` : entrée désactivée ou jamais reçue. `stale` : reçue, mais muette depuis son délai.

## Routes de l'opérateur

Sans authentification.

| Route | Réponse |
|---|---|
| `GET /` | La page web |
| `GET /api/v1/alerts` | `{"run", "alerts": [...], "drones": [...]}`. Une alerte : les champs ci-dessus sans les images, plus `id`, `status`, `image_version`, `received_at`, `decided_at`. Un drone : son dernier état, plus `age_s` et `online`. `run` change à chaque démarrage |
| `GET /api/v1/alerts/{id}/image` | Vignette JPEG |
| `GET /api/v1/alerts/{id}/frame` | Image complète JPEG |
| `GET /api/v1/map` | Fond de carte : liste de `{"kind", "x", "y", "w", "h"}` |
| `POST /api/v1/alerts/{id}/decision` | `{"decision": "confirmed"}` ou `"rejected"` ; `409` si déjà décidée |

## Erreurs et reprise

| Code | Sens | Réaction du drone |
|---|---|---|
| 200 | Accepté | Retire l'envoi de la boîte |
| 400, 413 | Message invalide ou trop gros | L'abandonne (le renvoyer ne servirait à rien) |
| 401 | Jeton absent ou faux | Garde et réessaie |
| 403, 404, 415, 5xx, pas de réponse | Mauvaise adresse, plateforme en panne ou liaison coupée | Garde et réessaie |

Les erreurs portent `{"error": "..."}`. Les réessais s'espacent de 1 à 30 s. La boîte d'envoi garde
une version par alerte, 500 alertes et 200 Mo au plus ; au-delà, les plus anciennes sont perdues.
Une alerte remplacée pendant son envoi passe en fin de file, pour ne pas retenir les autres.
