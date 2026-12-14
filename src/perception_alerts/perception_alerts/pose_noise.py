"""Erreurs de capteurs ajoutées à la pose exacte de la simulation.

GNSS : un biais qui dérive lentement (processus de Gauss-Markov) plus un bruit blanc, sur x et y.
Cap : un biais fixe (magnétomètre mal compensé) plus un bruit blanc. L'altitude et l'inclinaison
restent exactes : on les suppose données par un télémètre et la centrale inertielle.
"""
import math
import random

# Écart-type par axe, en mètres : (biais lent, bruit blanc). Valeurs typiques, non mesurées.
GNSS_PRESETS = {"none": (0.0, 0.0), "rtk": (0.02, 0.01), "standard": (1.5, 0.3)}


class PoseNoise:
    def __init__(self, gnss="standard", heading_deg=3.0, heading_noise_deg=0.5, seed=1,
                 rate_hz=5.0, correlation_s=60.0):
        if gnss not in GNSS_PRESETS:
            raise ValueError(f"gnss : {', '.join(GNSS_PRESETS)} attendu, reçu '{gnss}'")
        self.bias_sigma, self.white_sigma = GNSS_PRESETS[gnss]
        self.rng = random.Random(seed)
        self.period = 1.0 / rate_hz
        self.correlation = correlation_s
        self.bias = [self.rng.gauss(0, self.bias_sigma) for _ in range(2)]
        self.heading_bias = math.radians(self.rng.gauss(0, heading_deg))
        # Sans biais demandé, pas de bruit de cap non plus : heading_deg=0 donne le cap exact.
        self.heading_noise = math.radians(heading_noise_deg) if heading_deg else 0.0
        self.time = None
        self.error = (0.0, 0.0, 0.0)

    def at(self, stamp):
        """(dx, dy, dcap) à ajouter à l'instant stamp. Une nouvelle mesure toutes les 1/rate_hz."""
        if self.time is None or stamp - self.time >= self.period - 1e-9 or stamp < self.time:
            dt = self.period if self.time is None else max(stamp - self.time, 0.0)
            self.time = stamp
            keep = math.exp(-dt / self.correlation)
            spread = math.sqrt(1.0 - keep * keep) * self.bias_sigma
            self.bias = [keep * b + self.rng.gauss(0, spread) for b in self.bias]
            self.error = (self.bias[0] + self.rng.gauss(0, self.white_sigma),
                          self.bias[1] + self.rng.gauss(0, self.white_sigma),
                          self.heading_bias + self.rng.gauss(0, self.heading_noise))
        return self.error


def turn(yaw, quaternion):
    """Quaternion (x, y, z, w) tourné de yaw autour de la verticale du monde."""
    s, c = math.sin(yaw / 2), math.cos(yaw / 2)
    x, y, z, w = quaternion
    return (c * x - s * y, c * y + s * x, c * z + s * w, c * w - s * z)
