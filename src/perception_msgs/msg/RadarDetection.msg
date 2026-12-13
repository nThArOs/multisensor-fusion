# Détection radar dans le repère du radar (header de RadarScan)
float64 range          # m
float64 azimuth        # rad, atan2(y, x)
float64 elevation      # rad
float64 range_rate     # m/s, positif = la cible s'éloigne
float64 snr_db
