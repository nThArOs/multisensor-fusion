# Objet détecté (ex. cluster lidar) dans le repère du header du tableau
geometry_msgs/Point centroid
geometry_msgs/Vector3 size
float64[9] covariance    # covariance 3x3 du centroïde, ligne par ligne
int32 num_points
float64 moving_fraction  # part des points apparus dans de l'espace libre
