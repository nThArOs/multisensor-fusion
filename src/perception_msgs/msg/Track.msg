uint32 id
uint8 TENTATIVE=0
uint8 CONFIRMED=1
uint8 status
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
float64[36] covariance   # état [px py pz vx vy vz], ligne par ligne
uint32 sensor_mask       # bit 0 = lidar, 1 = radar, 2 = caméra IR
int32 hits
float64 age_s
float32 existence            # probabilité que l'objet existe
float32 vehicle_probability  # probabilité que ce soit un véhicule
