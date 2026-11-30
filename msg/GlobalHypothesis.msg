# map_from_base (additive x/y metres, yaw rad [-pi,pi)).
float64 weight
float64[3] map_pose
# Empty for particle, exact row-major 3x3 SPD for Gaussian mixture.
float64[<=9] covariance
