# Control surface and throttle command for the fixed-wing vehicle.

std_msgs/Header header

float64 aileron  # [-1, 1], > 0 rolls right wing down
float64 elevator # [-1, 1], > 0 trailing edge down -> nose down
float64 rudder   # [-1, 1], > 0 nose left
float64 throttle # [0, 1]
