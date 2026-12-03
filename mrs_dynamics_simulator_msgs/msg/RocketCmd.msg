std_msgs/Header header

float64 throttle # [0, 1]
float64 gimbal_x # [-1, 1], rotation of the thrust vector about the body x axis, scaled by max_gimbal
float64 gimbal_y # [-1, 1], rotation of the thrust vector about the body y axis, scaled by max_gimbal
float64 roll     # [-1, 1], roll-control torque about the body z axis, scaled by max_roll_torque
