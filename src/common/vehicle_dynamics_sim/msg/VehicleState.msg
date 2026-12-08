# wheels FL FR RL RR
std_msgs/Header header

float64 speed            # m/s
float64 ax               # m/s2
float64 ay               # m/s2
float64 yaw_rate         # rad/s
float64 sideslip         # rad
float64 roll             # rad
float64 pitch            # rad
float64 heave            # m
float64 steer            # rad, + left
float64 rack             # m
float64 rack_force       # N
float64 steering_torque  # N m
float64 throttle         # 0 to 1
float64 brake            # 0 to 1
float64 power            # W
float64 lltd_front       # front share of lateral load transfer

float64[4] fz            # N
float64[4] fx            # N
float64[4] fy            # N
float64[4] mz            # N m
float64[4] slip_angle    # rad
float64[4] slip_ratio
float64[4] camber        # rad
float64[4] travel        # m, + bump
float64[4] wheel_speed   # m/s
