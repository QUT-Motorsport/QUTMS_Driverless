std_msgs/Header header
float64 solve_time          # s
uint32 samples
uint32 crashed              # left the track or spun
uint32 culled               # stopped early
float64 effective_samples
float64 temperature
float64 min_cost
float64 mean_cost
float64 plan_cost
float64 lateral_offset      # m, + left
float64 speed               # m/s, measured
float64 planned_speed       # m/s, commanded
float64 steering_angle      # deg, + right
bool recovering
bool emergency
bool fallback               # used the best sample, not the average
bool policy_best            # best sample was pure pursuit
