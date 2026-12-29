int16   agent_id
float32 agent_radius
# the trajectory id, starts from "1".
uint32 traj_id
uint8 order # the order of the polynomial trajectory (e.g., 3 for a 3rd order polynomial)
uint8 dim
time start_time

# the polynomial coecfficients of the trajectory.
float64 start_yaw
float64 final_yaw
float64[] bound_x
float64[] bound_y
float64[] bound_z
float32[] duration


# save for yaws
uint8 yaw_order
uint8 yaw_dim
float64[] bound_yaw_x
float64[] bound_yaw_y # usually don't need this