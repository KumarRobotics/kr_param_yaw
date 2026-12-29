int16   agent_id
float32 agent_radius
# the trajectory id, starts from "1".
uint32 traj_id
uint8 order # also has degree infos
uint8 dim
time start_time

# the polynomial coecfficients of the trajectory.
float64[] coeff_x
float64[] coeff_y
float64[] coeff_z
float32[] duration

# for potential yaw trajectories
uint8 yaw_order
uint8 yaw_dim
float64[] coeff_yaw_x
float64[] coeff_yaw_y # usually don't need this
# Each axis stores seg * (order + 1) coefficients, highest power first.
# For order 5: [a5, a4, a3, a2, a1, a0], where a0 is the constant term.
