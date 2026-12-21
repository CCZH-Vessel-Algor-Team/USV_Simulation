# Simulation-only paired normalized thrust; never a hardware command.
# Stamp is x86 system time at production, not ROS simulation time.
std_msgs/Header header
uint64 session_id
uint64 sequence
float64 left
float64 right
