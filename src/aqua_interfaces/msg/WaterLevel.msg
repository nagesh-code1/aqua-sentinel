# Downward water-level sensor at the front of the hull.
std_msgs/Header header
float32 depth_m           # water depth above the floor under the sensor
float32 rate_m_per_min    # filtered rate of change (positive = rising)
float32 wheel_submersion  # depth / wheel diameter (>= 1.0 means wheels fully under water)
