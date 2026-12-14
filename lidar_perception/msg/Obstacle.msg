# Index within this frame; there is no temporal tracking.
uint32 id
# Axis-aligned bounding-box center and extents in the array header frame.
geometry_msgs/Point center
geometry_msgs/Vector3 size
# Observed cluster point with the minimum horizontal distance to frame origin.
geometry_msgs/Point nearest_point
float64 nearest_distance_xy_m
uint32 point_count
