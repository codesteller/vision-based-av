# Detection message
std_msgs/Header header

# Detection info
int32 id
string class_name
int32 class_id
float32 confidence

# 2D bounding box (pixel coordinates)
float32 x_min
float32 y_min
float32 x_max
float32 y_max

# 3D position (if available)
geometry_msgs/Point position
bool has_3d

# Velocity (if tracked)
geometry_msgs/Vector3 velocity
bool is_tracked
