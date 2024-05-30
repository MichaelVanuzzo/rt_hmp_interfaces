# Pose.msg

std_msgs/Header header

# Body model type options: 'h36m', 'smpl', 'smplh', 'smplx'
string body_model_type

# Translation of root joint
float64[] trans
# Relative rotations of joints
float64[] rots

#trans TODO: change to Point
#rots TODO: change to Float64MultiArray