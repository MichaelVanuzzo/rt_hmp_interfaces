# Mocap.msg

std_msgs/Header header

# Body model type options: 'h36m', 'smpl', 'smplh', 'smplx'
string body_model_type

# Framerate of the motion capture data
int32 framerate
bool resampled

# Translation of root joint
float64[] trans
# Relative rotations of joints
float64[] rots

#Float64MultiArray  trans TODO: change to Float64MultiArray
#Float64MultiArray  rots TODO: change to Float64MultiArray