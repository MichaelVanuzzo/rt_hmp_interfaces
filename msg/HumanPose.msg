# HumanPose.msg
std_msgs/Header header

# Body model type options: 'h36m', 'smpl', 'smplh', 'smplx'
string body_model_type
# Number of joints in rots (size of rots divided by 3)
int16 num_joints

# Translation of root joint
geometry_msgs/Point trans
# Relative rotations of joints (flattened list from (num_joints,3))
float64[] rots