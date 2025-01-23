# rt_hmp_interfaces

`rt_hmp_interfaces` defines custom message types for representing human pose data in ROS2.

## Message Definitions

The package contains two message definitions: `HumanPose.msg` and `HumanPoseSeq.msg`

---

### `HumanPose.msg`

This message represents the pose of a single human body at a specific point in time.

- **`std_msgs/Header header`**  
  Standard ROS2 message header, which includes a timestamp and frame ID.

- **`string body_model_type`**  
  Specifies the body model type used for the pose representation. Possible values include:
  - `'h36m'` (Human3.6M)
  - `'smpl'` (SMPL model)
  - `'smplh'` (SMPL with hands)
  - `'smplx'` (SMPL extended)

- **`int16 num_joints`**  
  The number of joints in the pose. This is derived from the size of the `rots` array divided by 3.

- **`geometry_msgs/Point trans`**  
  The translation of the root joint in 3D space.

- **`float64[] rots`**  
  A flattened list of relative rotations for all joints. The size of this array is `(num_joints * 3)`.

---

### `HumanPoseSeq.msg`

This message represents a sequence of human poses over time.

- **`std_msgs/Header header`**  
  Standard ROS2 message header, which includes a timestamp and frame ID.

- **`int16 framerate`**  
  The framerate of the pose sequence, indicating how many poses are captured per second.

- **`HumanPose[] poses`**  
  An array of `HumanPose` messages, each representing a single pose in the sequence.
