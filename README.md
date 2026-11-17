# rt_hmp_interfaces

ROS 2 interfaces and pose-adaptation nodes for the [**RT-HMP**](https://github.com/MichaelVanuzzo/rt-hmp) (Real-Time Human Motion Prediction) framework.

This package provides:
- Custom ROS 2 messages (`HumanPose.msg`, `HumanPoseSeq.msg`) for unified human pose representation.
- `xsens2smpl`: converts incoming Xsens MVN skeleton messages (`hiros_skeleton_msgs/StampedSkeleton`) into SMPL joint rotations via inverse kinematics (`hmp_utils`).
- `xsens2smplCorrector`: estimates an anthropometric scale correction factor between the observed Xsens skeleton and the neutral SMPL skeleton.

## Dependencies

- ROS 2 (Humble) with `rclcpp`, `std_msgs`, `std_srvs`, `geometry_msgs`, `visualization_msgs`, `tf2`, `tf2_ros`, `tf2_geometry_msgs`
- `hiros_skeleton_msgs` (from `pose-estimation`)
- `pybind11`, `yaml-cpp`, `Eigen3`
- Python package `hmp_utils`

## Message Definitions

### `HumanPose.msg`
Represents a single human body pose at a given timestamp:
- `std_msgs/Header header` — timestamp and reference frame ID
- `string body_model_type` — body model identifier (`'h36m'`, `'smpl'`, `'smplh'`, `'smplx'`)
- `int16 num_joints` — number of joints (`rots.size() / 3`)
- `geometry_msgs/Point trans` — 3D translation of the root joint
- `float64[] rots` — flattened joint rotations of size `(num_joints * 3)`

### `HumanPoseSeq.msg`
Represents a sequence of human poses over time:
- `std_msgs/Header header` — timestamp and reference frame ID
- `int16 framerate` — sequence framerate (Hz)
- `HumanPose[] poses` — array of `HumanPose` messages

## Nodes

### `xsens2smpl`
Subscribes to Xsens `StampedSkeleton` messages, maps joints using `config/mvn2smpl_mapping.yaml`, runs SMPL inverse kinematics, and publishes `rt_hmp_interfaces/HumanPose` (and optionally a SMPL `StampedSkeleton` and TF frames).

Key parameters:
- `input_mvn_skeleton_topic` (`string`): input Xsens `StampedSkeleton` topic
- `output_human_pose_topic` (`string`): output `HumanPose` topic
- `output_smpl_skeleton_topic` (`string`, optional): if non-empty, publishes FK-reconstructed SMPL `StampedSkeleton`
- `skeleton_id` (`int`, default `-1`): skeleton ID for the published SMPL `StampedSkeleton`
- `publish_smpl_skeleton_tfs` (`bool`, default `false`): broadcast TF frames for SMPL markers/links
- `mvn2smpl_mapping_file_path` (`string`): path to `mvn2smpl_mapping.yaml`
- `correction_factor_topic` (`string`, optional): `std_msgs/Float64` topic; if non-empty (default `"correction_factor"` in `xsens2smpl.launch.py`), the node waits at startup until a scale factor is received. Set to `""` to skip calibration and use `1.0`
- `timing_log_dir` (`string`, default `""`): if non-empty, logs callback timestamps to `<timing_log_dir>/xsens2smpl_callback_times.csv`
- `use_sim_time` (`bool`, default `false` in launch files): use `/clock` simulation time (e.g., during `ros2 bag play --clock`)

### `xsens2smplCorrector`
Computes the anthropometric `correction_factor` (`std_msgs/Float64`) over a configured listening window when triggered via `std_srvs/Trigger`.

Key parameters:
- `input_mvn_skeleton_topic` (`string`): input Xsens `StampedSkeleton` topic
- `mvn2smpl_mapping_file_path` (`string`): path to `mvn2smpl_mapping.yaml`
- `listening_duration_seconds` (`double`, default `2.0`): sampling duration after service trigger
- `correction_service_name` (`string`, default `"start_computing_correction"`): `Trigger` service name
- `correction_links_markers_topic` (`string`, optional): `MarkerArray` topic for debugging bone-pair distances
- `correction_factor_topic` (`string`): output `Float64` topic (transient local QoS)

## Usage

Build the package inside your ROS 2 workspace:

```bash
colcon build --packages-select rt_hmp_interfaces --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

Launch the converter and the scale corrector:

```bash
ros2 launch rt_hmp_interfaces xsens2smpl.launch.py
ros2 launch rt_hmp_interfaces xsens2smplCorrector.launch.py
```

With the default `xsens2smpl.launch.py` (`correction_factor_topic: "correction_factor"`), `xsens2smpl` waits for a `Float64` message on `/pose_estimation/correction_factor` before completing initialization. Either trigger the corrector service (or replay a bag containing that topic):

```bash
ros2 service call /pose_estimation/start_computing_correction std_srvs/srv/Trigger "{}"
```

To run `xsens2smpl` without waiting for calibration, set `correction_factor_topic` to `""` (uses default scale `1.0`).

## Citation

If you use this package or the RT-HMP framework, please cite:

```bibtex
@article{vanuzzo2026rthmp,
  title   = {RT-HMP: A Modular and Extensible Framework for Real-Time Human Motion Prediction},
  author  = {Vanuzzo, Michael and Amadio, Fabio and Guidolin, Mattia and Ivaldi, Serena and Reggiani, Monica},
  journal = {IEEE Robotics and Automation Letters},
  volume  = {11},
  number  = {11},
  pages   = {13207--13214},
  month   = {nov},
  year    = {2026},
  doi     = {10.1109/LRA.2026.3737043}
}
```

## License

Apache License 2.0 — see [LICENSE](LICENSE).
