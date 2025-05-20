#include <rt_hmp_interfaces/Xsens2Smpl.h>

#include <yaml-cpp/yaml.h>

#include <pybind11/pybind11.h>
#include <pybind11/embed.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>

namespace py = pybind11;

rt_hmp_interfaces::Xsens2Smpl::Xsens2Smpl() : rclcpp::Node("xsens_2_smpl")
{
  initialize();
}

rt_hmp_interfaces::Xsens2Smpl::~Xsens2Smpl()
{
  // Shutdown the Python interpreter
  py::finalize_interpreter();
}

void rt_hmp_interfaces::Xsens2Smpl::initialize()
{
  RCLCPP_INFO(this->get_logger(), "Node xsens_to_smpl started");

  // Declare parameters
  this->declare_parameter("input_mvn_skeleton_topic", "");
  this->declare_parameter("output_human_pose_topic", "");
  this->declare_parameter("output_smpl_skeleton_topic", "");
  this->declare_parameter("skeleton_id", -1);
  this->declare_parameter("publish_smpl_skeleton_tfs", false);
  this->declare_parameter("mvn2smpl_mapping_file_path", "");

  // Load the mapping file from mvn to smpl joints
  auto mapping_file_path = this->get_parameter("mvn2smpl_mapping_file_path").as_string();
  if (mapping_file_path.empty())
  {
    RCLCPP_ERROR(this->get_logger(), "Parameter mvn2smpl_mapping_file_path not set");
    rclcpp::shutdown();
    throw std::runtime_error("Parameter mvn2smpl_mapping_file_path not set");
  }
  else
  {
    try
    {
      YAML::Node config = YAML::LoadFile(mapping_file_path);
      YAML::Node mapping = config["mvn2smpl_mapping"];

      for (const auto& it : mapping)
      {
        mvn_names_to_smpl_names_mapping_[it.first.as<std::string>()] = it.second.as<std::string>();
      }
      RCLCPP_INFO(this->get_logger(), "Loaded mvn2smpl_mapping successfully");
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(this->get_logger(), "Failed to load mapping file: %s", e.what());
      rclcpp::shutdown();
      throw std::runtime_error("Failed to load mvn2smpl mapping file");
    }
  }

  // Create subscription to mvn skeleton topic
  auto input_mvn_skeleton_topic = this->get_parameter("input_mvn_skeleton_topic").as_string();
  skeleton_subscriber_ = this->create_subscription<hiros_skeleton_msgs::msg::StampedSkeleton>(
      input_mvn_skeleton_topic, 10, std::bind(&Xsens2Smpl::skeleton_callback, this, std::placeholders::_1));

  // Create publisher for HumanPose messages
  auto output_human_pose_topic = this->get_parameter("output_human_pose_topic").as_string();
  human_pose_publisher_ = this->create_publisher<rt_hmp_interfaces::msg::HumanPose>(output_human_pose_topic, 10);

  // Create publisher for SMPL skeleton messages
  auto output_smpl_skeleton_topic = this->get_parameter("output_smpl_skeleton_topic").as_string();
  if (!output_smpl_skeleton_topic.empty())
  {
    smpl_skeleton_publisher_ =
        this->create_publisher<hiros_skeleton_msgs::msg::StampedSkeleton>(output_smpl_skeleton_topic, 10);
    skeleton_id_ = this->get_parameter("skeleton_id").as_int();
    publish_smpl_skeleton_ = true;
  }
  else
  {
    publish_smpl_skeleton_ = false;
  }

  // Create publisher for tf messages
  if (this->get_parameter("publish_smpl_skeleton_tfs").as_bool())
  {
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);
    publish_smpl_skeleton_tfs_ = true;
  }
  else
  {
    publish_smpl_skeleton_tfs_ = false;
  }

  // Initialize Python interpreter
  py::initialize_interpreter();
  RCLCPP_INFO(this->get_logger(), "Python interpreter initialized");

  // Importa il modulo hmp_utils
  auto hmp_utils_module = pybind11::module_::import("hmp_utils");
  auto smpl_constants = hmp_utils_module.attr("SmplConstants");

  auto smpl_offsets = smpl_constants.attr("OFFSETS");
  auto smpl_parents = smpl_constants.attr("PARENTS");
  auto body_model_type = smpl_constants.attr("BODY_MODEL_TYPE");

  smpl_num_keypoints_ = smpl_constants.attr("NUM_KEYPOINTS").cast<int>();

  smpl_joint_indices_.resize(smpl_num_keypoints_);
  // Assign sequential indices (0, 1, 2, ...) to smpl_joint_indices_
  std::iota(smpl_joint_indices_.begin(), smpl_joint_indices_.end(), 0);

  joint_names_ = smpl_constants.attr("JOINT_NAMES").cast<std::vector<std::string>>();
  smpl_offsets_ = smpl_offsets.cast<std::vector<std::vector<double>>>();
  smpl_parents_ = smpl_parents.cast<std::vector<int>>();

  for (const auto& [mvn_name, smpl_name] : mvn_names_to_smpl_names_mapping_)
  {
    auto it = std::find(joint_names_.begin(), joint_names_.end(), smpl_name);
    if (it != joint_names_.end())
    {
      mvn_names_to_smpl_index_mapping_[mvn_name] = std::distance(joint_names_.begin(), it);
    }
  }

  auto left_it = std::find_if(mvn_names_to_smpl_index_mapping_.begin(), mvn_names_to_smpl_index_mapping_.end(),
                              [](const auto& pair) { return pair.first == "jLeftWrist"; });
  smpl_left_wrist_idx_ = left_it != mvn_names_to_smpl_index_mapping_.end() ? left_it->second : -1;

  auto right_it = std::find_if(mvn_names_to_smpl_index_mapping_.begin(), mvn_names_to_smpl_index_mapping_.end(),
                               [](const auto& pair) { return pair.first == "jRightWrist"; });
  smpl_right_wrist_idx_ = right_it != mvn_names_to_smpl_index_mapping_.end() ? right_it->second : -1;

  auto left_hand_it = std::find(joint_names_.begin(), joint_names_.end(), "left_hand");
  smpl_left_hand_idx_ = left_hand_it != joint_names_.end() ? std::distance(joint_names_.begin(), left_hand_it) : -1;

  auto right_hand_it = std::find(joint_names_.begin(), joint_names_.end(), "right_hand");
  smpl_right_hand_idx_ = right_hand_it != joint_names_.end() ? std::distance(joint_names_.begin(), right_hand_it) : -1;

  py_smpl_fk_ = hmp_utils_module.attr("ForwardKinematics")(smpl_offsets, smpl_parents);
  py_smpl_fk_.attr("set_body_model_type")(body_model_type);

  py_smpl_ik_ = hmp_utils_module.attr("InverseKinematics")(smpl_offsets, smpl_parents);
  py_smpl_ik_.attr("set_body_model_type")(body_model_type);

  RCLCPP_INFO(this->get_logger(), "Initialization complete.");
}

void rt_hmp_interfaces::Xsens2Smpl::skeleton_callback(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg)
{
  // get translation from the first marker
  geometry_msgs::msg::Point translation = msg->markers[0].center.pose.position;

  // subtract the smpl pelvis offset to make the pelvis coincide with the StampedSkeleton's
  translation.x -= smpl_offsets_[0][0];
  translation.y -= smpl_offsets_[0][1];
  translation.z -= smpl_offsets_[0][2];

  // Initialize array to store the markers in smpl format
  Eigen::MatrixX3d mvn_to_smpl_markers_matrix(smpl_num_keypoints_, 3);

  // Iterate over the markers in the mvn skeleton and map them to the smpl skeleton
  for (const auto& mvn_marker : msg->markers)
  {
    if (auto it = mvn_names_to_smpl_index_mapping_.find(mvn_marker.name); it != mvn_names_to_smpl_index_mapping_.end())
    {
      int smpl_marker_idx = it->second;
      mvn_to_smpl_markers_matrix.row(smpl_marker_idx) = Eigen::Vector3d(
          mvn_marker.center.pose.position.x, mvn_marker.center.pose.position.y, mvn_marker.center.pose.position.z);

      // Add left and right hand markers to the smpl markers based on the wrist markers orientation and position
      if (smpl_marker_idx == smpl_left_wrist_idx_)
      {
        mvn_to_smpl_markers_matrix.row(smpl_left_hand_idx_) =
            calculate_new_position(mvn_marker.center.pose, Eigen::Vector3d(0, 1, 0), 0.1);
      }

      if (smpl_marker_idx == smpl_right_wrist_idx_)
      {
        mvn_to_smpl_markers_matrix.row(smpl_right_hand_idx_) =
            calculate_new_position(mvn_marker.center.pose, Eigen::Vector3d(0, -1, 0), 0.1);
      }
    }
  }

  // Compute inverse kinematics
  auto smpl_joints = py_smpl_ik_.attr("compute_ik")(py::EigenDRef<const Eigen::MatrixX3d>(mvn_to_smpl_markers_matrix),
                                                    smpl_joint_indices_,
                                                    false);  // false = ignore root joint
                                                             // Convert smpl_joints to Eigen::MatrixX3f
  Eigen::MatrixX3d smpl_joints_matrix = smpl_joints.cast<Eigen::MatrixX3d>();

  // Publish the human pose
  publish_human_pose(msg, translation, smpl_joints_matrix);

  // Publish the smpl skeleton if requested
  if (publish_smpl_skeleton_)
  {
    publish_smpl_skeleton(msg, smpl_joints_matrix, Eigen::Vector3d(translation.x, translation.y, translation.z));
  }
}

void rt_hmp_interfaces::Xsens2Smpl::publish_human_pose(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg,
                                                       const geometry_msgs::msg::Point& translation,
                                                       const Eigen::MatrixX3d& smpl_joints)
{
  rt_hmp_interfaces::msg::HumanPose pose_msg;
  pose_msg.header = msg->header;
  pose_msg.body_model_type = "smpl";
  pose_msg.trans = translation;
  pose_msg.num_joints = smpl_joints.rows();

  // Convert the smpl_joints matrix into a flattened vector
  pose_msg.rots.reserve(smpl_joints.size());
  for (int i = 0; i < smpl_joints.rows(); ++i)
  {
    for (int j = 0; j < smpl_joints.cols(); ++j)
    {
      pose_msg.rots[i * smpl_joints.cols() + j] = smpl_joints(i, j);
    }
  }

  human_pose_publisher_->publish(std::move(pose_msg));
}

void rt_hmp_interfaces::Xsens2Smpl::publish_smpl_skeleton(
    const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg, Eigen::MatrixX3d& smpl_joints,
    const Eigen::Vector3d translation)
{
  // Compute forward kinematics to get marker positions (smpl_joints need to be non-const)
  auto smpl_markers =
      py_smpl_fk_.attr("compute_fk")(py::EigenDRef<Eigen::MatrixX3d>(smpl_joints), true,
                                     py::EigenDRef<const Eigen::Vector3d>(translation));  // true = apply root rotation

  // Convert smpl_markers to Eigen::MatrixX3d
  Eigen::MatrixX3d smpl_markers_matrix = smpl_markers.cast<Eigen::MatrixX3d>();

  hiros_skeleton_msgs::msg::StampedSkeleton smpl_skeleton_msg;
  smpl_skeleton_msg.header = msg->header;
  smpl_skeleton_msg.id = skeleton_id_;

  // Add markers and links to the skeleton
  add_smpl_skeleton_markers(smpl_skeleton_msg, smpl_markers_matrix, smpl_joints, joint_names_);
  add_skeleton_links(smpl_skeleton_msg, smpl_parents_);

  // Compute the centroid of marker positions
  assign_centroid_from_markers(smpl_skeleton_msg.bounding_box.center.pose.position, smpl_skeleton_msg.markers);

  smpl_skeleton_publisher_->publish(smpl_skeleton_msg);

  // Publish the tf messages if requested
  if (publish_smpl_skeleton_tfs_)
  {
    publish_smpl_skeleton_tfs(smpl_skeleton_msg);
  }
}

void rt_hmp_interfaces::Xsens2Smpl::publish_smpl_skeleton_tfs(const hiros_skeleton_msgs::msg::StampedSkeleton& skeleton)
{
  geometry_msgs::msg::TransformStamped tf;
  std::string tf_name;

  // Publish marker transforms
  for (const auto& marker : skeleton.markers)
  {
    tf_name = "s" + std::to_string(skeleton_id_) + "_m" + std::to_string(marker.id);
    assign_pose_to_transform(tf, skeleton.header, tf_name, marker.center.pose);
    tf_broadcaster_->sendTransform(tf);
  }

  // Publish link transforms
  for (const auto& link : skeleton.links)
  {
    tf_name = "s" + std::to_string(skeleton_id_) + "_l" + std::to_string(link.id);
    assign_pose_to_transform(tf, skeleton.header, tf_name, link.center.pose);
    tf_broadcaster_->sendTransform(tf);
  }
}

void rt_hmp_interfaces::Xsens2Smpl::add_smpl_skeleton_markers(hiros_skeleton_msgs::msg::StampedSkeleton& skeleton,
                                                              const Eigen::MatrixXd& markers,
                                                              const Eigen::MatrixXd& angles,
                                                              const std::vector<std::string>& marker_names)
{
  const size_t marker_count = markers.rows();
  skeleton.markers.reserve(marker_count);

  Eigen::Quaterniond orientation_quat;

  // Create a StampedSkeletonMarker object for each marker and add it to the skeleton
  for (size_t marker_idx = 0; marker_idx < marker_count; ++marker_idx)
  {
    hiros_skeleton_msgs::msg::Marker stamped_skeleton_marker;

    stamped_skeleton_marker.id = marker_idx;

    if (marker_idx < marker_names.size())
    {
      stamped_skeleton_marker.name = marker_names[marker_idx];
    }
    else
    {
      stamped_skeleton_marker.name = "joint_" + std::to_string(marker_idx);
    }

    // Set the position of the marker
    stamped_skeleton_marker.center.pose.position.x = markers(marker_idx, 0);
    stamped_skeleton_marker.center.pose.position.y = markers(marker_idx, 1);
    stamped_skeleton_marker.center.pose.position.z = markers(marker_idx, 2);

    // Compute the quaternion from the angles
    double norm = angles.row(marker_idx).norm();
    if (norm < 1e-10)
    {  // Handle near-zero case
      orientation_quat = Eigen::Quaterniond::Identity();
    }
    else
    {
      orientation_quat = Eigen::Quaterniond(Eigen::AngleAxisd(norm, angles.row(marker_idx).normalized()));
    }

    // Set the orientation of the marker
    if (marker_idx == 0)
    {
      // Correct the orientation of the pelvis marker (SMPL uses a different orientation convention)
      // quaternion_from_euler(0, -math.pi / 2, -math.pi / 2)
      Eigen::Quaterniond orientation_offset = Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitY()) *
                                              Eigen::AngleAxisd(-M_PI / 2, Eigen::Vector3d::UnitZ());
      Eigen::Quaterniond corrected_orientation = orientation_quat * orientation_offset;

      stamped_skeleton_marker.center.pose.orientation.x = corrected_orientation.x();
      stamped_skeleton_marker.center.pose.orientation.y = corrected_orientation.y();
      stamped_skeleton_marker.center.pose.orientation.z = corrected_orientation.z();
      stamped_skeleton_marker.center.pose.orientation.w = corrected_orientation.w();
    }
    else
    {
      stamped_skeleton_marker.center.pose.orientation.x = orientation_quat.x();
      stamped_skeleton_marker.center.pose.orientation.y = orientation_quat.y();
      stamped_skeleton_marker.center.pose.orientation.z = orientation_quat.z();
      stamped_skeleton_marker.center.pose.orientation.w = orientation_quat.w();
    }

    skeleton.markers.push_back(stamped_skeleton_marker);
  }

  skeleton.max_markers = skeleton.markers.size();
}

void rt_hmp_interfaces::Xsens2Smpl::add_skeleton_links(hiros_skeleton_msgs::msg::StampedSkeleton& skeleton,
                                                       const std::vector<int>& child_to_parent_list)
{
  // Create a map to find markers by their ID
  std::unordered_map<int, std::vector<hiros_skeleton_msgs::msg::Marker>::iterator> marker_map;
  for (auto it = skeleton.markers.begin(); it != skeleton.markers.end(); ++it)
  {
    marker_map[it->id] = it;
  }

  // Create a StampedSkeletonLink object for each link and add it to the skeleton
  for (int child_idx = 0; static_cast<size_t>(child_idx) < child_to_parent_list.size(); ++child_idx)
  {
    int parent_idx = child_to_parent_list[child_idx];
    if (parent_idx == -1)
    {
      continue;
    }

    // Find the parent and child markers
    auto parent_it = marker_map.find(parent_idx);
    auto child_it = marker_map.find(child_idx);
    // If either marker is not found, skip this link
    if (parent_it == marker_map.end() || child_it == marker_map.end())
    {
      continue;
    }

    const auto& parent_marker = *(parent_it->second);
    const auto& child_marker = *(child_it->second);

    // Create the link
    hiros_skeleton_msgs::msg::Link link;
    link.id = parent_idx * 1000 + child_idx;
    link.name = parent_marker.name + "_" + child_marker.name;
    link.parent_marker = parent_idx;
    link.child_marker = child_idx;
    assign_interpolated_point(link.center.pose.position, parent_marker.center.pose.position,
                              child_marker.center.pose.position, 0.5);
    link.center.pose.orientation = parent_marker.center.pose.orientation;

    skeleton.links.push_back(link);
  }

  skeleton.max_links = skeleton.links.size();
}

void rt_hmp_interfaces::Xsens2Smpl::assign_pose_to_transform(geometry_msgs::msg::TransformStamped& tf,
                                                             const std_msgs::msg::Header& header,
                                                             const std::string& frame_id_name,
                                                             const geometry_msgs::msg::Pose& pose)
{
  tf.header = header;
  tf.child_frame_id = frame_id_name;

  tf.transform.translation.x = pose.position.x;
  tf.transform.translation.y = pose.position.y;
  tf.transform.translation.z = pose.position.z;

  tf.transform.rotation.x = pose.orientation.x;
  tf.transform.rotation.y = pose.orientation.y;
  tf.transform.rotation.z = pose.orientation.z;
  tf.transform.rotation.w = pose.orientation.w;
}

void rt_hmp_interfaces::Xsens2Smpl::assign_centroid_from_markers(
    geometry_msgs::msg::Point& centroid, const std::vector<hiros_skeleton_msgs::msg::Marker>& markers)
{
  centroid.x = 0.0;
  centroid.y = 0.0;
  centroid.z = 0.0;

  // Check if markers vector is empty
  if (markers.empty())
  {
    return;
  }

  // Sum up all coordinates
  for (const auto& marker : markers)
  {
    centroid.x += marker.center.pose.position.x;
    centroid.y += marker.center.pose.position.y;
    centroid.z += marker.center.pose.position.z;
  }

  // Divide by the number of points to get the average
  double num_markers = static_cast<double>(markers.size());
  centroid.x /= num_markers;
  centroid.y /= num_markers;
  centroid.z /= num_markers;
}

void rt_hmp_interfaces::Xsens2Smpl::assign_interpolated_point(geometry_msgs::msg::Point& result,
                                                              const geometry_msgs::msg::Point& p1,
                                                              const geometry_msgs::msg::Point& p2, double t)
{
  result.x = p1.x + t * (p2.x - p1.x);
  result.y = p1.y + t * (p2.y - p1.y);
  result.z = p1.z + t * (p2.z - p1.z);
}

Eigen::Vector3d rt_hmp_interfaces::Xsens2Smpl::calculate_new_position(const geometry_msgs::msg::Pose& pose,
                                                                      const Eigen::Vector3d& movement_direction,
                                                                      const double distance)
{
  // Convert the pose orientation to a quaternion
  Eigen::Quaterniond orientation(pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);

  // Rotate the direction vector by the quaternion
  Eigen::Vector3d adjusted_direction = orientation * movement_direction;

  // Calculate the new position by moving in the rotated direction by the specified distance
  Eigen::Vector3d new_position(pose.position.x + adjusted_direction.x() * distance,
                               pose.position.y + adjusted_direction.y() * distance,
                               pose.position.z + adjusted_direction.z() * distance);

  return new_position;
}
