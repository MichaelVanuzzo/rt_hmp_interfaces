#include "rt_hmp_interfaces/Xsens2Smpl.h"
#include "rt_hmp_interfaces/Utils.h"

#include <yaml-cpp/yaml.h>
#include <thread>
#include <chrono>
#include <filesystem>

#include <pybind11/pybind11.h>
#include <pybind11/embed.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>

namespace py = pybind11;

rt_hmp::Xsens2Smpl::Xsens2Smpl()
  : rclcpp::Node("xsens_2_smpl"), correction_factor_(1.0), correction_factor_received_(false)
{
  RCLCPP_INFO(this->get_logger(), "Node xsens_to_smpl started - waiting for correction factor");

  // Declare parameter for correction factor topic
  this->declare_parameter("correction_factor_topic", "");

  // Create subscription to correction factor topic
  auto correction_factor_topic = this->get_parameter("correction_factor_topic").as_string();
  if (!correction_factor_topic.empty())
  {
    correction_factor_subscriber_ = this->create_subscription<std_msgs::msg::Float64>(
        correction_factor_topic, rclcpp::QoS(10).transient_local(),
        std::bind(&Xsens2Smpl::correction_factor_callback, this, std::placeholders::_1));

    // Wait for correction factor
    RCLCPP_INFO(this->get_logger(), "Waiting for correction factor on topic: %s", correction_factor_topic.c_str());
    while (!correction_factor_received_ && rclcpp::ok())
    {
      rclcpp::spin_some(this->get_node_base_interface());
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }

    if (correction_factor_received_)
    {
      RCLCPP_INFO(this->get_logger(), "Correction factor received: %f", correction_factor_);
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Failed to receive correction factor, using default value: %f",
                  correction_factor_);
    }
  }
  else
  {
    RCLCPP_WARN(this->get_logger(), "No correction factor topic specified, using default value: %f",
                correction_factor_);
  }

  initialize();
}

rt_hmp::Xsens2Smpl::~Xsens2Smpl()
{
  if (callback_times_csv_.is_open())
  {
    callback_times_csv_.close();
  }

  // Shutdown the Python interpreter safely
  // Only finalize if the interpreter is still initialized
  if (Py_IsInitialized())
  {
    // Acquire the GIL before finalizing
    py::gil_scoped_acquire acquire;
    py::finalize_interpreter();
  }
}

void rt_hmp::Xsens2Smpl::initialize()
{
  RCLCPP_INFO(this->get_logger(), "Node xsens_to_smpl started");

  // Declare parameters
  this->declare_parameter("input_mvn_skeleton_topic", "");
  this->declare_parameter("output_human_pose_topic", "");
  this->declare_parameter("output_smpl_skeleton_topic", "");
  this->declare_parameter("skeleton_id", -1);
  this->declare_parameter("publish_smpl_skeleton_tfs", false);
  this->declare_parameter("mvn2smpl_mapping_file_path", "");
  this->declare_parameter("timing_log_dir", "");

  // Optional timing CSV logging
  auto timing_log_dir = rt_hmp::expand_user(this->get_parameter("timing_log_dir").as_string());
  if (!timing_log_dir.empty())
  {
    std::filesystem::create_directories(timing_log_dir);
    auto csv_path = std::filesystem::path(timing_log_dir) / "xsens2smpl_callback_times.csv";
    callback_times_csv_.open(csv_path, std::ios::app);
    if (callback_times_csv_.is_open())
    {
      RCLCPP_INFO(this->get_logger(), "Logging timing data to: %s", csv_path.c_str());
    }
    else
    {
      RCLCPP_WARN(this->get_logger(), "Unable to open %s for writing", csv_path.c_str());
    }
  }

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

  // Import the hmp_utils module and retrieve SMPL constants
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

  // Apply correction factor to smpl offsets
  for (auto& offset : smpl_offsets_)
  {
    for (auto& value : offset)
    {
      value *= correction_factor_;
    }
  }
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

  mvn_to_smpl_markers_matrix_.resize(smpl_num_keypoints_, 3);

  py_smpl_fk_ = hmp_utils_module.attr("ForwardKinematics")(smpl_offsets, smpl_parents,
                                                           py::arg("correction_factor") = correction_factor_);
  py_smpl_fk_.attr("set_body_model_type")(body_model_type);

  py_smpl_ik_ = hmp_utils_module.attr("InverseKinematics")(smpl_offsets, smpl_parents,
                                                           py::arg("correction_factor") = correction_factor_);
  py_smpl_ik_.attr("set_body_model_type")(body_model_type);

  RCLCPP_INFO(this->get_logger(), "Initialization complete.");
}

void rt_hmp::Xsens2Smpl::correction_factor_callback(const std_msgs::msg::Float64::SharedPtr msg)
{
  correction_factor_ = msg->data;
  correction_factor_received_ = true;
  RCLCPP_INFO(this->get_logger(), "Correction factor received: %f", correction_factor_);
}

void rt_hmp::Xsens2Smpl::skeleton_callback(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg)
{
  int64_t starting_time = callback_times_csv_.is_open() ? this->now().nanoseconds() : 0;

  // get translation from the first marker
  geometry_msgs::msg::Point translation = msg->markers[0].center.pose.position;

  // subtract the smpl pelvis offset to make the pelvis coincide with the StampedSkeleton's
  translation.x -= smpl_offsets_[0][0];
  translation.y -= smpl_offsets_[0][1];
  translation.z -= smpl_offsets_[0][2];

  // Iterate over the markers in the mvn skeleton and map them to the smpl skeleton
  for (const auto& mvn_marker : msg->markers)
  {
    if (auto it = mvn_names_to_smpl_index_mapping_.find(mvn_marker.name); it != mvn_names_to_smpl_index_mapping_.end())
    {
      int smpl_marker_idx = it->second;
      mvn_to_smpl_markers_matrix_.row(smpl_marker_idx) = Eigen::Vector3d(
          mvn_marker.center.pose.position.x, mvn_marker.center.pose.position.y, mvn_marker.center.pose.position.z);

      // Add left and right hand markers to the smpl markers based on the wrist markers orientation and position
      if (smpl_marker_idx == smpl_left_wrist_idx_)
      {
        mvn_to_smpl_markers_matrix_.row(smpl_left_hand_idx_) =
            calculate_new_position(mvn_marker.center.pose, Eigen::Vector3d(0, 1, 0), 0.1);
      }

      if (smpl_marker_idx == smpl_right_wrist_idx_)
      {
        mvn_to_smpl_markers_matrix_.row(smpl_right_hand_idx_) =
            calculate_new_position(mvn_marker.center.pose, Eigen::Vector3d(0, -1, 0), 0.1);
      }
    }
  }

  // Compute inverse kinematics
  auto smpl_joints = py_smpl_ik_.attr("compute_ik")(py::EigenDRef<const Eigen::MatrixX3d>(mvn_to_smpl_markers_matrix_),
                                                    smpl_joint_indices_,
                                                    false);  // false = ignore root joint

  // Convert smpl_joints to Eigen::MatrixX3f
  Eigen::MatrixX3d smpl_joints_matrix = smpl_joints.cast<Eigen::MatrixX3d>();

  // Publish the human pose
  publish_smpl_human_pose(msg, translation, smpl_joints_matrix);

  if (callback_times_csv_.is_open())
  {
    int64_t ending_time = this->now().nanoseconds();
    int64_t timestamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    callback_times_csv_ << timestamp << "," << starting_time << "," << ending_time << "\n";
  }

  // Publish the smpl skeleton if requested
  if (publish_smpl_skeleton_)
  {
    publish_smpl_skeleton(msg, smpl_joints_matrix, Eigen::Vector3d(translation.x, translation.y, translation.z));
  }
}

void rt_hmp::Xsens2Smpl::publish_smpl_human_pose(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg,
                                                 const geometry_msgs::msg::Point& translation,
                                                 const Eigen::MatrixX3d& smpl_joints)
{
  rt_hmp_interfaces::msg::HumanPose pose_msg;
  pose_msg.header = msg->header;
  pose_msg.body_model_type = "smpl";
  pose_msg.trans = translation;
  pose_msg.num_joints = smpl_joints.rows();

  // Convert the smpl_joints matrix into a flattened vector
  pose_msg.rots.resize(smpl_joints.size());
  for (int i = 0; i < smpl_joints.rows(); ++i)
  {
    for (int j = 0; j < smpl_joints.cols(); ++j)
    {
      pose_msg.rots[i * smpl_joints.cols() + j] = smpl_joints(i, j);
    }
  }

  human_pose_publisher_->publish(pose_msg);
}

void rt_hmp::Xsens2Smpl::publish_smpl_skeleton(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg,
                                               Eigen::MatrixX3d& smpl_joints, const Eigen::Vector3d translation)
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
  add_skeleton_markers(smpl_skeleton_msg.markers, smpl_skeleton_msg.max_markers, smpl_markers_matrix, smpl_joints,
                       joint_names_, true);
  add_skeleton_links(smpl_skeleton_msg.markers, smpl_skeleton_msg.links, smpl_skeleton_msg.max_links, smpl_parents_);

  // Compute the centroid of marker positions
  assign_centroid_from_markers(smpl_skeleton_msg.bounding_box.center.pose.position, smpl_skeleton_msg.markers);

  smpl_skeleton_publisher_->publish(smpl_skeleton_msg);

  // Publish the tf messages if requested
  if (publish_smpl_skeleton_tfs_)
  {
    publish_skeleton_tfs(smpl_skeleton_msg);
  }
}

void rt_hmp::Xsens2Smpl::publish_skeleton_tfs(const hiros_skeleton_msgs::msg::StampedSkeleton& skeleton)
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
