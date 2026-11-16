#include "rt_hmp_interfaces/Xsens2SmplCorrector.h"
#include "rt_hmp_interfaces/Utils.h"

namespace py = pybind11;

rt_hmp::Xsens2SmplCorrector::Xsens2SmplCorrector() : rclcpp::Node("xsens_2_smpl_corrector")
{
  initialize();
}

rt_hmp::Xsens2SmplCorrector::~Xsens2SmplCorrector()
{
  // Shutdown the Python interpreter safely
  if (Py_IsInitialized())
  {
    py::gil_scoped_acquire acquire;
    py::finalize_interpreter();
  }
}

void rt_hmp::Xsens2SmplCorrector::initialize()
{
  RCLCPP_INFO(this->get_logger(), "Node xsens_to_smpl_corrector started");

  // Declare parameters
  this->declare_parameter("input_mvn_skeleton_topic", "");
  this->declare_parameter("mvn2smpl_mapping_file_path", "");
  this->declare_parameter("listening_duration_seconds", 2.0);
  this->declare_parameter("correction_service_name", "start_computing_correction");
  this->declare_parameter("correction_links_markers_topic", "");
  this->declare_parameter("correction_factor_topic", "");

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

      YAML::Node correction_pairs = config["correction_pairs"];
      for (const auto& it : correction_pairs)
      {
        correction_pairs_.push_back(std::pair(it.first.as<std::string>(), it.second.as<std::string>()));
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
      input_mvn_skeleton_topic, 10, std::bind(&Xsens2SmplCorrector::skeleton_callback, this, std::placeholders::_1));

  // Create service to start/stop skeleton listening
  auto service_name = this->get_parameter("correction_service_name").as_string();
  skeleton_service_ = this->create_service<std_srvs::srv::Trigger>(
      service_name, std::bind(&Xsens2SmplCorrector::start_computing_correction_callback, this, std::placeholders::_1,
                              std::placeholders::_2));

  // Get duration parameter
  computing_correction_duration_ = this->get_parameter("listening_duration_seconds").as_double();

  // Create correction factors publisher
  auto correction_factors_topic = this->get_parameter("correction_factor_topic").as_string();
  correction_factor_publisher_ =
      this->create_publisher<std_msgs::msg::Float64>(correction_factors_topic, rclcpp::QoS(10).transient_local());

  // Create marker publisher if topic is specified
  auto correction_links_topic = this->get_parameter("correction_links_markers_topic").as_string();
  if (!correction_links_topic.empty())
  {
    marker_publisher_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(correction_links_topic, 10);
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

void rt_hmp::Xsens2SmplCorrector::start_computing_correction_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request;  // Suppress unused parameter warning

  if (is_computing_correction_)
  {
    response->success = false;
    response->message = "Already computing correction factors";
    return;
  }

  // Clear previous correction factors buffer
  correction_factors_buffer_.clear();

  // Start listening
  is_computing_correction_ = true;

  // Create timer to stop listening after specified duration
  computing_correction_timer_ =
      this->create_wall_timer(std::chrono::duration<double>(computing_correction_duration_), [this]() {
        is_computing_correction_ = false;
        computing_correction_timer_->cancel();
        publish_correction_factor();
        correction_factors_buffer_.clear();  // Clear the buffer after publishing
        RCLCPP_INFO(this->get_logger(), "Stopped computing correction factors.");
      });

  response->success = true;
  response->message =
      "Started computing correction factors for " + std::to_string(computing_correction_duration_) + " seconds";

  RCLCPP_INFO(this->get_logger(), "Started computing correction factors.");
}

void rt_hmp::Xsens2SmplCorrector::skeleton_callback(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg)
{
  reference_frame_ = msg->header.frame_id;

  // get translation from the first marker
  geometry_msgs::msg::Point translation = msg->markers[0].center.pose.position;

  // subtract the smpl pelvis offset to make the pelvis coincide with the StampedSkeleton's
  translation.x -= smpl_offsets_[0][0];
  translation.y -= smpl_offsets_[0][1];
  translation.z -= smpl_offsets_[0][2];

  // Initialize array to store the markers in smpl format
  Eigen::MatrixX3d mvn_to_smpl_markers_matrix(smpl_num_keypoints_, 3);

  // Initialize correction pairs positions vector
  std::vector<Eigen::Vector3d> mvn_correction_pairs_positions(correction_pairs_.size() * 2);
  std::vector<Eigen::Vector3d> smpl_correction_pairs_positions(correction_pairs_.size() * 2);

  // Initialize vectors to store distances for correction pairs
  std::vector<double> mvn_distances;
  std::vector<double> smpl_distances;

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

      // Check if this marker is part of any correction pairs
      for (size_t pair_idx = 0; pair_idx < correction_pairs_.size(); ++pair_idx)
      {
        const auto& pair = correction_pairs_[pair_idx];
        if (pair.first == mvn_names_to_smpl_names_mapping_[mvn_marker.name] && pair.first != "pelvis")
        {
          mvn_correction_pairs_positions[pair_idx * 2] = Eigen::Vector3d(
              mvn_marker.center.pose.position.x, mvn_marker.center.pose.position.y, mvn_marker.center.pose.position.z);
        }
        else if (pair.second == mvn_names_to_smpl_names_mapping_[mvn_marker.name] && pair.second != "pelvis")
        {
          mvn_correction_pairs_positions[pair_idx * 2 + 1] = Eigen::Vector3d(
              mvn_marker.center.pose.position.x, mvn_marker.center.pose.position.y, mvn_marker.center.pose.position.z);
        }
      }
    }

    if (mvn_marker.name == "jPelvis")
    {
      for (size_t pair_idx = 0; pair_idx < correction_pairs_.size(); ++pair_idx)
      {
        const auto& pair = correction_pairs_[pair_idx];
        if (pair.first == "pelvis")
        {
          mvn_correction_pairs_positions[pair_idx * 2] = Eigen::Vector3d(
              mvn_marker.center.pose.position.x, mvn_marker.center.pose.position.y, mvn_marker.center.pose.position.z);
        }
        if (pair.second == "pelvis")
        {
          mvn_correction_pairs_positions[pair_idx * 2 + 1] = Eigen::Vector3d(
              mvn_marker.center.pose.position.x, mvn_marker.center.pose.position.y, mvn_marker.center.pose.position.z);
        }
      }
    }
  }

  for (size_t idx = 0; idx < correction_pairs_.size(); ++idx)
  {
    mvn_distances.push_back(
        (mvn_correction_pairs_positions[idx * 2] - mvn_correction_pairs_positions[idx * 2 + 1]).norm());
  }

  // Compute inverse kinematics
  auto smpl_joints = py_smpl_ik_.attr("compute_ik")(py::EigenDRef<const Eigen::MatrixX3d>(mvn_to_smpl_markers_matrix),
                                                    smpl_joint_indices_,
                                                    false);  // false = ignore root joint

  // Convert smpl_joints to Eigen::MatrixX3f
  Eigen::MatrixX3d smpl_joints_matrix = smpl_joints.cast<Eigen::MatrixX3d>();

  // Compute forward kinematics to get marker positions (smpl_joints need to be non-const)
  auto smpl_markers =
      py_smpl_fk_.attr("compute_fk")(py::EigenDRef<Eigen::MatrixX3d>(smpl_joints_matrix), true,
                                     py::EigenDRef<const Eigen::Vector3d>(Eigen::Vector3d(
                                         translation.x, translation.y, translation.z)));  // true = apply root rotation

  // Convert smpl_markers to Eigen::MatrixX3d
  Eigen::MatrixX3d smpl_markers_matrix = smpl_markers.cast<Eigen::MatrixX3d>();

  for (size_t idx = 0; idx < correction_pairs_.size(); ++idx)
  {
    const auto& [first, second] = correction_pairs_[idx];

    auto first_it = std::find(joint_names_.begin(), joint_names_.end(), first);
    auto second_it = std::find(joint_names_.begin(), joint_names_.end(), second);

    if (first_it == joint_names_.end() || second_it == joint_names_.end())
    {
      RCLCPP_ERROR(this->get_logger(), "Correction pair '%s' and '%s' not found in joint names", first.c_str(),
                   second.c_str());
      rclcpp::shutdown();
      throw std::runtime_error("Correction pair not found in joint names");
    }

    int first_idx = std::distance(joint_names_.begin(), first_it);
    int second_idx = std::distance(joint_names_.begin(), second_it);

    smpl_correction_pairs_positions[idx * 2] = smpl_markers_matrix.row(first_idx);
    smpl_correction_pairs_positions[idx * 2 + 1] = smpl_markers_matrix.row(second_idx);

    smpl_distances.push_back((smpl_markers_matrix.row(first_idx) - smpl_markers_matrix.row(second_idx)).norm());
  }

  // Check if we should process skeleton data
  if (is_computing_correction_)
  {
    std::vector<double> correction_factors(mvn_distances.size());
    for (size_t i = 0; i < mvn_distances.size(); ++i)
    {
      correction_factors[i] = mvn_distances[i] / smpl_distances[i];
    }

    // Store correction factors in buffer
    double sum = std::accumulate(correction_factors.begin(), correction_factors.end(), 0.0);
    correction_factors_buffer_.push_back(sum / correction_factors.size());
  }

  // Publish markers if enabled
  if (marker_publisher_)
  {
    publish_correction_markers(mvn_correction_pairs_positions, smpl_correction_pairs_positions);
  }
}

void rt_hmp::Xsens2SmplCorrector::publish_correction_markers(
    const std::vector<Eigen::Vector3d>& first_correction_pairs_positions,
    const std::vector<Eigen::Vector3d>& second_correction_pairs_positions)
{
  visualization_msgs::msg::MarkerArray marker_array;
  auto stamp = this->get_clock()->now();

  // Helper lambda to create sphere markers
  auto create_sphere_marker = [&](const Eigen::Vector3d& pos, int id, const std::string& ns, float r, float g,
                                  float b) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = reference_frame_;
    marker.header.stamp = stamp;
    marker.ns = ns;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::SPHERE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = pos.x();
    marker.pose.position.y = pos.y();
    marker.pose.position.z = pos.z();
    marker.pose.orientation.w = 1.0;
    marker.scale.x = marker.scale.y = marker.scale.z = 0.05;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = 1.0;
    return marker;
  };

  // Helper lambda to create line markers
  auto create_line_marker = [&](const Eigen::Vector3d& pos1, const Eigen::Vector3d& pos2, int id, const std::string& ns,
                                float r, float g, float b) {
    visualization_msgs::msg::Marker line_marker;
    line_marker.header.frame_id = reference_frame_;
    line_marker.header.stamp = stamp;
    line_marker.ns = ns;
    line_marker.id = id;
    line_marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
    line_marker.action = visualization_msgs::msg::Marker::ADD;
    line_marker.scale.x = 0.01;
    line_marker.color.r = r;
    line_marker.color.g = g;
    line_marker.color.b = b;
    line_marker.color.a = 1.0;

    geometry_msgs::msg::Point point1, point2;
    point1.x = pos1.x();
    point1.y = pos1.y();
    point1.z = pos1.z();
    point2.x = pos2.x();
    point2.y = pos2.y();
    point2.z = pos2.z();
    line_marker.points = { point1, point2 };
    return line_marker;
  };

  // Process both sets of correction pairs
  for (size_t i = 0; i < correction_pairs_.size(); ++i)
  {
    // First set of correction pairs (MVN) - Red/Green markers, Blue lines
    marker_array.markers.push_back(
        create_sphere_marker(first_correction_pairs_positions[i * 2], i * 2, "mvn_correction_pairs", 1.0, 0.0, 0.0));
    marker_array.markers.push_back(create_sphere_marker(first_correction_pairs_positions[i * 2 + 1], i * 2 + 1,
                                                        "mvn_correction_pairs", 0.0, 1.0, 0.0));
    marker_array.markers.push_back(
        create_line_marker(first_correction_pairs_positions[i * 2], first_correction_pairs_positions[i * 2 + 1],
                           (i * 2 + 1) * 1000 + (i * 2), "mvn_correction_pairs", 0.0, 0.0, 1.0));

    // Second set of correction pairs (SMPL) - Orange/Purple markers, Yellow lines
    marker_array.markers.push_back(create_sphere_marker(second_correction_pairs_positions[i * 2], i * 2 + 1000000,
                                                        "smpl_correction_pairs", 1.0, 0.5, 0.0));
    marker_array.markers.push_back(create_sphere_marker(second_correction_pairs_positions[i * 2 + 1],
                                                        i * 2 + 1 + 1000000, "smpl_correction_pairs", 0.5, 0.0, 1.0));
    marker_array.markers.push_back(
        create_line_marker(second_correction_pairs_positions[i * 2], second_correction_pairs_positions[i * 2 + 1],
                           (i * 2 + 1) * 1000 + (i * 2) + 1000000, "smpl_correction_pairs", 1.0, 1.0, 0.0));
  }

  marker_publisher_->publish(marker_array);
}

void rt_hmp::Xsens2SmplCorrector::publish_correction_factor()
{
  if (correction_factors_buffer_.empty())
  {
    RCLCPP_WARN(this->get_logger(), "No correction factors collected");
    return;
  }

  if (correction_factors_buffer_.size() < (20 * computing_correction_duration_))
  {
    RCLCPP_WARN(this->get_logger(), "Not enough correction factors collected, expected at least %d",
                static_cast<int>(20 * computing_correction_duration_));
    return;
  }

  std_msgs::msg::Float64 msg;
  double sum = std::accumulate(correction_factors_buffer_.begin(), correction_factors_buffer_.end(), 0.0);
  msg.data = sum / correction_factors_buffer_.size();

  correction_factor_publisher_->publish(msg);

  RCLCPP_INFO(this->get_logger(), "Averaged correction factor: %f", msg.data);
}
