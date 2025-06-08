#include "rt_hmp_interfaces/Utils.h"

std::string rt_hmp::expand_user(const std::string& path)
{
  if (!path.empty() && path[0] == '~')
  {
    const char* home = std::getenv("HOME");
    if (home)
    {
      return std::string(home) + path.substr(1);
    }
  }
  return path;
}

void rt_hmp::add_skeleton_markers(std::vector<hiros_skeleton_msgs::msg::Marker>& skeleton_markers,
                                  uint32_t& skeleton_max_markers, const Eigen::MatrixXd& markers,
                                  const Eigen::MatrixXd& angles, const std::vector<std::string>& marker_names,
                                  bool is_smpl)
{
  const size_t marker_count = markers.rows();
  skeleton_markers.resize(marker_count);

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
    if (marker_idx == 0 && is_smpl)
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

    skeleton_markers[marker_idx] = stamped_skeleton_marker;
  }

  skeleton_max_markers = skeleton_markers.size();
}

void rt_hmp::add_skeleton_links(std::vector<hiros_skeleton_msgs::msg::Marker>& skeleton_markers,
                                std::vector<hiros_skeleton_msgs::msg::Link>& skeleton_links,
                                uint32_t& skeleton_max_links, const std::vector<int>& child_to_parent_list)
{
  // Create a map to find markers by their ID
  std::unordered_map<int, std::vector<hiros_skeleton_msgs::msg::Marker>::iterator> marker_map;
  for (auto it = skeleton_markers.begin(); it != skeleton_markers.end(); ++it)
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

    skeleton_links.push_back(link);
  }

  skeleton_max_links = skeleton_links.size();
}

void rt_hmp::assign_pose_to_transform(geometry_msgs::msg::TransformStamped& tf, const std_msgs::msg::Header& header,
                                      const std::string& frame_id_name, const geometry_msgs::msg::Pose& pose)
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

void rt_hmp::assign_centroid_from_markers(geometry_msgs::msg::Point& centroid,
                                          const std::vector<hiros_skeleton_msgs::msg::Marker>& markers)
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

void rt_hmp::assign_interpolated_point(geometry_msgs::msg::Point& result, const geometry_msgs::msg::Point& p1,
                                       const geometry_msgs::msg::Point& p2, double t)
{
  result.x = p1.x + t * (p2.x - p1.x);
  result.y = p1.y + t * (p2.y - p1.y);
  result.z = p1.z + t * (p2.z - p1.z);
}

Eigen::Vector3d rt_hmp::calculate_new_position(const geometry_msgs::msg::Pose& pose,
                                               const Eigen::Vector3d& movement_direction, const double distance)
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
