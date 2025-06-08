#ifndef RT_HMP_UTILS_H
#define RT_HMP_UTILS_H

#include <vector>
#include <string>

#include <Eigen/Dense>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <hiros_skeleton_msgs/msg/stamped_skeleton.hpp>
#include <hiros_skeleton_msgs/msg/marker.hpp>
#include <hiros_skeleton_msgs/msg/link.hpp>

namespace rt_hmp
{
std::string expand_user(const std::string& path);

void add_skeleton_markers(std::vector<hiros_skeleton_msgs::msg::Marker>& skeleton_markers,
                          uint32_t& skeleton_max_markers, const Eigen::MatrixXd& markers, const Eigen::MatrixXd& angles,
                          const std::vector<std::string>& marker_names, bool is_smpl);
void add_skeleton_links(std::vector<hiros_skeleton_msgs::msg::Marker>& skeleton_markers,
                        std::vector<hiros_skeleton_msgs::msg::Link>& skeleton_links, uint32_t& skeleton_max_links,
                        const std::vector<int>& child_to_parent_list);

void assign_pose_to_transform(geometry_msgs::msg::TransformStamped& tf, const std_msgs::msg::Header& header,
                              const std::string& frame_id_name, const geometry_msgs::msg::Pose& pose);
void assign_centroid_from_markers(geometry_msgs::msg::Point& centroid,
                                  const std::vector<hiros_skeleton_msgs::msg::Marker>& markers);
void assign_interpolated_point(geometry_msgs::msg::Point& result, const geometry_msgs::msg::Point& p1,
                               const geometry_msgs::msg::Point& p2, double t);

Eigen::Vector3d calculate_new_position(const geometry_msgs::msg::Pose& pose, const Eigen::Vector3d& movement_direction,
                                       const double distance);

template <typename T>
void resampleArray(const std::vector<T>& data, const std::vector<int64_t>& input_times,
                   const std::vector<int64_t>& output_times, std::vector<T>& output)
{
  output.clear();
  output.reserve(output_times.size());

  // Track position in input array
  size_t current_idx = 0;

  // Iterate through each output time
  for (const auto& t : output_times)
  {
    // If the output time is before the first input time, use the first input data
    if (t <= input_times.front())
    {
      output.push_back(data.front());
      continue;
    }

    // If the output time is after the last input time, use the last input data
    if (t >= input_times.back())
    {
      output.push_back(data.back());
      continue;
    }

    // Find the appropriate input data for interpolation
    while (current_idx + 1 < input_times.size() && input_times[current_idx + 1] <= t)
    {
      current_idx++;
    }

    // Calculate interpolation weight
    double alpha = static_cast<double>(t - input_times[current_idx]) /
                   static_cast<double>(input_times[current_idx + 1] - input_times[current_idx]);

    // Perform interpolation
    output.push_back(data[current_idx] * (1.0 - alpha) + data[current_idx + 1] * alpha);
  }
}

}  // namespace rt_hmp

#endif