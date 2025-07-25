#ifndef RT_HMP_INTERFACES_XSENS2SMPLCORRECTOR_H
#define RT_HMP_INTERFACES_XSENS2SMPLCORRECTOR_H

#include <vector>
#include <string>
#include <unordered_map>

#include <Eigen/Dense>
#include <pybind11/pybind11.h>
#include <pybind11/embed.h>
#include <pybind11/stl.h>
#include <pybind11/numpy.h>
#include <pybind11/eigen.h>

#include <yaml-cpp/yaml.h>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/float64.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <hiros_skeleton_msgs/msg/stamped_skeleton.hpp>

namespace rt_hmp
{

class Xsens2SmplCorrector : public rclcpp::Node
{
public:
  Xsens2SmplCorrector();
  ~Xsens2SmplCorrector();

private:
  pybind11::object py_smpl_fk_;
  pybind11::object py_smpl_ik_;

  int smpl_num_keypoints_;
  std::vector<int> smpl_joint_indices_;
  std::vector<std::string> joint_names_;
  std::vector<std::vector<double>> smpl_offsets_;
  std::vector<int> smpl_parents_;

  std::unordered_map<std::string, std::string> mvn_names_to_smpl_names_mapping_;
  std::unordered_map<std::string, int> mvn_names_to_smpl_index_mapping_;
  std::vector<std::pair<std::string, std::string>> correction_pairs_;

  int smpl_left_wrist_idx_;
  int smpl_right_wrist_idx_;
  int smpl_left_hand_idx_;
  int smpl_right_hand_idx_;

  rclcpp::Subscription<hiros_skeleton_msgs::msg::StampedSkeleton>::SharedPtr skeleton_subscriber_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr skeleton_service_;

  std::vector<double> correction_factors_buffer_;

  rclcpp::TimerBase::SharedPtr computing_correction_timer_;
  double computing_correction_duration_;  // seconds
  bool is_computing_correction_{ false };

  // Correction factors storage and publishing
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr correction_factor_publisher_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_publisher_;
  std::string reference_frame_;

  void initialize();
  void skeleton_callback(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg);
  void start_computing_correction_callback(const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                           std::shared_ptr<std_srvs::srv::Trigger::Response> response);
  void publish_correction_markers(const std::vector<Eigen::Vector3d>& first_correction_pairs_positions,
                                  const std::vector<Eigen::Vector3d>& second_correction_pairs_positions);
  void publish_correction_factor();
};

}  // namespace rt_hmp

#endif