#ifndef RT_HMP_INTERFACES_XSENS2SMPL_H
#define RT_HMP_INTERFACES_XSENS2SMPL_H

#include <vector>
#include <string>
#include <unordered_map>
#include <fstream>

#include <Eigen/Dense>
#include <pybind11/pybind11.h>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/float64.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <hiros_skeleton_msgs/msg/marker.hpp>
#include <hiros_skeleton_msgs/msg/link.hpp>
#include <hiros_skeleton_msgs/msg/stamped_skeleton.hpp>
#include "rt_hmp_interfaces/msg/human_pose.hpp"

namespace rt_hmp
{

class Xsens2Smpl : public rclcpp::Node
{
public:
  Xsens2Smpl();
  ~Xsens2Smpl();

private:
  pybind11::object py_smpl_fk_;
  pybind11::object py_smpl_ik_;

  int skeleton_id_;
  bool publish_smpl_skeleton_;
  bool publish_smpl_skeleton_tfs_;

  int smpl_num_keypoints_;
  std::vector<int> smpl_joint_indices_;
  std::vector<std::string> joint_names_;
  std::vector<std::vector<double> > smpl_offsets_;
  std::vector<int> smpl_parents_;

  std::unordered_map<std::string, std::string> mvn_names_to_smpl_names_mapping_;
  std::unordered_map<std::string, int> mvn_names_to_smpl_index_mapping_;

  int smpl_left_wrist_idx_;
  int smpl_right_wrist_idx_;
  int smpl_left_hand_idx_;
  int smpl_right_hand_idx_;

  Eigen::MatrixX3d mvn_to_smpl_markers_matrix_;

  // Correction factor handling
  double correction_factor_;
  bool correction_factor_received_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr correction_factor_subscriber_;

  rclcpp::Subscription<hiros_skeleton_msgs::msg::StampedSkeleton>::SharedPtr skeleton_subscriber_;

  rclcpp::Publisher<rt_hmp_interfaces::msg::HumanPose>::SharedPtr human_pose_publisher_;
  rclcpp::Publisher<hiros_skeleton_msgs::msg::StampedSkeleton>::SharedPtr smpl_skeleton_publisher_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Optional timing log stream
  std::ofstream callback_times_csv_;

  void initialize();
  void correction_factor_callback(const std_msgs::msg::Float64::SharedPtr msg);
  void skeleton_callback(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg);

  void publish_smpl_human_pose(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg,
                               const geometry_msgs::msg::Point& translation, const Eigen::MatrixX3d& smpl_joints);

  void publish_smpl_skeleton(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg,
                             Eigen::MatrixX3d& smpl_joints, const Eigen::Vector3d translation);

  void publish_skeleton_tfs(const hiros_skeleton_msgs::msg::StampedSkeleton& skeleton);
};

}  // namespace rt_hmp

#endif