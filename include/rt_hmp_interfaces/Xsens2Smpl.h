#ifndef rt_hmp_interfaces_Xsens2Smpl_h
#define rt_hmp_interfaces_Xsens2Smpl_h

#include <vector>
#include <string>
#include <unordered_map>

#include <Eigen/Dense>
#include <pybind11/pybind11.h>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include <std_msgs/msg/header.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include "rt_hmp_interfaces/msg/human_pose.hpp"
#include "hiros_skeleton_msgs/msg/marker.hpp"
#include "hiros_skeleton_msgs/msg/link.hpp"
#include "hiros_skeleton_msgs/msg/stamped_skeleton.hpp"

namespace rt_hmp_interfaces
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

  rclcpp::Subscription<hiros_skeleton_msgs::msg::StampedSkeleton>::SharedPtr skeleton_subscriber_;

  rclcpp::Publisher<rt_hmp_interfaces::msg::HumanPose>::SharedPtr human_pose_publisher_;
  rclcpp::Publisher<hiros_skeleton_msgs::msg::StampedSkeleton>::SharedPtr smpl_skeleton_publisher_;

  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  void initialize();
  void skeleton_callback(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg);

  void publish_human_pose(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg,
                          const geometry_msgs::msg::Point& translation, const Eigen::MatrixX3d& smpl_joints);

  void publish_smpl_skeleton(const hiros_skeleton_msgs::msg::StampedSkeleton::SharedPtr msg,
                             Eigen::MatrixX3d& smpl_joints, const Eigen::Vector3d translation);

  void publish_smpl_skeleton_tfs(const hiros_skeleton_msgs::msg::StampedSkeleton& skeleton);

  static void add_smpl_skeleton_markers(hiros_skeleton_msgs::msg::StampedSkeleton& skeleton,
                                        const Eigen::MatrixXd& markers, const Eigen::MatrixXd& angles,
                                        const std::vector<std::string>& marker_names);
  static void add_skeleton_links(hiros_skeleton_msgs::msg::StampedSkeleton& skeleton,
                                 const std::vector<int>& marker_parents);

  static void assign_pose_to_transform(geometry_msgs::msg::TransformStamped& tf, const std_msgs::msg::Header& header,
                                       const std::string& frame_id_name, const geometry_msgs::msg::Pose& pose);
  static void assign_centroid_from_markers(geometry_msgs::msg::Point& centroid,
                                           const std::vector<hiros_skeleton_msgs::msg::Marker>& markers);
  static void assign_interpolated_point(geometry_msgs::msg::Point& result, const geometry_msgs::msg::Point& p1,
                                        const geometry_msgs::msg::Point& p2, double t);

  static Eigen::Vector3d calculate_new_position(const geometry_msgs::msg::Pose& pose,
                                                const Eigen::Vector3d& movement_direction, const double distance);
};

}  // namespace rt_hmp_interfaces

#endif