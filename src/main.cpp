#include "rt_hmp_interfaces/Xsens2Smpl.h"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rt_hmp_interfaces::Xsens2Smpl>());
  rclcpp::shutdown();
  exit(EXIT_SUCCESS);
}
