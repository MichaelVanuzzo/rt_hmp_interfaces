#include "rt_hmp_interfaces/Xsens2SmplCorrector.h"

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rt_hmp::Xsens2SmplCorrector>());
  rclcpp::shutdown();
  exit(EXIT_SUCCESS);
}
