#include "fine/fine_node.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);

  rclcpp::spin(std::make_shared<PGR::FineNode>());

  rclcpp::shutdown();
  return 0;
}
