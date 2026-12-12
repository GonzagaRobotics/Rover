#pragma once

#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <vector>

#include "fine/pgr.hpp"

namespace PGR
{
/// ROS frontend for PGR, splitting each incoming cloud into ground and obstacle clouds
class FineNode : public rclcpp::Node
{
private:
  std::unique_ptr<Pgr> pgr_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;

  void cloud_cb(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg);

  /// Points are unlabelled (LABEL_NOT_CONSIDERED) on the way in
  static std::vector<Point> to_points(const sensor_msgs::msg::PointCloud2 & in);
  /// Unorganized cloud of only the points carrying the given label
  static sensor_msgs::msg::PointCloud2 to_msg(
    const std::vector<Point> & points, int label, const std_msgs::msg::Header & header);

public:
  FineNode();
};
}  // namespace PGR
