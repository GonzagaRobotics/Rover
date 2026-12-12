#include "fine/fine_node.hpp"

#include <algorithm>
#include <sensor_msgs/point_cloud2_iterator.hpp>

namespace PGR
{
FineNode::FineNode() : Node("fine_node", "auto")
{
  using namespace std::placeholders;

  const auto input_topic = declare_parameter<std::string>("input_topic", "/points");
  const auto ground_topic = declare_parameter<std::string>("ground_topic", "/pgr/ground");
  const auto obstacle_topic = declare_parameter<std::string>("obstacle_topic", "/pgr/obstacles");

  Params params;

  params.robot_radius = declare_parameter("robot_radius", 0.7);

  params.grid_half_extent = declare_parameter("grid_half_extent", 40.0);
  params.pillar_width = declare_parameter("pillar_width", 0.4);

  params.delta_minmax = declare_parameter("delta_minmax", 0.4);
  params.delta_env = declare_parameter("delta_env", 0.4);
  params.env_radius = declare_parameter("env_radius", 4);

  pgr_ = std::make_unique<Pgr>(params);

  ground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(ground_topic, 10);
  obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(obstacle_topic, 10);
  cloud_sub_ =
    create_subscription<sensor_msgs::msg::PointCloud2>(input_topic, 10, std::bind(&FineNode::cloud_cb, this, _1));
}

void FineNode::cloud_cb(sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
{
  const std::vector<Point> labelled = pgr_->process(to_points(*msg));

  ground_pub_->publish(to_msg(labelled, LABEL_GROUND, msg->header));
  obstacle_pub_->publish(to_msg(labelled, LABEL_OBJECT, msg->header));
}

std::vector<Point> FineNode::to_points(const sensor_msgs::msg::PointCloud2 & in)
{
  std::vector<Point> points;
  points.reserve(static_cast<size_t>(in.width) * in.height);

  sensor_msgs::PointCloud2ConstIterator<float> iter_x(in, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iter_y(in, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iter_z(in, "z");

  for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
    points.push_back({*iter_x, *iter_y, *iter_z, LABEL_NOT_CONSIDERED});
  }

  return points;
}

sensor_msgs::msg::PointCloud2 FineNode::to_msg(
  const std::vector<Point> & points, int label, const std_msgs::msg::Header & header)
{
  sensor_msgs::msg::PointCloud2 out;
  out.header = header;
  // Only binned points are labelled, and those are all finite
  out.is_dense = true;

  const auto has_label = [label](const Point & p) { return p.label == label; };

  sensor_msgs::PointCloud2Modifier modifier(out);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(std::count_if(points.begin(), points.end(), has_label));

  sensor_msgs::PointCloud2Iterator<float> iter_x(out, "x");
  sensor_msgs::PointCloud2Iterator<float> iter_y(out, "y");
  sensor_msgs::PointCloud2Iterator<float> iter_z(out, "z");

  for (const auto & p : points) {
    if (!has_label(p)) {
      continue;
    }

    *iter_x = p.x;
    *iter_y = p.y;
    *iter_z = p.z;

    ++iter_x;
    ++iter_y;
    ++iter_z;
  }

  return out;
}
}  // namespace PGR
