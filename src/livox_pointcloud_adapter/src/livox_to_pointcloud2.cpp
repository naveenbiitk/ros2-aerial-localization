#include <cstring>
#include <memory>
#include <string>

#include "livox_ros_driver2/msg/custom_msg.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/point_field.hpp"

namespace {

sensor_msgs::msg::PointField make_field(
    const std::string & name, uint32_t offset, uint8_t datatype, uint32_t count = 1)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = count;
  return field;
}

template<typename T>
void write_value(std::vector<uint8_t> & data, size_t offset, const T & value)
{
  std::memcpy(data.data() + offset, &value, sizeof(T));
}

}  // namespace

class LivoxToPointCloud2 : public rclcpp::Node
{
public:
  LivoxToPointCloud2()
  : Node("livox_to_pointcloud2")
  {
    input_topic_ = declare_parameter<std::string>("input_topic", "/livox/lidar");
    output_topic_ = declare_parameter<std::string>("output_topic", "/livox/points");
    output_frame_ = declare_parameter<std::string>("output_frame", "");

    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      output_topic_, rclcpp::SensorDataQoS());
    subscription_ = create_subscription<livox_ros_driver2::msg::CustomMsg>(
      input_topic_, rclcpp::SensorDataQoS(),
      std::bind(&LivoxToPointCloud2::callback, this, std::placeholders::_1));

    RCLCPP_INFO(
      get_logger(), "Converting %s to %s", input_topic_.c_str(), output_topic_.c_str());
  }

private:
  void callback(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header = msg->header;
    if (!output_frame_.empty()) {
      cloud.header.frame_id = output_frame_;
    }

    cloud.height = 1;
    cloud.width = msg->points.size();
    cloud.is_bigendian = false;
    cloud.is_dense = true;

    cloud.fields = {
      make_field("x", 0, sensor_msgs::msg::PointField::FLOAT32),
      make_field("y", 4, sensor_msgs::msg::PointField::FLOAT32),
      make_field("z", 8, sensor_msgs::msg::PointField::FLOAT32),
      make_field("intensity", 12, sensor_msgs::msg::PointField::FLOAT32),
      make_field("time", 16, sensor_msgs::msg::PointField::FLOAT32),
      make_field("ring", 20, sensor_msgs::msg::PointField::UINT16),
      make_field("tag", 22, sensor_msgs::msg::PointField::UINT8),
    };
    cloud.point_step = 24;
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.data.resize(cloud.row_step);

    for (size_t index = 0; index < msg->points.size(); ++index) {
      const auto & point = msg->points[index];
      const size_t base = index * cloud.point_step;
      const float intensity = static_cast<float>(point.reflectivity);
      const float time_ms = static_cast<float>(point.offset_time) * 1.0e-6f;
      const uint16_t ring = static_cast<uint16_t>(point.line);

      write_value(cloud.data, base + 0, point.x);
      write_value(cloud.data, base + 4, point.y);
      write_value(cloud.data, base + 8, point.z);
      write_value(cloud.data, base + 12, intensity);
      write_value(cloud.data, base + 16, time_ms);
      write_value(cloud.data, base + 20, ring);
      write_value(cloud.data, base + 22, point.tag);
    }

    publisher_->publish(cloud);
  }

  std::string input_topic_;
  std::string output_topic_;
  std::string output_frame_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LivoxToPointCloud2>());
  rclcpp::shutdown();
  return 0;
}

