#include <memory>
#include <string>

#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "tf2_eigen/tf2_eigen.hpp"
#include "tf2_ros/transform_broadcaster.h"

class MapRelocalizationNode : public rclcpp::Node
{
public:
  MapRelocalizationNode()
  : Node("map_relocalization"),
    map_(new pcl::PointCloud<pcl::PointXYZ>()),
    scan_(new pcl::PointCloud<pcl::PointXYZ>()),
    map_to_odom_(Eigen::Matrix4f::Identity())
  {
    map_path_ = declare_parameter<std::string>("map_path", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    odom_frame_ = declare_parameter<std::string>("odom_frame", "odom");
    scan_topic_ = declare_parameter<std::string>("scan_topic", "/cloud_registered");
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/aft_mapped_to_init");
    map_to_odom_topic_ = declare_parameter<std::string>("map_to_odom_topic", "/map_to_odom");
    voxel_size_ = declare_parameter<double>("voxel_size", 0.5);
    max_correspondence_distance_ = declare_parameter<double>("max_correspondence_distance", 2.0);
    transformation_epsilon_ = declare_parameter<double>("transformation_epsilon", 1.0e-6);
    fitness_epsilon_ = declare_parameter<double>("fitness_epsilon", 1.0e-4);
    max_iterations_ = declare_parameter<int>("max_iterations", 40);
    auto_initialize_ = declare_parameter<bool>("auto_initialize", true);

    if (!load_map()) {
      throw std::runtime_error("Failed to load map: " + map_path_);
    }

    map_to_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>(map_to_odom_topic_, 10);
    scan_in_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/current_scan_in_map", 10);
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map", rclcpp::QoS(1).transient_local());
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

    scan_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      scan_topic_, rclcpp::SensorDataQoS(),
      std::bind(&MapRelocalizationNode::scan_callback, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 50,
      std::bind(&MapRelocalizationNode::odom_callback, this, std::placeholders::_1));
    initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&MapRelocalizationNode::initial_pose_callback, this, std::placeholders::_1));
    service_ = create_service<std_srvs::srv::Trigger>(
      "run_relocalization",
      std::bind(
        &MapRelocalizationNode::service_callback,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    publish_map();
  }

private:
  bool load_map()
  {
    if (map_path_.empty()) {
      RCLCPP_ERROR(get_logger(), "map_path parameter is empty");
      return false;
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_map(new pcl::PointCloud<pcl::PointXYZ>());
    if (pcl::io::loadPCDFile(map_path_, *raw_map) != 0) {
      RCLCPP_ERROR(get_logger(), "Unable to read PCD map: %s", map_path_.c_str());
      return false;
    }
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(raw_map);
    voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel.filter(*map_);
    RCLCPP_INFO(
      get_logger(), "Loaded map %s: %zu raw points, %zu filtered points",
      map_path_.c_str(), raw_map->size(), map_->size());
    return !map_->empty();
  }

  void publish_map()
  {
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*map_, output);
    output.header.frame_id = map_frame_;
    output.header.stamp = now();
    map_pub_->publish(output);
  }

  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    latest_odom_ = *msg;
    have_odom_ = true;
  }

  void initial_pose_callback(
    const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
  {
    if (!have_odom_) {
      RCLCPP_WARN(get_logger(), "Initial pose received before odometry; waiting for odometry");
      return;
    }
    const Eigen::Isometry3d map_to_base = pose_to_eigen(msg->pose.pose);
    const Eigen::Isometry3d odom_to_base = pose_to_eigen(latest_odom_.pose.pose);
    map_to_odom_ = (map_to_base * odom_to_base.inverse()).matrix().cast<float>();
    initialized_ = true;
    publish_transform(msg->header.stamp);
  }

  Eigen::Isometry3d pose_to_eigen(const geometry_msgs::msg::Pose & pose)
  {
    Eigen::Quaterniond rotation(
      pose.orientation.w,
      pose.orientation.x,
      pose.orientation.y,
      pose.orientation.z);
    if (rotation.norm() == 0.0) {
      rotation = Eigen::Quaterniond::Identity();
    } else {
      rotation.normalize();
    }
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    transform.linear() = rotation.toRotationMatrix();
    transform.translation() = Eigen::Vector3d(
      pose.position.x,
      pose.position.y,
      pose.position.z);
    return transform;
  }

  void scan_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    pcl::fromROSMsg(*msg, *scan_);
    latest_scan_stamp_ = msg->header.stamp;
    have_scan_ = !scan_->empty();
    if (auto_initialize_ && !initialized_ && have_scan_ && have_odom_) {
      initialized_ = true;
    }
    if (initialized_) {
      run_icp();
    }
  }

  void service_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request>,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
  {
    if (!have_scan_) {
      response->success = false;
      response->message = "No scan has been received";
      return;
    }
    response->success = run_icp();
    response->message = response->success ? "Relocalization complete" : "ICP did not converge";
  }

  bool run_icp()
  {
    pcl::PointCloud<pcl::PointXYZ>::Ptr filtered_scan(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(scan_);
    voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel.filter(*filtered_scan);
    if (filtered_scan->empty()) {
      RCLCPP_WARN(get_logger(), "Filtered scan is empty");
      return false;
    }

    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(filtered_scan);
    icp.setInputTarget(map_);
    icp.setMaxCorrespondenceDistance(max_correspondence_distance_);
    icp.setTransformationEpsilon(transformation_epsilon_);
    icp.setEuclideanFitnessEpsilon(fitness_epsilon_);
    icp.setMaximumIterations(max_iterations_);

    pcl::PointCloud<pcl::PointXYZ> aligned;
    icp.align(aligned, map_to_odom_);
    if (!icp.hasConverged()) {
      RCLCPP_WARN(get_logger(), "ICP failed to converge");
      return false;
    }

    map_to_odom_ = icp.getFinalTransformation();
    publish_scan(aligned);
    publish_transform(latest_scan_stamp_);
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 5000, "ICP fitness: %.4f", icp.getFitnessScore());
    return true;
  }

  void publish_scan(const pcl::PointCloud<pcl::PointXYZ> & aligned)
  {
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(aligned, output);
    output.header.frame_id = map_frame_;
    output.header.stamp = latest_scan_stamp_;
    scan_in_map_pub_->publish(output);
  }

  void publish_transform(const rclcpp::Time & stamp)
  {
    Eigen::Isometry3d transform(map_to_odom_.cast<double>());
    geometry_msgs::msg::TransformStamped tf_msg = tf2::eigenToTransform(transform);
    tf_msg.header.stamp = stamp;
    tf_msg.header.frame_id = map_frame_;
    tf_msg.child_frame_id = odom_frame_;
    tf_broadcaster_->sendTransform(tf_msg);

    nav_msgs::msg::Odometry odom_msg;
    odom_msg.header = tf_msg.header;
    odom_msg.child_frame_id = odom_frame_;
    odom_msg.pose.pose.position.x = tf_msg.transform.translation.x;
    odom_msg.pose.pose.position.y = tf_msg.transform.translation.y;
    odom_msg.pose.pose.position.z = tf_msg.transform.translation.z;
    odom_msg.pose.pose.orientation = tf_msg.transform.rotation;
    map_to_odom_pub_->publish(odom_msg);
  }

  std::string map_path_;
  std::string map_frame_;
  std::string odom_frame_;
  std::string scan_topic_;
  std::string odom_topic_;
  std::string map_to_odom_topic_;
  double voxel_size_;
  double max_correspondence_distance_;
  double transformation_epsilon_;
  double fitness_epsilon_;
  int max_iterations_;
  bool auto_initialize_;
  bool initialized_{false};
  bool have_scan_{false};
  bool have_odom_{false};

  pcl::PointCloud<pcl::PointXYZ>::Ptr map_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr scan_;
  Eigen::Matrix4f map_to_odom_;
  nav_msgs::msg::Odometry latest_odom_;
  rclcpp::Time latest_scan_stamp_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr map_to_odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr scan_in_map_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr initial_pose_sub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr service_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MapRelocalizationNode>());
  rclcpp::shutdown();
  return 0;
}
