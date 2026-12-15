#ifndef PERCEPTION_PIPELINE__OBSTACLE_DETECTOR_NODE_HPP_
#define PERCEPTION_PIPELINE__OBSTACLE_DETECTOR_NODE_HPP_

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "perception_interfaces/msg/obstacle.hpp"
#include "perception_interfaces/msg/obstacle_array.hpp"

namespace perception_pipeline
{

class ObstacleDetectorNode : public rclcpp::Node
{
public:
  explicit ObstacleDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  struct DetectionCandidate
  {
    cv::Rect bbox;
    std::string label;
    double area{0.0};
    double solidity{0.0};
  };

  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg);

  std::vector<DetectionCandidate> detectVisualObstacles(const cv::Mat & bgr_image) const;
  std::string classifyContourColor(const cv::Mat & hsv_roi) const;
  std::optional<float> estimateSectorDistance(
    const sensor_msgs::msg::LaserScan & scan,
    double bearing_rad) const;

  void publishMarkers(
    const perception_interfaces::msg::ObstacleArray & obstacles_msg) const;

  static double normalizeAngle(double angle_rad);

  // Parameters
  std::string image_topic_;
  std::string scan_topic_;
  std::string output_topic_;
  double camera_hfov_rad_{1.0472};
  double min_contour_area_{600.0};
  double canny_low_{60.0};
  double canny_high_{160.0};
  double max_range_m_{12.0};
  double sector_half_width_rad_{0.08};
  double scan_timeout_sec_{1.0};
  bool publish_debug_image_{true};

  // ROS interfaces
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<perception_interfaces::msg::ObstacleArray>::SharedPtr obstacles_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr debug_image_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr markers_pub_;

  // Thread-safe latest LiDAR scan
  std::mutex scan_mutex_;
  sensor_msgs::msg::LaserScan::ConstSharedPtr latest_scan_;
};

}  // namespace perception_pipeline

#endif  // PERCEPTION_PIPELINE__OBSTACLE_DETECTOR_NODE_HPP_
