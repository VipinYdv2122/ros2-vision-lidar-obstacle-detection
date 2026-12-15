#include "perception_pipeline/obstacle_detector_node.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include <opencv2/imgproc.hpp>

namespace perception_pipeline
{

namespace
{
constexpr double kPi = 3.14159265358979323846;
}  // namespace

ObstacleDetectorNode::ObstacleDetectorNode(const rclcpp::NodeOptions & options)
: Node("obstacle_detector_node", options)
{
  image_topic_ = this->declare_parameter<std::string>("image_topic", "/camera/image_raw");
  scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
  output_topic_ = this->declare_parameter<std::string>("output_topic", "/perception/obstacles");
  camera_hfov_rad_ = this->declare_parameter<double>("camera_hfov_rad", 1.0472);
  min_contour_area_ = this->declare_parameter<double>("min_contour_area", 600.0);
  canny_low_ = this->declare_parameter<double>("canny_low", 60.0);
  canny_high_ = this->declare_parameter<double>("canny_high", 160.0);
  max_range_m_ = this->declare_parameter<double>("max_range_m", 12.0);
  sector_half_width_rad_ = this->declare_parameter<double>("sector_half_width_rad", 0.08);
  scan_timeout_sec_ = this->declare_parameter<double>("scan_timeout_sec", 1.0);
  publish_debug_image_ = this->declare_parameter<bool>("publish_debug_image", true);

  auto sensor_qos = rclcpp::SensorDataQoS();

  image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
    image_topic_, sensor_qos,
    std::bind(&ObstacleDetectorNode::imageCallback, this, std::placeholders::_1));

  scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
    scan_topic_, sensor_qos,
    std::bind(&ObstacleDetectorNode::scanCallback, this, std::placeholders::_1));

  obstacles_pub_ = this->create_publisher<perception_interfaces::msg::ObstacleArray>(
    output_topic_, rclcpp::QoS(10));

  debug_image_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
    "/perception/debug_image", rclcpp::QoS(5));

  markers_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
    "/perception/markers", rclcpp::QoS(10));

  RCLCPP_INFO(
    this->get_logger(),
    "ObstacleDetectorNode initialized (image: %s, scan: %s -> %s)",
    image_topic_.c_str(), scan_topic_.c_str(), output_topic_.c_str());
}

void ObstacleDetectorNode::scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(scan_mutex_);
  latest_scan_ = msg;
}

void ObstacleDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  cv_bridge::CvImageConstPtr cv_ptr;
  try {
    cv_ptr = cv_bridge::toCvShare(msg, "bgr8");
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "cv_bridge conversion failed: %s", e.what());
    return;
  }

  const cv::Mat & frame = cv_ptr->image;
  if (frame.empty()) {
    return;
  }

  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_copy;
  {
    std::lock_guard<std::mutex> lock(scan_mutex_);
    scan_copy = latest_scan_;
  }

  bool scan_valid = false;
  if (scan_copy) {
    const double dt = std::abs(
      (rclcpp::Time(msg->header.stamp) - rclcpp::Time(scan_copy->header.stamp)).seconds());
    scan_valid = (dt <= scan_timeout_sec_);
  }

  const auto candidates = detectVisualObstacles(frame);

  perception_interfaces::msg::ObstacleArray output_msg;
  output_msg.header = msg->header;

  cv::Mat debug_frame;
  if (publish_debug_image_ && debug_image_pub_->get_subscription_count() > 0) {
    debug_frame = frame.clone();
  }

  const double img_width = static_cast<double>(frame.cols);
  const double half_tan_fov = std::tan(camera_hfov_rad_ * 0.5);

  int next_id = 0;
  for (const auto & cand : candidates) {
    const double center_x = cand.bbox.x + cand.bbox.width * 0.5;
    const double norm_x = (center_x - img_width * 0.5) / (img_width * 0.5);
    // Camera right is negative yaw in ROS REP-103
    const double bearing_rad = -std::atan(norm_x * half_tan_fov);

    std::optional<float> distance_opt;
    if (scan_valid && scan_copy) {
      distance_opt = estimateSectorDistance(*scan_copy, bearing_rad);
    }

    const float distance_m = distance_opt.value_or(-1.0f);

    // Confidence combines contour solidity, area, and LiDAR corroboration
    const double area_score = std::min(1.0, cand.area / (img_width * frame.rows * 0.15));
    double confidence = 0.45 * cand.solidity + 0.30 * area_score + (distance_opt.has_value() ? 0.25 : 0.0);
    confidence = std::clamp(confidence, 0.05, 0.99);

    perception_interfaces::msg::Obstacle obs;
    obs.id = next_id++;
    obs.label = cand.label;
    obs.distance_m = distance_m;
    obs.bearing_rad = static_cast<float>(bearing_rad);
    obs.bbox_x = cand.bbox.x;
    obs.bbox_y = cand.bbox.y;
    obs.bbox_w = cand.bbox.width;
    obs.bbox_h = cand.bbox.height;
    obs.confidence = static_cast<float>(confidence);

    output_msg.obstacles.push_back(obs);

    if (!debug_frame.empty()) {
      const cv::Scalar box_color = distance_opt.has_value() ? cv::Scalar(0, 220, 0) : cv::Scalar(0, 180, 255);
      cv::rectangle(debug_frame, cand.bbox, box_color, 2);

      char label_buf[128];
      if (distance_opt.has_value()) {
        std::snprintf(
          label_buf, sizeof(label_buf), "%s %.2fm (%.0fdeg)",
          obs.label.c_str(), obs.distance_m, obs.bearing_rad * 180.0 / kPi);
      } else {
        std::snprintf(
          label_buf, sizeof(label_buf), "%s (no lidar)", obs.label.c_str());
      }
      const int text_y = std::max(18, cand.bbox.y - 6);
      cv::putText(
        debug_frame, label_buf, cv::Point(cand.bbox.x, text_y),
        cv::FONT_HERSHEY_SIMPLEX, 0.5, box_color, 2);
    }
  }

  obstacles_pub_->publish(output_msg);

  if (!debug_frame.empty()) {
    auto debug_msg = cv_bridge::CvImage(msg->header, "bgr8", debug_frame).toImageMsg();
    debug_image_pub_->publish(*debug_msg);
  }

  if (markers_pub_->get_subscription_count() > 0) {
    publishMarkers(output_msg);
  }
}

std::vector<ObstacleDetectorNode::DetectionCandidate>
ObstacleDetectorNode::detectVisualObstacles(const cv::Mat & bgr_image) const
{
  cv::Mat hsv, gray, blurred, edges;
  cv::cvtColor(bgr_image, hsv, cv::COLOR_BGR2HSV);
  cv::cvtColor(bgr_image, gray, cv::COLOR_BGR2GRAY);
  cv::GaussianBlur(gray, blurred, cv::Size(5, 5), 1.2);
  cv::Canny(blurred, edges, canny_low_, canny_high_);

  // Saturated color mask highlights painted/textured obstacles over neutral walls/floor
  cv::Mat sat_mask;
  cv::inRange(hsv, cv::Scalar(0, 75, 45), cv::Scalar(180, 255, 255), sat_mask);

  cv::Mat combined_mask;
  cv::bitwise_or(edges, sat_mask, combined_mask);

  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(7, 7));
  cv::morphologyEx(combined_mask, combined_mask, cv::MORPH_CLOSE, kernel);
  cv::dilate(combined_mask, combined_mask, kernel, cv::Point(-1, -1), 1);

  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(combined_mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

  std::vector<DetectionCandidate> candidates;
  const int image_area = bgr_image.rows * bgr_image.cols;

  for (const auto & contour : contours) {
    const double area = cv::contourArea(contour);
    if (area < min_contour_area_ || area > image_area * 0.75) {
      continue;
    }

    const cv::Rect bbox = cv::boundingRect(contour);
    if (bbox.width < 12 || bbox.height < 12) {
      continue;
    }

    std::vector<cv::Point> hull;
    cv::convexHull(contour, hull);
    const double hull_area = cv::contourArea(hull);
    const double solidity = (hull_area > 1.0) ? (area / hull_area) : 0.0;
    if (solidity < 0.25) {
      continue;
    }

    DetectionCandidate cand;
    cand.bbox = bbox;
    cand.area = area;
    cand.solidity = solidity;
    cand.label = classifyContourColor(hsv(bbox));
    candidates.push_back(std::move(cand));
  }

  std::sort(
    candidates.begin(), candidates.end(),
    [](const DetectionCandidate & a, const DetectionCandidate & b) {
      return a.area > b.area;
    });

  return candidates;
}

std::string ObstacleDetectorNode::classifyContourColor(const cv::Mat & hsv_roi) const
{
  if (hsv_roi.empty()) {
    return "obstacle";
  }

  cv::Mat sat_valid;
  cv::inRange(hsv_roi, cv::Scalar(0, 70, 45), cv::Scalar(180, 255, 255), sat_valid);
  if (cv::countNonZero(sat_valid) < (hsv_roi.rows * hsv_roi.cols) * 0.15) {
    return "obstacle";
  }

  cv::Mat red1, red2, red_mask, yellow_mask, green_mask, blue_mask;
  cv::inRange(hsv_roi, cv::Scalar(0, 80, 50), cv::Scalar(10, 255, 255), red1);
  cv::inRange(hsv_roi, cv::Scalar(165, 80, 50), cv::Scalar(180, 255, 255), red2);
  cv::bitwise_or(red1, red2, red_mask);
  cv::inRange(hsv_roi, cv::Scalar(18, 80, 50), cv::Scalar(35, 255, 255), yellow_mask);
  cv::inRange(hsv_roi, cv::Scalar(38, 70, 45), cv::Scalar(85, 255, 255), green_mask);
  cv::inRange(hsv_roi, cv::Scalar(95, 80, 50), cv::Scalar(135, 255, 255), blue_mask);

  const int red_px = cv::countNonZero(red_mask);
  const int yellow_px = cv::countNonZero(yellow_mask);
  const int green_px = cv::countNonZero(green_mask);
  const int blue_px = cv::countNonZero(blue_mask);

  const int max_px = std::max({red_px, yellow_px, green_px, blue_px});
  if (max_px < (hsv_roi.rows * hsv_roi.cols) * 0.12) {
    return "obstacle";
  }
  if (max_px == red_px) {
    return "red_obstacle";
  }
  if (max_px == yellow_px) {
    return "yellow_obstacle";
  }
  if (max_px == green_px) {
    return "green_obstacle";
  }
  return "blue_obstacle";
}

std::optional<float> ObstacleDetectorNode::estimateSectorDistance(
  const sensor_msgs::msg::LaserScan & scan,
  double bearing_rad) const
{
  if (scan.ranges.empty() || scan.angle_increment <= 0.0f) {
    return std::nullopt;
  }

  const double target_bearing = normalizeAngle(bearing_rad);
  std::vector<float> sector_ranges;
  sector_ranges.reserve(32);

  for (size_t i = 0; i < scan.ranges.size(); ++i) {
    const float r = scan.ranges[i];
    if (!std::isfinite(r) || r < scan.range_min || r > std::min(scan.range_max, static_cast<float>(max_range_m_))) {
      continue;
    }
    const double ray_angle = normalizeAngle(
      static_cast<double>(scan.angle_min) + static_cast<double>(i) * static_cast<double>(scan.angle_increment));
    const double diff = std::abs(normalizeAngle(ray_angle - target_bearing));
    if (diff <= sector_half_width_rad_) {
      sector_ranges.push_back(r);
    }
  }

  if (sector_ranges.empty()) {
    return std::nullopt;
  }

  std::sort(sector_ranges.begin(), sector_ranges.end());
  // Use lower quartile (25th percentile) to stay robust to background wall rays at bbox edges
  const size_t idx = sector_ranges.size() / 4;
  return sector_ranges[idx];
}

void ObstacleDetectorNode::publishMarkers(
  const perception_interfaces::msg::ObstacleArray & obstacles_msg) const
{
  visualization_msgs::msg::MarkerArray marker_array;

  visualization_msgs::msg::Marker clear_marker;
  clear_marker.header = obstacles_msg.header;
  clear_marker.header.frame_id = "lidar_link";
  clear_marker.ns = "detected_obstacles";
  clear_marker.action = visualization_msgs::msg::Marker::DELETEALL;
  marker_array.markers.push_back(clear_marker);

  for (const auto & obs : obstacles_msg.obstacles) {
    if (obs.distance_m <= 0.0f) {
      continue;
    }
    visualization_msgs::msg::Marker marker;
    marker.header = obstacles_msg.header;
    marker.header.frame_id = "lidar_link";
    marker.ns = "detected_obstacles";
    marker.id = obs.id;
    marker.type = visualization_msgs::msg::Marker::CUBE;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = obs.distance_m * std::cos(obs.bearing_rad);
    marker.pose.position.y = obs.distance_m * std::sin(obs.bearing_rad);
    marker.pose.position.z = 0.3;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.35;
    marker.scale.y = 0.35;
    marker.scale.z = 0.6;
    marker.color.r = 1.0f;
    marker.color.g = 0.3f;
    marker.color.b = 0.1f;
    marker.color.a = 0.85f;
    marker.lifetime = rclcpp::Duration::from_seconds(0.3);
    marker_array.markers.push_back(marker);
  }

  markers_pub_->publish(marker_array);
}

double ObstacleDetectorNode::normalizeAngle(double angle_rad)
{
  while (angle_rad > kPi) {
    angle_rad -= 2.0 * kPi;
  }
  while (angle_rad < -kPi) {
    angle_rad += 2.0 * kPi;
  }
  return angle_rad;
}

}  // namespace perception_pipeline

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<perception_pipeline::ObstacleDetectorNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
