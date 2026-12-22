// Copyright 2026 TU Wien Robotics
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the TU Wien Robotics nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


#include "marker_aruco_opencv/aruco_detector_node.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace marker_aruco_opencv
{

namespace
{
cv::aruco::PredefinedDictionaryType dictionary_from_name(const std::string & name)
{
  static const std::map<std::string, cv::aruco::PredefinedDictionaryType> dictionaries = {
    {"4X4_50", cv::aruco::DICT_4X4_50}, {"4X4_100", cv::aruco::DICT_4X4_100}, {"4X4_250", cv::aruco::DICT_4X4_250}, {"4X4_1000", cv::aruco::DICT_4X4_1000},
    {"5X5_50", cv::aruco::DICT_5X5_50}, {"5X5_100", cv::aruco::DICT_5X5_100}, {"5X5_250", cv::aruco::DICT_5X5_250}, {"5X5_1000", cv::aruco::DICT_5X5_1000},
    {"6X6_50", cv::aruco::DICT_6X6_50}, {"6X6_100", cv::aruco::DICT_6X6_100}, {"6X6_250", cv::aruco::DICT_6X6_250}, {"6X6_1000", cv::aruco::DICT_6X6_1000},
    {"7X7_50", cv::aruco::DICT_7X7_50}, {"7X7_100", cv::aruco::DICT_7X7_100}, {"7X7_250", cv::aruco::DICT_7X7_250}, {"7X7_1000", cv::aruco::DICT_7X7_1000},
    {"ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL}, {"ARUCO_MIP_36h12", cv::aruco::DICT_ARUCO_MIP_36h12},
    {"APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5}, {"APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
    {"APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10}, {"APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11},
  };
  auto it = dictionaries.find(name);
  if (it == dictionaries.end()) {
    std::string names;
    for (const auto & [n, d] : dictionaries) {
      names += " " + n;
    }
    throw std::invalid_argument("unknown dictionary " + name + ", use one of:" + names);
  }
  return it->second;
}

/// rotation vector (axis * angle) of OpenCV into a quaternion
geometry_msgs::msg::Quaternion quaternion_from_rvec(const cv::Vec3d & rvec)
{
  geometry_msgs::msg::Quaternion q;
  const double angle = cv::norm(rvec);
  if (angle < 1e-12) {
    q.w = 1.0;
    return q;
  }
  const double s = std::sin(angle / 2.0) / angle;
  q.x = rvec[0] * s;
  q.y = rvec[1] * s;
  q.z = rvec[2] * s;
  q.w = std::cos(angle / 2.0);
  return q;
}
}  // namespace

ArucoDetectorNode::ArucoDetectorNode(const rclcpp::NodeOptions & options)
: Node("aruco_detector", options)
{
  auto startup_only = [](const std::string & description) {
      auto d = rcl_interfaces::msg::ParameterDescriptor{};
      d.description = description + " (startup only)";
      d.read_only = true;
      return d;
    };

  const std::string dictionary =
    this->declare_parameter<std::string>("dictionary", "4X4_50", startup_only("ArUco dictionary, e.g. 4X4_50, 5X5_100, ARUCO_ORIGINAL, APRILTAG_36h11"));
  marker_size_ = this->declare_parameter<double>("marker_size", 0.0742, startup_only("[m] side length of the black square of a marker"));
  const bool image_compressed = this->declare_parameter<bool>("image_compressed", false, startup_only("subscribe image_raw/compressed instead of image_raw"));
  image_is_rectified_ = this->declare_parameter<bool>("image_is_rectified", false, startup_only("use the projection matrix P and no distortion"));
  publish_debug_image_ =
    this->declare_parameter<bool>("publish_debug_image", false, startup_only("publish the received image as rgb8 with the detections drawn on marker/image"));
  open_debug_image_ =
    this->declare_parameter<bool>("open_debug_image", false, startup_only("show the received image with the detections drawn in an OpenCV window"));
  distance_min_ = static_cast<float>(this->declare_parameter<double>("distance_min", 0.0, startup_only("[m] MarkerDetection.distance_min")));
  distance_max_ = static_cast<float>(this->declare_parameter<double>("distance_max", 0.0, startup_only("[m] MarkerDetection.distance_max, 0 for unknown")));
  distance_max_id_ =
    static_cast<float>(this->declare_parameter<double>("distance_max_id", 0.0, startup_only("[m] MarkerDetection.distance_max_id, 0 for unknown")));
  const std::vector<int64_t> whitelist = this->declare_parameter<std::vector<int64_t>>(
    "whitelist", std::vector<int64_t>{}, startup_only("ids of the markers to publish, others are ignored and drawn gray in the debug image, empty for all"));
  whitelist_.insert(whitelist.begin(), whitelist.end());
  if (marker_size_ <= 0.0) {
    throw std::invalid_argument("marker_size must be > 0");
  }

  detector_ = cv::aruco::ArucoDetector(cv::aruco::getPredefinedDictionary(dictionary_from_name(dictionary)), cv::aruco::DetectorParameters());
  marker_type_ = "aruco_" + dictionary;

  // order of the corners as returned by cv::aruco, required by SOLVEPNP_IPPE_SQUARE
  const float h = static_cast<float>(marker_size_ / 2.0);
  object_points_ = (cv::Mat_<cv::Vec3f>(4, 1) << cv::Vec3f(-h, h, 0), cv::Vec3f(h, h, 0), cv::Vec3f(h, -h, 0), cv::Vec3f(-h, -h, 0));

  pub_marker_ = this->create_publisher<marker_msgs::msg::MarkerDetection>("marker/detection", 10);
  if (publish_debug_image_) {
    pub_debug_image_ = this->create_publisher<sensor_msgs::msg::Image>("marker/image", rclcpp::SensorDataQoS());
  }
  sub_camera_info_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
    "camera_info", rclcpp::SensorDataQoS(), std::bind(&ArucoDetectorNode::callback_camera_info, this, std::placeholders::_1));
  std::string image_topic;
  if (image_compressed) {
    sub_image_compressed_ = this->create_subscription<sensor_msgs::msg::CompressedImage>(
      "image_raw/compressed", rclcpp::SensorDataQoS(), std::bind(&ArucoDetectorNode::callback_image_compressed, this, std::placeholders::_1));
    image_topic = sub_image_compressed_->get_topic_name();
  } else {
    sub_image_ = this->create_subscription<sensor_msgs::msg::Image>(
      "image_raw", rclcpp::SensorDataQoS(), std::bind(&ArucoDetectorNode::callback_image, this, std::placeholders::_1));
    image_topic = sub_image_->get_topic_name();
  }

  RCLCPP_INFO(
    this->get_logger(), "%s markers of %.4f m in [%s] with [%s], publishing on [%s]",
    marker_type_.c_str(), marker_size_, image_topic.c_str(), sub_camera_info_->get_topic_name(), pub_marker_->get_topic_name());
  if (!whitelist_.empty()) {
    std::string ids;
    for (const int64_t id : whitelist_) {
      ids += " " + std::to_string(id);
    }
    RCLCPP_INFO(this->get_logger(), "whitelist, only these ids are published:%s", ids.c_str());
  }
  if (publish_debug_image_) {
    RCLCPP_INFO(this->get_logger(), "debug image on [%s]", pub_debug_image_->get_topic_name());
  }
  if (open_debug_image_) {
    window_name_ = this->get_fully_qualified_name();
    cv::namedWindow(window_name_, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
    RCLCPP_INFO(this->get_logger(), "debug image in the window [%s]", window_name_.c_str());
  }
}

ArucoDetectorNode::~ArucoDetectorNode()
{
  if (open_debug_image_) {
    cv::destroyWindow(window_name_);
  }
}

void ArucoDetectorNode::callback_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg)
{
  cv::Mat camera_matrix(3, 3, CV_64F);
  cv::Mat distortion;
  if (image_is_rectified_) {
    for (int i = 0; i < 9; ++i) {
      camera_matrix.at<double>(i / 3, i % 3) = msg->p[i + i / 3];  // left 3x3 of the 3x4 matrix P
    }
  } else {
    for (int i = 0; i < 9; ++i) {
      camera_matrix.at<double>(i / 3, i % 3) = msg->k[i];
    }
    distortion = cv::Mat(msg->d, true);
  }
  const double fx = camera_matrix.at<double>(0, 0);
  const double fy = camera_matrix.at<double>(1, 1);
  if (fx <= 0.0 || fy <= 0.0) {
    RCLCPP_WARN_ONCE(this->get_logger(), "camera_info without focal length (uncalibrated camera?), images are skipped");
    return;
  }
  if (camera_matrix_.empty()) {
    RCLCPP_INFO(this->get_logger(), "first camera_info received, %ux%u, fx %.1f, fy %.1f", msg->width, msg->height, fx, fy);
  }
  camera_matrix_ = camera_matrix;
  distortion_ = distortion;
  // pinhole model: fov = 2 * atan(size / (2 * f))
  fov_horizontal_ = static_cast<float>(2.0 * std::atan2(msg->width, 2.0 * fx));
  fov_vertical_ = static_cast<float>(2.0 * std::atan2(msg->height, 2.0 * fy));
}

void ArucoDetectorNode::callback_image(const sensor_msgs::msg::Image::ConstSharedPtr msg)
{
  cv_bridge::CvImageConstPtr image;
  try {
    // the debug image needs the colors, the detection alone works on mono8 as well
    image = cv_bridge::toCvShare(msg, (msg->encoding == "mono8" && !draw_debug_image()) ? "mono8" : "bgr8");
  } catch (const cv_bridge::Exception & e) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "cv_bridge: %s", e.what());
    return;
  }
  process(image->image, msg->header);
}

void ArucoDetectorNode::callback_image_compressed(const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg)
{
  // wraps the buffer without copy, imdecode only reads it
  const cv::Mat buffer(1, static_cast<int>(msg->data.size()), CV_8UC1, const_cast<uint8_t *>(msg->data.data()));
  const cv::Mat image = cv::imdecode(buffer, draw_debug_image() ? cv::IMREAD_COLOR : cv::IMREAD_GRAYSCALE);
  if (image.empty()) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "could not decode a compressed image (format %s)", msg->format.c_str());
    return;
  }
  process(image, msg->header);
}

void ArucoDetectorNode::process(const cv::Mat & image, const std_msgs::msg::Header & header)
{
  if (camera_matrix_.empty()) {
    RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "no camera_info on [%s] yet, image skipped", sub_camera_info_->get_topic_name());
    return;
  }
  if (!draw_debug_image()) {
    pub_marker_->publish(detect(image, header));
    return;
  }
  cv::Mat debug_image;
  if (image.channels() == 1) {
    cv::cvtColor(image, debug_image, cv::COLOR_GRAY2BGR);
  } else {
    debug_image = image.clone();
  }
  pub_marker_->publish(detect(image, header, &debug_image));
  if (open_debug_image_) {
    cv::imshow(window_name_, debug_image);
    cv::waitKey(1);  // lets HighGUI draw the window and handle its events
  }
  if (publish_debug_image_) {
    cv::cvtColor(debug_image, debug_image, cv::COLOR_BGR2RGB);
    pub_debug_image_->publish(*cv_bridge::CvImage(header, "rgb8", debug_image).toImageMsg());
  }
}

marker_msgs::msg::MarkerDetection ArucoDetectorNode::detect(const cv::Mat & image, const std_msgs::msg::Header & header, cv::Mat * debug_image) const
{
  marker_msgs::msg::MarkerDetection msg;
  msg.header = header;
  msg.distance_min = distance_min_;
  msg.distance_max = distance_max_;
  msg.distance_max_id = distance_max_id_;
  msg.view_direction.w = 1.0;  // identity: the camera looks along the z-axis of its own (optical) frame
  msg.fov_horizontal = fov_horizontal_;
  msg.fov_vertical = fov_vertical_;
  msg.type = marker_type_;

  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  detector_.detectMarkers(image, corners, ids);
  if (!whitelist_.empty()) {
    // keep only the markers of the whitelist, the others are just drawn
    std::vector<int> ids_accepted, ids_ignored;
    std::vector<std::vector<cv::Point2f>> corners_accepted, corners_ignored;
    for (size_t i = 0; i < ids.size(); ++i) {
      const bool accepted = whitelist_.count(ids[i]) > 0;
      (accepted ? ids_accepted : ids_ignored).push_back(ids[i]);
      (accepted ? corners_accepted : corners_ignored).push_back(corners[i]);
    }
    if (debug_image != nullptr && !ids_ignored.empty()) {
      cv::aruco::drawDetectedMarkers(*debug_image, corners_ignored, ids_ignored, cv::Scalar(128, 128, 128));
    }
    ids.swap(ids_accepted);
    corners.swap(corners_accepted);
  }
  if (debug_image != nullptr && !ids.empty()) {
    cv::aruco::drawDetectedMarkers(*debug_image, corners, ids);
  }

  msg.markers.reserve(ids.size());
  for (size_t i = 0; i < ids.size(); ++i) {
    // IPPE_SQUARE gives up to two solutions for a planar square. It fails for a marker seen exactly
    // fronto-parallel (identity rotation with a large error), so the iterative solution is a further candidate.
    // The candidate with the lowest reprojection error is taken.
    std::vector<cv::Vec3d> rvecs, tvecs;
    std::vector<double> errors;
    cv::solvePnPGeneric(
      object_points_, corners[i], camera_matrix_, distortion_, rvecs, tvecs, false, cv::SOLVEPNP_IPPE_SQUARE, cv::noArray(), cv::noArray(), errors);
    errors.resize(rvecs.size(), std::numeric_limits<double>::max());
    cv::Vec3d rvec, tvec;
    if (cv::solvePnP(object_points_, corners[i], camera_matrix_, distortion_, rvec, tvec, false, cv::SOLVEPNP_ITERATIVE)) {
      std::vector<cv::Point2f> projected;
      cv::projectPoints(object_points_, rvec, tvec, camera_matrix_, distortion_, projected);
      rvecs.push_back(rvec);
      tvecs.push_back(tvec);
      errors.push_back(std::sqrt(cv::norm(projected, corners[i], cv::NORM_L2SQR) / projected.size()));  // RMS like solvePnPGeneric
    }
    if (rvecs.empty()) {
      continue;
    }
    const size_t best = std::min_element(errors.begin(), errors.end()) - errors.begin();
    marker_msgs::msg::Marker marker;
    marker.ids.push_back(ids[i]);
    marker.ids_confidence.push_back(1.0);  // aruco ids are decoded, not guessed
    marker.pose.position.x = tvecs[best][0];
    marker.pose.position.y = tvecs[best][1];
    marker.pose.position.z = tvecs[best][2];
    marker.pose.orientation = quaternion_from_rvec(rvecs[best]);
    msg.markers.push_back(marker);
    if (debug_image != nullptr) {
      cv::drawFrameAxes(*debug_image, camera_matrix_, distortion_, rvecs[best], tvecs[best], static_cast<float>(marker_size_ / 2.0));
    }
  }
  return msg;
}

}  // namespace marker_aruco_opencv

RCLCPP_COMPONENTS_REGISTER_NODE(marker_aruco_opencv::ArucoDetectorNode)
