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


#ifndef MARKER_ARUCO_OPENCV__ARUCO_DETECTOR_NODE_HPP_
#define MARKER_ARUCO_OPENCV__ARUCO_DETECTOR_NODE_HPP_

#include <cstdint>
#include <set>
#include <string>

#include <opencv2/core.hpp>
#include <opencv2/objdetect/aruco_detector.hpp>

#include "marker_msgs/msg/marker_detection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/compressed_image.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace marker_aruco_opencv
{
/**
 * Detects ArUco markers in camera images with OpenCV and publishes them as marker_msgs.
 *
 * subscribes: image_raw            (sensor_msgs/Image) camera image, if image_compressed is false
 *             image_raw/compressed (sensor_msgs/CompressedImage) camera image, if image_compressed is true
 *             camera_info          (sensor_msgs/CameraInfo) intrinsics, images are skipped until one is received
 * publishes:  marker/detection     (marker_msgs/MarkerDetection) one message per image, header of the image,
 *             one marker per detected ArUco marker (of the whitelist) with its id and its pose in the camera (optical) frame,
 *             the z-axis of a marker points out of its face (OpenCV aruco convention)
 *             marker/image         (sensor_msgs/Image) only if publish_debug_image is true, the received image as rgb8
 *             with the detected markers (outline, id) and their pose (axes x red, y green, z blue) drawn,
 *             markers not on the whitelist are drawn gray and without pose
 * parameters: dictionary          (string, startup only) ArUco dictionary, e.g. 4X4_50, 5X5_100, ARUCO_ORIGINAL, APRILTAG_36h11, default 4X4_50
 *             marker_size         (double, startup only) [m] side length of the black square, default 0.0742
 *             image_compressed    (bool, startup only) subscribe image_raw/compressed instead of image_raw, default false
 *             image_is_rectified  (bool, startup only) use the projection matrix P and no distortion, default false
 *             publish_debug_image (bool, startup only) publish marker/image, default false
 *             distance_min        (double, startup only) [m] MarkerDetection.distance_min, default 0.0
 *             distance_max        (double, startup only) [m] MarkerDetection.distance_max, default 0.0 (unknown)
 *             distance_max_id     (double, startup only) [m] MarkerDetection.distance_max_id, default 0.0 (unknown)
 *             whitelist           (integer array, startup only) ids of the markers to publish, others are ignored, default empty (all)
 */
class ArucoDetectorNode : public rclcpp::Node
{
public:
  explicit ArucoDetectorNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~ArucoDetectorNode() override;

  /// detects the markers in a gray or bgr image, header is copied into the result,
  /// the detections are drawn into debug_image (bgr, same size as image) if it is not nullptr
  marker_msgs::msg::MarkerDetection detect(const cv::Mat & image, const std_msgs::msg::Header & header, cv::Mat * debug_image = nullptr) const;

private:
  void callback_image(const sensor_msgs::msg::Image::ConstSharedPtr msg);
  void callback_image_compressed(const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg);
  void callback_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr msg);
  void process(const cv::Mat & image, const std_msgs::msg::Header & header);
  /// true if the detections are drawn into a debug image (published or shown)
  bool draw_debug_image() const {return publish_debug_image_ || open_debug_image_;}

  cv::aruco::ArucoDetector detector_;
  std::string marker_type_;
  bool image_is_rectified_;
  bool publish_debug_image_;
  bool open_debug_image_;
  std::string window_name_;     ///< OpenCV window of the debug image, the node name
  double marker_size_;          ///< [m]
  float distance_min_;
  float distance_max_;
  float distance_max_id_;
  std::set<int64_t> whitelist_;  ///< ids of the markers to publish, empty for all
  cv::Mat object_points_;       ///< corners of a marker in its own frame, order of cv::aruco: top-left, top-right, bottom-right, bottom-left
  cv::Mat camera_matrix_;       ///< empty until a valid camera_info is received
  cv::Mat distortion_;
  float fov_horizontal_{0.0f};  ///< [rad]
  float fov_vertical_{0.0f};    ///< [rad]

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_image_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr sub_image_compressed_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr sub_camera_info_;
  rclcpp::Publisher<marker_msgs::msg::MarkerDetection>::SharedPtr pub_marker_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_debug_image_;
};

}  // namespace marker_aruco_opencv
#endif  // MARKER_ARUCO_OPENCV__ARUCO_DETECTOR_NODE_HPP_
