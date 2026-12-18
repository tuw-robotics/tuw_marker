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


#ifndef MARKER_EKF2D__EKF2D_NODE_HPP_
#define MARKER_EKF2D__EKF2D_NODE_HPP_

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "marker_msgs/msg/marker_detection.hpp"
#include "marker_msgs/msg/marker_with_covariance_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_broadcaster.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "marker_ekf2d/ekf2d.hpp"

namespace marker_ekf2d
{
/**
 * Self-localization with an EKF in 2D using known markers.
 *
 * subscribes: marker/detection (marker_msgs/MarkerDetection) detections, drive the filter (prediction + correction)
 *             marker/map  (marker_msgs/MarkerWithCovarianceArray) known (landmark) markers in map_frame,
 *                         e.g. from marker_server; corrections start once the first map arrived
 *             initialpose (geometry_msgs/PoseWithCovarianceStamped) resets the filter (e.g. rviz "2D Pose Estimate")
 * publishes:  pose        (geometry_msgs/PoseWithCovarianceStamped) estimated pose of base_frame in map_frame with the filter covariance
 *             tf          map_frame -> odom_frame
 * requires:   tf          odom_frame -> base_frame (odometry) and base_frame -> marker sensor frame
 */
class EKF2DNode : public rclcpp::Node
{
public:
  explicit EKF2DNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~EKF2DNode() override;

private:
  void declare_parameters();
  void read_noise_parameters();
  rcl_interfaces::msg::SetParametersResult callback_validate_parameters(const std::vector<rclcpp::Parameter> & parameters);
  void callback_post_set_parameters(const std::vector<rclcpp::Parameter> & parameters);

  // Callback for marker detections: prediction with odometry, correction with known markers
  void callback_marker(const marker_msgs::msg::MarkerDetection::SharedPtr msg);
  // Callback for the known markers (marker map)
  void callback_marker_map(const marker_msgs::msg::MarkerWithCovarianceArray::SharedPtr msg);
  // Callback to (re)initialize the filter
  void callback_initialpose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  // Timer to publish the map -> odom tf
  void callback_tf_timer();

  // prediction with the odometry increment up to stamp, false if the odometry is not available
  bool predict(const rclcpp::Time & stamp, tf2::Transform & odom_to_base);
  // publishes the pose and updates the map -> odom transform
  void publish(const rclcpp::Time & stamp, const tf2::Transform & odom_to_base);

  // ROS interfaces
  rclcpp::Subscription<marker_msgs::msg::MarkerDetection>::SharedPtr sub_marker_;
  rclcpp::Subscription<marker_msgs::msg::MarkerWithCovarianceArray>::SharedPtr sub_marker_map_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_initialpose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pub_pose_;
  rclcpp::TimerBase::SharedPtr timer_tf_;
  OnSetParametersCallbackHandle::SharedPtr on_set_parameters_handle_;
  PostSetParametersCallbackHandle::SharedPtr post_set_parameters_handle_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  // Parameters (startup only)
  std::string map_frame_;
  std::string odom_frame_;
  std::string base_frame_;
  double transform_tolerance_;  // [s] future dating of the map -> odom tf
  double initial_sigma_xy_;     // [m] initial uncertainty, also used for the recovery
  double initial_sigma_yaw_;    // [rad]

  // Parameters (changeable while running)
  EKF2D::MotionNoise motion_noise_;
  EKF2D::MeasurementNoise measurement_noise_;
  int recovery_frames_ = 0;

  // filter state and known markers, guarded by mutex_
  std::mutex mutex_;
  std::map<int, EKF2D::Landmark> landmarks_;  // known markers by id, from marker/map
  std::string landmarks_frame_;               // frame_id of the last marker map
  std::shared_ptr<EKF2D> ekf_;  // created in the constructor
  bool odom_initialized_ = false;     // true once a first odometry pose was received
  tf2::Transform odom_to_base_last_;  // odometry pose at the last filter step
  rclcpp::Time stamp_last_;           // time of the last filter step
  int rejected_frames_ = 0;           // frames in a row with all known markers rejected
  bool map_to_odom_valid_ = false;
  tf2::Transform map_to_odom_;        // correction published as tf
};

}  // namespace marker_ekf2d
#endif  // MARKER_EKF2D__EKF2D_NODE_HPP_
