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

#ifndef MARKER_VISUALIZATION__VIZ_NODE_HPP_
#define MARKER_VISUALIZATION__VIZ_NODE_HPP_

#include <atomic>
#include <mutex>
#include <thread>

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <rclcpp/rclcpp.hpp>

class mglGraph;

namespace marker_visualization
{
/**
 * Dummy visualization node.
 * Subscribes to the topic pose (geometry_msgs/PoseWithCovarianceStamped) and shows the last
 * received pose in a MathGL (FLTK) window as an arrow with its x, y uncertainty as 2 sigma ellipse.
 *
 * Threads:
 *   the window runs in its own thread, all FLTK calls stay in this thread
 *   callback_pose() copies the message for drawing
 */
class VizNode : public rclcpp::Node
{
public:
  explicit VizNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~VizNode() override;

  /// draws the scene, used by the window
  void draw_scene(mglGraph * gr);

private:
  static constexpr double kAreaMin = -2.0;    ///< [m] plotted area in x and y
  static constexpr double kAreaMax = 2.0;     ///< [m]
  static constexpr double kGridStep = 0.5;    ///< [m] distance between grid lines
  static constexpr double kArrowLength = 0.3;  ///< [m] length of the pose arrow
  static constexpr double kEllipseSigma = 2.0;  ///< size of the uncertainty ellipse in standard deviations

  void callback_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg);

  /// opens the window and redraws it after every new pose until running_ is false or the window is closed
  void draw();

  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_pose_;

  std::mutex mutex_draw_;  ///< guards pose_
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose_;
  std::atomic<bool> running_{true};  ///< false: draw() returns
  std::atomic<bool> updated_{true};  ///< true: the window needs a redraw
  std::thread thread_draw_;
};

}  // namespace marker_visualization
#endif  // MARKER_VISUALIZATION__VIZ_NODE_HPP_
