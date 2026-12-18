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


#ifndef MARKER_SERVER__MARKER_MAP_NODE_HPP_
#define MARKER_SERVER__MARKER_MAP_NODE_HPP_

#include <string>

#include "marker_msgs/msg/marker_with_covariance_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "marker_server/markers_hdl.hpp"

namespace marker_server
{
/**
 * Publishes the known (landmark) markers of a markers.yml file.
 *
 * publishes:  marker/map (marker_msgs/MarkerWithCovarianceArray) every publish_period seconds,
 *             header.frame_id from the file, header.stamp = now
 * parameters: markers_file   (string, startup only) default: config/marker_server/playground-180x300.yml of this package
 *             publish_period (double, startup only) [s], default 1.0
 */
class MarkerMapNode : public rclcpp::Node
{
public:
  explicit MarkerMapNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void callback_timer();

  MarkersHdl markers_hdl_;
  rclcpp::Publisher<marker_msgs::msg::MarkerWithCovarianceArray>::SharedPtr pub_markers_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace marker_server
#endif  // MARKER_SERVER__MARKER_MAP_NODE_HPP_
