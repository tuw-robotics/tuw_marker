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

#include "marker_visualization/viz_node.hpp"

#include <FL/Fl.H>
#include <FL/Fl_Window.H>
#include <mgl2/fltk.h>
#include <mgl2/mgl.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>

#include <rclcpp_components/register_node_macro.hpp>

using marker_visualization::VizNode;

namespace
{
/// connects the MathGL window to VizNode::draw_scene()
class Drawer : public mglDraw
{
public:
  explicit Drawer(VizNode * node)
  : node_(node) {}
  int Draw(mglGraph * gr) override
  {
    node_->draw_scene(gr);
    return 0;
  }

private:
  VizNode * node_;
};
}  // namespace

VizNode::VizNode(const rclcpp::NodeOptions & options)
: Node("viz", options)
{
  sub_pose_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "pose", 10, std::bind(&VizNode::callback_pose, this, std::placeholders::_1));
  thread_draw_ = std::thread(&VizNode::draw, this);
}

VizNode::~VizNode()
{
  running_ = false;
  if (thread_draw_.joinable()) {
    thread_draw_.join();
  }
}

void VizNode::callback_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
{
  {
    std::lock_guard<std::mutex> lock(mutex_draw_);
    pose_ = msg;
  }
  updated_ = true;
}

void VizNode::draw()
{
  if (std::getenv("DISPLAY") == nullptr && std::getenv("WAYLAND_DISPLAY") == nullptr) {
    RCLCPP_WARN(get_logger(), "no DISPLAY, plot window disabled");
    return;
  }

  Drawer drawer(this);
  mglFLTK window(&drawer, "marker_visualization");
  window.SetSize(600, 600);  // square drawing area
  window.WndSize(670, 720);  // drawing area plus the MathGL tool bars
  auto * fl_window = static_cast<Fl_Window *>(window.Window());

  while (running_) {
    if (updated_.exchange(false)) {
      window.Update();
    }
    Fl::wait(0.05);
    if (fl_window == nullptr || !fl_window->shown()) {
      RCLCPP_INFO(get_logger(), "plot window closed");
      break;
    }
  }
  if (fl_window != nullptr) {
    fl_window->hide();
  }
  Fl::wait(0.0);
}

void VizNode::draw_scene(mglGraph * gr)
{
  geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr pose;
  {
    std::lock_guard<std::mutex> lock(mutex_draw_);
    pose = pose_;
  }

  gr->Clf();
  gr->SetFontSize(3);
  gr->SetArrowSize(0.4);
  gr->SetRanges(kAreaMin, kAreaMax, kAreaMin, kAreaMax);
  gr->SetTicks('x', kGridStep, 0);
  gr->SetTicks('y', kGridStep, 0);
  gr->Aspect(1, 1);  // equal scale in x and y
  gr->Grid("xy", "h=");
  gr->Box();
  gr->Axis("xy");
  gr->Label('x', "x [m]", 0);
  gr->Label('y', "y [m]", 0);

  if (!pose) {
    gr->Puts(mglPoint(0, 0), "waiting for pose", ":C", 4);
    return;
  }

  const auto & p = pose->pose.pose;
  const double x = p.position.x;
  const double y = p.position.y;
  const auto & q = p.orientation;
  const double theta = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

  // uncertainty of x, y as ellipse (eigen decomposition of the 2x2 covariance)
  const auto & c = pose->pose.covariance;  // row-major 6x6: x, y, z, roll, pitch, yaw
  const double sxx = c[0], sxy = c[1], syy = c[7];
  const double mean = 0.5 * (sxx + syy);
  const double diff = std::sqrt(0.25 * (sxx - syy) * (sxx - syy) + sxy * sxy);
  const double a = kEllipseSigma * std::sqrt(std::max(0.0, mean + diff));
  const double b = kEllipseSigma * std::sqrt(std::max(0.0, mean - diff));
  const double phi = 0.5 * std::atan2(2.0 * sxy, sxx - syy);
  const int n = 72;
  mglData ex(n + 1), ey(n + 1);
  for (int i = 0; i <= n; i++) {
    const double t = 2.0 * M_PI * i / n;
    const double u = a * std::cos(t), v = b * std::sin(t);
    ex.a[i] = x + std::cos(phi) * u - std::sin(phi) * v;
    ey.a[i] = y + std::sin(phi) * u + std::cos(phi) * v;
  }
  gr->Plot(ex, ey, "b1");

  // pose as arrow
  gr->Line(mglPoint(x, y), mglPoint(x + kArrowLength * std::cos(theta), y + kArrowLength * std::sin(theta)), "r2A");
}

RCLCPP_COMPONENTS_REGISTER_NODE(marker_visualization::VizNode)
