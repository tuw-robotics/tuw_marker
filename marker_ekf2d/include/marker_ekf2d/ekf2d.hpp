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


#ifndef MARKER_EKF2D__EKF2D_HPP_
#define MARKER_EKF2D__EKF2D_HPP_

#include <Eigen/Dense>

namespace marker_ekf2d
{
/**
 * Extended Kalman filter for a robot pose in 2D, without ROS dependencies.
 *
 * state mu = [x, y, theta]: pose of the robot (base frame) in the map frame
 *
 * prediction: odometry motion model, the control input u = [dx, dy, dtheta] is the
 *             motion of the robot expressed in the robot frame at the previous step
 *             (the increment between two odometry poses)
 *
 * correction: known landmark (marker) with pose [mx, my, myaw] in the map frame,
 *             myaw is the direction the marker face is looking to.
 *             The measurement is relative to the robot:
 *               range       r = sqrt(dx^2 + dy^2)          with dx = mx - x, dy = my - y
 *               bearing     b = atan2(dy, dx) - theta
 *               orientation o = myaw - theta               (optional)
 */
class EKF2D
{
public:
  using Vec3 = Eigen::Vector3d;
  using Mat3 = Eigen::Matrix3d;

  /// odometry motion noise, standard deviations grow linearly with the motion
  struct MotionNoise
  {
    double alpha1 = 0.0;  ///< rotation noise from rotation [rad/rad]
    double alpha2 = 0.0;  ///< rotation noise from translation [rad/m]
    double alpha3 = 0.0;  ///< translation noise from translation [m/m]
    double alpha4 = 0.0;  ///< translation noise from rotation [m/rad]
  };

  /// measurement noise as standard deviations
  struct MeasurementNoise
  {
    double sigma_range = 0.0;        ///< constant range noise [m]
    double sigma_range_rel = 0.0;    ///< range noise growing with the distance [m/m]
    double sigma_bearing = 0.0;      ///< bearing noise [rad]
    double sigma_orientation = 0.0;  ///< marker orientation noise [rad]
    bool use_orientation = true;     ///< use the measured marker orientation
    double gate = 0.0;               ///< Mahalanobis distance^2 gate, measurements above are rejected (<= 0: no gating)
  };

  /// relative measurement of a landmark
  struct Measurement
  {
    double range = 0.0;        ///< [m]
    double bearing = 0.0;      ///< [rad]
    double orientation = 0.0;  ///< direction of the marker face relative to the robot heading [rad]
  };

  /// known landmark in the map frame
  struct Landmark
  {
    Vec3 pose = Vec3::Zero();  ///< x, y, yaw
    Mat3 cov = Mat3::Zero();   ///< covariance of x, y, yaw
  };

  enum class Result { applied, rejected_gate, rejected_invalid };

  virtual ~EKF2D() = default;

  /// sets the state and covariance
  void init(const Vec3 & mu, const Mat3 & sigma);

  /// prediction step with the odometry increment u = [dx, dy, dtheta] in the previous robot frame
  void predict(const Vec3 & u, const MotionNoise & noise);

  /**
   * correction step with one landmark measurement
   * @param mahalanobis2 optional output: squared Mahalanobis distance of the innovation
   */
  Result correct(const Measurement & z, const Landmark & landmark, const MeasurementNoise & noise, double * mahalanobis2 = nullptr);

  /// adds q to the covariance (e.g. to recover from an overconfident state)
  void add_uncertainty(const Mat3 & q);

  /// predicted measurement of a landmark for the current state
  Measurement expected(const Landmark & landmark) const;

  const Vec3 & mu() const {return mu_;}
  const Mat3 & sigma() const {return sigma_;}

  /// normalizes an angle to [-pi, pi)
  static double normalize_angle(double a);

private:
  Vec3 mu_ = Vec3::Zero();
  Mat3 sigma_ = Mat3::Identity();
};

}  // namespace marker_ekf2d
#endif  // MARKER_EKF2D__EKF2D_HPP_
