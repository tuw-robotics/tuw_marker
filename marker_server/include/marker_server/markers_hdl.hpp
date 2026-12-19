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


#ifndef MARKER_SERVER__MARKERS_HDL_HPP_
#define MARKER_SERVER__MARKERS_HDL_HPP_

#include <string>

#include "marker_msgs/msg/marker_with_covariance.hpp"
#include "marker_msgs/msg/marker_with_covariance_array.hpp"

namespace marker_server
{
/**
 * Handles the known (landmark) markers.
 * Reads the known_markers.yml format (e.g. config/marker_server/playground-180x300.yml)
 * into a marker_msgs/MarkerWithCovarianceArray.
 *
 * Each marker pose is given by position (x, y, z) and orientation (roll, pitch, yaw) [rad],
 * R = Rz(yaw) * Ry(pitch) * Rx(roll); roll and pitch are optional (zero if missing).
 * The face normal (the direction the marker face is looking) is the z-axis of the marker pose
 * (OpenCV ArUco convention). A marker on a wall has pitch = pi/2, its face then looks in the
 * direction (cos(yaw), sin(yaw), 0).
 * The covariance is the optional top-level 'covariance' of the file, which a marker can override
 * with its own 'covariance'. Both are given either as 6 values (diagonal: variances of
 * x, y, z, roll, pitch, yaw) or as 36 values (full 6x6 matrix, row-major); missing means zero.
 */
class MarkersHdl
{
public:
  MarkersHdl() = default;

  /**
   * Reads a known_markers.yml file and replaces the currently loaded markers.
   * @param path file to read
   * @throws std::runtime_error if the file cannot be read or is malformed
   */
  void load(const std::string & path);

  /// all known markers, header.frame_id is set from the file (stamp is zero)
  const marker_msgs::msg::MarkerWithCovarianceArray & markers() const {return markers_;}

  /// known marker with the given id or nullptr if there is none
  const marker_msgs::msg::MarkerWithCovariance * find(int id) const;

  /// file the markers were loaded from
  const std::string & path() const {return path_;}

private:
  marker_msgs::msg::MarkerWithCovarianceArray markers_;
  std::string path_;
};

}  // namespace marker_server
#endif  // MARKER_SERVER__MARKERS_HDL_HPP_
