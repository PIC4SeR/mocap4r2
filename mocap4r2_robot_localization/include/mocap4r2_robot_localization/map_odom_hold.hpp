// Copyright 2026 PIC4SeR
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MOCAP4R2_ROBOT_LOCALIZATION__MAP_ODOM_HOLD_HPP_
#define MOCAP4R2_ROBOT_LOCALIZATION__MAP_ODOM_HOLD_HPP_

#include <tf2/LinearMath/Transform.h>

#include <optional>

namespace mocap4r2_robot_localization
{

// map->odom while the robot's rigid body is not tracked.
//
// The map->odom offset of the last tracked sample is kept for up to
// max_hold_sec after it: the robot's map pose then follows its own odometry
// (dead reckoning, e.g. the platform's wheel + IMU EKF) until mocap sees it
// again. Recomputing map->odom from the stale mocap pose instead, as before,
// froze the robot at that pose in the map while it kept moving. After the
// hold, nothing is published, so map->odom goes stale and the navigation
// stack stops: a long loss still fails safe.
class MapOdomHold
{
public:
  explicit MapOdomHold(double max_hold_sec = 2.0)
  : max_hold_sec_(max_hold_sec) {}

  // A tracked sample: its map->odom, at stamp (s).
  void update(const tf2::Transform & map2odom, double stamp_sec)
  {
    map2odom_ = map2odom;
    last_valid_sec_ = stamp_sec;
  }

  // Seconds since the last tracked sample, or a negative value before the first.
  double lost_for(double stamp_sec) const
  {
    return last_valid_sec_ ? stamp_sec - *last_valid_sec_ : -1.0;
  }

  // For an untracked or missing sample at stamp: the map->odom to keep
  // publishing, or nothing (none yet, or the hold has expired).
  std::optional<tf2::Transform> hold(double stamp_sec) const
  {
    if (!last_valid_sec_ || max_hold_sec_ <= 0.0) {
      return std::nullopt;
    }
    if (stamp_sec - *last_valid_sec_ > max_hold_sec_) {
      return std::nullopt;
    }
    return map2odom_;
  }

  double max_hold_sec() const {return max_hold_sec_;}

private:
  double max_hold_sec_;
  tf2::Transform map2odom_;
  std::optional<double> last_valid_sec_;
};

}  // namespace mocap4r2_robot_localization

#endif  // MOCAP4R2_ROBOT_LOCALIZATION__MAP_ODOM_HOLD_HPP_
