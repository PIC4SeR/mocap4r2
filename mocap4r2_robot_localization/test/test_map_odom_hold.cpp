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

#include <gtest/gtest.h>

#include "mocap4r2_robot_localization/map_odom_hold.hpp"

using mocap4r2_robot_localization::MapOdomHold;

static tf2::Transform offset(double x, double y)
{
  return tf2::Transform(tf2::Quaternion::getIdentity(), tf2::Vector3(x, y, 0.0));
}

TEST(MapOdomHold, NothingToHoldBeforeTheFirstTrackedSample)
{
  MapOdomHold hold(2.0);
  EXPECT_FALSE(hold.hold(10.0).has_value());
  EXPECT_LT(hold.lost_for(10.0), 0.0);
}

TEST(MapOdomHold, KeepsTheLastOffsetForTheHoldThenStops)
{
  MapOdomHold hold(2.0);
  hold.update(offset(1.0, 2.0), 100.0);
  hold.update(offset(-0.28, -3.75), 100.01);   // the latest tracked offset wins
  auto held = hold.hold(101.5);
  ASSERT_TRUE(held.has_value());
  EXPECT_DOUBLE_EQ(held->getOrigin().x(), -0.28);
  EXPECT_DOUBLE_EQ(held->getOrigin().y(), -3.75);
  EXPECT_NEAR(hold.lost_for(101.5), 1.49, 1e-9);
  EXPECT_TRUE(hold.hold(102.01).has_value());   // exactly at the limit: still held
  EXPECT_FALSE(hold.hold(102.02).has_value());  // past it: nothing, map->odom goes stale
}

TEST(MapOdomHold, TrackingAgainRestartsTheHold)
{
  MapOdomHold hold(2.0);
  hold.update(offset(0.0, 0.0), 0.0);
  EXPECT_FALSE(hold.hold(5.0).has_value());
  hold.update(offset(0.5, 0.0), 5.0);
  EXPECT_TRUE(hold.hold(6.0).has_value());
}

TEST(MapOdomHold, ZeroDisablesTheHold)
{
  MapOdomHold hold(0.0);
  hold.update(offset(0.0, 0.0), 0.0);
  EXPECT_FALSE(hold.hold(0.001).has_value());
}
