// Copyright 2026 Honu Robotics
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
//
// The stereo baselines of the cameras of a link, as Gazebo's Sensors system gives them,
// and that a link made again (its model removed and spawned) starts anew.

#include <gtest/gtest.h>

#include <cstddef>
#include <cstdint>
#include <vector>

#include "plugin/stereo_baselines.hpp"

using gz_sensors_rosidl_buffer::StereoBaseline;
using gz_sensors_rosidl_buffer::StereoBaselines;
using gz_sensors_rosidl_buffer::StereoCamera;

TEST(StereoBaselines, TheFirstCameraOfALinkHasNone)
{
  StereoBaselines stereo;
  EXPECT_TRUE(stereo.pair({{1, 0.0, "/camera"}}).empty());
  EXPECT_TRUE(stereo.pair({{2, 0.3, "/a"}, {3, -0.3, "/b"}}).empty());  // a link each
  EXPECT_EQ(3u, stereo.links());
  EXPECT_TRUE(stereo.pair({}).empty());
}

TEST(StereoBaselines, ALaterCameraGetsTheDistanceToTheFirst)
{
  StereoBaselines stereo;
  std::vector<size_t> late;
  const auto b = stereo.pair(
    {{1, 0.06, "/stereo/left"}, {1, -0.06, "/stereo/right"}, {1, 0.26, "/third"},
      {2, 5.0, "/other_link"}}, &late);
  ASSERT_EQ(2u, b.size());
  EXPECT_EQ(1u, b[0].camera);
  EXPECT_DOUBLE_EQ(0.12, b[0].baseline);
  EXPECT_EQ(2u, b[1].camera);  // to the first, not to the one before
  EXPECT_DOUBLE_EQ(0.2, b[1].baseline);
  EXPECT_TRUE(late.empty());
}

TEST(StereoBaselines, ARightCameraFirstGetsItFromTheLeftOne)
{
  StereoBaselines stereo;
  std::vector<size_t> late;
  const auto b = stereo.pair({{1, -0.06, "/stereo/right/image"}, {1, 0.06, "/stereo/left/image"}},
      &late);
  ASSERT_EQ(1u, b.size());
  EXPECT_EQ(0u, b[0].camera);
  EXPECT_DOUBLE_EQ(0.12, b[0].baseline);
  EXPECT_TRUE(late.empty());
  // Not by "left" alone, nor by "right" alone.
  StereoBaselines other;
  EXPECT_EQ(1u, other.pair({{1, 0.0, "/front"}, {1, 0.1, "/left"}})[0].camera);
  EXPECT_EQ(1u, other.pair({{2, 0.0, "/right"}, {2, 0.1, "/rear"}})[0].camera);
}

TEST(StereoBaselines, CamerasFoundLaterPairWithTheFirstOfTheirLink)
{
  StereoBaselines stereo;
  EXPECT_TRUE(stereo.pair({{1, 0.06, "/stereo/left"}}).empty());
  std::vector<size_t> late;
  const auto b = stereo.pair({{1, -0.06, "/stereo/right"}}, &late);
  ASSERT_EQ(1u, b.size());
  EXPECT_EQ(0u, b[0].camera);
  EXPECT_DOUBLE_EQ(0.12, b[0].baseline);
  EXPECT_TRUE(late.empty());
  // The right one first, made already when the left one comes: nobody gets it.
  StereoBaselines other;
  EXPECT_TRUE(other.pair({{1, -0.06, "/stereo/right"}}).empty());
  EXPECT_TRUE(other.pair({{7, 0.0, "/x"}, {1, 0.06, "/stereo/left"}}, &late).empty());
  EXPECT_EQ((std::vector<size_t>{1}), late);
  EXPECT_TRUE(other.pair({{1, 0.06, "/stereo/left"}}).empty());  // no `late` asked for
}

TEST(StereoBaselines, AModelSpawnedAgainStartsAnew)
{
  StereoBaselines stereo;
  const auto first = stereo.pair({{10, -0.06, "/stereo/right"}, {10, 0.06, "/stereo/left"}});
  ASSERT_EQ(1u, first.size());
  EXPECT_EQ(0u, first[0].camera);
  // The model is removed and spawned again: the same cameras on a new link (11). Its
  // first camera is a first one again, and gets its baseline from the left one.
  stereo.forget_if([](uint64_t link) {return link == 10;});
  EXPECT_EQ(0u, stereo.links());
  std::vector<size_t> late;
  const auto again = stereo.pair(
    {{11, -0.06, "/stereo/right"}, {11, 0.06, "/stereo/left"}}, &late);
  ASSERT_EQ(1u, again.size());
  EXPECT_EQ(0u, again[0].camera);
  EXPECT_DOUBLE_EQ(0.12, again[0].baseline);
  EXPECT_TRUE(late.empty());
  // Also if the old link was not forgotten: its key is another.
  StereoBaselines keeps;
  EXPECT_TRUE(keeps.pair({{10, 0.0, "/mono"}}).empty());
  EXPECT_TRUE(keeps.pair({{11, 0.0, "/mono"}}).empty());  // no baseline of 0
  EXPECT_EQ(2u, keeps.links());
  keeps.forget_if([](uint64_t link) {return link != 11;});
  EXPECT_EQ(1u, keeps.links());
  EXPECT_EQ(1u, keeps.pair({{11, 0.5, "/second"}}).size());
}
