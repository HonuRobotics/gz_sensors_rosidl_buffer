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

// The CPU side of the lidar range noise (the GPU runs the same code in GLSL): its
// distribution, and gz-sensors' rounding and clamping.

#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <limits>

#include "rendering/range_noise.hpp"

using gz_sensors_rosidl_buffer::RangeNoise;
using gz_sensors_rosidl_buffer::noisy_range;
using gz_sensors_rosidl_buffer::standard_normal;

TEST(RangeNoise, IsGaussianWithTheConfiguredMeanAndStddev)
{
  const RangeNoise n{true, 0.02f, 0.05f, 0.0f, 0.1f, 30.0f};
  double sum = 0, sum2 = 0, tail = 0;
  const int rays = 4000, frames = 50;
  for (uint32_t frame = 0; frame < frames; ++frame) {
    for (uint32_t ray = 0; ray < rays; ++ray) {
      const double d = noisy_range(n, 10.0f, ray, frame) - 10.0;
      sum += d;
      sum2 += d * d;
      tail += std::fabs(d - 0.02) > 2 * 0.05;
    }
  }
  const double count = rays * frames;
  const double mean = sum / count;
  EXPECT_NEAR(0.02, mean, 0.0005);
  EXPECT_NEAR(0.05, std::sqrt(sum2 / count - mean * mean), 0.0005);
  EXPECT_NEAR(0.0455, tail / count, 0.002);  // beyond 2 sigma
}

TEST(RangeNoise, DependsOnTheRayAndTheFrame)
{
  EXPECT_EQ(standard_normal(7, 3), standard_normal(7, 3));
  EXPECT_NE(standard_normal(7, 3), standard_normal(8, 3));
  EXPECT_NE(standard_normal(7, 3), standard_normal(7, 4));
}

TEST(RangeNoise, RoundsAndClampsAsGazebo)
{
  const float inf = std::numeric_limits<float>::infinity();
  RangeNoise n{true, 0.0f, 0.0f, 0.0f, 0.5f, 10.0f};
  EXPECT_FLOAT_EQ(0.5f, noisy_range(n, 0.2f, 1, 1));
  EXPECT_FLOAT_EQ(10.0f, noisy_range(n, 12.0f, 1, 1));
  EXPECT_FLOAT_EQ(10.0f, noisy_range(n, std::nanf(""), 1, 1));
  EXPECT_EQ(inf, noisy_range(n, inf, 1, 1));
  EXPECT_EQ(-inf, noisy_range(n, -inf, 1, 1));
  n.mean = 0.3f;
  n.precision = 0.25f;
  EXPECT_FLOAT_EQ(2.25f, noisy_range(n, 2.0f, 1, 1));  // 2.3 rounded to 0.25
}
