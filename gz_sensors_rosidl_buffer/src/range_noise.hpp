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

#ifndef GZ_SENSORS_ROSIDL_BUFFER__RANGE_NOISE_HPP_
#define GZ_SENSORS_ROSIDL_BUFFER__RANGE_NOISE_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace gz_sensors_rosidl_buffer
{

/// Gaussian noise of a lidar's ranges, as gz-sensors' Lidar::ApplyNoise adds it (a
/// GaussianNoiseModel, then Lidar::Clamp): range + bias + N(mean, stddev), rounded to
/// `precision` if it is not 0, then NaN -> far and finite ranges into [near, far]
/// (+-inf kept). `mean` here is the SDF mean plus the bias, which gz-sensors samples
/// once.
///
/// gz-sensors draws the samples on the CPU (gz::math::Rand). Here they are a function of
/// the ray (its index in the message, row by row) and a seed that changes every frame,
/// computed in the same way, with the same float operations, by the CPU (below) and by
/// the GPU (kRangeNoiseGlsl): the two modes publish the same noisy ranges, up to the
/// float rounding of log and cos, so the gpu mode's first frame check still compares
/// them with the CPU readback.
struct RangeNoise
{
  bool on = false;
  float mean = 0, stddev = 0, precision = 0, near = 0, far = 0;
};

/// lowbias32 (C. Wellons): a 32-bit integer hash with good avalanche.
inline uint32_t noise_hash(uint32_t x)
{
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return x;
}

/// A standard normal sample for a ray in a frame: Box-Muller from two uniform samples
/// in (0, 1] and [0, 1), each 24 bits of a hash (exact in a float).
inline float standard_normal(uint32_t ray, uint32_t seed)
{
  const uint32_t a = noise_hash(ray ^ noise_hash(seed));
  const uint32_t b = noise_hash(a);
  const float u1 = (static_cast<float>(a >> 8) + 1.0f) / 16777216.0f;
  const float u2 = static_cast<float>(b >> 8) / 16777216.0f;
  return std::sqrt(-2.0f * std::log(u1)) * std::cos(6.28318530718f * u2);
}

inline float noisy_range(const RangeNoise & n, float r, uint32_t ray, uint32_t seed)
{
  r += n.mean + n.stddev * standard_normal(ray, seed);
  if (n.precision > 0.0f) {
    r = std::floor(r / n.precision + 0.5f) * n.precision;
  }
  if (std::isnan(r)) {
    return n.far;
  }
  return std::isinf(r) ? r : std::clamp(r, n.near, n.far);
}

/// noisy_range in GLSL, for the lidar's conversion shader.
constexpr const char * kRangeNoiseGlsl = R"(
uniform vec4 noise;  // mean (with the bias), stddev, precision, on (1) or off (0)
uniform vec2 limits;  // near, far
uniform uint seed;
uint noise_hash(uint x)
{
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return x;
}
float standard_normal(uint ray)
{
  uint a = noise_hash(ray ^ noise_hash(seed));
  uint b = noise_hash(a);
  float u1 = (float(a >> 8) + 1.0) / 16777216.0;
  float u2 = float(b >> 8) / 16777216.0;
  return sqrt(-2.0 * log(u1)) * cos(6.28318530718 * u2);
}
float noisy_range(float r, uint ray)
{
  if (noise.w == 0.0) return r;
  r += noise.x + noise.y * standard_normal(ray);
  if (noise.z > 0.0) r = floor(r / noise.z + 0.5) * noise.z;
  if (isnan(r)) return limits.y;
  return isinf(r) ? r : clamp(r, limits.x, limits.y);
}
)";

}  // namespace gz_sensors_rosidl_buffer

#endif  // GZ_SENSORS_ROSIDL_BUFFER__RANGE_NOISE_HPP_
