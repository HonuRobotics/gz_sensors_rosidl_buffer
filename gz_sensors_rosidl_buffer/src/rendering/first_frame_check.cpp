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

#include "rendering/first_frame_check.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

size_t mismatches(
  const std::vector<uint8_t> & a, const std::vector<uint8_t> & b, bool floats, float tol,
  NotFinite not_finite, Words words)
{
  if (a.size() != b.size()) {
    return std::max(a.size(), b.size());
  }
  size_t n = 0;
  if (!floats) {
    for (size_t i = 0; i < a.size(); ++i) {
      n += a[i] != b[i];
    }
    return n;
  }
  const size_t step = std::max<size_t>(words.step, 1);
  for (size_t i = 0; i + 4 <= a.size(); i += 4) {
    const size_t word = (i / 4) % step;
    if (word < 32 && (words.exact >> word & 1u)) {
      n += std::memcmp(&a[i], &b[i], 4) != 0;
      continue;
    }
    float x, y;
    std::memcpy(&x, &a[i], 4);
    std::memcpy(&y, &b[i], 4);
    if (std::isfinite(x) && std::isfinite(y)) {
      n += std::fabs(x - y) > tol * std::max(1.0f, std::fabs(x));
    } else if (std::isfinite(x) || std::isfinite(y) || not_finite == NotFinite::kSame) {
      n += std::memcmp(&a[i], &b[i], 4) != 0 && !(std::isnan(x) && std::isnan(y));
    }
  }
  return n;
}

RowOrder row_order(size_t as_is, size_t flipped)
{
  if (as_is == flipped) {
    return RowOrder::kUndecided;
  }
  return as_is < flipped ? RowOrder::kAsIs : RowOrder::kFlipped;
}

RowOrder RowOrderCheck::add(size_t as_is, size_t flipped, int rows)
{
  if (decided()) {
    return order_;
  }
  ++frames_;
  order_ = rows > 1 ? row_order(as_is, flipped) : RowOrder::kAsIs;
  if (decided()) {
    mismatches_ = order_ == RowOrder::kFlipped ? flipped : as_is;
  } else if (frames_ >= kMaxFrames) {
    order_ = RowOrder::kAsIs;
    without_evidence_ = true;
    mismatches_ = as_is;
  }
  return order_;
}

}  // namespace gz_sensors_rosidl_buffer
