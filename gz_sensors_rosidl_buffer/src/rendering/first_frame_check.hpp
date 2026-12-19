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
// The check of the gpu mode's conversions against the CPU: on its first frames each
// output is converted on the GPU, with its rows in the texture's order and reversed, and
// both are compared with the message the cpu mode would publish (from the CPU readback of
// the same render). That tells the row order of the output's texture, and whether the
// conversion is right. Here is what of it needs no GPU, so that it is tested on its own
// (test/rendering/test_first_frame_check.cpp).

#ifndef RENDERING__FIRST_FRAME_CHECK_HPP_
#define RENDERING__FIRST_FRAME_CHECK_HPP_

#include <cstddef>
#include <cstdint>
#include <span>  // NOLINT(build/include_order): C++20, unknown to cpplint
#include <vector>

namespace gz_sensors_rosidl_buffer
{

/// What two floats that are not finite must share to be the same.
enum class NotFinite
{
  /// Their value: NaN matches NaN, an infinity only itself. For values copied (a range).
  kSame,
  /// Nothing else: +inf, -inf and NaN match each other. For values computed from one that
  /// is not finite, as the coordinates of a lidar's point with no return: an infinite
  /// range times the sine or cosine of its angle, which is +inf, -inf or NaN as that
  /// factor is positive, negative or zero. Where the factor is zero in exact arithmetic
  /// (y at an azimuth of +-pi, z at an inclination of 0) its sign is the rounding of the
  /// angle and of the sine, which a GPU and a CPU do not share; all three say "no point".
  kAny,
};

/// Which of the 4-byte words of float data are not floats: the data is records of `step`
/// words, and bit i of `exact` is set if word i of each record is an integer or padding,
/// which matches only the same bits. Read as a float, a small integer is a denormal, and
/// two of them are within any tolerance: a wrong one would not be counted.
struct Words
{
  size_t step = 1;      ///< Words in a record.
  uint32_t exact = 0;   ///< Bit i: word i is compared bit for bit.
};

/// A lidar's point (GlPacker::kCloudFromRays, 24 bytes): x, y, z and intensity are floats;
/// the ring (uint16) with its padding, and the padding to 24 bytes, which the conversion
/// and the cpu mode both write as zeros, are not.
inline constexpr Words kLidarPointWords{6, 0b110000};

/// Bytes that differ; for float data (`floats`), elements that differ by more than `tol`
/// relative to the larger of 1 and |a's element| (a finite one never matches one that is
/// not; those that are not, as `not_finite` says; the words that `words` says are not
/// floats, by their bits; bytes after the last whole float are not looked at). Buffers of
/// different sizes differ in everything: the size of the larger.
size_t mismatches(
  std::span<const uint8_t> a, std::span<const uint8_t> b, bool floats = false,
  float tol = 0, NotFinite not_finite = NotFinite::kSame, Words words = {});

/// The order of an output's rows in its source texture.
enum class RowOrder
{
  kUndecided,  ///< No frame has told yet.
  kAsIs,       ///< Message row y is texture row y.
  kFlipped,    ///< Message row y is texture row (rows - 1 - y).
};

/// The row order a frame tells: that of the conversion with fewer mismatches (`as_is`,
/// `flipped`: those of each against the CPU readback). A tie tells nothing: the frame is
/// the same upside down (a lidar or a depth camera with no returns, a thermal image all at
/// the ambient temperature, a uniform image), or neither conversion could be compared.
RowOrder row_order(size_t as_is, size_t flipped);

/// Finds an output's row order over its first frames: the first frame that tells it
/// decides, for good. A scene that never does (it stays uniform) would keep the sensor's
/// CPU readback going for ever, so after kMaxFrames frames it settles on kAsIs, without
/// evidence (the caller warns: the images are then right only while they stay the same
/// upside down, or if that is the texture's order).
class RowOrderCheck
{
public:
  /// Frames looked at before settling without evidence.
  static constexpr int kMaxFrames = 300;

  /// Takes a frame's mismatches (see row_order) and returns the order: kUndecided while no
  /// frame has told it and fewer than kMaxFrames were looked at. Once decided, the order
  /// stays and further frames are not counted. An output of one row (`rows`: a 2D lidar's
  /// cloud) has one order only: its first frame decides, kAsIs.
  RowOrder add(size_t as_is, size_t flipped, int rows = 2);

  /// The order, kUndecided until a frame decides (or kMaxFrames settle it).
  RowOrder order() const {return order_;}
  /// Whether the order is known: a frame told it, or kMaxFrames settled it.
  bool decided() const {return order_ != RowOrder::kUndecided;}
  /// Whether rows are reversed: false while undecided (a frame that does not tell the
  /// orders apart is the same message both ways).
  bool flipped() const {return order_ == RowOrder::kFlipped;}
  /// Frames looked at, the deciding one included.
  int frames() const {return frames_;}
  /// Whether kMaxFrames settled it, no frame having told the order.
  bool without_evidence() const {return without_evidence_;}
  /// The mismatches of the order decided, in the frame that decided (0 while undecided).
  size_t mismatches() const {return mismatches_;}

private:
  RowOrder order_ = RowOrder::kUndecided;
  int frames_ = 0;
  bool without_evidence_ = false;
  size_t mismatches_ = 0;
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // RENDERING__FIRST_FRAME_CHECK_HPP_
