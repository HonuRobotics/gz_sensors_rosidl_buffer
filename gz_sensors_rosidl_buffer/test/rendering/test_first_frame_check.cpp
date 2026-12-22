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
// The gpu mode's check against the CPU readback, without a GPU: how two messages are
// compared, the row order a frame tells, and the wait for a frame that tells it.

#include <gtest/gtest.h>

#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

#include "rendering/first_frame_check.hpp"

using gz_sensors_rosidl_buffer::mismatches;
using gz_sensors_rosidl_buffer::row_order;
using gz_sensors_rosidl_buffer::RowOrder;
using gz_sensors_rosidl_buffer::RowOrderCheck;

namespace
{

using Bytes = std::vector<uint8_t>;

Bytes floats(const std::vector<float> & values)
{
  Bytes out(values.size() * sizeof(float));
  std::memcpy(out.data(), values.data(), out.size());
  return out;
}

/// An image of `rows` rows of `width` bytes, each row filled with its value of `values`.
Bytes image(const std::vector<uint8_t> & values, size_t width = 4)
{
  Bytes out;
  for (const uint8_t v : values) {
    out.insert(out.end(), width, v);
  }
  return out;
}

Bytes reversed_rows(const Bytes & in, size_t width = 4)
{
  Bytes out;
  for (size_t row = in.size() / width; row-- > 0; ) {
    out.insert(out.end(), in.begin() + row * width, in.begin() + (row + 1) * width);
  }
  return out;
}

const float kInf = std::numeric_limits<float>::infinity();
const float kNaN = std::numeric_limits<float>::quiet_NaN();

}  // namespace

TEST(Mismatches, CountsTheBytesThatDiffer)
{
  EXPECT_EQ(0u, mismatches(Bytes{}, Bytes{}));
  EXPECT_EQ(0u, mismatches(Bytes{1, 2, 3}, Bytes{1, 2, 3}));
  EXPECT_EQ(1u, mismatches(Bytes{1, 2, 3}, Bytes{1, 2, 4}));
  EXPECT_EQ(3u, mismatches(Bytes{1, 2, 3}, Bytes{3, 1, 2}));
  // Bytes are exact: the tolerance is of floats.
  EXPECT_EQ(1u, mismatches(Bytes{100}, Bytes{101}, false, 0.5f));
}

TEST(Mismatches, BuffersOfDifferentSizesDifferInEverything)
{
  EXPECT_EQ(5u, mismatches(Bytes{1, 2, 3}, Bytes{1, 2, 3, 4, 5}));
  EXPECT_EQ(5u, mismatches(Bytes{1, 2, 3, 4, 5}, Bytes{1, 2, 3}));
  // What a failed read back of the conversion gives: nothing.
  EXPECT_EQ(4u, mismatches(Bytes{}, Bytes{1, 2, 3, 4}));
  EXPECT_EQ(8u, mismatches(floats({1.0f}), floats({1.0f, 2.0f}), true, 1e-5f));
}

TEST(Mismatches, FloatsWithinTheRelativeTolerance)
{
  const float tol = 1e-5f;
  EXPECT_EQ(0u, mismatches(floats({1.0f, -2.5f, 0.0f}), floats({1.0f, -2.5f, 0.0f}), true, tol));
  // Relative to the value, from 1 up: 1000 +- 0.01 (the tolerance times 1000).
  EXPECT_EQ(0u, mismatches(floats({1000.0f}), floats({1000.005f}), true, tol));
  EXPECT_EQ(1u, mismatches(floats({1000.0f}), floats({1000.02f}), true, tol));
  // Below 1 it is absolute: 1e-5.
  EXPECT_EQ(0u, mismatches(floats({0.001f}), floats({0.001005f}), true, tol));
  EXPECT_EQ(1u, mismatches(floats({0.001f}), floats({0.00102f}), true, tol));
  EXPECT_EQ(0u, mismatches(floats({0.0f}), floats({-0.0f}), true, tol));
  // Elements, not bytes: a float that differs in two of its bytes (2: 0x40000000, -7:
  // 0xc0e00000) is one.
  EXPECT_EQ(1u, mismatches(floats({1.0f, 2.0f}), floats({1.0f, -7.0f}), true, tol));
  EXPECT_EQ(2u, mismatches(floats({1.0f, 2.0f}), floats({1.0f, -7.0f})));
  // Without tolerance only the same value matches.
  EXPECT_EQ(1u, mismatches(floats({1.0f}), floats({1.0000001f}), true));
  EXPECT_EQ(0u, mismatches(floats({1.0f}), floats({1.0f}), true));
}

TEST(Mismatches, NotFiniteFloatsMustBeTheSame)
{
  const float tol = 1e-5f;
  EXPECT_EQ(0u, mismatches(floats({kInf, -kInf, kNaN}), floats({kInf, -kInf, kNaN}), true, tol));
  EXPECT_EQ(1u, mismatches(floats({kInf}), floats({-kInf}), true, tol));
  EXPECT_EQ(1u, mismatches(floats({kInf}), floats({3.0e38f}), true, tol));
  EXPECT_EQ(1u, mismatches(floats({30.0f}), floats({kInf}), true, tol));
  EXPECT_EQ(1u, mismatches(floats({kNaN}), floats({0.0f}), true, tol));
  EXPECT_EQ(1u, mismatches(floats({kInf}), floats({kNaN}), true, tol));
  // Any NaN is a NaN, whatever its bits (the GPU's and the CPU's can differ).
  uint32_t bits = 0x7fc00001u;
  float other_nan;
  std::memcpy(&other_nan, &bits, sizeof(other_nan));
  EXPECT_EQ(0u, mismatches(floats({kNaN}), floats({other_nan}), true, tol));
  EXPECT_EQ(0u, mismatches(floats({kNaN}), floats({-kNaN}), true, tol));
}

TEST(Mismatches, ComputedFromANotFiniteValueAnyNotFiniteFloatIsTheSame)
{
  using gz_sensors_rosidl_buffer::NotFinite;
  const float tol = 1e-5f;
  // The y of a lidar's point with no return at the azimuths -pi and pi, +inf * sin(azimuth):
  // an NVIDIA GPU's (sin(-pi) is 0, then a positive rounding) and the CPU's (the float
  // nearest to -pi is below it: a positive sine, then a negative one).
  const Bytes gpu = floats({kNaN, kInf}), cpu = floats({kInf, -kInf});
  EXPECT_EQ(2u, mismatches(gpu, cpu, true, tol));
  EXPECT_EQ(0u, mismatches(gpu, cpu, true, tol, NotFinite::kAny));
  // A return where the other has none, or another return, still differs: a flipped row, a
  // shifted column, a wrong angle.
  EXPECT_EQ(1u, mismatches(floats({kInf}), floats({3.0e38f}), true, tol, NotFinite::kAny));
  EXPECT_EQ(1u, mismatches(floats({30.0f}), floats({kInf}), true, tol, NotFinite::kAny));
  EXPECT_EQ(1u, mismatches(floats({kNaN}), floats({0.0f}), true, tol, NotFinite::kAny));
  EXPECT_EQ(1u, mismatches(floats({0.0f}), floats({-kInf}), true, tol, NotFinite::kAny));
  EXPECT_EQ(1u, mismatches(floats({1.0f}), floats({1.1f}), true, tol, NotFinite::kAny));
  const Bytes hit = floats({kInf, 4.2f, kNaN, -kInf}), shifted = floats({4.2f, kNaN, -kInf, kInf});
  EXPECT_EQ(2u, mismatches(hit, shifted, true, tol, NotFinite::kAny));
  // Bytes have no such floats.
  EXPECT_EQ(1u, mismatches(floats({kInf}), floats({-kInf}), false, 0, NotFinite::kAny));
}

// A lidar's point: four floats, then the ring and padding, which are not floats. Read as
// floats, two rings are denormals (3 is 4.2e-45) within any tolerance of each other.
TEST(Mismatches, WordsThatAreNotFloatsMatchOnlyTheSameBits)
{
  using gz_sensors_rosidl_buffer::kLidarPointWords;
  using gz_sensors_rosidl_buffer::NotFinite;
  using gz_sensors_rosidl_buffer::Words;
  const float tol = 1e-5f;
  auto points = [](const std::vector<uint32_t> & rings, float x = 1.0f, uint32_t pad = 0) {
      Bytes out;
      for (const uint32_t ring : rings) {
        const Bytes xyzi = floats({x, 2.0f, 3.0f, 0.5f});
        out.insert(out.end(), xyzi.begin(), xyzi.end());
        const uint32_t tail[2] = {ring, pad};
        const uint8_t * t = reinterpret_cast<const uint8_t *>(tail);
        out.insert(out.end(), t, t + 8);
      }
      return out;
    };
  const Bytes right = points({0, 1, 2, 3}), off_by_one = points({1, 2, 3, 4});
  // What the check did: no ring is counted, whatever it is.
  EXPECT_EQ(0u, mismatches(right, off_by_one, true, tol));
  EXPECT_EQ(0u, mismatches(right, points({3, 2, 1, 0}), true, tol));
  EXPECT_EQ(0u, mismatches(right, points({0, 1, 2, 3}, 1.0f, 7), true, tol));
  // With the words of a point: every ring that differs, and the padding.
  for (const NotFinite rule : {NotFinite::kSame, NotFinite::kAny}) {
    EXPECT_EQ(0u, mismatches(right, right, true, tol, rule, kLidarPointWords));
    EXPECT_EQ(4u, mismatches(right, off_by_one, true, tol, rule, kLidarPointWords));
    EXPECT_EQ(4u, mismatches(right, points({3, 2, 1, 0}), true, tol, rule, kLidarPointWords));
    EXPECT_EQ(
      4u, mismatches(right, points({0, 1, 2, 3}, 1.0f, 7), true, tol, rule, kLidarPointWords));
    // The floats keep their tolerance.
    EXPECT_EQ(
      0u, mismatches(right, points({0, 1, 2, 3}, 1.000001f), true, tol, rule, kLidarPointWords));
    EXPECT_EQ(
      4u, mismatches(right, points({0, 1, 2, 3}, 1.1f), true, tol, rule, kLidarPointWords));
  }
  // And their rules for what is not finite: an exact word has none (0x7f800000 is a ring).
  const Words second{2, 0b10};
  const Bytes inf = floats({kInf, kInf}), minus = floats({-kInf, -kInf});
  EXPECT_EQ(2u, mismatches(inf, minus, true, tol, NotFinite::kSame, second));
  EXPECT_EQ(1u, mismatches(inf, minus, true, tol, NotFinite::kAny, second));
  EXPECT_EQ(0u, mismatches(inf, inf, true, tol, NotFinite::kAny, second));
  EXPECT_EQ(0u, mismatches(floats({0.0f, 1.0f}), floats({-0.0f, 1.0f}), true, tol,
    NotFinite::kSame, second));
  EXPECT_EQ(1u, mismatches(floats({1.0f, 0.0f}), floats({1.0f, -0.0f}), true, tol,
    NotFinite::kSame, second));
  // Data that ends within a record: its whole words, each as its place says.
  Bytes cut = right, cut_wrong = off_by_one;
  cut.resize(24 + 20 + 2);
  cut_wrong.resize(24 + 20 + 2);
  EXPECT_EQ(2u, mismatches(cut, cut_wrong, true, tol, NotFinite::kSame, kLidarPointWords));
  // Bytes have no words; no step is a step of one.
  EXPECT_EQ(1u, mismatches(points({0}), points({1}), false, 0, NotFinite::kSame, kLidarPointWords));
  EXPECT_EQ(0u, mismatches(right, off_by_one, true, tol, NotFinite::kSame, Words{0, 0}));
}

TEST(Mismatches, BytesAfterTheLastWholeFloatAreNotCompared)
{
  Bytes a = floats({1.0f}), b = floats({1.0f});
  a.push_back(1);
  b.push_back(2);
  EXPECT_EQ(0u, mismatches(a, b, true, 1e-5f));
  EXPECT_EQ(1u, mismatches(a, b));
}

TEST(RowOrder, TheConversionWithFewerMismatchesTellsIt)
{
  EXPECT_EQ(RowOrder::kAsIs, row_order(0, 100));
  EXPECT_EQ(RowOrder::kFlipped, row_order(100, 0));
  // Neither is exact (a lidar's noise, rounded differently by the GPU): the nearer one.
  EXPECT_EQ(RowOrder::kAsIs, row_order(3, 900));
  EXPECT_EQ(RowOrder::kFlipped, row_order(900, 3));
  EXPECT_EQ(RowOrder::kFlipped, row_order(2, 1));
}

TEST(RowOrder, ATieTellsNothing)
{
  EXPECT_EQ(RowOrder::kUndecided, row_order(0, 0));      // the same upside down
  EXPECT_EQ(RowOrder::kUndecided, row_order(7, 7));
  EXPECT_EQ(RowOrder::kUndecided, row_order(480, 480));  // e.g. nothing could be read
}

TEST(RowOrder, OfImagesAsThePluginComparesThem)
{
  // What the GPU converts: the texture's rows in order (as_is) and reversed (flipped),
  // against the CPU's message.
  auto order = [](const Bytes & texture, const Bytes & cpu) {
      return row_order(mismatches(texture, cpu), mismatches(reversed_rows(texture), cpu));
    };
  const Bytes cpu = image({10, 20, 30});
  EXPECT_EQ(RowOrder::kAsIs, order(cpu, cpu));
  EXPECT_EQ(RowOrder::kFlipped, order(reversed_rows(cpu), cpu));
  // The same upside down: uniform, or symmetric.
  EXPECT_EQ(RowOrder::kUndecided, order(image({5, 5, 5}), image({5, 5, 5})));
  EXPECT_EQ(RowOrder::kUndecided, order(image({1, 9, 1}), image({1, 9, 1})));
  // A lidar with no return: every range +inf, in both orders.
  const Bytes sky = floats({kInf, kInf, kInf, kInf});
  EXPECT_EQ(RowOrder::kUndecided,
    row_order(mismatches(sky, sky, true, 1e-5f),
    mismatches(reversed_rows(sky), sky, true, 1e-5f)));
  // One return is enough.
  const Bytes hit = floats({kInf, 4.2f, kInf, kInf});
  EXPECT_EQ(RowOrder::kFlipped,
    row_order(mismatches(reversed_rows(hit), hit, true, 1e-5f),
    mismatches(hit, hit, true, 1e-5f)));
}

TEST(RowOrderCheck, StartsUndecided)
{
  const RowOrderCheck check;
  EXPECT_FALSE(check.decided());
  EXPECT_EQ(RowOrder::kUndecided, check.order());
  EXPECT_FALSE(check.flipped());  // what is converted meanwhile
  EXPECT_EQ(0, check.frames());
  EXPECT_FALSE(check.without_evidence());
  EXPECT_EQ(0u, check.mismatches());
}

TEST(RowOrderCheck, TheFirstFrameDecidesWhenItTells)
{
  RowOrderCheck as_is;
  EXPECT_EQ(RowOrder::kAsIs, as_is.add(0, 5000));
  EXPECT_TRUE(as_is.decided());
  EXPECT_FALSE(as_is.flipped());
  EXPECT_EQ(1, as_is.frames());
  EXPECT_EQ(0u, as_is.mismatches());
  EXPECT_FALSE(as_is.without_evidence());

  RowOrderCheck flipped;
  EXPECT_EQ(RowOrder::kFlipped, flipped.add(5000, 12));
  EXPECT_TRUE(flipped.decided());
  EXPECT_TRUE(flipped.flipped());
  EXPECT_EQ(1, flipped.frames());
  EXPECT_EQ(12u, flipped.mismatches());  // of the order taken: the caller warns
  EXPECT_FALSE(flipped.without_evidence());
}

TEST(RowOrderCheck, WaitsForAFrameThatTells)
{
  RowOrderCheck check;
  for (int frame = 1; frame <= 40; ++frame) {
    EXPECT_EQ(RowOrder::kUndecided, check.add(0, 0));
    EXPECT_FALSE(check.decided());
    EXPECT_FALSE(check.flipped());
    EXPECT_EQ(frame, check.frames());
  }
  // Something comes into view.
  EXPECT_EQ(RowOrder::kFlipped, check.add(640, 0));
  EXPECT_TRUE(check.flipped());
  EXPECT_EQ(41, check.frames());
  EXPECT_EQ(0u, check.mismatches());
  EXPECT_FALSE(check.without_evidence());
}

TEST(RowOrderCheck, TheDecisionIsForGood)
{
  RowOrderCheck check;
  check.add(640, 0);
  // Later frames (there are none: the plugin stops comparing) would not change it.
  EXPECT_EQ(RowOrder::kFlipped, check.add(0, 640));
  EXPECT_EQ(RowOrder::kFlipped, check.add(0, 0));
  EXPECT_TRUE(check.flipped());
  EXPECT_EQ(1, check.frames());
  EXPECT_EQ(0u, check.mismatches());
}

TEST(RowOrderCheck, SettlesWithoutEvidenceAfterTheMostFrames)
{
  RowOrderCheck check;
  for (int frame = 1; frame < RowOrderCheck::kMaxFrames; ++frame) {
    ASSERT_EQ(RowOrder::kUndecided, check.add(0, 0)) << frame;
  }
  EXPECT_FALSE(check.without_evidence());
  // The scene never told: the texture's order, so that the CPU readback can stop.
  EXPECT_EQ(RowOrder::kAsIs, check.add(0, 0));
  EXPECT_TRUE(check.decided());
  EXPECT_FALSE(check.flipped());
  EXPECT_TRUE(check.without_evidence());
  EXPECT_EQ(RowOrderCheck::kMaxFrames, check.frames());
  EXPECT_EQ(0u, check.mismatches());
  // For good too.
  EXPECT_EQ(RowOrder::kAsIs, check.add(640, 0));
  EXPECT_TRUE(check.without_evidence());
  EXPECT_EQ(RowOrderCheck::kMaxFrames, check.frames());
}

TEST(RowOrderCheck, TheLastFrameCanStillTell)
{
  RowOrderCheck check;
  for (int frame = 1; frame < RowOrderCheck::kMaxFrames; ++frame) {
    check.add(0, 0);
  }
  EXPECT_EQ(RowOrder::kFlipped, check.add(640, 0));
  EXPECT_FALSE(check.without_evidence());
  EXPECT_EQ(RowOrderCheck::kMaxFrames, check.frames());
}

TEST(RowOrderCheck, ATieOfMismatchesSettlesWithTheirCount)
{
  // Neither order matches, equally (a conversion that is wrong, or that could not be read
  // back): no evidence either, and the count is kept for the warning.
  RowOrderCheck check;
  for (int frame = 1; frame < RowOrderCheck::kMaxFrames; ++frame) {
    ASSERT_EQ(RowOrder::kUndecided, check.add(921600, 921600));
    EXPECT_EQ(0u, check.mismatches());
  }
  EXPECT_EQ(RowOrder::kAsIs, check.add(921600, 921600));
  EXPECT_TRUE(check.without_evidence());
  EXPECT_EQ(921600u, check.mismatches());
}

// A lidar of rings under and over the horizon with no return in a frame: z is the range
// times the sine of the inclination, -inf under and +inf over. That frame tells the order
// of the rows only if an infinity is itself (the default rule); with any float that is
// not finite the same as another (NotFinite::kAny, what the frame's message is checked
// with) it would be a tie, and the order would be settled without evidence.
TEST(RowOrderCheck, AFrameWithoutReturnsTellsTheOrderByTheSignOfItsInfinities)
{
  using gz_sensors_rosidl_buffer::NotFinite;
  const float tol = 1e-5f;
  // Four rings of two points (x, y, z): the first of each at the azimuth -pi, where y's
  // sign is a rounding (the GPU's and the CPU's differ, see above), on every ring.
  std::vector<float> cpu, gpu;
  for (const float z : {-kInf, -kInf, kInf, kInf}) {
    cpu.insert(cpu.end(), {-kInf, kInf, z, kInf, kInf, z});
    gpu.insert(gpu.end(), {-kInf, kNaN, z, kInf, kInf, z});
  }
  const size_t row = 6 * sizeof(float);
  const Bytes expected = floats(cpu), as_is = floats(gpu);
  const Bytes flipped = reversed_rows(as_is, row);
  // The values whose sign is a rounding count the same in both orders: they tip neither.
  EXPECT_EQ(4u, mismatches(as_is, expected, true, tol));
  EXPECT_EQ(4u + 8u, mismatches(flipped, expected, true, tol));
  EXPECT_EQ(0u, mismatches(as_is, expected, true, tol, NotFinite::kAny));
  EXPECT_EQ(0u, mismatches(flipped, expected, true, tol, NotFinite::kAny));

  RowOrderCheck check;
  EXPECT_EQ(
    RowOrder::kAsIs,
    check.add(mismatches(as_is, expected, true, tol), mismatches(flipped, expected, true, tol)));
  EXPECT_FALSE(check.without_evidence());
  RowOrderCheck upside_down;
  EXPECT_EQ(
    RowOrder::kFlipped,
    upside_down.add(
      mismatches(flipped, expected, true, tol), mismatches(as_is, expected, true, tol)));
  RowOrderCheck blind;
  EXPECT_EQ(
    RowOrder::kUndecided,
    blind.add(
      mismatches(as_is, expected, true, tol, NotFinite::kAny),
      mismatches(flipped, expected, true, tol, NotFinite::kAny)));
}

TEST(RowOrderCheck, OneRowHasOneOrder)
{
  // A 2D lidar's cloud: both conversions are the same, whatever the frame. It does not
  // wait for a frame that tells them apart (none will), and keeps its mismatches.
  RowOrderCheck same;
  EXPECT_EQ(RowOrder::kAsIs, same.add(0, 0, 1));
  EXPECT_TRUE(same.decided());
  EXPECT_FALSE(same.flipped());
  EXPECT_FALSE(same.without_evidence());
  EXPECT_EQ(1, same.frames());
  EXPECT_EQ(0u, same.mismatches());
  RowOrderCheck wrong;
  EXPECT_EQ(RowOrder::kAsIs, wrong.add(7, 7, 1));
  EXPECT_EQ(7u, wrong.mismatches());
  // Two rows that tie do wait.
  RowOrderCheck two;
  EXPECT_EQ(RowOrder::kUndecided, two.add(0, 0, 2));
}
