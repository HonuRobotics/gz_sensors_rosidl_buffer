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
// The stereo baselines of the SDF cameras, as Gazebo's Sensors system gives them. Apart
// from the system so that it is tested on its own (test/plugin/test_stereo_baselines.cpp).

#ifndef PLUGIN__STEREO_BASELINES_HPP_
#define PLUGIN__STEREO_BASELINES_HPP_

#include <cstddef>
#include <cstdint>
#include <iterator>
#include <map>
#include <string>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

/// A camera sensor of a link, as the baselines see it.
struct StereoCamera
{
  uint64_t link = 0;  // what tells its link from every other, also from one made later
  double y = 0;       // of its pose in the link
  std::string topic;
};

/// The baseline of one camera of those given to StereoBaselines::pair.
struct StereoBaseline
{
  size_t camera = 0;  // its index
  double baseline = 0;
};

/// The stereo baseline Gazebo's Sensors system gives a camera sensor that is not the first
/// one of its link: the Y distance to that first one, in the CameraInfo's P
/// (tx = -fx baseline), for stereo pairs. If the first one's topic has "right" and the
/// other's "left", the first one gets it.
///
/// It remembers the first camera of each link between calls (the cameras of a model are
/// found together, but nothing says so). A link is its key, not its name: a model removed
/// and spawned again has links of the same names whose first camera is a first one again.
/// Not thread safe.
class StereoBaselines
{
public:
  /// The baselines of `cameras`, sensors found together, in the order Gazebo makes them:
  /// none for the first camera of a link (unless a later one gives it its own, see above).
  /// `late`, if given, gets the cameras whose baseline belongs to the first one of their
  /// link, which was given in an earlier call (it is made already): nobody gets it.
  std::vector<StereoBaseline> pair(
    const std::vector<StereoCamera> & cameras, std::vector<size_t> * late = nullptr);

  /// Forgets the links for which `gone(link)` is true (they were removed).
  template<typename PredicateT>
  void forget_if(PredicateT gone)
  {
    for (auto it = firsts_.begin(); it != firsts_.end(); ) {
      it = gone(it->first) ? firsts_.erase(it) : std::next(it);
    }
  }

  /// The links it remembers the first camera of.
  size_t links() const {return firsts_.size();}

private:
  /// The first camera of a link: its Y in the link (meters) and its image topic.
  struct First
  {
    double y;
    std::string topic;
  };
  std::map<uint64_t, First> firsts_;
};

}  // namespace gz_sensors_rosidl_buffer

#endif  // PLUGIN__STEREO_BASELINES_HPP_
