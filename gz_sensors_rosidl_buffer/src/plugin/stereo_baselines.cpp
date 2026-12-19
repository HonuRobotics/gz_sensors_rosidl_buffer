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

#include "plugin/stereo_baselines.hpp"

#include <cmath>
#include <map>
#include <string>
#include <vector>

namespace gz_sensors_rosidl_buffer
{

std::vector<StereoBaseline> StereoBaselines::pair(
  const std::vector<StereoCamera> & cameras, std::vector<size_t> * late)
{
  std::vector<StereoBaseline> baselines;
  std::map<uint64_t, size_t> firsts;  // those of `cameras`
  for (size_t i = 0; i < cameras.size(); ++i) {
    const StereoCamera & camera = cameras[i];
    const auto first = firsts_.find(camera.link);
    if (first == firsts_.end()) {
      firsts_[camera.link] = {camera.y, camera.topic};
      firsts[camera.link] = i;
      continue;
    }
    size_t right = i;
    if (first->second.topic.find("right") != std::string::npos &&
      camera.topic.find("left") != std::string::npos)
    {
      const auto in_cameras = firsts.find(camera.link);
      if (in_cameras == firsts.end()) {
        if (late) {
          late->push_back(i);
        }
        continue;
      }
      right = in_cameras->second;
    }
    baselines.push_back({right, std::fabs(camera.y - first->second.y)});
  }
  return baselines;
}

}  // namespace gz_sensors_rosidl_buffer
