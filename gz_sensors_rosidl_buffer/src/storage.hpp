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
// Where a message's data is: the one vocabulary the plugin (<storage>) and the compression
// (the backend of the buffer it is given) share, in a header under both.

#ifndef STORAGE_HPP_
#define STORAGE_HPP_

#include <string>

namespace gz_sensors_rosidl_buffer
{

/// <storage>: the memory of the messages. In the gpu mode it must be an accelerator's.
enum class Storage
{
  kCpu,   ///< CPU memory: the cpu mode's (and the element's default).
  kCuda,  ///< cuda_buffer.
  kQc,    ///< qc_buffer.
};

/// The name of a storage as its element, the logs and the messages spell it ("cpu",
/// "cuda", "qc"), which is also the type of its rosidl::Buffer backend: the one place
/// that spells them.
inline const char * to_string(Storage storage)
{
  switch (storage) {
    case Storage::kCpu:
      return "cpu";
    case Storage::kCuda:
      return "cuda";
    case Storage::kQc:
      return "qc";
  }
  return "";
}

/// The storage of a name as to_string spells it (case sensitive); false, and the value
/// left as it was, if there is none.
inline bool storage_of(const std::string & name, Storage & storage)
{
  for (const Storage s : {Storage::kCpu, Storage::kCuda, Storage::kQc}) {
    if (name == to_string(s)) {
      storage = s;
      return true;
    }
  }
  return false;
}

}  // namespace gz_sensors_rosidl_buffer

#endif  // STORAGE_HPP_
