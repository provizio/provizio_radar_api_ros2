// Copyright 2025 Provizio Ltd.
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

#ifndef PROVIZIO_RADAR_API_ROS2_RADAR_RANGE
#define PROVIZIO_RADAR_API_ROS2_RADAR_RANGE

#include <cstdint>
#include <string>

#include <provizio_radar_api_ros2/msg/radar_info.hpp>

namespace provizio
{
    /**
     * @brief Whether a set_radar_range request may ask for this range: one of the concrete RadarInfo range
     * constants, SHORT_RANGE to HYPER_LONG_RANGE.
     *
     * UNKNOWN_RANGE is deliberately not one. It is what the wrappers report for a radar whose range they
     * haven't learned yet, so accepting it as a target would let the quick-set match it against that
     * not-yet-populated cache and report success for a request no radar ever saw.
     */
    inline bool is_settable_radar_range(const std::int8_t range)
    {
        return range >= provizio_radar_api_ros2::msg::RadarInfo::SHORT_RANGE &&
               range <= provizio_radar_api_ros2::msg::RadarInfo::HYPER_LONG_RANGE;
    }

    inline std::string unsettable_radar_range_error_message(const std::int8_t range)
    {
        return "Requested target_range " + std::to_string(static_cast<int>(range)) +
               " is not a valid radar range, expected one of the RadarInfo range constants from SHORT_RANGE (" +
               std::to_string(static_cast<int>(provizio_radar_api_ros2::msg::RadarInfo::SHORT_RANGE)) +
               ") to HYPER_LONG_RANGE (" +
               std::to_string(static_cast<int>(provizio_radar_api_ros2::msg::RadarInfo::HYPER_LONG_RANGE)) + ")";
    }
} // namespace provizio

#endif // PROVIZIO_RADAR_API_ROS2_RADAR_RANGE
