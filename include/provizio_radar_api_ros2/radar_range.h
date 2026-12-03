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

#include <chrono>
#include <cstdint>
#include <string>
#include <unordered_map>

#include <provizio_radar_api_ros2/msg/radar_info.hpp>

namespace provizio
{
    /**
     * @brief The last range each radar reported, keyed by whatever the wrapper identifies radars by, and
     * whether that report can be trusted to be current.
     *
     * observe() records the range a radar streams on its own: radar_info, or the range stamped on point
     * clouds. get() returns it as the last known range, for reporting. is_current() is the stricter question
     * the quick-set needs answered: whether the radar is at that range right now.
     *
     * After a set_radar_range request, the stream lags the change: until the radar's next sample the
     * cache still holds the range from before it, and a sample produced before the change can still be in
     * flight. Answering the next request from that would report success for a range the radar has left,
     * without sending the request. So invalidate() is called after every request that may have reached a
     * radar, and is_current() then holds back until the radar has reported again at least settle_time
     * later. It covers every key at once, deliberately: a response doesn't say which radar sent it, and a
     * request by serial_number or to every radar can change radars under keys it never named.
     *
     * Not thread-safe: callers hold their own lock around it.
     */
    template <typename key_t> class radar_range_cache
    {
      public:
        using clock = std::chrono::steady_clock;

        // Long enough for a sample already in flight when a response arrives to have landed - radar_info
        // is published every 100 ms, point cloud frames are more frequent still - and short enough that the
        // quick-set is back soon after. Until then requests just take the round-trip.
        static constexpr std::chrono::milliseconds settle_time{1000};

        void observe(const key_t &key, const std::int8_t range, const clock::time_point now = clock::now())
        {
            entries[key] = cached_range{range, now};
        }

        void invalidate(const clock::time_point now = clock::now())
        {
            settled_after = now + settle_time;
        }

        // Forgets every range, for when reports may have been missed: a node that wasn't receiving them can
        // vouch for none of those it holds, not even as the last known
        void clear()
        {
            entries.clear();
            settled_after = clock::time_point{};
        }

        bool find(const key_t &key, std::int8_t &range) const
        {
            const auto it = entries.find(key);
            if (it == entries.end())
            {
                return false;
            }
            range = it->second.range;
            return true;
        }

        std::int8_t get(const key_t &key) const
        {
            std::int8_t range = provizio_radar_api_ros2::msg::RadarInfo::UNKNOWN_RANGE;
            find(key, range);
            return range;
        }

        bool is_current(const key_t &key, const std::int8_t range) const
        {
            const auto it = entries.find(key);
            return it != entries.end() && it->second.range == range && it->second.observed_at >= settled_after;
        }

      private:
        struct cached_range
        {
            std::int8_t range;
            clock::time_point observed_at;
        };

        std::unordered_map<key_t, cached_range> entries;
        clock::time_point settled_after{};
    };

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
}  // namespace provizio

#endif  // PROVIZIO_RADAR_API_ROS2_RADAR_RANGE
