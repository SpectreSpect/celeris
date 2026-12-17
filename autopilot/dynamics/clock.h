#pragma once

#include <chrono>
#include <stdexcept>
#include <type_traits>

namespace celeris {
    namespace simulation {
        struct Clock {
            using duration = std::chrono::nanoseconds;
            using rep = duration::rep;
            using period = duration::period;
            using time_point = std::chrono::time_point<Clock, duration>;
        };

        using Timestamp = Clock::time_point;
        using Duration = Clock::duration;

        [[nodiscard]]
        constexpr double to_seconds(Duration duration) noexcept {
            return std::chrono::duration<double>{duration}.count();
        }

        [[nodiscard]]
        constexpr double elapsed_seconds(Timestamp from, Timestamp to) {
            if (to <= from) {
                throw std::invalid_argument("Time interval must be positive");
            }

            using Unsigned = std::make_unsigned_t<Duration::rep>;
            const auto ticks = static_cast<Unsigned>(to.time_since_epoch().count()) -
                static_cast<Unsigned>(from.time_since_epoch().count());
            using Interval = std::chrono::duration<Unsigned, Duration::period>;
            return std::chrono::duration<double>(Interval{ticks}).count();
        }
    }
}
