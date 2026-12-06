#pragma once

#include <concepts>
#include <map>
#include <optional>
#include <utility>

#include "clock.h"
#include "detail/store_timestamp_value.h"
#include "invalidation_region.h"

namespace celeris {
    /*
        Кэш с упорядоченными ключами. Записи хранятся до замены или
        инвалидирования. Интервальная область позволяет удалять диапазоны
        по границам, произвольный предикат проверяется на сохранённых ключах.
    */
    template<std::copy_constructible Y>
    class MapTrajectoryCache {
    public:
        using Timestamp = simulation::Timestamp;

        [[nodiscard]]
        std::optional<Y> find(Timestamp timestamp) const {
            const auto it = m_values.find(timestamp);

            if (it == m_values.end()) {
                return std::nullopt;
            }

            return std::optional<Y>{std::in_place, it->second};
        }

        void store(Timestamp timestamp, Y value) {
            detail::store_timestamp_value(m_values, timestamp, std::move(value));
        }

        template<invalidation_region Region>
        void invalidate(const Region& region) {
            if (const auto intervals = invalidation_intervals(region)) {
                for (const auto& interval : *intervals) {
                    erase_interval(interval);
                }

                return;
            }

            for (auto it = m_values.begin(); it != m_values.end();) {
                auto timestamp = it->first;
                if (region(timestamp)) {
                    it = m_values.erase(it);
                } else {
                    ++it;
                }
            }
        }

    private:
        void erase_interval(const TimeInterval& interval) {
            if (interval.lower && interval.upper && *interval.lower >= *interval.upper) {
                return;
            }

            const auto first =
                interval.lower ? m_values.lower_bound(*interval.lower) : m_values.begin();
            const auto last =
                interval.upper ? m_values.lower_bound(*interval.upper) : m_values.end();
            m_values.erase(first, last);
        }

        std::map<Timestamp, Y> m_values;
    };
}
