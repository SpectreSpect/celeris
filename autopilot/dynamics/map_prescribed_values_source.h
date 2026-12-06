#pragma once

#include <concepts>
#include <map>
#include <optional>
#include <utility>

#include "clock.h"
#include "detail/store_timestamp_value.h"

namespace celeris {
    /*
        Источник заданных значений с упорядоченным обходом. При замене запись
        готовится отдельно, поэтому исключение оставляет прежнее содержимое.
    */
    template<std::copy_constructible Y>
    class MapPrescribedValuesSource {
    public:
        using Timestamp = simulation::Timestamp;
        using ConstIterator = typename std::map<Timestamp, Y>::const_iterator;

        [[nodiscard]]
        ConstIterator begin() const noexcept {
            return m_values.begin();
        }

        [[nodiscard]]
        ConstIterator end() const noexcept {
            return m_values.end();
        }

        [[nodiscard]]
        ConstIterator lower_bound(Timestamp timestamp) const {
            return m_values.lower_bound(timestamp);
        }

        [[nodiscard]]
        ConstIterator upper_bound(Timestamp timestamp) const {
            return m_values.upper_bound(timestamp);
        }

        [[nodiscard]]
        std::optional<Y> find(Timestamp timestamp) const {
            const auto it = m_values.find(timestamp);

            if (it == m_values.end()) {
                return std::nullopt;
            }

            return std::optional<Y>{std::in_place, it->second};
        }

        void set(Timestamp timestamp, Y value) {
            detail::store_timestamp_value(m_values, timestamp, std::move(value));
        }

        void erase(Timestamp timestamp) {
            m_values.erase(timestamp);
        }

    private:
        std::map<Timestamp, Y> m_values;
    };
}
