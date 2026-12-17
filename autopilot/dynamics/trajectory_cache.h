#pragma once

#include <concepts>
#include <cstddef>
#include <iterator>
#include <map>
#include <optional>

#include "state_estimate.h"

namespace celeris {
    /*
        find may return any exact hit. preceding may return only a restartable
        post-event sample at or before the target. Eviction and misses are legal.
        Successful invalidation erases the entire indicated range, including
        query-only answers. A failed operation may evict but cannot corrupt entries.
        All returned objects are independent values. One owner, sequential access.
    */
    template<class Cache, class Y>
    concept trajectory_cache = std::default_initializable<Cache> &&
        requires(Cache& cache, const Cache& view, simulation::Timestamp t, const Y& value) {
            { view.find(t) } -> std::same_as<std::optional<Y>>;
            { view.preceding(t) } -> std::same_as<std::optional<StateEstimate<Y>>>;
            { view.size() } -> std::same_as<std::size_t>;
            { cache.store(t, value, true) } -> std::same_as<void>;
            { cache.invalidate_from(t) } -> std::same_as<std::size_t>;
            { cache.discard_before(t) } -> std::same_as<std::size_t>;
        };

    template<class Y>
    class MapTrajectoryCache {
    public:
        using Timestamp = simulation::Timestamp;

        [[nodiscard]]
        std::optional<Y> find(Timestamp t) const {
            auto entry = m_checkpoints.find(t);
            if (entry != m_checkpoints.end()) {
                return entry->second;
            }
            entry = m_answers.find(t);
            if (entry != m_answers.end()) {
                return entry->second;
            }
            return std::nullopt;
        }

        [[nodiscard]]
        std::optional<StateEstimate<Y>> preceding(Timestamp t) const {
            auto entry = m_checkpoints.upper_bound(t);
            if (entry == m_checkpoints.begin()) {
                return std::nullopt;
            }
            --entry;
            return StateEstimate<Y>{entry->second, entry->first};
        }

        void store(Timestamp t, const Y& state, bool checkpoint) {
            auto& target = checkpoint ? m_checkpoints : m_answers;
            auto& other = checkpoint ? m_answers : m_checkpoints;
            other.erase(t);
            target.erase(t);
            target.emplace(t, state);
        }

        std::size_t invalidate_from(Timestamp t) {
            const auto before = size();
            m_checkpoints.erase(m_checkpoints.lower_bound(t), m_checkpoints.end());
            m_answers.erase(m_answers.lower_bound(t), m_answers.end());
            return before - size();
        }

        std::size_t discard_before(Timestamp t) {
            const auto before = size();
            m_checkpoints.erase(m_checkpoints.begin(), m_checkpoints.lower_bound(t));
            m_answers.erase(m_answers.begin(), m_answers.lower_bound(t));
            return before - size();
        }

        [[nodiscard]]
        std::size_t size() const noexcept {
            return m_checkpoints.size() + m_answers.size();
        }

    private:
        std::map<Timestamp, Y> m_checkpoints;
        std::map<Timestamp, Y> m_answers;
    };
}
