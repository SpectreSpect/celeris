#pragma once

#include <algorithm>
#include <concepts>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

#include "forward_trajectory_evaluator.h"
#include "trajectory_cache.h"

namespace celeris {
    /*
        For each fixed version of the model and input history, every admissible
        time has a single post-event value, independent of query order and cache
        contents. Reading the trajectory may populate a cache. Values are owned.
    */
    template<class Y>
    class TrajectoryInterface {
    public:
        virtual ~TrajectoryInterface() = default;

        [[nodiscard]]
        Y operator()(simulation::Timestamp time) {
            return evaluate(time);
        }

    private:
        virtual Y evaluate(simulation::Timestamp time) = 0;
    };

    namespace detail {
        // Only the adapter chooses whether to retain samples. The evaluator
        // receives no mutable access to the journal or previously saved values.
        template<class Y, trajectory_cache<Y> Cache>
        class CheckpointSink {
        public:
            CheckpointSink(
                Cache* cache,
                TrajectoryStatistics& stats,
                simulation::Timestamp first)
                :   m_cache(cache),
                    m_stats(stats),
                    m_first(first)
            {}

            void store(simulation::Timestamp time, const Y& value, bool restartable) {
                if (m_cache && time >= m_first) {
                    m_cache->store(time, value, restartable);
                    ++m_stats.stores;
                }
            }

        private:
            Cache* m_cache;
            TrajectoryStatistics& m_stats;
            simulation::Timestamp m_first;
        };
    }

    /*
        Consumer contract. A restartable point must reproduce the same suffix as
        replay from the beginning with the same grid origin. Between grid nodes
        and events, intermediate answers may only be used as exact hits.
        This family uses one-step causal propagation. A full grid node, completed
        event bucket or initial seed is sufficient to replay all later times.
        grid_floor returns the latest such grid node, ignoring events. Replaying
        from the latest of these three kinds of anchors never needs older history.
        The evaluator cannot retain the borrowed history, working seed or sink.
        Static admissibility of a journal is pointwise (state and event validators).
        A query can still fail, for example on numerical overflow. The evaluator
        must only publish valid, completed samples even when a later step fails.
    */
    template<class Evaluator, class Y, class Event, class Cache>
    concept trajectory_evaluator = trajectory_cache<Cache, Y> &&
        requires(
            const Evaluator& evaluator,
            const Y& state,
            const Event& event,
            const EventHistory<Y, Event>& history,
            simulation::Timestamp time,
            StateEstimate<Y> seed,
            detail::CheckpointSink<Y, Cache>& sink,
            TrajectoryStatistics& stats)
        {
            { evaluator.validate_state(state) } -> std::same_as<void>;
            { evaluator.validate_event(event) } -> std::same_as<void>;
            { evaluator.grid_floor(time, time) } -> std::same_as<simulation::Timestamp>;
            {
                evaluator.evaluate(time, std::move(seed), false, time, history, sink, stats)
            } -> std::same_as<Y>;
        };

    /*
        Source -> ordered const range for Evaluator. Seed -> caller-owned working
        copy. Cache -> exact answer or restartable checkpoint, plus a write-only sink.
        Edits are checked and prepared before invalidation. An allocation failure
        may cost cache entries but cannot leave stale data or a partial edit.
        The evaluator and history are privately owned. Use sequentially, without
        reentry or mutable aliases to model configuration. Event handles belong to
        one timeline. A fork inherits old handles. New handles are local to the
        chosen branch, even if another branch assigns the same sequence number.
    */
    template<class Y, class Event, class Evaluator, class Cache>
        requires std::copyable<Y> && trajectory_evaluator<Evaluator, Y, Event, Cache>
    class TrajectoryAdapter : public TrajectoryInterface<Y> {
    public:
        using Timestamp = simulation::Timestamp;
        using Estimate = StateEstimate<Y>;
        using History = EventHistory<Y, Event>;

        TrajectoryAdapter(Estimate initial, Evaluator evaluator, bool cache_enabled)
            :   m_evaluator(std::make_unique<const Evaluator>(std::move(evaluator))),
                m_use_cache(cache_enabled),
                m_origin(initial.timestamp),
                m_initial(prepare_initial(std::move(initial))),
                m_seed(m_initial)
        {
            // An arbitrary cache implementation may start with unrelated entries.
            m_cache.invalidate_from(Timestamp::min());
        }

        TrajectoryAdapter(const TrajectoryAdapter&) = delete;
        TrajectoryAdapter& operator=(const TrajectoryAdapter&) = delete;
        TrajectoryAdapter(TrajectoryAdapter&&) = delete;
        TrajectoryAdapter& operator=(TrajectoryAdapter&&) = delete;

        [[nodiscard]]
        Estimate initial_state() const {
            return *m_initial;
        }

        [[nodiscard]]
        Estimate define_state_at(Timestamp t) {
            return {evaluate(t), t};
        }

        [[nodiscard]]
        TrajectoryStatistics statistics() const noexcept {
            return m_stats;
        }

        [[nodiscard]]
        std::size_t cache_size() const {
            return m_cache.size();
        }

        [[nodiscard]]
        const History& events() const noexcept {
            return m_events;
        }

        // A separate history and cold cache for previews, branches or full replay.
        [[nodiscard]]
        std::unique_ptr<TrajectoryAdapter> fork(bool cache_enabled = true) const
            requires std::copy_constructible<Evaluator> && std::copy_constructible<Event>
        {
            auto copy = std::make_unique<TrajectoryAdapter>(
                *m_initial,
                *m_evaluator,
                cache_enabled
            );
            copy->m_origin = m_origin;
            copy->m_seed = m_seed;
            copy->m_events = m_events;
            copy->m_sequence = m_sequence;
            return copy;
        }

        EventId insert_event(Timestamp t, Event event, int priority = 0) {
            require_time(t);
            m_evaluator->validate_event(std::as_const(event));
            return insert(t, priority, std::move(event));
        }

        EventId prescribe(Timestamp t, Y value, int priority = 0) {
            require_time(t);
            m_evaluator->validate_state(std::as_const(value));
            return insert(t, priority, PrescribedState<Y>{std::move(value)});
        }

        void replace_event(EventId id, Event replacement) {
            auto entry = lookup(id);
            m_evaluator->validate_event(std::as_const(replacement));
            History prepared;
            prepared.emplace(id, std::move(replacement));
            invalidate_from(id.timestamp);
            m_events.erase(entry);
            m_events.insert(prepared.extract(prepared.begin()));
        }

        void erase_event(EventId id) {
            auto entry = lookup(id);
            invalidate_from(id.timestamp);
            m_events.erase(entry);
        }

        // Explicit editing operation. Ordinary reads and late insertions keep the future.
        void branch_at(Timestamp t) {
            require_time(t);
            auto first = m_events.upper_bound(EventId::last(t));
            if (first != m_events.end()) {
                invalidate_from(first->first.timestamp);
                m_events.erase(first, m_events.end());
            }
        }

        void clear_cache() {
            invalidate_from(Timestamp::min());
        }

        /*
            A different model starts at the retained initial state with its own
            grid. A hidden seed from before a rebase belongs to the old model.
            Validate the entire retained source before invalidating anything.
        */
        void replace_evaluator(Evaluator evaluator) {
            auto next = std::make_unique<const Evaluator>(std::move(evaluator));
            next->validate_state(m_initial->state);
            for (const auto& entry : m_events) {
                const auto& change = entry.second;
                if (const auto* event = std::get_if<Event>(&change)) {
                    next->validate_event(*event);
                } else {
                    next->validate_state(std::get<PrescribedState<Y>>(change).value);
                }
            }

            clear_cache();
            m_evaluator = std::move(next);
            m_seed = m_initial;
            m_origin = m_initial->timestamp;
        }

        void reset(Estimate initial) {
            auto prepared = prepare_initial(std::move(initial));
            clear_cache();
            m_events.clear();
            m_origin = prepared->timestamp;
            m_initial = std::move(prepared);
            m_seed = m_initial;
        }

        /*
            The cut absorbs its entire bucket. If the cut is inside a numerical
            step, keep exactly the last canonical state as a private seed so that
            shortening history does not split that step in future computations.
        */
        void rebase_at(Timestamp t) {
            require_time(t);
            const auto future = m_events.upper_bound(EventId::last(t));
            auto anchor = std::max(m_seed->timestamp, m_evaluator->grid_floor(m_origin, t));
            if (future != m_events.begin()) {
                anchor = std::max(anchor, std::prev(future)->first.timestamp);
            }

            auto initial = std::make_shared<const Estimate>(define_state_at(t));
            auto seed = initial;
            if (anchor < t) {
                seed = anchor < m_initial->timestamp
                    ? m_seed
                    : std::make_shared<const Estimate>(define_state_at(anchor));
            }

            m_stats.invalidated += m_cache.discard_before(t);
            m_events.erase(m_events.begin(), future);
            m_initial = std::move(initial);
            m_seed = std::move(seed);
        }

    private:
        using Change = typename History::mapped_type;

        [[nodiscard]]
        std::shared_ptr<const Estimate> prepare_initial(Estimate initial) const {
            m_evaluator->validate_state(std::as_const(initial.state));
            return std::make_shared<const Estimate>(std::move(initial));
        }

        void require_time(Timestamp t) const {
            if (t < m_initial->timestamp) {
                throw std::out_of_range("Time precedes the retained trajectory");
            }
        }

        typename History::iterator lookup(EventId id) {
            auto entry = m_events.find(id);
            if (entry == m_events.end()) {
                throw std::out_of_range("Unknown trajectory event");
            }
            return entry;
        }

        EventId insert(Timestamp time, int priority, Change change) {
            if (m_sequence == std::numeric_limits<std::uint64_t>::max()) {
                throw std::overflow_error("Event sequence exhausted");
            }
            const EventId id{time, priority, m_sequence + 1};
            invalidate_from(time);
            m_events.emplace(id, std::move(change));
            ++m_sequence;
            return id;
        }

        void invalidate_from(Timestamp time) {
            m_stats.invalidated += m_cache.invalidate_from(time);
        }

        Y evaluate(Timestamp t) override {
            require_time(t);
            ++m_stats.queries;
            std::optional<Estimate> checkpoint;
            if (m_use_cache) {
                if (auto exact = std::as_const(m_cache).find(t)) {
                    ++m_stats.hits;
                    return std::move(*exact);
                }
                checkpoint = std::as_const(m_cache).preceding(t);
            }

            detail::CheckpointSink<Y, Cache> sink(
                m_use_cache ? &m_cache : nullptr,
                m_stats,
                m_initial->timestamp
            );
            Estimate start = checkpoint ? std::move(*checkpoint) : *m_seed;
            return m_evaluator->evaluate(
                m_origin,
                std::move(start),
                checkpoint.has_value(),
                t,
                std::as_const(m_events),
                sink,
                m_stats
            );
        }

        std::unique_ptr<const Evaluator> m_evaluator;
        bool m_use_cache;
        Timestamp m_origin;
        std::shared_ptr<const Estimate> m_initial;
        std::shared_ptr<const Estimate> m_seed;
        History m_events;
        std::uint64_t m_sequence = 0;
        Cache m_cache{};
        TrajectoryStatistics m_stats;
    };
}
