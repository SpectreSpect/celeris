#pragma once

#include <algorithm>
#include <compare>
#include <concepts>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <variant>

#include "state_estimate.h"

namespace celeris {
    struct TrajectorySettings {
        simulation::Duration step = std::chrono::milliseconds{10};
        std::uint64_t checkpoint_stride = 10;
        bool cache_enabled = true;
    };

    struct TrajectoryStatistics {
        std::uint64_t steps = 0;
        std::uint64_t event_applications = 0;
        std::uint64_t stores = 0;
        std::uint64_t invalidated = 0;
        std::uint64_t hits = 0;
        std::uint64_t queries = 0;
    };

    // Lower priority numbers run first. Equal priorities preserve insertion order.
    struct EventId {
        simulation::Timestamp timestamp;
        int priority;
        std::uint64_t sequence;

        auto operator<=>(const EventId&) const = default;

        static EventId first(simulation::Timestamp time) {
            return {time, std::numeric_limits<int>::min(), 0};
        }

        static EventId last(simulation::Timestamp time) {
            return {time, std::numeric_limits<int>::max(), UINT64_MAX};
        }
    };

    template<class Y>
    struct PrescribedState {
        Y value;
    };

    template<class Y, class Event>
    using EventHistory = std::map<EventId, std::variant<Event, PrescribedState<Y>>>;

    /*
        The flow owns its physical configuration. Given a valid state and a
        positive interval no longer than the configured step it advances to the
        left limit at 'to', resolving any autonomous transitions in the interval.
        Scheduled events at 'to' are handled afterwards. The transition accepts
        every reachable input state for each admitted event. All replay-relevant
        memory, including discrete modes, belongs to Y. Copies must be independent.
        validate throws on invalid inputs. Failures must not alter later results.
    */
    template<class Flow, class Y>
    concept continuous_flow = requires(
        const Flow& flow,
        const Y& state,
        simulation::Timestamp from,
        simulation::Timestamp to)
    {
        { flow.validate(state) } -> std::same_as<void>;
        { flow(state, from, to) } -> std::same_as<Y>;
    };

    template<class Transition, class Y, class Event>
    concept discrete_transition = requires(
        const Transition& transition,
        const Y& state,
        const Event& event)
    {
        { transition.validate(event) } -> std::same_as<void>;
        { transition(state, event) } -> std::same_as<Y>;
    };

    /*
        Off-grid queries never move this grid. Elapsed time is an unsigned
        difference so a run spanning the signed clock origin cannot overflow.
        The final increment is bounded by the target, even near Timestamp::max().
    */
    class FixedStepGrid {
    public:
        using Timestamp = simulation::Timestamp;
        using Duration = simulation::Duration;
        using Ticks = std::make_unsigned_t<Duration::rep>;

        explicit FixedStepGrid(TrajectorySettings settings)
            :   m_step(settings.step.count()),
                m_stride(settings.checkpoint_stride)
        {
            if (settings.step <= Duration::zero() || !m_stride) {
                throw std::invalid_argument("Step and checkpoint stride must be positive");
            }
        }

        [[nodiscard]]
        Timestamp next(Timestamp origin, Timestamp from, Timestamp target) const {
            const auto distance = m_step - elapsed(origin, from) % m_step;
            return from + Duration{std::min(distance, elapsed(from, target))};
        }

        [[nodiscard]]
        Timestamp floor(Timestamp origin, Timestamp t) const {
            return t - Duration{elapsed(origin, t) % m_step};
        }

        [[nodiscard]]
        bool checkpoint(Timestamp origin, Timestamp t) const {
            const auto offset = elapsed(origin, t);
            return offset % m_step == 0 && (offset / m_step) % m_stride == 0;
        }

    private:
        static Ticks elapsed(Timestamp from, Timestamp to) {
            return static_cast<Ticks>(to.time_since_epoch().count()) -
                static_cast<Ticks>(from.time_since_epoch().count());
        }

        Ticks m_step;
        std::uint64_t m_stride;
    };

    /*
        The grid bounds every call to Flow. The read-only event range splits a
        step exactly at the next change, in EventId order. Only complete buckets
        become visible to the checkpoint sink. The caller supplies either the
        seed before its bucket or an already resolved checkpoint, never an
        arbitrary cached query. Each iteration advances by at least one tick.
    */
    template<
        class Y,
        class Event,
        continuous_flow<Y> Flow,
        discrete_transition<Y, Event> Transition>
    class ForwardTrajectoryEvaluator {
    public:
        using Timestamp = simulation::Timestamp;
        using History = EventHistory<Y, Event>;

        ForwardTrajectoryEvaluator(Flow flow, Transition transition, TrajectorySettings settings)
            :   m_flow(std::move(flow)),
                m_transition(std::move(transition)),
                m_grid(settings)
        {}

        void validate_state(const Y& state) const {
            m_flow.validate(state);
        }

        void validate_event(const Event& event) const {
            m_transition.validate(event);
        }

        [[nodiscard]]
        Timestamp grid_floor(Timestamp origin, Timestamp time) const {
            return m_grid.floor(origin, time);
        }

        template<class Sink>
            requires requires(Sink& sink, Timestamp t, const Y& value) {
                sink.store(t, value, true);
            }
        [[nodiscard]]
        Y evaluate(
            Timestamp origin,
            StateEstimate<Y> start,
            bool resume,
            Timestamp target,
            const History& events,
            Sink& sink,
            TrajectoryStatistics& stats) const
        {
            auto& [state, time] = start;
            auto it = resume ? events.upper_bound(EventId::last(time))
                             : events.lower_bound(EventId::first(time));

            for (;;) {
                if (!resume) {
                    const bool has_event = it != events.end() && it->first.timestamp == time;
                    while (it != events.end() && it->first.timestamp == time) {
                        const auto& change = it->second;
                        if (const auto* event = std::get_if<Event>(&change)) {
                            state = m_transition(std::as_const(state), *event);
                            validate_state(state);
                        } else {
                            state = std::get<PrescribedState<Y>>(change).value;
                        }
                        ++stats.event_applications;
                        ++it;
                    }
                    const bool restart = has_event || m_grid.checkpoint(origin, time);
                    if (restart || time == target) {
                        sink.store(time, state, restart);
                    }
                }
                if (time == target) {
                    return std::move(state);
                }

                auto stop = m_grid.next(origin, time, target);
                if (it != events.end()) {
                    stop = std::min(stop, it->first.timestamp);
                }
                state = m_flow(std::as_const(state), time, stop);
                validate_state(state);
                ++stats.steps;
                time = stop;
                resume = false;
            }
        }

    private:
        Flow m_flow;
        Transition m_transition;
        FixedStepGrid m_grid;
    };
}
