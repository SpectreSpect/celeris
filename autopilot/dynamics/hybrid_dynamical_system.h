#pragma once

#include "trajectory_adapter.h"

namespace celeris {
    /*
        Flow and Transition agree on the same state, units, admissible domain
        and physical configuration. The step must be supported by Flow.
        Initial state is the state before scheduled events at the initial time.
        After rebase, absorbed events are part of the new initial state.
    */
    template<
        class State,
        class Event,
        continuous_flow<State> Flow,
        discrete_transition<State, Event> Transition,
        trajectory_cache<State> Cache = MapTrajectoryCache<State>>
    class HybridDynamicalSystem final
        : public TrajectoryAdapter<
            State,
            Event,
            ForwardTrajectoryEvaluator<State, Event, Flow, Transition>,
            Cache> {
    public:
        using Evaluator = ForwardTrajectoryEvaluator<State, Event, Flow, Transition>;
        using Base = TrajectoryAdapter<State, Event, Evaluator, Cache>;

        HybridDynamicalSystem(
            StateEstimate<State> initial,
            Flow flow,
            Transition transition,
            TrajectorySettings settings = {})
            :   Base(
                    std::move(initial),
                    Evaluator(std::move(flow), std::move(transition), settings),
                    settings.cache_enabled
                )
        {}
    };
}
