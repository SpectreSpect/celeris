#pragma once

#include <array>
#include <chrono>
#include <cstdint>
#include <functional>
#include <stdexcept>

#include "autopilot/dynamics/clock.h"

namespace celeris::tests {
    inline void require_trajectory(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    /*
        The factory creates independent trajectories at t = 0 with a 10 ms step,
        parameterized by (cache enabled, checkpoint stride). The supplied events
        must be admissible in all tested orders. The comparator covers the entire
        restartable state, including discrete memory. These are fixture conditions
        for this suite, not requirements on the production state or its factory.
    */
    template<class Factory, class Event, class Equivalent = std::equal_to<>>
    void check_trajectory_contract(
        Factory make,
        const Event& first,
        const Event& second,
        const Event& third,
        Equivalent equivalent = {})
    {
        using namespace std::chrono_literals;
        using simulation::Timestamp;
        constexpr Timestamp start{};
        constexpr auto edit = start + 27ms;
        constexpr auto later = start + 61ms;
        constexpr std::array times{
            start,
            start + 3ms,
            start + 10ms,
            edit - 1ns,
            edit,
            edit + 1ns,
            start + 30ms,
            start + 56ms,
            later,
            start + 103ms
        };

        auto reference = make(false, 1);
        reference.insert_event(start, first);
        reference.insert_event(edit, second);
        reference.insert_event(later, third);
        for (auto stride : {1u, 3u, 100u}) {
            auto system = make(true, stride);
            system.insert_event(later, third);
            system.insert_event(start, first);
            const auto prefix = system(edit - 1ns);
            static_cast<void>(system(edit));
            static_cast<void>(system(times.back()));
            const auto inserted = system.insert_event(edit, second);
            require_trajectory(equivalent(system(edit - 1ns), prefix), "Late event changed prefix");

            for (std::size_t i = 0; i < times.size(); ++i) {
                const auto back = times[times.size() - i - 1];
                const auto result = system.define_state_at(back);
                require_trajectory(result.timestamp == back, "Snapshot timestamp changed");
                require_trajectory(equivalent(result.state, reference(back)), "Replay mismatch");
                require_trajectory(
                    equivalent(system(back), result.state),
                    "Repeated query changed"
                );
                require_trajectory(
                    equivalent(system(times[i]), reference(times[i])),
                    "Answer depends on query order or checkpoint stride"
                );
            }

            auto replacement = make(false, 1);
            replacement.insert_event(start, first);
            replacement.insert_event(edit, first);
            replacement.insert_event(later, third);
            system.replace_event(inserted, first);
            for (const auto time : times) {
                require_trajectory(
                    equivalent(system(time), replacement(time)),
                    "Bad replacement"
                );
            }
            system.erase_event(inserted);
            auto erased = make(false, 1);
            erased.insert_event(start, first);
            erased.insert_event(later, third);
            for (const auto time : times) {
                require_trajectory(equivalent(system(time), erased(time)), "Erased event survived");
            }

            system.insert_event(edit, second);
            system.branch_at(edit);
            auto branch = make(false, 1);
            branch.insert_event(start, first);
            branch.insert_event(edit, second);
            for (const auto time : times) {
                require_trajectory(equivalent(system(time), branch(time)), "Incorrect branch");
            }
        }

        // Rebasing inside a step must preserve the original integration partition.
        for (const bool cached : {false, true}) {
            auto system = make(cached, 3);
            auto original = make(false, 1);
            for (auto* trajectory : {&system, &original}) {
                trajectory->insert_event(start + 21ms, first);
                trajectory->insert_event(later, third);
            }
            static_cast<void>(system(times.back()));
            system.rebase_at(edit);
            for (const auto time : {edit, edit + 1ns, start + 30ms, later, times.back()}) {
                require_trajectory(
                    equivalent(system(time), original(time)),
                    "Off-grid rebase changed the numerical trajectory"
                );
            }
            system.insert_event(edit + 1ms, second);
            original.insert_event(edit + 1ms, second);
            require_trajectory(
                equivalent(system(times.back()), original(times.back())),
                "New event after rebase used the wrong integration seed"
            );

            system.rebase_at(later);
            const auto absorbed = original(later);
            require_trajectory(equivalent(system(later), absorbed), "Rebase replayed an event");
            system.insert_event(later, first, -1);
            original.insert_event(later, first, 1);
            require_trajectory(
                equivalent(system(times.back()), original(times.back())),
                "Event at the new origin did not follow absorbed events"
            );
        }
    }
}
