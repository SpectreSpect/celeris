#include <algorithm>
#include <array>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "autopilot/dynamics/gazelle_simulation.h"
#include "autopilot/vehicle_geometry.h"

namespace {
    using namespace std::chrono_literals;
    using celeris::models::GazelleSimulation;
    using celeris::models::VehicleEvent;
    using celeris::models::late_heading_correction;
    using celeris::models::make_gazelle_system;
    using celeris::models::schedule_drive;
    using celeris::simulation::Duration;
    using celeris::simulation::Timestamp;

    constexpr Timestamp measured_at{1500ms};
    constexpr Timestamp delivered_at{GazelleSimulation::delivery};
    constexpr int repetitions = 5;

    struct Run {
        std::vector<VehicleState> answers;
        celeris::TrajectoryStatistics stats;
        double milliseconds;
    };

    VehicleEvent make_correction(const VehicleGeometry& geometry) {
        auto source = make_gazelle_system(geometry, false);
        schedule_drive(source);
        return late_heading_correction(source(measured_at), std::numbers::pi / 12.0);
    }

    std::vector<Timestamp> query_times(int hz) {
        std::vector<Timestamp> times;
        constexpr auto ticks_per_second = std::chrono::duration_cast<Duration>(1s).count();
        const auto count = GazelleSimulation::duration.count() * hz;
        times.reserve(count);
        for (int i = 1; i <= count; ++i) {
            times.emplace_back(Duration{ticks_per_second * i / hz});
        }
        return times;
    }

    Run measure(
        const VehicleGeometry& geometry,
        const std::vector<Timestamp>& times,
        const VehicleEvent& correction,
        bool cache_enabled)
    {
        auto system = make_gazelle_system(geometry, cache_enabled);
        schedule_drive(system);
        Run run;
        run.answers.reserve(times.size());

        // A delivery between polls is visible at the first poll at or after 2.7 s.
        const auto arrival = std::lower_bound(times.begin(), times.end(), delivered_at);
        const auto start = std::chrono::steady_clock::now();
        for (auto it = times.begin(); it != times.end(); ++it) {
            if (it == arrival) {
                system.insert_event(measured_at, correction);
            }
            run.answers.push_back(system(*it));
        }
        const auto elapsed = std::chrono::steady_clock::now() - start;
        run.milliseconds = std::chrono::duration<double, std::milli>(elapsed).count();
        run.stats = system.statistics();
        return run;
    }

    void verify(const Run& replay, const Run& cached, const std::vector<Timestamp>& times) {
        if (cached.stats.invalidated == 0 || replay.stats.invalidated != 0 ||
            replay.stats.queries != times.size() || cached.stats.queries != times.size()) {
            throw std::runtime_error("Unexpected query or invalidation count");
        }
        for (std::size_t i = 0; i < times.size(); ++i) {
            if (replay.answers[i] != cached.answers[i]) {
                const auto ticks = times[i].time_since_epoch().count();
                throw std::runtime_error(
                    "Vehicle states diverged at " + std::to_string(ticks) + " ns"
                );
            }
        }
    }

    void write_row(std::ostream& out, int hz, int repeat, bool cached, const Run& run) {
        const auto& stats = run.stats;
        out << hz << ',' << repeat << ',' << (cached ? "cached" : "replay") << ','
            << stats.queries << ',' << stats.steps << ',' << stats.event_applications << ','
            << stats.stores << ',' << stats.hits << ',' << stats.invalidated << ','
            << run.milliseconds << '\n';
    }

    double median(std::array<double, repetitions> values) {
        std::sort(values.begin(), values.end());
        return values[values.size() / 2];
    }

    void compare_rate(
        const VehicleGeometry& geometry,
        const VehicleEvent& correction,
        int hz,
        std::ostream& csv)
    {
        const auto times = query_times(hz);
        std::array<double, repetitions> replay_ms;
        std::array<double, repetitions> cached_ms;
        Run replay;
        Run cached;
        for (int i = 0; i < repetitions; ++i) {
            // Alternate order so that neither mode always runs on a cold CPU.
            if (i % 2 == 0) {
                replay = measure(geometry, times, correction, false);
                cached = measure(geometry, times, correction, true);
            } else {
                cached = measure(geometry, times, correction, true);
                replay = measure(geometry, times, correction, false);
            }
            verify(replay, cached, times);
            replay_ms[i] = replay.milliseconds;
            cached_ms[i] = cached.milliseconds;
            write_row(csv, hz, i + 1, false, replay);
            write_row(csv, hz, i + 1, true, cached);
        }
        std::cout << std::setw(4) << hz << std::setw(9) << times.size()
            << std::setw(15) << replay.stats.steps << std::setw(15) << cached.stats.steps
            << std::setw(13) << cached.stats.invalidated << std::setw(12) << median(replay_ms)
            << std::setw(12) << median(cached_ms) << '\n';
    }
}

int main(int argc, char** argv) {
    if (argc > 2) {
        std::cerr << "Usage: " << argv[0] << " [results.csv]\n";
        return 2;
    }
    try {
        const auto config = std::filesystem::path(CELERIS_SOURCE_DIR) /
            "configs/vehicles/gazelle_next_sim.yaml";
        const auto geometry = load_vehicle_geometry(config);
        const auto correction = make_correction(geometry);
        std::ostringstream csv;
        csv << "hz,repeat,mode,queries,steps,event_applications,stores,exact_hits,"
            << "invalidated,wall_ms\n"
            << std::fixed << std::setprecision(6);
        std::cout << "Gazelle, 8 s, +15 deg at 1.5 s delivered at 2.7 s, "
            << repetitions << " pairs per rate, median wall time\n"
            << "  Hz  Queries   Replay steps   Cached steps  Invalidated   Replay ms   Cached ms\n"
            << std::fixed << std::setprecision(3);
        for (const int hz : {5, 15, 30, 60}) {
            compare_rate(geometry, correction, hz, csv);
        }
        std::cout << "All sampled vehicle states matched exactly.\n";

        if (argc == 2) {
            std::ofstream out;
            out.exceptions(std::ios::failbit | std::ios::badbit);
            out.open(argv[1]);
            out << csv.str();
            out.close();
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
    return 0;
}
