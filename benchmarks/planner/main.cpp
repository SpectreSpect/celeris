#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <locale>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include "path_metrics.h"
#include "preset_runner.h"

namespace planner_benchmark {
    namespace {
        using Clock = std::chrono::steady_clock;
        using Milliseconds = std::chrono::duration<double, std::milli>;

        class CsvRow {
        public:
            explicit CsvRow(std::ostream& out) : m_out(out) {}

            void field(std::string_view value) {
                separator();
                m_out.put('"');
                for (const char character : value) {
                    if (character == '"') {
                        m_out.put('"');
                    }
                    m_out.put(character);
                }
                m_out.put('"');
            }

            template<class T>
                requires std::is_arithmetic_v<T>
            void field(T value) {
                separator();
                m_out << value;
            }

            template<class T>
            void field(const std::optional<T>& value) {
                if (value) {
                    field(*value);
                } else {
                    separator();
                }
            }

        private:
            void separator() {
                if (m_has_field) {
                    m_out.put(',');
                }
                m_has_field = true;
            }

            std::ostream& m_out;
            bool m_has_field = false;
        };

        struct Run {
            std::string_view status = "not_finished";
            SearchTermination termination = SearchTermination::not_finished;
            std::optional<std::uint64_t> expanded_states;
            std::optional<double> plan_ms;
            std::optional<double> validation_ms;
            std::optional<PathMetrics> path;
            std::string details;
        };

        std::string_view termination_name(SearchTermination termination) {
            switch (termination) {
                case SearchTermination::not_finished:
                    return "not_finished";
                case SearchTermination::found:
                    return "found";
                case SearchTermination::frontier_exhausted:
                    return "frontier_exhausted";
                case SearchTermination::expansion_limit:
                    return "expansion_limit";
                case SearchTermination::invalid_endpoints:
                    return "invalid_endpoints";
                case SearchTermination::no_reference:
                    return "no_reference";
                case SearchTermination::error:
                    return "error";
                case SearchTermination::cancelled:
                    return "cancelled";
            }
            return "unknown_termination";
        }

        std::vector<PathPoint> convert_route(std::span<const NonholonomicPos> route) {
            std::vector<PathPoint> path;
            path.reserve(route.size());
            for (const auto& point : route) {
                if (!std::isfinite(point.pos.y) || std::abs(point.pos.y) > 0.01f) {
                    throw std::invalid_argument("A route sample is off the flat surface.");
                }
                if (point.dir != -1 && point.dir != 1) {
                    throw std::invalid_argument("A route sample has an invalid direction.");
                }
                path.push_back({{{point.pos.x, point.pos.z}, point.theta}, int(point.dir)});
            }
            return path;
        }

        const char* invalid_path_reason(const PathMetrics& metrics) {
            if (!metrics.starts_at_requested_pose) {
                return "The route starts outside the pose tolerance.";
            }
            if (!metrics.reaches_requested_pose) {
                return "The route ends outside the goal pose tolerance.";
            }
            if (!metrics.collision_free) {
                return "The swept vehicle body intersects or touches an obstacle.";
            }
            return nullptr;
        }

        Run run_preset(PresetRunner& runner, const planner_test_scene::Scene& scene) {
            runner.load(scene);
            const auto result = runner.plan(scene.start, scene.goal);
            Run run{
                .status = termination_name(result.termination),
                .termination = result.termination,
                .expanded_states = result.expanded_states,
                .details = result.error
            };
            if (result.termination != SearchTermination::error || result.total_time_ms > 0) {
                run.plan_ms = result.total_time_ms;
            }
            if (result.termination == SearchTermination::error) {
                return run;
            }
            if (result.nonholonomic_astar_path.empty()) {
                return run;
            }

            const auto validation_start = Clock::now();
            try {
                const auto path = convert_route(result.nonholonomic_astar_path);
                run.path = measure_path(
                    path,
                    {scene.start.position, scene.start.heading},
                    {scene.goal.position, scene.goal.heading},
                    runner.vehicle(),
                    scene.pillars,
                    planner_test_scene::voxel_size
                );
                const auto reason = invalid_path_reason(*run.path);
                run.status = reason ? "invalid_path" : "valid_path";
                run.details = reason ? reason : "";
            } catch (const std::invalid_argument& error) {
                run.status = "invalid_path";
                run.details = error.what();
            }
            run.validation_ms = Milliseconds(Clock::now() - validation_start).count();
            return run;
        }

        void write_run(
            std::ostream& out,
            const planner_test_scene::Group& group,
            const planner_test_scene::Choice& choice,
            const Run& run)
        {
            CsvRow row(out);
            row.field(group.name);
            row.field(choice.name);
            row.field(choice.preset != planner_test_scene::Preset::sealed_goal);
            row.field("voxnav_gpu");
            row.field(termination_name(run.termination));
            row.field(run.status);
            row.field(run.plan_ms);
            row.field(run.validation_ms);
            row.field(run.expanded_states);

            const auto* path = run.path ? &*run.path : nullptr;
            row.field(path ? std::optional(path->length_m) : std::nullopt);
            row.field(path ? std::optional(path->reverse_length_m) : std::nullopt);
            row.field(path ? std::optional(path->gear_changes) : std::nullopt);
            row.field(path ? path->min_clearance_m : std::nullopt);
            row.field(path ? std::optional(path->goal_position_error_m) : std::nullopt);
            constexpr double degrees = 180.0 / std::numbers::pi_v<double>;
            row.field(path ? std::optional(path->goal_heading_error_rad * degrees) : std::nullopt);
            row.field(run.details);
            out << '\n';
        }
    }

    void run_benchmark(std::ostream& out) {
        out << "group,scene,expected_path,planner,termination,status,plan_ms,validation_ms,"
            "expanded_states,length_m,reverse_length_m,gear_changes,min_clearance_m,"
            "goal_position_error_m,goal_heading_error_deg,details\n";

        PresetRunner runner;
        for (const auto& group : planner_test_scene::groups()) {
            for (const auto& choice : group.scenes) {
                Run run;
                try {
                    run = run_preset(runner, planner_test_scene::make(choice.preset));
                } catch (const std::exception& error) {
                    write_run(out, group, choice, Run{
                        .status = "runner_error",
                        .termination = SearchTermination::error,
                        .details = error.what()
                    });
                    throw;
                }
                write_run(out, group, choice, run);
            }
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 2 || std::string_view(argv[1]) == "--help") {
        const bool help = argc == 2;
        auto& stream = help ? std::cout : std::cerr;
        stream << "Usage: planner_benchmark <output.csv>\n"
            "Runs all flat presets once using the Celeris Vulkan runtime. "
            "A display connection is required.\n";
        return help ? 0 : 2;
    }

    try {
        std::ofstream out(argv[1]);
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.imbue(std::locale::classic());
        out << std::boolalpha << std::fixed << std::setprecision(6);
        planner_benchmark::run_benchmark(out);
        out.close();
        std::cout << "Wrote " << argv[1] << '\n';
    } catch (const std::exception& error) {
        std::cerr << "Planner benchmark failed: " << error.what() << '\n';
        return 1;
    }
}
