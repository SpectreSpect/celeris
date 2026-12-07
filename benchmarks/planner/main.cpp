#include <array>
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

#ifdef CELERIS_HAS_SMAC
#include "autopilot/smac_runner.h"
#include "preset_grid.h"
#endif

namespace planner_benchmark {
    namespace {
        using Clock = std::chrono::steady_clock;
        using Milliseconds = std::chrono::duration<double, std::milli>;
        constexpr NonholonomicAStar::NonholonomicAStarParams search_defaults{};

        struct Options {
            std::string_view output;
            bool compare_turns = false;
            bool compare_smac = false;
            bool legacy_footprint = false;
        };

        void print_usage(std::ostream& out) {
            out << "Usage: planner_benchmark [--compare-turns] [--compare-smac] "
                "[--legacy-footprint] <output.csv>\n"
                "By default runs all flat presets with the unimpended path.\n"
                "--compare-turns runs both reference modes on each right-angle preset "
                "with Reeds–Shepp connections allowed only near the goal.\n"
                "--compare-smac adds Nav2 Smac Hybrid A* to each selected scene "
                "(requires CELERIS_BUILD_SMAC_BENCHMARK=ON).\n"
                "--legacy-footprint uses the previous centerline check for VoxNav-GPU.\n"
                "A display connection is required for Vulkan.\n";
        }

        std::optional<Options> parse_options(int argc, char** argv) {
            if (argc < 2) {
                return std::nullopt;
            }

            Options options{.output = argv[argc - 1]};
            if (options.output.empty() || options.output.starts_with("--")) {
                return std::nullopt;
            }
            for (int i = 1; i < argc - 1; ++i) {
                const std::string_view flag = argv[i];
                if (flag == "--compare-turns" && !options.compare_turns) {
                    options.compare_turns = true;
                } else if (flag == "--compare-smac" && !options.compare_smac) {
                    options.compare_smac = true;
                } else if (flag == "--legacy-footprint" && !options.legacy_footprint) {
                    options.legacy_footprint = true;
                } else {
                    return std::nullopt;
                }
            }
            return options;
        }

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
            std::string_view termination = "not_finished";
            std::optional<std::uint64_t> expanded_states;
            std::optional<double> plan_ms;
            std::optional<double> validation_ms;
            std::optional<double> unimpended_path_ms;
            std::optional<std::size_t> plain_astar_points;
            std::optional<std::size_t> reference_waypoints;
            std::optional<PathMetrics> path;
            std::string details;
        };

        struct PlannerProfile {
            std::string_view planner;
            std::string_view reference_mode;
            std::string_view goal_connection_mode;
        };

        PlannerProfile voxnav_profile(
            ReferencePathMode mode,
            GoalConnectionMode connection,
            Footprint::CollisionMode footprint)
        {
            return {
                footprint == Footprint::CollisionMode::vehicle_bounds
                    ? "voxnav_gpu_vehicle_bounds" : "voxnav_gpu",
                mode == ReferencePathMode::unimpended ? "unimpended" : "raw_a_star",
                connection == GoalConnectionMode::near_goal_only ? "near_goal_only" : "normal"
            };
        }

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
            if (metrics.goal_position_error_m > search_defaults.max_goal_position_error ||
                metrics.goal_heading_error_rad > search_defaults.max_goal_heading_error_radians) {
                return "The route ends outside the goal pose tolerance.";
            }
            if (!metrics.collision_free) {
                return "The swept vehicle body intersects or touches an obstacle.";
            }
            return nullptr;
        }

        void validate_path(
            Run& run,
            std::span<const PathPoint> path,
            const planner_test_scene::Scene& scene,
            const VehicleGeometry& vehicle)
        {
            const auto start = Clock::now();
            try {
                run.path = measure_path(
                    path,
                    {scene.start.position, scene.start.heading},
                    {scene.goal.position, scene.goal.heading},
                    vehicle,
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
            run.validation_ms = Milliseconds(Clock::now() - start).count();
        }

        Run run_voxnav(
            PresetRunner& runner,
            const planner_test_scene::Scene& scene,
            ReferencePathMode mode,
            GoalConnectionMode connection)
        {
            const auto result = runner.plan(scene.start, scene.goal, mode, connection);
            const auto termination = termination_name(result.termination);
            Run run{
                .status = termination,
                .termination = termination,
                .expanded_states = result.expanded_states,
                .details = result.error
            };
            if (result.termination != SearchTermination::error || result.total_time_ms > 0) {
                run.plan_ms = result.total_time_ms;
            }
            if (result.termination == SearchTermination::error) {
                return run;
            }
            run.unimpended_path_ms = result.unimpended_path_time_ms;
            run.plain_astar_points = result.plain_astar_path.path.size();
            run.reference_waypoints = result.unimpended_path.size();
            if (result.nonholonomic_astar_path.empty()) {
                return run;
            }

            const auto conversion_start = Clock::now();
            try {
                const auto path = convert_route(result.nonholonomic_astar_path);
                validate_path(run, path, scene, runner.vehicle());
            } catch (const std::invalid_argument& error) {
                run.status = "invalid_path";
                run.details = error.what();
                run.validation_ms = Milliseconds(Clock::now() - conversion_start).count();
            }
            return run;
        }

#ifdef CELERIS_HAS_SMAC
        using planning::SmacRunner;
        using planning::SmacTermination;

        constexpr PlannerProfile smac_profile{
            "nav2_smac_hybrid_reeds_shepp_" CELERIS_SMAC_VERSION,
            "",
            "smac_analytic"
        };

        std::string_view termination_name(SmacTermination termination) {
            switch (termination) {
                case SmacTermination::found:
                    return "found";
                case SmacTermination::no_path:
                    return "no_path";
                case SmacTermination::expansion_limit:
                    return "expansion_limit";
                case SmacTermination::invalid_endpoints:
                    return "invalid_endpoints";
                case SmacTermination::error:
                    return "error";
            }
            return "unknown_termination";
        }

        Run run_smac(
            SmacRunner& runner,
            const planner_test_scene::Scene& scene,
            const VehicleGeometry& vehicle)
        {
            runner.load(scene.pillars, {
                .camera = preset_grid_view,
                .radius = preset_grid_radius,
                .chunk_size = preset_grid_chunk_size,
                .origin = glm::dvec2(0.0)
            });
            const auto result = runner.plan(
                {scene.start.position, scene.start.heading},
                {scene.goal.position, scene.goal.heading}
            );
            const auto termination = termination_name(result.termination);
            Run run{
                .status = termination,
                .termination = termination,
                .expanded_states = result.expanded_states,
                .plan_ms = result.plan_ms,
                .details = result.error
            };
            if (result.termination == SmacTermination::found) {
                validate_path(run, result.path, scene, vehicle);
            }
            return run;
        }
#endif

        void write_run(
            std::ostream& out,
            const planner_test_scene::Group& group,
            const planner_test_scene::Choice& choice,
            const PlannerProfile& profile,
            const Run& run)
        {
            CsvRow row(out);
            row.field(group.name);
            row.field(choice.name);
            row.field(choice.preset != planner_test_scene::Preset::sealed_goal);
            row.field(profile.planner);
            row.field(profile.reference_mode);
            row.field(profile.goal_connection_mode);
            row.field(search_defaults.max_goal_position_error);
            row.field(search_defaults.max_goal_heading_error_radians);
            row.field(run.termination);
            row.field(run.status);
            row.field(run.plan_ms);
            row.field(run.validation_ms);
            row.field(run.expanded_states);
            row.field(run.unimpended_path_ms);
            row.field(run.plain_astar_points);
            row.field(run.reference_waypoints);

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

    void run_benchmark(std::ostream& out, const Options& options) {
        out << "group,scene,expected_path,planner,reference_mode,goal_connection_mode,"
            "goal_position_tolerance_m,goal_heading_tolerance_rad,termination,status,plan_ms,"
            "validation_ms,expanded_states,unimpended_path_ms,plain_astar_points,"
            "reference_waypoints,length_m,reverse_length_m,gear_changes,"
            "min_clearance_m,goal_position_error_m,goal_heading_error_deg,details\n";

        constexpr std::array modes{
            ReferencePathMode::unimpended,
            ReferencePathMode::raw_a_star
        };
        const auto active_modes = std::span(modes).first(options.compare_turns ? modes.size() : 1);
        const auto footprint = options.legacy_footprint
            ? Footprint::CollisionMode::centerline
            : Footprint::CollisionMode::vehicle_bounds;
        PresetRunner runner(PresetRunner::GoalAcceptance::tolerance, footprint);
#ifdef CELERIS_HAS_SMAC
        std::optional<SmacRunner> smac;
        if (options.compare_smac) {
            const auto& vehicle = runner.vehicle();
            const auto wheelbase = vehicle.front_axle_from_rear - vehicle.rear_axle_from_rear;
            smac.emplace(
                vehicle,
                wheelbase / std::tan(search_defaults.max_steer),
                search_defaults.max_goal_position_error,
                search_defaults.iteration_limit
            );
        }
#endif
        for (const auto& group : planner_test_scene::groups()) {
            for (const auto& choice : group.scenes) {
                const bool right_angle = planner_test_scene::is_right_angle_turn(choice.preset);
                if (options.compare_turns && !right_angle) {
                    continue;
                }
                const auto connection = right_angle
                    ? GoalConnectionMode::near_goal_only
                    : GoalConnectionMode::normal;
                auto profile = voxnav_profile(active_modes.front(), connection, footprint);
                try {
                    const auto scene = planner_test_scene::make(choice.preset);
                    runner.load(scene);
                    for (const auto mode : active_modes) {
                        profile = voxnav_profile(mode, connection, footprint);
                        write_run(
                            out,
                            group,
                            choice,
                            profile,
                            run_voxnav(runner, scene, mode, connection)
                        );
                    }
#ifdef CELERIS_HAS_SMAC
                    if (smac) {
                        profile = smac_profile;
                        write_run(
                            out,
                            group,
                            choice,
                            profile,
                            run_smac(*smac, scene, runner.vehicle())
                        );
                    }
#endif
                } catch (const std::exception& error) {
                    write_run(out, group, choice, profile, Run{
                        .status = "runner_error",
                        .termination = "error",
                        .details = error.what()
                    });
                    throw;
                }
            }
        }
    }
}

int main(int argc, char** argv) {
    if (argc == 2 && std::string_view(argv[1]) == "--help") {
        planner_benchmark::print_usage(std::cout);
        return 0;
    }

    const auto options = planner_benchmark::parse_options(argc, argv);
    if (!options) {
        planner_benchmark::print_usage(std::cerr);
        return 2;
    }
#ifndef CELERIS_HAS_SMAC
    if (options->compare_smac) {
        std::cerr << "Smac comparison requires CELERIS_BUILD_SMAC_BENCHMARK=ON.\n";
        return 2;
    }
#endif

    try {
        const auto output_path = std::string(options->output);
        std::ofstream out(output_path);
        out.exceptions(std::ios::failbit | std::ios::badbit);
        out.imbue(std::locale::classic());
        out << std::boolalpha << std::fixed << std::setprecision(6);
        planner_benchmark::run_benchmark(out, *options);
        out.close();
        std::cout << "Wrote " << output_path << '\n';
    } catch (const std::exception& error) {
        std::cerr << "Planner benchmark failed: " << error.what() << '\n';
        return 1;
    }
}
