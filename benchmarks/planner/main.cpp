#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <locale>
#include <numbers>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

#include "a_star/voxnav_2d.h"
#include "autopilot/planar_occupancy_grid.h"
#include "path_metrics.h"
#include "preset_grid.h"
#include "preset_runner.h"
#include "volume_path_metrics.h"

#ifdef CELERIS_HAS_SMAC
#include "autopilot/smac_runner.h"
#endif

namespace planner_benchmark {
    namespace {
        using Clock = std::chrono::steady_clock;
        using Milliseconds = std::chrono::duration<double, std::milli>;
        constexpr PathPlanner::Desc planner_defaults{};
        constexpr auto& search_defaults = planner_defaults.nonholonomic_astar;
        constexpr auto default_footprint = Footprint::CollisionMode::inflated_map;
        constexpr int timing_samples = 30;

        struct Options {
            std::string_view output;
            bool compare_turns = false;
            bool compare_smac = false;
            bool compare_voxnav_2d = false;
            bool voxnav_2d_only = false;
            bool compare_state_keys = false;
            bool timing = false;
            bool vertical_clearance = false;
            bool without_guide = false;
            bool export_geometry = false;
            int samples = timing_samples;
            Footprint::CollisionMode footprint = default_footprint;
            bool no_reference_clearance = false;
            bool batch_chunk_reads = false;
            bool profile_nonholonomic = false;
            MotionDirectionPolicy motion_direction_policy = MotionDirectionPolicy::allow_reverse;
        };

        bool uses_voxnav_2d(const Options& options) {
            return options.compare_voxnav_2d || options.voxnav_2d_only;
        }

        void print_usage(std::ostream& out) {
            out << "Usage: planner_benchmark [--compare-turns] [--compare-smac] "
                "[--compare-voxnav-2d | --voxnav-2d-only] [--compare-state-keys] [--timing] "
                "[--rectangular-footprint | --legacy-footprint] [--no-reference-clearance] "
                "[--batch-chunk-reads] [--profile-nonholonomic] [--prefer-forward] "
                "[--vertical-clearance] [--without-guide] [--samples N] "
                "[--export-geometry] <output.csv>\n"
                "By default runs all flat presets with the unimpended path and inflated GPU map.\n"
                "--compare-turns runs both reference modes on each right-angle preset "
                "with Reeds–Shepp connections allowed only near the goal.\n"
                "--compare-smac adds Nav2 Smac Hybrid A* to each selected scene "
                "(requires CELERIS_BUILD_SMAC_BENCHMARK=ON).\n"
                "--compare-voxnav-2d adds the CPU VoxNav planner to the selected configurations.\n"
                "--voxnav-2d-only runs those CPU configurations without initializing Vulkan.\n"
                "--compare-smac --timing runs " << timing_samples << " pairs per scene "
                "with both maps prepared before timing. Use the default planner settings.\n"
                "--compare-turns --timing measures both guide modes with prepared maps.\n"
                "--compare-state-keys --timing measures four state keys with the unimpended guide. "
                "Combine with --compare-turns for the four near-goal-only turn presets.\n"
                "--without-guide adds a run without guide following to --compare-turns.\n"
                "--vertical-clearance selects the platform and roof scenes.\n"
                "--samples sets the number of measured requests per case in timing mode.\n"
                "--export-geometry writes scene and route coordinates to <output.csv>.geometry.csv.\n"
                "--rectangular-footprint uses swept rectangular body checks for VoxNav-GPU.\n"
                "--legacy-footprint uses the uninflated centerline check for VoxNav-GPU.\n"
                "--no-reference-clearance disables the wall clearance for the VoxNav-GPU guide.\n"
                "--batch-chunk-reads reads the support chunk below a vertical seam together "
                "with the requested chunk.\n"
                "--profile-nonholonomic records VoxNav-GPU search and footprint timings "
                "and call counts.\n"
                "--prefer-forward accepts a permitted single-gear shot from the start, then "
                "tries forward-only search if needed.\n"
                "A display connection is required for Vulkan.\n";
        }

        std::optional<Options> parse_options(int argc, char** argv) {
            if (argc < 2) {
                return std::nullopt;
            }

            Options options{.output = argv[argc - 1]};
            bool custom_samples = false;
            if (options.output.empty() || options.output.starts_with("--")) {
                return std::nullopt;
            }
            for (int i = 1; i < argc - 1; ++i) {
                const std::string_view flag = argv[i];
                if (flag == "--compare-turns" && !options.compare_turns) {
                    options.compare_turns = true;
                } else if (flag == "--compare-smac" && !options.compare_smac) {
                    options.compare_smac = true;
                } else if (flag == "--compare-voxnav-2d" && !options.compare_voxnav_2d) {
                    options.compare_voxnav_2d = true;
                } else if (flag == "--voxnav-2d-only" && !options.voxnav_2d_only) {
                    options.voxnav_2d_only = true;
                } else if (flag == "--compare-state-keys" && !options.compare_state_keys) {
                    options.compare_state_keys = true;
                } else if (flag == "--timing" && !options.timing) {
                    options.timing = true;
                } else if (flag == "--vertical-clearance" && !options.vertical_clearance) {
                    options.vertical_clearance = true;
                } else if (flag == "--without-guide" && !options.without_guide) {
                    options.without_guide = true;
                } else if (flag == "--export-geometry" && !options.export_geometry) {
                    options.export_geometry = true;
                } else if (flag == "--samples" && !custom_samples && i + 1 < argc - 1) {
                    const std::string_view value = argv[++i];
                    const auto end = value.data() + value.size();
                    const auto parsed = std::from_chars(value.data(), end, options.samples);
                    if (parsed.ec != std::errc{} || parsed.ptr != end || options.samples <= 0 ||
                        options.samples == std::numeric_limits<int>::max()) {
                        return std::nullopt;
                    }
                    custom_samples = true;
                } else if (flag == "--rectangular-footprint" &&
                    options.footprint == default_footprint) {
                    options.footprint = Footprint::CollisionMode::terrain_vehicle_bounds;
                } else if (flag == "--legacy-footprint" &&
                    options.footprint == default_footprint) {
                    options.footprint = Footprint::CollisionMode::centerline;
                } else if (flag == "--no-reference-clearance" && !options.no_reference_clearance) {
                    options.no_reference_clearance = true;
                } else if (flag == "--batch-chunk-reads" && !options.batch_chunk_reads) {
                    options.batch_chunk_reads = true;
                } else if (flag == "--profile-nonholonomic" && !options.profile_nonholonomic) {
                    options.profile_nonholonomic = true;
                } else if (flag == "--prefer-forward" &&
                    options.motion_direction_policy == MotionDirectionPolicy::allow_reverse) {
                    options.motion_direction_policy = MotionDirectionPolicy::prefer_forward;
                } else {
                    return std::nullopt;
                }
            }
            if ((custom_samples && !options.timing) ||
                (options.without_guide && !options.compare_turns) ||
                (options.vertical_clearance && options.compare_turns)) {
                return std::nullopt;
            }
            if (options.voxnav_2d_only && (options.compare_voxnav_2d || options.compare_smac ||
                options.batch_chunk_reads || options.profile_nonholonomic)) {
                return std::nullopt;
            }
            if (uses_voxnav_2d(options) && options.footprint == Footprint::CollisionMode::centerline) {
                return std::nullopt;
            }
            if (options.compare_state_keys &&
                (!options.timing || options.compare_smac || options.without_guide)) {
                return std::nullopt;
            }
            if (options.timing &&
                ((!options.compare_smac && !options.compare_turns && !options.compare_state_keys &&
                    !uses_voxnav_2d(options)) ||
                 (options.compare_smac && options.compare_turns) ||
                 options.footprint != default_footprint || options.no_reference_clearance ||
                 options.batch_chunk_reads ||
                 options.motion_direction_policy != MotionDirectionPolicy::allow_reverse)) {
                return std::nullopt;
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
            std::optional<OccupancyGrid3D::ChunkReadbacks> readbacks;
            std::optional<double> nonholonomic_astar_ms;
            std::optional<NonholonomicAStar::SearchProfile> nonholonomic_profile;
            std::optional<double> scene_load_ms;
            std::optional<double> voxel_preload_ms;
            std::optional<int> sample;
            std::optional<double> initialize_ms;
            std::optional<double> plain_astar_ms;
            std::vector<VolumePathPoint> route;
            std::vector<NonholonomicPos> guide;
            std::optional<double> planar_projection_ms;
            std::optional<std::size_t> grid_expanded_states;
        };

        struct PlannerProfile {
            std::string_view planner;
            std::string_view reference_mode;
            std::string_view goal_connection_mode;
            std::optional<double> preferred_reference_clearance_m;
            std::optional<bool> batch_chunk_reads;
            std::optional<std::string_view> motion_direction_policy;
            std::string_view state_key_mode{};
        };

        struct VoxNavConfig {
            ReferencePathMode reference_mode;
            StateKeyMode state_key_mode = StateKeyMode::pose;
        };

        constexpr planning::PlanarGridView planar_view{
            .camera = preset_grid_view,
            .radius = preset_grid_radius,
            .chunk_size = preset_grid_chunk_size,
            .origin = glm::dvec2(0.0)
        };

        enum class PlannerKind {
            voxnav_gpu,
            voxnav_2d,
            smac
        };

        struct BenchmarkCase {
            PlannerKind kind;
            VoxNavConfig config;
        };

        struct BenchmarkSample {
            PlannerProfile profile;
            Run run;
        };

        std::string_view voxnav_planner_name(Footprint::CollisionMode footprint) {
            switch (footprint) {
                case Footprint::CollisionMode::inflated_map:
                    return "voxnav_gpu_inflated_map";
                case Footprint::CollisionMode::vehicle_bounds:
                case Footprint::CollisionMode::terrain_vehicle_bounds:
                    return "voxnav_gpu_vehicle_bounds";
                case Footprint::CollisionMode::centerline:
                    return "voxnav_gpu";
            }
            throw std::logic_error("Unknown VoxNav-GPU footprint mode.");
        }

        std::string_view reference_name(ReferencePathMode mode) {
            switch (mode) {
                case ReferencePathMode::unimpended:
                    return "unimpended";
                case ReferencePathMode::raw_a_star:
                    return "raw_a_star";
                case ReferencePathMode::none:
                    return "none";
            }
            throw std::logic_error("Unknown guide mode.");
        }

        std::string_view state_key_name(StateKeyMode mode) {
            switch (mode) {
                case StateKeyMode::pose:
                    return "pose";
                case StateKeyMode::pose_direction:
                    return "pose_direction";
                case StateKeyMode::pose_guide_index:
                    return "pose_guide_index";
                case StateKeyMode::pose_direction_guide_index:
                    return "pose_direction_guide_index";
            }
            throw std::logic_error("Unknown state key mode.");
        }

        PlannerProfile voxnav_profile(
            VoxNavConfig config,
            GoalConnectionMode connection,
            double preferred_reference_clearance_m,
            const Options& options)
        {
            return {
                voxnav_planner_name(options.footprint),
                reference_name(config.reference_mode),
                connection == GoalConnectionMode::near_goal_only ? "near_goal_only" : "normal",
                preferred_reference_clearance_m,
                options.batch_chunk_reads,
                options.motion_direction_policy == MotionDirectionPolicy::prefer_forward
                    ? "prefer_forward" : "allow_reverse",
                state_key_name(config.state_key_mode)
            };
        }

        PlannerProfile voxnav_2d_profile(
            VoxNavConfig config,
            GoalConnectionMode connection,
            double preferred_reference_clearance_m,
            const Options& options)
        {
            auto profile = voxnav_profile(
                config, connection, preferred_reference_clearance_m, options
            );
            profile.planner = options.footprint == default_footprint
                ? "voxnav_2d" : "voxnav_2d_vehicle_bounds";
            profile.batch_chunk_reads.reset();
            return profile;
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

        std::vector<VolumePathPoint> convert_route(
            std::span<const NonholonomicPos> route,
            bool volume)
        {
            std::vector<VolumePathPoint> path;
            path.reserve(route.size());
            for (const auto& point : route) {
                if (!std::isfinite(point.pos.y) || (!volume && std::abs(point.pos.y) > 0.01f)) {
                    throw std::invalid_argument("A route sample has an invalid height.");
                }
                if (point.dir != -1 && point.dir != 1) {
                    throw std::invalid_argument("A route sample has an invalid direction.");
                }
                path.push_back({
                    {{{point.pos.x, point.pos.z}, point.theta}, int(point.dir)},
                    point.pos.y
                });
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
            const planner_test_scene::Scene& scene,
            const VehicleGeometry& vehicle,
            bool volume)
        {
            const auto start = Clock::now();
            const Pose source{scene.start.position, scene.start.heading};
            const Pose goal{scene.goal.position, scene.goal.heading};
            constexpr auto resolution = planner_test_scene::voxel_size;
            try {
                if (volume) {
                    run.path = measure_volume_path(
                        run.route, source, goal, vehicle, scene.pillars, resolution
                    );
                } else {
                    std::vector<PathPoint> planar;
                    planar.reserve(run.route.size());
                    for (const auto& point : run.route) {
                        planar.push_back(point.planar);
                    }
                    run.path = measure_path(planar, source, goal, vehicle, scene.pillars, resolution);
                }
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
            VoxNavConfig config,
            GoalConnectionMode connection,
            MotionDirectionPolicy motion_direction_policy,
            double scene_load_ms,
            bool volume)
        {
            auto result = runner.plan(
                scene.start,
                scene.goal,
                config.reference_mode,
                connection,
                motion_direction_policy,
                config.state_key_mode
            );
            const auto termination = termination_name(result.termination);
            Run run{
                .status = termination,
                .termination = termination,
                .expanded_states = result.expanded_states,
                .details = result.error,
                .readbacks = result.chunk_readbacks,
                .nonholonomic_profile = result.nonholonomic_profile,
                .scene_load_ms = scene_load_ms
            };
            if (result.termination != SearchTermination::error || result.total_time_ms > 0) {
                run.plan_ms = result.total_time_ms;
                run.nonholonomic_astar_ms = result.nonholonomic_astar_time_ms;
                run.initialize_ms = result.initialize_time_ms;
                run.plain_astar_ms = result.plain_astar_time_ms;
            }
            if (result.termination == SearchTermination::error) {
                return run;
            }
            run.unimpended_path_ms = result.unimpended_path_time_ms;
            run.plain_astar_points = result.plain_astar_path.path.size();
            run.reference_waypoints = result.unimpended_path.size();
            run.guide = std::move(result.unimpended_path);
            if (result.nonholonomic_astar_path.empty()) {
                return run;
            }

            const auto conversion_start = Clock::now();
            try {
                run.route = convert_route(result.nonholonomic_astar_path, volume);
                validate_path(run, scene, runner.vehicle(), volume);
            } catch (const std::invalid_argument& error) {
                run.status = "invalid_path";
                run.details = error.what();
                run.validation_ms = Milliseconds(Clock::now() - conversion_start).count();
            }
            return run;
        }

        void validate_planar_path(
            Run& run,
            std::span<const PathPoint> path,
            const planner_test_scene::Scene& scene,
            const VehicleGeometry& vehicle,
            bool volume)
        {
            const auto conversion_start = Clock::now();
            try {
                if (volume) {
                    run.route = lift_path_to_support(
                        path, scene.pillars, planner_test_scene::voxel_size
                    );
                } else {
                    run.route.reserve(path.size());
                    for (const auto& point : path) {
                        run.route.push_back({point, 0.0});
                    }
                }
                validate_path(run, scene, vehicle, volume);
            } catch (const std::invalid_argument& error) {
                run.status = "invalid_path";
                run.details = error.what();
                run.validation_ms = Milliseconds(Clock::now() - conversion_start).count();
            }
        }

        Run run_voxnav_2d(
            planning::VoxNav2DPlanner& runner,
            const planner_test_scene::Scene& scene,
            const VehicleGeometry& vehicle,
            const planning::VoxNav2DOptions& options,
            bool volume)
        {
            auto result = runner.plan(
                {scene.start.position, scene.start.heading},
                {scene.goal.position, scene.goal.heading},
                options
            );
            const auto termination = termination_name(result.termination);
            Run run{
                .status = termination,
                .termination = termination,
                .expanded_states = result.expanded_states,
                .plan_ms = result.plan_ms,
                .unimpended_path_ms = result.unimpended_path_ms,
                .plain_astar_points = result.plain_astar_points,
                .reference_waypoints = result.guide.size(),
                .nonholonomic_astar_ms = result.nonholonomic_astar_ms,
                .initialize_ms = result.initialize_ms,
                .plain_astar_ms = result.plain_astar_ms,
                .grid_expanded_states = result.grid_expanded_states
            };
            run.guide.reserve(result.guide.size());
            for (const auto& waypoint : result.guide) {
                run.guide.push_back({
                    .pos = {static_cast<float>(waypoint.x), 0.0f, static_cast<float>(waypoint.y)}
                });
            }
            if (result.termination == SearchTermination::found) {
                validate_planar_path(run, result.path, scene, vehicle, volume);
            }
            return run;
        }

#ifdef CELERIS_HAS_SMAC
        using planning::SmacRunner;
        using planning::SmacTermination;

        constexpr PlannerProfile smac_profile{
            "nav2_smac_hybrid_reeds_shepp_" CELERIS_SMAC_VERSION,
            "",
            "smac_analytic",
            std::nullopt,
            std::nullopt,
            std::nullopt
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

        double load_smac_scene(SmacRunner& runner, const planner_test_scene::Scene& scene) {
            const auto start = Clock::now();
            runner.load(scene.pillars, planar_view);
            return Milliseconds(Clock::now() - start).count();
        }

        Run run_smac(
            SmacRunner& runner,
            const planner_test_scene::Scene& scene,
            const VehicleGeometry& vehicle,
            bool volume)
        {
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
                validate_planar_path(run, result.path, scene, vehicle, volume);
            }
            return run;
        }
#endif

        void write_readback(CsvRow& row, const OccupancyGrid3D::ReadbackMetrics* stats) {
            row.field(stats ? std::optional(stats->chunks) : std::nullopt);
            row.field(stats ? std::optional(stats->submissions) : std::nullopt);
            row.field(stats ? std::optional(stats->total_ms) : std::nullopt);
            row.field(stats ? std::optional(stats->fence_wait_ms) : std::nullopt);
        }

        void write_search_timer(CsvRow& row, const AvgTimer* timer) {
            row.field(timer ? std::optional(timer->total_ms()) : std::nullopt);
            row.field(timer ? std::optional(timer->n) : std::nullopt);
        }

        void write_run(
            std::ostream& out,
            const planner_test_scene::Group& group,
            const planner_test_scene::Choice& choice,
            const PlannerProfile& profile,
            const Run& run,
            bool planar_metrics)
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
            row.field(profile.preferred_reference_clearance_m);
            row.field(profile.batch_chunk_reads);
            const auto* readbacks = run.readbacks ? &*run.readbacks : nullptr;
            write_readback(row, readbacks ? &readbacks->raw : nullptr);
            write_readback(row, readbacks ? &readbacks->guide : nullptr);
            write_readback(row, readbacks ? &readbacks->body : nullptr);
            row.field(run.nonholonomic_astar_ms);
            const auto* search = run.nonholonomic_profile ? &*run.nonholonomic_profile : nullptr;
            write_search_timer(row, search ? &search->shot : nullptr);
            write_search_timer(row, search ? &search->shot_passability : nullptr);
            write_search_timer(row, search ? &search->primitive_passability : nullptr);
            write_search_timer(row, search ? &search->heuristic : nullptr);

            const auto* footprint = search ? &search->footprint : nullptr;
            write_search_timer(row, footprint ? &footprint->ground : nullptr);
            write_search_timer(row, footprint ? &footprint->support : nullptr);
            write_search_timer(row, footprint ? &footprint->body_pose : nullptr);
            write_search_timer(row, footprint ? &footprint->body_sweep : nullptr);
            row.field(run.scene_load_ms);
            row.field(profile.motion_direction_policy);
            row.field(run.voxel_preload_ms);
            row.field(run.sample);
            row.field(run.initialize_ms);
            row.field(run.plain_astar_ms);
            row.field(profile.state_key_mode);
            if (planar_metrics) {
                row.field(run.planar_projection_ms);
                row.field(run.grid_expanded_states);
            }
            out << '\n';
        }

        void write_geometry(
            std::ostream& out,
            std::string_view scene,
            std::string_view planner,
            std::string_view reference,
            std::string_view kind,
            double x,
            double y,
            double z,
            double value,
            int flag,
            std::string_view state_key_mode = {})
        {
            CsvRow row(out);
            row.field(scene);
            row.field(planner);
            row.field(reference);
            row.field(kind);
            row.field(x);
            row.field(y);
            row.field(z);
            row.field(value);
            row.field(flag);
            row.field(state_key_mode);
            out << '\n';
        }

        void write_scene_geometry(
            std::ostream& out,
            std::string_view name,
            const planner_test_scene::Scene& scene,
            const VehicleGeometry& vehicle)
        {
            constexpr auto resolution = double(planner_test_scene::voxel_size);
            write_geometry(
                out, name, "", "", "dimensions", vehicle.size.x, vehicle.size.y, vehicle.size.z,
                resolution, 0
            );
            write_geometry(
                out, name, "", "", "rear_axle", vehicle.rear_axle_from_rear, 0.0, 0.0, 0.0, 0
            );
            write_geometry(
                out, name, "", "", "start",
                scene.start.position.x, 0.0, scene.start.position.y, scene.start.heading, 0
            );
            write_geometry(
                out, name, "", "", "goal",
                scene.goal.position.x, 0.0, scene.goal.position.y, scene.goal.heading, 0
            );
            for (const auto& pillar : scene.pillars) {
                write_geometry(
                    out, name, "", "", "span", pillar.x * resolution, pillar.base * resolution,
                    pillar.z * resolution, pillar.top() * resolution, pillar.is_support
                );
            }
        }

        void write_run_geometry(
            std::ostream& out,
            std::string_view name,
            const PlannerProfile& profile,
            const Run& run)
        {
            for (const auto& point : run.route) {
                write_geometry(
                    out, name, profile.planner, profile.reference_mode, "route",
                    point.planar.pose.position.x, point.height_m, point.planar.pose.position.y,
                    point.planar.pose.heading, point.planar.direction, profile.state_key_mode
                );
            }
            for (const auto& point : run.guide) {
                write_geometry(
                    out, name, profile.planner, profile.reference_mode, "guide",
                    point.pos.x, point.pos.y, point.pos.z, point.theta, 0, profile.state_key_mode
                );
            }
        }

        void require_measured_run(const Run& run) {
            if (!run.plan_ms || run.termination == "error") {
                throw std::runtime_error("Planner did not complete a timing sample: " + run.details);
            }

            if (run.readbacks &&
                (run.readbacks->raw.submissions || run.readbacks->guide.submissions ||
                 run.readbacks->body.submissions)) {
                throw std::runtime_error("A timing sample issued an occupancy chunk readback.");
            }
        }

    }

    void run_benchmark(std::ostream& out, std::ostream* geometry, const Options& options) {
        out << "group,scene,expected_path,planner,reference_mode,goal_connection_mode,"
            "goal_position_tolerance_m,goal_heading_tolerance_rad,termination,status,plan_ms,"
            "validation_ms,expanded_states,unimpended_path_ms,plain_astar_points,"
            "reference_waypoints,length_m,reverse_length_m,gear_changes,"
            "min_clearance_m,goal_position_error_m,goal_heading_error_deg,details,"
            "preferred_reference_clearance_m,batch_chunk_reads,"
            "raw_chunks_read,raw_read_submissions,raw_read_ms,raw_fence_wait_ms,"
            "guide_chunks_read,guide_read_submissions,guide_read_ms,guide_fence_wait_ms,"
            "body_chunks_read,body_read_submissions,body_read_ms,body_fence_wait_ms,"
            "nonholonomic_astar_ms,shot_ms,shot_calls,shot_passability_ms,shot_passability_calls,"
            "primitive_passability_ms,primitive_passability_calls,heuristic_ms,heuristic_calls,"
            "footprint_ground_ms,footprint_ground_calls,footprint_support_ms,footprint_support_calls,"
            "footprint_body_pose_ms,footprint_body_pose_calls,"
            "footprint_body_sweep_ms,footprint_body_sweep_calls,scene_load_ms,"
            "motion_direction_policy,voxel_preload_ms,sample,initialize_ms,plain_astar_ms,"
            "state_key_mode";
        const bool include_planar_metrics = uses_voxnav_2d(options);
        if (include_planar_metrics) {
            out << ",planar_projection_ms,grid_expanded_states";
        }
        out << '\n';

        constexpr std::array guide_configs{
            VoxNavConfig{ReferencePathMode::unimpended},
            VoxNavConfig{ReferencePathMode::raw_a_star},
            VoxNavConfig{ReferencePathMode::none}
        };
        constexpr std::array key_configs{
            VoxNavConfig{ReferencePathMode::unimpended, StateKeyMode::pose},
            VoxNavConfig{ReferencePathMode::unimpended, StateKeyMode::pose_direction},
            VoxNavConfig{ReferencePathMode::unimpended, StateKeyMode::pose_guide_index},
            VoxNavConfig{ReferencePathMode::unimpended, StateKeyMode::pose_direction_guide_index}
        };
        const auto guide_count = options.without_guide ? 3u : (options.compare_turns ? 2u : 1u);
        const auto active_configs = options.compare_state_keys
            ? std::span<const VoxNavConfig>(key_configs)
            : std::span(guide_configs).first(guide_count);
        std::vector<BenchmarkCase> cases;
        for (const auto config : active_configs) {
            if (!options.voxnav_2d_only) {
                cases.push_back({PlannerKind::voxnav_gpu, config});
            }
            if (include_planar_metrics) {
                cases.push_back({PlannerKind::voxnav_2d, config});
            }
        }
        if (options.compare_smac) {
            cases.push_back({PlannerKind::smac, active_configs.front()});
        }

        const auto footprint = options.footprint;
        const bool use_reference_clearance = !options.no_reference_clearance &&
            !options.vertical_clearance && footprint != Footprint::CollisionMode::inflated_map;
        std::optional<PresetRunner> gpu;
        if (!options.voxnav_2d_only) {
            gpu.emplace(
                PresetRunner::GoalAcceptance::tolerance,
                footprint,
                use_reference_clearance,
                options.batch_chunk_reads,
                options.profile_nonholonomic
            );
        }
        const auto vehicle = gpu ? gpu->vehicle() : load_preset_vehicle();
        const auto clearance = use_reference_clearance ? vehicle.size.x * 0.5 : 0.0;
        std::optional<planning::VoxNav2DPlanner> voxnav_2d;
        if (include_planar_metrics) {
            voxnav_2d.emplace(vehicle, planning::VoxNav2DConfig{
                .collision_mode = footprint == default_footprint
                    ? planning::VoxNav2DCollisionMode::inflated_map
                    : planning::VoxNav2DCollisionMode::rectangular_body,
                .expansion_limit = search_defaults.iteration_limit,
                .heading_bins = search_defaults.num_theta_bins,
                .integration_steps = static_cast<int>(search_defaults.integration_steps),
                .periodic_connection_interval = search_defaults.try_reeds_shepp_interval,
                .footprint_samples = static_cast<int>(planner_defaults.footprint_samples),
                .guide_window = static_cast<int>(planner_defaults.unimpended_window_size),
                .max_steer = search_defaults.max_steer,
                .primitive_length = search_defaults.motion_simulation_dist,
                .goal_position_tolerance = search_defaults.max_goal_position_error,
                .goal_heading_tolerance = search_defaults.max_goal_heading_error_radians,
                .allow_diagonal_moves = search_defaults.allow_diagonal_moves
            });
        }
#ifdef CELERIS_HAS_SMAC
        std::optional<SmacRunner> smac;
        if (options.compare_smac) {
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
                const bool volume = planner_test_scene::is_vertical_clearance(choice.preset);
                const bool right_angle = planner_test_scene::is_right_angle_turn(choice.preset);
                if (volume != options.vertical_clearance ||
                    (options.compare_turns && !right_angle)) {
                    continue;
                }
                const auto connection = right_angle && (!options.timing || options.compare_turns)
                    ? GoalConnectionMode::near_goal_only
                    : GoalConnectionMode::normal;
                auto profile = options.voxnav_2d_only
                    ? voxnav_2d_profile(active_configs.front(), connection, clearance, options)
                    : voxnav_profile(active_configs.front(), connection, clearance, options);
                try {
                    const auto scene = planner_test_scene::make(choice.preset);
                    if (geometry) {
                        write_scene_geometry(*geometry, choice.name, scene, vehicle);
                    }
                    double gpu_load_ms = 0.0;
                    std::optional<double> preload_ms;
                    if (gpu) {
                        const auto load_start = Clock::now();
                        gpu->load(scene);
                        gpu_load_ms = Milliseconds(Clock::now() - load_start).count();
                        if (options.timing) {
                            const auto preload_start = Clock::now();
                            gpu->preload_voxel_cache();
                            preload_ms = Milliseconds(Clock::now() - preload_start).count();
                        }
                    }

                    std::optional<planning::PlanarOccupancyGrid> planar_map;
                    std::optional<double> projection_ms;
                    std::optional<double> planar_load_ms;
                    if (voxnav_2d) {
                        const auto project_start = Clock::now();
                        planar_map.emplace(planning::project_planar_occupancy(
                            scene.pillars, planar_view, vehicle.size.y, planner_test_scene::voxel_size
                        ));
                        projection_ms = Milliseconds(Clock::now() - project_start).count();

                        const auto load_start = Clock::now();
                        voxnav_2d->load(*planar_map);
                        planar_load_ms = Milliseconds(Clock::now() - load_start).count();
                    }
#ifdef CELERIS_HAS_SMAC
                    std::optional<double> smac_load_ms;
                    if (smac) {
                        if (planar_map) {
                            const auto load_start = Clock::now();
                            smac->load(*planar_map);
                            smac_load_ms = Milliseconds(Clock::now() - load_start).count();
                        } else {
                            smac_load_ms = load_smac_scene(*smac, scene);
                        }
                    }
#endif
                    std::vector<BenchmarkSample> planned(cases.size());
                    const int first = options.timing ? 0 : 1;
                    const int last = options.timing ? options.samples : 1;
                    for (int sample = first; sample <= last; ++sample) {
                        const bool legacy_smac_order = options.compare_smac && !include_planar_metrics;
                        const auto sample_index = static_cast<std::size_t>(sample);
                        const auto shift = options.timing
                            ? (sample_index + legacy_smac_order) % cases.size() : 0;
                        for (std::size_t offset = 0; offset < cases.size(); ++offset) {
                            const auto index = (offset + shift) % cases.size();
                            const auto [kind, config] = cases[index];
                            Run run;
                            switch (kind) {
                                case PlannerKind::voxnav_gpu:
                                    profile = voxnav_profile(config, connection, clearance, options);
                                    run = run_voxnav(
                                        *gpu, scene, config, connection,
                                        options.motion_direction_policy, gpu_load_ms, volume
                                    );
                                    run.voxel_preload_ms = preload_ms;
                                    break;
                                case PlannerKind::voxnav_2d:
                                    profile = voxnav_2d_profile(
                                        config, connection, clearance, options
                                    );
                                    run = run_voxnav_2d(
                                        *voxnav_2d, scene, vehicle, {
                                            .reference_mode = config.reference_mode,
                                            .goal_connection = connection,
                                            .direction_policy = options.motion_direction_policy,
                                            .state_key_mode = config.state_key_mode,
                                            .use_reference_clearance = use_reference_clearance
                                        }, volume
                                    );
                                    run.scene_load_ms = planar_load_ms;
                                    run.planar_projection_ms = projection_ms;
                                    break;
                                case PlannerKind::smac:
#ifdef CELERIS_HAS_SMAC
                                    profile = smac_profile;
                                    run = run_smac(*smac, scene, vehicle, volume);
                                    run.scene_load_ms = smac_load_ms;
                                    run.planar_projection_ms = projection_ms;
                                    break;
#else
                                    throw std::logic_error("Smac is disabled in this build.");
#endif
                            }
                            if (options.timing) {
                                require_measured_run(run);
                                run.sample = sample;
                            }
                            planned[index] = {profile, std::move(run)};
                        }
                        if (sample == 0) {
                            continue;
                        }
                        const auto output_shift = legacy_smac_order ? 0 : shift;
                        for (std::size_t offset = 0; offset < cases.size(); ++offset) {
                            const auto index = (offset + output_shift) % cases.size();
                            const auto& record = planned[index];
                            write_run(
                                out, group, choice, record.profile, record.run, include_planar_metrics
                            );
                            if (sample == 1 && geometry) {
                                write_run_geometry(
                                    *geometry, choice.name, record.profile, record.run
                                );
                            }
                        }
                    }
                } catch (const std::exception& error) {
                    write_run(out, group, choice, profile, Run{
                        .status = "runner_error",
                        .termination = "error",
                        .details = error.what()
                    }, include_planar_metrics);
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
        std::optional<std::ofstream> geometry;
        if (options->export_geometry) {
            geometry.emplace(output_path + ".geometry.csv");
            geometry->exceptions(std::ios::failbit | std::ios::badbit);
            geometry->imbue(std::locale::classic());
            *geometry << std::fixed << std::setprecision(6)
                << "scene,planner,reference_mode,kind,x_m,y_m,z_m,value,flag,state_key_mode\n";
        }
        planner_benchmark::run_benchmark(out, geometry ? &*geometry : nullptr, *options);
        if (geometry) {
            geometry->close();
        }
        out.close();
        std::cout << "Wrote " << output_path << '\n';
    } catch (const std::exception& error) {
        std::cerr << "Planner benchmark failed: " << error.what() << '\n';
        return 1;
    }
}
