#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <map>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

#include "autopilot/path_planner.h"
#include "camera/camera.h"
#include "math_utils.h"
#include "voxel_grid_fixture.h"
#include "vulkan_self/vulkan_submit_context.h"

namespace {
    constexpr int chunk_side = terrain_test::test_chunk_side;
    using ResidentSlots = std::map<std::uint64_t, std::uint32_t>;
    using terrain_test::VoxelGridFixture;

    void require(bool condition, const char* message) {
        if (!condition) {
            throw std::runtime_error(message);
        }
    }

    bool same_voxel(const VoxelDataGPU& first, const VoxelDataGPU& second) {
        return first.type_flags == second.type_flags && first.color == second.color;
    }

    // The test height range occupies chunks -1 and 0 along the vertical axis.
    struct ChunkColumn {
        std::array<VoxelGridChunk, 2> layers;

        [[nodiscard]]
        const VoxelDataGPU& voxel(int x, int y, int z) const {
            if (y < 0) {
                return layers[0].voxel(x, y + chunk_side, z);
            }
            return layers[1].voxel(x, y, z);
        }

        [[nodiscard]]
        int surface_height(int x, int z) const {
            for (int y = chunk_side - 1; y >= -chunk_side; --y) {
                if (voxel(x, y, z).is_solid()) {
                    return y;
                }
            }
            throw std::runtime_error("A loaded terrain column was empty");
        }
    };

    void check_same_voxels(const ChunkColumn& actual, const ChunkColumn& original) {
        for (std::size_t layer = 0; layer < actual.layers.size(); ++layer) {
            const auto& a = actual.layers[layer].voxels();
            const auto& b = original.layers[layer].voxels();
            require(
                std::equal(a.begin(), a.end(), b.begin(), b.end(), same_voxel),
                "The same world chunk and settings produced different voxels"
            );
        }
    }

    void check_height(
        int actual,
        int expected,
        const terrain::Settings& settings,
        glm::ivec2 world)
    {
        if (actual == expected) {
            return;
        }

        // Compare the unrounded voxel index. Projection also shrinks the height of its top face.
        const float height = terrain::generate(settings, 1, 1, 1, world.x, world.y).min_height;
        const float index = height - settings.projection;
        const float boundary = std::min(actual, expected) + 0.5f;
        require(
            std::abs(actual - expected) == 1 && std::abs(index - boundary) < 0.0001f,
            "GPU height disagrees with the world field"
        );
    }

    void check_color(std::uint32_t actual, std::uint32_t expected) {
        for (int shift : {8, 16, 24}) {
            const int a = (actual >> shift) & 255;
            const int b = (expected >> shift) & 255;
            require(std::abs(a - b) <= 2, "GPU color disagrees with the world field");
        }
    }

    ResidentSlots read_resident_slots(VoxelGrid& grid) {
        const auto metadata = grid.buffers().chunk_meta.read_vector<ChunkMetaGPU>(
            grid.params().count_active_chunks
        );
        ResidentSlots slots;
        for (std::uint32_t id = 0; id < metadata.size(); ++id) {
            const auto& chunk = metadata[id];
            if (chunk.used != 0) {
                const auto key = (std::uint64_t(chunk.key_hi) << 32) | chunk.key_lo;
                require(slots.emplace(key, id).second, "Two live slots share a chunk position");
            }
        }
        return slots;
    }

    void check_sphere(
        const ResidentSlots& slots,
        const VoxelGrid::VoxelGridParams& params,
        glm::vec3 camera)
    {
        const glm::dvec3 chunk_size = glm::dvec3(params.chunk_size) * glm::dvec3(params.voxel_size);
        const double radius = params.render_distance;
        const glm::dvec3 position(camera);
        const glm::ivec3 first(glm::floor((position - radius) / chunk_size));
        const glm::ivec3 last(glm::floor((position + radius) / chunk_size));
        std::size_t count = 0;
        for (int z = first.z; z <= last.z; ++z) {
            for (int y = first.y; y <= last.y; ++y) {
                for (int x = first.x; x <= last.x; ++x) {
                    const auto center = (glm::dvec3(x, y, z) + 0.5) * chunk_size;
                    const auto delta = center - position;
                    if (glm::dot(delta, delta) <= radius * radius) {
                        ++count;
                        require(
                            slots.contains(math_utils::pack_key(x, y, z)),
                            "Missing a chunk inside the display sphere"
                        );
                    }
                }
            }
        }
        require(slots.size() == count, "A chunk remained outside the display sphere");
    }

    std::set<std::uint32_t> read_generation_batch(VoxelGrid& grid) {
        auto& list = grid.buffers().load_list;
        const auto count = list.read_scalar<std::uint32_t>();
        require(count <= grid.params().count_active_chunks, "Generation list exceeds capacity");
        if (count == 0) {
            return {};
        }
        const auto ids = list.read_vector<std::uint32_t>(count, sizeof(std::uint32_t));
        const std::set<std::uint32_t> unique(ids.begin(), ids.end());
        require(unique.size() == count, "A chunk was scheduled for generation twice");
        return unique;
    }

    class StreamingScene {
    public:
        StreamingScene(const terrain::Settings& settings, const VoxelGrid::VoxelGridDesc& desc)
            :   m_fixture(desc, terrain_test::host_memory),
                m_settings(settings)
        {}

        void move_to(glm::dvec3 target) {
            m_camera.position = glm::vec3(target - render_origin());
            update();
            require(
                m_fixture.grid().terrain_world_position(m_camera) == target,
                "World position changed on rebase"
            );
        }

        void set_render_distance(float radius) {
            m_fixture.grid().set_render_distance(radius);
            update();
        }

        ResidentSlots checked_slots() {
            auto& grid = m_fixture.grid();
            auto slots = read_resident_slots(grid);
            check_sphere(slots, grid.params(), m_camera.position);
            return slots;
        }

        [[nodiscard]]
        std::set<std::uint32_t> generation_batch() {
            return read_generation_batch(m_fixture.grid());
        }

        [[nodiscard]]
        glm::dvec3 render_origin() {
            const auto world = m_fixture.grid().terrain_world_position(m_camera);
            return world - glm::dvec3(m_camera.position);
        }

        void check_uniform_terrain(bool solid) {
            const auto slots = checked_slots();
            require(!slots.empty(), "Expected resident chunks at this altitude");
            auto& grid = m_fixture.grid();
            for (const auto& entry : slots) {
                const auto chunk = grid.read_chunk(math_utils::unpack_key(entry.first));
                for (const auto& voxel : chunk.voxels()) {
                    require(voxel.is_solid() == solid, "Wrong voxel content at this altitude");
                }
            }

            const auto draw_count = grid.buffers().indirect_cmds.read_scalar<std::uint32_t>();
            require(draw_count == 0, "Uniform terrain emitted a mesh at the sphere boundary");
        }

        void set_settings(const terrain::Settings& settings) {
            m_settings = settings;
            update();
        }

        [[nodiscard]]
        ChunkColumn read_column(glm::ivec2 world_chunk) {
            const glm::dvec3 origin = render_origin();
            const int x = world_chunk.x - static_cast<int>(origin.x / chunk_side);
            const int z = world_chunk.y - static_cast<int>(origin.z / chunk_side);
            return {.layers = {
                m_fixture.grid().read_chunk({x, -1, z}),
                m_fixture.grid().read_chunk({x, 0, z})
            }};
        }

        void check_against_field(glm::ivec2 world_chunk) {
            const ChunkColumn column = read_column(world_chunk);
            for (int z = 0; z < chunk_side; ++z) {
                for (int x = 0; x < chunk_side; ++x) {
                    const glm::ivec2 world = world_chunk * chunk_side + glm::ivec2(x, z);
                    const auto expected = terrain::sample(m_settings, world.x, world.y);
                    const int y = column.surface_height(x, z);
                    check_height(y, expected.y, m_settings, world);
                    check_color(column.voxel(x, y, z).color, expected.color);
                }
            }
        }

    private:
        void update() {
            m_fixture.grid().update_terrain(m_fixture.window(), m_camera, m_settings);
        }

        terrain_test::VoxelGridFixture m_fixture;
        Camera m_camera;
        terrain::Settings m_settings;
    };

    void check_incremental_move(const ResidentSlots& before, StreamingScene& scene) {
        const auto after = scene.checked_slots();
        require(before != after, "Test movement did not change sphere membership");
        std::set<std::uint32_t> entered;
        for (const auto& [key, id] : after) {
            const auto previous = before.find(key);
            if (previous == before.end()) {
                entered.insert(id);
            } else {
                require(id == previous->second, "An overlapping chunk lost its slot");
            }
        }
        require(scene.generation_batch() == entered, "Movement regenerated the wrong chunks");
    }

    void check_animation(StreamingScene& scene, terrain::Settings settings) {
        const auto before = scene.checked_slots();
        settings.slice += 1.0f;
        scene.set_settings(settings);
        require(scene.checked_slots() == before, "A slice change reallocated resident chunks");

        const auto generated = scene.generation_batch();
        require(generated.size() == before.size(), "Animation missed part of the display sphere");
        for (const auto& [key, id] : before) {
            require(generated.contains(id), "Animation regenerated a nonresident chunk");
        }
    }

    void check_projected_columns(
        const ChunkColumn& projected,
        const ChunkColumn& original,
        bool full_projection)
    {
        bool found_intermediate_height = false;
        for (int z = 0; z < chunk_side; ++z) {
            for (int x = 0; x < chunk_side; ++x) {
                const int old_y = original.surface_height(x, z);
                const int y = projected.surface_height(x, z);
                if (full_projection) {
                    require(y == -1, "The upper face must lie on the XZ plane");
                } else {
                    require(
                        std::min(old_y, -1) <= y && y <= std::max(old_y, -1),
                        "Projection moved the upper face away from the XZ plane"
                    );
                    found_intermediate_height |= y != -1 && y != old_y;
                }
                require(
                    projected.voxel(x, y, z).color == original.voxel(x, old_y, z).color,
                    "Projection changed the field color"
                );
            }
        }
        require(full_projection || found_intermediate_height, "No intermediate slope height");
    }

    void check_projection(StreamingScene& scene, const terrain::Settings& settings) {
        const auto slots = scene.checked_slots();
        const auto original = scene.read_column({0, 0});

        auto projected_settings = settings;
        projected_settings.projection = 0.5f;
        scene.set_settings(projected_settings);
        const auto midpoint = scene.read_column({0, 0});
        check_projected_columns(midpoint, original, false);
        scene.check_against_field({0, 0});
        require(scene.checked_slots() == slots, "Projection reallocated resident chunks");

        projected_settings.projection = 1.0f;
        scene.set_settings(projected_settings);
        check_projected_columns(scene.read_column({0, 0}), original, true);
        scene.check_against_field({0, 0});
        require(scene.checked_slots() == slots, "Projection reallocated resident chunks");

        projected_settings.projection = 0.5f;
        scene.set_settings(projected_settings);
        check_same_voxels(scene.read_column({0, 0}), midpoint);

        scene.set_settings(settings);
        check_same_voxels(scene.read_column({0, 0}), original);
    }

    void check_streaming() {
        const terrain::Settings hills{.scale = 22.0f};
        StreamingScene scene(hills, terrain_test::test_grid_desc());
        const glm::dvec3 home{8, 8, 8};
        scene.move_to(home);
        const auto initial_slots = scene.checked_slots();
        const auto baseline = scene.read_column({0, 0});
        scene.check_against_field({0, 0});
        scene.check_against_field({-1, 0});
        check_projection(scene, hills);

        // At the origin chunk centre, six other chunk centres lie exactly on the radius.
        // Moving a quarter metre within this chunk moves several of them outside the sphere.
        scene.move_to({8.25, 8, 8});
        check_incremental_move(initial_slots, scene);
        check_same_voxels(scene.read_column({0, 0}), baseline);

        const auto before_crossing = scene.checked_slots();
        scene.move_to({18.5, 8, 8});
        check_incremental_move(before_crossing, scene);
        scene.check_against_field({1, 0});
        scene.move_to({-16.25, 8, -0.25});
        scene.checked_slots();
        scene.check_against_field({-2, -1});

        scene.move_to({8, 264, 8});
        scene.check_uniform_terrain(false);
        check_animation(scene, hills);
        scene.move_to({8, -264, 8});
        scene.check_uniform_terrain(true);

        const glm::ivec2 far{262144, -131072};
        scene.set_settings(hills);
        scene.move_to({far.x * chunk_side + 8, 8, far.y * chunk_side + 8});
        const auto origin = scene.render_origin();
        require(origin.x != 0 && origin.z != 0, "Far travel did not exercise an origin rebase");
        scene.checked_slots();
        scene.check_against_field(far);

        auto flat = hills;
        flat.amplitude = 0;
        scene.set_settings(flat);
        scene.checked_slots();
        scene.check_against_field(far);

        scene.set_settings(hills);
        scene.move_to(home);
        scene.checked_slots();
        check_same_voxels(scene.read_column({0, 0}), baseline);
    }

    void check_surface_at_upper_boundary() {
        auto desc = terrain_test::test_grid_desc();
        desc.chunk_size.y = 1;
        desc.render_distance = 0.25f;
        terrain_test::VoxelGridFixture fixture(desc, terrain_test::host_memory);
        Camera camera({8, 0.5f, 8});
        auto& grid = fixture.grid();
        grid.update_terrain(fixture.window(), camera, terrain::Settings{.amplitude = 0});
        const auto slots = read_resident_slots(grid);
        check_sphere(slots, grid.params(), camera.position);
        require(slots.size() == 1, "The surface fixture should have no neighbouring chunks");

        // A flat field at y=0 fills this one-voxel-high chunk. Only its top is a real surface.
        auto& commands = grid.buffers().indirect_cmds;
        require(commands.read_scalar<std::uint32_t>() == 1, "The genuine top surface is missing");
        const auto draw = commands.read_scalar<DrawElementsIndirectCommand>(sizeof(std::uint32_t));
        require(draw.count == 6 * chunk_side * chunk_side, "Expected one quad per top voxel");
    }

    void check_world_space_radius() {
        auto desc = terrain_test::test_grid_desc();
        desc.voxel_size = {0.75f, 1.25f, 1.0f};
        StreamingScene scene({}, desc);
        scene.move_to({6, 10, 8});
        const auto wide = scene.checked_slots();
        scene.set_render_distance(12.0f);
        const auto narrow = scene.checked_slots();
        require(narrow.size() < wide.size(), "Reducing the draw radius did not shrink terrain");
        scene.set_render_distance(desc.render_distance);
        check_incremental_move(narrow, scene);

        scene.set_render_distance(0.25f);
        scene.move_to({6.5, 10, 8});
        require(scene.checked_slots().empty(), "No chunk centre lies in this small sphere");
        scene.set_render_distance(desc.render_distance);
        scene.checked_slots();
    }

    void check_terrain_view_preserves_residency() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc(), terrain_test::host_memory);
        auto& grid = fixture.grid();
        Camera camera({8, 18, 8});
        camera.front = glm::normalize(glm::vec3(0, -1, -0.25f));
        grid.update_terrain(fixture.window(), camera, terrain::Settings{.projection = 1.0f});
        const auto slots = read_resident_slots(grid);
        auto& draws = grid.buffers().indirect_cmds;
        require(draws.read_scalar<std::uint32_t>() > 0, "Downward view cannot see the terrain");

        camera.front = glm::normalize(glm::vec3(0, 1, -0.25f));
        grid.update_terrain_view(fixture.window(), camera);
        require(draws.read_scalar<std::uint32_t>() == 0, "Camera turn did not update culling");

        camera.position = {8192, 18, -8192};
        grid.update_terrain_view(fixture.window(), camera);
        require(read_resident_slots(grid) == slots, "View-only movement changed resident chunks");
        require(
            grid.terrain_world_position(camera) == glm::dvec3(8192, 18, -8192),
            "View-only movement rebased the terrain"
        );
    }

    void check_slope_obstacles() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc(), terrain_test::host_memory);
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({8, 8, 8});
        terrain::Settings settings{.projection = 1.0f, .max_drivable_slope = 0.31f};
        grid.update_terrain(fixture.window(), camera, settings);
        const auto original = grid.read_chunk({0, -1, 0});
        settings.show_slope_obstacles = true;
        grid.update_terrain(fixture.window(), camera, settings);
        const auto overlay = grid.read_chunk({0, -1, 0});
        const auto air = grid.read_chunk({0, 0, 0});
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );

        bool found_blocked = false;
        bool found_drivable = false;
        for (int z = 0; z < chunk_side; ++z) {
            for (int x = 0; x < chunk_side; ++x) {
                const auto expected = terrain::sample(settings, x, z);
                for (int y = 0; y < chunk_side; ++y) {
                    const auto baseline = original.voxel(x, y, z);
                    const auto highlighted = overlay.voxel(x, y, z);
                    require(baseline.is_solid(), "The projected surface lost a solid voxel");
                    require(baseline.type_flags == highlighted.type_flags, "Overlay changed flags");
                    const bool top = y == chunk_side - 1;
                    require(
                        baseline.exceeds_curvature_limit() == (top && expected.slope_obstacle),
                        "Generated support flag disagrees with terrain slope"
                    );
                    require(
                        (baseline.color != highlighted.color) == (top && expected.slope_obstacle),
                        "Overlay highlighted the wrong voxels"
                    );
                    require(
                        !air.voxel(x, y, z).exceeds_curvature_limit(),
                        "Slope obstacles must not add collision to the open air"
                    );
                }

                glm::ivec3 stood{x, 0, z};
                glm::ivec3 climbed{x, -2, z};
                const bool can_stand = occupancy.adjust_to_ground(stood, 2, 2, 2, false);
                const bool can_climb = occupancy.adjust_to_ground(climbed, 2, 2, 2, false);
                require(can_stand == !expected.slope_obstacle, "Invalid slope support from above");
                require(can_climb == !expected.slope_obstacle, "Wrong support after ascent");
                found_blocked = found_blocked || !can_stand;
                found_drivable = found_drivable || can_stand;
            }
        }
        require(found_blocked && found_drivable, "Expected both kinds of slope in the fixture");
    }

    void check_gpu_guide_rejects_blocked_ascent() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc(), terrain_test::host_memory);
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({1, 1, 1});
        VulkanSubmitContext submit(engine.device(), engine.graphics_queue());
        UnimpendedPathFinder guide(
            engine.physical_device(), engine.device(), submit, fixture.compute(), grid, 4, 8
        );
        const VoxelDataGPU solid(1, VOXEL_VISABILITY_FLAG_BIT, 0x000000FFu);
        struct Writes {
            glm::uvec4 header;
            std::array<VoxelWriteGPU, 7> data;
        };
        const Writes terrain_writes{
            {7, 0, 0, 0},
            {{
                {{0, -1, 0, 0}, solid, 0, 0},
                {{1, -1, 1, 0}, solid, 0, 0},
                {{2, -1, 0, 0}, solid, 0, 0},
                {{1, -1, 0, 0}, solid, 0, 0},
                {{1, 0, 0, 0}, solid, 0, 0},
                {{1, 1, 0, 0}, solid, 0, 0},
                {{2, -1, 1, 0}, solid, 0, 0}
            }}
        };
        grid.local_voxel_write_list().upload_scalar(terrain_writes);
        grid.update(fixture.window(), camera);
        const std::vector<glm::ivec4> detour{{0, 0, 0, 0}, {1, 0, 1, 0}, {2, 0, 0, 0}};
        require(
            guide.find_unimpended_path(submit, detour, 2, 2, false).size() == 2,
            "Guide did not shortcut valid ground"
        );

        struct Write {
            glm::uvec4 header;
            VoxelWriteGPU data;
        };
        const VoxelDataGPU blocked(
            1, VOXEL_VISABILITY_FLAG_BIT | VOXEL_CURVATURE_LIMIT_EXCEEDED_BIT, 0x000000FFu
        );
        const Write block_top{{1, 0, 0, 0}, {{1, 1, 0, 0}, blocked, OVERWRITE_BIT, 0}};
        grid.local_voxel_write_list().upload_scalar(block_top);
        grid.update(fixture.window(), camera);
        require(
            guide.find_unimpended_path(submit, detour, 2, 2, false).size() == 3,
            "Guide shortcut ascended to blocked support"
        );
    }

    using TestClock = std::chrono::steady_clock;
    using namespace std::chrono_literals;

    void check_next_expansion(NonholonomicAStar& planner) {
        auto& state = planner.state();
        const auto size = state.motion_trace.segments.size();
        const auto count = state.counter;
        require(!state.pq.empty(), "Expected an open state");
        const auto incoming = state.pq.top();
        require(!incoming.no_parent && !incoming.simulated_motion.empty(), "Missing input motion");
        require(!planner.find_nonholomic_path_step(), "Finished before expanding the child");
        require(state.counter == count + 1, "The expected child was not expanded");

        glm::vec3 previous = incoming.came_from.pos;
        std::size_t sample = 0;
        for (const auto& segment : std::span(state.motion_trace.segments).subspan(size)) {
            if (segment.kind != MotionTraceKind::explored) {
                continue;
            }
            require(sample < incoming.simulated_motion.size(), "Drew an unexpanded candidate");
            const auto next = incoming.simulated_motion[sample++].pos;
            require(segment.from == previous && segment.to == next, "Drew the wrong primitive");
            previous = next;
        }
        require(sample == incoming.simulated_motion.size(), "Lost an expanded motion sample");
    }

    void check_discarded_entry(NonholonomicAStar& planner, NonholonomicAStarCell entry) {
        auto& state = planner.state();
        const auto count = state.counter;
        const auto size = state.motion_trace.segments.size();
        entry.f = -1; // Exercise this queue entry on the next step.
        state.pq.push(std::move(entry));
        require(!planner.find_nonholomic_path_step(), "Discarded queue entry ended the search");
        require(state.counter == count, "Expanded a stale or duplicate queue entry");
        require(state.motion_trace.segments.size() == size, "Drew a stale or duplicate entry");
    }

    void check_expansion_trace() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc());
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({8, 8, 8});
        grid.update_terrain(fixture.window(), camera, {.amplitude = 0, .projection = 1});
        VulkanSubmitContext submit(engine.device(), engine.graphics_queue());
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );
        UnimpendedPathFinder guide(
            engine.physical_device(), engine.device(), submit, fixture.compute(), grid, 4, 128
        );
        const VehicleGeometry vehicle{.size = {1.8f, 1.8f, 4.0f}, .rear_axle_from_rear = 0.8f};
        Footprint footprint(occupancy, vehicle, 5, 0, 0);
        NonholonomicAStar::NonholonomicAStarDesc desc;
        desc.allow_flying_over_precipices = false;
        desc.max_motion_trace_segments = 2000;
        desc.iteration_limit = 3;
        desc.require_exact_goal = true;
        NonholonomicAStar planner(occupancy, desc, guide, footprint);
        // Reverse probes cross the edge of the loaded floor. Several forward probes are feasible.
        planner.initialize(submit, {.pos = {-14.5f, 0, 8.5f}}, {.pos = {15.5f, 0, 8.5f}});
        require(!planner.find_nonholomic_path_step(), "Root expansion unexpectedly finished");
        auto& state = planner.state();
        require(state.counter == 1 && state.pq.size() > 1, "Expected several open children");
        require(!state.motion_trace.segments.empty(), "Missing the rejected reverse probes");
        for (const auto& segment : state.motion_trace.segments) {
            require(segment.kind == MotionTraceKind::blocked, "Root drew viable outgoing probes");
        }

        const auto first_child = state.pq.top();
        check_next_expansion(planner);
        auto stale = state.pq.top();
        stale.g += 1;
        check_discarded_entry(planner, stale);
        check_discarded_entry(planner, first_child);
        check_next_expansion(planner);

        const auto size = state.motion_trace.segments.size();
        require(!state.pq.empty(), "Budget test needs remaining candidates");
        while (!planner.find_nonholomic_path_step()) {
            require(state.counter == 3, "Exceeded the expansion budget");
        }
        require(state.motion_trace.segments.size() == size, "Drew a candidate beyond the budget");
    }

    void wait_for_planner(TestClock::time_point deadline) {
        require(TestClock::now() < deadline, "Terrain planning timed out");
        std::this_thread::sleep_for(2ms);
    }

    PathPlanner::PathPlannerResult read_result(PathPlanner& planner, std::uint64_t id) {
        auto result = planner.request_result_snapshot();
        require(result.request_id == id, "Published the result of a different request");
        if (!result.error.empty()) {
            throw std::runtime_error(result.error);
        }
        return result;
    }

    PathPlanner::PathPlannerResult plan(
        PathPlanner& planner,
        const NonholonomicPos& start,
        const NonholonomicPos& goal)
    {
        const auto generation = planner.request_result_generation();
        const auto deadline = TestClock::now() + 15s;
        const auto id = planner.request_path_replan(start, goal);
        while (generation == planner.request_result_generation()) {
            wait_for_planner(deadline);
        }
        return read_result(planner, id);
    }

    struct ObservedSearch {
        std::vector<TracedMotionSegment> segments;
        std::optional<std::vector<glm::ivec3>> reference;
        std::uint64_t expansions = 0;
        bool finished = false;

        void poll(PathPlanner& planner, std::uint64_t id) {
            auto update = planner.take_search_progress(id);
            require(update.request_id == id, "Progress belongs to a different request");
            require(update.expanded_states >= expansions, "Expansion count went backwards");
            expansions = update.expanded_states;
            finished = update.finished;
            if (update.reference_path) {
                require(!reference, "Delivered the reference path more than once");
                reference = std::move(update.reference_path);
            }
            segments.insert(segments.end(), update.segments.begin(), update.segments.end());
        }
    };

    bool same_segment(const TracedMotionSegment& a, const TracedMotionSegment& b) {
        return a.kind == b.kind && a.from == b.from && a.to == b.to;
    }

    bool belongs_to_route(
        const TracedMotionSegment& segment,
        const std::vector<NonholonomicPos>& path)
    {
        for (std::size_t i = 1; i < path.size(); ++i) {
            if (segment.from == path[i - 1].pos && segment.to == path[i].pos) {
                return true;
            }
        }
        return false;
    }

    void check_final_trace(
        const ObservedSearch& live,
        const PathPlanner::PathPlannerResult& result)
    {
        require(live.reference == result.plain_astar_path.path, "Live reference path changed");
        const auto& kept = result.motion_trace.segments;
        require(live.segments.size() > kept.size(), "Selected motions remained in the final trace");
        std::size_t next = 0;
        for (const auto& segment : live.segments) {
            if (next < kept.size() && same_segment(segment, kept[next])) {
                ++next;
            } else {
                require(segment.kind == MotionTraceKind::explored, "Pruned a blocked branch");
                require(
                    belongs_to_route(segment, result.nonholonomic_astar_path),
                    "Pruned a motion outside the final route"
                );
            }
        }
        require(next == kept.size(), "Final trace contains motions missing from the live search");
    }

    void wait_for_first_branch(PathPlanner& planner, std::uint64_t id, ObservedSearch& live) {
        const auto deadline = TestClock::now() + 15s;
        while (live.segments.empty()) {
            live.poll(planner, id);
            require(!live.finished, "Search finished before publishing its first branch");
            if (live.segments.empty()) {
                wait_for_planner(deadline);
            }
        }
        require(live.reference && !live.reference->empty(), "Live search omitted the A* reference");
    }

    PathPlanner::PathPlannerResult check_live_search(
        PathPlanner& planner,
        const NonholonomicPos& start,
        const NonholonomicPos& goal)
    {
        const auto generation = planner.request_result_generation();
        planner.set_search_speed(1);
        const auto began = TestClock::now();
        const auto id = planner.request_path_replan(start, goal);
        ObservedSearch live;
        wait_for_first_branch(planner, id, live);
        std::this_thread::sleep_for(150ms);
        live.poll(planner, id);
        const auto elapsed = std::chrono::duration<double>(TestClock::now() - began).count();
        require(live.expansions <= elapsed + 2, "Slow search exceeded its configured pace");
        require(
            !live.finished && planner.request_result_generation() == generation,
            "The live trace was only visible after the search ended"
        );

        const auto paced_expansions = live.expansions;
        const auto accelerated = TestClock::now();
        planner.set_search_speed(0);
        const auto deadline = accelerated + 15s;
        while (!live.finished || planner.request_result_generation() == generation) {
            live.poll(planner, id);
            wait_for_planner(deadline);
        }
        const auto seconds = std::chrono::duration<double>(TestClock::now() - accelerated).count();
        require(
            live.expansions - paced_expansions > seconds + 1,
            "Switching the active search to unlimited speed did not accelerate it"
        );

        const auto extra = planner.take_search_progress(id);
        require(extra.segments.empty() && !extra.reference_path, "Replayed already consumed work");
        auto result = read_result(planner, id);
        check_final_trace(live, result);
        return result;
    }

    void check_terrain_path_planning() {
        terrain_test::VoxelGridFixture fixture(terrain_test::test_grid_desc());
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({8, 8, 8});
        grid.update_terrain(fixture.window(), camera, terrain::Settings{.projection = 1.0f});
        VulkanSubmitContext submit(engine.device(), engine.graphics_queue());
        PathIntersectionDetector detector(
            engine.physical_device(), engine.device(), submit, fixture.compute(), grid, 128
        );
        PathPlanner::Desc desc;
        desc.publish_search_progress = true;
        desc.footprint_horizontal_inflation = 0;
        desc.footprint_vertical_inflation = 0;
        desc.nonholonomic_astar.wheel_base = 2.5f;
        desc.nonholonomic_astar.allow_flying_over_precipices = false;
        desc.nonholonomic_astar.max_motion_trace_segments = 20000;
        desc.nonholonomic_astar.require_exact_goal = true;
        desc.nonholonomic_astar.use_reed_shepps_fallback = true;
        const VehicleGeometry vehicle{.size = {1.8f, 1.8f, 4.0f}, .rear_axle_from_rear = 0.8f};
        PathPlanner planner(engine, submit, fixture.compute(), grid, detector, vehicle, desc);
        planner.start(std::move(submit));

        const NonholonomicPos start{.pos = {2.5f, 1.0f, 3.5f}};
        const NonholonomicPos goal{.pos = {13.5f, 1.0f, 9.5f}, .theta = -0.65f};
        const auto result = check_live_search(planner, start, goal);
        require(!result.plain_astar_path.path.empty(), "Reference A* route was empty");
        require(result.nonholonomic_astar_path.size() > 2, "Route did not include motion samples");
        const auto& last = result.nonholonomic_astar_path.back();
        require(last.pos == glm::vec3(goal.pos.x, 0, goal.pos.z), "Goal was not reached on terrain");
        require(last.theta == goal.theta, "Route did not arrive with the requested heading");

        const NonholonomicPos behind{.pos = {-0.5f, 1.0f, 3.5f}};
        const auto reverse = plan(planner, start, behind);
        require(reverse.request_id != result.request_id, "New plan reused the old request ID");
        require(planner.take_search_progress(result.request_id).request_id == 0, "Stale progress");
        const auto& reverse_path = reverse.nonholonomic_astar_path;
        const auto min_gear = std::ranges::min_element(reverse_path, {}, &NonholonomicPos::dir);
        require(min_gear != reverse_path.end() && min_gear->dir < 0, "Reverse gear was lost");

        const auto stationary = plan(planner, start, start);
        require(stationary.nonholonomic_astar_path.size() == 1, "Stationary route needs one pose");

        planner.set_search_speed(1);
        const auto canceled = planner.request_path_replan(start, goal);
        ObservedSearch pending;
        wait_for_first_branch(planner, canceled, pending);
        const auto stop_time = TestClock::now();
        planner.stop();
        require(TestClock::now() - stop_time < 3s, "Stopping waited for the whole paced search");
        require(
            planner.request_result_generation() == stationary.generation,
            "Canceled search published a completed plan"
        );
    }
}

int main() {
    try {
        check_streaming();
        check_world_space_radius();
        check_surface_at_upper_boundary();
        check_terrain_view_preserves_residency();
        check_slope_obstacles();
        check_gpu_guide_rejects_blocked_ascent();
        check_expansion_trace();
        check_terrain_path_planning();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
