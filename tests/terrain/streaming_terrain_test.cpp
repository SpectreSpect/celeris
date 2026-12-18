#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <map>
#include <numbers>
#include <optional>
#include <set>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "autopilot/path_planner.h"
#include "autopilot/planner_test_scene.h"
#include "benchmarks/planner/path_metrics.h"
#include "benchmarks/planner/preset_runner.h"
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

    VoxelDataGPU flat_world_voxel(
        VoxelGrid& grid,
        const Camera& camera,
        const terrain::Pillar& column,
        int y)
    {
        const auto origin = grid.terrain_world_position(camera) - glm::dvec3(camera.position);
        const auto size = grid.params().voxel_size;
        const glm::ivec3 position{
            static_cast<int>(column.x - std::llround(origin.x / size.x)),
            y,
            static_cast<int>(column.z - std::llround(origin.z / size.z))
        };
        const auto chunk = grid.read_chunk(grid.chunk_pos_from_voxel_pos(position));
        return chunk.voxel(grid.pos_in_chunk_from_global_voxel_pos(position));
    }

    void check_flat_pillar(VoxelGrid& grid, const Camera& camera, const terrain::Pillar& pillar) {
        const auto floor = flat_world_voxel(grid, camera, pillar, -1);
        require(floor.is_solid() && !floor.exceeds_curvature_limit(), "Walkable floor is absent");
        require(floor.color == 0x12161BFFu, "Flat floor is not the expected asphalt");

        for (int y = 0; y < pillar.height; ++y) {
            const auto part = flat_world_voxel(grid, camera, pillar, y);
            require(part.is_solid() && part.exceeds_curvature_limit(), "Pillar is not a blocker");
            require(part.color == 0xFFFFFFFFu, "Pillar is not white");
        }
        const auto air = flat_world_voxel(grid, camera, pillar, pillar.height);
        require(!air.is_solid() && !air.exceeds_curvature_limit(), "Pillar extends past its height");
    }

    void check_flat_terrain() {
        auto desc = terrain_test::test_grid_desc();
        desc.voxel_size = glm::vec3(0.5f);
        desc.render_distance = 14.0f;
        VoxelGridFixture fixture(desc, terrain_test::host_memory);
        auto& grid = fixture.grid();
        const glm::dvec3 near_view(0.25, 1.5, 8.25);
        Camera camera{glm::vec3(near_view)};
        const terrain::Pillar removed{-1, 15, 3};
        const terrain::Pillar small{0, 16, 1};
        const terrain::Pillar tall{small.x, small.z, 4};
        const terrain::Pillar far{2'097'153, -1'048'575, 2};
        const std::array initial{removed, small, far};
        grid.update_flat_terrain(fixture.window(), camera, initial);
        check_flat_pillar(grid, camera, removed);
        check_flat_pillar(grid, camera, small);
        check_flat_pillar(grid, camera, {1, 16, 0});

        const auto resident_slots = read_resident_slots(grid);
        const std::array changed{tall, far};
        grid.update_flat_terrain(fixture.window(), camera, changed);
        require(read_resident_slots(grid) == resident_slots, "Pillar edit replaced resident slots");
        check_flat_pillar(grid, camera, {removed.x, removed.z, 0});
        check_flat_pillar(grid, camera, tall);

        const glm::dvec3 far_view((far.x + 0.5) * 0.5, near_view.y, (far.z + 0.5) * 0.5);
        grid.update_flat_terrain(fixture.window(), camera, changed, far_view);
        require(grid.terrain_world_position(camera) == far_view, "Lost absolute flat world position");
        require(glm::length(camera.position) < 20.0f, "Flat world did not rebase");
        check_flat_pillar(grid, camera, far);

        grid.update_flat_terrain(fixture.window(), camera, changed, near_view);
        check_flat_pillar(grid, camera, tall);
        check_flat_pillar(grid, camera, {removed.x, removed.z, 0});

        grid.update_terrain(fixture.window(), camera, {.amplitude = 0, .projection = 1});
        const auto previous_pillar = flat_world_voxel(grid, camera, tall, 0);
        require(!previous_pillar.is_solid(), "Pillar persisted after switching to Perlin");
        grid.update_flat_terrain(fixture.window(), camera, changed);
        check_flat_pillar(grid, camera, tall);
    }

    void check_terrain_inflation() {
        auto desc = terrain_test::test_grid_desc();
        desc.terrain_footprint_inflation = true;
        desc.inflation_size = 2;
        desc.car_height_voxels = 6;
        VoxelGridFixture fixture(desc);
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});

        constexpr std::array pillars{terrain::Pillar{-1, -1, 3}};
        grid.update_flat_terrain(fixture.window(), camera, pillars);

        const auto floor = grid.read_chunk({0, -1, 0});
        const auto air = grid.read_chunk({0, 0, 0});
        require(floor.voxel(2, chunk_side - 1, 1).is_solid(), "Expected solid floor under open air");
        require(!air.voxel(2, 0, 1).is_inflated(), "Floor or out-of-range wall inflated open air");

        const auto& diagonal = air.voxel(1, 0, 1);
        require(!diagonal.is_solid(), "Wall inflation created solid geometry across chunk seams");
        require(diagonal.is_inflated(), "Wall inflation missed a diagonal across both chunk seams");
        require(!diagonal.exceeds_curvature_limit(), "Inflation changed the curvature of open air");
        require(!air.voxel(1, 3, 1).is_inflated(), "Wall inflation propagated above its source");

        grid.update_flat_terrain(fixture.window(), camera, {});
        const auto cleared = grid.read_chunk({0, 0, 0});
        require(!cleared.voxel(1, 0, 1).is_inflated(), "Removing the wall left its inflation behind");
        require(
            !cleared.voxel(1, 0, 1).exceeds_curvature_limit(),
            "Removing the wall left its impassable flag behind"
        );
    }

    void check_map_reset() {
        auto desc = terrain_test::test_grid_desc();
        desc.terrain_footprint_inflation = true;
        desc.inflation_size = 2;
        desc.car_height_voxels = 6;
        VoxelGridFixture fixture(desc, terrain_test::host_memory);
        auto& grid = fixture.grid();
        auto& buffers = grid.buffers();
        Camera camera({0, 4, 0});
        camera.front = glm::normalize(glm::vec3(0, -1, -0.25f));
        constexpr std::array pillars{terrain::Pillar{-1, -1, 3}};

        struct SensorWrite {
            glm::uvec4 header;
            VoxelWriteGPU voxel;
        };
        const SensorWrite hit{
            {1, 0, 0, 0},
            {{5, 1, 5, 0}, VoxelDataGPU(1, VOXEL_VISABILITY_FLAG_BIT, 0xFFFFFFFFu), 0, 0}
        };
        for (int repeat = 0; repeat < 2; ++repeat) {
            grid.update_flat_terrain(fixture.window(), camera, pillars);
            check_flat_pillar(grid, camera, pillars.front());
            require(grid.read_chunk({0, 0, 0}).voxel(1, 0, 1).is_inflated(), "Missing halo");
            require(buffers.indirect_cmds.read_scalar<uint32_t>() > 0, "No mesh after reload");
            grid.local_voxel_write_list().upload_scalar(hit);

            grid.clear_map();
            require(read_resident_slots(grid).empty(), "Old chunks survived map reset");
            require(
                buffers.free_list.read_scalar<uint32_t>() == desc.count_active_chunks,
                "Map reset did not return every slot"
            );
            require(buffers.indirect_cmds.read_scalar<uint32_t>() == 0, "Stale draw commands");
            require(buffers.load_list.read_scalar<uint32_t>() == 0, "Stale load requests");
            require(buffers.dirty_list.read_scalar<uint32_t>() == 0, "Stale mesh requests");
            require(buffers.to_inflate_list.read_scalar<uint32_t>() == 0, "Stale inflation queue");
            require(!grid.read_chunk({0, 0, 0}).voxel(1, 0, 1).is_inflated(), "Stale inflation");
            const auto corner = grid.read_chunk({-1, 0, -1});
            require(!corner.voxel(chunk_side - 1, 0, chunk_side - 1).is_solid(), "Stale pillar");
        }

        grid.update(fixture.window(), camera);
        require(!grid.read_chunk({0, 0, 0}).voxel(5, 1, 5).is_solid(), "Stale sensor write");
        grid.local_voxel_write_list().upload_scalar(hit);
        grid.update(fixture.window(), camera);
        require(grid.read_chunk({0, 0, 0}).voxel(5, 1, 5).is_solid(), "New sensor write lost");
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

    void require_matching_chunk(const VoxelGridChunk& batched, const VoxelGridChunk& single) {
        require(batched.chunk_size() == single.chunk_size(), "Batched chunk dimensions differ");
        require(batched.voxel_count() == single.voxel_count(), "Batched voxel count differs");
        for (std::size_t voxel = 0; voxel < single.voxel_count(); ++voxel) {
            const auto& expected = single.voxels()[voxel];
            const auto& actual = batched.voxels()[voxel];
            require(
                actual.type_flags == expected.type_flags && actual.color == expected.color,
                "Batched chunk content differs from a single read"
            );
        }
    }

    void check_chunk_readbacks() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc());
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});
        constexpr std::array pillars{terrain::Pillar{-1, 0, 3}, terrain::Pillar{6, 3, 2}};
        grid.update_flat_terrain(fixture.window(), camera, pillars);
        const std::array positions{
            glm::ivec3{-1, 0, 0},
            glm::ivec3{12, 0, 0},
            glm::ivec3{0, 0, 0}
        };

        double wait_ms = -1.0;
        const auto raw = grid.read_chunks(positions, &wait_ms);
        require(wait_ms >= 0.0, "The raw batch did not record its wait");
        const auto guide = grid.read_and_inflate_chunks(positions, 1, 1);
        const auto body = grid.read_and_inflate_chunks(positions, 3);
        require(
            raw.size() == positions.size() && guide.size() == positions.size() &&
                body.size() == positions.size(),
            "A batch did not return one chunk per input"
        );
        for (std::size_t i = 0; i < positions.size(); ++i) {
            require_matching_chunk(raw[i], grid.read_chunk(positions[i]));
            require_matching_chunk(guide[i], grid.read_and_inflate_chunk(positions[i], 1, 1));
            require_matching_chunk(body[i], grid.read_and_inflate_chunk(positions[i], 3));
        }

        const auto last_x = static_cast<uint32_t>(terrain_test::test_chunk_side - 1);
        require(raw[0].voxel(last_x, 0, 0).is_solid(), "Negative chunk lost its pillar");
        require(!raw[1].voxel(0, 0, 0).is_solid(), "Missing chunk is not empty");
        require(raw[2].voxel(6, 1, 3).is_solid(), "Origin chunk lost its other pillar");
        require(
            guide[2].voxel(0, 0, 0).is_solid() && !body[2].voxel(0, 0, 0).is_solid(),
            "The guide and body masks disagree at the horizontal boundary"
        );

        require(
            grid.read_chunks({}, &wait_ms).empty() && wait_ms == 0.0,
            "An empty batch reported work"
        );
    }

    void check_preloaded_occupancy() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc(), terrain_test::host_memory);
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});
        constexpr std::array pillars{terrain::Pillar{0, 0, 2}};
        grid.update_flat_terrain(fixture.window(), camera, pillars);
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );

        constexpr glm::ivec3 pillar{0, 0, 0};
        constexpr glm::ivec3 unloaded_chunk{12, 0, 0};
        const auto empty_voxel = unloaded_chunk * glm::ivec3(grid.params().chunk_size);
        constexpr std::array chunk_positions{glm::ivec3{0}, unloaded_chunk};
        require(occupancy.is_solid(pillar), "The live cache should see the pillar");
        require(occupancy.chunk_readbacks().raw.submissions == 1, "Expected a live readback");

        occupancy.preload_chunks(chunk_positions);
        for (int search = 0; search < 2; ++search) {
            occupancy.begin_search();
            require(occupancy.is_solid(pillar), "A search lost its preloaded pillar");
            require(!occupancy.is_solid(empty_voxel), "A preloaded empty chunk became solid");
            const auto reads = occupancy.chunk_readbacks();
            require(
                reads.raw.submissions == 0 && reads.guide.submissions == 0 &&
                    reads.body.submissions == 0 && occupancy.solid_check_count() == 0,
                "A search used readbacks or per-voxel timing with the prepared map"
            );
        }

        bool rejected_missing_chunk = false;
        try {
            occupancy.is_solid({-1, 0, 0});
        } catch (const std::runtime_error&) {
            rejected_missing_chunk = true;
        }
        require(
            rejected_missing_chunk && occupancy.chunk_readbacks().raw.submissions == 0,
            "An unprepared chunk was read back"
        );

        struct MapEdit {
            glm::uvec4 header;
            VoxelWriteGPU voxel;
        };
        const MapEdit edit{
            {1, 0, 0, 0},
            {
                {1, 0, 0, 0},
                VoxelDataGPU(1, VOXEL_VISABILITY_FLAG_BIT, 0xFFFFFFFFu),
                OVERWRITE_BIT,
                0
            }
        };
        grid.local_voxel_write_list().upload_scalar(edit);
        grid.update(fixture.window(), camera);

        bool rejected_stale_snapshot = false;
        try {
            occupancy.begin_search();
        } catch (const std::runtime_error&) {
            rejected_stale_snapshot = true;
        }
        require(rejected_stale_snapshot, "A new search accepted stale preloaded data");

        grid.update_flat_terrain(fixture.window(), camera, {});
        occupancy.preload_chunks(chunk_positions);
        occupancy.begin_search();
        require(!occupancy.is_solid(pillar), "The new snapshot retained the previous scene");
        require(occupancy.chunk_readbacks().raw.submissions == 0, "The new snapshot was not reused");

        occupancy.clear_cache();
        require(!occupancy.is_solid(pillar), "The live cache restored an old snapshot");
        require(occupancy.chunk_readbacks().raw.submissions == 1, "Live readbacks did not resume");
    }

    void check_guide_clearance() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc());
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});
        constexpr std::array pillars{terrain::Pillar{0, 0, 4}};
        grid.update_flat_terrain(fixture.window(), camera, pillars);
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );
        const glm::ivec3 diagonal_across_chunks{-1, 0, -1};
        require(
            occupancy.is_guide_voxel_blocked(diagonal_across_chunks, 1),
            "The GPU guide mask lost the pillar across diagonal chunk boundaries"
        );
        require(
            !occupancy.is_solid(diagonal_across_chunks) &&
                !occupancy.is_body_column_blocked(diagonal_across_chunks, 3) &&
                !occupancy.is_guide_voxel_blocked(diagonal_across_chunks, 0) &&
                !occupancy.is_guide_voxel_blocked({-1, 4, -1}, 1),
            "The guide mask changed the ordinary map or body checks, or inflated past the wall"
        );
        AStar astar(occupancy, {
            .allow_diagonal_moves = true,
            .allow_flying_over_precepices = false
        });
        const auto plain = astar.find_path({-5, 0, 0}, {5, 0, 0});
        const auto wider = astar.find_path({-5, 0, 0}, {5, 0, 0}, 1);
        require(!plain.path.empty() && !wider.path.empty(), "Expected paths around the pillar");
        for (const auto& cell : wider.path) {
            require(
                std::abs(cell.x) > 1 || std::abs(cell.z) > 1,
                "The grid route passed inside the pillar's guide clearance"
            );
        }

        VulkanSubmitContext submit(engine.device(), engine.graphics_queue());
        UnimpendedPathFinder guide(
            engine.physical_device(), engine.device(), submit, fixture.compute(), grid, 8, 8
        );
        const std::vector<glm::ivec4> detour{
            {-4, 0, 1, 0}, {-2, 0, 2, 0}, {2, 0, 2, 0}, {4, 0, 1, 0}
        };
        require(
            guide.find_unimpended_path(submit, detour, 1, 1).size() == 2,
            "The original direct shortcut should pass a cell away from the pillar"
        );
        const auto padded = guide.find_unimpended_path(submit, detour, 1, 1, false, true, 0, 1);
        require(padded.size() == detour.size(), "A GPU shortcut cut back toward the pillar");

        require(
            astar.find_path({-1, 0, 1}, {5, 0, 1}, 1).path.empty() &&
                !astar.find_path({-1, 0, 1}, {5, 0, 1}).path.empty(),
            "A marker near a pillar should remain reachable without the preferred clearance"
        );
    }

    void check_reference_around_sealed_goal() {
        auto desc = terrain_test::test_grid_desc();
        desc.voxel_size = glm::vec3(planner_test_scene::voxel_size);
        desc.count_active_chunks = 512;
        desc.allocation_retry_list_size = desc.count_active_chunks;
        VoxelGridFixture fixture(desc);
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});
        const auto scene = planner_test_scene::make(planner_test_scene::Preset::sealed_goal);
        grid.update_flat_terrain(fixture.window(), camera, scene.pillars);
        VulkanSubmitContext submit(engine.device(), engine.graphics_queue());
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );
        UnimpendedPathFinder guide(
            engine.physical_device(), engine.device(), submit, fixture.compute(), grid, 64, 128
        );
        const VehicleGeometry vehicle{.size = {2.0f, 2.75f, 6.6f}, .rear_axle_from_rear = 1.32f};
        Footprint footprint(occupancy, vehicle, 5, 0, 0);
        NonholonomicAStar::NonholonomicAStarDesc planner_desc;
        planner_desc.allow_flying_over_precipices = false;
        planner_desc.reference_clearance_m = vehicle.size.x * 0.5f;
        NonholonomicAStar planner(occupancy, planner_desc, guide, footprint);
        planner.initialize(
            submit,
            {.pos = {1.75f, 0, 9.75f}, .theta = 2.84f},
            {.pos = {-0.25f, 0, -7.75f}, .theta = -2.94f}
        );

        const auto& state = planner.state();
        require(!state.plain_astar_path.path.empty(), "Expected an exterior grid route");
        require(state.unimpended_astar_positions.size() >= 3, "The guide must go around the wall");
        for (const auto& cell : state.plain_astar_path.path) {
            for (const auto& pillar : scene.pillars) {
                require(
                    std::abs(cell.x - pillar.x) > 2 || std::abs(cell.z - pillar.z) > 2,
                    "The exterior route passed inside the two-voxel guide clearance"
                );
            }
        }

        planner.initialize(
            submit,
            {.pos = {1.75f, 0, 5.25f}, .theta = 2.84f},
            {.pos = {-0.25f, 0, -7.75f}, .theta = -2.94f}
        );
        require(
            !planner.state().unimpended_astar_positions.empty(),
            "The reference should fall back when a marker is beside the wall"
        );
    }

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

    void check_vehicle_bounds() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc(), terrain_test::host_memory);
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});
        constexpr std::array pillars{terrain::Pillar{0, 1, 1}};
        grid.update_flat_terrain(fixture.window(), camera, pillars);
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );
        const VehicleGeometry vehicle{.size = {2.0f, 2.75f, 4.0f}, .rear_axle_from_rear = 1.0f};
        Footprint centerline(occupancy, vehicle, 5, 0, 0);
        Footprint body(occupancy, vehicle, 5, 0, 0, Footprint::CollisionMode::vehicle_bounds);

        const NonholonomicPos beside_pillar{.pos = {-1.25f, 0, 0.25f}};
        require(centerline.is_passible(beside_pillar), "The axle line should clear the pillar");
        require(!body.is_passible(beside_pillar), "The side of the body intersects the pillar");

        const NonholonomicPos diagonal{
            .pos = {-1.4f, 0, -1.6f},
            .theta = std::numbers::pi_v<float> / 4.0f
        };
        require(centerline.is_passible(diagonal), "The diagonal centerline should clear the pillar");
        require(!body.is_passible(diagonal), "A corner of the rotated body clips the pillar");

        const NonholonomicPos clear{.pos = {-1.25f, 0, -0.25f}};
        require(body.is_passible(clear), "A parallel pose with side clearance should pass");

        const NonholonomicPos departure{.pos = {-6.5f, 0, 0.25f}};
        const std::vector<NonholonomicPos> motion{
            {.pos = {3.5f, 0, 0.25f}},
            {.pos = {4.5f, 0, 0.25f}}
        };
        require(body.is_passible(departure), "The departure pose should clear the pillar");
        require(body.is_passible(motion.front()), "The first sample should clear the pillar");
        const auto swept = body.evaluate_path(motion, 1, 1, 2, false, true, &departure);
        require(!swept.is_passible, "The swept body crosses the pillar before the first sample");
        require(swept.checked_prefix().empty(), "The blocked segment precedes the first sample");

        grid.update_flat_terrain(fixture.window(), camera, {});
        occupancy.clear_cache();
        require(body.is_passible(beside_pillar), "A new scene should not reuse the body mask");

        struct VoxelWriteList {
            glm::uvec4 header;
            VoxelWriteGPU element;
        };
        constexpr unsigned visible = VOXEL_VISABILITY_FLAG_BIT;
        const VoxelWriteList overhead{
            {1, 0, 0, 0},
            {{0, terrain_test::test_chunk_side, 0, 0}, VoxelDataGPU(1, visible, 0xFFFFFFFFu), 0, 0}
        };
        const glm::ivec3 below{0, terrain_test::test_chunk_side - 1, 0};
        require(!occupancy.is_body_column_blocked(below, 2), "The upper chunk should start empty");
        grid.local_voxel_write_list().upload_scalar(overhead);
        grid.update(fixture.window(), camera);
        require(!occupancy.is_body_column_blocked(below, 1), "The lower cell should stay empty");
        require(occupancy.is_body_column_blocked(below, 2), "Body inflation must cross the Y seam");
    }

    void check_vehicle_bounds_on_step() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc(), terrain_test::host_memory);
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});
        grid.update_flat_terrain(fixture.window(), camera, {});
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );

        constexpr unsigned visible = VOXEL_VISABILITY_FLAG_BIT;
        const VoxelDataGPU solid(1, visible, 0xFFFFFFFFu);
        struct PlatformWrites {
            glm::uvec4 header;
            std::array<VoxelWriteGPU, 30> cells;
        };
        PlatformWrites platform{{30, 0, 0, 0}, {}};
        std::size_t index = 0;
        for (int x = 0; x < 6; ++x) {
            for (int z = -2; z <= 2; ++z) {
                platform.cells[index++] = {{x, 0, z, 0}, solid, OVERWRITE_BIT, 0};
            }
        }
        grid.local_voxel_write_list().upload_scalar(platform);
        grid.update(fixture.window(), camera);

        const VehicleGeometry vehicle{.size = {2.0f, 2.75f, 4.0f}, .rear_axle_from_rear = 1.0f};
        Footprint centerline(occupancy, vehicle, 5, 0, 0);
        Footprint body(
            occupancy, vehicle, 5, 0, 0, Footprint::CollisionMode::terrain_vehicle_bounds
        );
        const NonholonomicPos departure{.pos = {-2.25f, 0, 0.25f}};
        const std::vector<NonholonomicPos> motion{
            {.pos = {-1.25f, 0, 0.25f}},
            {.pos = {-0.25f, 0, 0.25f}},
            {.pos = {0.25f, 0, 0.25f}},
            {.pos = {1.25f, 0, 0.25f}}
        };
        const auto grounded = centerline.evaluate_path(motion, 1, 1, 2, false);
        require(grounded.is_passible, "The low platform should be traversable ground");
        const auto climbed = body.evaluate_path(motion, 1, 1, 2, false, false, &departure);
        require(
            climbed.is_passible && climbed.path.back().pos.y == 1.0f,
            "The swept body should traverse a standable step"
        );

        struct ObstacleWrite {
            glm::uvec4 header;
            VoxelWriteGPU cell;
        };
        const ObstacleWrite overhead{{1, 0, 0, 0}, {{0, 3, 1, 0}, solid, OVERWRITE_BIT, 0}};
        grid.local_voxel_write_list().upload_scalar(overhead);
        grid.update(fixture.window(), camera);
        occupancy.clear_cache();
        require(
            centerline.evaluate_path(motion, 1, 1, 2, false).is_passible,
            "The overhead obstacle should leave the centerline clear"
        );
        require(
            !body.is_passible(motion.front(), 1, 1, 2, false),
            "The raised body must check for obstacles above the original roof"
        );
        require(
            !body.evaluate_path(motion, 1, 1, 2, false, false, &departure).is_passible,
            "Traversable ground should not hide an overhead body collision"
        );
    }

    void check_rejected_motion_prefix() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc());
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        Camera camera({0, 4, 0});
        constexpr std::array pillars{terrain::Pillar{0, 0, 4}};
        grid.update_flat_terrain(fixture.window(), camera, pillars);
        OccupancyGrid3D occupancy(
            engine.physical_device(), engine.device(), grid, fixture.compute()
        );
        const VehicleGeometry vehicle{.size = {1.8f, 1.8f, 4.0f}, .rear_axle_from_rear = 0.8f};
        Footprint footprint(occupancy, vehicle, 5, 0, 0);

        const std::vector<NonholonomicPos> across_block{
            {.pos = {-6.5f, 0, 0.5f}},
            {.pos = {-5.5f, 0, 0.5f}},
            {.pos = {-4.5f, 0, 0.5f}},
            {.pos = {-1.5f, 0, 0.5f}},
            {.pos = {0.5f, 0, 0.5f}},
            {.pos = {3.5f, 0, 0.5f}},
            {.pos = {6.5f, 0, 0.5f}}
        };
        const auto untraced = footprint.evaluate_path(across_block, 1, 1, 2, false);
        const auto traced = footprint.evaluate_path(across_block, 1, 1, 2, false, true);
        require(!traced.is_passible && !untraced.is_passible, "A path crossed a solid block");
        require(untraced.checked_prefix().empty(), "Collected an unrequested rejection trace");
        require(
            traced.checked_prefix().size() == 3 &&
                traced.checked_prefix().back().pos == across_block[2].pos,
            "The trace reached the block after the footprint had already failed"
        );

        const std::vector<NonholonomicPos> body_contact(
            across_block.begin(), across_block.begin() + 4
        );
        const auto body = footprint.evaluate_path(body_contact, 1, 1, 2, false, true);
        require(!body.is_passible, "Vehicle nose crossed a block while the axle was clear");
        require(body.checked_prefix().size() == 3, "The trace included the rejected footprint");

        const std::vector<NonholonomicPos> skipped_block{
            across_block[0], across_block[2], across_block[5], across_block[6]
        };
        const auto segment = footprint.evaluate_path(skipped_block, 1, 1, 2, false, true);
        require(!segment.is_passible, "The segment checker missed a block between poses");
        require(segment.checked_prefix().size() == 2, "The trace included a blocked segment");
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
        std::optional<std::vector<NonholonomicPos>> reference_waypoints;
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
            if (update.reference_waypoints) {
                require(!reference_waypoints, "Delivered the reference waypoints more than once");
                reference_waypoints = std::move(update.reference_waypoints);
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
        require(
            live.reference_waypoints && !live.reference_waypoints->empty(),
            "Live search omitted the prepared waypoints"
        );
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
        require(
            extra.segments.empty() && !extra.reference_path && !extra.reference_waypoints,
            "Replayed already consumed work"
        );
        auto result = read_result(planner, id);
        require(result.expanded_states == live.expansions, "Final expansion count disagrees");
        require(result.termination == SearchTermination::found, "Missing successful termination");
        const auto& waypoints = *live.reference_waypoints;
        require(waypoints.size() == result.unimpended_path.size(), "Live waypoint count differs");
        for (std::size_t i = 0; i < waypoints.size(); ++i) {
            const auto& final_waypoint = result.unimpended_path[i];
            require(
                waypoints[i].pos == final_waypoint.pos && waypoints[i].theta == final_waypoint.theta,
                "Live and final prepared waypoints differ"
            );
        }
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

    NonholonomicPos scenario_pose(const planner_test_scene::Pose& pose) {
        return {
            .pos = {static_cast<float>(pose.position.x), 0.0f, static_cast<float>(pose.position.y)},
            .theta = pose.heading
        };
    }

    struct RouteMotion {
        int switches = 0;
        int last_direction = 0;
        bool used_reverse = false;

        void add_run(int direction, float distance) {
            if (distance < 0.25f) {
                return;
            }
            if (last_direction != 0 && last_direction != direction) {
                ++switches;
            }
            last_direction = direction;
            used_reverse |= direction < 0;
        }
    };

    RouteMotion measure_motion(std::span<const NonholonomicPos> route) {
        RouteMotion motion;
        int run_direction = 0;
        float run_distance = 0.0f;
        for (std::size_t i = 1; i < route.size(); ++i) {
            const auto displacement = route[i].pos - route[i - 1].pos;
            const auto distance = std::hypot(displacement.x, displacement.z);
            if (distance <= 1e-4f) {
                continue;
            }
            const int direction = route[i].dir < 0 ? -1 : 1;
            if (run_direction != direction) {
                motion.add_run(run_direction, run_distance);
                run_direction = direction;
                run_distance = 0.0f;
            }
            run_distance += distance;
        }
        motion.add_run(run_direction, run_distance);
        return motion;
    }

    void require_preset(bool condition, const char* message, const char* name) {
        if (!condition) {
            throw std::runtime_error(std::string(name) + ": " + message);
        }
    }

    void check_sampled_body_clearance(
        std::span<const NonholonomicPos> route,
        std::span<const terrain::Pillar> obstacles,
        const VehicleGeometry& vehicle,
        const char* name)
    {
        constexpr double voxel_size = planner_test_scene::voxel_size;
        constexpr double voxel_half = voxel_size / 2.0;
        const double half_length = vehicle.size.z / 2.0;
        const double half_width = vehicle.size.x / 2.0;
        for (const auto& pose : route) {
            const glm::dvec2 along(std::cos(pose.theta), std::sin(pose.theta));
            const glm::dvec2 across(-along.y, along.x);
            const glm::dvec2 axle(pose.pos.x, pose.pos.z);
            const auto center = axle + (half_length - vehicle.rear_axle_from_rear) * along;
            const auto world_half = glm::abs(along) * half_length + glm::abs(across) * half_width;
            const double projected_voxel_half = voxel_half * (std::abs(along.x) + std::abs(along.y));
            for (const auto& pillar : obstacles) {
                const glm::dvec2 voxel_center(pillar.x + 0.5, pillar.z + 0.5);
                const auto offset = voxel_center * voxel_size - center;

                // Separating axes of the two rectangles in the XZ plane.
                const bool overlap =
                    glm::all(glm::lessThan(glm::abs(offset), world_half + voxel_half)) &&
                    std::abs(glm::dot(offset, along)) < half_length + projected_voxel_half &&
                    std::abs(glm::dot(offset, across)) < half_width + projected_voxel_half;
                if (overlap) {
                    throw std::runtime_error(
                        std::string(name) + ": Sampled body overlaps pillar (" +
                        std::to_string(pillar.x) + ", " + std::to_string(pillar.z) +
                        ") at rear axle (" + std::to_string(axle.x) + ", " +
                        std::to_string(axle.y) + "), yaw " + std::to_string(pose.theta)
                    );
                }
            }
        }
    }

    void check_preset_route(
        const planner_test_scene::Choice& choice,
        const planner_test_scene::Scene& scene,
        const PathPlanner::PathPlannerResult& result,
        const VehicleGeometry& vehicle)
    {
        if (!result.error.empty()) {
            throw std::runtime_error(std::string(choice.name) + ": " + result.error);
        }
        using planner_test_scene::Preset;
        const auto& route = result.nonholonomic_astar_path;
        if (choice.preset == Preset::sealed_goal) {
            require_preset(route.empty(), "Route reached goal through a closed wall", choice.name);
            require_preset(
                result.termination == SearchTermination::frontier_exhausted ||
                    result.termination == SearchTermination::expansion_limit,
                "Missing search exhaustion status",
                choice.name
            );
            return;
        }

        const auto goal = scenario_pose(scene.goal);
        require_preset(!route.empty(), "No route found", choice.name);
        require_preset(
            result.termination == SearchTermination::found,
            "Missing successful termination",
            choice.name
        );
        require_preset(route.back().pos == goal.pos, "Wrong goal position", choice.name);
        require_preset(route.back().theta == goal.theta, "Wrong arrival heading", choice.name);

        constexpr float voxel_size = planner_test_scene::voxel_size;
        std::set<std::pair<std::int64_t, std::int64_t>> obstacles;
        for (const auto& pillar : scene.pillars) {
            obstacles.emplace(pillar.x, pillar.z);
        }
        for (const auto& point : route) {
            const auto x = static_cast<std::int64_t>(std::floor(point.pos.x / voxel_size));
            const auto z = static_cast<std::int64_t>(std::floor(point.pos.z / voxel_size));
            require_preset(!obstacles.contains({x, z}), "Route crossed a pillar", choice.name);
        }

        const auto motion = measure_motion(route);
        switch (choice.preset) {
            case Preset::garage_forward:
                require_preset(motion.last_direction == 1, "Expected nose-first entry", choice.name);
                check_sampled_body_clearance(route, scene.pillars, vehicle, choice.name);
                break;
            case Preset::garage_reverse:
                require_preset(motion.last_direction == -1, "Expected reverse entry", choice.name);
                check_sampled_body_clearance(route, scene.pillars, vehicle, choice.name);
                break;
            case Preset::parallel_parking:
                require_preset(motion.last_direction == -1, "Expected reverse parking", choice.name);
                check_sampled_body_clearance(route, scene.pillars, vehicle, choice.name);
                break;
            case Preset::reverse_bay:
                require_preset(motion.used_reverse, "Expected a reversing section", choice.name);
                break;
            case Preset::three_point_turn:
                require_preset(motion.switches >= 2, "Expected at least two shifts", choice.name);
                check_sampled_body_clearance(route, scene.pillars, vehicle, choice.name);
                break;
            case Preset::narrow_passage:
                check_sampled_body_clearance(route, scene.pillars, vehicle, choice.name);
                break;
            default:
                break;
        }
    }

    void check_right_angle_clearance(
        const planner_test_scene::Choice& choice,
        const planner_test_scene::Scene& scene,
        const VehicleGeometry& vehicle)
    {
        constexpr double radius = 6.5;
        constexpr int arc_intervals = 64;
        constexpr auto planner = NonholonomicAStar::NonholonomicAStarDesc{};
        const double wheelbase = vehicle.front_axle_from_rear - vehicle.rear_axle_from_rear;
        require_preset(
            radius >= wheelbase / std::tan(planner.max_steer),
            "The control turn exceeds the steering limit",
            choice.name
        );

        using planner_benchmark::PathPoint;
        using planner_benchmark::Pose;
        const Pose start{scene.start.position, scene.start.heading};
        const Pose goal{scene.goal.position, scene.goal.heading};
        const glm::dvec2 center(goal.position.x - radius, start.position.y + radius);
        require_preset(
            start.position.x < center.x && goal.position.y > center.y,
            "The control turn's tangent points fall outside the approach or departure",
            choice.name
        );
        std::vector<PathPoint> path{{start, 1}};
        for (int i = 0; i <= arc_intervals; ++i) {
            const double yaw = i * (std::numbers::pi_v<double> / 2.0) / arc_intervals;
            const auto point = center + radius * glm::dvec2(std::sin(yaw), -std::cos(yaw));
            path.push_back({{point, yaw}, 1});
        }
        path.push_back({goal, 1});
        const auto metrics = planner_benchmark::measure_path(
            path, start, goal, vehicle, scene.pillars, planner_test_scene::voxel_size
        );
        require_preset(
            metrics.min_clearance_m && *metrics.min_clearance_m > 0.1 && metrics.collision_free,
            "The control turn does not leave enough body clearance",
            choice.name
        );
    }

    void check_reference_comparison(
        planner_benchmark::PresetRunner& runner,
        const planner_test_scene::Choice& choice,
        const planner_test_scene::Scene& scene,
        const PathPlanner::PathPlannerResult& unimpended)
    {
        const auto raw = runner.plan(scene.start, scene.goal, ReferencePathMode::raw_a_star);
        require_preset(raw.error.empty(), "Raw reference mode returned a planner error", choice.name);
        require_preset(
            raw.plain_astar_path.path == unimpended.plain_astar_path.path,
            "Changing reference mode changed the initial A* route",
            choice.name
        );
        require_preset(
            !raw.plain_astar_path.path.empty() &&
                raw.unimpended_path.size() == raw.plain_astar_path.path.size() &&
                raw.unimpended_path_time_ms == 0.0f,
            "Raw reference mode did not retain the original points",
            choice.name
        );
        require_preset(
            !unimpended.unimpended_path.empty() &&
                unimpended.unimpended_path.size() < raw.unimpended_path.size(),
            "Unimpended reference mode did not reduce the waypoint count",
            choice.name
        );
    }

    void check_flat_planner_presets() {
        using GoalAcceptance = planner_benchmark::PresetRunner::GoalAcceptance;
        planner_benchmark::PresetRunner runner(
            GoalAcceptance::exact, Footprint::CollisionMode::centerline, false
        );
        std::string failures;
        for (const auto& group : planner_test_scene::groups()) {
            for (const auto& choice : group.scenes) {
                if (choice.preset == planner_test_scene::Preset::guide_corner ||
                    planner_test_scene::is_vertical_clearance(choice.preset)) {
                    continue;
                }
                const auto scene = planner_test_scene::make(choice.preset);
                runner.load(scene);
                const auto result = runner.plan(scene.start, scene.goal);
                try {
                    check_preset_route(choice, scene, result, runner.vehicle());
                    if (planner_test_scene::is_right_angle_turn(choice.preset)) {
                        check_right_angle_clearance(choice, scene, runner.vehicle());
                    }
                    if (choice.preset == planner_test_scene::Preset::right_angle_standard) {
                        check_reference_comparison(runner, choice, scene, result);
                    }
                } catch (const std::runtime_error& error) {
                    failures += std::string(error.what()) + '\n';
                }
            }
        }
        if (!failures.empty()) {
            throw std::runtime_error(failures);
        }
    }

    void check_near_goal_connection_policy() {
        using planner_test_scene::Preset;
        planner_benchmark::PresetRunner runner;
        const auto scene = planner_test_scene::make(Preset::open_area);
        runner.load(scene);

        const auto normal = runner.plan(scene.start, scene.goal);
        require_preset(
            normal.termination == SearchTermination::found && normal.expanded_states == 0,
            "The normal policy should connect directly across the empty scene",
            "Open area"
        );

        const auto near_goal = runner.plan(
            scene.start,
            scene.goal,
            ReferencePathMode::unimpended,
            GoalConnectionMode::near_goal_only
        );
        require_preset(
            near_goal.termination == SearchTermination::found && near_goal.expanded_states > 0,
            "The near-goal policy should search before accepting a route",
            "Open area"
        );

        const auto restored = runner.plan(scene.start, scene.goal);
        require_preset(
            restored.termination == SearchTermination::found && restored.expanded_states == 0,
            "The near-goal policy should only apply to its own request",
            "Open area"
        );
    }

    void check_forward_preference() {
        using planner_test_scene::Preset;
        planner_benchmark::PresetRunner runner(
            planner_benchmark::PresetRunner::GoalAcceptance::tolerance,
            Footprint::CollisionMode::inflated_map
        );
        constexpr std::array presets{
            Preset::right_angle_standard,
            Preset::garage_reverse,
            Preset::parallel_parking,
            Preset::three_point_turn
        };
        for (const auto preset : presets) {
            const auto scene = planner_test_scene::make(preset);
            const auto& choice = planner_test_scene::choice(preset);
            const bool corner = preset == Preset::right_angle_standard;
            runner.load(scene);
            const auto result = runner.plan(
                scene.start,
                scene.goal,
                ReferencePathMode::unimpended,
                corner ? GoalConnectionMode::near_goal_only : GoalConnectionMode::normal,
                MotionDirectionPolicy::prefer_forward
            );
            require_preset(result.termination == SearchTermination::found, "No route", choice.name);

            std::vector<planner_benchmark::PathPoint> path;
            for (const auto& point : result.nonholonomic_astar_path) {
                path.push_back({{{point.pos.x, point.pos.z}, point.theta}, int(point.dir)});
            }
            const auto metrics = planner_benchmark::measure_path(
                path,
                {scene.start.position, scene.start.heading},
                {scene.goal.position, scene.goal.heading},
                runner.vehicle(),
                scene.pillars,
                planner_test_scene::voxel_size
            );
            constexpr NonholonomicAStar::NonholonomicAStarParams search;
            require_preset(
                metrics.collision_free && metrics.starts_at_requested_pose &&
                    metrics.goal_position_error_m <= search.max_goal_position_error &&
                    metrics.goal_heading_error_rad <= search.max_goal_heading_error_radians,
                "Route failed independent validation",
                choice.name
            );
            if (corner) {
                require_preset(
                    metrics.reverse_length_m == 0.0,
                    "Forward turn used reverse",
                    choice.name
                );
            } else if (preset == Preset::three_point_turn) {
                const auto unrestricted = runner.plan(scene.start, scene.goal);
                require_preset(
                    unrestricted.termination == SearchTermination::found &&
                        unrestricted.expanded_states == 0 &&
                        measure_motion(unrestricted.nonholonomic_astar_path).switches > 0,
                    "Expected a mixed-gear shot from the start in unrestricted search",
                    choice.name
                );
                require_preset(
                    result.expanded_states > 0 && metrics.gear_changes > 0,
                    "Expected forward search before accepting the mixed-gear maneuver",
                    choice.name
                );
            } else {
                require_preset(
                    result.expanded_states == 0 &&
                        metrics.reverse_length_m > 0.0 &&
                        metrics.gear_changes == 0,
                    "Expected a reverse-only shot from the start",
                    choice.name
                );
            }

            if (preset == Preset::garage_reverse) {
                const auto near_goal_only = runner.plan(
                    scene.start,
                    scene.goal,
                    ReferencePathMode::unimpended,
                    GoalConnectionMode::near_goal_only,
                    MotionDirectionPolicy::prefer_forward
                );
                require_preset(
                    near_goal_only.expanded_states > 0,
                    "Disabling early shots should defer the direct reverse connection",
                    choice.name
                );
            }
        }
    }

    void check_guide_comparison_corner() {
        using planner_test_scene::Preset;
        using GoalAcceptance = planner_benchmark::PresetRunner::GoalAcceptance;
        planner_benchmark::PresetRunner runner(
            GoalAcceptance::tolerance, Footprint::CollisionMode::centerline, false
        );
        const auto scene = planner_test_scene::make(Preset::guide_corner);
        const auto& choice = planner_test_scene::choice(Preset::guide_corner);
        runner.load(scene);

        const auto unimpended = runner.plan(
            scene.start,
            scene.goal,
            ReferencePathMode::unimpended,
            GoalConnectionMode::near_goal_only
        );
        const auto raw = runner.plan(
            scene.start,
            scene.goal,
            ReferencePathMode::raw_a_star,
            GoalConnectionMode::near_goal_only
        );
        for (const auto* result : {&unimpended, &raw}) {
            require_preset(
                result->termination == SearchTermination::found &&
                    !result->nonholonomic_astar_path.empty(),
                "Both reference modes must reach the goal",
                choice.name
            );
            check_sampled_body_clearance(
                result->nonholonomic_astar_path,
                scene.pillars,
                runner.vehicle(),
                choice.name
            );
        }
        require_preset(
            unimpended.expanded_states > 0 && raw.expanded_states > unimpended.expanded_states,
            "The raw guide should expand more states than the unimpended guide",
            choice.name
        );
    }
}

int main(int argc, char** argv) {
    try {
        if (argc == 2 && std::string_view(argv[1]) == "--chunk-readbacks") {
            check_chunk_readbacks();
            check_preloaded_occupancy();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--terrain-inflation") {
            check_terrain_inflation();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--map-reset") {
            check_map_reset();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--vehicle-bounds") {
            check_vehicle_bounds();
            check_vehicle_bounds_on_step();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--guide-clearance") {
            check_guide_clearance();
            check_reference_around_sealed_goal();
            return 0;
        }
        if (argc == 2 && std::string_view(argv[1]) == "--prefer-forward") {
            check_forward_preference();
            return 0;
        }
        check_streaming();
        check_world_space_radius();
        check_flat_terrain();
        check_terrain_inflation();
        check_map_reset();
        check_chunk_readbacks();
        check_preloaded_occupancy();
        check_surface_at_upper_boundary();
        check_terrain_view_preserves_residency();
        check_slope_obstacles();
        check_gpu_guide_rejects_blocked_ascent();
        check_guide_clearance();
        check_reference_around_sealed_goal();
        check_vehicle_bounds();
        check_vehicle_bounds_on_step();
        check_rejected_motion_prefix();
        check_expansion_trace();
        check_terrain_path_planning();
        check_flat_planner_presets();
        check_near_goal_connection_policy();
        check_forward_preference();
        check_guide_comparison_corner();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
