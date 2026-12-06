#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <map>
#include <set>
#include <stdexcept>

#include "camera/camera.h"
#include "math_utils.h"
#include "voxel_grid_fixture.h"

namespace {
    constexpr int chunk_side = terrain_test::test_chunk_side;
    using ResidentSlots = std::map<std::uint64_t, std::uint32_t>;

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
}

int main() {
    try {
        check_streaming();
        check_world_space_radius();
        check_surface_at_upper_boundary();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
