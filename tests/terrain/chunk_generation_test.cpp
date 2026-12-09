#include <array>
#include <cstdint>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <utility>

#include "camera/camera.h"
#include "path_utils.h"
#include "voxel_grid_fixture.h"
#include "voxel_grid_vulkan/generation/chunk_generation_stage.h"
#include "vulkan_self/pass/compute_pass/compute_pass_builder.h"
#include "vulkan_self/pass/instance/pass_writer.h"
#include "vulkan_self/shader_stages.h"
#include "vulkan_self/vulkan_shader_module.h"

namespace {
    using terrain_test::VoxelGridFixture;

    struct DigitParameters {
        uint32_t chunk_volume;
        uint32_t digit;
    };

    ComputePass create_digit_pass(VulkanDevice& device) {
        const auto shader_path =
            path_utils::executable_dir() / "shaders/tests/chunk_generation_order.comp.spv";
        VulkanShaderModule shader(device, shader_path);
        ComputePassBuilder builder;
        builder.set_descriptor_set_flags(VK_DESCRIPTOR_SET_LAYOUT_CREATE_PUSH_DESCRIPTOR_BIT_KHR);
        builder.add_storage_buffer(0, ShaderStages::compute);
        builder.add_storage_buffer(1, ShaderStages::compute);
        builder.add_storage_buffer(2, ShaderStages::compute);
        builder.add_push_constantsf(sizeof(DigitParameters), ShaderStages::compute);
        builder.set_compute_shader(shader);
        return ComputePass(device, builder);
    }

    // Appends one base-five digit to the red channel. Reversing two stages changes the result.
    class AppendDigitStage final : public ChunkGenerationStage {
    public:
        AppendDigitStage(VulkanDevice& device, uint32_t digit)
            :   m_pass(create_digit_pass(device)),
                m_writer(device, m_pass),
                m_digit(digit) {}

        void bind(VulkanCommandBuffer& commands, const ChunkGenerationBatch& batch) override {
            const auto& size = batch.chunk_size;
            batch.bind_buffers(m_writer);
            m_writer.push_constants(commands, DigitParameters{size.x * size.y * size.z, m_digit});
            m_writer.bind(commands);
        }

        void set_digit(uint32_t digit) {
            m_digit = digit;
        }

    private:
        ComputePass m_pass;
        PassWriter m_writer;
        uint32_t m_digit;
    };

    VoxelDataGPU read_voxel(VoxelGrid& grid, glm::ivec3 position) {
        const auto chunk = grid.read_chunk(grid.chunk_pos_from_voxel_pos(position));
        return chunk.voxel(grid.pos_in_chunk_from_global_voxel_pos(position));
    }

    void expect_voxel(
        VoxelGrid& grid,
        glm::ivec3 position,
        uint32_t expected_color,
        bool expected_solid,
        const char* message)
    {
        const auto voxel = read_voxel(grid, position);
        if (voxel.color != expected_color || voxel.is_solid() != expected_solid) {
            throw std::runtime_error(message);
        }
    }

    void queue_sensor_write(VoxelGrid& grid, glm::ivec3 position, uint32_t color) {
        struct WriteList {
            glm::uvec4 header;
            VoxelWriteGPU write;
        };
        const WriteList list{
            {1, 0, 0, 0},
            {glm::ivec4(position, 0), VoxelDataGPU(1, VOXEL_VISABILITY_FLAG_BIT, color), 0, 0}
        };
        grid.local_voxel_write_list().upload_scalar(list);
    }

    void request_regeneration_after_streaming(VulkanCommandBuffer&, VoxelGrid& grid) {
        grid.invalidate_chunk_generation();
    }

    void check_sensor_chunk_generation() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc(), terrain_test::host_memory);
        auto& grid = fixture.grid();
        auto& device = fixture.engine().device();
        Camera camera({1, 1, 1});

        grid.update(fixture.window(), camera);
        expect_voxel(grid, {0, 0, 0}, 0x000000FFu, false, "The default initializer changed");

        auto first_stage = std::make_unique<AppendDigitStage>(device, 1);
        auto& first = *first_stage;
        grid.add_chunk_generation_stage(std::move(first_stage));
        grid.add_chunk_generation_stage(std::make_unique<AppendDigitStage>(device, 2));
        grid.update(fixture.window(), camera);
        expect_voxel(grid, {0, 0, 0}, 0x070000FFu, false, "Stages did not run in order");

        constexpr glm::ivec3 hit{34, 3, -15};
        constexpr uint32_t hit_color = 0x23ACDAFFu;
        queue_sensor_write(grid, hit, hit_color);
        grid.update(fixture.window(), camera);
        expect_voxel(grid, hit, hit_color, true, "Chunk generation lost the first sensor write");
        expect_voxel(grid, {35, 3, -15}, 0x070000FFu, false, "Write skipped chunk generation");

        grid.update(fixture.window(), camera);
        expect_voxel(grid, hit, hit_color, true, "An unchanged chunk was regenerated");

        first.set_digit(3);
        grid.add_next_to_stream_chunks_sphere_callback(request_regeneration_after_streaming);
        grid.update(fixture.window(), camera);
        expect_voxel(grid, hit, hit_color, true, "Callback changed the current generation batch");

        grid.update(fixture.window(), camera);
        expect_voxel(grid, {0, 0, 0}, 0x110000FFu, false, "Stationary regeneration failed");
        expect_voxel(grid, hit, 0x110000FFu, false, "Invalidation missed a resident chunk");
    }

    uint32_t append_test_digits(uint32_t color) {
        const uint32_t red = ((color >> 24) * 5 + 1) * 5 + 2;
        return (red << 24) | (color & 0x00FFFFFFu);
    }

    void check_perlin_chunk_generation() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc());
        auto& grid = fixture.grid();
        auto& device = fixture.engine().device();
        Camera camera({1, 1, 1});
        constexpr glm::ivec3 position{3, -8, 5};
        terrain::Settings settings;

        grid.update_terrain(fixture.window(), camera, settings);
        const auto first_slice = read_voxel(grid, position);
        settings.slice += 1.0f;
        grid.update_terrain(fixture.window(), camera, settings);
        const auto second_slice = read_voxel(grid, position);
        if (!first_slice.is_solid() || !second_slice.is_solid() ||
            first_slice.color == second_slice.color) {
            throw std::runtime_error("The two reference slices must differ at the sample");
        }

        grid.add_chunk_generation_stage(std::make_unique<AppendDigitStage>(device, 1));
        grid.add_chunk_generation_stage(std::make_unique<AppendDigitStage>(device, 2));
        grid.update_terrain(fixture.window(), camera, settings);
        expect_voxel(
            grid,
            position,
            append_test_digits(second_slice.color),
            true,
            "Adding stages did not regenerate stationary terrain"
        );

        settings.slice = terrain::Settings{}.slice;
        grid.update_terrain(fixture.window(), camera, settings);
        expect_voxel(
            grid,
            position,
            append_test_digits(first_slice.color),
            true,
            "Changing slice did not replay the stages over the new Perlin field"
        );
        if (grid.buffers().indirect_cmds.read_scalar<uint32_t>() == 0) {
            throw std::runtime_error("Regenerated terrain produced no visible meshes");
        }
    }

    void check_flat_vertical_spans() {
        VoxelGridFixture fixture(terrain_test::test_grid_desc());
        auto& grid = fixture.grid();
        Camera camera({1, 1, 1});
        constexpr std::array spans{
            terrain::Pillar{.x = 0, .z = 0, .height = 1, .base = 3},
            terrain::Pillar{.x = 0, .z = 1, .height = 1, .base = 1},
            terrain::Pillar{.x = 0, .z = 0, .height = 1, .is_support = true},
            terrain::Pillar{.x = 0, .z = 1, .height = 2, .is_support = true}
        };
        grid.update_flat_terrain(fixture.window(), camera, spans);

        constexpr uint32_t road_color = 0x12161BFFu;
        constexpr uint32_t obstacle_color = 0xFFFFFFFFu;
        expect_voxel(grid, {0, 0, 0}, road_color, true, "Raised support was not generated");
        expect_voxel(grid, {0, 1, 0}, 0, false, "The raised road filled the empty clearance");
        expect_voxel(grid, {0, 2, 0}, 0, false, "The roof extended into the clearance");
        expect_voxel(grid, {0, 3, 0}, obstacle_color, true, "The roof was not generated");
        expect_voxel(grid, {0, 0, 1}, road_color, true, "Overlap removed the lower support");
        expect_voxel(grid, {0, 1, 1}, obstacle_color, true, "Support masked an obstacle");
        if (read_voxel(grid, {0, 0, 0}).exceeds_curvature_limit() ||
            !read_voxel(grid, {0, 3, 0}).exceeds_curvature_limit()) {
            throw std::runtime_error("The raised road or roof received the wrong surface flags");
        }

        grid.update_flat_terrain(fixture.window(), camera, {});
        expect_voxel(grid, {0, -1, 0}, road_color, true, "Reset removed the base road");
        expect_voxel(grid, {0, 0, 0}, 0, false, "Reset retained the raised support");
        expect_voxel(grid, {0, 3, 0}, 0, false, "Reset retained the roof");
    }
}

int main() {
    try {
        check_sensor_chunk_generation();
        check_perlin_chunk_generation();
        check_flat_vertical_spans();
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
