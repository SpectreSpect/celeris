#include <array>
#include <chrono>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <vector>

#include "math_utils.h"
#include "renderer/point_cloud/point_instance.h"
#include "tests/terrain/voxel_grid_fixture.h"
#include "vulkan_self/push_constants_structures.h"

namespace {
    using Clock = std::chrono::steady_clock;
    constexpr std::uint32_t max_writes = 100000;
    constexpr int frames_per_block = 15;
    constexpr int warmup_frames = 4;

    struct MapSize {
        std::uint32_t radius_chunks;
        std::uint32_t capacity;
        std::uint32_t expected_active;
    };

    constexpr MapSize small_map{3, 256, 123};
    constexpr MapSize large_map{6, 2048, 925};

    struct RunConfig {
        MapSize map;
        int samples_per_side;
    };

    constexpr std::array configs{
        RunConfig{small_map, 64},
        RunConfig{large_map, 128},
        RunConfig{small_map, 128},
        RunConfig{large_map, 64}
    };

    VoxelGrid::VoxelGridDesc grid_description(MapSize map) {
        auto desc = terrain_test::test_grid_desc();
        desc.voxel_size = glm::vec3(0.5f);
        desc.count_active_chunks = map.capacity;
        desc.max_quads = 262144;
        desc.mean_count_quads_in_chunk = 256;
        desc.allocation_retry_list_size = map.capacity;
        desc.render_distance = map.radius_chunks * 8.0f;
        desc.generation_distance = map.radius_chunks;
        desc.max_write_count = max_writes;
        desc.inflation_size = 2;
        desc.car_height_voxels = 6;
        desc.negative_x_inflation_size = 2;
        desc.positive_x_inflation_size = 2;
        desc.negative_y_inflation_size = 5;
        desc.negative_z_inflation_size = 2;
        desc.positive_z_inflation_size = 2;
        return desc;
    }

    struct Scan {
        std::vector<PointInstance> points;
        std::vector<glm::vec4> normals;

        void add(glm::vec3 point, glm::vec3 normal) {
            points.push_back({glm::vec4(point, 1.0f), glm::vec4(1.0f)});
            normals.emplace_back(normal, 0.0f);
        }
    };

    Scan make_scan(int samples_per_side, int frame) {
        const int stride = 128 / samples_per_side;
        const float phase = frame * 0.125f;
        Scan scan;
        scan.points.reserve(4 * samples_per_side * samples_per_side);
        scan.normals.reserve(scan.points.capacity());

        for (int i = 0; i < 128; i += stride) {
            const float u = (i + 0.5f) / 128.0f;
            for (int j = 0; j < 128; j += stride) {
                const float v = (j + 0.5f) / 128.0f;
                scan.add({-11.0f + 20.0f * u + phase, -0.25f, -10.0f + 20.0f * v},
                         {0.0f, 1.0f, 0.0f});
                scan.add({10.25f, 0.25f + 2.5f * v, -10.0f + 20.0f * u - phase},
                         {-1.0f, 0.0f, 0.0f});
                scan.add({-10.0f + 20.0f * u + phase, 0.25f + 2.5f * v, -10.25f},
                         {0.0f, 0.0f, 1.0f});
                scan.add({-10.25f, 0.25f + 2.5f * v, -10.0f + 20.0f * u + phase},
                         {1.0f, 0.0f, 0.0f});
            }
        }
        return scan;
    }

    struct BufferMemory {
        VkDeviceSize total = 0;
        VkDeviceSize device_local = 0;

        void account(VkDevice device, const VulkanBuffer& buffer) {
            VkMemoryRequirements requirements{};
            vkGetBufferMemoryRequirements(device, buffer.handle(), &requirements);
            total += requirements.size;
            if (buffer.has_memory_property(VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)) {
                device_local += requirements.size;
            }
        }
    };

    BufferMemory grid_memory(VkDevice device, const VoxelGrid::VoxelGridBuffers& grid) {
        BufferMemory memory;
        const std::array buffers{
            &grid.chunk_hash_table, &grid.free_list, &grid.chunk_meta, &grid.enqueued,
            &grid.indirect_cmds, &grid.failed_dirty_list, &grid.mesh_buffers_status,
            &grid.dirty_list, &grid.load_list, &grid.to_inflate_list, &grid.local_voxel_write_list,
            &grid.voxel_write_list, &grid.unique_voxel_write_list, &grid.voxel_write_unique_table,
            &grid.voxels, &grid.bucket_heads, &grid.bucket_next, &grid.evicted_chunks_list,
            &grid.global_vertex_buffer, &grid.global_index_buffer, &grid.active_splitters,
            &grid.allocation_retry_list, &grid.allocation_retry_list_additional,
            &grid.chunk_mesh_alloc, &grid.mesh_pool_clear_uniform, &grid.mesh_pool_seed_uniform,
            &grid.dispatch_args, &grid.dispatch_args_additional, &grid.dirty_quad_count,
            &grid.emit_counters, &grid.chunk_mesh_alloc_local, &grid.build_indirect_cmds_uniform,
            &grid.terrain_pillars, &grid.terrain_noise_origins, &grid.read_chunk_output,
            &grid.check_footprint_result, &grid.read_and_inflate_chunk_output, &grid.debug_counter
        };
        for (const auto* buffer : buffers) {
            memory.account(device, *buffer);
        }
        const std::array allocators{
            &grid.vb_mesh_allocator_buffers,
            &grid.ib_mesh_allocator_buffers
        };
        for (const auto* allocator : allocators) {
            for (const auto* buffer : {
                     &allocator->heads, &allocator->nodes, &allocator->state,
                     &allocator->free_nodes_list, &allocator->returned_nodes_list}) {
                memory.account(device, *buffer);
            }
        }
        return memory;
    }

    class ChunkCounters {
    public:
        explicit ChunkCounters(terrain_test::VoxelGridFixture& fixture)
            :   m_copy_dirty(
                    fixture.compute().copy_dirty_list_cp,
                    fixture.compute().descriptor_pool()
                ),
                m_copy_generated(
                    fixture.compute().copy_dirty_list_cp,
                    fixture.compute().descriptor_pool()
                ),
                m_dirty(make_output(fixture)),
                m_generated(make_output(fixture))
        {}

        void record(VulkanCommandBuffer& commands, VoxelGrid& grid) {
            const auto& buffers = grid.buffers();
            read_list_counter(
                commands,
                m_copy_dirty,
                buffers.dirty_list,
                buffers.chunk_meta,
                m_dirty
            );
            read_list_counter(
                commands,
                m_copy_generated,
                buffers.load_list,
                buffers.chunk_meta,
                m_generated
            );
        }

        std::uint32_t dirty() {
            return m_dirty.read_scalar<std::uint32_t>();
        }

        std::uint32_t generated() {
            return m_generated.read_scalar<std::uint32_t>();
        }

    private:
        static VulkanBuffer make_output(terrain_test::VoxelGridFixture& fixture) {
            const auto slots = fixture.grid().params().count_active_chunks;
            return VulkanBuffer::create_host_visible_storage_buffer(
                fixture.engine(),
                (slots + 1) * sizeof(glm::ivec4)
            );
        }

        static void read_list_counter(
            VulkanCommandBuffer& commands,
            PassInstance& copy,
            const VulkanBuffer& list,
            const VulkanBuffer& chunk_meta,
            VulkanBuffer& output)
        {
            copy.set_storage_buffer(0, list);
            copy.set_storage_buffer(1, output);
            copy.set_storage_buffer(2, chunk_meta);
            copy.push_constants(commands, CopyDirtyListPushConstants{
                .u_pack_bits = math_utils::BITS,
                .u_pack_offset = math_utils::OFFSET
            });
            copy.bind(commands);
            // The first invocation copies the exact list size. The positions are unused.
            commands.dispatch(1, 1, 1);
            output.memory_barrier(
                commands,
                VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                VK_ACCESS_SHADER_WRITE_BIT,
                VK_PIPELINE_STAGE_HOST_BIT,
                VK_ACCESS_HOST_READ_BIT
            );
        }

        PassInstance m_copy_dirty;
        PassInstance m_copy_generated;
        VulkanBuffer m_dirty;
        VulkanBuffer m_generated;
    };

    double milliseconds(Clock::time_point start, Clock::time_point end) {
        return std::chrono::duration<double, std::milli>(end - start).count();
    }

    void run_config(std::ostream& out, RunConfig config, int block) {
        terrain_test::VoxelGridFixture fixture(grid_description(config.map));
        auto& engine = fixture.engine();
        auto& grid = fixture.grid();
        auto points = VulkanBuffer::create_host_visible_storage_buffer(
            engine,
            max_writes * sizeof(PointInstance)
        );
        auto normals = VulkanBuffer::create_host_visible_storage_buffer(
            engine,
            max_writes * sizeof(glm::vec4)
        );
        auto writes = VulkanBuffer::create_host_visible_storage_buffer(
            engine,
            4 * sizeof(std::uint32_t) + max_writes * sizeof(VoxelWriteGPU)
        );
        ChunkCounters counters(fixture);
        grid.add_next_to_stream_chunks_sphere_callback(
            [&counters, &writes](VulkanCommandBuffer& commands, VoxelGrid& voxels) {
                counters.record(commands, voxels);
                writes.memory_barrier(
                    commands,
                    VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                    VK_ACCESS_SHADER_WRITE_BIT,
                    VK_PIPELINE_STAGE_HOST_BIT,
                    VK_ACCESS_HOST_READ_BIT,
                    0,
                    sizeof(std::uint32_t)
                );
            }
        );

        Camera camera({0.0f, 2.0f, 0.0f});
        std::uint32_t active_chunks = 0;
        // A concurrent hash insertion may defer a chunk to the next update.
        for (int attempt = 0; attempt < 32 && active_chunks < config.map.expected_active; ++attempt) {
            grid.update(fixture.window(), camera);
            active_chunks += counters.generated();
        }
        // This fixed-centre fixture keeps all generated chunks resident throughout the run.
        if (active_chunks != config.map.expected_active) {
            throw std::runtime_error(
                "Initial generation count was " + std::to_string(active_chunks) +
                " instead of " + std::to_string(config.map.expected_active)
            );
        }

        const auto memory = grid_memory(engine.device().handle(), grid.buffers());
        VkPhysicalDeviceProperties device{};
        vkGetPhysicalDeviceProperties(engine.physical_device().handle(), &device);
        std::cerr << "Block " << block << ", radius " << config.map.radius_chunks
                  << ", points " << 4 * config.samples_per_side * config.samples_per_side
                  << ", device " << device.deviceName << '\n';

        for (int frame = 0; frame < warmup_frames + frames_per_block; ++frame) {
            const auto scan = make_scan(config.samples_per_side, frame);
            const auto count = static_cast<std::uint32_t>(scan.points.size());
            points.upload(scan.points);
            normals.upload(scan.normals);

            const auto start = Clock::now();
            grid.voxelize_point_cloud(engine, points, normals, count, writes, max_writes);
            const auto submitted = Clock::now();
            grid.update(fixture.window(), camera);
            const auto finished = Clock::now();

            const auto dirty = counters.dirty();
            if (counters.generated() != 0 || dirty == 0 || dirty > active_chunks) {
                throw std::runtime_error("Scan left the resident sphere or had no valid writes");
            }
            if (writes.read_scalar<std::uint32_t>() != count) {
                throw std::runtime_error("The voxelization shader did not accept the entire scan");
            }
            if (frame >= warmup_frames) {
                out << block << ',' << frame - warmup_frames << ',' << config.map.radius_chunks
                    << ',' << config.map.capacity << ',' << active_chunks << ',' << count
                    << ',' << dirty << ',' << memory.total << ',' << memory.device_local
                    << ',' << milliseconds(start, submitted)
                    << ',' << milliseconds(submitted, finished)
                    << ',' << milliseconds(start, finished) << '\n';
            }
        }
    }
}

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: mapping_benchmark OUTPUT.csv\n";
        return 2;
    }
    try {
        std::ofstream out(argv[1]);
        out.exceptions(std::ios::badbit | std::ios::failbit);
        out << "block,sample,radius_chunks,chunk_capacity,active_chunks,input_points,"
               "dirty_mesh_chunks,map_buffer_bytes,map_device_local_buffer_bytes,"
               "voxelize_ms,apply_ms,total_ms\n";
        out << std::fixed << std::setprecision(6);

        for (const auto config : configs) {
            run_config(out, config, 0);
        }
        for (auto config = configs.rbegin(); config != configs.rend(); ++config) {
            run_config(out, *config, 1);
        }
        out.flush();
    } catch (const std::exception& error) {
        std::cerr << "Mapping benchmark failed: " << error.what() << '\n';
        return 1;
    }
}
