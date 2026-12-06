#pragma once

#include "managers/compute_pass_manager.h"
#include "managers/material_manager.h"
#include "managers/shader_manager.h"
#include "renderer/lighting_system/lighting_system.h"
#include "renderer/material_data_types.h"
#include "renderer/resources/frame_resources.h"
#include "voxel_grid_vulkan/voxel_grid.h"
#include "vulkan_self/vulkan_engine.h"

namespace terrain_test {
    inline constexpr int test_chunk_side = 16;
    inline constexpr auto host_memory = VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
        VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;

    inline VoxelGrid::VoxelGridDesc test_grid_desc() {
        return {
            .chunk_size = glm::ivec3(test_chunk_side),
            .voxel_size = glm::vec3(1),
            .count_active_chunks = 64,
            .max_quads = 65536,
            .chunk_hash_table_size_factor = 2,
            .count_evict_buckets = 4,
            .min_free_chunks = 0,
            .tomb_fraction_to_rebuild = 0.25f,
            .eviction_bucket_shell_thickness = 16,
            .mean_count_quads_in_chunk = 128,
            .allocation_retry_list_size = 64,
            .buddy_allocator_nodes_factor = 2,
            .render_distance = 32,
            .generation_distance = 0,
            .max_write_count = 64,
            .inflation_size = 0
        };
    }

    class VoxelGridFixture {
    public:
        explicit VoxelGridFixture(
            const VoxelGrid::VoxelGridDesc& desc,
            VkMemoryPropertyFlags storage_memory = VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT)
            :   m_window(create_hidden_window(m_glfw)),
                m_engine(m_glfw, m_window, QueueRequest{
                    .compute_count = 1,
                    .graphics_requires_compute = true
                }),
                m_shaders(m_engine.device()),
                m_compute(m_engine.device(), m_shaders),
                m_lighting(m_engine, m_compute),
                m_frames(m_engine, m_lighting, m_engine.num_frames_in_flight()),
                m_materials(m_engine, m_shaders, m_frames),
                m_material(
                    m_engine,
                    m_materials.descriptor_pool(),
                    m_materials.voxel_mesh_mp,
                    sizeof(UnlitMaterialData),
                    1
                ),
                m_grid(
                    m_engine.physical_device(),
                    m_engine.device(),
                    m_engine.graphics_queue(),
                    m_compute,
                    m_material,
                    desc,
                    storage_memory
                )
        {}

        Window& window() {
            return m_window;
        }

        VulkanEngine& engine() {
            return m_engine;
        }

        ShaderManager& shaders() {
            return m_shaders;
        }

        ComputePassManager& compute() {
            return m_compute;
        }

        VoxelGrid& grid() {
            return m_grid;
        }

    private:
        static Window create_hidden_window(GlfwContext& glfw) {
            glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
            return Window(glfw, 96, 96, "Celeris voxel grid test");
        }

        GlfwContext m_glfw;
        Window m_window;
        VulkanEngine m_engine;
        ShaderManager m_shaders;
        ComputePassManager m_compute;
        LightingSystem m_lighting;
        FrameResources m_frames;
        MaterialManager m_materials;
        SlotPassInstance m_material;
        VoxelGrid m_grid;
    };
}
