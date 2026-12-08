#pragma once

#include <array>
#include <cstddef>
#include <glm/glm.hpp>

#include "../../vulkan_self/vulkan_buffer.h"
#include "../../vulkan_self/vulkan_submit_context.h"

class Camera;
class VoxelGrid;
class VulkanEngine;

class TestAStarScenes {
public:
    struct SceneBlock {
        glm::ivec3 position;
        glm::uvec3 size;
        glm::ivec3 color;

        constexpr VkDeviceSize voxel_count() const {
            return static_cast<VkDeviceSize>(size.x) * size.y * size.z;
        }
    };

    TestAStarScenes(VoxelGrid& voxel_grid, VulkanEngine& engine, Camera& camera);

    // Scene 1 is the blue block. Scene 2 is the orange wall.
    void switch_scene(std::size_t scene_id);

private:
    static const std::array<SceneBlock, 2> scenes;
    static const VkDeviceSize write_list_size;

    VoxelGrid& m_voxel_grid;
    VulkanEngine& m_engine;
    Camera& m_camera;
    VulkanSubmitContext m_submit_context;
    VulkanBuffer m_voxel_write_list;
    std::size_t m_current_scene_id = 0;
};
