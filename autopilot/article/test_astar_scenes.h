#pragma once

#include <array>
#include <cstddef>
#include <glm/glm.hpp>

#include "../../a_star/a_star_structures.h"
#include "../../vulkan_self/vulkan_buffer.h"
#include "../../vulkan_self/vulkan_submit_context.h"

class Camera;
class GlobalPlannerBlock;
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

    TestAStarScenes(VoxelGrid& voxel_grid, VulkanEngine& engine, Camera& camera, GlobalPlannerBlock& planner);

    // Scene 1 is the blue block. Scene 2 is the orange wall.
    void switch_scene(std::size_t scene_id);

private:
    struct Scene {
        SceneBlock block;
        NonholonomicPos start;
        NonholonomicPos goal;
    };

    static const std::array<Scene, 2> scenes;
    static const VkDeviceSize write_list_size;

    VoxelGrid& m_voxel_grid;
    VulkanEngine& m_engine;
    Camera& m_camera;
    GlobalPlannerBlock& m_planner;
    VulkanSubmitContext m_submit_context;
    VulkanBuffer m_voxel_write_list;
    std::size_t m_current_scene_id = 0;
};
