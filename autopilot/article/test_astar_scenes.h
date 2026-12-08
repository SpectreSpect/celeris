#pragma once

#include <array>
#include <cstddef>
#include <vector>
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

    static constexpr std::size_t scene_count = 7;
    static const char* scene_name(std::size_t scene_id);
    void switch_scene(std::size_t scene_id);

private:
    struct Scene {
        const char* name;
        // Keep benchmark routes clear of inflation left by walls from other courses.
        glm::ivec3 origin;
        std::vector<SceneBlock> blocks;
        // Poses are relative to the course origin, in voxel units.
        NonholonomicPos start;
        NonholonomicPos goal;
    };

    static SceneBlock wall_along_x(int x, int z, uint32_t length);
    static SceneBlock wall_along_z(int x, int z, uint32_t length);
    static const std::array<Scene, scene_count> scenes;
    static const VkDeviceSize write_list_size;

    VoxelGrid& m_voxel_grid;
    VulkanEngine& m_engine;
    Camera& m_camera;
    GlobalPlannerBlock& m_planner;
    VulkanSubmitContext m_submit_context;
    VulkanBuffer m_voxel_write_list;
    std::size_t m_current_scene_id = 0;
};
