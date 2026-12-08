#include "test_astar_scenes.h"

#include <algorithm>
#include <stdexcept>
#include <glm/gtc/constants.hpp>

#include "../celeris/blocks/global_planner_block.h"
#include "../../voxel_grid_vulkan/voxel_grid.h"
#include "../../vulkan_self/vulkan_engine.h"

TestAStarScenes::SceneBlock TestAStarScenes::wall_along_x(int x, int z, uint32_t length) {
    return {{x, 1, z}, {length, 4u, 1u}, {255, 132, 32}};
}

TestAStarScenes::SceneBlock TestAStarScenes::wall_along_z(int x, int z, uint32_t length) {
    return {{x, 1, z}, {1u, 4u, length}, {255, 132, 32}};
}

const std::array<TestAStarScenes::Scene, TestAStarScenes::scene_count> TestAStarScenes::scenes{{
    {
        .name = "Blue block",
        .origin = {0, 0, 0},
        .blocks = {{{0, 1, 0}, {5u, 5u, 5u}, {0, 98, 255}}},
        .start = {.pos = {-11.5f, 1.0f, 2.5f}},
        .goal = {.pos = {13.5f, 1.0f, 2.5f}},
    },
    {
        .name = "Orange wall",
        .origin = {0, 0, 0},
        .blocks = {wall_along_x(1, 2, 7)},
        .start = {.pos = {4.5f, 1.0f, -11.5f}, .theta = glm::half_pi<float>()},
        .goal = {.pos = {4.5f, 1.0f, 13.5f}, .theta = glm::half_pi<float>()},
    },
    {
        .name = "Staggered gates",
        .origin = {0, 0, 36},
        // Alternate sides of three baffles. Each gate leaves ten clear voxels.
        .blocks = {wall_along_x(-26, -12, 54), wall_along_x(-26, 12, 54),
                   wall_along_z(-13, -11, 13), wall_along_z(0, -1, 13), wall_along_z(13, -11, 13)},
        .start = {.pos = {-22.5f, 1.0f, 0.5f}},
        .goal = {.pos = {22.5f, 1.0f, 0.5f}},
    },
    {
        .name = "Blind-alley exit",
        .origin = {-36, 0, -8},
        // Start nose-in at the closed end of a seven-voxel-wide alley.
        .blocks = {wall_along_x(-15, -4, 26), wall_along_x(-15, 4, 26), wall_along_z(10, -3, 7)},
        .start = {.pos = {3.5f, 1.0f, 0.5f}},
        .goal = {.pos = {-17.5f, 1.0f, 11.5f}},
    },
    {
        .name = "Reverse bay parking",
        .origin = {38, 0, 0},
        // Approach across the aisle, then park facing out of the nine-voxel bay.
        .blocks = {wall_along_z(-5, 0, 16), wall_along_z(5, 0, 16),
                   wall_along_x(-4, 15, 9), wall_along_x(-24, -18, 48)},
        .start = {.pos = {-6.0f, 1.0f, -9.5f}},
        .goal = {.pos = {0.5f, 1.0f, 11.5f}, .theta = -glm::half_pi<float>()},
    },
    {
        .name = "Parallel parking",
        .origin = {0, 0, -38},
        // Pull back from ahead of the space and finish parallel to the curb.
        .blocks = {wall_along_x(-9, 7, 19), wall_along_z(-9, 0, 7),
                   wall_along_z(9, 0, 7), wall_along_x(-22, -13, 48)},
        .start = {.pos = {14.5f, 1.0f, -4.5f}},
        .goal = {.pos = {-2.5f, 1.0f, 3.5f}},
    },
    {
        .name = "Confined turnaround",
        .origin = {54, 0, 36},
        // The eleven-voxel corridor is narrower than the vehicle's turning diameter.
        .blocks = {wall_along_x(-17, -6, 35), wall_along_x(-17, 6, 35),
                   wall_along_z(-17, -5, 11), wall_along_z(17, -5, 11)},
        .start = {.pos = {-9.5f, 1.0f, -2.5f}},
        .goal = {.pos = {-1.5f, 1.0f, 2.5f}, .theta = glm::pi<float>()},
    },
}};

const VkDeviceSize TestAStarScenes::write_list_size = [] {
    VkDeviceSize max_count = 0;
    for (const Scene& scene : scenes) {
        for (const SceneBlock& block : scene.blocks) {
            max_count = std::max(max_count, block.voxel_count());
        }
    }
    return sizeof(uint32_t) * 4u + sizeof(VoxelWriteGPU) * max_count;
}();

const char* TestAStarScenes::scene_name(std::size_t scene_id) {
    return scenes.at(scene_id - 1).name;
}

TestAStarScenes::TestAStarScenes(
    VoxelGrid& voxel_grid, VulkanEngine& engine, Camera& camera, GlobalPlannerBlock& planner)
    : m_voxel_grid(voxel_grid),
      m_engine(engine),
      m_camera(camera),
      m_planner(planner),
      m_submit_context(engine.device(), engine.compute_queue()),
      m_voxel_write_list(VulkanBuffer::create_host_visible_storage_buffer(engine, write_list_size))
{}

void TestAStarScenes::switch_scene(std::size_t scene_id) {
    if (scene_id == 0 || scene_id > scenes.size()) {
        throw std::out_of_range("Unknown A* test scene ID");
    }
    if (scene_id == m_current_scene_id) {
        return;
    }

    m_engine.device().wait_idle();

    if (m_current_scene_id != 0) {
        const Scene& previous = scenes[m_current_scene_id - 1];
        for (const SceneBlock& block : previous.blocks) {
            auto scope = m_submit_context.submit_and_wait_scope();
            m_voxel_grid.delete_voxel_block(
                scope.command_buffer(), m_voxel_write_list, previous.origin + block.position, block.size);
        }

        // The grid applies writes in parallel, so finish the clear before queuing the overlapping placement.
        m_voxel_grid.update(m_engine.window(), m_camera);
        m_current_scene_id = 0;
    }

    const Scene& next = scenes[scene_id - 1];
    for (const SceneBlock& block : next.blocks) {
        auto scope = m_submit_context.submit_and_wait_scope();
        m_voxel_grid.set_voxel_block(
            scope.command_buffer(), m_voxel_write_list, next.origin + block.position, block.size, block.color);
    }
    m_voxel_grid.update(m_engine.window(), m_camera);

    NonholonomicPos start = next.start;
    NonholonomicPos goal = next.goal;
    start.pos = (glm::vec3(next.origin) + start.pos) * m_voxel_grid.voxel_size();
    goal.pos = (glm::vec3(next.origin) + goal.pos) * m_voxel_grid.voxel_size();
    m_planner.adjust_to_ground(start.pos);
    m_planner.adjust_to_ground(goal.pos);
    m_planner.reset_path(start, goal);
    m_current_scene_id = scene_id;
}
