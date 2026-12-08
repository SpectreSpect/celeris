#include "test_astar_scenes.h"

#include <algorithm>
#include <stdexcept>

#include "../../voxel_grid_vulkan/voxel_grid.h"
#include "../../vulkan_self/vulkan_engine.h"

constexpr std::array<TestAStarScenes::SceneBlock, 2> TestAStarScenes::scenes{
    SceneBlock{{0, 1, 0}, {5u, 5u, 5u}, {0, 98, 255}},
    SceneBlock{{1, 1, 2}, {7u, 3u, 1u}, {255, 132, 32}},
};

constexpr VkDeviceSize TestAStarScenes::write_list_size = sizeof(uint32_t) * 4u + sizeof(VoxelWriteGPU) *
    std::max(scenes[0].voxel_count(), scenes[1].voxel_count());

TestAStarScenes::TestAStarScenes(VoxelGrid& voxel_grid, VulkanEngine& engine, Camera& camera)
    : m_voxel_grid(voxel_grid),
      m_engine(engine),
      m_camera(camera),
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
        const SceneBlock& previous = scenes[m_current_scene_id - 1];
        {
            auto scope = m_submit_context.record_commands();
            m_voxel_grid.delete_voxel_block(
                m_submit_context.command_buffer(), m_voxel_write_list, previous.position, previous.size);
        }
        m_submit_context.submit_and_wait();

        // The grid applies writes in parallel, so finish the clear before queuing the overlapping placement.
        m_voxel_grid.update(m_engine.window(), m_camera);
        m_current_scene_id = 0;
    }

    const SceneBlock& next = scenes[scene_id - 1];
    {
        auto scope = m_submit_context.record_commands();
        m_voxel_grid.set_voxel_block(
            m_submit_context.command_buffer(), m_voxel_write_list, next.position, next.size, next.color);
    }
    m_submit_context.submit_and_wait();
    m_voxel_grid.update(m_engine.window(), m_camera);
    m_current_scene_id = scene_id;
}
