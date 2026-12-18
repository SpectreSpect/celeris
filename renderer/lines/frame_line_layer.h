#pragma once

#include <algorithm>
#include <cstdint>
#include <limits>
#include <span>
#include <stdexcept>
#include <vector>

#include "line_cloud.h"
#include "line_instance.h"
#include "../material_data_types.h"
#include "../../vulkan_self/vulkan_engine.h"

/*
    On the render thread, replace or append CPU geometry before drawing the scene.
    Only the current frame's buffer can be written after its fence has signalled.
    Each frame receives a new segment once, even if the layer was hidden for a while.
*/
class FrameLineLayer : public SceneObject {
public:
    enum class PointShape { Square, Circle };

    FrameLineLayer(
        VulkanEngine& engine,
        Mesh& mesh,
        SlotPassInstance& material,
        float width,
        PointShape shape = PointShape::Square)
        :   m_engine(engine),
            m_batches(make_batches(engine)),
            m_uploaded(m_batches.size(), 0),
            m_cloud(engine, mesh, material, m_batches.front())
    {
        m_cloud.set_material_data(LineMaterialData{
            glm::vec4(1.0f),
            width,
            shape == PointShape::Circle ? 1u : 0u
        });
    }

    void begin_update(std::size_t count) {
        m_lines.clear();
        m_lines.reserve(count);
        std::fill(m_uploaded.begin(), m_uploaded.end(), 0);
    }

    void push_back(const LineInstance& line) {
        m_lines.push_back(line);
    }

    void render(
        Renderer& renderer,
        VulkanCommandBuffer& command_buffer,
        const glm::mat4& world_transform) override
    {
        if (m_lines.empty()) {
            return;
        }

        select_frame(m_engine.current_frame());
        m_cloud.render(renderer, command_buffer, world_transform);
    }

private:
    static std::vector<InstanceBatch> make_batches(VulkanEngine& engine) {
        std::vector<InstanceBatch> batches;
        batches.reserve(engine.num_frames_in_flight());
        for (std::size_t i = 0; i < engine.num_frames_in_flight(); ++i) {
            batches.emplace_back(engine, 1, sizeof(LineInstance));
        }
        return batches;
    }

    void select_frame(std::size_t frame) {
        auto& buffer = m_batches[frame].buffer();
        auto& uploaded = m_uploaded[frame];
        if (m_lines.size() > std::numeric_limits<std::uint32_t>::max()) {
            throw std::length_error("Too many line instances");
        }

        const VkDeviceSize bytes = m_lines.size() * sizeof(LineInstance);
        if (bytes > buffer.size()) {
            buffer.ensure_capacity(std::max(bytes, buffer.size() + buffer.size() / 2));
            uploaded = 0;
        }
        if (uploaded < m_lines.size()) {
            const auto tail = std::span<const LineInstance>(m_lines).subspan(uploaded);
            buffer.upload(tail, uploaded * sizeof(LineInstance));
            uploaded = m_lines.size();
        }

        m_cloud.set_instance_view(InstanceBufferView(
            buffer,
            static_cast<std::uint32_t>(m_lines.size()),
            sizeof(LineInstance)
        ));
    }

    VulkanEngine& m_engine;
    std::vector<InstanceBatch> m_batches;
    std::vector<std::size_t> m_uploaded;
    std::vector<LineInstance> m_lines;
    LineCloud m_cloud;
};
