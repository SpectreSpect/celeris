#include "chunk_generation_stage.h"

#include <stdexcept>
#include <utility>

#include "../../vulkan_self/pass/instance/pass_instance.h"
#include "../../vulkan_self/push_constants_structures.h"
#include "../../vulkan_self/vulkan_buffer.h"
#include "../../vulkan_self/vulkan_command_buffer.h"

namespace {
    void record_stage(
        ChunkGenerationStage& stage,
        VulkanCommandBuffer& commands,
        const ChunkGenerationBatch& batch,
        const VulkanBuffer& dispatch_args)
    {
        stage.bind(commands, batch);
        commands.dispatch_indirect(dispatch_args);
        batch.voxels.memory_barrier_compute_write_to_compute_write_read(commands);
    }
}

void ChunkGenerationBatch::bind_buffers(PassObject& pass) const {
    pass.set_storage_buffer(0, load_list);
    pass.set_storage_buffer(1, chunk_meta);
    pass.set_storage_buffer(2, voxels);
}

void ChunkGenerationPipeline::queue_stage(std::unique_ptr<ChunkGenerationStage> stage) {
    if (!stage) {
        throw std::invalid_argument("Chunk generation stage must not be null");
    }
    std::lock_guard lock(m_pending_mutex);
    m_pending_stages.push_back(std::move(stage));
    m_invalidated = true;
}

void ChunkGenerationPipeline::invalidate() {
    std::lock_guard lock(m_pending_mutex);
    m_invalidated = true;
}

bool ChunkGenerationPipeline::apply_pending_changes() {
    std::lock_guard lock(m_pending_mutex);
    if (!m_invalidated) {
        return false;
    }

    m_stages.reserve(m_stages.size() + m_pending_stages.size());
    for (auto& pending : m_pending_stages) {
        m_stages.push_back(std::move(pending));
    }
    m_pending_stages.clear();
    m_invalidated = false;
    return true;
}

void ChunkGenerationPipeline::record(
    VulkanCommandBuffer& commands,
    const ChunkGenerationBatch& batch,
    const VulkanBuffer& dispatch_args,
    ChunkGenerationStage& initializer)
{
    record_stage(initializer, commands, batch, dispatch_args);
    for (const auto& stage : m_stages) {
        record_stage(*stage, commands, batch, dispatch_args);
    }
}

EmptyChunkGenerator::EmptyChunkGenerator(PassInstance& pass) : m_pass(pass) {}

void EmptyChunkGenerator::bind(VulkanCommandBuffer& commands, const ChunkGenerationBatch& batch) {
    batch.bind_buffers(m_pass);
    m_pass.bind(commands);
    const InitializeChunksPushConstants parameters{glm::uvec4(batch.chunk_size, 0)};
    m_pass.push_constants(commands, parameters);
}
