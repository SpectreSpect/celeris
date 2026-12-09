#pragma once

#include <memory>
#include <mutex>
#include <vector>

#include <glm/glm.hpp>

class PassInstance;
class PassObject;
class VulkanBuffer;
class VulkanCommandBuffer;

struct ChunkGenerationBatch {
    const VulkanBuffer& load_list;
    const VulkanBuffer& chunk_meta;
    VulkanBuffer& voxels;
    glm::uvec3 chunk_size;
    glm::vec3 voxel_size;

    void bind_buffers(PassObject& pass) const;
};

/*
    One GPU workgroup is dispatched per entry in the load list. Each ID appears
    once and identifies a resident chunk to regenerate. The initializer writes
    every voxel, including air, because a physical slot can be recycled. Each
    subsequent stage may read and modify the preceding stage's result.

    A workgroup writes only its own chunk. Workgroups in the same dispatch have
    no ordering guarantee. The grid publishes voxel writes between stages and
    schedules meshing after the last stage. A generator must leave metadata and
    queues alone. The shared GLSL bindings are in chunk_pool/generation_batch.inc.

    bind records bindings and constants, never the dispatch. The batch is
    borrowed for this call. Any additional GPU resources bound by the stage
    must remain valid until submission completes. A descriptor set already
    recorded into a command buffer must not be updated again until that
    submission completes. Use a separate set per stage or push descriptors.
*/
class ChunkGenerationStage {
public:
    virtual ~ChunkGenerationStage() = default;

    virtual void bind(VulkanCommandBuffer& commands, const ChunkGenerationBatch& batch) = 0;
};

class ChunkGenerationPipeline {
public:
    void queue_stage(std::unique_ptr<ChunkGenerationStage> stage);

    void invalidate();

    /* Called by the grid once before recording. Later changes apply on the next update. */
    [[nodiscard]]
    bool apply_pending_changes();

    [[nodiscard]]
    bool has_additional_stages() const noexcept {
        return !m_stages.empty();
    }

    void record(
        VulkanCommandBuffer& commands,
        const ChunkGenerationBatch& batch,
        const VulkanBuffer& dispatch_args,
        ChunkGenerationStage& initializer);

private:
    std::vector<std::unique_ptr<ChunkGenerationStage>> m_stages;
    std::mutex m_pending_mutex;
    std::vector<std::unique_ptr<ChunkGenerationStage>> m_pending_stages;
    bool m_invalidated = false;
};

class EmptyChunkGenerator final : public ChunkGenerationStage {
public:
    explicit EmptyChunkGenerator(PassInstance& pass);

    void bind(VulkanCommandBuffer& commands, const ChunkGenerationBatch& batch) override;

private:
    PassInstance& m_pass;
};
