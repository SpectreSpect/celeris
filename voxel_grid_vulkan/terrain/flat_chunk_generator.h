#pragma once

#include <cstdint>
#include <span>

#include "../generation/chunk_generation_stage.h"
#include "flat_terrain.h"

namespace terrain {
    class FlatChunkGenerator final : public ChunkGenerationStage {
    public:
        FlatChunkGenerator(PassInstance& pass, VulkanBuffer& pillar_table, std::uint32_t count);

        // The table uses render-local chunk coordinates and is valid until the next rebase or edit.
        void upload_pillars(
            std::span<const Pillar> pillars,
            glm::dvec2 origin_chunks,
            glm::uvec3 chunk_size);

        [[nodiscard]]
        std::uint32_t pillar_count() const noexcept;

        void bind(VulkanCommandBuffer& commands, const ChunkGenerationBatch& batch) override;

    private:
        PassInstance& m_pass;
        VulkanBuffer& m_table;
        std::uint32_t m_count;
    };
}
