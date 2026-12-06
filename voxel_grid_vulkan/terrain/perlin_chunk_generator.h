#pragma once

#include "../generation/chunk_generation_stage.h"
#include "perlin_terrain.h"
#include "chunk_render_sphere.h"

namespace terrain {
    class PerlinChunkGenerator final : public ChunkGenerationStage {
    public:
        PerlinChunkGenerator(
            PassInstance& pass,
            VulkanBuffer& noise_origins,
            const Settings& settings,
            const ChunkBounds& bounds);

        /*
            X and Z phases are independent, with one entry per coordinate on each axis.
            Integer-valued origin_chunks counts chunks from the world origin.
            The same world chunk keeps its phase across camera rebases.
        */
        void upload_noise_origins(glm::dvec2 origin_chunks, glm::dvec2 chunk_size_metres);

        void bind(VulkanCommandBuffer& commands, const ChunkGenerationBatch& batch) override;

    private:
        PassInstance& m_pass;
        VulkanBuffer& m_noise_origins;
        Settings m_settings;
        ChunkBounds m_bounds;
    };
}
