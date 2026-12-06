#include "perlin_chunk_generator.h"

#include <algorithm>
#include <cstddef>
#include <vector>

#include "../../math_utils.h"
#include "../../vulkan_self/pass/instance/pass_instance.h"
#include "../../vulkan_self/push_constants_structures.h"
#include "../../vulkan_self/vulkan_buffer.h"

namespace terrain {
    static_assert(sizeof(NoiseOrigin) == 16);
    static_assert(offsetof(NoiseOrigin, lattice) == 0);
    static_assert(offsetof(NoiseOrigin, fraction) == 8);

    PerlinChunkGenerator::PerlinChunkGenerator(
        PassInstance& pass,
        VulkanBuffer& noise_origins,
        const Settings& settings,
        const ChunkBounds& bounds)
        :   m_pass(pass),
            m_noise_origins(noise_origins),
            m_settings(settings),
            m_bounds(bounds)
    {}

    void PerlinChunkGenerator::upload_noise_origins(
        glm::dvec2 origin_chunks,
        glm::dvec2 chunk_size_metres)
    {
        const auto size = m_bounds.extent();
        const int count = std::max(size.x, size.z);
        if (count == 0) {
            return;
        }

        const auto first = origin_chunks + glm::dvec2(m_bounds.first.x, m_bounds.first.z);
        std::vector<NoiseOrigin> origins;
        origins.reserve(count);
        for (int i = 0; i < count; ++i) {
            const auto position = (first + static_cast<double>(i)) * chunk_size_metres;
            origins.push_back(noise_origin(m_settings, position.x, position.y));
        }
        m_noise_origins.upload(origins);
    }

    void PerlinChunkGenerator::bind(
        VulkanCommandBuffer& commands,
        const ChunkGenerationBatch& batch)
    {
        batch.bind_buffers(m_pass);
        m_pass.set_storage_buffer(3, m_noise_origins);
        m_pass.bind(commands);
        m_pass.push_constants(commands, GeneratePerlinChunksPushConstants{
            .chunk_size = glm::ivec4(batch.chunk_size, 0),
            .voxel_size = glm::vec4(batch.voxel_size, 0),
            .first_column = {m_bounds.first.x, m_bounds.first.z},
            .pack_bits = math_utils::BITS,
            .amplitude = m_settings.amplitude,
            .scale = m_settings.scale,
            .slice = m_settings.slice,
            .steep_slope = m_settings.steep_slope,
            .projection = m_settings.projection,
            .max_drivable_slope = m_settings.max_drivable_slope,
            .show_slope_obstacles = m_settings.show_slope_obstacles ? 1u : 0u
        });
    }
}
