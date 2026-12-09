#include "flat_chunk_generator.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <vector>

#include "../../math_utils.h"
#include "../../vulkan_self/pass/instance/pass_instance.h"
#include "../../vulkan_self/push_constants_structures.h"
#include "../../vulkan_self/vulkan_buffer.h"

namespace terrain {
    namespace {
        struct PillarEntry {
            int32_t chunk_x;
            int32_t chunk_z;
            uint32_t column;
            int32_t base;
            int32_t top;
            uint32_t is_obstacle;

            auto column_material() const noexcept {
                return std::tuple(chunk_x, chunk_z, column, is_obstacle);
            }

            auto key() const noexcept {
                return std::tuple(chunk_x, chunk_z, column, is_obstacle, base);
            }
        };

        static_assert(sizeof(PillarEntry) == 24);

        struct LocalAxis {
            int32_t chunk;
            uint32_t voxel;
        };

        std::optional<LocalAxis> local_axis(std::int64_t absolute, uint32_t size, double origin) {
            auto chunk = absolute / size;
            auto voxel = absolute % size;
            if (voxel < 0) {
                --chunk;
                voxel += size;
            }

            // Both halves of the absolute chunk fit exactly in a double. Near the camera,
            // subtracting its integer-valued origin before adding the low half stays exact.
            constexpr std::int64_t radix = std::int64_t{1} << 32;
            const double high = static_cast<double>(chunk / radix);
            const double local = std::fma(high, static_cast<double>(radix), -origin)
                + static_cast<double>(chunk % radix);
            if (local < -math_utils::OFFSET || local >= math_utils::OFFSET) {
                return std::nullopt;
            }
            return LocalAxis{static_cast<int32_t>(local), static_cast<uint32_t>(voxel)};
        }
    }

    FlatChunkGenerator::FlatChunkGenerator(
        PassInstance& pass,
        VulkanBuffer& pillar_table,
        std::uint32_t count)
        :   m_pass(pass),
            m_table(pillar_table),
            m_count(count)
    {}

    void FlatChunkGenerator::upload_pillars(
        std::span<const Pillar> pillars,
        glm::dvec2 origin_chunks,
        glm::uvec3 chunk_size)
    {
        std::vector<PillarEntry> entries;
        for (const auto& pillar : pillars) {
            if (pillar.height < 0 || pillar.base < 0 ||
                pillar.top() > std::numeric_limits<int32_t>::max() ||
                (pillar.is_support && pillar.base != 0)) {
                throw std::invalid_argument("Invalid vertical terrain span");
            }
            const auto x = local_axis(pillar.x, chunk_size.x, origin_chunks.x);
            const auto z = local_axis(pillar.z, chunk_size.z, origin_chunks.y);
            if (pillar.height > 0 && x && z) {
                const uint32_t column = z->voxel * chunk_size.x + x->voxel;
                entries.push_back({
                    x->chunk,
                    z->chunk,
                    column,
                    pillar.base,
                    static_cast<int32_t>(pillar.top()),
                    pillar.is_support ? 0u : 1u
                });
            }
        }
        std::ranges::sort(entries, {}, &PillarEntry::key);
        std::size_t count = 0;
        for (const auto& entry : entries) {
            if (count > 0 &&
                entries[count - 1].column_material() == entry.column_material() &&
                entry.base <= entries[count - 1].top) {
                entries[count - 1].top = std::max(entries[count - 1].top, entry.top);
            } else {
                entries[count++] = entry;
            }
        }
        if (count > std::numeric_limits<std::uint32_t>::max()) {
            throw std::length_error("Pillar table exceeds the shader's index range");
        }
        m_count = static_cast<uint32_t>(count);
        if (count != 0) {
            m_table.ensure_capacity(count * sizeof(PillarEntry));
            m_table.upload(std::span(entries).first(count));
        }
    }

    std::uint32_t FlatChunkGenerator::pillar_count() const noexcept {
        return m_count;
    }

    void FlatChunkGenerator::bind(
        VulkanCommandBuffer& commands,
        const ChunkGenerationBatch& batch)
    {
        batch.bind_buffers(m_pass);
        m_pass.set_storage_buffer(3, m_table);
        m_pass.bind(commands);
        m_pass.push_constants(commands, GenerateFlatChunksPushConstants{
            .chunk_size = glm::ivec4(batch.chunk_size, 0),
            .pack_bits = math_utils::BITS,
            .pillar_count = m_count
        });
    }
}
