#pragma once

#include <cstdint>
#include <span>
#include <vector>

#include <glm/vec2.hpp>
#include <glm/vec3.hpp>

#include "../voxel_grid_vulkan/terrain/flat_terrain.h"

namespace planning {
    enum class PlanarCell : std::uint8_t {
        free,
        occupied,
        unknown
    };

    struct PlanarGridView {
        glm::vec3 camera; // Camera in planner-local metres.
        float radius;
        glm::ivec3 chunk_size; // Chunk dimensions in voxels.
        glm::dvec2 origin; // World X/Z at the voxel-aligned local origin.
    };

    struct PlanarOccupancyGrid {
        glm::ivec2 lower; // Lowest cell index in planner-local X/Z coordinates.
        glm::uvec2 size;
        double cell_size;
        std::vector<PlanarCell> cells; // Indexed by local Z row, then local X column.

        [[nodiscard]]
        bool has_valid_layout() const noexcept;
    };

    /*
        Project spans with absolute voxel indices into a local 2D collision map. Each cell is
        assessed against the body height above that cell's own support surface. Unloaded floor
        columns remain unknown. Support and obstacles contribute in columns whose chunk at
        Y index zero is resident.
    */
    [[nodiscard]]
    PlanarOccupancyGrid project_planar_occupancy(
        std::span<const terrain::Pillar> pillars,
        const PlanarGridView& view,
        double vehicle_height_m,
        double cell_size_m);
}
