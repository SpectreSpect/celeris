#include "planar_occupancy_grid.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <stdexcept>

namespace planning {
    namespace {
        using glm::ivec3;
        using glm::vec3;
        using std::fma;

        #include "../shaders/voxel_grid/chunk_render_distance.inc"

        bool chunk_is_loaded(
            glm::ivec2 column,
            int chunk_y,
            const PlanarGridView& view,
            glm::vec3 chunk_extent)
        {
            const auto chunk_x = static_cast<int>(std::floor(
                static_cast<double>(column.x) / view.chunk_size.x
            ));
            const auto chunk_z = static_cast<int>(std::floor(
                static_cast<double>(column.y) / view.chunk_size.z
            ));
            const auto center = chunk_center_metres({chunk_x, chunk_y, chunk_z}, chunk_extent);
            return within_render_distance(center, view.camera, view.radius);
        }

        std::optional<std::size_t> span_index(
            const terrain::Pillar& pillar,
            const PlanarGridView& view,
            const PlanarOccupancyGrid& grid,
            glm::vec3 chunk_extent)
        {
            const auto x = static_cast<long double>(pillar.x) -
                view.origin.x / grid.cell_size - grid.lower.x;
            const auto z = static_cast<long double>(pillar.z) -
                view.origin.y / grid.cell_size - grid.lower.y;
            if (x < 0 || z < 0 || x >= grid.size.x || z >= grid.size.y) {
                return std::nullopt;
            }

            const glm::uvec2 cell(x, z);
            const std::size_t index = static_cast<std::size_t>(cell.y) * grid.size.x + cell.x;
            const auto column = grid.lower + glm::ivec2(cell);
            if (grid.cells[index] == PlanarCell::unknown ||
                !chunk_is_loaded(column, 0, view, chunk_extent)) {
                return std::nullopt;
            }
            return index;
        }
    }

    bool PlanarOccupancyGrid::has_valid_layout() const noexcept {
        return std::isfinite(cell_size) && cell_size > 0.0 &&
            size.x > 0 && size.y > 0 &&
            size.x <= std::numeric_limits<std::size_t>::max() / size.y &&
            cells.size() == static_cast<std::size_t>(size.x) * size.y;
    }

    PlanarOccupancyGrid project_planar_occupancy(
        std::span<const terrain::Pillar> pillars,
        const PlanarGridView& view,
        double vehicle_height_m,
        double cell_size_m)
    {
        if (!std::isfinite(vehicle_height_m) || vehicle_height_m <= 0.0 ||
            !std::isfinite(cell_size_m) || cell_size_m <= 0.0 ||
            !std::isfinite(view.radius) || view.radius < 0.0f ||
            !std::isfinite(view.camera.x) || !std::isfinite(view.camera.y) ||
            !std::isfinite(view.camera.z) ||
            !std::isfinite(view.origin.x / cell_size_m) ||
            !std::isfinite(view.origin.y / cell_size_m) ||
            view.chunk_size.x <= 0 || view.chunk_size.y <= 0 || view.chunk_size.z <= 0) {
            throw std::invalid_argument("Invalid geometry for the planar occupancy projection.");
        }

        // Include an unknown chunk around the loaded sphere, as in the Smac costmap.
        const auto radius_cells = std::ceil(view.radius / cell_size_m);
        const glm::dvec2 padding = glm::dvec2(view.chunk_size.x, view.chunk_size.z) +
            radius_cells;
        const glm::dvec2 center(
            std::floor(view.camera.x / cell_size_m), std::floor(view.camera.z / cell_size_m)
        );
        const auto lower = center - padding;
        const auto upper = center + padding;
        const auto largest = std::numeric_limits<int>::max();
        const auto smallest = std::numeric_limits<int>::min();
        if (lower.x < smallest || lower.y < smallest || upper.x > largest ||
            upper.y > largest || 2.0 * padding.x > largest || 2.0 * padding.y > largest) {
            throw std::invalid_argument("The planar occupancy projection is too large.");
        }

        const glm::uvec2 size(padding * 2.0);
        if (size.x > std::numeric_limits<std::size_t>::max() / size.y) {
            throw std::invalid_argument("The planar occupancy projection is too large.");
        }
        const auto count = static_cast<std::size_t>(size.x) * size.y;
        PlanarOccupancyGrid grid{
            glm::ivec2(lower), size, cell_size_m, std::vector<PlanarCell>(count)
        };
        const auto chunk_extent =
            glm::vec3(view.chunk_size) * static_cast<float>(cell_size_m);
        for (unsigned int z = 0; z < size.y; ++z) {
            for (unsigned int x = 0; x < size.x; ++x) {
                const auto column = grid.lower + glm::ivec2(x, z);
                const bool loaded = chunk_is_loaded(column, -1, view, chunk_extent);
                grid.cells[static_cast<std::size_t>(z) * size.x + x] =
                    loaded ? PlanarCell::free : PlanarCell::unknown;
            }
        }

        std::vector<std::int64_t> support(count);
        for (const auto& pillar : pillars) {
            if (pillar.height < 0 || pillar.base < 0) {
                throw std::invalid_argument("The planar projection needs nonnegative spans.");
            }
            if (pillar.is_support && pillar.height > 0) {
                const auto index = span_index(pillar, view, grid, chunk_extent);
                if (index) {
                    support[*index] = std::max(support[*index], pillar.top());
                }
            }
        }
        for (const auto& pillar : pillars) {
            if (pillar.is_support || pillar.height == 0) {
                continue;
            }
            const auto index = span_index(pillar, view, grid, chunk_extent);
            if (index && pillar.top() >= support[*index] &&
                (pillar.base - support[*index]) * cell_size_m <= vehicle_height_m) {
                grid.cells[*index] = PlanarCell::occupied;
            }
        }
        return grid;
    }
}
