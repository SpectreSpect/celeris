#include "perlin_terrain.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include <glm/glm.hpp>

namespace terrain {
    namespace {
        using glm::dot;
        using glm::floor;
        using glm::fract;
        using glm::ivec2;
        using glm::length;
        using glm::mix;
        using glm::mod;
        using glm::smoothstep;
        using glm::uvec2;
        using glm::uvec3;
        using glm::vec2;
        using glm::vec3;
        using uint = std::uint32_t;

        // Compile the shader's field evaluation with the matching GLM types on the CPU.
        #include "../../shaders/voxel_grid/perlin_field.inc"

        struct AxisOrigin {
            std::uint32_t lattice;
            float fraction;
        };

        AxisOrigin split_axis(double position, float offset, float scale) {
            const double coordinate = (position + offset) / scale;
            if (!std::isfinite(coordinate)) {
                throw std::invalid_argument("Terrain noise origin must be finite");
            }

            constexpr double modulus = 4294967296.0;
            const double cell = std::floor(coordinate);
            const double residue = std::fmod(cell, modulus);
            auto key = static_cast<std::uint32_t>(residue < 0 ? residue + modulus : residue);

            // Rounding a fraction close to one may carry it into the next lattice cell.
            float fraction = static_cast<float>(coordinate - cell);
            if (fraction == 1.0f) {
                ++key;
                fraction = 0.0f;
            }
            return {key, fraction};
        }

        void validate_noise_transform(const Settings& settings) {
            if (!std::isfinite(settings.scale) || settings.scale <= 0 ||
                !std::isfinite(settings.offset_x) || !std::isfinite(settings.offset_z)) {
                throw std::invalid_argument("Noise scale must be positive and offsets finite");
            }
        }

        TerrainColumn sample_world_column(
            const Settings& settings,
            double world_x,
            double world_z,
            float voxel_size)
        {
            const auto origin = noise_origin(settings, world_x, world_z);
            return sample_terrain_column(
                ivec2(0),
                vec2(voxel_size),
                voxel_size,
                settings.amplitude,
                settings.scale,
                uvec2(origin.lattice[0], origin.lattice[1]),
                vec2(origin.fraction[0], origin.fraction[1]),
                settings.slice,
                settings.steep_slope,
                settings.projection,
                settings.max_drivable_slope
            );
        }

        Cell surface_cell(const TerrainColumn& column, bool show_slope_obstacles) {
            return {
                column.height,
                terrain_surface_color(column, show_slope_obstacles),
                column.slope_obstacle
            };
        }

        double voxel_coordinate(int index, int count, float voxel_size, double center) {
            return std::fma(static_cast<double>(index - count / 2), voxel_size, center);
        }
    }

    bool Settings::same_height_field(const Settings& other) const noexcept {
        return amplitude == other.amplitude && scale == other.scale &&
            offset_x == other.offset_x && offset_z == other.offset_z &&
            slice == other.slice && projection == other.projection;
    }

    VoxelHeightRange voxel_height_range(const Settings& settings, float voxel_height) {
        validate_noise_transform(settings);
        if (!std::isfinite(voxel_height) || voxel_height <= 0 ||
            !std::isfinite(settings.amplitude) || settings.amplitude < 0 ||
            !std::isfinite(settings.steep_slope) || settings.steep_slope <= 0 ||
            !std::isfinite(settings.slice)) {
            throw std::invalid_argument("Invalid terrain height, slope or slice");
        }
        if (!std::isfinite(settings.max_drivable_slope) || settings.max_drivable_slope < 0) {
            throw std::invalid_argument("Maximum drivable slope must be finite and nonnegative");
        }
        if (!std::isfinite(settings.projection) ||
            settings.projection < 0.0f || settings.projection > 1.0f) {
            throw std::invalid_argument("Terrain projection must be between zero and one");
        }

        // Per axis the fade-weighted absolute displacement from the corners is at most 1/2.
        const double bound = 1.5 * settings.amplitude / voxel_height;
        if (bound >= std::numeric_limits<int>::max() - 1) {
            throw std::out_of_range("Terrain height exceeds voxel coordinates");
        }
        const double relief = (1.0 - settings.projection) * bound;
        // Interpolate the top voxel index towards -1 so its upper face reaches world Y = 0.
        return {
            static_cast<int>(std::floor(-relief - settings.projection + 0.5)),
            static_cast<int>(std::floor(relief - settings.projection + 0.5))
        };
    }

    NoiseOrigin noise_origin(const Settings& settings, double origin_x, double origin_z) {
        validate_noise_transform(settings);
        const auto x = split_axis(origin_x, settings.offset_x, settings.scale);
        const auto z = split_axis(origin_z, settings.offset_z, settings.scale);
        return {{x.lattice, z.lattice}, {x.fraction, z.fraction}};
    }

    Cell sample(const Settings& settings, std::int64_t world_x, std::int64_t world_z) {
        voxel_height_range(settings, 1.0f);
        const auto value = sample_world_column(settings, world_x, world_z, 1.0f);
        return surface_cell(value, settings.show_slope_obstacles);
    }

    float surface_height(
        const Settings& settings,
        double column_x,
        double column_z,
        float voxel_height)
    {
        voxel_height_range(settings, voxel_height);
        const auto column = sample_world_column(settings, column_x, column_z, voxel_height);
        return (column.height + 1) * voxel_height;
    }

    Surface generate(
        const Settings& settings,
        int width,
        int depth,
        float voxel_size,
        double center_x,
        double center_z)
    {
        if (width <= 0 || depth <= 0) {
            throw std::invalid_argument("Terrain dimensions must be positive");
        }
        voxel_height_range(settings, voxel_size);

        Surface surface{
            width,
            depth,
            {},
            std::numeric_limits<float>::max(),
            std::numeric_limits<float>::lowest()
        };
        surface.cells.reserve(static_cast<std::size_t>(width) * depth);
        for (int z = 0; z < depth; ++z) {
            const double world_z = voxel_coordinate(z, depth, voxel_size, center_z);
            for (int x = 0; x < width; ++x) {
                const double world_x = voxel_coordinate(x, width, voxel_size, center_x);
                const auto value = sample_world_column(settings, world_x, world_z, voxel_size);
                surface.cells.push_back(surface_cell(value, settings.show_slope_obstacles));
                surface.min_height = std::min(surface.min_height, value.meters);
                surface.max_height = std::max(surface.max_height, value.meters);
            }
        }
        return surface;
    }
}
