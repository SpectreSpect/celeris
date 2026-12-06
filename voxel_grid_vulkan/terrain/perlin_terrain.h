#pragma once

#include <array>
#include <cstdint>
#include <vector>

namespace terrain {
    inline constexpr int noise_period = 256;

    struct Settings {
        float amplitude = 8.0f;
        float scale = 22.0f;
        float offset_x = 0.0f;
        float offset_z = 0.0f;
        float slice = 0.35f;
        float steep_slope = 0.7f;
        float projection = 0.0f;

        bool operator==(const Settings&) const = default;
    };

    struct VoxelHeightRange {
        int min_y;
        int max_y;
    };

    /*
        Validate the field settings and positive voxel height in metres. The returned
        interval encloses the highest occupied voxel index of each column. Projection
        ranges from 0 (original relief) to 1 (upper face of voxel -1 at world Y = 0).
        Sampling can use the same check without needing the interval itself.
    */
    VoxelHeightRange voxel_height_range(const Settings& settings, float voxel_height);

    struct NoiseOrigin {
        std::array<std::uint32_t, 2> lattice;
        std::array<float, 2> fraction;
    };

    /*
        Map an absolute horizontal position in metres to a lattice cell and a fraction
        in [0, 1). The integer hash uses the low 32 bits of each lattice coordinate.
        The shader samples small offsets from this origin to retain sub-voxel precision.
    */
    [[nodiscard]]
    NoiseOrigin noise_origin(const Settings& settings, double origin_x, double origin_z);

    struct Cell {
        int y;
        std::uint32_t color;

        bool operator==(const Cell&) const = default;
    };

    [[nodiscard]]
    Cell sample(const Settings& settings, std::int64_t world_x, std::int64_t world_z);

    struct Surface {
        int width;
        int depth;
        std::vector<Cell> cells;
        float min_height;
        float max_height;
    };

    /*
        Sample the same 3D Perlin field as the streaming shader. Amplitude, scale,
        offsets, voxel size and the horizontal patch center are in metres. Slice
        is measured in noise cells. Steep slope gives full blue in metres per metre.
        Projection blends the surface height towards the XZ plane before voxel rounding.
        Field colors still use the original noise height and gradient.

        Cell [z * width + x] is at (x - width / 2, z - depth / 2) relative to the center.
        Height colors use the same noise range everywhere and slopes use the analytical
        gradient before voxel rounding. Cell colors are linear 0xRRGGBBAA albedos.
        min_height and max_height are the extrema of the scaled noise in metres, measured
        before conversion to voxel indices and the offset to the voxels' upper faces.
    */
    [[nodiscard]]
    Surface generate(
        const Settings& settings,
        int width,
        int depth,
        float voxel_size = 1.0f,
        double center_x = 0.0,
        double center_z = 0.0);
}
