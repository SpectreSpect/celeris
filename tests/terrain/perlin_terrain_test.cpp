#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <stdexcept>

#include "voxel_grid_vulkan/terrain/perlin_terrain.h"

namespace {
    constexpr std::uint32_t dark_asphalt = 0x020305FFu;
    constexpr std::uint32_t light_asphalt = 0x212529FFu;
    constexpr std::uint32_t sky_blue = 0x0D9DFFFFu;
    constexpr std::uint32_t slope_mask = 0xB20B59FFu;

    void check(bool passed, const char* message) {
        if (!passed) {
            std::cerr << message << '\n';
            std::exit(EXIT_FAILURE);
        }
    }

    bool same_cells(const terrain::Surface& a, const terrain::Surface& b) {
        return a.width == b.width && a.depth == b.depth && a.cells == b.cells;
    }

    const terrain::Cell& cell_at(const terrain::Surface& surface, int x, int z) {
        return surface.cells.at(static_cast<std::size_t>(z) * surface.width + x);
    }

    const terrain::Cell& cell_from_center(const terrain::Surface& surface, int x, int z) {
        return cell_at(surface, x + surface.width / 2, z + surface.depth / 2);
    }

    std::size_t count_color(const terrain::Surface& surface, std::uint32_t color) {
        std::size_t count = 0;
        for (const auto& cell : surface.cells) {
            if (cell.color == color) {
                ++count;
            }
        }
        return count;
    }

    void check_voxel_height_range() {
        const auto flat = terrain::voxel_height_range({.amplitude = 0}, 0.25f);
        check(flat.min_y == 0 && flat.max_y == 0, "Flat terrain needs one surface height");

        const auto half = terrain::voxel_height_range({.amplitude = 1}, 1.0f);
        check(half.min_y == -1 && half.max_y == 2, "Half-voxel rounding disagrees with the field");

        const terrain::Settings settings{.amplitude = 4, .slice = -1.375f};
        const auto bounds = terrain::voxel_height_range(settings, 0.5f);
        check(bounds.min_y == -12 && bounds.max_y == 12, "Bounds must be in voxel units");
        const auto surface = terrain::generate(settings, 73, 89, 0.5f, -300, 1000);
        for (const auto& cell : surface.cells) {
            check(
                bounds.min_y <= cell.y && cell.y <= bounds.max_y,
                "Sample lies outside the streaming height range"
            );
        }
    }

    template<class Exception>
    void check_sampling_rejected(const terrain::Settings& settings, float voxel_size) {
        try {
            static_cast<void>(terrain::generate(settings, 1, 1, voxel_size));
        } catch (const Exception&) {
            return;
        }
        check(false, "Sampling accepted invalid terrain settings");
    }

    void check_invalid_sampling() {
        constexpr float infinity = std::numeric_limits<float>::infinity();
        constexpr float nan = std::numeric_limits<float>::quiet_NaN();
        check_sampling_rejected<std::invalid_argument>({}, 0);
        check_sampling_rejected<std::invalid_argument>({}, nan);
        check_sampling_rejected<std::invalid_argument>({.amplitude = -1}, 1);
        check_sampling_rejected<std::invalid_argument>({.scale = 0}, 1);
        check_sampling_rejected<std::invalid_argument>({.offset_x = infinity}, 1);
        check_sampling_rejected<std::invalid_argument>({.offset_z = nan}, 1);
        check_sampling_rejected<std::invalid_argument>({.slice = infinity}, 1);
        check_sampling_rejected<std::invalid_argument>({.steep_slope = 0}, 1);
        check_sampling_rejected<std::invalid_argument>({.max_drivable_slope = -1}, 1);
        check_sampling_rejected<std::invalid_argument>({.max_drivable_slope = nan}, 1);
        check_sampling_rejected<std::invalid_argument>({.max_drivable_slope = infinity}, 1);
        check_sampling_rejected<std::invalid_argument>({.projection = -0.01f}, 1);
        check_sampling_rejected<std::invalid_argument>({.projection = 1.01f}, 1);
        check_sampling_rejected<std::invalid_argument>({.projection = nan}, 1);
        check_sampling_rejected<std::out_of_range>({.amplitude = 1e10f}, 1);
    }

    void check_palette() {
        terrain::Settings settings;
        settings.steep_slope = 100.0f;
        const auto plain = terrain::generate(settings, 256, 256);
        check(plain.cells.size() == 256 * 256, "Unexpected terrain dimensions");
        check(plain.min_height < 0 && plain.max_height > 0, "Terrain lacks relief");
        check(count_color(plain, dark_asphalt) > 0, "Lowest terrain did not reach dark asphalt");
        check(count_color(plain, light_asphalt) > 0, "Highest terrain did not reach light asphalt");
        check(count_color(plain, sky_blue) == 0, "Gentle terrain should have no sky-blue tint");

        settings.steep_slope = 0.5f;
        const auto colored = terrain::generate(settings, 256, 256);
        const auto steep = count_color(colored, sky_blue);
        check(steep > 0 && steep < colored.cells.size() / 2, "Slope tint should pick out a subset");
        for (std::size_t i = 0; i < plain.cells.size(); ++i) {
            check(plain.cells[i].y == colored.cells[i].y, "Palette settings changed terrain shape");
        }

        settings.amplitude = 0;
        const auto flat = terrain::generate(settings, 7, 9);
        check(flat.min_height == 0 && flat.max_height == 0, "Flat terrain range");
        check(count_color(flat, dark_asphalt) == 63, "Flat terrain should have one asphalt color");
    }

    void check_slice_period() {
        terrain::Settings settings;
        settings.slice = -0.375f;
        const auto original = terrain::generate(settings, 31, 29);

        settings.slice += terrain::noise_period;
        check(same_cells(original, terrain::generate(settings, 31, 29)), "Slice wrap mismatch");
        settings.slice += 0.25f;
        check(!same_cells(original, terrain::generate(settings, 31, 29)), "Slice had no effect");
    }

    void check_world_units() {
        terrain::Settings settings;
        settings.slice = -0.375f;
        const auto original = terrain::generate(settings, 31, 29);

        settings.offset_x = 1.0f;
        settings.offset_z = -1.0f;
        const auto shifted = terrain::generate(settings, 31, 29);
        for (int z = 1; z < shifted.depth; ++z) {
            for (int x = 0; x + 1 < shifted.width; ++x) {
                check(
                    cell_at(original, x + 1, z - 1) == cell_at(shifted, x, z),
                    "Offsets should translate the noise field and its colors"
                );
            }
        }

        settings.scale *= 2;
        settings.amplitude *= 2;
        settings.offset_x *= 2;
        settings.offset_z *= 2;
        check(
            same_cells(shifted, terrain::generate(settings, 31, 29, 2.0f)),
            "Changing world units should preserve height in voxels and slope color"
        );
    }

    void check_overlapping_patches(float scale, std::int64_t origin) {
        terrain::Settings settings;
        settings.scale = scale;
        settings.offset_x = -7.25f;
        settings.offset_z = 4.75f;

        constexpr int separation = 40;
        const auto first = terrain::generate(settings, 167, 133, 1.0f, origin, -origin);
        const auto second = terrain::generate(
            settings,
            127,
            95,
            1.0f,
            origin + separation,
            -origin
        );
        const int first_x = separation - second.width / 2;
        const int last_x = first.width / 2;
        for (int z = -second.depth / 2; z <= second.depth / 2; ++z) {
            for (int x = first_x; x <= last_x; ++x) {
                const auto& cell = cell_from_center(first, x, z);
                check(
                    cell == cell_from_center(second, x - separation, z),
                    "Chunk reload changed a world column"
                );
                check(
                    cell == terrain::sample(settings, origin + x, -origin + z),
                    "Single-column sampler disagrees"
                );
            }
        }
    }

    void check_world_coordinates() {
        terrain::Settings settings;
        settings.scale = 16.0f;
        constexpr std::int64_t origin = std::int64_t{1} << 33;
        const auto corner = terrain::noise_origin(settings, -0.5, origin + 0.25);
        check(corner.lattice[0] == 0xffffffffu, "Negative world coordinate wrapped incorrectly");
        check(corner.fraction[0] == 0.96875f, "Negative world coordinate lost its fraction");
        check(corner.lattice[1] == 536870912u, "Distant world coordinate lost lattice bits");
        check(corner.fraction[1] == 0.015625f, "Distant world coordinate lost its fraction");

        for (float scale : {16.0f, 22.0f, 13.7f}) {
            check_overlapping_patches(scale, origin);
        }

        const auto here = terrain::generate(settings, 33, 33, 1.0f, -300, -600);
        const auto far = terrain::generate(settings, 33, 33, 1.0f, -300 + 256 * 16, -600);
        check(!same_cells(here, far), "Terrain repeats after just 256 horizontal noise cells");
    }

    void check_projection() {
        constexpr int size = 31;
        constexpr float voxel_size = 0.75f;
        terrain::Settings settings;
        const auto original = terrain::generate(settings, size, size, voxel_size);
        check(
            original.min_height < -voxel_size && original.max_height > 0,
            "The reference surface must cross the plane"
        );
        auto previous = original;
        for (float amount : {0.25f, 0.5f, 0.75f, 1.0f}) {
            settings.projection = amount;
            const auto projected = terrain::generate(settings, size, size, voxel_size);
            const auto range = terrain::voxel_height_range(settings, voxel_size);
            check(
                std::abs(projected.min_height - (1 - amount) * original.min_height) < 1e-5f &&
                std::abs(projected.max_height - (1 - amount) * original.max_height) < 1e-5f,
                "Projection did not interpolate the analytical height range"
            );
            for (std::size_t i = 0; i < projected.cells.size(); ++i) {
                const int y = projected.cells[i].y;
                const int old_y = previous.cells[i].y;
                const double x = (static_cast<int>(i % size) - size / 2) * voxel_size;
                const double z = (static_cast<int>(i / size) - size / 2) * voxel_size;
                check(
                    terrain::surface_height(settings, x, z, voxel_size) == (y + 1) * voxel_size,
                    "Route projection missed the visible voxel face"
                );
                check(
                    std::min(old_y, -1) <= y && y <= std::max(old_y, -1),
                    "The upper face must move toward the XZ plane"
                );
                check(range.min_y <= y && y <= range.max_y, "Projection exceeds height range");
                check(
                    projected.cells[i].color == original.cells[i].color,
                    "Projection changed the original field color"
                );
            }
            if (amount < 1.0f) {
                check(!same_cells(previous, projected), "Projection skipped an intermediate step");
            } else {
                check(range.min_y == -1 && range.max_y == -1, "Upper face must be in the plane");
            }
            previous = projected;
        }
    }

    float height_at(const terrain::Settings& settings, float x, float z) {
        return terrain::generate(settings, 1, 1, 1.0f, x, z).min_height;
    }

    float finite_difference_slope(const terrain::Settings& settings, float x, float z) {
        constexpr float step = 0.02f;
        const float dx = height_at(settings, x + step, z) - height_at(settings, x - step, z);
        const float dz = height_at(settings, x, z + step) - height_at(settings, x, z - step);
        return std::hypot(dx, dz) / (2 * step);
    }

    void check_obstacle_threshold() {
        terrain::Settings settings{.amplitude = 1, .scale = 1, .slice = 0};
        // At the lattice origin the analytic horizontal gradient is (1, 1).
        settings.max_drivable_slope = std::sqrt(2.0f);
        check(!terrain::sample(settings, 0, 0).slope_obstacle, "The limit itself is drivable");
        settings.max_drivable_slope = std::nextafter(settings.max_drivable_slope, 0.0f);
        check(terrain::sample(settings, 0, 0).slope_obstacle, "Slope above the limit was accepted");

        const auto original = settings;
        settings.steep_slope *= 2.0f;
        settings.show_slope_obstacles = true;
        settings.max_drivable_slope = 0;
        check(settings.same_height_field(original), "Slope settings changed the height field");
        settings.amplitude = 0;
        check(!settings.same_height_field(original), "Amplitude change missed by height comparison");
        check(!terrain::sample(settings, 0, 0).slope_obstacle, "Zero slope exceeds a zero limit");
    }

    void check_obstacle_colors() {
        terrain::Settings settings;
        const auto base = terrain::generate(settings, 128, 128);
        settings.show_slope_obstacles = true;
        const auto highlighted = terrain::generate(settings, 128, 128);
        settings.projection = 1;
        const auto flat = terrain::generate(settings, 128, 128);

        std::size_t blocked = 0;
        for (std::size_t i = 0; i < base.cells.size(); ++i) {
            const auto& cell = base.cells[i];
            const auto& shown = highlighted.cells[i];
            const auto& projected = flat.cells[i];
            check(shown.slope_obstacle == cell.slope_obstacle, "Display changed passability");
            check(shown.y == cell.y, "Display changed surface height");
            check(shown.color == (cell.slope_obstacle ? slope_mask : cell.color), "Mask mismatch");
            check(projected.slope_obstacle == cell.slope_obstacle, "Projection changed passability");
            check(projected.color == shown.color, "Projection changed the slope overlay");
            blocked += cell.slope_obstacle;
        }
        check(blocked > 0 && blocked < base.cells.size(), "Default region needs both slope classes");
    }

    void check_slope_at(float x, float z) {
        terrain::Settings settings;
        const float slope = finite_difference_slope(settings, x, z);
        check(slope > 0.001f, "Expected a measurable slope in test fixture");

        settings.offset_x = x;
        settings.offset_z = z;
        settings.steep_slope = 100.0f;
        const auto base = terrain::sample(settings, 0, 0).color;
        settings.steep_slope = 3 * slope;
        check(terrain::sample(settings, 0, 0).color == base, "Gentle slope changed its base color");
        settings.steep_slope = slope / 0.75f;
        const auto transition = terrain::sample(settings, 0, 0).color;
        const auto blue_channel = 0x0000FF00u;
        check(
            (base & blue_channel) < (transition & blue_channel) &&
            (transition & blue_channel) < (sky_blue & blue_channel),
            "Intermediate slope should blend asphalt and sky blue"
        );
        settings.steep_slope = 0.9f * slope;
        check(terrain::sample(settings, 0, 0).color == sky_blue, "Steep slope did not reach blue");

        settings.max_drivable_slope = 1.1f * slope;
        check(!terrain::sample(settings, 0, 0).slope_obstacle, "Gentle column was marked blocked");
        settings.max_drivable_slope = 0.9f * slope;
        check(terrain::sample(settings, 0, 0).slope_obstacle, "Steep column was marked drivable");

        const float height = height_at(settings, 0, 0);
        settings.slice += 0.001f;
        check(std::abs(height_at(settings, 0, 0) - height) < 0.03f, "Discontinuous slice");
    }
}

int main() {
    check_voxel_height_range();
    check_invalid_sampling();
    check_palette();
    check_obstacle_threshold();
    check_obstacle_colors();
    check_slice_period();
    check_world_units();
    check_world_coordinates();
    check_projection();
    for (float x : {-22.0f, -2.7f, 0.25f, 22.0f}) {
        for (float z : {-17.5f, 0.0f, 8.3f}) {
            check_slope_at(x, z);
        }
    }
    std::cout << "Perlin terrain checks passed\n";
}
