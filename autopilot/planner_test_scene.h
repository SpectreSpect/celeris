#pragma once

#include <span>
#include <vector>

#include <glm/vec2.hpp>

#include "../voxel_grid_vulkan/terrain/flat_terrain.h"

namespace planner_test_scene {
    enum class Preset {
        open_area,
        wall_detour,
        staggered_gates,
        reverse_bay,
        garage_forward,
        garage_reverse,
        parallel_parking,
        three_point_turn,
        narrow_passage,
        sealed_goal,
        right_angle_standard,
        right_angle_tight,
        right_angle_short_approach,
        guide_corner,
        chamber_detour,
        chamber_detour_other_end,
        chamber_detour_perpendicular,
        chamber_detour_offset,
        chamber_corner,
        chamber_same_side,
        chamber_detour_heading_minus,
        vertical_flat_open,
        vertical_flat_roof,
        vertical_step_open,
        vertical_step_roof,
        vertical_roof_after_step,
        vertical_roof_after_descent
    };

    inline constexpr float voxel_size = 0.5f;

    struct Choice {
        Preset preset;
        const char* name;
        const char* purpose;
    };

    struct Group {
        const char* name;
        std::span<const Choice> scenes;
    };

    [[nodiscard]]
    std::span<const Group> groups();

    [[nodiscard]]
    const Choice& choice(Preset preset);

    [[nodiscard]]
    bool is_right_angle_turn(Preset preset);

    [[nodiscard]]
    bool is_vertical_clearance(Preset preset);

    struct Pose {
        glm::dvec2 position; // Absolute X/Z in metres at the rear axle.
        float heading; // Radians from +X towards +Z.
    };

    struct Scene {
        Pose start;
        Pose goal;
        std::vector<terrain::Pillar> pillars;
    };

    /*
        Return fresh editable data for the preset on a Y=0 base surface.
        Span coordinates are in 0.5 m voxels. A column can contain several
        spans, for example a raised support surface and a roof above it.
    */
    [[nodiscard]]
    Scene make(Preset preset);
}
