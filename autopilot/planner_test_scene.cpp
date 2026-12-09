#include "planner_test_scene.h"

#include <algorithm>
#include <array>
#include <numbers>
#include <span>
#include <stdexcept>
#include <tuple>

namespace planner_test_scene {
    namespace {
        constexpr std::array basics{
            Choice{Preset::open_area, "Open area", "Check the straight route on clear ground."},
            Choice{Preset::wall_detour, "Wall detour", "Compare with the open-area route."},
            Choice{Preset::staggered_gates, "Staggered gates", "Follow two offset openings."}
        };

        constexpr std::array parking{
            Choice{Preset::garage_forward, "Drive into garage", "Line up and enter nose first."},
            Choice{Preset::garage_reverse, "Back into garage", "Back in and finish facing the exit."},
            Choice{Preset::parallel_parking, "Parallel parking", "Back between two parked vehicles."}
        };

        constexpr std::array maneuvers{
            Choice{Preset::reverse_bay, "Reverse out of bay", "Back out of a narrow dead end."},
            Choice{Preset::three_point_turn, "Confined U-turn", "Reverse heading in a narrow yard."}
        };

        constexpr std::array right_angle_turns{
            Choice{
                Preset::right_angle_standard,
                "Wide corner pocket",
                "Follow the L-shaped road with room to swing wide."
            },
            Choice{
                Preset::right_angle_tight,
                "Narrow corner pocket",
                "Take the same turn with less room on the outside."
            },
            Choice{
                Preset::right_angle_short_approach,
                "Short approach",
                "Enter the wide-pocket turn from 8 m closer."
            },
            Choice{
                Preset::guide_corner,
                "Guide comparison corner",
                "Compare search near a 90-degree heading change in an open yard."
            }
        };

        constexpr std::array checks{
            Choice{Preset::narrow_passage, "Narrow passage", "Line up for a long, narrow opening."},
            Choice{Preset::sealed_goal, "Sealed goal", "The goal is cut off. Expect no route."}
        };

        constexpr std::array chamber_detours{
            Choice{
                Preset::chamber_detour,
                "Opposite sides",
                "Start and finish outside the enclosure, facing the same way."
            },
            Choice{
                Preset::chamber_detour_other_end,
                "Around the other end",
                "Start toward the opposite end of the enclosure and finish facing back along it."
            },
            Choice{
                Preset::chamber_detour_perpendicular,
                "Perpendicular approach",
                "Start facing the long wall and finish facing away on the other side."
            },
            Choice{
                Preset::chamber_detour_offset,
                "Offset approach",
                "Start along the long wall and finish diagonally across from it."
            },
            Choice{
                Preset::chamber_corner,
                "Around one corner",
                "Turn around a corner and finish beside the short wall."
            },
            Choice{
                Preset::chamber_same_side,
                "Along the wall",
                "Drive straight along one side of the enclosure."
            },
            Choice{
                Preset::chamber_detour_heading_minus,
                "Headings -5 degrees",
                "Rotate both headings by -5 degrees at the original positions."
            }
        };

        constexpr std::array vertical_clearance{
            Choice{
                Preset::vertical_flat_open,
                "Flat floor, open corridor",
                "Drive through the open corridor on the reference floor."
            },
            Choice{
                Preset::vertical_flat_roof,
                "Flat floor, 3 m clearance",
                "Pass below a roof 3 m above the reference floor."
            },
            Choice{
                Preset::vertical_step_open,
                "Raised floor, open corridor",
                "Cross a 0.5 m platform with clear space above it."
            },
            Choice{
                Preset::vertical_step_roof,
                "Raised floor, 2.5 m clearance",
                "The platform reduces the clearance under the roof to 2.5 m."
            },
            Choice{
                Preset::vertical_roof_after_step,
                "Roof just past the platform",
                "The nose can reach the roof before the rear axle descends."
            },
            Choice{
                Preset::vertical_roof_after_descent,
                "Roof after descent",
                "The same roof starts far enough past the platform for the vehicle to descend."
            }
        };

        constexpr std::array catalog{
            Group{"Basics", basics},
            Group{"Parking", parking},
            Group{"Tight maneuvers", maneuvers},
            Group{"Right-angle turn", right_angle_turns},
            Group{"Planner checks", checks},
            Group{"Enclosure detour", chamber_detours},
            Group{"Vertical clearance", vertical_clearance}
        };

        // Half-open footprints in metres. Convert each edge once to an exact voxel boundary.
        consteval int grid_edge(float metres) {
            const int index = static_cast<int>(metres / voxel_size);
            if (index * voxel_size != metres) {
                throw std::invalid_argument("Wall edge must lie on the voxel grid");
            }
            return index;
        }

        struct Wall {
            int min_x;
            int min_z;
            int max_x;
            int max_z;

            consteval Wall(float x0, float z0, float x1, float z1)
                :   min_x(grid_edge(x0)),
                    min_z(grid_edge(z0)),
                    max_x(grid_edge(x1)),
                    max_z(grid_edge(z1))
            {}
        };

        constexpr std::array detour_walls{Wall{-1, -8, 0, 4}};

        constexpr std::array gate_walls{
            Wall{-27, -14, 28, -13},
            Wall{-27, 13, 28, 14},
            Wall{-27, -13, -26, 13},
            Wall{27, -13, 28, 13},
            Wall{-8, -13, -7, -9},
            Wall{-8, -1, -7, 13},
            Wall{7, -13, 8, 1},
            Wall{7, 9, 8, 13}
        };

        constexpr std::array bay_walls{
            Wall{-3, -5, -2, 11},
            Wall{2, -5, 3, 11},
            Wall{-3, 11, 3, 12}
        };

        constexpr std::array garage_walls{
            Wall{-4, 0, -3, 12},
            Wall{3, 0, 4, 12},
            Wall{-3, 11, 3, 12}
        };

        constexpr std::array parking_walls{
            Wall{-20, -3, 20, -2},
            Wall{-12, -2, -4.5f, 1.5f},
            Wall{8.5f, -2, 15, 1.5f}
        };

        // The enclosed width is 12.5 m. The standard van's turning diameter is 12.54 m.
        constexpr std::array turning_walls{
            Wall{-14, -7.5f, 14, -6.5f},
            Wall{-14, 6, 14, 7},
            Wall{-14, -6.5f, -13, 6},
            Wall{13, -6.5f, 14, 6}
        };

        constexpr std::array passage_walls{
            Wall{-7, -8, 8, -2.5f},
            Wall{-7, 2.5f, 8, 8}
        };

        constexpr std::array clearance_walls{
            Wall{-5, -7, 5, -3},
            Wall{-5, 3, 5, 7}
        };
        // Along the direct route, the rear axle reaches the platform before the nose
        // reaches the roof. Both ends of the route remain on the reference floor.
        constexpr Wall clearance_platform{-8, -3, 8, 3};
        constexpr Wall clearance_roof{-2, -3, 2, 3};
        constexpr Wall roof_after_step{8.5f, -3, 10.5f, 3};
        constexpr Wall roof_after_descent{14, -3, 16, 3};

        constexpr std::array chamber_walls{
            Wall{-13, -5, 14, -4},
            Wall{-13, 4, 14, 5},
            Wall{-13, -4, -12, 4},
            Wall{13, -4, 14, 4},
            Wall{-1, -4, 0, 4}
        };

        consteval auto right_angle_walls(float pocket_edge) {
            return std::array{
                Wall{-22, -10, -21, -4.5f},
                Wall{-22, -11, pocket_edge + 1, -10},
                Wall{pocket_edge, -10, pocket_edge + 1, 4.5f},
                Wall{8, 4.5f, pocket_edge + 1, 5.5f},
                Wall{8, 5.5f, 9, 22},
                Wall{2, 21, 8, 22},
                Wall{2, -4.5f, 3, 21},
                Wall{-22, -4.5f, 3, -3.5f}
            };
        }

        constexpr auto wide_corner = right_angle_walls(13);
        constexpr auto tight_corner = right_angle_walls(9.5f);

        constexpr std::array guide_corner_walls{
            Wall{-10, -8, 8, -7},
            Wall{9, -7, 10, 10},
            Wall{-11, 2, -7, 3},
            Wall{-8, 2, -7, 9}
        };

        struct Layout {
            Pose start;
            Pose goal;
            std::span<const Wall> walls;
            bool raised_floor = false;
            const Wall* roof = nullptr;
        };

        Layout vertical_clearance_layout(bool raised_floor, const Wall* roof = nullptr) {
            return {
                {{-20.75, 0.25}, 0.0f},
                {{20.75, 0.25}, 0.0f},
                clearance_walls,
                raised_floor,
                roof
            };
        }

        /*
            A forward-only reference for all three variants runs straight to (-0.25, -7.75).
            A quarter circle of radius 6.5 m around (-0.25, -1.25) brings the rear axle to
            (6.25, -1.25), heading +Z for the final straight.
        */
        Layout right_angle_layout(Preset preset) {
            const double start_x = preset == Preset::right_angle_short_approach ? -9.75 : -17.75;
            const auto& walls = preset == Preset::right_angle_tight ? tight_corner : wide_corner;
            return {
                {{start_x, -7.75}, 0.0f},
                {{6.25, 14.75}, std::numbers::pi_v<float> / 2},
                walls
            };
        }

        Layout layout(Preset preset) {
            constexpr Pose start{{-14.75, 0.25}, 0.0f};
            constexpr Pose goal{{15.25, 0.25}, 0.0f};
            constexpr float gate_heading = -std::numbers::pi_v<float> / 12;
            constexpr float bay_heading = std::numbers::pi_v<float> / 2;
            constexpr float negative_x_heading = std::numbers::pi_v<float>;
            constexpr float five_degrees = negative_x_heading / 36;
            constexpr Pose chamber_start{{3.25, 12.75}, negative_x_heading};
            constexpr Pose chamber_goal{{7.75, -14.25}, negative_x_heading};

            switch (preset) {
                case Preset::open_area:
                    return {start, goal, {}};
                case Preset::wall_detour:
                    return {start, goal, detour_walls};
                case Preset::staggered_gates:
                    return {
                        {{-20.75, 0.25}, gate_heading},
                        {{20.25, 0.25}, gate_heading},
                        gate_walls
                    };
                case Preset::reverse_bay:
                    return {
                        {{0.25, 4.25}, bay_heading},
                        {{0.25, -13.75}, bay_heading},
                        bay_walls
                    };
                case Preset::garage_forward:
                    return {
                        {{-5.75, -12.75}, std::numbers::pi_v<float> / 3},
                        {{0.25, 4.25}, bay_heading},
                        garage_walls
                    };
                case Preset::garage_reverse:
                    return {
                        {{6.25, -10.75}, -bay_heading / 2},
                        {{0.25, 8.25}, -bay_heading},
                        garage_walls
                    };
                case Preset::parallel_parking:
                    return {
                        {{18.25, 2.75}, 0.0f},
                        {{0.25, 0.25}, 0.0f},
                        parking_walls
                    };
                case Preset::three_point_turn:
                    return {
                        {{-1.75, -4.25}, 0.0f},
                        {{-1.75, -0.25}, std::numbers::pi_v<float>},
                        turning_walls
                    };
                case Preset::narrow_passage:
                    return {
                        {{-15.75, -1.25}, 0.0f},
                        {{15.75, 1.25}, 0.0f},
                        passage_walls
                    };
                case Preset::sealed_goal:
                    return {
                        {{-6.75, 0.25}, 0.0f},
                        {{6.25, 0.25}, 0.0f},
                        chamber_walls
                    };
                case Preset::chamber_detour:
                    return {chamber_start, chamber_goal, chamber_walls};
                case Preset::chamber_detour_other_end:
                    return {
                        {{-7.75, 11.75}, negative_x_heading},
                        {{-4.75, -10.25}, 0.0f},
                        chamber_walls
                    };
                case Preset::chamber_detour_perpendicular:
                    return {
                        {{-4.75, 15.25}, -bay_heading},
                        {{4.75, -12.75}, -bay_heading},
                        chamber_walls
                    };
                case Preset::chamber_detour_offset:
                    return {
                        {{-10.75, 12.25}, 0.0f},
                        {{9.25, -10.75}, -bay_heading / 2},
                        chamber_walls
                    };
                case Preset::chamber_corner:
                    return {
                        {{6.25, 13.25}, 0.0f},
                        {{20.25, -0.75}, -bay_heading},
                        chamber_walls
                    };
                case Preset::chamber_same_side:
                    return {
                        {{-10.75, 8.75}, 0.0f},
                        {{10.25, 8.75}, 0.0f},
                        chamber_walls
                    };
                case Preset::chamber_detour_heading_minus:
                    return {
                        {chamber_start.position, chamber_start.heading - five_degrees},
                        {chamber_goal.position, chamber_goal.heading - five_degrees},
                        chamber_walls
                    };
                case Preset::right_angle_standard:
                case Preset::right_angle_tight:
                case Preset::right_angle_short_approach:
                    return right_angle_layout(preset);
                case Preset::guide_corner:
                    return {
                        {{-7.75, -3.75}, 0.0f},
                        {{0.25, 4.25}, std::numbers::pi_v<float> / 2},
                        guide_corner_walls
                    };
                case Preset::vertical_flat_open:
                    return vertical_clearance_layout(false);
                case Preset::vertical_flat_roof:
                    return vertical_clearance_layout(false, &clearance_roof);
                case Preset::vertical_step_open:
                    return vertical_clearance_layout(true);
                case Preset::vertical_step_roof:
                    return vertical_clearance_layout(true, &clearance_roof);
                case Preset::vertical_roof_after_step:
                    return vertical_clearance_layout(true, &roof_after_step);
                case Preset::vertical_roof_after_descent:
                    return vertical_clearance_layout(true, &roof_after_descent);
            }
            throw std::invalid_argument("Unknown planner test scene");
        }

        auto column_key(const terrain::Pillar& pillar) {
            return std::tie(pillar.z, pillar.x, pillar.base, pillar.is_support, pillar.height);
        }

        void append_spans(
            std::vector<terrain::Pillar>& pillars,
            const Wall& footprint,
            int height,
            int base = 0,
            bool is_support = false)
        {
            for (int z = footprint.min_z; z < footprint.max_z; ++z) {
                for (int x = footprint.min_x; x < footprint.max_x; ++x) {
                    pillars.push_back({x, z, height, base, is_support});
                }
            }
        }

        std::vector<terrain::Pillar> make_pillars(const Layout& definition) {
            constexpr int wall_height = grid_edge(3.0f);
            std::vector<terrain::Pillar> pillars;
            for (const Wall& wall : definition.walls) {
                append_spans(pillars, wall, wall_height);
            }
            if (definition.raised_floor) {
                append_spans(pillars, clearance_platform, grid_edge(0.5f), 0, true);
            }
            if (definition.roof) {
                append_spans(pillars, *definition.roof, grid_edge(0.5f), grid_edge(3.0f));
            }

            std::ranges::sort(pillars, {}, column_key);
            const auto duplicates = std::ranges::unique(pillars);
            pillars.erase(duplicates.begin(), duplicates.end());
            return pillars;
        }
    }

    std::span<const Group> groups() {
        return catalog;
    }

    const Choice& choice(Preset preset) {
        for (const Group& group : catalog) {
            for (const Choice& item : group.scenes) {
                if (item.preset == preset) {
                    return item;
                }
            }
        }
        throw std::invalid_argument("Unknown planner test scene");
    }

    bool is_right_angle_turn(Preset preset) {
        const auto turn = std::ranges::find(right_angle_turns, preset, &Choice::preset);
        return turn != right_angle_turns.end();
    }

    bool is_vertical_clearance(Preset preset) {
        const auto choice = std::ranges::find(vertical_clearance, preset, &Choice::preset);
        return choice != vertical_clearance.end();
    }

    Scene make(Preset preset) {
        const auto definition = layout(preset);
        return {definition.start, definition.goal, make_pillars(definition)};
    }
}
