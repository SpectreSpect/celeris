#pragma once

enum class StateKeyMode {
    pose,
    pose_direction,
    pose_guide_index,
    pose_direction_guide_index
};

constexpr bool state_key_includes_guide_index(StateKeyMode mode) noexcept {
    return mode == StateKeyMode::pose_guide_index ||
        mode == StateKeyMode::pose_direction_guide_index;
}

constexpr bool state_key_includes_direction(StateKeyMode mode) noexcept {
    return mode == StateKeyMode::pose_direction ||
        mode == StateKeyMode::pose_direction_guide_index;
}
