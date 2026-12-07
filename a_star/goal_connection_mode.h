#pragma once

enum class GoalConnectionMode {
    normal,
    // Permit a Reeds–Shepp connection only within the configured goal position and yaw tolerance.
    near_goal_only
};
