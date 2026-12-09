#pragma once

// Selects which points of the plain A* path seed the nonholonomic search guide.
// The none mode keeps the grid reachability check and uses distance to the goal.
enum class ReferencePathMode {
    unimpended,
    raw_a_star,
    none
};
