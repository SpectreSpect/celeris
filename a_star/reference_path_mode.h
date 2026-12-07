#pragma once

// Selects which points of the plain A* path seed the nonholonomic search guide.
enum class ReferencePathMode {
    unimpended,
    raw_a_star
};
