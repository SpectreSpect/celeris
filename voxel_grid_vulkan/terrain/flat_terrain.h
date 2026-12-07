#pragma once

#include <cstdint>

namespace terrain {
    // Absolute horizontal voxel indices. The pillar occupies vertical indices [0, height).
    struct Pillar {
        std::int64_t x;
        std::int64_t z;
        int height;

        bool operator==(const Pillar&) const = default;
    };
}
