#pragma once

#include <cstdint>

namespace terrain {
    /*
        A solid span at absolute horizontal voxel coordinates (x, z). It occupies
        vertical indices [base, base + height). Both base and height are nonnegative.
        A support span extends the drivable ground from base zero. Other spans are
        obstacles, including obstacles above the ground. Spans in one column may
        overlap, with obstacles taking precedence.
    */
    struct Pillar {
        std::int64_t x;
        std::int64_t z;
        int height;
        int base = 0;
        bool is_support = false;

        [[nodiscard]]
        std::int64_t top() const noexcept {
            return static_cast<std::int64_t>(base) + height;
        }

        bool operator==(const Pillar&) const = default;
    };
}
