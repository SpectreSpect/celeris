#pragma once

#include <cstdint>

#include <glm/glm.hpp>

namespace terrain {
    struct ChunkBounds {
        glm::ivec3 first{1};
        glm::ivec3 last{0};

        [[nodiscard]]
        glm::ivec3 extent() const noexcept;

        [[nodiscard]]
        uint32_t volume() const noexcept;

        [[nodiscard]]
        bool same_columns(const ChunkBounds& other) const noexcept;
    };

    struct ChunkRenderSphere {
        glm::vec3 camera{0.0f};
        float radius = -1.0f;
        ChunkBounds bounds;
        uint32_t count = 0;
    };

    struct ChunkSphereChange {
        ChunkRenderSphere next;
        bool membership_changed;
        bool has_overlap;
    };

    /*
        Select chunk centres inside the drawing radius in metres. Only membership
        determines whether residency changes, including when the camera moves
        within one chunk. A negative radius in previous denotes the empty set.
    */
    [[nodiscard]]
    ChunkSphereChange select_render_sphere(
        glm::vec3 camera,
        float radius,
        glm::vec3 chunk_size,
        uint32_t capacity,
        const ChunkRenderSphere& previous);
}
