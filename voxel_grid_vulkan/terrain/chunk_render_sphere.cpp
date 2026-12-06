#include "chunk_render_sphere.h"

#include <cmath>
#include <limits>
#include <stdexcept>

#include "../../math_utils.h"

namespace terrain {
    namespace {
        using glm::ivec3;
        using glm::vec3;
        using std::fma;

        #include "../../shaders/voxel_grid/chunk_render_distance.inc"

        ChunkBounds candidate_bounds(glm::vec3 camera, float radius, glm::vec3 chunk_size) {
            ChunkBounds bounds;
            for (int axis = 0; axis < 3; ++axis) {
                if (!std::isfinite(camera[axis]) ||
                    !std::isfinite(chunk_size[axis]) || chunk_size[axis] <= 0) {
                    throw std::invalid_argument("Invalid terrain camera position or chunk size");
                }

                const double centre = camera[axis];
                const double size = chunk_size[axis];
                // Round outwards; the shared shader predicate decides the inclusive boundary.
                const double first = std::floor((centre - radius) / size - 0.5);
                const double last = std::ceil((centre + radius) / size - 0.5);
                if (first < -math_utils::OFFSET || last >= math_utils::OFFSET) {
                    throw std::out_of_range("Render sphere exceeds packable chunk coordinates");
                }
                bounds.first[axis] = static_cast<int>(first);
                bounds.last[axis] = static_cast<int>(last);
            }
            return bounds;
        }

        void include_chunk(ChunkRenderSphere& sphere, glm::ivec3 position, uint32_t capacity) {
            if (sphere.count == capacity) {
                throw std::length_error("Render sphere exceeds the voxel grid's chunk capacity");
            }
            if (sphere.count == 0) {
                sphere.bounds = {position, position};
            } else {
                sphere.bounds.first = glm::min(sphere.bounds.first, position);
                sphere.bounds.last = glm::max(sphere.bounds.last, position);
            }
            ++sphere.count;
        }
    }

    glm::ivec3 ChunkBounds::extent() const noexcept {
        return glm::max(last - first + 1, glm::ivec3(0));
    }

    uint32_t ChunkBounds::volume() const noexcept {
        const auto size = extent();
        return static_cast<uint32_t>(size.x) * size.y * size.z;
    }

    bool ChunkBounds::same_columns(const ChunkBounds& other) const noexcept {
        return first.x == other.first.x && first.z == other.first.z &&
            last.x == other.last.x && last.z == other.last.z;
    }

    ChunkSphereChange select_render_sphere(
        glm::vec3 camera,
        float radius,
        glm::vec3 chunk_size,
        uint32_t capacity,
        const ChunkRenderSphere& previous)
    {
        if (!std::isfinite(radius) || radius < 0.0f) {
            throw std::invalid_argument("Render distance must be finite and nonnegative");
        }
        if (previous.camera == camera && previous.radius == radius) {
            return {previous, false, previous.count != 0};
        }

        const auto bounds = candidate_bounds(camera, radius, chunk_size);
        const auto size = bounds.extent();
        const int64_t candidates = static_cast<int64_t>(size.x) * size.y;
        if (candidates > std::numeric_limits<int>::max() / size.z) {
            throw std::length_error("Render sphere exceeds chunk dispatch coordinates");
        }

        ChunkRenderSphere next{camera, radius};
        uint32_t overlap_count = 0;
        for (int z = bounds.first.z; z <= bounds.last.z; ++z) {
            for (int y = bounds.first.y; y <= bounds.last.y; ++y) {
                for (int x = bounds.first.x; x <= bounds.last.x; ++x) {
                    const glm::ivec3 position(x, y, z);
                    const auto centre = chunk_center_metres(position, chunk_size);
                    if (within_render_distance(centre, camera, radius)) {
                        include_chunk(next, position, capacity);
                        if (within_render_distance(centre, previous.camera, previous.radius)) {
                            ++overlap_count;
                        }
                    }
                }
            }
        }

        const bool changed = overlap_count != previous.count || overlap_count != next.count;
        return {next, changed, overlap_count != 0};
    }
}
