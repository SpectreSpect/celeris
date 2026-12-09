#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

#include "path_planner.h"
#include "planner_route.h"
#include "../renderer/scene_object.h"
#include "../voxel_grid_vulkan/terrain/perlin_terrain.h"

class Mesh;
class SlotPassInstance;
class VulkanEngine;

/*
    Poses and search results use local XZ coordinates. Each supplied origin is the
    absolute XZ position of that local frame, in metres. The overlay keeps its
    position when the renderer rebases. The borrowed line mesh and material must
    outlive the overlay and provide the specified number of material slots.
*/
class TerrainRouteOverlay final : public SceneObject {
public:
    static constexpr std::uint32_t material_slots = 7;

    struct Segment {
        glm::vec2 from;
        glm::vec2 to;
    };

    /*
        Endpoints are finite metre offsets on the planning plane, mapped to world
        X and Z. Their local voxel indices must fit in an int. Empty groups are
        hidden. Each segment follows the terrain surface along its supplied edge.
    */
    struct Geometry {
        std::vector<Segment> explored;
        std::vector<Segment> blocked;
        std::vector<Segment> guide;
        std::vector<Segment> forward;
        std::vector<Segment> reverse;
        std::vector<glm::vec2> waypoints;
        bool connect_waypoints = false;
    };

    TerrainRouteOverlay(
        VulkanEngine& engine,
        Mesh& line_quad,
        SlotPassInstance& line_material,
        glm::vec3 voxel_size = glm::vec3(1.0f));

    ~TerrainRouteOverlay() noexcept override;

    [[nodiscard]]
    static Mesh create_line_quad(VulkanEngine& engine);

    void set_terrain(const terrain::Settings& settings, glm::dvec2 render_origin);

    void set_start(std::optional<NonholonomicPos> pose, glm::dvec2 pose_origin);

    void set_goal(std::optional<NonholonomicPos> pose, glm::dvec2 pose_origin);

    void set_segments(Geometry segments, glm::dvec2 request_origin);

    /*
        Start a new search on the render thread, then supply each new trace edge
        once, in this request's local frame. The guide uses local voxel indices.
        Publishing the final result replaces all provisional geometry.
    */
    void begin_search(glm::dvec2 request_origin);

    void append_motion_trace(std::span<const TracedMotionSegment> new_segments);

    void set_guide_path(std::span<const glm::ivec3> path);

    // Positions supplied to the search in local metres, connected in Unimpended mode.
    void set_reference_waypoints(
        std::span<const NonholonomicPos> waypoints,
        ReferencePathMode mode = ReferencePathMode::unimpended);

    void set_result(
        const PathPlanner::PathPlannerResult& result,
        glm::dvec2 request_origin,
        ReferencePathMode mode = ReferencePathMode::unimpended);

    [[nodiscard]]
    Geometry geometry(
        const PathPlanner::PathPlannerResult& result,
        ReferencePathMode mode = ReferencePathMode::unimpended) const;

    [[nodiscard]]
    static Geometry geometry(std::span<const planning::PathPoint> route);

    void clear_result();

    void render(
        Renderer& renderer,
        VulkanCommandBuffer& command_buffer,
        const glm::mat4& world_transform) override;

private:
    struct State;
    std::unique_ptr<State> m_state;
};
