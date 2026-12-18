#pragma once

#include <cstdint>
#include <optional>

#include "arrow.h"
#include "../renderer/lines/frame_line_layer.h"
#include "../renderer/point_cloud/point_cloud.h"
#include "../renderer/scene_object.h"

class Celeris;
class GazelleNext;
class MaterialInstanceManager;
class MeshManager;

/*
    The autopilot, its Gazelle and the renderer resources outlive this view.
    Call update on the render thread after Celeris has published the current pose
    and global route, before drawing the scene.
*/
class CelerisVisualizer final : public SceneObject {
public:
    CelerisVisualizer(
        MeshManager& meshes,
        MaterialInstanceManager& materials,
        Celeris& celeris,
        GazelleNext& vehicle);

    ~CelerisVisualizer() noexcept override;

    void update(const glm::mat4& view_projection, glm::vec2 viewport);

    void display_debug_controls();

    [[nodiscard]]
    glm::vec3 vehicle_position() const noexcept;

private:
    void update_markers();

    void update_route();

    void update_rollouts();

    void update_trajectory();

    void update_events(const glm::mat4& view_projection, glm::vec2 viewport);

    Celeris& m_celeris;
    GazelleNext& m_vehicle;
    Arrow m_start;
    Arrow m_goal;
    FrameLineLayer m_guide;
    FrameLineLayer m_reference;
    FrameLineLayer m_route;
    FrameLineLayer m_waypoints;
    FrameLineLayer m_rollouts;
    FrameLineLayer m_selected;
    FrameLineLayer m_prediction;
    FrameLineLayer m_travelled;
    FrameLineLayer m_events;
    PointCloud m_point_map;
    std::optional<std::uint64_t> m_path_generation;
    std::optional<std::uint64_t> m_rollout_revision;
    std::optional<std::uint64_t> m_prediction_revision;
    std::optional<std::uint64_t> m_history_revision;
    float m_event_spacing = 13.0f;
    bool m_show_markers = true;
    bool m_show_point_map = false;
};
