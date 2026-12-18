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

    void update();

    void display_debug_controls();

    [[nodiscard]]
    glm::vec3 vehicle_position() const noexcept;

private:
    void update_markers();

    void update_route();

    Celeris& m_celeris;
    GazelleNext& m_vehicle;
    Arrow m_start;
    Arrow m_goal;
    FrameLineLayer m_guide;
    FrameLineLayer m_reference;
    FrameLineLayer m_route;
    FrameLineLayer m_waypoints;
    PointCloud m_point_map;
    std::optional<std::uint64_t> m_path_generation;
    bool m_show_markers = true;
    bool m_show_point_map = false;
};
