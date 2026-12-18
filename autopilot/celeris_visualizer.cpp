#include "celeris_visualizer.h"

#include <algorithm>
#include <cmath>
#include <glm/gtc/quaternion.hpp>
#include <imgui.h>

#include "celeris.h"
#include "gazelle_next.h"
#include "route_style.h"
#include "../managers/material_instance_manager.h"
#include "../managers/mesh_manager.h"
#include "../renderer/lines/dashed_polyline.h"
#include "../renderer/lines/point_spacing.h"

namespace {
    constexpr glm::vec4 prediction_color(1.0f, 0.56f, 0.015f, 1.0f);
    constexpr glm::vec4 travelled_color(0.01f, 0.92f, 0.57f, 1.0f);
    constexpr glm::vec4 event_color(1.0f, 0.055f, 0.35f, 1.0f);
    constexpr glm::vec4 selected_color(0.57f, 0.18f, 1.0f, 1.0f);
    constexpr glm::vec4 candidate_color(0.43f, 0.52f, 0.65f, 1.0f);

    void append_rollout(
        FrameLineLayer& layer,
        const celeris::local::Rollout& rollout,
        float height,
        glm::vec4 color)
    {
        std::optional<glm::vec3> previous;
        for (const auto& state : rollout.states) {
            const glm::vec3 point(state.position.x, height, state.position.y);
            if (previous && point != *previous) {
                layer.push_back({*previous, point, color});
            }
            previous = point;
        }
    }

    bool layer_control(const char* label, FrameLineLayer& layer, glm::vec4 color) {
        const auto srgb = glm::pow(glm::vec3(color), glm::vec3(1.0f / 2.2f));
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(srgb.r, srgb.g, srgb.b, 1.0f));
        const bool changed = ImGui::Checkbox(label, &layer.visible);
        ImGui::PopStyleColor();
        return changed;
    }

    bool intersects_body(glm::vec3 origin, glm::vec3 shaft, glm::vec3 half_size) {
        float enter = 0.0f;
        float exit = 1.0f;
        for (int axis = 0; axis < 3; ++axis) {
            if (std::abs(shaft[axis]) < 1e-6f) {
                if (std::abs(origin[axis]) > half_size[axis]) {
                    return false;
                }
                continue;
            }

            const float a = (-half_size[axis] - origin[axis]) / shaft[axis];
            const float b = (half_size[axis] - origin[axis]) / shaft[axis];
            enter = std::max(enter, std::min(a, b));
            exit = std::min(exit, std::max(a, b));
        }
        return enter <= exit;
    }

    void place_marker(
        Arrow& marker,
        const NonholonomicPos& pose,
        const GazelleNext& vehicle,
        const VehicleGeometry& geometry)
    {
        const glm::vec3 up(0, 1, 0);
        auto base = pose.pos + 0.45f * up;
        marker.transform.rotation = glm::angleAxis(-pose.theta, up);
        if (vehicle.visible) {
            const auto& body = vehicle.transform;
            const auto local = glm::inverse(body.rotation);
            const auto size = geometry.size;
            const auto half_size = 0.5f * glm::vec3(size.z, size.y, size.x) * glm::abs(body.scale);
            const auto shaft = marker.transform.rotation * (marker.length() * marker.direction());
            if (intersects_body(local * (base - body.position), local * shaft, half_size)) {
                const float roof = body.position.y + glm::dot(glm::abs(local * up), half_size);
                base.y = roof + 0.25f;
            }
        }
        marker.set_position(base);
    }

    glm::vec3 guide_position(glm::ivec3 cell, glm::vec3 voxel_size) {
        // A* stores the first free cell above the supporting surface.
        const glm::vec3 floor = (glm::vec3(cell) + glm::vec3(0.5f, 0, 0.5f)) * voxel_size;
        return floor + glm::vec3(0, 0.16f, 0);
    }
}

CelerisVisualizer::CelerisVisualizer(
    MeshManager& meshes,
    MaterialInstanceManager& materials,
    Celeris& celeris,
    GazelleNext& vehicle)
    :   m_celeris(celeris),
        m_vehicle(vehicle),
        m_start(route_style::make_marker(
            *celeris.engine(),
            meshes.line_quad,
            materials.line,
            route_style::start_color
        )),
        m_goal(route_style::make_marker(
            *celeris.engine(),
            meshes.line_quad,
            materials.line,
            route_style::goal_color
        )),
        m_guide(*celeris.engine(), meshes.line_quad, materials.line, 8.5f),
        m_reference(*celeris.engine(), meshes.line_quad, materials.line, 5.5f),
        m_route(*celeris.engine(), meshes.line_quad, materials.line, 3.5f),
        m_waypoints(*celeris.engine(), meshes.line_quad, materials.line, 9.0f),
        m_rollouts(*celeris.engine(), meshes.line_quad, materials.line, 1.0f),
        m_selected(*celeris.engine(), meshes.line_quad, materials.line, 4.5f),
        m_prediction(*celeris.engine(), meshes.line_quad, materials.line, 4.0f),
        m_travelled(*celeris.engine(), meshes.line_quad, materials.line, 4.0f),
        m_events(
            *celeris.engine(),
            meshes.line_quad,
            materials.line,
            7.0f,
            FrameLineLayer::PointShape::Circle
        ),
        m_point_map(*celeris.engine(), meshes, materials)
{
    m_guide.visible = false;
    m_reference.visible = false;
    m_rollouts.visible = false;
    m_point_map.set_color(glm::vec4(1.0f));

    add_child(m_point_map);
    add_child(m_guide);
    add_child(m_reference);
    add_child(m_route);
    add_child(m_waypoints);
    add_child(m_rollouts);
    add_child(m_selected);
    add_child(m_prediction);
    add_child(m_travelled);
    add_child(m_events);
    add_child(m_start);
    add_child(m_goal);
    add_child(m_vehicle);
}

CelerisVisualizer::~CelerisVisualizer() noexcept {
    if (m_vehicle.parent == this) {
        m_vehicle.parent = nullptr;
    }
}

glm::vec3 CelerisVisualizer::vehicle_position() const noexcept {
    return m_celeris.vehicle_transform().position;
}

void CelerisVisualizer::update(const glm::mat4& view_projection, glm::vec2 viewport) {
    m_vehicle.set_rear_axle_center_transform(m_celeris.vehicle_transform());
    m_vehicle.set_steering_angle(m_celeris.vehicle_steering_angle());
    update_markers();
    update_trajectory();
    update_rollouts();
    if (m_events.visible) {
        update_events(view_projection, viewport);
    }

    const auto generation = m_celeris.path_generation();
    if (generation != m_path_generation) {
        update_route();
        m_path_generation = generation;
    }
    m_waypoints.visible = m_reference.visible;

    auto& point_map = m_celeris.voxel_point_map();
    m_point_map.visible = m_show_point_map && point_map.map_point_count() != 0;
    if (m_point_map.visible) {
        m_point_map.set_instance_view(point_map.get_map_instance_view());
    }
}

void CelerisVisualizer::update_rollouts() {
    const auto& navigation = m_celeris.navigation();
    if (m_rollout_revision == navigation.revision()) {
        return;
    }

    const auto& plan = navigation.plan();
    const auto height = vehicle_position().y;
    m_selected.begin_update(0);
    m_rollouts.begin_update(0);
    for (const auto& candidate : plan.candidates) {
        if (&candidate == plan.best()) {
            append_rollout(m_selected, candidate, height + 0.05f, selected_color);
        } else if (m_rollouts.visible) {
            append_rollout(m_rollouts, candidate, height, candidate_color);
        }
    }
    m_rollout_revision = navigation.revision();
}

void CelerisVisualizer::update_trajectory() {
    const auto& trajectory = m_celeris.vehicle_trajectory();
    const auto revision = trajectory.revision();
    if (m_prediction.visible && revision != m_prediction_revision) {
        const auto points = trajectory.prediction();
        m_prediction.begin_update(points.size());
        append_dashed_polyline(points, 0.85f, 0.45f, prediction_color, m_prediction);
        m_prediction_revision = revision;
    }

    if (m_travelled.visible && revision != m_history_revision) {
        const auto& samples = trajectory.history();
        m_travelled.begin_update(samples.size());
        std::optional<glm::vec3> previous;
        for (const auto& sample : samples) {
            const auto point = sample.position;
            if (previous && *previous != point) {
                m_travelled.push_back({*previous, point, travelled_color});
            }
            previous = point;
        }
        m_history_revision = revision;
    }
}

void CelerisVisualizer::update_events(const glm::mat4& view_projection, glm::vec2 viewport) {
    const auto& samples = m_celeris.vehicle_trajectory().history();
    m_events.begin_update(samples.size());
    PointSpacing spacing(view_projection, viewport, m_event_spacing);
    for (const auto& sample : samples) {
        if (sample.applied_event && spacing.accept(sample.position)) {
            const auto marker = sample.position + glm::vec3(0, 0.02f, 0);
            m_events.push_back({marker, marker, event_color});
        }
    }
}

void CelerisVisualizer::update_markers() {
    m_start.visible = m_show_markers && m_celeris.has_start_position();
    if (m_start.visible) {
        place_marker(m_start, m_celeris.start_position(), m_vehicle, m_celeris.vehicle_geometry());
    }

    m_goal.visible = m_show_markers && m_celeris.has_goal_position();
    if (m_goal.visible) {
        place_marker(m_goal, m_celeris.goal_position(), m_vehicle, m_celeris.vehicle_geometry());
    }
}

void CelerisVisualizer::update_route() {
    const auto& result = m_celeris.path_result_snapshot();
    const auto& guide = result.plain_astar_path.path;
    m_guide.begin_update(guide.size());
    if (guide.size() > 1) {
        const auto voxel_size = m_celeris.voxel_size();
        auto previous = guide_position(guide.front(), voxel_size);
        for (std::size_t i = 1; i < guide.size(); ++i) {
            const auto next = guide_position(guide[i], voxel_size);
            m_guide.push_back({previous, next, route_style::guide_color});
            previous = next;
        }
    }

    const auto& reference = result.unimpended_path;
    m_reference.begin_update(reference.size());
    m_waypoints.begin_update(reference.size());
    const glm::vec3 reference_lift(0, 0.19f, 0);
    for (std::size_t i = 0; i < reference.size(); ++i) {
        const auto point = reference[i].pos + glm::vec3(0, 0.30f, 0);
        m_waypoints.push_back({point, point, route_style::waypoint_color});
        if (i > 0) {
            m_reference.push_back({
                reference[i - 1].pos + reference_lift,
                reference[i].pos + reference_lift,
                route_style::reference_color
            });
        }
    }

    const auto& route = result.nonholonomic_astar_path;
    m_route.begin_update(route.size());
    const glm::vec3 route_lift(0, 0.23f, 0);
    for (std::size_t i = 1; i < route.size(); ++i) {
        m_route.push_back({
            route[i - 1].pos + route_lift,
            route[i].pos + route_lift,
            route[i].dir < 0 ? route_style::reverse_color : route_style::forward_color
        });
    }
}

void CelerisVisualizer::display_debug_controls() {
    if (!ImGui::CollapsingHeader("Display")) {
        return;
    }

    ImGui::Checkbox("Gazelle NEXT", &m_vehicle.visible);
    ImGui::Checkbox("Start and goal arrows", &m_show_markers);
    ImGui::Checkbox("Global route", &m_route.visible);
    if (m_route.visible) {
        ImGui::TextColored(ImVec4(1.0f, 0.33f, 0.28f, 1.0f), "Forward");
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(0.32f, 0.58f, 1.0f, 1.0f), "Reverse");
    }
    ImGui::Checkbox("Grid A* path", &m_guide.visible);
    ImGui::Checkbox("Unimpeded path and waypoints", &m_reference.visible);
    ImGui::Checkbox("LiDAR point map", &m_show_point_map);

    ImGui::SeparatorText("Vehicle trajectory");
    layer_control("Selected rollout", m_selected, selected_color);
    if (layer_control("Other rollouts", m_rollouts, candidate_color)) {
        m_rollout_revision.reset();
    }
    layer_control("Predicted (dashed, 3 s)", m_prediction, prediction_color);
    layer_control("Travelled (solid)", m_travelled, travelled_color);
    layer_control("Event points", m_events, event_color);
    if (m_events.visible) {
        ImGui::SliderFloat("Min spacing", &m_event_spacing, 0.0f, 30.0f, "%.0f px");
        ImGui::SetItemTooltip("Set to 0 to draw every event timestamp, even if points overlap.");
    }
}
