#include "celeris_user_controller.h"

#include <algorithm>
#include <array>
#include <cinttypes>
#include <exception>

#include <glm/gtc/quaternion.hpp>
#include <glm/trigonometric.hpp>
#include <imgui.h>

#include "../a_star/a_star_structures.h"
#include "../camera/camera.h"
#include "../camera/controllers/fps_camera_controller.h"
#include "../voxel_grid_vulkan/voxel_grid.h"
#include "celeris.h"
#include "celeris_visualizer.h"

namespace {
    using Color = std::array<float, 4>;

    Color unpack_color(uint32_t value) {
        Color color;
        for (auto channel = color.rbegin(); channel != color.rend(); ++channel) {
            *channel = static_cast<float>(value & 0xFFu) / 255.0f;
            value >>= 8;
        }
        return color;
    }

    uint32_t pack_color(const Color& color) {
        uint32_t value = 0;
        for (float channel : color) {
            const float normalized = std::clamp(channel, 0.0f, 1.0f);
            value = (value << 8) | static_cast<uint32_t>(normalized * 255.0f + 0.5f);
        }
        return value;
    }

    glm::uvec3 negative_extents(const VoxelGrid::VoxelGridParams& params) {
        return {
            params.negative_x_inflation_size,
            params.negative_y_inflation_size,
            params.negative_z_inflation_size
        };
    }

    glm::uvec3 positive_extents(const VoxelGrid::VoxelGridParams& params) {
        return {
            params.positive_x_inflation_size,
            params.positive_y_inflation_size,
            params.positive_z_inflation_size
        };
    }
}

CelerisUserController::CelerisUserController(Celeris& celeris, CelerisVisualizer& visualizer)
    :   m_celeris(celeris),
        m_visualizer(visualizer),
        m_negative_inflation(negative_extents(celeris.voxel_grid()->params())),
        m_positive_inflation(positive_extents(celeris.voxel_grid()->params()))
{}

void CelerisUserController::update(const Camera& camera, FPSCameraController& flight) {
    handle_shortcuts(camera, flight);

    const float max_height = std::max(100.0f, ImGui::GetIO().DisplaySize.y - 36.0f);
    ImGui::SetNextWindowPos({18.0f, 18.0f}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSizeConstraints({320.0f, 0.0f}, {320.0f, max_height});
    if (ImGui::Begin("Celeris", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        draw_telemetry();
        draw_camera(camera, flight);
        draw_planning(camera);
        draw_local_planner();
        draw_voxel_controls();
        draw_maps();
        m_visualizer.display_debug_controls();
    }
    ImGui::End();
}

void CelerisUserController::handle_shortcuts(const Camera& camera, FPSCameraController& flight) {
    if (ImGui::IsKeyPressed(ImGuiKey_5, false) && m_celeris.navigation().driving()) {
        m_celeris.navigation().stop();
    }
    const auto& io = ImGui::GetIO();
    if (io.WantTextInput || ImGui::IsAnyItemActive()) {
        return;
    }

    if (ImGui::IsKeyPressed(ImGuiKey_F, false)) {
        enable_flight(camera, flight);
    } else if (ImGui::IsKeyPressed(ImGuiKey_R, false)) {
        m_camera_mode = CameraControllerMode::ThirdPerson;
    }

    if (m_celeris.path_planning_busy()) {
        return;
    }

    if (ImGui::IsKeyPressed(ImGuiKey_1, false)) {
        place_marker(Marker::Start, camera);
    } else if (ImGui::IsKeyPressed(ImGuiKey_2, false)) {
        place_marker(Marker::Goal, camera);
    } else if (ImGui::IsKeyPressed(ImGuiKey_3, false)) {
        build_path();
    } else if (ImGui::IsKeyPressed(ImGuiKey_4, false)) {
        start_at_vehicle();
    }
}

void CelerisUserController::draw_local_planner() {
    auto& navigation = m_celeris.navigation();
    if (navigation.driving() && ImGui::Button("Stop Webots (5)")) {
        navigation.stop();
    }
    if (!ImGui::CollapsingHeader("Local planner", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }
    if (!navigation.driving()) {
        ImGui::BeginDisabled(!navigation.ready());
        if (ImGui::Button("Drive in Webots")) {
            navigation.drive();
        }
        ImGui::EndDisabled();
    }
    ImGui::TextWrapped("%s", navigation.message());
    const auto& plan = navigation.plan();
    if (!plan.candidates.empty()) {
        ImGui::Text(
            "%s  |  Leg %zu  |  %.2f m to stop",
            plan.direction > 0 ? "Forward" : "Reverse",
            plan.leg + 1,
            plan.remaining
        );
        if (const auto* best = plan.best()) {
            const auto& next = best->states[1];
            ImGui::Text("Speed target  %.2f m/s", plan.target_speed);
            ImGui::Text(
                "a %.2f m/s^2  wheel %.1f deg",
                next.forward_acceleration,
                glm::degrees(plan.target_steering)
            );
        }
        if (ImGui::TreeNode("Potential field")) {
            ImGui::Text("Lateral offset  %.2f m", plan.distance);
            ImGui::Text("Groove radius   %.2f m", plan.radius);
            ImGui::Text("Required brake  %.2f m/s^2", plan.required_braking);
            ImGui::Text("Candidates      %zu", plan.candidates.size());
            if (const auto* best = plan.best()) {
                ImGui::Text("Field loss      %.4f", best->loss);
            }
            ImGui::TreePop();
        }
    }
}

void CelerisUserController::enable_flight(const Camera& camera, FPSCameraController& flight) {
    if (m_camera_mode != CameraControllerMode::FPS) {
        flight.look_in_direction(camera.front);
        m_camera_mode = CameraControllerMode::FPS;
    }
}

void CelerisUserController::draw_camera(const Camera& camera, FPSCameraController& flight) {
    ImGui::SeparatorText("Camera");
    const bool flying = m_camera_mode == CameraControllerMode::FPS;
    if (ImGui::RadioButton("Free flight (F)", flying)) {
        enable_flight(camera, flight);
    }
    ImGui::SameLine();
    if (ImGui::RadioButton("Follow Gazelle (R)", !flying)) {
        m_camera_mode = CameraControllerMode::ThirdPerson;
    }

    if (m_camera_mode == CameraControllerMode::FPS) {
        ImGui::TextDisabled("Click to fly, Esc for menu. WASD to move.");
        ImGui::TextDisabled("Space / Ctrl up and down, Shift faster.");
    } else {
        ImGui::TextDisabled("Click to orbit, wheel to zoom, Esc for menu.");
    }
}

void CelerisUserController::draw_telemetry() const {
    ImGui::Text(
        "LiDAR %u   IMU %u   %.0f FPS",
        m_celeris.received_scan_count(),
        m_celeris.processed_imu_count(),
        ImGui::GetIO().Framerate
    );

    if (m_celeris.has_vehicle_pose()) {
        ImGui::Text(
            "Speed %.2f m/s    Steering %.1f deg",
            m_celeris.vehicle_speed(),
            glm::degrees(m_celeris.vehicle_steering_angle())
        );
    } else if (m_celeris.using_saved_map()) {
        ImGui::TextDisabled("Saved map. Vehicle shown at origin.");
    } else {
        ImGui::TextDisabled("Waiting for vehicle pose");
    }

    if (ImGui::TreeNode("Hybrid dynamics")) {
        const auto& position = m_celeris.vehicle_transform().position;
        ImGui::Text("X %.2f   Y %.2f   Z %.2f m", position.x, position.y, position.z);
        ImGui::Text("Integration steps  %" PRIu64, m_celeris.dynamics_steps());
        ImGui::Text("Pose corrections   %" PRIu64, m_celeris.pose_corrections());
        ImGui::TreePop();
    }
}

void CelerisUserController::draw_planning(const Camera& camera) {
    ImGui::SeparatorText("Global path");
    const bool mapped = m_celeris.voxel_point_map().map_point_count() != 0;
    if (mapped) {
        ImGui::TextWrapped("Fly above the road and look along the desired heading.");
    } else {
        ImGui::TextWrapped("Waiting for LiDAR. You can also load a saved map below.");
    }

    ImGui::BeginDisabled(m_celeris.path_planning_busy());
    ImGui::BeginDisabled(!mapped);
    if (ImGui::Button("Set start (1)")) {
        place_marker(Marker::Start, camera);
    }
    ImGui::SameLine();
    if (ImGui::Button("Set goal (2)")) {
        place_marker(Marker::Goal, camera);
    }

    ImGui::EndDisabled();

    ImGui::BeginDisabled(!m_celeris.has_vehicle_pose() || m_celeris.using_saved_map());
    if (ImGui::Button("Start at Gazelle (4)")) {
        start_at_vehicle();
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    const bool ready = mapped && m_celeris.has_start_position() && m_celeris.has_goal_position();
    ImGui::BeginDisabled(!ready);
    if (ImGui::Button("Build path (3)")) {
        build_path();
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();

    if (m_start_on_unmapped_ground && m_celeris.has_start_position()) {
        ImGui::TextWrapped("Start estimated from wheel position. Ground unconfirmed by LiDAR.");
    }
    if (!m_marker_error.empty()) {
        ImGui::TextWrapped("%s", m_marker_error.c_str());
    } else if (mapped) {
        ImGui::TextWrapped("%s", m_celeris.path_status());
    }

    if (m_celeris.has_planned_path()) {
        const auto& result = m_celeris.path_result_snapshot();
        ImGui::Text(
            "%.1f ms   %" PRIu64 " expansions",
            result.total_time_ms,
            result.expanded_states
        );
    }
}

void CelerisUserController::place_marker(Marker marker, const Camera& camera) {
    if (!m_celeris.voxel_point_map().map_point_count()) {
        return;
    }

    NonholonomicPos pose;
    if (!NonholonomicPos::from_camera(camera, pose)) {
        m_marker_error = "Look along the road to define a heading.";
        return;
    }
    if (!m_celeris.adjust_to_ground(pose.pos, 500, 500, -1, false)) {
        m_marker_error = "No mapped ground here. Move above a mapped road.";
        return;
    }

    m_marker_error.clear();
    if (marker == Marker::Goal) {
        m_celeris.set_goal(pose);
    } else {
        m_start_on_unmapped_ground = false;
        m_celeris.set_start(pose);
    }
}

void CelerisUserController::start_at_vehicle() {
    if (!m_celeris.has_vehicle_pose() || m_celeris.using_saved_map()) {
        m_marker_error = "Start at Gazelle requires a live map and vehicle pose.";
        return;
    }

    const auto& axle = m_celeris.vehicle_transform();
    auto pose = NonholonomicPos::from_transform(axle);
    const glm::vec3 wheel_contact(0, -m_celeris.wheel_radius(), 0);
    pose.pos += glm::normalize(axle.rotation) * wheel_contact;

    // The lidar can miss the road under the vehicle. Only snap to nearby measured ground.
    auto measured = pose.pos;
    m_start_on_unmapped_ground = !m_celeris.adjust_to_ground(measured, 1, 1, 1, false);
    if (!m_start_on_unmapped_ground) {
        pose.pos = measured;
    }
    m_marker_error.clear();
    m_celeris.set_start(pose);
}

void CelerisUserController::build_path() {
    if (m_celeris.has_start_position() && m_celeris.has_goal_position()) {
        m_marker_error.clear();
        m_celeris.request_path_replan();
    }
}

void CelerisUserController::draw_voxel_controls() {
    if (!ImGui::CollapsingHeader("Voxel grid", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }

    auto& grid = *m_celeris.voxel_grid();
    const auto& params = grid.params();
    ImGui::Checkbox("Show voxels", &grid.visible);
    ImGui::SameLine();
    bool inflated = params.display_inflated_voxels != 0;
    bool changed = ImGui::Checkbox("Show inflation", &inflated);
    ImGui::SetItemTooltip("Display only. Collision checks stay enabled.");

    Color obstacles = unpack_color(params.inflated_voxel_color);
    Color steep = unpack_color(params.inflated_curvature_limit_exceeded_voxel_color);
    if (ImGui::TreeNode("Voxel settings")) {
        float distance = params.render_distance;
        ImGui::SetNextItemWidth(135.0f);
        if (ImGui::SliderFloat("View distance", &distance, 5.0f, 500.0f, "%.0f m")) {
            grid.set_render_distance(distance);
        }

        constexpr auto flags = ImGuiColorEditFlags_NoInputs | ImGuiColorEditFlags_NoAlpha;
        changed |= ImGui::ColorEdit4("Inflated obstacles", obstacles.data(), flags);
        changed |= ImGui::ColorEdit4("Inflated steep slopes", steep.data(), flags);

        const auto& size = params.voxel_size;
        ImGui::Text("Voxel size  %.2f x %.2f x %.2f m", size.x, size.y, size.z);
        draw_inflation_controls();
        ImGui::TreePop();
    }

    if (changed) {
        grid.set_inflated_voxel_debug_display(
            inflated ? 1u : 0u,
            pack_color(obstacles),
            pack_color(steep),
            params.negative_x_inflation_size,
            params.positive_x_inflation_size,
            params.negative_y_inflation_size,
            params.positive_y_inflation_size,
            params.negative_z_inflation_size,
            params.positive_z_inflation_size
        );
    }
}

void CelerisUserController::draw_inflation_controls() {
    if (!ImGui::TreeNode("Inflation extents")) {
        return;
    }

    ImGui::TextWrapped("Affects collision checks. Apply rebuilds the grid from the point map.");
    const auto& params = m_celeris.voxel_grid()->params();
    const glm::ivec3 negative = negative_extents(params);
    const glm::ivec3 positive = positive_extents(params);
    ImGui::TextDisabled("Axis     Negative     Positive");
    constexpr const char* axes[] = {"X", "Y", "Z"};
    for (int i = 0; i < 3; ++i) {
        ImGui::PushID(i);
        ImGui::TextUnformatted(axes[i]);
        ImGui::SameLine(45);
        ImGui::SetNextItemWidth(92);
        const int limit = static_cast<int>(params.chunk_size[i]);
        constexpr auto flags = ImGuiSliderFlags_AlwaysClamp;
        ImGui::SliderInt("##minus", &m_negative_inflation[i], 0, limit, "%d", flags);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(92);
        ImGui::SliderInt("##plus", &m_positive_inflation[i], 0, limit, "%d", flags);
        ImGui::PopID();
    }

    if (ImGui::Button("Gazelle defaults")) {
        const auto size = Footprint::inflation_for(
            m_celeris.vehicle_geometry(),
            m_celeris.voxel_size()
        );
        m_negative_inflation = {size.horizontal, size.vertical, size.horizontal};
        m_positive_inflation = {size.horizontal, 0, size.horizontal};
    }
    ImGui::SameLine();
    const bool unchanged = negative == m_negative_inflation && positive == m_positive_inflation;
    ImGui::BeginDisabled(unchanged || m_celeris.path_planning_busy());
    if (ImGui::Button("Apply and rebuild")) {
        m_celeris.rebuild_inflation(m_negative_inflation, m_positive_inflation);
    }
    ImGui::EndDisabled();
    ImGui::TreePop();
}

void CelerisUserController::draw_maps() {
    if (!ImGui::CollapsingHeader("Maps", ImGuiTreeNodeFlags_DefaultOpen)) {
        return;
    }

    const uint32_t points = m_celeris.voxel_point_map().map_point_count();
    ImGui::BeginDisabled(m_celeris.path_planning_busy());
    if (m_celeris.using_saved_map()) {
        ImGui::Text("Saved map   %u points", points);
        ImGui::TextDisabled("Live map updates paused");
        if (ImGui::Button("Resume live map")) {
            m_celeris.resume_live_map();
            m_map_status.clear();
            m_marker_error.clear();
            m_start_on_unmapped_ground = false;
        }
    } else {
        ImGui::Text("Live map   %u points", points);
    }

    ImGui::SetNextItemWidth(-1.0f);
    if (ImGui::BeginCombo("##maps", "Load saved map...")) {
        if (ImGui::IsWindowAppearing()) {
            refresh_saved_maps();
        }
        if (m_saved_maps.empty()) {
            ImGui::TextDisabled("No saved maps found");
        }
        for (const auto& file : m_saved_maps) {
            if (ImGui::Selectable(file.filename().string().c_str())) {
                load_map(file);
            }
        }
        ImGui::EndCombo();
    }

    ImGui::BeginDisabled(!m_celeris.voxel_point_map().map_point_count());
    ImGui::SetNextItemWidth(175.0f);
    ImGui::InputText("##file", m_map_name, sizeof(m_map_name));
    ImGui::SameLine();
    if (ImGui::Button("Save map")) {
        save_map();
    }
    ImGui::EndDisabled();
    ImGui::EndDisabled();

    if (!m_map_status.empty()) {
        ImGui::TextWrapped("%s", m_map_status.c_str());
    }
}

void CelerisUserController::refresh_saved_maps() {
    m_saved_maps.clear();
    try {
        const auto directory = Celeris::saved_maps_directory();
        if (!std::filesystem::exists(directory)) {
            return;
        }

        for (const auto& file : std::filesystem::directory_iterator(directory)) {
            if (file.is_regular_file() && file.path().extension() == ".vpm") {
                m_saved_maps.push_back(file.path());
            }
        }
        std::sort(m_saved_maps.begin(), m_saved_maps.end());
    } catch (const std::filesystem::filesystem_error& error) {
        m_map_status = error.what();
    }
}

void CelerisUserController::load_map(const std::filesystem::path& file) {
    try {
        m_celeris.load_map(file);
        m_marker_error.clear();
        m_start_on_unmapped_ground = false;
        m_map_status = "Loaded " + file.filename().string();
    } catch (const std::exception& error) {
        m_map_status = error.what();
    }
}

void CelerisUserController::save_map() {
    try {
        std::filesystem::path file(m_map_name);
        if (file.empty() || file.has_parent_path() || file == "." || file == "..") {
            m_map_status = "Enter a file name without a directory.";
            return;
        }
        if (file.extension() != ".vpm") {
            file += ".vpm";
        }

        const auto destination = Celeris::saved_maps_directory() / file;
        if (std::filesystem::exists(destination)) {
            m_map_status = "Map already exists. Use a different name.";
            return;
        }
        m_celeris.save_map(destination);
        m_map_status = "Saved " + file.string();
    } catch (const std::exception& error) {
        m_map_status = error.what();
    }
}
