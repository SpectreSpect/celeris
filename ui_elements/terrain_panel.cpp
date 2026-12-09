#include "terrain_panel.h"

#include <cmath>

#include <imgui.h>

namespace {
    constexpr float slice_period = static_cast<float>(terrain::noise_period);
    constexpr auto clamp = ImGuiSliderFlags_AlwaysClamp;

    void length_slider(const char* label, float& value, float low, float high) {
        ImGui::SliderFloat(label, &value, low, high, "%.1f m", clamp);
    }

    void draw_scene_group(
        const planner_test_scene::Group& group,
        std::optional<planner_test_scene::Preset> scene,
        TerrainPanel::PlanningActions& actions)
    {
        if (!ImGui::BeginMenu(group.name)) {
            return;
        }
        for (const auto& choice : group.scenes) {
            const bool selected = choice.preset == scene;
            if (ImGui::MenuItem(choice.name, nullptr, selected) && !selected) {
                actions.scene_change = TerrainPanel::SceneChange{choice.preset};
            }
            ImGui::SetItemTooltip("%s", choice.purpose);
        }
        ImGui::EndMenu();
    }

    void draw_scene_picker(
        std::optional<planner_test_scene::Preset> scene,
        bool busy,
        TerrainPanel::PlanningActions& actions)
    {
        constexpr auto perlin = "Perlin terrain";
        const auto* active = scene ? &planner_test_scene::choice(*scene) : nullptr;
        ImGui::BeginDisabled(busy);
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::BeginCombo("##Scene", active ? active->name : perlin)) {
            if (ImGui::MenuItem(perlin, nullptr, !scene) && scene) {
                actions.scene_change = TerrainPanel::SceneChange{std::nullopt};
            }
            ImGui::Separator();
            for (const auto& group : planner_test_scene::groups()) {
                draw_scene_group(group, scene, actions);
            }
            ImGui::EndCombo();
        }
        ImGui::EndDisabled();
        const char* purpose = active ? active->purpose : "Explore hills and adjust the slope limit.";
        ImGui::TextWrapped("%s", purpose);
    }

    void draw_field_controls(terrain::Settings& settings) {
        ImGui::SeparatorText("Height field");
        length_slider("Height", settings.amplitude, 0, 20);
        length_slider("Scale", settings.scale, 8, 80);
        ImGui::SetItemTooltip("Horizontal width of one noise cell.");
        length_slider("Offset X", settings.offset_x, -128, 128);
        length_slider("Offset Z", settings.offset_z, -128, 128);

        ImGui::SeparatorText("Slope color");
        ImGui::SliderFloat("Full blue", &settings.steep_slope, 0.1f, 2.0f, "%.2f", clamp);
        ImGui::SetItemTooltip("Blue starts at half this slope and reaches full strength here.");
        ImGui::TextDisabled("Slope in metres of rise per metre.");
    }

    void draw_projection_controls(terrain::Settings& settings) {
        ImGui::SeparatorText("Projection");
        float percent = settings.projection * 100.0f;
        if (ImGui::SliderFloat("Flatten", &percent, 0, 100, "%.0f%%", clamp)) {
            settings.projection = percent / 100.0f;
        }
        ImGui::SetItemTooltip("0%% keeps the relief. At 100%% the surface lies on the XZ plane.");
    }

    TerrainPanel::PlanningActions planning_shortcuts(
        const TerrainPanel::PlanningState& state,
        std::optional<int> pillar_height)
    {
        if (state.busy || ImGui::GetIO().WantTextInput) {
            return {};
        }

        TerrainPanel::PlanningActions actions{
            .set_start = ImGui::IsKeyPressed(ImGuiKey_1, false),
            .set_goal = ImGui::IsKeyPressed(ImGuiKey_2, false),
            .build_path = state.has_start && state.has_goal &&
                ImGui::IsKeyPressed(ImGuiKey_3, false)
        };
        if (pillar_height && ImGui::IsKeyPressed(ImGuiKey_4, false)) {
            actions.pillar_height = pillar_height;
        }
        return actions;
    }

    void draw_route_legend(TerrainPlanner planner) {
        if (planner == TerrainPlanner::voxnav) {
            ImGui::TextDisabled("Black  Visited");
            ImGui::SetItemTooltip("Incoming motion of a state taken from the search queue.");
            ImGui::SameLine();
            ImGui::TextColored({1.0f, 0.84f, 0.12f, 1.0f}, "Yellow  Blocked");
            ImGui::SetItemTooltip("Checked samples before a blocked move was rejected.");
        }
        ImGui::TextColored({1.0f, 0.25f, 0.23f, 1.0f}, "Red  Forward");
        ImGui::SameLine();
        ImGui::TextColored({0.36f, 0.60f, 1.0f, 1.0f}, "Blue  Reverse");
        if (planner == TerrainPlanner::voxnav) {
            ImGui::TextColored({0.65f, 1.0f, 0.22f, 1.0f}, "Lime  Raw A*");
            ImGui::SetItemTooltip("The route from the grid search before shortening.");
            ImGui::SameLine();
        }
        if (planner != TerrainPlanner::smac) {
            ImGui::TextColored({0.20f, 1.0f, 0.94f, 1.0f}, "Cyan  Waypoints");
            ImGui::SetItemTooltip("The reference points supplied to Hybrid A* in this run.");
        }
    }

    const char* planner_label(TerrainPlanner planner) {
        switch (planner) {
            case TerrainPlanner::voxnav:
                return "VoxNav-GPU";
            case TerrainPlanner::voxnav_2d:
                return "VoxNav2D";
            case TerrainPlanner::smac:
                return "Smac Hybrid A*";
        }
        return "";
    }

    void draw_planner_picker(
        const TerrainPanel::PlanningState& state,
        bool perlin,
        TerrainPanel::PlanningActions& actions)
    {
        if (!ImGui::BeginCombo("Planner", planner_label(state.planner))) {
            return;
        }
        if (ImGui::Selectable(
            planner_label(TerrainPlanner::voxnav),
            state.planner == TerrainPlanner::voxnav
        )) {
            actions.planner = TerrainPlanner::voxnav;
        }

        ImGui::BeginDisabled(perlin);
        if (ImGui::Selectable(
            planner_label(TerrainPlanner::voxnav_2d),
            state.planner == TerrainPlanner::voxnav_2d
        )) {
            actions.planner = TerrainPlanner::voxnav_2d;
        }
        if (perlin && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip("Choose a test scene to project onto the 2D grid.");
        }
        ImGui::EndDisabled();

        const bool available = state.smac_is_built && !perlin;
        ImGui::BeginDisabled(!available);
        if (ImGui::Selectable(planner_label(TerrainPlanner::smac), state.planner == TerrainPlanner::smac)) {
            actions.planner = TerrainPlanner::smac;
        }
        if (!available && ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
            ImGui::SetTooltip(
                "%s",
                state.smac_is_built ? "Choose a flat test scene." : "This build has no Nav2 Smac."
            );
        }
        ImGui::EndDisabled();
        ImGui::EndCombo();
    }

    void draw_reference_modes(ReferencePathMode current, TerrainPanel::PlanningActions& actions) {
        ImGui::TextDisabled("Reference for Hybrid A*");
        if (ImGui::RadioButton("Unimpended path", current == ReferencePathMode::unimpended)) {
            actions.reference_mode = ReferencePathMode::unimpended;
        }
        ImGui::SetItemTooltip("Use the shortened reference path to guide the next search.");
        ImGui::SameLine();
        if (ImGui::RadioButton("Raw A* path", current == ReferencePathMode::raw_a_star)) {
            actions.reference_mode = ReferencePathMode::raw_a_star;
        }
        ImGui::SetItemTooltip("Use the original A* path cells to guide the next search.");
    }

    void draw_planning_actions(
        const TerrainPanel::PlanningState& state,
        terrain::Settings& settings,
        bool perlin,
        TerrainPanel::PlanningActions& actions)
    {
        ImGui::SeparatorText("A*");
        ImGui::TextWrapped("Fly to a point and look along the desired heading.");
        ImGui::BeginDisabled(state.busy);
        draw_planner_picker(state, perlin, actions);
        if (ImGui::Button("Set start (1)")) {
            actions.set_start = true;
        }
        ImGui::SameLine();
        if (ImGui::Button("Set goal (2)")) {
            actions.set_goal = true;
        }
        if (state.planner != TerrainPlanner::smac) {
            draw_reference_modes(state.reference_mode, actions);
            bool early_shots = state.goal_connection_mode == GoalConnectionMode::normal;
            if (ImGui::Checkbox("Early Reeds-Shepp shots", &early_shots)) {
                actions.goal_connection_mode = early_shots
                    ? GoalConnectionMode::normal
                    : GoalConnectionMode::near_goal_only;
            }
            ImGui::SetItemTooltip("Try a direct connection before entering the goal tolerance.");

            bool prefer_forward =
                state.motion_direction_policy == MotionDirectionPolicy::prefer_forward;
            if (ImGui::Checkbox("Prefer forward", &prefer_forward)) {
                actions.motion_direction_policy = prefer_forward
                    ? MotionDirectionPolicy::prefer_forward
                    : MotionDirectionPolicy::allow_reverse;
            }
            ImGui::SetItemTooltip(
                "Accept a direct shot from the start in one gear when available.\n"
                "Otherwise, try a short forward-only search before allowing reverse."
            );
        }

        ImGui::BeginDisabled(!state.has_start || !state.has_goal);
        if (ImGui::Button("Build path (3)")) {
            actions.build_path = true;
        }
        ImGui::EndDisabled();
        if (perlin) {
            ImGui::SliderFloat("Max slope", &settings.max_drivable_slope, 0, 5, "%.2f m/m", clamp);
            ImGui::SetItemTooltip("The planner rejects terrain steeper than this rise over run.");
            ImGui::Checkbox("Highlight slope obstacles", &settings.show_slope_obstacles);
        }
        ImGui::EndDisabled();
    }

    void draw_flight_help(glm::dvec3 position) {
        ImGui::SeparatorText("Free flight");
        ImGui::Text("X %.0f   Y %.0f   Z %.0f", position.x, position.y, position.z);
        ImGui::TextDisabled("Click world to fly. Esc for menu.");
        ImGui::TextDisabled("WASD move   Mouse look");
        ImGui::TextDisabled("Space / Ctrl rise and descend");
        ImGui::TextDisabled("Shift fly faster");
    }
}

const terrain::Settings& TerrainPanel::settings() const noexcept {
    return m_settings;
}

void TerrainPanel::draw_slice_controls() {
    ImGui::SeparatorText("Third dimension");
    if (ImGui::DragFloat("Slice", &m_settings.slice, 0.012f, 0, slice_period, "%.2f", clamp)) {
        m_animate = false;
    }
    ImGui::SetItemTooltip("Drag to move through the 3D noise field.");
    ImGui::Checkbox("Animate", &m_animate);
    ImGui::SliderFloat("Speed", &m_slice_speed, 0.01f, 0.75f, "%.2f /s", clamp);
}

void TerrainPanel::pause_animation() {
    m_animate = false;
}

void TerrainPanel::draw_scene_controls(
    std::optional<planner_test_scene::Preset> scene,
    bool busy,
    PlanningActions& actions)
{
    draw_scene_picker(scene, busy, actions);
    if (scene) {
        ImGui::BeginDisabled(busy);
        ImGui::SliderInt("Pillar height", &m_pillar_height, 1, 64, "%d blocks", clamp);
        if (ImGui::Button("Place pillar (4)")) {
            actions.pillar_height = m_pillar_height;
        }
        ImGui::SetItemTooltip("Place or resize a pillar directly below the camera.");
        ImGui::SameLine();
        if (ImGui::Button("Reset scene")) {
            actions.scene_change = SceneChange{scene};
        }
        ImGui::EndDisabled();
    }
}

void TerrainPanel::draw_search_speed(PlanningActions& actions) {
    bool changed = ImGui::Checkbox("Limit search speed", &m_limit_search_speed);
    if (m_limit_search_speed) {
        if (ImGui::SliderInt(
            "States/s",
            &m_search_speed,
            1,
            2000,
            "%d",
            clamp | ImGuiSliderFlags_Logarithmic
        )) {
            changed = true;
        }
        ImGui::SetItemTooltip("Maximum expanded states per second. Adjust while A* runs.");
    }
    if (changed) {
        actions.search_speed = m_limit_search_speed ? static_cast<uint32_t>(m_search_speed) : 0u;
    }
}

TerrainPanel::PlanningActions TerrainPanel::update(
    float elapsed_seconds,
    glm::dvec3 world_position,
    const PlanningState& planning,
    std::optional<planner_test_scene::Preset> scene)
{
    ImGui::SetNextWindowPos(ImVec2(18, 18), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(272, 0), ImGuiCond_Always);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12, 10));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 3.0f);
    ImGui::PushStyleColor(ImGuiCol_TitleBgActive, ImVec4(0.16f, 0.30f, 0.39f, 1));
    ImGui::PushStyleColor(ImGuiCol_SliderGrab, ImVec4(0.38f, 0.67f, 0.83f, 1));

    auto actions = planning_shortcuts(planning, scene ? std::optional(m_pillar_height) : std::nullopt);
    if (ImGui::Begin("Terrain planning", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::PushItemWidth(154);
        if (ImGui::CollapsingHeader("Test scenes", ImGuiTreeNodeFlags_DefaultOpen)) {
            draw_scene_controls(scene, planning.busy, actions);
        }
        if (!scene && ImGui::CollapsingHeader("Perlin noise")) {
            ImGui::BeginDisabled(planning.busy);
            draw_field_controls(m_settings);
            draw_slice_controls();
            draw_projection_controls(m_settings);
            if (ImGui::Button("Reset terrain")) {
                m_settings = {};
                m_animate = false;
                m_slice_speed = default_slice_speed;
            }
            ImGui::EndDisabled();
        }
        draw_planning_actions(planning, m_settings, !scene, actions);
        if (planning.planner == TerrainPlanner::voxnav) {
            draw_search_speed(actions);
        }
        if (!scene && m_settings.show_slope_obstacles) {
            ImGui::TextColored({0.85f, 0.25f, 0.60f, 1.0f}, "Magenta  Slope obstacle");
        }
        ImGui::TextWrapped("%s", planning.status);
        draw_route_legend(planning.planner);
        draw_flight_help(world_position);
        ImGui::PopItemWidth();
    }

    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(2);
    if (m_animate && !scene && !actions.scene_change && !planning.busy && !actions.build_path) {
        const float next_slice = m_settings.slice + elapsed_seconds * m_slice_speed;
        m_settings.slice = std::fmod(next_slice, slice_period);
    }
    return actions;
}
