#include "terrain_panel.h"

#include <cmath>

#include <imgui.h>

namespace {
    constexpr float slice_period = static_cast<float>(terrain::noise_period);
    constexpr auto clamp = ImGuiSliderFlags_AlwaysClamp;

    void length_slider(const char* label, float& value, float low, float high) {
        ImGui::SliderFloat(label, &value, low, high, "%.1f m", clamp);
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

void TerrainPanel::update(float elapsed_seconds, glm::dvec3 world_position) {
    ImGui::SetNextWindowPos(ImVec2(18, 18), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(272, 0), ImGuiCond_Always);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(12, 10));
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 3.0f);
    ImGui::PushStyleColor(ImGuiCol_TitleBgActive, ImVec4(0.16f, 0.30f, 0.39f, 1));
    ImGui::PushStyleColor(ImGuiCol_SliderGrab, ImVec4(0.38f, 0.67f, 0.83f, 1));

    if (ImGui::Begin("Perlin terrain", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::PushItemWidth(154);
        draw_field_controls(m_settings);
        draw_slice_controls();
        draw_projection_controls(m_settings);
        ImGui::Separator();
        if (ImGui::Button("Reset terrain")) {
            m_settings = {};
            m_animate = false;
            m_slice_speed = default_slice_speed;
        }
        draw_flight_help(world_position);
        ImGui::PopItemWidth();
    }

    ImGui::End();
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(2);
    if (m_animate) {
        const float next_slice = m_settings.slice + elapsed_seconds * m_slice_speed;
        m_settings.slice = std::fmod(next_slice, slice_period);
    }
}
