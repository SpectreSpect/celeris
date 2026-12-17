#include "dynamics_panel.h"

#include <algorithm>
#include <chrono>
#include <cinttypes>

#include <glm/trigonometric.hpp>
#include <imgui.h>

namespace {
    using Simulation = celeris::models::GazelleSimulation;
    using celeris::simulation::Timestamp;
    using celeris::simulation::to_seconds;
    constexpr float end_time = to_seconds(Simulation::duration);
    constexpr auto clamp = ImGuiSliderFlags_AlwaysClamp;

    Timestamp time_at(float seconds) {
        const auto value = std::chrono::duration<float>{seconds};
        return Timestamp{std::chrono::round<std::chrono::milliseconds>(value)};
    }

    void draw_comparison(const Simulation& simulation) {
        ImGui::SeparatorText("Last edit");
        if (const auto& stats = simulation.comparison()) {
            ImGui::Text("Full replay    %" PRIu64 " steps", stats->full_steps);
            ImGui::Text("With cache     %" PRIu64 " steps", stats->cached_steps);
            ImGui::Text("Invalidated    %" PRIu64 " samples", stats->invalidated);
            if (stats->identical) {
                ImGui::TextColored({0.46f, 0.92f, 0.65f, 1}, "All state fields match");
            } else {
                ImGui::TextColored({1, 0.36f, 0.28f, 1}, "State mismatch");
            }
        } else {
            ImGui::TextWrapped("Apply a correction to compare replay from the start "
                "with replay from a saved state.");
        }
        ImGui::TextColored({0.3f, 0.9f, 1, 1}, "Current path");
        if (!simulation.original().empty()) {
            ImGui::SameLine();
            ImGui::TextColored({1, 0.58f, 0.17f, 1}, "Before edit");
        }
    }
}

void DynamicsPanel::advance(float elapsed, Simulation& simulation) {
    if (!m_playing) {
        return;
    }
    const auto delta = std::chrono::duration_cast<celeris::simulation::Duration>(
        std::chrono::duration<float>{elapsed}
    );
    const auto next = std::min(
        simulation.current().timestamp + delta,
        Timestamp{Simulation::duration}
    );
    simulation.seek(next);
    m_playing = next < Timestamp{Simulation::duration};
}

void DynamicsPanel::draw_playback(Simulation& simulation, Actions& actions) {
    float time = to_seconds(simulation.current().timestamp.time_since_epoch());
    if (ImGui::SliderFloat("Time", &time, 0, end_time, "%.3f s", clamp)) {
        m_playing = false;
        simulation.seek(time_at(time));
    }
    if (ImGui::Button(m_playing ? "Pause" : "Play")) {
        if (simulation.current().timestamp == Timestamp{Simulation::duration}) {
            simulation.seek(Timestamp{});
        }
        m_playing = !m_playing;
    }
    ImGui::SameLine();
    if (ImGui::Button("From start")) {
        simulation.seek(Timestamp{});
        m_playing = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("Reset demo")) {
        simulation.reset();
        *this = DynamicsPanel{};
        actions.paths_changed = true;
        actions.frame_drive = true;
    }

    const auto& state = simulation.current().state;
    ImGui::Text("X %6.2f m     Z %6.2f m", state.position.x, state.position.y);
    ImGui::Text(
        "Speed %.2f m/s   Yaw %.1f deg",
        state.forward_velocity,
        glm::degrees(state.heading)
    );
}

void DynamicsPanel::draw_measurement(Simulation& simulation, Actions& actions) {
    ImGui::SeparatorText("Late heading measurement");
    ImGui::SliderFloat("Measured", &m_measured_at, 0, end_time, "%.3f s", clamp);
    ImGui::SliderFloat("Yaw delta", &m_angle, -45, 45, "%+.1f deg", clamp);
    const auto measured = time_at(m_measured_at);
    const bool future = measured > simulation.current().timestamp;
    ImGui::BeginDisabled(future);
    if (ImGui::Button("Apply correction")) {
        m_playing = false;
        simulation.correct_heading(measured, glm::radians(double(m_angle)));
        actions.paths_changed = true;
    }
    ImGui::EndDisabled();
    ImGui::SameLine();
    ImGui::BeginDisabled(!simulation.can_undo());
    if (ImGui::Button("Undo")) {
        m_playing = false;
        simulation.undo();
        actions.paths_changed = true;
    }
    ImGui::EndDisabled();
    if (future) {
        ImGui::TextDisabled("Play or seek to the measurement.");
    }
}

void DynamicsPanel::draw_control(Simulation& simulation, Actions& actions) {
    if (ImGui::CollapsingHeader("Change controls now")) {
        ImGui::SliderFloat("Accel", &m_acceleration, -3, 3, "%+.2f m/s^2", clamp);
        ImGui::SliderFloat("Steer rate", &m_steering_rate, -60, 60, "%+.1f deg/s", clamp);
        if (ImGui::Button("Insert command")) {
            m_playing = false;
            simulation.control(m_acceleration, glm::radians(double(m_steering_rate)));
            actions.paths_changed = true;
        }
        ImGui::TextWrapped("The next scheduled command replaces these controls.");
    }
}

DynamicsPanel::Actions DynamicsPanel::update(float elapsed, Simulation& simulation) {
    advance(elapsed, simulation);
    Actions actions;
    ImGui::SetNextWindowPos({18, 18}, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize({width, 0}, ImGuiCond_Always);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, {12, 10});
    ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 3.0f);
    if (ImGui::Begin("Hybrid dynamics", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
        ImGui::PushItemWidth(178);
        ImGui::SeparatorText("Gazelle NEXT");
        draw_playback(simulation, actions);
        draw_measurement(simulation, actions);
        draw_comparison(simulation);
        draw_control(simulation, actions);
        ImGui::Separator();
        actions.frame_drive |= ImGui::Button("Frame drive");
        ImGui::SameLine();
        actions.back = ImGui::Button("Back to planner");
        if (actions.back) {
            m_playing = false;
        }
        ImGui::TextDisabled("Click to fly, Esc for menu");
        ImGui::PopItemWidth();
    }
    ImGui::End();
    ImGui::PopStyleVar(2);
    return actions;
}
