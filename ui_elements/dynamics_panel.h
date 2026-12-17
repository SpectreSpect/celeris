#pragma once

#include "../autopilot/dynamics/gazelle_simulation.h"

class DynamicsPanel {
public:
    static constexpr float width = 305;

    struct Actions {
        bool paths_changed = false;
        bool frame_drive = false;
        bool back = false;
    };

    [[nodiscard]]
    Actions update(float elapsed, celeris::models::GazelleSimulation& simulation);

private:
    using Simulation = celeris::models::GazelleSimulation;

    void advance(float elapsed, Simulation& simulation);

    void draw_playback(Simulation& simulation, Actions& actions);

    void draw_measurement(Simulation& simulation, Actions& actions);

    void draw_control(Simulation& simulation, Actions& actions);

    bool m_playing = false;
    float m_measured_at = 1.5f;
    float m_angle = 15.0f;
    float m_acceleration = 0.0f;
    float m_steering_rate = 0.0f;
};
