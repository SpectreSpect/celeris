#pragma once

#include "../camera.h"
#include "../../vulkan_self/window.h"

class FPSCameraController {
public:
    explicit FPSCameraController(Camera& camera);

    // The direction must be finite with a nonzero horizontal component.
    void look_in_direction(glm::vec3 direction);

    void update(Window& window, float delta_time);

    void update_keyboard(Window& window, float delta_time);

    void update_mouse(Window& window, float delta_time);

    void move_forward(float dt) {
        m_camera.position += m_camera.front * speed * dt;
    }

    void move_backward(float dt) {
        m_camera.position -= m_camera.front * speed * dt;
    }

    void move_right(float dt) {
        m_camera.position += glm::normalize(glm::cross(m_camera.front, m_camera.up)) * speed * dt;
    }

    void move_left(float dt) {
        move_right(-dt);
    }

    void move_up(float dt) {
        m_camera.position += m_camera.up * speed * dt;
    }

    void move_down(float dt) {
        move_up(-dt);
    }

    Camera& camera() {
        return m_camera;
    }

    bool first_mouse = true;
    float yaw = -90.0f;
    float pitch = 0.0f;
    float mouse_sensitivity = 0.15f;
    float speed = 5.0f;

private:
    void rotate_view(float delta_x, float delta_y);

    Camera& m_camera;
    double m_last_x = 0.0;
    double m_last_y = 0.0;
};
