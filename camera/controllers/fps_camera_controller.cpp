#include "fps_camera_controller.h"

#include <algorithm>
#include <cmath>

#include <imgui.h>

namespace {
    float flight_speed_multiplier(const Window& window) {
        float multiplier = 1.0f;
        if (window.key_down(GLFW_KEY_LEFT_SHIFT) || window.key_down(GLFW_KEY_RIGHT_SHIFT)) {
            multiplier *= 4.0f;
        }
        if (window.key_down(GLFW_KEY_LEFT_ALT) || window.key_down(GLFW_KEY_RIGHT_ALT)) {
            multiplier *= 0.25f;
        }
        return multiplier;
    }
}

FPSCameraController::FPSCameraController(Camera& camera) : m_camera(camera) {
    look_in_direction(camera.front);
}

void FPSCameraController::look_in_direction(glm::vec3 direction) {
    const glm::vec3 front = glm::normalize(direction);
    m_camera.front = front;
    yaw = glm::degrees(std::atan2(front.z, front.x));
    pitch = glm::degrees(std::asin(std::clamp(front.y, -1.0f, 1.0f)));
    first_mouse = true;
}

void FPSCameraController::update_keyboard(Window& window, float delta_time) {
    if (window.mouse_state().mode != MouseMode::DISABLED) {
        return;
    }

    const int forward = window.key_down(GLFW_KEY_W) - window.key_down(GLFW_KEY_S);
    const int strafe = window.key_down(GLFW_KEY_D) - window.key_down(GLFW_KEY_A);
    const bool descend = window.key_down(GLFW_KEY_LEFT_CONTROL) ||
        window.key_down(GLFW_KEY_RIGHT_CONTROL);
    const int vertical = window.key_down(GLFW_KEY_SPACE) - descend;
    if (forward == 0 && strafe == 0 && vertical == 0) {
        return;
    }

    const glm::vec3 right = glm::normalize(glm::cross(m_camera.front, m_camera.up));
    const glm::vec3 direction = m_camera.front * float(forward) +
        right * float(strafe) + m_camera.up * float(vertical);

    if (glm::dot(direction, direction) > 0.0f) {
        const float distance = speed * delta_time * flight_speed_multiplier(window);
        m_camera.position += glm::normalize(direction) * distance;
    }
}

void FPSCameraController::update_mouse(Window& window, float) {
    const bool flying = window.mouse_state().mode == MouseMode::DISABLED;
    if (!flying) {
        const auto& io = ImGui::GetIO();
        if (io.WantCaptureMouse || !ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
            return;
        }

        window.disable_cursor();
        first_mouse = true;
    }

    double x, y;
    glfwGetCursorPos(window.handle(), &x, &y);
    if (!first_mouse) {
        rotate_view(static_cast<float>(x - m_last_x), static_cast<float>(m_last_y - y));
    }
    first_mouse = false;
    m_last_x = x;
    m_last_y = y;
}

void FPSCameraController::rotate_view(float delta_x, float delta_y) {
    yaw = std::remainder(yaw + delta_x * mouse_sensitivity, 360.0f);
    pitch = std::clamp(pitch + delta_y * mouse_sensitivity, -89.0f, 89.0f);

    const float azimuth = glm::radians(yaw);
    const float elevation = glm::radians(pitch);
    m_camera.front = {
        std::cos(azimuth) * std::cos(elevation),
        std::sin(elevation),
        std::sin(azimuth) * std::cos(elevation)
    };
}

void FPSCameraController::update(Window& window, float delta_time) {
    if (!glfwGetWindowAttrib(window.handle(), GLFW_FOCUSED) ||
        window.key_down(GLFW_KEY_ESCAPE)) {
        if (window.mouse_state().mode == MouseMode::DISABLED) {
            window.show_cursor();
        }
        first_mouse = true;
        return;
    }

    update_mouse(window, delta_time);
    update_keyboard(window, delta_time);
}
