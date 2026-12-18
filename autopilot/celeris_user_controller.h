#pragma once

#include <filesystem>
#include <string>
#include <vector>

#include <glm/vec3.hpp>

class Camera;
class Celeris;
class CelerisVisualizer;
class FPSCameraController;

class CelerisUserController {
public:
    enum class CameraControllerMode {
        FPS,
        ThirdPerson
    };

    CelerisUserController(Celeris& celeris, CelerisVisualizer& visualizer);

    void update(const Camera& camera, FPSCameraController& flight);

    [[nodiscard]]
    CameraControllerMode camera_controller_mode() const noexcept {
        return m_camera_mode;
    }

private:
    enum class Marker {
        Start,
        Goal
    };

    void handle_shortcuts(const Camera& camera, FPSCameraController& flight);

    void enable_flight(const Camera& camera, FPSCameraController& flight);

    void draw_camera(const Camera& camera, FPSCameraController& flight);

    void draw_telemetry() const;

    void draw_planning(const Camera& camera);

    void draw_local_planner();

    void place_marker(Marker marker, const Camera& camera);

    void start_at_vehicle();

    void build_path();

    void draw_voxel_controls();

    void draw_inflation_controls();

    void draw_maps();

    void refresh_saved_maps();

    void load_map(const std::filesystem::path& file);

    void save_map();

    Celeris& m_celeris;
    CelerisVisualizer& m_visualizer;
    CameraControllerMode m_camera_mode = CameraControllerMode::ThirdPerson;
    std::string m_marker_error;
    bool m_start_on_unmapped_ground = false;

    glm::ivec3 m_negative_inflation;
    glm::ivec3 m_positive_inflation;

    char m_map_name[128] = "map";
    std::vector<std::filesystem::path> m_saved_maps;
    std::string m_map_status;
};
