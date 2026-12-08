#pragma once

#include <cstddef>

#include "../../vulkan_self/logger/logger_header.h"

class KeyboardInputReceiver;
class NewCelerisVisualizer;
class NonholonomicPos;
class NewCeleris;
class Camera;

class NewCelerisUserController {
public:
    _XCLASS_NAME(NewCelerisUserController);

    struct NewCelerisUserControllerConfig {
        bool show_gazelle_next = true;
        bool show_voxel_grid = true;
        
        bool show_path = true;
        bool show_guide_path = false;
        bool show_explored_paths = false;
        bool show_unimpended_path = false;
    };

    NewCelerisUserController(
        NewCeleris& celeris, 
        NewCelerisVisualizer& celeris_visualizer, 
        const NewCelerisUserControllerConfig& config
    );

    void update(const Camera& camera, KeyboardInputReceiver& keyboard_input_receiver);
    void display_celeris_general_panel(Camera& camera);
    void display_voxel_grid_panel();
    void display_path_planner_panel(Camera& camera);
    void display_interface(Camera& camera);
    std::size_t selected_test_scene_id() const noexcept;

private:
    NewCeleris* m_celeris = nullptr;
    NewCelerisVisualizer* m_celeris_visualizer = nullptr;

    NewCelerisUserControllerConfig m_config;
    int m_test_scene_index = 0;

    bool make_pose_from_camera(const Camera& camera, NonholonomicPos& out_pose);
    void place_planner_start(const Camera& camera);
    void place_planner_goal(const Camera& camera);
    void replan_path();

    // inline void place_start(Camera& camera) {
    //     LOG_METHOD();

    //     logger().check(m_celeris, "Celeris was null");

    //     // std::cout << "Place start" << std::endl;
    //     NonholonomicPos pose;
    //     if (make_pose_from_camera(camera, pose)) {
    //         m_celeris->set_start(pose);
    //         m_has_start_pos = true;
    //         m_has_planned_path = false;
    //     }
    // };
};
