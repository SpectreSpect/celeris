#include "new_celeris_user_controller.h"

#include "../article/test_astar_scenes.h"
#include "../../vulkan_self/keyboard_input_receiver.h"
#include "../../voxel_grid_vulkan/voxel_grid.h"
#include "../../a_star/a_star_structures.h"
#include "new_celeris_visualizer.h"
#include "../../camera/camera.h"
#include "../../imgui_layer.h"
#include "new_celeris.h"

NewCelerisUserController::NewCelerisUserController(
    NewCeleris& celeris, 
    NewCelerisVisualizer& celeris_visualizer,
    const NewCelerisUserControllerConfig& config) 
    :   m_celeris(&celeris),
        m_celeris_visualizer(&celeris_visualizer),
        m_config(config) {
}

void NewCelerisUserController::update(const Camera& camera, KeyboardInputReceiver& keyboard_input_receiver) {
    m_celeris_visualizer->gazelle_next_visible(m_config.show_gazelle_next);
    m_celeris_visualizer->voxel_grid_visible(m_config.show_voxel_grid);

    m_celeris_visualizer->path_visibile(m_config.show_path);
    m_celeris_visualizer->guide_path_visible(m_config.show_guide_path);
    m_celeris_visualizer->explored_paths_visible(m_config.show_explored_paths);
    m_celeris_visualizer->unimpended_path_visible(m_config.show_unimpended_path);

    if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_1))
        place_planner_start(camera);
    if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_2))
        place_planner_goal(camera);
    if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_3))
        replan_path();

    if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_F6)) {
        m_test_scene_index = 0;
    } else if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_F7)) {
        m_test_scene_index = 1;
    }
}

std::size_t NewCelerisUserController::selected_test_scene_id() const noexcept {
    return static_cast<std::size_t>(m_test_scene_index) + 1;
}

void NewCelerisUserController::display_celeris_general_panel(Camera& camera) {
    ImGui::Begin("Celeris general");

    ImGui::Text("FPS: %.1f", ImGui::GetIO().Framerate);

    ImGui::TextUnformatted("Camera position:");
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(1.0f, 0.0f, 0.0f, 1.0f), "x: %.2f", camera.position.x);
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.0f, 1.0f, 0.0f, 1.0f), "y: %.2f", camera.position.y);
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(0.0f, 0.35f, 1.0f, 1.0f), "z: %.2f", camera.position.z);

    ImGui::Checkbox("Show gazelle next", &m_config.show_gazelle_next);

    ImGui::End();
}

void NewCelerisUserController::display_voxel_grid_panel() {
    ImGui::Begin("Voxel grid");

    ImGui::Checkbox("Show voxel grid", &m_config.show_voxel_grid);
    ImGui::Combo("Test scene", &m_test_scene_index,
        [](void*, int index) { return TestAStarScenes::scene_name(index + 1); },
        nullptr, static_cast<int>(TestAStarScenes::scene_count));

    ImGui::End();
}

void NewCelerisUserController::display_path_planner_panel(Camera& camera){
    ImGui::Begin("Path planner");

    // if (ImGui::CollapsingHeader("Controls")) {
    ImGui::SeparatorText("Controls");

    if (ImGui::Button("Place start"))
        place_planner_start(camera);
    ImGui::SameLine();
    ImGui::TextUnformatted("Key: 1");

    if (ImGui::Button("Place goal"))
        place_planner_goal(camera);
    ImGui::SameLine();
    ImGui::TextUnformatted("Key: 2");

    if (ImGui::Button("Replan path"))
        replan_path();
    ImGui::SameLine();
    ImGui::TextUnformatted("Key: 3");
    // }

    // if (ImGui::CollapsingHeader("Visibility")) {
    ImGui::SeparatorText("Visibility");

    ImGui::Checkbox("Show path", &m_config.show_path);
    ImGui::Checkbox("Show guide path", &m_config.show_guide_path);
    ImGui::Checkbox("Show explored paths", &m_config.show_explored_paths);
    ImGui::Checkbox("Show unimpended path", &m_config.show_unimpended_path);
    // }
    
    ImGui::End();
}

void NewCelerisUserController::display_interface(Camera& camera) {
    display_celeris_general_panel(camera);
    display_voxel_grid_panel();
    display_path_planner_panel(camera);
}

bool NewCelerisUserController::make_pose_from_camera(const Camera& camera, NonholonomicPos& out_pose) {
    LOG_METHOD();

    logger().check(m_celeris, "Celeris was null");

    if (!NonholonomicPos::from_camera(camera, out_pose))
        return false;
    
    glm::vec3 grounded_position = out_pose.pos;
    if (m_celeris->global_planner().adjust_to_ground(grounded_position))
        out_pose.pos = grounded_position;
    
    return true;
}

void NewCelerisUserController::place_planner_start(const Camera& camera) {
    LOG_METHOD();

    NonholonomicPos pose;
    if (!make_pose_from_camera(camera, pose))
        return;
    
    m_celeris->global_planner().set_start(pose);
}

void NewCelerisUserController::place_planner_goal(const Camera& camera) {
    LOG_METHOD();

    NonholonomicPos pose;
    if (!make_pose_from_camera(camera, pose))
        return;
    
    m_celeris->global_planner().set_goal(pose);
    // replan_path();
}

void NewCelerisUserController::replan_path() {
    m_celeris->update_global_planner_start_position();
    m_celeris->global_planner().request_path_replan();
}
