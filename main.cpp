#include "vulkan_self/vulkan_engine.h"
#include "vulkan_self/vulkan_shader_module.h"
#include "vulkan_self/vulkan_buffer.h"
#include "vulkan_self/vulkan_resource_loader.h"
#include "vulkan_self/descriptor_set/descriptor_set_layout_builder.h"
#include "vulkan_self/descriptor_set/descriptor_set_layout.h"
#include "vulkan_self/descriptor_set/descriptor_pool_builder.h"
#include "vulkan_self/descriptor_set/descriptor_pool.h"
#include "vulkan_self/descriptor_set/descriptor_set.h"
#include "vulkan_self/pipeline/vulkan_pipeline_layout.h"
#include "vulkan_self/pipeline/graphics_pipeline/graphics_pipeline.h"
#include "vulkan_self/pipeline/compute_pipeline/compute_pipeline.h"
#include "vulkan_self/pass/pipeline_pass_builder.h"
#include "vulkan_self/pass/compute_pass/compute_pass.h"
#include "vulkan_self/image/vulkan_image.h"
#include "vulkan_self/image/cpu_image.h"
#include "vulkan_self/image/vulkan_texture_2d.h"
#include "path_utils.h"
#include "renderer/resources/frame_resources.h"
#include "camera/camera.h"
#include "camera/controllers/fps_camera_controller.h"
#include "renderer/transform.h"
#include "renderer/mesh.h"
#include "renderer/render_object.h"
#include "renderer/material_data_types.h"
#include "renderer/transform_push_constants.h"
#include "managers/shader_manager.h"
#include "managers/material_manager.h"
#include "vulkan_self/pass/compute_pass/compute_pass_builder.h"
#include "managers/compute_pass_manager.h"
#include "renderer/instanced_render_object.h"
#include "renderer/instance_batch.h"
#include "managers/texture_manager.h"
#include "managers/material_instance_manager.h"
#include "renderer/point_cloud/point_instance.h"
#include "renderer/renderer.h"
#include "managers/mesh_manager.h"
#include "managers/manager_bundle.h"
#include "renderer/point_cloud/point_cloud.h"
#include "renderer/scene.h"
#include "renderer/skybox.h"
#include "renderer/point_cloud/gicp/gicp_pass.h"
#include "renderer/point_cloud/gicp/voxel_point_map.h"
#include "renderer/point_cloud/gicp/voxel_map_point_inserter.h"
#include "renderer/point_cloud/gicp/voxel_map_point_reseter.h"
#include "imgui_layer.h"
#include "renderer/lighting_system/lighting_system.h"
#include "renderer/pbr/equirect_to_cubemap_pass.h"
#include "renderer/pbr/brdf_lut_pass.h"
#include "renderer/pbr/prefilter_map_pass.h"
#include "renderer/pbr/irradiance_map_pass.h"
#include "vulkan_self/image/cubemap_array.h"
#include "voxel_grid_vulkan/voxel_grid.h"
#include "renderer/static_mesh_data.h"
#include "renderer/indirect_render_object.h"
#include "renderer/point_cloud/point_cloud_preprocessor.h"
#include "math_utils.h"
#include "renderer/point_cloud/point_instance.h"
#include "renderer/lines/line_cloud.h"
#include "renderer/lines/line_instance.h"
#include "a_star/occupancy_grid_3d.h"
#include "a_star/a_star.h"
#include "a_star/a_star_structures.h"
#include "a_star/nonholonomic_a_star.h"
#include "a_star/footprint/footprint.h"
#include "a_star/footprint/footprint_visualizer.h"
#include "autopilot/spherical_pose_marker.h"
#include "autopilot/vehicle_geometry.h"
#include "voxel_grid_vulkan/voxel_grid_gpu_debugger.h"
#include "camera/controllers/third_person_camera_controller.h"
#include "vulkan_self/vulkan_submit_context.h"
#include "vulkan_self/keyboard_input_receiver.h"
#include "autopilot/arrow.h"
#include "autopilot/sensors/imu/imu_receiver.h"
#include "autopilot/sensors/imu/imu_measurement.h"
#include "autopilot/odometry/odometry_estimator.h"
#include "autopilot/sensors/lidar/lidar_scan.h"
#include "autopilot/sensors/lidar/lidar_scan_receiver.h"
#include "autopilot/sensors/lidar/lidar_message.h"
#include "autopilot/recorder/lidar_message_odometry_recording.h"
#include "autopilot/sensors/lidar/deskewing/lidar_scan_deskewer.h"
#include "autopilot/sensors/lidar/deskewing/deskewing_debugger.h"
#include "renderer/mcp/mcp_visalizer.h"
#include "autopilot/celeris/new_celeris.h"
#include "autopilot/celeris/new_celeris_visualizer.h"
#include "autopilot/celeris/new_celeris_user_controller.h"
#include "autopilot/sender_server/control_command_sender/control_command_sender.h"
#include "autopilot/trajectory/trapezoidal_motion_profile_1d.h"

#include <algorithm>
#include <exception>
#include <filesystem>
#include <fstream>
#include <cmath>
#include <vector>
#include <random>
#include <string>

VkClearValue clear_color = {0.05f, 0.05f, 0.05f, 1.0f};

int main() {
    GlfwContext glfw_context;
    Window window(glfw_context, 1280, 720, "Celeris");
    window.set_icon(path_utils::executable_dir() / "assets" / "icon" / "celeris_icon.png");

    QueueRequest queue_request;
    queue_request.graphics_count = 2;
    queue_request.present_count = 1;
    queue_request.compute_count = 2;

    auto vehicle_config_path = []() {
        const std::filesystem::path relative_path =
            std::filesystem::path("configs") / "vehicles" / "gazelle_next_sim.yaml";
        return path_utils::executable_dir() / relative_path;
    }();

    const VehicleGeometry vehicle_geometry = load_vehicle_geometry(vehicle_config_path);

    VulkanEngine engine(glfw_context, window, queue_request);

    UI ui(window, engine);
    Camera camera;
    FPSCameraController fps_camera_controller(camera);
    fps_camera_controller.speed = 20.0f;
    ThirdPersonCameraController third_person_camera_controller(camera);

    enum class CameraControllerMode {
        FPS,
        ThirdPerson
    };
    CameraControllerMode camera_controller_mode = CameraControllerMode::ThirdPerson;

    VulkanResourceLoader resource_loader(engine, 154217728); // 1 Мб

    ShaderManager shader_manager(engine.device());
    ComputePassManager compute_pass_manager(engine.device(), shader_manager);
    TextureManager texture_manager(engine, resource_loader, compute_pass_manager);

    LightingSystem lighting_system(engine, compute_pass_manager);
    FrameResources frame_resources(engine, lighting_system, engine.num_frames_in_flight());

    lighting_system.set_frame_resources(frame_resources);

    MaterialManager material_manager(engine, shader_manager, frame_resources);
    MaterialInstanceManager material_instance_manager(engine, material_manager, texture_manager);
    MeshManager mesh_manager(engine, resource_loader);
    ManagerBundle manager_bundle(engine, shader_manager, texture_manager, material_manager,
                                 material_instance_manager, mesh_manager, compute_pass_manager);

    VulkanSubmitContext compute_submit_context(engine.device(), engine.compute_queue(0));

    // glm::vec3 voxel_size(0.2f);
    glm::vec3 voxel_size(1.0f);
    uint32_t vertical_inflation_size =
        static_cast<uint32_t>(std::ceil(vehicle_geometry.size.y / voxel_size.y));
    uint32_t horizontal_inflation_size =
        static_cast<uint32_t>(std::ceil((vehicle_geometry.size.x / voxel_size.x) / 2.0f));
    // uint32_t vertical_inflation_size = 1;
    // uint32_t horizontal_inflation_size = 1;
    glm::ivec3 chunk_size(16);
    VoxelGrid::VoxelGridDesc voxel_grid_desc {
        .chunk_size = chunk_size,
        .voxel_size = voxel_size,
        .count_active_chunks = 40'000,
        .max_quads = 8'000'000,
        .chunk_hash_table_size_factor = 1.0f,
        .count_evict_buckets = 32,
        .min_free_chunks = 4'500,
        .tomb_fraction_to_rebuild = 0.2f,
        .eviction_bucket_shell_thickness = chunk_size.x * voxel_size.x * 1,
        .mean_count_quads_in_chunk = 200,
        .allocation_retry_list_size = 10'000, // Не так много занимает, в целом можно не жмотничать
        .buddy_allocator_nodes_factor = 1.0,
        .render_distance = chunk_size.x * voxel_size.x * 30,
        .generation_distance = 5,
        .max_write_count = chunk_size.x * chunk_size.y * chunk_size.z * static_cast<uint32_t>(2'000),
        .inflation_size = 5u,
        .car_height_voxels = 3u,
        .negative_x_inflation_size = horizontal_inflation_size,
        .positive_x_inflation_size = horizontal_inflation_size,
        .negative_y_inflation_size = vertical_inflation_size,
        .positive_y_inflation_size = 0u,
        .negative_z_inflation_size = horizontal_inflation_size,
        .positive_z_inflation_size = horizontal_inflation_size,
        .display_inflated_voxels = 0u,
        // .inflated_voxel_color = 0xFF0707FFu, // 0xFF3355FFu
        .inflated_voxel_color = 0xFFFFFFFFu,
        .inflated_curvature_limit_exceeded_voxel_color = 0xFF0707FFu,
    };

    VoxelGrid voxel_grid(
        engine.physical_device(),
        engine.device(),
        engine.compute_queue(),
        compute_pass_manager,
        material_instance_manager,
        voxel_grid_desc,
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
    );

    Renderer renderer(engine, frame_resources);

    const float skybox_exposure = 1.8f;

    Skybox skybox(
        mesh_manager.skybox_cube,
        material_instance_manager.st_peters_square_night_4k_hdr,
        texture_manager,
        material_manager.pbr_mp,
        TextureManager::st_peters_square_night_4k_pbr_map_id,
        skybox_exposure
    );

    RenderObject start_sphere(mesh_manager.sphere, material_instance_manager.pbr);
    start_sphere.set_material_data(PBRMaterialData::create(
        0.0f,
        0.01f,
        skybox_exposure,
        glm::vec4(1.0f, 0.0f, 0.0f, 1.0f)
    ));
    start_sphere.transform.position = glm::vec3(-2, 0, 0);
    start_sphere.transform.scale = glm::vec3(0.5f);

    RenderObject goal_sphere(mesh_manager.sphere, material_instance_manager.pbr);
    goal_sphere.set_material_data(PBRMaterialData::create(
        0.0f,
        0.01f,
        skybox_exposure,
        glm::vec4(0.0f, 0.0f, 1.0f, 1.0f)
    ));
    goal_sphere.transform.position = glm::vec3(2, 0, 0);
    goal_sphere.transform.scale = glm::vec3(0.5f);

    RenderObject action_sphere(mesh_manager.sphere, material_instance_manager.pbr);
    action_sphere.set_material_data(PBRMaterialData::create(
        0.0f,
        0.01f,
        skybox_exposure,
        glm::vec4(0.0f, 1.0f, 0.0f, 1.0f)
    ));
    action_sphere.transform.scale = glm::vec3(1.0f);
    action_sphere.transform.position = glm::vec3(0.0f, 0.0f, 0.0f);

    VulkanSubmitContext planner_submit_context(
        engine.device(),
        engine.compute_queue(1)
    );

    NewCeleris new_celeris(
        engine, 
        manager_bundle, 
        engine.compute_queue(), 
        compute_submit_context,
        voxel_grid,
        vehicle_geometry, 
        NewCeleris::Desc{}
    );
    
    new_celeris.odometry_estimator().set_gravity(glm::vec3(-0.123099f, 9.78485f, -0.69118f)); // simulator
    new_celeris.start(std::move(planner_submit_context));

    NewCelerisVisualizer new_celeris_visualizer(
        engine,
        mesh_manager,
        material_instance_manager, 
        new_celeris, 
        vehicle_geometry,
        skybox_exposure
    );

    NewCelerisUserController new_celeris_user_controller(
        new_celeris,
        new_celeris_visualizer,
        NewCelerisUserController::NewCelerisUserControllerConfig{
            // .show_gazelle_next = false
        }
    );

    Arrow test_arrow(
        engine,
        mesh_manager,
        material_instance_manager,
        glm::vec4(1, 0, 0, 1),
        10.0f,                          // length
        5.0f,                           // line width in pixels
        glm::vec3(0.0f, 3.0f, 0.0f),  // position above ground
        glm::vec3(1.0f, 0.0f, 0.0f),  // direction
        2.5f,                           // wing length
        glm::radians(30.0f)             // wing angle to the main line
    );

    MCPVisualizer mcp_visualizer(
        engine, 
        texture_manager, 
        material_manager, 
        mesh_manager, 
        512, 
        512, 
        skybox_exposure
    );
    mcp_visualizer.transform.scale = glm::vec3(10, 1, 10);

    TrapezoidalMotionProfile1D motion_profile(-3.0f, -2.0f, 1.9f);
    motion_profile.plan(
                3.3f,
                0,
                -0.12f
            );
    float motion_start_time = 0.0f;
    bool action_sphere_is_moving = false;
    
    // GazelleNext test_gazelle_next(mesh_manager, material_instance_manager, vehicle_geometry, skybox_exposure);

    Scene scene;

    scene.add(skybox);
    // scene.add(start_sphere);
    // scene.add(goal_sphere);
    // scene.add(action_sphere);
    scene.add(voxel_grid);
    scene.add(new_celeris_visualizer);

    // scene.add(quad_object);
    // scene.add(mcp_visualizer);
    // scene.add(test_arrow);

    // scene.add(deskewing_debugger);

    skybox.update(scene);

    float last_frame_time = 0.0f;
    float start_time = (float)glfwGetTime();
    float timer = 0;
    uint32_t pending_skybox_environment_map_id = skybox.environment_map_id();
    bool skybox_environment_update_pending = false;
    float angular_speed = glm::half_pi<float>() * 0.5f;

    int current_entry_id = 0;

    // use_fps_camera_controller();

    KeyboardInputReceiver keyboard_input_receiver(window);

    ControlCommandSender control_command_sender("127.0.0.1", 5005);
    control_command_sender.start();

    float action_sphere_velocity = 0;
    float action_sphere_acceleration = 0;

    while (!engine.window().should_close()) {
        engine.window().poll_events();
        keyboard_input_receiver.update();
        if (skybox_environment_update_pending) {
            engine.device().wait_idle();
            skybox.set_environment_map_id(pending_skybox_environment_map_id);
            skybox.update(scene);
            skybox_environment_update_pending = false;
        }

        float current_frame_time = (float)glfwGetTime() - start_time;
        float delta_time = current_frame_time - last_frame_time;
        last_frame_time = current_frame_time;
        timer += delta_time;

        uint32_t image_index = 0;
        if (!engine.aquire_free_resources(image_index)) continue;
        VulkanCommandBuffer& command_buffer = engine.get_active_command_buffer();
        
        new_celeris_user_controller.update(camera, keyboard_input_receiver);
        new_celeris.update(compute_submit_context);
        new_celeris_visualizer.update();
        
        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_F) &&
            camera_controller_mode != CameraControllerMode::FPS) {
            const glm::vec3 front = glm::normalize(camera.front);
            fps_camera_controller.yaw = glm::degrees(std::atan2(front.z, front.x));
            fps_camera_controller.pitch = glm::degrees(std::asin(glm::clamp(front.y, -1.0f, 1.0f)));
            fps_camera_controller.first_mouse = true;
            camera_controller_mode = CameraControllerMode::FPS;
        }
        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_R)) {
            camera_controller_mode = CameraControllerMode::ThirdPerson;
        }

        if (camera_controller_mode == CameraControllerMode::ThirdPerson) {
            third_person_camera_controller.set_target(new_celeris_visualizer.vehicle_position());
            third_person_camera_controller.update(window, delta_time);
        } else {
            fps_camera_controller.update(window, delta_time);
        }

        frame_resources.update_camera(engine.current_frame(), window, camera);

        lighting_system.update(engine.current_frame(), window, camera);

        voxel_grid.update(window, camera);

        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_J)) {
            control_command_sender.submit(ControlCommand{
                .acceleration = 0,
                .steering_angle_velocity = -1
            });
        }
        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_K)) {
            control_command_sender.submit(ControlCommand{
                .acceleration = 0,
                .steering_angle_velocity = 1
            });
        }
        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_I)) {
            control_command_sender.submit(ControlCommand{
                .acceleration = 20,
                .steering_angle_velocity = 0
            });
        }
        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_Z)) {
            start_sphere.transform.position.x = camera.position.x;
            action_sphere.transform.position.x = camera.position.x;
            action_sphere_velocity = 0;

            // start_sphere.transform.position.x = 3.5f;
            // action_sphere.transform.position.x = 3.5f;
            // goal_sphere.transform.position.x = 4.34f;
        }
        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_X)) {
            // goal_sphere.transform.position.x = camera.position.x;
        }
        if (keyboard_input_receiver.on_key_pressed(GLFW_KEY_C)) {
            action_sphere_velocity = 0;
            motion_profile.plan(
                action_sphere.transform.position.x,
                action_sphere_velocity,
                goal_sphere.transform.position.x
            );
            motion_start_time = current_frame_time;
            // action_sphere.transform.position.x = start_sphere.transform.position.x;
            action_sphere_is_moving = true;
        }
        if (action_sphere_is_moving) {
            const float motion_time = current_frame_time - motion_start_time;
            // action_sphere.transform.position.x = motion_profile.position(motion_time);
            // action_sphere_velocity = motion_profile.velocity(motion_time);
            action_sphere_acceleration = motion_profile.acceleration(motion_time);
            action_sphere_velocity += action_sphere_acceleration * delta_time;

            logger().log() << "time: " << std::to_string(motion_time) << "\n";
            action_sphere.transform.position.x += action_sphere_velocity * delta_time;
            
            if (motion_time >= motion_profile.duration()) {
                action_sphere_is_moving = false;
            }
        }
        
        // texture_manager.mcp_visualization_texture_pass.render(
        //     mcp_visualization_texture,
        //     quad_object.transform.get_model_matrix(),
        //     camera.position,
        //     5.0f
        // );
        
        // mcp_visualizer.update(camera.position);
        
        // Запись команд
        {auto command_buffer_scope = command_buffer.begin_scope();
            {auto render_pass_scope = engine.swapchain_resources().render_pass.begin_scope(
                command_buffer,
                engine.swapchain_resources().framebuffers[image_index],
                engine.swapchain_resources().swapchain, clear_color);
                renderer.render(command_buffer, scene);

                ui.begin_frame();
                ui.update_mouse_mode(window);

                new_celeris_user_controller.display_interface(camera);
                // mcp_visualizer.display_interface();

                ui.end_frame(command_buffer);
            }
        }

        engine.submit_graphic_commands(image_index);
        engine.present(image_index);
    }

    engine.device().wait_idle();
}
