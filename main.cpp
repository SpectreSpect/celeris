#include <algorithm>
#include <cstdint>
#include <string_view>

#include "autopilot/celeris.h"
#include "autopilot/celeris_user_controller.h"
#include "autopilot/celeris_visualizer.h"
#include "autopilot/gazelle_next.h"
#include "camera/controllers/fps_camera_controller.h"
#include "camera/controllers/third_person_camera_controller.h"
#include "imgui_layer.h"
#include "managers/compute_pass_manager.h"
#include "managers/manager_bundle.h"
#include "managers/material_instance_manager.h"
#include "managers/material_manager.h"
#include "managers/mesh_manager.h"
#include "managers/shader_manager.h"
#include "managers/texture_manager.h"
#include "path_utils.h"
#include "renderer/lighting_system/lighting_system.h"
#include "renderer/renderer.h"
#include "renderer/resources/frame_resources.h"
#include "renderer/scene.h"
#include "renderer/skybox.h"
#include "voxel_grid_vulkan/voxel_grid.h"
#include "vulkan_self/vulkan_engine.h"
#include "vulkan_self/vulkan_resource_loader.h"
#include "vulkan_self/vulkan_submit_context.h"

namespace {
    VoxelGrid::VoxelGridDesc map_settings(
        const VehicleGeometry& vehicle,
        const Celeris::CelerisDesc& autopilot,
        bool large_map)
    {
        constexpr glm::vec3 voxel_size{1.0f};
        const auto inflation = Footprint::inflation_for(vehicle, voxel_size);
        const auto write_capacity = std::max(
            autopilot.sensors.max_voxel_writes,
            autopilot.point_map.max_points
        );
        return {
            .chunk_size = glm::ivec3(16),
            .voxel_size = voxel_size,
            .count_active_chunks = large_map ? 40'000u : 8192u,
            .max_quads = large_map ? 8'000'000u : 2'097'152u,
            .chunk_hash_table_size_factor = 1.0f,
            .count_evict_buckets = 32,
            .min_free_chunks = large_map ? 4500u : 1024u,
            .tomb_fraction_to_rebuild = 0.2f,
            .eviction_bucket_shell_thickness = 16.0f,
            .mean_count_quads_in_chunk = 200,
            .allocation_retry_list_size = 10'000,
            .buddy_allocator_nodes_factor = 1.0f,
            .render_distance = 480.0f,
            .generation_distance = 5,
            .max_write_count = write_capacity,
            .inflation_size = inflation.horizontal,
            .car_height_voxels = inflation.vertical,
            .negative_x_inflation_size = inflation.horizontal,
            .positive_x_inflation_size = inflation.horizontal,
            .negative_y_inflation_size = inflation.vertical,
            .negative_z_inflation_size = inflation.horizontal,
            .positive_z_inflation_size = inflation.horizontal,
            .inflated_voxel_color = 0xFFFFFFFFu
        };
    }

    void record_frame(
        VulkanEngine& engine,
        Renderer& renderer,
        Scene& scene,
        UI& ui,
        uint32_t image_index)
    {
        auto& commands = engine.get_active_command_buffer();
        auto& swapchain = engine.swapchain_resources();
        auto recording = commands.begin_scope();
        auto rendering = swapchain.render_pass.begin_scope(
            commands,
            swapchain.framebuffers[image_index],
            swapchain.swapchain
        );
        renderer.render(commands, scene);
        ui.end_frame(commands);
    }
}

int main(int argc, char** argv) {
    const bool large_map = argc > 1 && std::string_view(argv[1]) == "--large-map";
    GlfwContext glfw;
    Window window(glfw, 1280, 720, "Celeris");
    window.set_icon(path_utils::executable_dir() / "assets" / "icon" / "celeris_icon.png");

    QueueRequest queues;
    queues.graphics_count = 2;
    queues.present_count = 1;
    queues.compute_count = 2;
    queues.graphics_requires_compute = true;
    VulkanEngine engine(glfw, window, queues);
    UI ui(window, engine);

    VulkanResourceLoader loader(engine, 154217728);
    ShaderManager shaders(engine.device());
    ComputePassManager compute(engine.device(), shaders);
    TextureManager textures(engine, loader, compute);
    LightingSystem lighting(engine, compute);
    FrameResources frames(engine, lighting, engine.num_frames_in_flight());
    lighting.set_frame_resources(frames);
    MaterialManager materials(engine, shaders, frames);
    MaterialInstanceManager instances(engine, materials, textures);
    MeshManager meshes(engine, loader);
    ManagerBundle managers(engine, shaders, textures, materials, instances, meshes, compute);

    const auto vehicle = load_vehicle_geometry(
        path_utils::executable_dir() / "configs/vehicles/gazelle_next_sim.yaml"
    );
    const Celeris::CelerisDesc settings{};
    VoxelGrid grid(
        engine.physical_device(),
        engine.device(),
        engine.graphics_queue(),
        compute,
        instances,
        map_settings(vehicle, settings, large_map),
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT
    );

    VulkanSubmitContext mapping(engine.device(), engine.compute_queue(0));
    Celeris autopilot(engine, managers, mapping, grid, vehicle, settings);
    autopilot.odometry_estimator().set_gravity({-0.123099f, 9.78485f, -0.69118f});

    constexpr float exposure = 1.8f;
    Skybox skybox(
        meshes.skybox_cube,
        instances.st_peters_square_night_4k_hdr,
        textures,
        materials.pbr_mp,
        TextureManager::st_peters_square_night_4k_pbr_map_id,
        exposure
    );
    GazelleNext gazelle(meshes, instances, vehicle, exposure);
    CelerisVisualizer visualizer(meshes, instances, autopilot, gazelle);
    CelerisUserController controls(autopilot, visualizer);
    Scene scene;
    scene.add(skybox);
    scene.add(grid);
    scene.add(visualizer);
    skybox.update(scene);
    Renderer renderer(engine, frames);

    Camera camera;
    FPSCameraController flight(camera);
    flight.speed = 20.0f;
    ThirdPersonCameraController follow(camera);
    follow.yaw = -35.0f;
    follow.pitch = -25.0f;
    follow.distance = 14.0f;

    autopilot.start(VulkanSubmitContext(engine.device(), engine.compute_queue(1)));
    double previous_time = glfwGetTime();
    while (!window.should_close()) {
        window.poll_events();
        uint32_t image_index = 0;
        if (!engine.aquire_free_resources(image_index)) {
            continue;
        }

        const double now = glfwGetTime();
        const float elapsed = std::min(static_cast<float>(now - previous_time), 0.1f);
        previous_time = now;

        ui.update_mouse_mode(window);
        ui.begin_frame();
        autopilot.update();
        controls.update(camera, flight);

        using CameraMode = CelerisUserController::CameraControllerMode;
        if (controls.camera_controller_mode() == CameraMode::ThirdPerson) {
            follow.set_target(visualizer.vehicle_position());
            follow.update(window, elapsed);
        } else {
            flight.update(window, elapsed);
        }

        const auto view = frames.update_camera(engine.current_frame(), window, camera);
        lighting.update(engine.current_frame(), window, camera);
        grid.update(window, camera);
        autopilot.update_local_planner();
        visualizer.update(view.proj * view.view, view.viewport);
        record_frame(engine, renderer, scene, ui, image_index);
        engine.submit_graphic_commands(image_index);
        engine.present(image_index);
    }

    autopilot.stop();
    engine.device().wait_idle();
}
