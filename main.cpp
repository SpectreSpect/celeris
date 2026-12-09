#include <algorithm>
#include <cstdint>
#include <optional>

#include "autopilot/planner_test_scene.h"
#include "autopilot/terrain_path_demo.h"
#include "autopilot/terrain_route_overlay.h"
#include "camera/controllers/fps_camera_controller.h"
#include "imgui_layer.h"
#include "managers/compute_pass_manager.h"
#include "managers/material_manager.h"
#include "managers/shader_manager.h"
#include "path_utils.h"
#include "renderer/lighting_system/lighting_system.h"
#include "renderer/material_data_types.h"
#include "renderer/renderer.h"
#include "renderer/resources/frame_resources.h"
#include "renderer/scene.h"
#include "renderer/skybox.h"
#include "ui_elements/terrain_panel.h"
#include "voxel_grid_vulkan/voxel_grid.h"
#include "vulkan_self/vulkan_engine.h"
#include "vulkan_self/vulkan_submit_context.h"

namespace {
    constexpr int chunk_side = 16;
    constexpr int chunk_capacity = 2048;
    constexpr float view_radius_in_chunks = 7.0f;
    constexpr glm::dvec3 test_scene_view(0.0, 30.0, 10.0);

    VoxelGrid::VoxelGridDesc terrain_grid_desc(const VehicleGeometry& vehicle) {
        constexpr float voxel_size = planner_test_scene::voxel_size;
        const auto inflation = Footprint::inflation_for(vehicle, glm::vec3(voxel_size));
        VoxelGrid::VoxelGridDesc desc{
            .chunk_size = glm::ivec3(chunk_side),
            .voxel_size = glm::vec3(voxel_size),
            .count_active_chunks = chunk_capacity,
            .max_quads = 1048576,
            .chunk_hash_table_size_factor = 2.0f,
            .count_evict_buckets = 16,
            .min_free_chunks = 0,
            .tomb_fraction_to_rebuild = 0.25f,
            .eviction_bucket_shell_thickness = 16.0f,
            .mean_count_quads_in_chunk = 256,
            .allocation_retry_list_size = chunk_capacity,
            .buddy_allocator_nodes_factor = 2.0f,
            .render_distance = view_radius_in_chunks * chunk_side * voxel_size,
            .generation_distance = 0,
            .max_write_count = 256,
            .inflation_size = inflation.horizontal,
            .car_height_voxels = inflation.vertical
        };
        desc.terrain_footprint_inflation = true;
        return desc;
    }

    void apply_path_actions(
        const TerrainPanel::PlanningActions& actions,
        const Camera& camera,
        TerrainPathDemo& planning,
        TerrainPanel& panel)
    {
        if (actions.planner) {
            planning.set_planner(*actions.planner);
        }
        if (actions.reference_mode) {
            planning.set_reference_path_mode(*actions.reference_mode);
        }
        if (actions.goal_connection_mode) {
            planning.set_goal_connection_mode(*actions.goal_connection_mode);
        }
        if (actions.motion_direction_policy) {
            planning.set_motion_direction_policy(*actions.motion_direction_policy);
        }
        if (actions.set_start) {
            planning.set_start(camera);
        }
        if (actions.set_goal) {
            planning.set_goal(camera);
        }
        if (actions.build_path && planning.build_path(camera)) {
            panel.pause_animation();
        }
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

int main() {
    GlfwContext glfw;
    Window window(glfw, 1280, 720, "Celeris");
    window.set_icon(path_utils::executable_dir() / "assets" / "icon" / "celeris_icon.png");
    const QueueRequest queues{
        .graphics_count = 2,
        .compute_count = 1,
        .graphics_requires_compute = true
    };
    VulkanEngine engine(glfw, window, queues);
    UI ui(window, engine);

    ShaderManager shaders(engine.device());
    ComputePassManager compute(engine.device(), shaders);
    LightingSystem lighting(engine, compute);
    FrameResources frames(engine, lighting, engine.num_frames_in_flight());
    MaterialManager materials(engine, shaders, frames);
    SlotPassInstance terrain_material(
        engine,
        materials.descriptor_pool(),
        materials.voxel_mesh_mp,
        sizeof(UnlitMaterialData),
        1
    );

    const auto vehicle = load_vehicle_geometry(
        path_utils::executable_dir() / "configs/vehicles/gazelle_next_sim.yaml"
    );
    VoxelGrid grid(
        engine.physical_device(),
        engine.device(),
        engine.graphics_queue(),
        compute,
        terrain_material,
        terrain_grid_desc(vehicle)
    );
    grid.render_object().set_material_data(UnlitMaterialData{glm::vec4(1.0f)});

    const auto panorama =
        path_utils::executable_dir() / "assets/hdr/qwantani_moonrise_puresky_4k.hdr";
    Cubemap environment = Skybox::load_environment(engine, compute, panorama, 1024);
    Mesh sky_cube = Skybox::create_cube(engine);
    auto sky_material = materials.create_skybox_material(engine, environment);
    Skybox skybox(sky_cube, sky_material, environment, 1.8f);

    Mesh line_quad = TerrainRouteOverlay::create_line_quad(engine);
    SlotPassInstance line_material(
        engine,
        materials.descriptor_pool(),
        materials.line_mp,
        sizeof(LineMaterialData),
        TerrainRouteOverlay::material_slots
    );
    TerrainRouteOverlay routes(engine, line_quad, line_material, grid.params().voxel_size);
    TerrainPathDemo planning(
        engine,
        VulkanSubmitContext(engine.device(), engine.graphics_queue()),
        compute,
        grid,
        routes,
        vehicle
    );

    Scene scene;
    scene.add(grid);
    scene.add(skybox);
    scene.add(routes);
    Renderer renderer(engine, frames);

    Camera camera({14.5f, 18.0f, 28.5f});
    camera.front = glm::normalize(glm::vec3(0.55f, -0.46f, -1.0f));
    FPSCameraController flight(camera);
    flight.speed = 22.0f;

    TerrainPanel panel;
    double previous_time = glfwGetTime();

    while (!window.should_close()) {
        window.poll_events();
        uint32_t image_index = 0;
        if (!engine.aquire_free_resources(image_index)) {
            continue;
        }

        const double now = glfwGetTime();
        const float elapsed = static_cast<float>(std::min(now - previous_time, 0.1));
        previous_time = now;
        ui.update_mouse_mode(window);
        ui.begin_frame();
        planning.poll_result();
        const auto actions = panel.update(
            elapsed,
            grid.terrain_world_position(camera),
            {
                .has_start = planning.has_start(),
                .has_goal = planning.has_goal(),
                .busy = planning.busy(),
                .status = planning.status().c_str(),
                .planner = planning.planner(),
                .smac_is_built = TerrainPathDemo::smac_is_built(),
                .reference_mode = planning.reference_path_mode(),
                .goal_connection_mode = planning.goal_connection_mode(),
                .motion_direction_policy = planning.motion_direction_policy()
            },
            planning.test_scene()
        );
        if (actions.search_speed) {
            planning.set_search_speed(*actions.search_speed);
        }

        flight.update(window, elapsed);
        if (planning.busy()) {
            grid.update_terrain_view(window, camera);
        } else {
            std::optional<glm::dvec3> world_view;
            if (actions.scene_change) {
                planning.select_test_scene(actions.scene_change->preset);
                if (actions.scene_change->preset) {
                    world_view = test_scene_view;
                    flight.look_in_direction(-glm::vec3(test_scene_view));
                }
            } else if (actions.pillar_height) {
                planning.place_pillar(camera, *actions.pillar_height);
            }

            planning.update_terrain(window, camera, panel.settings(), world_view);
            if (!actions.scene_change) {
                apply_path_actions(actions, camera, planning, panel);
            }
        }
        frames.update_camera(engine.current_frame(), window, camera);

        record_frame(engine, renderer, scene, ui, image_index);
        engine.submit_graphic_commands(image_index);
        engine.present(image_index);
    }

    planning.stop();
    engine.device().wait_idle();
}
