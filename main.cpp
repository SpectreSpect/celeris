#include <algorithm>
#include <cstdint>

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

namespace {
    constexpr int chunk_side = 16;
    constexpr int chunk_capacity = 2048;

    VoxelGrid::VoxelGridDesc terrain_grid_desc() {
        return {
            .chunk_size = glm::ivec3(chunk_side),
            .voxel_size = glm::vec3(1.0f),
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
            .render_distance = 112.0f,
            .generation_distance = 0,
            .max_write_count = 256,
            .inflation_size = 0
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

    VoxelGrid grid(
        engine.physical_device(),
        engine.device(),
        engine.graphics_queue(),
        compute,
        terrain_material,
        terrain_grid_desc()
    );
    grid.render_object().set_material_data(UnlitMaterialData{glm::vec4(1.0f)});

    const auto panorama =
        path_utils::executable_dir() / "assets/hdr/qwantani_moonrise_puresky_4k.hdr";
    Cubemap environment = Skybox::load_environment(engine, compute, panorama, 1024);
    Mesh sky_cube = Skybox::create_cube(engine);
    auto sky_material = materials.create_skybox_material(engine, environment);
    Skybox skybox(sky_cube, sky_material, environment, 1.8f);
    Scene scene;
    scene.add(grid);
    scene.add(skybox);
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
        panel.update(elapsed, grid.terrain_world_position(camera));
        flight.update(window, elapsed);

        grid.update_terrain(window, camera, panel.settings());
        frames.update_camera(engine.current_frame(), window, camera);

        record_frame(engine, renderer, scene, ui, image_index);
        engine.submit_graphic_commands(image_index);
        engine.present(image_index);
    }

    engine.device().wait_idle();
}
