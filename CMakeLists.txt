cmake_minimum_required(VERSION 3.20)

project(app LANGUAGES CXX)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Optional: silence OpenGL CMP0072 warning on Ubuntu
if(POLICY CMP0072)
  cmake_policy(SET CMP0072 NEW)
endif()

set(OpenGL_GL_PREFERENCE GLVND)

find_package(OpenGL REQUIRED)
find_package(GLEW REQUIRED)
find_package(glfw3 3.3 REQUIRED)
find_package(glm REQUIRED)
find_package(Vulkan REQUIRED)
find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)

include(CTest)
option(CELERIS_BUILD_GPU_TESTS "Build Vulkan integration tests (require a display)" OFF)
option(CELERIS_BUILD_SMAC_BENCHMARK "Enable Nav2 Smac in the app and planner benchmark" OFF)

add_executable(app main.cpp)
add_library(celeris_runtime OBJECT)
target_link_libraries(app PRIVATE celeris_runtime)
set(runtime_target celeris_runtime)

target_sources(${runtime_target} PRIVATE
  ui_elements/terrain_panel.cpp
  voxel_grid_vulkan/generation/chunk_generation_stage.cpp
  voxel_grid_vulkan/terrain/flat_chunk_generator.cpp
  voxel_grid_vulkan/terrain/perlin_chunk_generator.cpp
  voxel_grid_vulkan/terrain/perlin_terrain.cpp
  voxel_grid_vulkan/terrain/chunk_render_sphere.cpp
  voxel_grid_vulkan/terrain/terrain_streaming.cpp
  stb_image_impl.cpp
  vulkan_self/vulkan_engine.cpp
  vulkan_self/colored_string/colored_string.cpp
  vulkan_self/colored_string/multicolor_string.cpp
  vulkan_self/colored_string/colored_string_stream.cpp
  vulkan_self/logger/logger.cpp
  vulkan_self/logger/level_marker.cpp
  vulkan_self/glfw_context.cpp
  vulkan_self/window.cpp
  vulkan_self/vulkan_instance.cpp
  vulkan_self/vulkan_surface.cpp
  vulkan_self/vulkan_physical_device.cpp
  vulkan_self/vulkan_device.cpp
  vulkan_self/vulkan_queue.cpp
  vulkan_self/vulkan_swapchain.cpp
  vulkan_self/vulkan_render_pass.cpp
  vulkan_self/vulkan_framebuffer.cpp
  vulkan_self/vulkan_command_pool.cpp
  vulkan_self/vulkan_command_buffer.cpp
  vulkan_self/vulkan_fence.cpp
  vulkan_self/vulkan_semaphore.cpp
  vulkan_self/vulkan_shader_module.cpp
  vulkan_self/vulkan_buffer.cpp
  vulkan_self/vulkan_buffer_view.cpp
  vulkan_self/vertex_layout_builder.cpp
  vulkan_self/vulkan_memory.cpp
  vulkan_self/vulkan_resource_loader.cpp
  vulkan_self/descriptor_set/descriptor_set_layout_builder.cpp
  vulkan_self/descriptor_set/descriptor_set_layout.cpp
  vulkan_self/descriptor_set/descriptor_pool_builder.cpp
  vulkan_self/descriptor_set/descriptor_pool.cpp
  vulkan_self/descriptor_set/descriptor_set.cpp
  vulkan_self/descriptor_set/descripter_set_writer.cpp
  vulkan_self/image/cpu_image.cpp
  vulkan_self/image/vulkan_image_view.cpp
  vulkan_self/image/vulkan_image.cpp
  vulkan_self/image/vulkan_sampler.cpp
  vulkan_self/image/vulkan_texture_2d.cpp
  vulkan_self/image/cubemap.cpp
  vulkan_self/image/cubemap_array.cpp
  vulkan_self/pipeline/pipeline.cpp
  vulkan_self/pipeline/vulkan_pipeline_layout.cpp
  vulkan_self/pipeline/graphics_pipeline/graphics_pipeline_builder.cpp
  vulkan_self/pipeline/graphics_pipeline/graphics_pipeline.cpp
  vulkan_self/pipeline/compute_pipeline/compute_pipeline.cpp
  renderer/resources/frame_resources.cpp
  camera/camera.cpp
  camera/controllers/fps_camera_controller.cpp
  camera/controllers/third_person_camera_controller.cpp
  vulkan_self/vulkan_image_temp.cpp
  renderer/transform.cpp
  renderer/mesh.cpp
  renderer/mesh_view.cpp
  renderer/render_object.cpp
  renderer/indirect_render_object.cpp
  managers/compute_pass_manager.cpp
  managers/manager_bundle.cpp
  managers/material_instance_manager.cpp
  managers/material_manager.cpp
  managers/mesh_manager.cpp
  managers/shader_manager.cpp
  managers/texture_manager.cpp
  
  vulkan_self/pass/compute_pass/compute_pass.cpp
  vulkan_self/pass/compute_pass/compute_pass_builder.cpp
  vulkan_self/pass/instance/pass_object.cpp
  vulkan_self/pass/instance/pass_instance.cpp
  vulkan_self/pass/instance/pass_writer.cpp
  vulkan_self/pass/material_pass/material_pass.cpp
  vulkan_self/pass/material_pass/material_pass_builder.cpp
  vulkan_self/pass/pipeline_pass.cpp
  vulkan_self/pass/pipeline_pass_builder.cpp
  vulkan_self/pass/instance/slot_pass_object.cpp
  vulkan_self/pass/instance/slot_pass_instance.cpp
  renderer/instanced_render_object.cpp
  renderer/instance_batch.cpp
  renderer/instance_buffer_view.cpp
  renderer/renderer.cpp
  renderer/point_cloud/point_cloud.cpp
  renderer/scene.cpp
  renderer/scene_object.cpp
  renderer/skybox.cpp
  renderer/point_cloud/gicp/gicp_pass.cpp
  renderer/point_cloud/gicp/voxel_point_map.cpp
  renderer/point_cloud/gicp/voxel_map_point_inserter.cpp
  renderer/point_cloud/gicp/voxel_map_point_reseter.cpp
  renderer/point_cloud/gicp/gicp_reductor.cpp
  renderer/point_cloud/point_cloud_mesher.cpp

  renderer/lines/line_cloud.cpp

  imgui_layer.cpp
  renderer/lighting_system/lighting_system.cpp
  voxel_grid_vulkan/voxel_grid.cpp
  voxel_grid_vulkan/shader_helper/shader_helper.cpp
  voxel_grid_vulkan/shader_helper/dispatch_arg.cpp
  voxel_grid_vulkan/shader_helper/value_dispatch_arg.cpp
  voxel_grid_vulkan/shader_helper/buffer_dispatch_arg.cpp
  voxel_grid_vulkan/voxelizator.cpp
  # vulkan_self/buffer_filler.cpp
  renderer/pbr/equirect_to_cubemap_pass.cpp
  renderer/pbr/brdf_lut_pass.cpp
  renderer/pbr/flat_color_texture_pass.cpp
  renderer/mcp/mcp_visualization_texture_pass.cpp
  renderer/pbr/prefilter_map_pass.cpp
  renderer/pbr/irradiance_map_pass.cpp
  renderer/pbr/pbr_maps.cpp
  renderer/pbr/pbr_map_generator.cpp
  renderer/point_cloud/point_cloud_preprocessor.cpp
  a_star/occupancy_grid_3d.cpp
  a_star/a_star.cpp
  a_star/nonholonomic_a_star.cpp
  a_star/reeds_shepp.cpp
  a_star/footprint/footprint.cpp
  a_star/footprint/footprint_visualizer.cpp
  autopilot/spherical_pose_marker.cpp
  autopilot/arrow.cpp
  autopilot/gazelle_next.cpp
  autopilot/vehicle_command_sender.cpp
  autopilot/gamepad_controller.cpp
  autopilot/vehicle_state_receiver.cpp
  autopilot/path_planner.cpp
  autopilot/planner_test_scene.cpp
  autopilot/terrain_path_demo.cpp
  autopilot/terrain_route_overlay.cpp
  autopilot/waypoint_path.cpp
  autopilot/celeris.cpp
  autopilot/celeris_visualizer.cpp
  autopilot/vehicle_geometry.cpp
  voxel_grid_vulkan/voxel_grid_gpu_debugger.cpp
  a_star/unimpended_path_finder.cpp
  a_star/path_intersection_detector.cpp
  vulkan_self/vulkan_submit_context.cpp
  utils/avg_timer.cpp
  a_star/vehicle.cpp
  a_star/local_planner.cpp
  a_star/pure_pursuit_vehicle.cpp
  a_star/pure_pursuit_local_planner.cpp
  vulkan_self/keyboard_input_receiver.cpp
  autopilot/celeris_user_controller.cpp
  autopilot/sensors/imu/imu_receiver.cpp
  autopilot/odometry/odometry_estimator.cpp
  autopilot/sensors/lidar/lidar_scan.cpp
  autopilot/sensors/lidar/lidar_scan_receiver.cpp
  autopilot/sensors/steering_wheel/steering_angle_receiver.cpp
  autopilot/dynamics/ackermann_dynamics.cpp
  autopilot/dynamics/gazelle_simulation.cpp
  autopilot/dynamics/live_vehicle_trajectory.cpp
  autopilot/local_planner/route.cpp
  autopilot/local_planner/rollout.cpp
  autopilot/local_planner/navigation.cpp
  autopilot/local_planner/webots_drive.cpp
  autopilot/gazelle_dynamics_view.cpp
  ui_elements/dynamics_panel.cpp
  autopilot/recorder/lidar_odometry_recorder.cpp
  autopilot/sensors/lidar/lidar_message.cpp
  autopilot/recorder/lidar_message_odometry_recorder.cpp
  autopilot/recorder/lidar_message_odometry_recording.cpp
  autopilot/sensors/lidar/deskewing/lidar_scan_deskewer.cpp
  autopilot/sensors/lidar/deskewing/deskewing_debugger.cpp
  renderer/mcp/mcp_visalizer.cpp
  autopilot/collision/collision_escape_resolver.cpp
  autopilot/celeris/new_celeris.cpp
  autopilot/celeris/new_celeris_visualizer.cpp
  autopilot/celeris/new_celeris_user_controller.cpp
  autopilot/celeris/blocks/point_map_block.cpp
  autopilot/celeris/blocks/sensor_receiver_block.cpp
  autopilot/celeris/blocks/global_planner_block.cpp
  autopilot/sender_server/control_command_sender/control_command_sender.cpp
  autopilot/trajectory/trapezoidal_motion_profile_1d.cpp
)

target_compile_features(${runtime_target} PUBLIC cxx_std_20)

target_compile_definitions(${runtime_target} PUBLIC
  CELERIS_SOURCE_DIR="${CMAKE_SOURCE_DIR}"
)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(${runtime_target} PRIVATE
    -fdiagnostics-color=always
    -fdiagnostics-show-option
    -fdiagnostics-show-caret
  )
endif()

# ---------------- ImGui (FetchContent, no submodule) ----------------

include(FetchContent)

FetchContent_Declare(
  imgui
  GIT_REPOSITORY https://github.com/ocornut/imgui.git
  GIT_TAG v1.90.9
  GIT_SHALLOW TRUE
)

FetchContent_GetProperties(imgui)

if(NOT imgui_POPULATED)
  FetchContent_MakeAvailable(imgui)
endif()

target_sources(${runtime_target} PRIVATE
  ${imgui_SOURCE_DIR}/imgui.cpp
  ${imgui_SOURCE_DIR}/imgui_draw.cpp
  ${imgui_SOURCE_DIR}/imgui_tables.cpp
  ${imgui_SOURCE_DIR}/imgui_widgets.cpp
  ${imgui_SOURCE_DIR}/imgui_demo.cpp

  ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp
  ${imgui_SOURCE_DIR}/backends/imgui_impl_vulkan.cpp
)

target_include_directories(${runtime_target} PUBLIC
  ${imgui_SOURCE_DIR}
  ${imgui_SOURCE_DIR}/backends
)

# ---------------- Vulkan shaders ----------------

find_program(GLSLC_EXECUTABLE
  NAMES
    glslc
    glslc.exe
  HINTS
    "$ENV{VULKAN_SDK}/Bin"
    "$ENV{VULKAN_SDK}/bin"
)

find_program(GLSLANG_VALIDATOR_EXECUTABLE
  NAMES
    glslangValidator
    glslangValidator.exe
  HINTS
    "$ENV{VULKAN_SDK}/Bin"
    "$ENV{VULKAN_SDK}/bin"
)

if(GLSLC_EXECUTABLE)
  set(VULKAN_SHADER_COMPILER "${GLSLC_EXECUTABLE}")
  set(VULKAN_SHADER_COMPILER_KIND "glslc")
elseif(GLSLANG_VALIDATOR_EXECUTABLE)
  set(VULKAN_SHADER_COMPILER "${GLSLANG_VALIDATOR_EXECUTABLE}")
  set(VULKAN_SHADER_COMPILER_KIND "glslangValidator")
else()
  message(FATAL_ERROR
    "Could not find Vulkan shader compiler. "
    "Install Vulkan SDK and make sure glslc/glslangValidator is available. "
    "On Windows, check that VULKAN_SDK points to your Vulkan SDK directory."
  )
endif()

message(STATUS "Vulkan shader compiler: ${VULKAN_SHADER_COMPILER}")
message(STATUS "Vulkan shader compiler kind: ${VULKAN_SHADER_COMPILER_KIND}")

set(SHADERS_SRC_DIR "${CMAKE_SOURCE_DIR}/shaders")
set(SHADERS_BUILD_DIR "${CMAKE_BINARY_DIR}/shaders")

file(GLOB_RECURSE SHADER_SOURCES CONFIGURE_DEPENDS
  "${SHADERS_SRC_DIR}/*.vert"
  "${SHADERS_SRC_DIR}/*.frag"
  "${SHADERS_SRC_DIR}/*.comp"
)

file(GLOB_RECURSE SHADER_INCLUDE_FILES CONFIGURE_DEPENDS
  "${SHADERS_SRC_DIR}/*.inc"
)

function(compile_vulkan_shader source output)
  get_filename_component(output_dir "${output}" DIRECTORY)
  if(VULKAN_SHADER_COMPILER_KIND STREQUAL "glslangValidator")
    set(vulkan_flags -V)
  endif()
  add_custom_command(
    OUTPUT "${output}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${output_dir}"
    COMMAND "${VULKAN_SHADER_COMPILER}" ${vulkan_flags} "-I${SHADERS_SRC_DIR}"
            ${ARGN} "${source}" -o "${output}"
    DEPENDS "${source}" ${SHADER_INCLUDE_FILES}
    COMMENT "Compiling shader ${output}"
    VERBATIM
  )
endfunction()

set(SPIRV_OUTPUTS)
foreach(shader IN LISTS SHADER_SOURCES)
  file(RELATIVE_PATH relative_path "${SHADERS_SRC_DIR}" "${shader}")
  set(output "${SHADERS_BUILD_DIR}/${relative_path}.spv")
  compile_vulkan_shader("${shader}" "${output}")
  list(APPEND SPIRV_OUTPUTS "${output}")
endforeach()

foreach(shader_name IN ITEMS gicp_step gicp_reduce)
  set(output "${SHADERS_BUILD_DIR}/${shader_name}_fp32.comp.spv")
  compile_vulkan_shader("${SHADERS_SRC_DIR}/${shader_name}.comp" "${output}" -DGICP_USE_FLOAT32)
  list(APPEND SPIRV_OUTPUTS "${output}")
endforeach()

if(BUILD_TESTING AND CELERIS_BUILD_GPU_TESTS)
  set(output "${SHADERS_BUILD_DIR}/tests/chunk_generation_order.comp.spv")
  compile_vulkan_shader("${CMAKE_CURRENT_SOURCE_DIR}/tests/terrain/chunk_generation_order.comp" "${output}")
  list(APPEND SPIRV_OUTPUTS "${output}")
endif()

add_custom_target(compile_shaders ALL
  COMMAND ${CMAKE_COMMAND} -E make_directory "${SHADERS_BUILD_DIR}"
  DEPENDS ${SPIRV_OUTPUTS}
  COMMENT "Compiling Vulkan shaders"
)

add_dependencies(app compile_shaders)

add_custom_command(TARGET app POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:app>/shaders"
  COMMAND ${CMAKE_COMMAND} -E copy_directory
          "${SHADERS_BUILD_DIR}"
          "$<TARGET_FILE_DIR:app>/shaders"
  COMMENT "Copying compiled shaders next to app"
)

# ---------------- Assets ----------------

set(ASSETS_SRC "${CMAKE_SOURCE_DIR}/assets")

if(EXISTS "${ASSETS_SRC}")
  add_custom_command(TARGET app POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:app>/assets"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${ASSETS_SRC}"
            "$<TARGET_FILE_DIR:app>/assets"
    COMMENT "Copying assets next to app"
  )
endif()

set(CONFIGS_SRC "${CMAKE_SOURCE_DIR}/configs")

if(EXISTS "${CONFIGS_SRC}")
  add_custom_command(TARGET app POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:app>/configs"
    COMMAND ${CMAKE_COMMAND} -E copy_directory
            "${CONFIGS_SRC}"
            "$<TARGET_FILE_DIR:app>/configs"
    COMMENT "Copying configs next to app"
  )
endif()

# ---------------- Link libraries ----------------

target_link_libraries(${runtime_target} PUBLIC
  glfw
  GLEW::GLEW
  glm::glm
  OpenGL::GL
  Vulkan::Vulkan
  Threads::Threads
  yaml-cpp
)

if(WIN32)
  target_compile_definitions(${runtime_target} PUBLIC NOMINMAX WIN32_LEAN_AND_MEAN)
  set_target_properties(app PROPERTIES WIN32_EXECUTABLE OFF)
endif()

add_library(planner_path_metrics STATIC benchmarks/planner/path_metrics.cpp)
target_compile_features(planner_path_metrics PUBLIC cxx_std_20)
target_link_libraries(planner_path_metrics PUBLIC glm::glm)

add_executable(planning_demo EXCLUDE_FROM_ALL benchmarks/planner/demo.cpp)
target_link_libraries(planning_demo PRIVATE celeris_runtime)
target_include_directories(planning_demo PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_dependencies(planning_demo app)

add_executable(registration_benchmark EXCLUDE_FROM_ALL benchmarks/registration/main.cpp)
target_link_libraries(registration_benchmark PRIVATE celeris_runtime)
target_include_directories(registration_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_dependencies(registration_benchmark app)

add_executable(planner_benchmark
  benchmarks/planner/main.cpp
  benchmarks/planner/preset_runner.cpp
)
target_link_libraries(planner_benchmark PRIVATE celeris_runtime planner_path_metrics)
target_include_directories(planner_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# The benchmark uses the same shaders and vehicle configuration staged by the app.
add_dependencies(planner_benchmark app)

add_executable(mapping_benchmark EXCLUDE_FROM_ALL benchmarks/mapping/main.cpp)
target_link_libraries(mapping_benchmark PRIVATE celeris_runtime)
target_include_directories(mapping_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
add_dependencies(mapping_benchmark app)

if(CELERIS_BUILD_SMAC_BENCHMARK)
  find_package(ament_cmake REQUIRED CONFIG)
  find_package(nav2_smac_planner REQUIRED CONFIG)
  find_package(nav2_costmap_2d REQUIRED CONFIG)
  find_package(rclcpp REQUIRED CONFIG)
  find_package(rclcpp_lifecycle REQUIRED CONFIG)

  add_library(celeris_smac STATIC autopilot/smac_runner.cpp)
  target_compile_features(celeris_smac PUBLIC cxx_std_20)
  target_link_libraries(celeris_smac PUBLIC glm::glm)
  target_compile_definitions(planner_benchmark PRIVATE
    CELERIS_HAS_SMAC=1
    CELERIS_SMAC_VERSION="${nav2_smac_planner_VERSION}"
  )
  set_property(SOURCE autopilot/terrain_path_demo.cpp APPEND PROPERTY
    COMPILE_DEFINITIONS CELERIS_HAS_SMAC=1
  )
  ament_target_dependencies(celeris_smac SYSTEM PUBLIC
    nav2_smac_planner
    nav2_costmap_2d
    rclcpp
    rclcpp_lifecycle
  )
  target_link_libraries(celeris_runtime INTERFACE celeris_smac)

  if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # A desktop launch needs to resolve dependencies of Nav2 itself, including OMPL.
    # DT_RPATH applies to indirect dependencies as well as direct ones.
    find_package(ompl CONFIG QUIET)
    if(TARGET ompl::ompl)
      set(celeris_ompl_runtime_path "$<TARGET_FILE_DIR:ompl::ompl>")
    else()
      set(celeris_ompl_runtime_path "${OMPL_LIBRARY_DIRS}")
    endif()
    foreach(target IN ITEMS app planning_demo planner_benchmark)
      target_link_options(${target} PRIVATE "LINKER:--disable-new-dtags")
      if(ompl_FOUND)
        set_property(TARGET ${target} APPEND PROPERTY BUILD_RPATH "${celeris_ompl_runtime_path}")
      endif()
    endforeach()
  endif()
endif()

add_executable(dynamics_benchmark benchmarks/dynamics/main.cpp)
target_link_libraries(dynamics_benchmark PRIVATE celeris_runtime)
target_include_directories(dynamics_benchmark PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})

if(BUILD_TESTING)
  foreach(model IN ITEMS trajectory assembly planet vehicle simulation live line route drive rollout)
    add_executable(dynamics_${model}_test tests/dynamics/${model}_test.cpp)
    target_compile_features(dynamics_${model}_test PRIVATE cxx_std_20)
    target_include_directories(dynamics_${model}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    add_test(NAME dynamics_${model} COMMAND dynamics_${model}_test)
  endforeach()
  target_link_libraries(dynamics_vehicle_test PRIVATE celeris_runtime)
  target_link_libraries(dynamics_live_test PRIVATE celeris_runtime)
  target_link_libraries(dynamics_line_test PRIVATE glm::glm)
  target_link_libraries(dynamics_route_test PRIVATE celeris_runtime)
  target_link_libraries(dynamics_drive_test PRIVATE celeris_runtime)
  target_link_libraries(dynamics_rollout_test PRIVATE celeris_runtime)
  target_link_libraries(dynamics_simulation_test PRIVATE celeris_runtime)

  add_executable(perlin_terrain_test
    tests/terrain/perlin_terrain_test.cpp
    voxel_grid_vulkan/terrain/perlin_terrain.cpp
  )
  target_compile_features(perlin_terrain_test PRIVATE cxx_std_20)
  target_link_libraries(perlin_terrain_test PRIVATE glm::glm)
  target_include_directories(perlin_terrain_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  add_test(NAME perlin_terrain COMMAND perlin_terrain_test)

  add_executable(planner_path_metrics_test tests/terrain/planner_path_metrics_test.cpp)
  target_link_libraries(planner_path_metrics_test PRIVATE planner_path_metrics)
  target_include_directories(planner_path_metrics_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
  add_test(NAME planner_path_metrics COMMAND planner_path_metrics_test)
endif()

if(BUILD_TESTING AND CELERIS_BUILD_GPU_TESTS)
  function(add_voxel_gpu_test name source)
    add_executable(${name}_test tests/terrain/${source})
    target_link_libraries(${name}_test PRIVATE celeris_runtime)
    target_include_directories(${name}_test PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    # The app stages shaders next to the executable, including on multi-config builds.
    add_dependencies(${name}_test app)
    add_test(NAME ${name} COMMAND ${name}_test)
    set_tests_properties(${name} PROPERTIES
      LABELS gpu
      FAIL_REGULAR_EXPRESSION "Validation Error:"
    )
  endfunction()

  add_voxel_gpu_test(streaming_terrain streaming_terrain_test.cpp)
  target_link_libraries(streaming_terrain_test PRIVATE planner_path_metrics)
  target_sources(streaming_terrain_test PRIVATE benchmarks/planner/preset_runner.cpp)
  add_voxel_gpu_test(chunk_generation chunk_generation_test.cpp)
endif()
