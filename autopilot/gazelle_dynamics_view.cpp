#include "gazelle_dynamics_view.h"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

#include "dynamics/states/vehicle_state.h"
#include "gazelle_next.h"
#include "../managers/material_manager.h"
#include "../renderer/lines/line_cloud.h"
#include "../renderer/lines/line_instance.h"
#include "../renderer/material_data_types.h"
#include "../renderer/mesh.h"
#include "../renderer/pbr/brdf_lut_pass.h"
#include "../renderer/pbr/flat_color_texture_pass.h"
#include "../renderer/pbr/irradiance_map_pass.h"
#include "../renderer/pbr/prefilter_map_pass.h"
#include "../renderer/static_mesh_data.h"
#include "../vulkan_self/image/cubemap_array.h"
#include "../vulkan_self/image/vulkan_texture_2d.h"

namespace {
    constexpr glm::vec4 orange(1.0f, 0.26f, 0.015f, 1.0f);
    constexpr glm::vec4 cyan(0.015f, 0.8f, 1.0f, 1.0f);

    Mesh make_mesh(
        VulkanEngine& engine,
        std::vector<float>& vertices,
        std::vector<std::uint32_t>& indices)
    {
        const auto vertex_bytes = Utils::size_bytes(vertices);
        const auto index_bytes = Utils::size_bytes(indices);
        VulkanResourceLoader loader(engine, vertex_bytes + index_bytes);
        return Mesh(engine, loader, vertices.data(), vertex_bytes, indices.data(), index_bytes);
    }

    glm::vec3 on_ground(glm::dvec2 position, float lift = 0.0f) {
        return {static_cast<float>(position.x), lift, static_cast<float>(position.y)};
    }

    void append_path(
        std::vector<LineInstance>& lines,
        std::span<const VehicleState> states,
        std::span<const std::size_t> breaks,
        glm::dvec2 origin,
        glm::vec4 color,
        float lift)
    {
        std::size_t next_break = 0;
        for (std::size_t i = 0; i < states.size(); ++i) {
            if (next_break < breaks.size() && breaks[next_break] == i) {
                ++next_break;
                continue;
            }
            if (i == 0 || states[i - 1].position == states[i].position) {
                continue;
            }
            lines.push_back({
                on_ground(states[i - 1].position - origin, lift),
                on_ground(states[i].position - origin, lift),
                color
            });
        }
        if (next_break != breaks.size()) {
            throw std::invalid_argument("Path breaks must be increasing indices into the path");
        }
    }
}

struct GazelleDynamicsView::Resources {
    VulkanEngine& engine;
    Mesh cube;
    Mesh cylinder;
    VulkanTexture2D brdf_lut;
    VulkanTexture2D white;
    CubemapArray irradiance;
    CubemapArray prefilter;
    SlotPassInstance body_material;
    SlotPassInstance line_material;
    GazelleNext gazelle;
    std::vector<LineCloud> clouds;
    std::vector<bool> dirty;
    std::vector<LineInstance> lines;
    glm::dvec2 path_origin{0.0};
    glm::dvec2 render_origin{0.0};

    Resources(
        VulkanEngine& engine,
        ComputePassManager& compute,
        MaterialManager& materials,
        Cubemap& environment,
        Mesh& line_quad,
        const VehicleGeometry& vehicle)
        :   engine(engine),
            cube(make_mesh(engine, StaticMeshData::cube_vertices, StaticMeshData::cube_indices)),
            cylinder(make_mesh(
                engine,
                StaticMeshData::cylinder_vertices,
                StaticMeshData::cylinder_indices
            )),
            brdf_lut(BrdfLutPass(engine, compute).generate(256, 256)),
            white(FlatColorTexturePass(engine, compute).generate(1, 1, glm::vec4(1.0f))),
            irradiance(
                engine.physical_device(),
                engine.device(),
                VkExtent2D{32, 32},
                VK_FORMAT_R32G32B32A32_SFLOAT,
                1,
                CubemapArray::StorageImageUsage::Enabled,
                1
            ),
            prefilter(
                engine.physical_device(),
                engine.device(),
                VkExtent2D{128, 128},
                VK_FORMAT_R32G32B32A32_SFLOAT,
                1,
                CubemapArray::StorageImageUsage::Enabled
            ),
            body_material(make_body_material(compute, materials, environment)),
            line_material(
                engine,
                materials.descriptor_pool(),
                materials.line_mp,
                sizeof(LineMaterialData),
                engine.num_frames_in_flight()
            ),
            gazelle(cube, cylinder, body_material, vehicle, 1.8f),
            dirty(engine.num_frames_in_flight(), true)
    {
        clouds.reserve(dirty.size());
        for (std::size_t i = 0; i < dirty.size(); ++i) {
            auto& cloud = clouds.emplace_back(engine, line_quad, line_material, 1u);
            cloud.set_material_data(LineMaterialData{glm::vec4(1.0f), 3.5f});
        }
    }

    SlotPassInstance make_body_material(
        ComputePassManager& compute,
        MaterialManager& materials,
        Cubemap& environment)
    {
        IrradiancePass(engine, compute).generate_into(environment, irradiance, 0);
        PrefilterPass(engine, compute).generate_into(environment, prefilter, 0);
        return materials.create_pbr_material(engine, irradiance, prefilter, brdf_lut, white);
    }
};

GazelleDynamicsView::GazelleDynamicsView(
    VulkanEngine& engine,
    ComputePassManager& compute,
    MaterialManager& materials,
    Cubemap& environment,
    Mesh& line_quad,
    const VehicleGeometry& vehicle)
    :   m_resources(std::make_unique<Resources>(
            engine,
            compute,
            materials,
            environment,
            line_quad,
            vehicle
        ))
{
    add_child(m_resources->gazelle);
}

GazelleDynamicsView::~GazelleDynamicsView() noexcept = default;

void GazelleDynamicsView::set_paths(
    std::span<const VehicleState> original,
    std::span<const VehicleState> corrected,
    std::span<const std::size_t> corrected_breaks,
    std::span<const std::size_t> original_breaks)
{
    glm::dvec2 origin(0.0);
    if (!original.empty()) {
        origin = original.front().position;
    } else if (!corrected.empty()) {
        origin = corrected.front().position;
    }

    std::vector<LineInstance> lines;
    lines.reserve(original.size() + corrected.size());
    append_path(lines, original, original_breaks, origin, orange, 0.035f);
    append_path(lines, corrected, corrected_breaks, origin, cyan, 0.055f);
    if (lines.size() > std::numeric_limits<std::uint32_t>::max()) {
        throw std::length_error("Too many trajectory segments for a single draw");
    }

    auto& resources = *m_resources;
    resources.path_origin = origin;
    resources.lines.swap(lines);
    std::fill(resources.dirty.begin(), resources.dirty.end(), true);
}

void GazelleDynamicsView::update(const VehicleState& state, glm::dvec2 render_origin) {
    m_resources->render_origin = render_origin;
    Transform pose;
    pose.position = on_ground(state.position - render_origin);
    pose.rotation = glm::angleAxis(-static_cast<float>(state.heading), glm::vec3(0, 1, 0));
    m_resources->gazelle.set_rear_axle_transform(pose);
    m_resources->gazelle.set_steering_angle(static_cast<float>(state.steering_angle));
}

void GazelleDynamicsView::render(
    Renderer& renderer,
    VulkanCommandBuffer& commands,
    const glm::mat4& world_transform)
{
    auto& resources = *m_resources;
    if (resources.lines.empty()) {
        return;
    }

    // Only this frame's fence has signalled. Never overwrite another frame's instance data.
    const auto frame = resources.engine.current_frame();
    auto& cloud = resources.clouds[frame];
    if (resources.dirty[frame]) {
        cloud.instance_buffer().ensure_capacity(resources.lines.size() * sizeof(LineInstance));
        cloud.set_lines(resources.lines);
        resources.dirty[frame] = false;
    }
    const auto shift = on_ground(resources.path_origin - resources.render_origin);
    cloud.render(renderer, commands, glm::translate(world_transform, shift));
}
