#pragma once

#include <cstddef>
#include <memory>
#include <span>

#include <glm/vec2.hpp>

#include "../renderer/scene_object.h"

class ComputePassManager;
class Cubemap;
class MaterialManager;
class Mesh;
class VulkanEngine;
struct VehicleGeometry;
struct VehicleState;

/*
    Scene coordinates are metres on XZ. The supplied poses locate the ground
    projection of the rear axle, with zero heading along +X and positive toward +Z.
    The line mesh and render infrastructure must outlive the view.
*/
class GazelleDynamicsView final : public SceneObject {
public:
    GazelleDynamicsView(
        VulkanEngine& engine,
        ComputePassManager& compute,
        MaterialManager& materials,
        Cubemap& environment,
        Mesh& line_quad,
        const VehicleGeometry& vehicle);

    ~GazelleDynamicsView() noexcept override;

    /*
        Inputs are copied on the render thread. A break is the index of the first
        pose after a discontinuity. Indices must be strictly increasing.
    */
    void set_paths(
        std::span<const VehicleState> original,
        std::span<const VehicleState> corrected,
        std::span<const std::size_t> corrected_breaks = {},
        std::span<const std::size_t> original_breaks = {});

    void update(const VehicleState& state, glm::dvec2 render_origin);

    void render(
        Renderer& renderer,
        VulkanCommandBuffer& commands,
        const glm::mat4& world_transform) override;

private:
    struct Resources;
    std::unique_ptr<Resources> m_resources;
};
