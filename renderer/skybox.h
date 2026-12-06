#pragma once

#include <cstdint>
#include <filesystem>

#include "../vulkan_self/logger/logger_header.h"
#include "render_object.h"

class ComputePassManager;
class Cubemap;
class MaterialPass;
class Scene;
class SceneObject;
class TextureManager;
class SlotPassInstance;

class Skybox : public RenderObject {
public:
    _XCHILD_NAME(Skybox);

    // A standalone skybox borrows a single cubemap with environment ID zero.
    Skybox(Mesh& mesh, SlotPassInstance& material, Cubemap& environment, float exposure = 1.0f);

    Skybox(
        Mesh& mesh,
        SlotPassInstance& material,
        TextureManager& texture_manager,
        MaterialPass& pbr_material_pass,
        uint32_t environment_map_id,
        float exposure = 1.0f);

    // Upload, conversion, and drawing use the same compute-capable graphics queue.
    static Cubemap load_environment(
        VulkanEngine& engine,
        ComputePassManager& compute,
        const std::filesystem::path& panorama,
        uint32_t face_size);

    static Mesh create_cube(VulkanEngine& engine);

    static Mesh create_cube(VulkanEngine& engine, VulkanResourceLoader& loader);

    void set_environment_map_id(uint32_t environment_map_id);

    uint32_t environment_map_id() const noexcept;

    void set_exposure(float exposure);

    float exposure() const noexcept;

    void update(Scene& scene);

private:
    void update_skybox_material();

    void update_object(SceneObject& scene_object);

    Cubemap* m_single_environment = nullptr;
    TextureManager* m_texture_manager = nullptr;
    MaterialPass* m_pbr_material_pass = nullptr;
    uint32_t m_environment_map_id = 0;
    float m_exposure = 1.0f;
};
