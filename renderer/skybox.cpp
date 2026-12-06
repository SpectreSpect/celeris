#include "skybox.h"

#include "../managers/texture_manager.h"
#include "../vulkan_self/pass/material_pass/material_pass.h"
#include "../vulkan_self/pass/instance/slot_pass_instance.h"
#include "material_data_types.h"
#include "scene.h"
#include "scene_object.h"
#include "static_mesh_data.h"
#include "pbr/equirect_to_cubemap_pass.h"

Skybox::Skybox(Mesh& mesh, SlotPassInstance& material, Cubemap& environment, float exposure)
    :   RenderObject(mesh, material),
        m_single_environment(&environment),
        m_exposure(exposure)
{
    update_skybox_material();
}

Cubemap Skybox::load_environment(
    VulkanEngine& engine,
    ComputePassManager& compute,
    const std::filesystem::path& panorama,
    uint32_t face_size)
{
    const auto pixels = CpuImage::load_rgba32f_image(panorama);
    VulkanTexture2D texture(
        engine.physical_device(),
        engine.device(),
        pixels.extent2d(),
        pixels.format(),
        1
    );
    {
        VulkanResourceLoader loader(engine, pixels.size_bytes());
        loader.upload_sampled_texture_2d(pixels, texture, VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
        loader.submit();
    }

    EquirectToCubemapPass converter(engine, compute, engine.graphics_queue());
    return converter.generate(texture, face_size);
}

Mesh Skybox::create_cube(VulkanEngine& engine) {
    const auto staging_size = Utils::size_bytes(StaticMeshData::skybox_cube_vertices) +
        Utils::size_bytes(StaticMeshData::skybox_cube_indices);
    VulkanResourceLoader loader(engine, staging_size);
    return create_cube(engine, loader);
}

Mesh Skybox::create_cube(VulkanEngine& engine, VulkanResourceLoader& loader) {
    return Mesh(
        engine,
        loader,
        StaticMeshData::skybox_cube_vertices.data(),
        Utils::size_bytes(StaticMeshData::skybox_cube_vertices),
        StaticMeshData::skybox_cube_indices.data(),
        Utils::size_bytes(StaticMeshData::skybox_cube_indices)
    );
}

Skybox::Skybox(
    Mesh& mesh,
    SlotPassInstance& material,
    TextureManager& texture_manager,
    MaterialPass& pbr_material_pass,
    uint32_t environment_map_id,
    float exposure)
    :   RenderObject(mesh, material),
        m_texture_manager(&texture_manager),
        m_pbr_material_pass(&pbr_material_pass),
        m_environment_map_id(environment_map_id),
        m_exposure(exposure)
{
    update_skybox_material();
}

void Skybox::set_environment_map_id(uint32_t environment_map_id) {
    LOG_METHOD();

    const auto map_count = m_texture_manager ? m_texture_manager->hdr_env_maps.size() : 1;
    logger().check(environment_map_id < map_count, "Skybox environment map id is out of range");
    m_environment_map_id = environment_map_id;
    update_skybox_material();
}

uint32_t Skybox::environment_map_id() const noexcept {
    return m_environment_map_id;
}

void Skybox::set_exposure(float exposure) {
    m_exposure = exposure;
    set_material_data(SkyboxMaterialData{.exposure = m_exposure});
}

float Skybox::exposure() const noexcept {
    return m_exposure;
}

void Skybox::update(Scene& scene) {
    LOG_METHOD();

    update_skybox_material();
    if (!m_pbr_material_pass) {
        return;
    }

    for (SceneObject* scene_object : scene.scene_objects) {
        logger().check(scene_object != nullptr, "Scene contains a null object");
        update_object(*scene_object);
    }
}

void Skybox::update_skybox_material() {
    LOG_METHOD();

    const Cubemap& environment = m_texture_manager
        ? m_texture_manager->hdr_env_maps.at(m_environment_map_id)
        : *m_single_environment;
    material().descripter_set().write_cubemap(1, environment);
    set_material_data(SkyboxMaterialData{.exposure = m_exposure});
}

void Skybox::update_object(SceneObject& scene_object) {
    if (RenderObject* render_object = dynamic_cast<RenderObject*>(&scene_object)) {
        if (
            &render_object->material().pipepline_pass() == m_pbr_material_pass
        ) {
            render_object->edit_material_data<PBRMaterialData>(
                [&](PBRMaterialData& data) {
                    data.set_pbr_map_id(m_environment_map_id);
                }
            );
        }
    }

    for (SceneObject* child : scene_object.children) {
        logger().check(child != nullptr, "Scene object contains a null child");
        update_object(*child);
    }
}
