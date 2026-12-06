#include "equirect_to_cubemap_pass.h"

#include "../../managers/compute_pass_manager.h"
#include "../../math_utils.h"
#include "../../vulkan_self/image/cubemap.h"
#include "../../vulkan_self/image/vulkan_texture_2d.h"
#include "../../vulkan_self/vulkan_engine.h"

EquirectToCubemapPass::EquirectToCubemapPass(
    VulkanEngine& engine,
    ComputePassManager& compute_pass_manager)
    :   EquirectToCubemapPass(engine, compute_pass_manager, engine.compute_queue())
{}

EquirectToCubemapPass::EquirectToCubemapPass(
    VulkanEngine& engine,
    ComputePassManager& compute_pass_manager,
    VulkanQueue& queue)
    :   m_engine(engine),
        uniform_buffer(VulkanBuffer::create_host_visible_uniform_buffer(
            engine,
            sizeof(EquirectToCubemapUniform)
        )),
        m_equirect_to_cubemap_pass(
            compute_pass_manager.equirect_to_cubemap_cp,
            compute_pass_manager.descriptor_pool()
        ),
        m_submit(engine.device(), queue)
{}

Cubemap EquirectToCubemapPass::generate(VulkanTexture2D& panorama, uint32_t face_size) {
    LOG_METHOD();
    logger().check(face_size != 0, "Face size must be greater than 0");

    Cubemap cubemap(
        m_engine.physical_device(),
        m_engine.device(),
        {face_size, face_size},
        VK_FORMAT_R32G32B32A32_SFLOAT
    );
    VulkanImageView base_level(
        m_engine.device(),
        cubemap.image(),
        VK_IMAGE_ASPECT_COLOR_BIT,
        0,
        1,
        0,
        Cubemap::face_count,
        VK_IMAGE_VIEW_TYPE_CUBE
    );
    const EquirectToCubemapUniform dimensions{face_size, face_size, Cubemap::face_count};
    uniform_buffer.upload_scalar(dimensions);
    m_equirect_to_cubemap_pass.set_uniform_buffer(0, uniform_buffer);
    m_equirect_to_cubemap_pass.set_texture(1, panorama);
    m_equirect_to_cubemap_pass.set_storage_image_view(2, base_level);

    {
        auto recording = m_submit.record_commands();
        auto& commands = m_submit.command_buffer();
        cubemap.transition_layout(
            commands,
            VK_IMAGE_LAYOUT_GENERAL,
            VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
            VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
            0,
            VK_ACCESS_SHADER_WRITE_BIT,
            0,
            1
        );
        m_equirect_to_cubemap_pass.bind(commands);
        commands.dispatch(math_utils::div_up_u32(face_size, 256), face_size, Cubemap::face_count);
        cubemap.generate_mipmaps(commands);
    }
    m_submit.submit_and_wait();
    return cubemap;
}
