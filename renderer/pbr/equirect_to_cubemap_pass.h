#pragma once

#include "../../vulkan_self/pass/instance/pass_instance.h"
#include "../../vulkan_self/vulkan_buffer.h"
#include "../../vulkan_self/vulkan_submit_context.h"

#include "../../vulkan_self/logger/logger.h"

class VulkanEngine;
class VulkanTexture2D;
class ComputePassManager;
class Cubemap;

class EquirectToCubemapPass {
public:
    _XCLASS_NAME(EquirectToCubemapPass);

    struct EquirectToCubemapUniform {
        uint32_t image_width;
        uint32_t image_height;
        uint32_t num_layers;
    };

    EquirectToCubemapPass(VulkanEngine& engine, ComputePassManager& compute_pass_manager);

    EquirectToCubemapPass(
        VulkanEngine& engine,
        ComputePassManager& compute_pass_manager,
        VulkanQueue& queue);

    Cubemap generate(VulkanTexture2D& equirectangular_map, uint32_t face_size);

private:
    VulkanEngine& m_engine;

    VulkanBuffer uniform_buffer;

    PassInstance m_equirect_to_cubemap_pass;
    VulkanSubmitContext m_submit;
};
