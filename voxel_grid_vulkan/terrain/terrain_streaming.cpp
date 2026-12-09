#include "../voxel_grid.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

#include "../../camera/camera.h"
#include "../../math_utils.h"
#include "../../vulkan_self/push_constants_structures.h"
#include "../../vulkan_self/window.h"
#include "../shader_helper/buffer_dispatch_arg.h"
#include "flat_chunk_generator.h"
#include "perlin_chunk_generator.h"

namespace {
    glm::dvec2 horizontal_chunk_size(const VoxelGrid::VoxelGridParams& params) {
        return glm::dvec2(params.chunk_size.x, params.chunk_size.z) *
            glm::dvec2(params.voxel_size.x, params.voxel_size.z);
    }

    float rebase_axis(double position, double& origin_chunks, double chunk_size) {
        if (!std::isfinite(position) || !std::isfinite(chunk_size) || chunk_size <= 0) {
            throw std::invalid_argument("Invalid terrain camera position or chunk size");
        }

        constexpr double rebase_distance_chunks = 64;
        if (std::abs(position) < rebase_distance_chunks * chunk_size) {
            return static_cast<float>(position);
        }
        const double shift = std::floor(position / chunk_size);
        origin_chunks += shift;
        return static_cast<float>(std::fma(-shift, chunk_size, position));
    }

    class SurfaceChunkSelection {
    public:
        SurfaceChunkSelection(
            PassInstance& pass,
            VoxelGrid::VoxelGridBuffers& buffers,
            SelectSurfaceChunksPushConstants parameters)
            :   m_pass(pass),
                m_buffers(buffers),
                m_parameters(parameters)
        {
            m_pass.set_storage_buffer(0, buffers.chunk_hash_table);
            m_pass.set_storage_buffer(1, buffers.free_list);
            m_pass.set_storage_buffer(2, buffers.chunk_meta);
            m_pass.set_storage_buffer(3, buffers.enqueued);
            m_pass.set_storage_buffer(4, buffers.dirty_list);
            m_pass.set_storage_buffer(5, buffers.evicted_chunks_list);
            m_pass.set_storage_buffer(6, buffers.load_list);
        }

        void clear_table(VulkanCommandBuffer& commands) {
            dispatch(commands, SelectSurfaceChunksPhase::clear_table, m_parameters.hash_table_size);
            m_buffers.chunk_hash_table.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.evicted_chunks_list.memory_barrier_compute_write_to_compute_write_read(commands);
        }

        void retire(VulkanCommandBuffer& commands) {
            dispatch(commands, SelectSurfaceChunksPhase::retire, m_parameters.capacity);
            m_buffers.chunk_meta.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.enqueued.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.free_list.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.evicted_chunks_list.memory_barrier_compute_write_to_compute_write_read(commands);
        }

        void allocate_and_publish(VulkanCommandBuffer& commands, uint32_t count) {
            dispatch(commands, SelectSurfaceChunksPhase::allocate, count);
            m_buffers.chunk_meta.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.enqueued.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.free_list.memory_barrier_compute_write_to_compute_write_read(commands);

            dispatch(commands, SelectSurfaceChunksPhase::publish, m_parameters.capacity);
            m_buffers.chunk_hash_table.memory_barrier_compute_write_to_compute_write_read(commands);
        }

        void enqueue(VulkanCommandBuffer& commands) {
            dispatch(commands, SelectSurfaceChunksPhase::enqueue, m_parameters.capacity);
            m_buffers.load_list.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.chunk_meta.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.enqueued.memory_barrier_compute_write_to_compute_write_read(commands);
            m_buffers.dirty_list.memory_barrier_compute_write_to_compute_write_read(commands);
        }

    private:
        void dispatch(
            VulkanCommandBuffer& commands,
            SelectSurfaceChunksPhase phase,
            uint32_t count)
        {
            m_parameters.phase = phase;
            m_pass.bind(commands);
            m_pass.push_constants(commands, m_parameters);
            commands.dispatch(math_utils::div_up_u32(count, 256u), 1, 1);
        }

        PassInstance& m_pass;
        VoxelGrid::VoxelGridBuffers& m_buffers;
        SelectSurfaceChunksPushConstants m_parameters;
    };
}

glm::dvec3 VoxelGrid::terrain_world_position(const Camera& camera) const noexcept {
    const auto origin = m_terrain_origin_chunks * horizontal_chunk_size(m_params);
    return glm::dvec3(camera.position) + glm::dvec3(origin.x, 0, origin.y);
}

void VoxelGrid::recycle_window_meshes(VulkanCommandBuffer& commands) {
    m_shader_helper.prepare_dispatch_args(
        commands,
        m_buffers.dispatch_args,
        BufferDispatchArg(&m_buffers.evicted_chunks_list)
    );
    free_evicted_chunks_mesh(commands, m_buffers.dispatch_args);
    prepare_return_free_alloc_nodes(commands, m_buffers.dispatch_args);
    return_free_alloc_nodes(commands, m_buffers.dispatch_args);
    reset_dirty_count(commands);
}

void VoxelGrid::prepare_mesh_buffers_for_compute(VulkanCommandBuffer& commands) {
    m_buffers.global_vertex_buffer.memory_barrier(
        commands,
        VK_PIPELINE_STAGE_VERTEX_INPUT_BIT,
        VK_ACCESS_VERTEX_ATTRIBUTE_READ_BIT,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
        VK_ACCESS_SHADER_WRITE_BIT
    );
    m_buffers.global_index_buffer.memory_barrier(
        commands,
        VK_PIPELINE_STAGE_VERTEX_INPUT_BIT,
        VK_ACCESS_INDEX_READ_BIT,
        VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
        VK_ACCESS_SHADER_WRITE_BIT
    );
}

struct VoxelGrid::TerrainUpdate {
    terrain::ChunkRenderSphere previous;
    terrain::ChunkRenderSphere next;
    glm::dvec2 origin_chunks;
    glm::vec3 local_position;
    glm::mat4 view_projection;
    bool membership_changed;
    bool refresh_all;
    int max_source_y = std::numeric_limits<int>::max();

    [[nodiscard]]
    bool changes_chunks() const noexcept {
        return refresh_all || membership_changed;
    }
};

VoxelGrid::TerrainUpdate VoxelGrid::prepare_terrain_update(
    const Camera& camera,
    float aspect,
    bool source_changed,
    std::optional<glm::dvec3> world_view) const
{
    Camera local_camera = camera;
    const auto position = world_view.value_or(glm::dvec3(camera.position));
    auto origin_chunks = world_view ? glm::dvec2(0) : m_terrain_origin_chunks;
    const auto size = horizontal_chunk_size(m_params);
    local_camera.position.x = rebase_axis(position.x, origin_chunks.x, size.x);
    local_camera.position.y = static_cast<float>(position.y);
    local_camera.position.z = rebase_axis(position.z, origin_chunks.y, size.y);

    const terrain::ChunkRenderSphere empty;
    const bool rebased = origin_chunks != m_terrain_origin_chunks;
    const auto previous = rebased ? empty : m_terrain_region.value_or(empty);
    const auto region = terrain::select_render_sphere(
        local_camera.position,
        m_params.render_distance,
        glm::vec3(m_params.chunk_size) * m_params.voxel_size,
        m_params.count_active_chunks,
        previous
    );
    const bool membership_changed = !m_terrain_region || rebased || region.membership_changed;
    return {
        .previous = previous,
        .next = region.next,
        .origin_chunks = origin_chunks,
        .local_position = local_camera.position,
        .view_projection = local_camera.get_projection_matrix(aspect) * local_camera.get_view_matrix(),
        .membership_changed = membership_changed,
        .refresh_all = (membership_changed && !region.has_overlap) ||
            source_changed || m_regeneration_requested
    };
}

void VoxelGrid::select_terrain_chunks(VulkanCommandBuffer& commands, const TerrainUpdate& update) {
    reset_load_list_counter(commands);
    if (!update.membership_changed) {
        request_resident_generation(commands);
        return;
    }

    SurfaceChunkSelection selection(
        m_pass_instances.select_surface_chunks_pi,
        m_buffers,
        SelectSurfaceChunksPushConstants{
            .first = update.next.bounds.first,
            .phase = SelectSurfaceChunksPhase::clear_table,
            .last = update.next.bounds.last,
            .capacity = m_params.count_active_chunks,
            .camera = update.next.camera,
            .radius = update.next.radius,
            .previous_camera = update.previous.camera,
            .previous_radius = update.previous.radius,
            .chunk_size = glm::vec3(m_params.chunk_size) * m_params.voxel_size,
            .refresh_all = update.refresh_all,
            .hash_table_size = m_params.chunk_hash_table_size,
            .pack_bits = math_utils::BITS
        }
    );

    selection.clear_table(commands);
    selection.retire(commands);
    if (!update.refresh_all) {
        recycle_window_meshes(commands);
    }
    selection.allocate_and_publish(commands, update.next.bounds.volume());
    selection.enqueue(commands);
}

void VoxelGrid::record_terrain_update(
    VulkanCommandBuffer& commands,
    const TerrainUpdate& update,
    ChunkGenerationStage& initializer)
{
    if (update.changes_chunks()) {
        prepare_mesh_buffers_for_compute(commands);
        if (update.refresh_all && m_terrain_region) {
            // All meshes are being replaced. Avoid holding two generations of allocations.
            reset_mesh_pool(commands);
        }
        select_terrain_chunks(commands, update);
        generate_queued_chunks(commands, initializer);
        if (m_params.terrain_footprint_inflation) {
            // Generation and sphere selection already queue the affected one-chunk halo.
            inflate_chunks(commands, m_buffers.dirty_list, true, update.max_source_y);
        }
        build_mesh_from_dirty(commands, math_utils::BITS, math_utils::OFFSET, true);
    }
    record_terrain_draw(commands, update.view_projection, update.local_position);
}

void VoxelGrid::record_terrain_draw(
    VulkanCommandBuffer& commands,
    const glm::mat4& view_projection,
    glm::vec3 camera_position)
{
    m_buffers.indirect_cmds.memory_barrier(
        commands,
        VK_PIPELINE_STAGE_DRAW_INDIRECT_BIT,
        VK_ACCESS_INDIRECT_COMMAND_READ_BIT,
        VK_PIPELINE_STAGE_TRANSFER_BIT | VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
        VK_ACCESS_TRANSFER_WRITE_BIT | VK_ACCESS_SHADER_WRITE_BIT
    );
    build_indirect_draw_commands_frustum(
        commands,
        view_projection,
        camera_position,
        math_utils::BITS,
        math_utils::OFFSET
    );
}

void VoxelGrid::update_terrain_view(const Window& window, const Camera& camera) {
    std::lock_guard lock(m_compute_mutex);
    const float aspect = static_cast<float>(window.width()) / window.height();
    const auto view_projection = camera.get_projection_matrix(aspect) * camera.get_view_matrix();
    if (view_projection == m_terrain_view_projection) {
        return;
    }

    {
        auto scope = m_command_buffer.begin_scope();
        record_terrain_draw(m_command_buffer, view_projection, camera.position);
    }
    submit_compute_commands();
    m_terrain_view_projection = view_projection;
}

void VoxelGrid::submit_terrain_update(
    Camera& camera,
    const TerrainUpdate& update,
    ChunkGenerationStage& initializer)
{
    if (update.changes_chunks() || update.view_projection != m_terrain_view_projection) {
        {
            auto scope = m_command_buffer.begin_scope();
            record_terrain_update(m_command_buffer, update, initializer);
        }
        submit_compute_commands();
    }

    m_regeneration_requested = false;
    m_terrain_origin_chunks = update.origin_chunks;
    camera.position = update.local_position;
    m_terrain_region = update.next;
    m_terrain_view_projection = update.view_projection;
}

void VoxelGrid::update_terrain(
    Window& window,
    Camera& camera,
    const terrain::Settings& settings)
{
    std::lock_guard lock(m_compute_mutex);
    apply_pending_generation_changes();
    const auto* previous = std::get_if<terrain::Settings>(&m_terrain_source);
    const bool changed = !previous || *previous != settings;
    const float aspect = static_cast<float>(window.width()) / window.height();
    auto update = prepare_terrain_update(camera, aspect, changed);
    const bool limit_inflation = m_params.terrain_footprint_inflation &&
        update.changes_chunks() && !m_generation.has_additional_stages();
    if (!m_terrain_region || changed || limit_inflation) {
        const auto heights = terrain::voxel_height_range(settings, m_params.voxel_size.y);
        if (limit_inflation) {
            update.max_source_y = heights.max_y;
        }
    }

    terrain::PerlinChunkGenerator perlin(
        m_pass_instances.generate_perlin_chunks_pi,
        m_buffers.terrain_noise_origins,
        settings,
        update.next.bounds
    );
    if (!m_terrain_noise_origins_valid || update.origin_chunks != m_terrain_origin_chunks ||
        !update.next.bounds.same_columns(update.previous.bounds) || !previous ||
        settings.scale != previous->scale || settings.offset_x != previous->offset_x ||
        settings.offset_z != previous->offset_z) {
        // If a stage throws during recording, re-upload for the next requested window.
        m_terrain_noise_origins_valid = false;
        perlin.upload_noise_origins(update.origin_chunks, horizontal_chunk_size(m_params));
    }

    submit_terrain_update(camera, update, perlin);
    m_terrain_source = settings;
    m_terrain_noise_origins_valid = true;
}

void VoxelGrid::update_flat_terrain(
    Window& window,
    Camera& camera,
    std::span<const terrain::Pillar> pillars,
    std::optional<glm::dvec3> world_view)
{
    std::lock_guard lock(m_compute_mutex);
    apply_pending_generation_changes();
    const auto* previous = std::get_if<Pillars>(&m_terrain_source);
    const bool changed = !previous || !std::ranges::equal(pillars, *previous);
    const float aspect = static_cast<float>(window.width()) / window.height();
    auto update = prepare_terrain_update(camera, aspect, changed, world_view);
    if (m_params.terrain_footprint_inflation &&
        update.changes_chunks() && !m_generation.has_additional_stages()) {
        std::int64_t top = 0;
        for (const auto& pillar : pillars) {
            if (pillar.height > 0) {
                top = std::max(top, pillar.top());
            }
        }
        update.max_source_y = static_cast<int>(
            std::min(top - 1, std::int64_t{std::numeric_limits<int>::max()})
        );
    }

    Pillars next;
    if (changed) {
        next.assign(pillars.begin(), pillars.end());
    }
    terrain::FlatChunkGenerator flat(
        m_pass_instances.generate_flat_chunks_pi,
        m_buffers.terrain_pillars,
        m_uploaded_pillar_count.value_or(0)
    );
    if (changed || !m_uploaded_pillar_count || update.origin_chunks != m_terrain_origin_chunks) {
        m_uploaded_pillar_count.reset();
        flat.upload_pillars(pillars, update.origin_chunks, m_params.chunk_size);
    }

    submit_terrain_update(camera, update, flat);
    if (changed) {
        m_terrain_source = std::move(next);
    }
    m_uploaded_pillar_count = flat.pillar_count();
}
