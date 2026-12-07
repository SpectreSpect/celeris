#ifndef CELERIS_TERRAIN_COLUMNS
#define CELERIS_TERRAIN_COLUMNS

ivec3 terrain_chunk_position(uint id) {
    uvec2 key = uvec2(meta[id].key_lo, meta[id].key_hi);
    return unpack_key_to_coord(key, 1u << (pack_bits - 1u), pack_bits);
}

uint terrain_column_start(uint id, ivec2 local_xz) {
    uint layer_stride = uint(chunk_size.x) * uint(chunk_size.y);
    return id * layer_stride * uint(chunk_size.z) + uint(local_xz.y) * layer_stride
        + uint(local_xz.x);
}

// A column can span many chunks. A solid chunk ending below the surface keeps its
// continuation bit, so a missing upper neighbour cannot expose a false horizontal face.
void write_terrain_column(
    uint start,
    int bottom_y,
    int surface_y,
    VoxelData below_plane,
    VoxelData above_plane,
    VoxelData surface)
{
    VoxelData air = VoxelData(pack_voxel_type_flags(0u, VOXEL_EASY_OVERWRITE_FLAG_BIT), 0u);
    uint index = start;
    for (int local_y = 0; local_y < chunk_size.y; ++local_y) {
        int y = bottom_y + local_y;
        VoxelData voxel = air;
        if (y == surface_y) {
            voxel = surface;
        } else if (y < surface_y) {
            voxel = y < 0 ? below_plane : above_plane;
            if (local_y == chunk_size.y - 1) {
                voxel.type_flags |= VOXEL_TERRAIN_CONTINUES_ABOVE_BIT << VOXEL_TYPE_BITS;
            }
        }
        voxels[index] = voxel;
        index += uint(chunk_size.x);
    }
}

#endif
