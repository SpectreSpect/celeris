#ifndef CELERIS_GUIDE_INFLATION
#define CELERIS_GUIDE_INFLATION

struct VoxelLookupCache {
    bool valid;
    bool found;
    ivec3 chunk_coord;
    uint chunk_id;
};

void init_voxel_lookup_cache(out VoxelLookupCache cache) {
    cache.valid = false;
    cache.found = false;
    cache.chunk_coord = ivec3(0);
    cache.chunk_id = INVALID_ID;
}

bool cached_chunk_contains(VoxelLookupCache cache, ivec3 pos, out ivec3 local_pos) {
    if (!cache.valid) return false;

    local_pos = pos - cache.chunk_coord * u_chunk_dim.xyz;
    return all(greaterThanEqual(local_pos, ivec3(0))) &&
           all(lessThan(local_pos, u_chunk_dim.xyz));
}

uint voxel_flags(ivec3 pos, inout VoxelLookupCache cache) {
    ivec3 local_pos;
    if (cached_chunk_contains(cache, pos, local_pos)) {
        if (!cache.found) return 0u;

        VoxelData voxel_data = voxel_data_in_chunk(cache.chunk_id, local_pos);
        return read_voxel_flags(voxel_data.type_flags);
    }

    ivec3 chunk_pos = floor_div(pos, u_chunk_dim.xyz);
    local_pos = pos - chunk_pos * u_chunk_dim.xyz;

    cache.valid = true;
    cache.found = false;
    cache.chunk_coord = chunk_pos;
    cache.chunk_id = INVALID_ID;

    uvec2 key = pack_key_uvec2(chunk_pos, u_pack_offset, u_pack_bits);
    uint slot_id = chunk_hash_table_lookup_hash_table_slot_id(key, true);
    if (slot_id == INVALID_ID) return 0u;

    cache.found = true;
    cache.chunk_id = chunk_hash_table_slots[slot_id].value;

    VoxelData voxel_data = voxel_data_in_chunk(cache.chunk_id, local_pos);
    return read_voxel_flags(voxel_data.type_flags);
}

bool is_blocking_voxel(ivec3 pos, inout VoxelLookupCache cache) {
    uint flags = voxel_flags(pos, cache);
    return (flags & (
        VOXEL_VISABILITY_FLAG_BIT |
        VOXEL_INFLATED_BIT |
        VOXEL_CURVATURE_LIMIT_EXCEEDED_BIT
    )) != 0u;
}

bool has_guide_clearance(ivec3 pos, int radius, inout VoxelLookupCache cache) {
    if (radius <= 0) return true;

    for (int z = -radius; z <= radius; ++z) {
        for (int x = -radius; x <= radius; ++x) {
            if (is_blocking_voxel(pos + ivec3(x, 0, z), cache)) return false;
        }
    }
    return true;
}

#endif
