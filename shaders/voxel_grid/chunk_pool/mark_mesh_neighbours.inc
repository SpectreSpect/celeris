#ifndef CELERIS_MARK_MESH_NEIGHBOURS
#define CELERIS_MARK_MESH_NEIGHBOURS

#include "../chunk_hash_table/lookup_remove.inc"
#include "mesh_dirty_queue.inc"

uint find_resident_chunk(ivec3 position, bool read_only) {
    uvec2 key = pack_key_uvec2(position, u_pack_offset, u_pack_bits);
    uint slot = chunk_hash_table_lookup_hash_table_slot_id(key, read_only);
    if (slot == INVALID_ID) {
        return INVALID_ID;
    }

    uint id = chunk_hash_table_slots[slot].value;
    uint used = read_only ? meta[id].used : atomicAdd(meta[id].used, 0u);
    return used == 1u ? id : INVALID_ID;
}

void mark_resident_mesh(ivec3 position, bool read_only) {
    uint id = find_resident_chunk(position, read_only);
    if (id != INVALID_ID) {
        mark_dirty_mesh(id);
    }
}

void mark_dirty_mesh_around(uint chunk_id, ivec3 position) {
    const ivec3 directions[6] = ivec3[](
        ivec3(1, 0, 0), ivec3(-1, 0, 0), ivec3(0, 1, 0),
        ivec3(0, -1, 0), ivec3(0, 0, 1), ivec3(0, 0, -1)
    );
    mark_dirty_mesh(chunk_id);
    for (int i = 0; i < 6; ++i) {
        mark_resident_mesh(position + directions[i], false);
    }
}

#endif
