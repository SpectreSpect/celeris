#ifndef MARK_DIRTY
#define MARK_DIRTY

#include "mark_mesh_neighbours.inc"

void mark_inflate(uint chunk_id) {
    if (mark_dirty_flags(chunk_id, DIRTY_INFLATE_FLAG_BIT)) {
        uint index = atomicAdd(to_inflate_count, 1u);
        to_inflate_list[index] = chunk_id;
    }
}

void try_mark_inflate_neighbor(ivec3 position) {
    uint id = find_resident_chunk(position, false);
    if (id != INVALID_ID) {
        mark_inflate(id);
    }
}

void mark_inflate_around(uint chunk_id, ivec3 position) {
    mark_inflate(chunk_id);
    for (int z = -1; z <= 1; ++z) {
        for (int x = -1; x <= 1; ++x) {
            if (x != 0 || z != 0) {
                try_mark_inflate_neighbor(position + ivec3(x, 0, z));
            }
            try_mark_inflate_neighbor(position + ivec3(x, -1, z));
        }
    }
}

#endif
