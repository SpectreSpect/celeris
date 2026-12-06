#ifndef CELERIS_MESH_DIRTY_QUEUE
#define CELERIS_MESH_DIRTY_QUEUE

bool mark_dirty_flags(uint chunk_id, uint dirty_flags) {
    uint previous = atomicOr(enqueued[chunk_id], dirty_flags);
    if ((dirty_flags & ~previous) == 0u) {
        return false;
    }

    atomicOr(meta[chunk_id].dirty_flags, dirty_flags);
    return true;
}

void mark_dirty(uint chunk_id, uint dirty_flags) {
    if (mark_dirty_flags(chunk_id, dirty_flags)) {
        uint index = atomicAdd(dirty_count, 1u);
        dirty_list[index] = chunk_id;
    }
}

void mark_dirty_mesh(uint chunk_id) {
    mark_dirty(chunk_id, DIRTY_MESH_FLAG_BIT);
}

#endif
