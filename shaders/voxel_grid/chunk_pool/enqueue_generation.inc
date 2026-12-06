#ifndef CELERIS_ENQUEUE_GENERATION
#define CELERIS_ENQUEUE_GENERATION

// Each live chunk can enter this batch once. The list has one slot per chunk in the pool.
bool enqueue_generation_if_needed(uint id) {
    uint flags = atomicAnd(meta[id].dirty_flags, ~NEED_GENERATION_FLAG_BIT);
    if ((flags & NEED_GENERATION_FLAG_BIT) == 0u) {
        return false;
    }

    uint index = atomicAdd(load_list_counter, 1u);
    load_list[index] = id;
    return true;
}

#endif
