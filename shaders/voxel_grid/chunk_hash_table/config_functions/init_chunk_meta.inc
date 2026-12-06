#ifndef CHUNK_HASH_TABLE_INIT_CHUNK_META
#define CHUNK_HASH_TABLE_INIT_CHUNK_META

void initialize_chunk_metadata(uvec2 key, uint chunk_id) {
    meta[chunk_id].used = 1u;
    meta[chunk_id].key_lo = key.x;
    meta[chunk_id].key_hi = key.y;
    meta[chunk_id].dirty_flags = NEED_GENERATION_FLAG_BIT;
}

void init_chunk_meta(uint slot_id, uvec2 key, uint chunk_id) {
    initialize_chunk_metadata(key, chunk_id);
}

#endif
