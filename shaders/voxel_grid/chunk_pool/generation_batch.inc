#ifndef CELERIS_GENERATION_BATCH
#define CELERIS_GENERATION_BATCH

#include "../../common/buffer_structures.inc"
#include "../../common/utils.inc"

// One workgroup per entry in the load list. A stage only writes its own chunk's voxels.
// Later stages see those writes. Chunk flags and the mesh queue belong to the grid.
layout(std430, binding = 0) readonly buffer LoadList {
    uint load_list_counter;
    uint load_list[];
};
layout(std430, binding = 1) readonly buffer Metadata { ChunkMeta meta[]; };
layout(std430, binding = 2) buffer ChunkVoxels { VoxelData voxels[]; };

uint generation_chunk_id() {
    return load_list[gl_WorkGroupID.x];
}

#endif
