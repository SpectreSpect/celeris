#ifndef COMMON_BUFFER_STRUCTURES
#define COMMON_BUFFER_STRUCTURES

#include "hash_table/hash_table_decl.inc"
#include "../voxel_grid/chunk_hash_table/decl.inc"
#include "../voxel_rasterization/counter_hash_table/decl.inc"

#define DIRTY_MESH_FLAG_BIT 1u
#define NEED_GENERATION_FLAG_BIT 2u
#define DIRTY_INFLATE_FLAG_BIT 4u
#define ENQUEUED_FAILED_DIRTY_MESH_FLAG_BIT 8u

struct ChunkMeta { 
    uint used; 
    uint key_lo; 
    uint key_hi; 
    uint dirty_flags; 
};

struct ChunkMeshAlloc {
    uint v_startPage;
    uint v_order;
    uint needV;
    uint i_startPage;
    uint i_order;
    uint needI;
    uint is_valid;
};

struct Node {
    uint page;
    uint next;
};

#define VOXEL_TYPE_BITS 16u
const uint VOXEL_TYPE_MASK = (1u << VOXEL_TYPE_BITS) - 1u;

#define VOXEL_VISABILITY_FLAG_BIT 1u // Определяет, видим ли воксель
#define VOXEL_EASY_OVERWRITE_FLAG_BIT 2u // Определяет, можно ли заменять воксель как будто бы он "воздух" или "вода" в майне
#define VOXEL_INFLATED_BIT 4u // Определяет, пересикает ли воксель раздутые видимые воксели
#define VOXEL_CURVATURE_LIMIT_EXCEEDED_BIT 8u // Определяет, превышает ли воксель лимит кривизны
#define VOXEL_RECENTLY_INSERTED_BIT 16u // Определяет, был ли воксель вставлен в текущем батче записи
#define VOXEL_TERRAIN_CONTINUES_ABOVE_BIT 32u

uint read_voxel_type(uint type_flags) {
    return type_flags & VOXEL_TYPE_MASK;
}

uint read_voxel_flags(uint type_flags) {
    return type_flags >> VOXEL_TYPE_BITS;
}

uint pack_voxel_type_flags(uint type, uint flags) {
    return (flags << VOXEL_TYPE_BITS) | (type & VOXEL_TYPE_MASK);
}

struct VoxelData {
    uint type_flags; // 32u...flags|type...0u
    uint color; // 32u...R|G|B|A...0u
};

#define OVERWRITE_BIT 1u
#define CURVATURE_PRIORITY_OVERWRITE_BIT 2u

struct VoxelWrite {
    ivec4 world_voxel; // xyz use, w unused
    VoxelData voxel_data;
    uint set_flags;
    uint _pad1;
};

struct VoxelWriteUniqueSlot {
    ivec4 world_voxel;
    uint selected_rank;
    uint state;
    uint pad0;
    uint pad1;
};

struct Vertex {
    vec4 pos;
    uint color;
    uint face;
    uint pad0;
    uint pad1;
};

#define VERTEX_SIZE 32u

struct DrawElementsIndirectCommand {
    uint count;
    uint instanceCount;
    uint firstIndex;
    int  baseVertex;
    uint baseInstance;
};

struct BucketHead {
    uint id;
    uint count;
};

#endif
