#ifndef CELERIS_CHUNK_RENDER_DISTANCE
#define CELERIS_CHUNK_RENDER_DISTANCE

// Compiled by both the terrain residency code and the shaders that select and draw chunks.
vec3 chunk_center_metres(ivec3 chunk, vec3 chunk_size) {
    return (vec3(chunk) + vec3(0.5f)) * chunk_size;
}

bool within_render_distance(vec3 chunk_center, vec3 camera, float radius) {
    vec3 d = chunk_center - camera;
    float squared = fma(d.x, d.x, fma(d.y, d.y, d.z * d.z));
    return radius >= 0.0f && squared <= radius * radius;
}

#endif
