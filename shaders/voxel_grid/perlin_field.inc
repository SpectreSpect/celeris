#ifndef CELERIS_PERLIN_FIELD_INC
#define CELERIS_PERLIN_FIELD_INC

// Shared with the CPU terrain sampler. X and Z use all 32 bits of their lattice key.
// Only the animated third dimension wraps after 256 lattice cells.
uint terrain_gradient_hash(uvec2 cell, uint layer) {
    uint h = cell.x * 0x8da6b343u ^ cell.y * 0xd8163841u ^ layer * 0xcb1ab31fu;
    h ^= h >> 16;
    h *= 0x7feb352du;
    h ^= h >> 15;
    h *= 0x846ca68bu;
    return h ^ (h >> 16);
}

vec3 terrain_gradient(uint hash) {
    uint g = hash % 12u;
    float a = (g & 1u) == 0u ? 1.0f : -1.0f;
    float b = (g & 2u) == 0u ? 1.0f : -1.0f;
    if (g < 4u) {
        return vec3(a, b, 0.0f);
    }
    if (g < 8u) {
        return vec3(a, 0.0f, b);
    }
    return vec3(0.0f, a, b);
}

// Value and two exact horizontal derivatives (in lattice coordinates).
vec3 terrain_noise(uvec2 origin, vec2 horizontal, float slice) {
    ivec2 cell = ivec2(floor(horizontal));
    vec3 f = vec3(fract(horizontal), fract(slice));
    vec3 fade = f * f * f * (f * (6.0f * f - 15.0f) + 10.0f);
    vec3 df = 30.0f * f * f * (f - 1.0f) * (f - 1.0f);
    uint first_layer = uint(floor(mod(slice, 256.0f)));
    vec3 sample_value = vec3(0.0f);

    for (int k = 0; k < 2; ++k) {
        float wk = k == 1 ? fade.z : 1.0f - fade.z;
        uint layer = (first_layer + uint(k)) & 255u;
        for (int j = 0; j < 2; ++j) {
            float wj = j == 1 ? fade.y : 1.0f - fade.y;
            float dj = j == 1 ? df.y : -df.y;
            for (int i = 0; i < 2; ++i) {
                float wi = i == 1 ? fade.x : 1.0f - fade.x;
                float di = i == 1 ? df.x : -df.x;
                uvec2 key = origin + uvec2(cell) + uvec2(i, j);
                vec3 gradient = terrain_gradient(terrain_gradient_hash(key, layer));
                float plane = dot(gradient, f - vec3(i, j, k));

                sample_value.x += wk * wj * wi * plane;
                sample_value.y += wk * wj * (di * plane + wi * gradient.x);
                sample_value.z += wk * wi * (dj * plane + wj * gradient.y);
            }
        }
    }
    return sample_value;
}

// Linear RGB bytes. The ocean-blue middle stop keeps the foothills saturated.
// A small berry-red accent keeps the transition from blue to coral chromatic.
uint terrain_albedo(float noise, float slope_ratio) {
    vec3 asphalt = vec3(2.0f, 3.0f, 5.0f);
    vec3 ocean = vec3(1.0f, 36.0f, 105.0f);
    vec3 sky = vec3(13.0f, 157.0f, 255.0f);
    vec3 berry = vec3(109.0f, 7.0f, 59.0f);
    vec3 coral = vec3(255.0f, 20.0f, 11.0f);

    vec3 base = mix(asphalt, ocean, smoothstep(-0.65f, -0.02f, noise));
    base = mix(base, sky, smoothstep(-0.02f, 0.65f, noise));
    float red = smoothstep(0.50f, 1.0f, slope_ratio);
    vec3 rgb = mix(base, coral, red);
    rgb = mix(rgb, berry, 1.6f * red * (1.0f - red));

    uvec3 bytes = uvec3(floor(rgb + 0.5f));
    return (bytes.x << 24) | (bytes.y << 16) | (bytes.z << 8) | 255u;
}

struct TerrainColumn {
    int height;
    uint color;
    float meters;
};

TerrainColumn sample_terrain_column(
    ivec2 local_voxel_xz, vec2 voxel_size_xz, float voxel_height,
    float amplitude, float scale, uvec2 noise_lattice_origin, vec2 noise_fraction,
    float slice, float steep_slope)
{
    vec2 horizontal = vec2(local_voxel_xz) * voxel_size_xz / scale + noise_fraction;
    vec3 noise = terrain_noise(noise_lattice_origin, horizontal, slice);
    float meters = amplitude * noise.x;
    float slope = (amplitude / scale) * length(vec2(noise.y, noise.z));
    float level = amplitude > 0.0f ? noise.x : -1.0f;
    TerrainColumn column;
    column.height = int(floor(meters / voxel_height + 0.5f));
    column.color = terrain_albedo(level, slope / steep_slope);
    column.meters = meters;
    return column;
}

#endif
