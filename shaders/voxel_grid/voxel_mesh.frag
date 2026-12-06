#version 460

layout(location = 0) in vec3 vNormal;
layout(location = 1) in vec3 vColor;
layout(location = 2) in float vAO;

layout(location = 0) out vec4 FragColor;

layout(std430, set = 0, binding = 0) readonly buffer Materials {
    vec4 tints[];
};

layout(push_constant) uniform PushConstants {
    mat4 model;
    uint material_data_id;
} pc;

void main() {
    vec3 tint = tints[pc.material_data_id].rgb;
    vec3 light = normalize(vec3(-0.45, 0.90, 0.55));
    float diffuse = max(dot(normalize(vNormal), light), 0.0);
    float shade = (0.37 + 0.79 * diffuse) * mix(0.55, 1.0, vAO);
    vec3 linear = vColor * tint * shade;
    vec3 srgb = mix(1.055 * pow(linear, vec3(1.0 / 2.4)) - 0.055, 12.92 * linear,
                    lessThanEqual(linear, vec3(0.0031308)));

    FragColor = vec4(srgb, 1.0);
}
