#version 440 core
layout(location = 0) in vec3 attr_position;
layout(location = 0) uniform mat4 v;
layout(location = 1) uniform mat4 p;
layout(location = 2) uniform mat4 m2w;
void main() {
    vec4 vertex = vec4(attr_position, 1.0);
    gl_Position = m2w * p * v * vertex;
}