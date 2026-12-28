#version 330 core

//========================================================================================
// Attributes
//========================================================================================
// ---------- Vertex inputs (match Vertex.h locations) ----------
layout (location = 0) in vec3 aPosition;   // position
layout (location = 1) in vec3 aNormal;     // normal (unused for flat color)
layout (location = 2) in vec2 aUV;         // uv (unused for flat color)

//========================================================================================
// Uniforms
//========================================================================================
// ---------- Transforms (set by Renderer per frame / per draw) ----------
uniform mat4 uProjection;
uniform mat4 uModel;

//========================================================================================
// Main
//========================================================================================
void main()
{
    gl_Position = uProjection * uModel * vec4(aPosition, 1.0);
}