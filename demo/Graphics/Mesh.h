#pragma once

//****************************************************************************************
// Mesh.h
//****************************************************************************************


#include "Vertex.h"

#include <glad/gl.h>

#include <vector>
#include <cstdint>

class Mesh
{
public:
    //========================================================================================
    // Constructor / Destructor
    //========================================================================================
    // ---------- Default constructor and destructor ----------
    Mesh(const std::vector<Vertex> &vertices, const std::vector<uint32_t> &indices);
    ~Mesh();

    // ---------- No copy: two Meshes must never own the same GL handles ----------
    Mesh(const Mesh &) = delete;
    Mesh &operator=(const Mesh &) = delete;

    // ---------- Move: transfer ownership of the handles, null out the source ----------
    Mesh(Mesh &&other) noexcept;
    Mesh &operator=(Mesh &&other) noexcept;

    //========================================================================================
    // Passive ccessors — the renderer reads these, Mesh never draws itself
    //========================================================================================
    GLuint GetVAO() const { return VAO; }
    GLsizei GetIndexCount() const { return indexCount; }

private:
    GLuint VAO = 0;
    GLuint VBO = 0;
    GLuint EBO = 0;
    GLsizei indexCount = 0;
};