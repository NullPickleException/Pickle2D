//****************************************************************************************
// Mesh.cpp
//****************************************************************************************


#include "Mesh.h"

//========================================================================================
// Constructor / Destructor
//========================================================================================
Mesh::Mesh(const std::vector<Vertex> &vertices, const std::vector<uint32_t> &indices)
    : indexCount(static_cast<GLsizei>(indices.size()))
{
    //---------------------------------------------------------------------
    // 1. Create GPU objects
    //---------------------------------------------------------------------
    glGenVertexArrays(1, &VAO);
    glGenBuffers(1, &VBO);
    glGenBuffers(1, &EBO);

    glBindVertexArray(VAO);

    //---------------------------------------------------------------------
    // 2. Upload vertex data
    //---------------------------------------------------------------------
    glBindBuffer(GL_ARRAY_BUFFER, VBO);
    glBufferData(
        GL_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(vertices.size() * sizeof(Vertex)),
        vertices.data(),
        GL_STATIC_DRAW);

    //---------------------------------------------------------------------
    // 3. Upload index data
    //---------------------------------------------------------------------
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, EBO);
    glBufferData(
        GL_ELEMENT_ARRAY_BUFFER,
        static_cast<GLsizeiptr>(indices.size() * sizeof(uint32_t)),
        indices.data(),
        GL_STATIC_DRAW);

    //---------------------------------------------------------------------
    // 4. Configure vertex attributes
    //---------------------------------------------------------------------
    constexpr GLsizei stride = sizeof(Vertex);

    // Offsets expressed as (total size) - (bytes after the field)
    constexpr size_t positionOffset = 0;
    constexpr size_t normalOffset = sizeof(Vertex) - sizeof(glm::vec3) - sizeof(glm::vec2);
    constexpr size_t uvOffset = sizeof(Vertex) - sizeof(glm::vec2);

    // ---------- Position attribute (location 0) ----------
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void *)positionOffset);
    glEnableVertexAttribArray(0);

    // ---------- Normal attribute (location 1) ----------
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void *)normalOffset);
    glEnableVertexAttribArray(1);

    // ---------- UV attribute (location 2) ----------
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride, (void *)uvOffset);
    glEnableVertexAttribArray(2);

    //---------------------------------------------------------------------
    // Unbind the VAO
    //---------------------------------------------------------------------
    glBindVertexArray(0);
}

Mesh::~Mesh()
{
    if (EBO)
        glDeleteBuffers(1, &EBO);
    if (VBO)
        glDeleteBuffers(1, &VBO);
    if (VAO)
        glDeleteVertexArrays(1, &VAO);
}

//========================================================================================
// Move constructor
//========================================================================================
Mesh::Mesh(Mesh &&other) noexcept
    : VAO(other.VAO),
      VBO(other.VBO),
      EBO(other.EBO),
      indexCount(other.indexCount)
{
    //---------------------------------------------------------------------
    // Empty the source so its destructor does not release our handles
    //---------------------------------------------------------------------
    other.VAO = 0;
    other.VBO = 0;
    other.EBO = 0;
    other.indexCount = 0;
}

//========================================================================================
// Move assignment
//========================================================================================
Mesh &Mesh::operator=(Mesh &&other) noexcept
{
    if (this != &other)
    {
        //---------------------------------------------------------------------
        // 1. Release our current handles
        //---------------------------------------------------------------------
        if (EBO)
            glDeleteBuffers(1, &EBO);
        if (VBO)
            glDeleteBuffers(1, &VBO);
        if (VAO)
            glDeleteVertexArrays(1, &VAO);

        //---------------------------------------------------------------------
        // 2. Take ownership of the source's handles
        //---------------------------------------------------------------------
        VAO = other.VAO;
        VBO = other.VBO;
        EBO = other.EBO;
        indexCount = other.indexCount;

        //---------------------------------------------------------------------
        // 3. Empty the source
        //---------------------------------------------------------------------
        other.VAO = 0;
        other.VBO = 0;
        other.EBO = 0;
        other.indexCount = 0;
    }

    return *this;
}
