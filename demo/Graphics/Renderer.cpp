//****************************************************************************************
// Renderer.cpp
//****************************************************************************************

#include "Renderer.h"

#include <glad/gl.h>

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <string>
#include <vector>

// ========================================================================================
//  File-local helpers
// ========================================================================================
// ---------- Setup shared vertex attributes on the currently-bound VAO ----------
static void SetupVertexAttributes()
{
    constexpr GLsizei stride = sizeof(Vertex);

    // Position (location 0)
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, stride, (void *)0);
    glEnableVertexAttribArray(0);

    // Normal (location 1)
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, stride, (void *)(sizeof(glm::vec3)));
    glEnableVertexAttribArray(1);

    // UV (location 2)
    glVertexAttribPointer(2, 2, GL_FLOAT, GL_FALSE, stride,
                          (void *)(sizeof(glm::vec3) + sizeof(glm::vec3)));
    glEnableVertexAttribArray(2);
}

// ---------- Unit box: 24 verts (4 per face), 36 indices ----------
static std::vector<Vertex> MakeBoxVertices()
{
    const glm::vec3 n[6] = {
        {0, 0, -1}, {0, 0, 1}, {-1, 0, 0}, {1, 0, 0}, {0, -1, 0}, {0, 1, 0}};

    const float s = 0.5f;

    const glm::vec3 corners[6][4] = {
        {{-s, -s, -s}, {s, -s, -s}, {s, s, -s}, {-s, s, -s}}, // back
        {{-s, -s, s}, {s, -s, s}, {s, s, s}, {-s, s, s}},     // front
        {{-s, -s, -s}, {-s, s, -s}, {-s, s, s}, {-s, -s, s}}, // left
        {{s, -s, -s}, {s, s, -s}, {s, s, s}, {s, -s, s}},     // right
        {{-s, -s, -s}, {s, -s, -s}, {s, -s, s}, {-s, -s, s}}, // bottom
        {{-s, s, -s}, {s, s, -s}, {s, s, s}, {-s, s, s}}      // top
    };

    const glm::vec2 uvs[4] = {
        {0, 0}, {1, 0}, {1, 1}, {0, 1}};

    std::vector<Vertex> v;
    v.reserve(24);

    for (int f = 0; f < 6; ++f)
    {
        for (int i = 0; i < 4; ++i)
            v.push_back({corners[f][i], n[f], uvs[i]});
    }

    return v;
}

static std::vector<uint32_t> MakeBoxIndices()
{
    std::vector<uint32_t> idx;
    idx.reserve(36);

    for (uint32_t f = 0; f < 6; ++f)
    {
        uint32_t base = f * 4;

        idx.push_back(base + 0);
        idx.push_back(base + 1);
        idx.push_back(base + 2);

        idx.push_back(base + 2);
        idx.push_back(base + 3);
        idx.push_back(base + 0);
    }

    return idx;
}

// ---------- Unit circle: triangle fan, radius 0.5, N segments ----------
static std::vector<Vertex> MakeCircleVertices(int segments)
{
    std::vector<Vertex> v;
    v.reserve(segments + 1);

    // Center
    v.push_back({{0, 0, 0}, {0, 0, 1}, {0.5f, 0.5f}});

    // Ring
    const float radius = 0.5f;

    for (int i = 0; i < segments; ++i)
    {
        float t = (float)i / (float)segments * 6.2831853f;

        float x = std::cos(t) * radius;
        float y = std::sin(t) * radius;

        v.push_back({{x, y, 0}, {0, 0, 1}, {x + 0.5f, y + 0.5f}});
    }

    return v;
}

static std::vector<uint32_t> MakeCircleIndices(int segments)
{
    std::vector<uint32_t> idx;
    idx.reserve(segments * 3);

    for (uint32_t i = 1; i <= (uint32_t)segments; ++i)
    {
        uint32_t next = (i % (uint32_t)segments) + 1;

        idx.push_back(0);
        idx.push_back(i);
        idx.push_back(next);
    }

    return idx;
}

// ---------- Generate a local-space capsule perimeter ----------
static std::vector<glm::vec2> MakeCapsulePoints(float radius, float height)
{
    constexpr int SEGMENTS = 16;
    constexpr float PI = 3.14159265359f;

    const float halfHeight = height * 0.5f;

    std::vector<glm::vec2> points;
    points.reserve((SEGMENTS + 1) * 2);

    // Top semicircle.
    for (int i = 0; i <= SEGMENTS; ++i)
    {
        const float angle = PI * i / SEGMENTS;

        points.emplace_back(
            radius * std::cos(angle),
            halfHeight + radius * std::sin(angle));
    }

    // Bottom semicircle.
    for (int i = 0; i <= SEGMENTS; ++i)
    {
        const float angle = PI + PI * i / SEGMENTS;

        points.emplace_back(
            radius * std::cos(angle),
            -halfHeight + radius * std::sin(angle));
    }

    return points;
}


// ========================================================================================
//  Constructor / Destructor
// ========================================================================================
Renderer::Renderer(int screenWidth, int screenHeight)
{
    // ---------------------------------------------------------------------
    // Load shader
    // ---------------------------------------------------------------------
    std::filesystem::path shaderRoot =
        std::filesystem::current_path() / "assets/shaders";

    std::string vertexPath = (shaderRoot / "simple_shader.vert").string();
    std::string fragmentPath = (shaderRoot / "simple_shader.frag").string();

    shader = new Shader(vertexPath.c_str(), fragmentPath.c_str());

    // ---------------------------------------------------------------------
    // Create internal static meshes (filled variants only)
    // ---------------------------------------------------------------------
    boxMesh = std::make_unique<Mesh>(MakeBoxVertices(), MakeBoxIndices());
    circleMesh = std::make_unique<Mesh>(MakeCircleVertices(32), MakeCircleIndices(32));

    // ---------------------------------------------------------------------
    // Create dynamic line buffer
    // ---------------------------------------------------------------------
    glGenVertexArrays(1, &lineVAO);
    glGenBuffers(1, &lineVBO);

    glBindVertexArray(lineVAO);
    glBindBuffer(GL_ARRAY_BUFFER, lineVBO);
    SetupVertexAttributes();
    glBindVertexArray(0);

    // ---------------------------------------------------------------------
    // Create dynamic polygon buffer
    // ---------------------------------------------------------------------
    glGenVertexArrays(1, &polygonVAO);
    glGenBuffers(1, &polygonVBO);

    glBindVertexArray(polygonVAO);
    glBindBuffer(GL_ARRAY_BUFFER, polygonVBO);
    SetupVertexAttributes();
    glBindVertexArray(0);

    // ---------------------------------------------------------------------
    // Initialize viewport and orthographic projection
    // ---------------------------------------------------------------------
    Resize(screenWidth, screenHeight);
}

Renderer::~Renderer()
{
    delete shader;

    if (lineVBO)
        glDeleteBuffers(1, &lineVBO);

    if (lineVAO)
        glDeleteVertexArrays(1, &lineVAO);

    if (polygonVBO)
        glDeleteBuffers(1, &polygonVBO);

    if (polygonVAO)
        glDeleteVertexArrays(1, &polygonVAO);
}

// ========================================================================================
//  Frame
// ========================================================================================
void Renderer::BeginFrame()
{
    // ---------------------------------------------------------------------
    // Clear per-frame queues
    // ---------------------------------------------------------------------
    boxQueue.clear();
    circleQueue.clear();
    lineQueue.clear();
    polygonQueue.clear();

    // ---------------------------------------------------------------------
    // Clear per-frame vertex scratch
    // ---------------------------------------------------------------------
    lineVertices.clear();
    polygonVertices.clear();
}

void Renderer::EndFrame()
{
    // ---------------------------------------------------------------------
    // Execute queues in order: solids first, then polygons, then lines
    // ---------------------------------------------------------------------
    ExecuteBoxDrawCommands();
    ExecuteCircleDrawCommands();
    ExecutePolygonDrawCommands();
    ExecuteLineDrawCommands();
}

void Renderer::Resize(int width, int height)
{
    if (width <= 0 || height <= 0)
        return;

    glViewport(0, 0, width, height);

    // View is defined by pixels-per-unit only. Everything the game
    // draws is in world units; this constant controls zoom.
    constexpr float PIXELS_PER_UNIT = 20.0f;

    float viewWidth = static_cast<float>(width) / PIXELS_PER_UNIT;
    float viewHeight = static_cast<float>(height) / PIXELS_PER_UNIT;

    projection = glm::ortho(
        -viewWidth * 0.5f, viewWidth * 0.5f,
        -viewHeight * 0.5f, viewHeight * 0.5f,
        -1.0f, 1.0f);

    inverseProjection = glm::inverse(projection);
}

glm::vec2 Renderer::ScreenToWorld(
    double mouseX,
    double mouseY,
    int windowWidth,
    int windowHeight,
    int framebufferWidth,
    int framebufferHeight) const
{
    if (windowWidth <= 0 || windowHeight <= 0 ||
        framebufferWidth <= 0 || framebufferHeight <= 0)
        return glm::vec2(0.0f);

    // Convert GLFW window coordinates to framebuffer coordinates.
    float framebufferX = static_cast<float>(mouseX) *
                         static_cast<float>(framebufferWidth) / windowWidth;

    float framebufferY = static_cast<float>(mouseY) *
                         static_cast<float>(framebufferHeight) / windowHeight;

    // Framebuffer coordinates -> NDC.
    float ndcX = (framebufferX / framebufferWidth) * 2.0f - 1.0f;
    float ndcY = 1.0f - (framebufferY / framebufferHeight) * 2.0f;

    // NDC -> World.
    glm::vec4 worldPosition =
        inverseProjection * glm::vec4(ndcX, ndcY, 0.0f, 1.0f);

    if (worldPosition.w != 0.0f)
        worldPosition /= worldPosition.w;

    return glm::vec2(worldPosition.x, worldPosition.y);
}

// ========================================================================================
//  Draw calls — record commands, no GL work
// ========================================================================================
// ---------- Line ----------
void Renderer::DrawLine(const glm::vec3 &start,
                        const glm::vec3 &end,
                        const glm::vec4 &color)
{
    lineQueue.push_back({start, end, color});
}

// ---------- Box (filled) ----------
void Renderer::DrawBox(const glm::mat4 &transform,
                       const glm::vec4 &color)
{
    boxQueue.push_back({boxMesh.get(), transform, color});
}

void Renderer::DrawBox(const glm::vec2 &center,
                       const glm::vec2 &size,
                       float angle,
                       const glm::vec4 &color)
{
    // ---------- Build world position ----------
    glm::vec3 position = glm::vec3(center, 0.0f);

    // ---------- Build rotation axis ----------
    glm::vec3 rotationAxis = glm::vec3(0.0f, 0.0f, 1.0f);

    // ---------- Build scale ----------
    glm::vec3 scale = glm::vec3(size, 1.0f);

    // ---------- Compose transform ----------
    glm::mat4 translationMatrix = glm::translate(glm::mat4(1.0f), position);
    glm::mat4 rotationMatrix = glm::rotate(glm::mat4(1.0f), angle, rotationAxis);
    glm::mat4 scaleMatrix = glm::scale(glm::mat4(1.0f), scale);

    glm::mat4 transform = translationMatrix * rotationMatrix * scaleMatrix;

    DrawBox(transform, color);
}

// ---------- Box (outline) ----------
void Renderer::DrawBoxOutline(const glm::mat4 &transform,
                              const glm::vec2 &size,
                              const glm::vec4 &color)
{
    // ---------- Build the four corners in local space ----------
    const float hx = size.x * 0.5f;
    const float hy = size.y * 0.5f;

    const glm::vec2 corners[4] = {
        {-hx, -hy},
        {hx, -hy},
        {hx, hy},
        {-hx, hy}};

    // ---------- Emit four edges (transform is already scale-applied by caller) ----------
    lineQueue.reserve(lineQueue.size() + 4);

    for (int i = 0; i < 4; ++i)
    {
        const glm::vec2 &a = corners[i];
        const glm::vec2 &b = corners[(i + 1) % 4];

        glm::vec4 worldA = transform * glm::vec4(a, 0.0f, 1.0f);
        glm::vec4 worldB = transform * glm::vec4(b, 0.0f, 1.0f);

        lineQueue.push_back({glm::vec3(worldA.x, worldA.y, 0.0f),
                             glm::vec3(worldB.x, worldB.y, 0.0f),
                             color});
    }
}

void Renderer::DrawBoxOutline(const glm::vec2 &center,
                              const glm::vec2 &size,
                              float angle,
                              const glm::vec4 &color)
{
    // ---------- Build world position ----------
    glm::vec3 position = glm::vec3(center, 0.0f);

    // ---------- Build rotation axis ----------
    glm::vec3 rotationAxis = glm::vec3(0.0f, 0.0f, 1.0f);

    // ---------- Compose transform (size is handled by the corner loop) ----------
    glm::mat4 translationMatrix = glm::translate(glm::mat4(1.0f), position);
    glm::mat4 rotationMatrix = glm::rotate(glm::mat4(1.0f), angle, rotationAxis);

    glm::mat4 transform = translationMatrix * rotationMatrix;

    DrawBoxOutline(transform, size, color);
}

// ---------- Circle (filled) ----------
void Renderer::DrawFillCircle(const glm::mat4 &transform,
                              float radius,
                              const glm::vec4 &color)
{
    // ---------- Build scale from radius (unit circle mesh has radius 0.5) ----------
    glm::vec3 scale = glm::vec3(radius * 2.0f, radius * 2.0f, 1.0f);
    glm::mat4 scaleMatrix = glm::scale(glm::mat4(1.0f), scale);

    // ---------- Compose final transform ----------
    glm::mat4 scaledTransform = transform * scaleMatrix;

    circleQueue.push_back({circleMesh.get(), scaledTransform, color});
}

void Renderer::DrawFillCircle(const glm::vec2 &center,
                              float radius,
                              float angle,
                              const glm::vec4 &color)
{
    // ---------- Build world position ----------
    glm::vec3 position = glm::vec3(center, 0.0f);

    // ---------- Build rotation axis ----------
    glm::vec3 rotationAxis = glm::vec3(0.0f, 0.0f, 1.0f);

    // ---------- Compose transform (position + rotation; size comes from radius) ----------
    glm::mat4 translationMatrix = glm::translate(glm::mat4(1.0f), position);
    glm::mat4 rotationMatrix = glm::rotate(glm::mat4(1.0f), angle, rotationAxis);

    glm::mat4 transform = translationMatrix * rotationMatrix;

    DrawFillCircle(transform, radius, color);
}

// ---------- Circle (outline) ----------

void Renderer::DrawCircle(const glm::mat4 &transform,
                          float radius,
                          const glm::vec4 &color)
{
    //-------------------------------------------------------------------------
    // Circle Outline
    //-------------------------------------------------------------------------
    constexpr int segments = 96;

    lineQueue.reserve(lineQueue.size() + segments + 1);

    for (int i = 0; i < segments; ++i)
    {
        float t0 = (float)i / (float)segments * 6.2831853f;
        float t1 = (float)(i + 1) / (float)segments * 6.2831853f;

        glm::vec2 p0(std::cos(t0) * radius, std::sin(t0) * radius);
        glm::vec2 p1(std::cos(t1) * radius, std::sin(t1) * radius);

        glm::vec4 worldA = transform * glm::vec4(p0, 0.0f, 1.0f);
        glm::vec4 worldB = transform * glm::vec4(p1, 0.0f, 1.0f);

        lineQueue.push_back({glm::vec3(worldA.x, worldA.y, 0.0f),
                             glm::vec3(worldB.x, worldB.y, 0.0f),
                             color});
    }

    //-------------------------------------------------------------------------
    // Rotation Indicator
    //-------------------------------------------------------------------------
    glm::vec4 worldCenter = transform * glm::vec4(0.0f, 0.0f, 0.0f, 1.0f);
    glm::vec4 worldEdge = transform * glm::vec4(radius, 0.0f, 0.0f, 1.0f);

    lineQueue.push_back({glm::vec3(worldCenter.x, worldCenter.y, 0.0f),
                         glm::vec3(worldEdge.x, worldEdge.y, 0.0f),
                         color});
}

void Renderer::DrawCircle(const glm::vec2 &center,
                          float radius,
                          float angle,
                          const glm::vec4 &color)
{
    // ---------- Build world position ----------
    glm::vec3 position = glm::vec3(center, 0.0f);

    // ---------- Build rotation axis ----------
    glm::vec3 rotationAxis = glm::vec3(0.0f, 0.0f, 1.0f);

    // ---------- Compose transform ----------
    glm::mat4 translationMatrix = glm::translate(glm::mat4(1.0f), position);
    glm::mat4 rotationMatrix = glm::rotate(glm::mat4(1.0f), angle, rotationAxis);

    glm::mat4 transform = translationMatrix * rotationMatrix;

    DrawCircle(transform, radius, color);
}

// ---------- Polygon (filled) ----------
void Renderer::DrawFillPolygon(const glm::mat4 &transform,
                               const std::vector<glm::vec2> &points,
                               const glm::vec4 &color)
{
    polygonQueue.push_back({points, transform, color});
}

void Renderer::DrawFillPolygon(const glm::vec2 &center,
                               float angle,
                               const std::vector<glm::vec2> &points,
                               const glm::vec4 &color)
{
    // ---------- Build world position ----------
    glm::vec3 position = glm::vec3(center, 0.0f);

    // ---------- Build rotation axis ----------
    glm::vec3 rotationAxis = glm::vec3(0.0f, 0.0f, 1.0f);

    // ---------- Compose transform ----------
    glm::mat4 translationMatrix = glm::translate(glm::mat4(1.0f), position);
    glm::mat4 rotationMatrix = glm::rotate(glm::mat4(1.0f), angle, rotationAxis);

    glm::mat4 transform = translationMatrix * rotationMatrix;

    DrawFillPolygon(transform, points, color);
}

// ---------- Polygon (outline) ----------
void Renderer::DrawPolygon(const glm::mat4 &transform,
                           const std::vector<glm::vec2> &points,
                           const glm::vec4 &color)
{
    // ---------- Build a closed loop ----------
    if (points.size() < 2)
        return;

    lineQueue.reserve(lineQueue.size() + points.size());

    for (size_t i = 0; i < points.size(); ++i)
    {
        const glm::vec2 &a = points[i];
        const glm::vec2 &b = points[(i + 1) % points.size()];

        glm::vec4 worldA = transform * glm::vec4(a, 0.0f, 1.0f);
        glm::vec4 worldB = transform * glm::vec4(b, 0.0f, 1.0f);

        lineQueue.push_back({glm::vec3(worldA.x, worldA.y, 0.0f),
                             glm::vec3(worldB.x, worldB.y, 0.0f),
                             color});
    }
}

void Renderer::DrawPolygon(const glm::vec2 &center,
                           float angle,
                           const std::vector<glm::vec2> &points,
                           const glm::vec4 &color)
{
    // ---------- Build world position ----------
    glm::vec3 position = glm::vec3(center, 0.0f);

    // ---------- Build rotation axis ----------
    glm::vec3 rotationAxis = glm::vec3(0.0f, 0.0f, 1.0f);

    // ---------- Compose transform ----------
    glm::mat4 translationMatrix = glm::translate(glm::mat4(1.0f), position);
    glm::mat4 rotationMatrix = glm::rotate(glm::mat4(1.0f), angle, rotationAxis);

    glm::mat4 transform = translationMatrix * rotationMatrix;

    DrawPolygon(transform, points, color);
}

// ---------- Capsule (filled) ----------
void Renderer::DrawFillCapsule(
    const glm::mat4 &transform,
    float radius,
    float height,
    const glm::vec4 &color)
{
    const std::vector<glm::vec2> points =
        MakeCapsulePoints(radius, height);

    DrawFillPolygon(transform, points, color);
}

void Renderer::DrawFillCapsule(
    const glm::vec2 &center,
    float radius,
    float height,
    float angle,
    const glm::vec4 &color)
{
    const glm::mat4 translationMatrix =
        glm::translate(glm::mat4(1.0f), glm::vec3(center, 0.0f));

    const glm::mat4 rotationMatrix =
        glm::rotate(
            glm::mat4(1.0f),
            angle,
            glm::vec3(0.0f, 0.0f, 1.0f));

    const glm::mat4 transform =
        translationMatrix * rotationMatrix;

    DrawFillCapsule(transform, radius, height, color);
}

// ---------- Capsule (outline) ----------
void Renderer::DrawCapsule(
    const glm::mat4 &transform,
    float radius,
    float height,
    const glm::vec4 &color)
{
    const std::vector<glm::vec2> points =
        MakeCapsulePoints(radius, height);

    DrawPolygon(transform, points, color);
}

void Renderer::DrawCapsule(
    const glm::vec2 &center,
    float radius,
    float height,
    float angle,
    const glm::vec4 &color)
{
    const glm::mat4 translationMatrix =
        glm::translate(glm::mat4(1.0f), glm::vec3(center, 0.0f));

    const glm::mat4 rotationMatrix =
        glm::rotate(
            glm::mat4(1.0f),
            angle,
            glm::vec3(0.0f, 0.0f, 1.0f));

    const glm::mat4 transform =
        translationMatrix * rotationMatrix;

    DrawCapsule(transform, radius, height, color);
}
// ========================================================================================
//  Execute draw commands — one GL pass per queue
// ========================================================================================
// ---------- Box ----------
void Renderer::ExecuteBoxDrawCommands()
{
    if (boxQueue.empty())
        return;

    shader->use();
    shader->SetMat4("uProjection", projection);

    for (const BoxDrawCommand &cmd : boxQueue)
    {
        shader->SetMat4("uModel", cmd.transform);
        shader->SetVec4("uColor", cmd.color);

        glBindVertexArray(cmd.mesh->GetVAO());
        glDrawElements(GL_TRIANGLES, cmd.mesh->GetIndexCount(), GL_UNSIGNED_INT, 0);
    }
}

// ---------- Circle ----------
void Renderer::ExecuteCircleDrawCommands()
{
    if (circleQueue.empty())
        return;

    shader->use();
    shader->SetMat4("uProjection", projection);

    for (const CircleDrawCommand &cmd : circleQueue)
    {
        shader->SetMat4("uModel", cmd.transform);
        shader->SetVec4("uColor", cmd.color);

        glBindVertexArray(cmd.mesh->GetVAO());
        glDrawElements(GL_TRIANGLES, cmd.mesh->GetIndexCount(), GL_UNSIGNED_INT, 0);
    }
}

// ---------- Polygon ----------
void Renderer::ExecutePolygonDrawCommands()
{
    if (polygonQueue.empty())
        return;

    shader->use();
    shader->SetMat4("uProjection", projection);

    for (const PolygonDrawCommand &cmd : polygonQueue)
    {
        // Rebuild vertex data via fan triangulation
        polygonVertices.clear();

        for (size_t i = 1; i + 1 < cmd.points.size(); ++i)
        {
            glm::vec2 a = cmd.points[0];
            glm::vec2 b = cmd.points[i];
            glm::vec2 c = cmd.points[i + 1];

            polygonVertices.push_back({{a.x, a.y, 0.0f}, {0, 0, 1}, {0, 0}});
            polygonVertices.push_back({{b.x, b.y, 0.0f}, {0, 0, 1}, {0, 0}});
            polygonVertices.push_back({{c.x, c.y, 0.0f}, {0, 0, 1}, {0, 0}});
        }

        glBindBuffer(GL_ARRAY_BUFFER, polygonVBO);

        glBufferData(
            GL_ARRAY_BUFFER,
            (GLsizeiptr)(polygonVertices.size() * sizeof(Vertex)),
            polygonVertices.data(),
            GL_DYNAMIC_DRAW);

        shader->SetMat4("uModel", cmd.transform);
        shader->SetVec4("uColor", cmd.color);

        glBindVertexArray(polygonVAO);
        glDrawArrays(GL_TRIANGLES, 0, (GLsizei)polygonVertices.size());
    }
}

// ---------- Line ----------
void Renderer::ExecuteLineDrawCommands()
{
    if (lineQueue.empty())
        return;

    shader->use();
    shader->SetMat4("uProjection", projection);
    shader->SetMat4("uModel", glm::mat4(1.0f));

    glBindVertexArray(lineVAO);

    // ---------- Flush consecutive runs of the same color separately ----------
    size_t start = 0;

    while (start < lineQueue.size())
    {
        const glm::vec4 color = lineQueue[start].color;

        lineVertices.clear();

        size_t end = start;
        while (end < lineQueue.size() && lineQueue[end].color == color)
        {
            lineVertices.push_back({lineQueue[end].start, {0, 0, 1}, {0, 0}});
            lineVertices.push_back({lineQueue[end].end, {0, 0, 1}, {0, 0}});
            ++end;
        }

        glBindBuffer(GL_ARRAY_BUFFER, lineVBO);
        glBufferData(
            GL_ARRAY_BUFFER,
            (GLsizeiptr)(lineVertices.size() * sizeof(Vertex)),
            lineVertices.data(),
            GL_DYNAMIC_DRAW);

        shader->SetVec4("uColor", color);
        glDrawArrays(GL_LINES, 0, (GLsizei)lineVertices.size());

        start = end;
    }
}