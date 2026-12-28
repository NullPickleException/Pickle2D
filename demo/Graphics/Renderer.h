#pragma once

//****************************************************************************************
// Renderer.h
//****************************************************************************************

#include "Shader.h"
#include "Mesh.h"
#include "Vertex.h"

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <memory>
#include <vector>

class Renderer
{
public:
    //========================================================================================
    //  Constructor / Destructor
    //========================================================================================
    Renderer(int screenWidth, int screenHeight);
    ~Renderer();

    //========================================================================================
    //  Frame
    //========================================================================================
    void BeginFrame();
    void EndFrame();

    void Resize(int width, int height);

    glm::vec2 ScreenToWorld(
        double mouseX,
        double mouseY,
        int windowWidth,
        int windowHeight,
        int framebufferWidth,
        int framebufferHeight) const;

    //========================================================================================
    //  Draw calls
    //========================================================================================
    // ---------- Line ----------
    void DrawLine(const glm::vec3 &start,
                  const glm::vec3 &end,
                  const glm::vec4 &color);

    // ---------- Box ----------
    // Filled
    void DrawBox(const glm::mat4 &transform,
                 const glm::vec4 &color);

    void DrawBox(const glm::vec2 &center,
                 const glm::vec2 &size,
                 float angle,
                 const glm::vec4 &color);

    // Outline (wireframe) — routed through the line queue
    void DrawBoxOutline(const glm::mat4 &transform,
                        const glm::vec2 &size,
                        const glm::vec4 &color);

    void DrawBoxOutline(const glm::vec2 &center,
                        const glm::vec2 &size,
                        float angle,
                        const glm::vec4 &color);

    // ---------- Circle ----------
    // Filled
    void DrawFillCircle(const glm::mat4 &transform,
                        float radius,
                        const glm::vec4 &color);

    void DrawFillCircle(const glm::vec2 &center,
                        float radius,
                        float angle,
                        const glm::vec4 &color);

    // Outline (ring) — routed through the line queue
    void DrawCircle(const glm::mat4 &transform,
                    float radius,
                    const glm::vec4 &color);

    void DrawCircle(const glm::vec2 &center,
                    float radius,
                    float angle,
                    const glm::vec4 &color);

    // ---------- Polygon ----------
    // Filled (points are local-space; transform places them in the world)
    void DrawFillPolygon(const glm::mat4 &transform,
                         const std::vector<glm::vec2> &points,
                         const glm::vec4 &color);

    void DrawFillPolygon(const glm::vec2 &center,
                         float angle,
                         const std::vector<glm::vec2> &points,
                         const glm::vec4 &color);

    // Outline (closed line loop) — routed through the line queue
    void DrawPolygon(const glm::mat4 &transform,
                     const std::vector<glm::vec2> &points,
                     const glm::vec4 &color);

    void DrawPolygon(const glm::vec2 &center,
                     float angle,
                     const std::vector<glm::vec2> &points,
                     const glm::vec4 &color);

    // ---------- Capsule ----------
    // Filled
    void DrawFillCapsule(
        const glm::mat4 &transform,
        float radius,
        float height,
        const glm::vec4 &color);

    void DrawFillCapsule(
        const glm::vec2 &center,
        float radius,
        float height,
        float angle,
        const glm::vec4 &color);

    // Outline
    void DrawCapsule(
        const glm::mat4 &transform,
        float radius,
        float height,
        const glm::vec4 &color);

    void DrawCapsule(
        const glm::vec2 &center,
        float radius,
        float height,
        float angle,
        const glm::vec4 &color);

private:
    //========================================================================================
    //  Draw Command Structs
    //========================================================================================
    struct BoxDrawCommand
    {
        Mesh *mesh;
        glm::mat4 transform;
        glm::vec4 color;
    };

    struct CircleDrawCommand
    {
        Mesh *mesh;
        glm::mat4 transform;
        glm::vec4 color;
    };

    struct LineDrawCommand
    {
        glm::vec3 start;
        glm::vec3 end;
        glm::vec4 color;
    };

    struct PolygonDrawCommand
    {
        std::vector<glm::vec2> points;
        glm::mat4 transform;
        glm::vec4 color;
    };

    //========================================================================================
    //  Draw Queues
    //========================================================================================
    std::vector<LineDrawCommand> lineQueue;
    std::vector<BoxDrawCommand> boxQueue;
    std::vector<CircleDrawCommand> circleQueue;
    std::vector<PolygonDrawCommand> polygonQueue;

    //========================================================================================
    //  Dynamic Buffers (rebuilt per frame)
    //========================================================================================
    GLuint lineVAO = 0;
    GLuint lineVBO = 0;
    std::vector<Vertex> lineVertices;

    GLuint polygonVAO = 0;
    GLuint polygonVBO = 0;
    std::vector<Vertex> polygonVertices;

    //========================================================================================
    //  Internal meshes (static, created once) — filled variants only
    //========================================================================================
    std::unique_ptr<Mesh> boxMesh;
    std::unique_ptr<Mesh> circleMesh;

    //========================================================================================
    //  Shader / Projection
    //========================================================================================
    Shader *shader = nullptr;
    glm::mat4 projection = glm::mat4(1.0f);
    glm::mat4 inverseProjection = glm::mat4(1.0f);

    //========================================================================================
    //  Execute Draw Commands
    //========================================================================================
    void ExecuteLineDrawCommands();
    void ExecuteBoxDrawCommands();
    void ExecuteCircleDrawCommands();
    void ExecutePolygonDrawCommands();
};