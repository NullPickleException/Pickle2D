
//********************************************************************************
// Application.cpp
//********************************************************************************

#include "Application.h"

#include "World.h"
#include "Body.h"
#include "Shape.h"
#include "Constants.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <glm/glm.hpp>

#include <iostream>
#include <cstdlib>
#include <memory>
#include <vector>
#include <cmath>
#include <algorithm>
#include <utility>

//========================================================================================
// Settings
//========================================================================================

const unsigned int SCREEN_WIDTH = 800;
const unsigned int SCREEN_HEIGHT = 600;

//========================================================================================
// Chain Settings
//========================================================================================

constexpr uint32_t CHAIN_BODY_COUNT = 8;

constexpr float CHAIN_RADIUS = 1.25f;
constexpr float CHAIN_GAP = 0.1f;
constexpr float CHAIN_SPACING = CHAIN_RADIUS * 2.0f + CHAIN_GAP;

constexpr float CHAIN_START_X = -44.0f;
constexpr float CHAIN_START_Y = 10.0f;

constexpr float CHAIN_PULL_FORCE = 100.0f;

//========================================================================================
// Floor & Wall Settings
//========================================================================================

constexpr float FLOOR_WIDTH = 40.0f;
constexpr float FLOOR_HEIGHT = 1.0f;

constexpr float FLOOR_X = 0.0f;
constexpr float FLOOR_Y = -15.0f;

constexpr float WALL_WIDTH = 1.0f;
constexpr float WALL_HEIGHT = 30.0f;

constexpr float LEFT_WALL_X = -20.6f;
constexpr float RIGHT_WALL_X = 20.6f;
constexpr float WALL_Y = 0.0f;

//========================================================================================
// Spawn Settings
//========================================================================================

constexpr float SPAWN_SCALE = 0.8f;

constexpr float SPAWN_BOX_WIDTH = 1.0f * SPAWN_SCALE;
constexpr float SPAWN_BOX_HEIGHT = 1.0f * SPAWN_SCALE;

constexpr float SPAWN_CIRCLE_RADIUS = 1.00f * SPAWN_SCALE;

constexpr float SPAWN_CAPSULE_RADIUS = 0.5f * SPAWN_SCALE;
constexpr float SPAWN_CAPSULE_HEIGHT = 2.0f * SPAWN_SCALE;

constexpr float SPAWN_MASS = 1.0f;

//========================================================================================
// Pyramid Settings
//========================================================================================

constexpr uint32_t PYRAMID_BASE_COUNT = 45;
constexpr float PYRAMID_GAP = 0.02f;

//========================================================================================
// Colors
//========================================================================================

const glm::vec4 DYNAMIC_BODY_COLOR = glm::vec4(0.25f, 0.65f, 0.85f, 1.0f);
const glm::vec4 STATIC_BODY_COLOR = glm::vec4(0.95f, 0.55f, 0.20f, 1.0f);
const glm::vec4 COLLIDING_COLOR = glm::vec4(0.95f, 0.2f, 0.2f, 1.0f);
const glm::vec4 JOINT_COLOR = glm::vec4(0.8f, 0.8f, 0.8f, 1.0f);
const glm::vec4 ROTATION_COLOR = glm::vec4(0.95f, 0.75f, 0.25f, 1.0f);
const glm::vec4 SLEEPING_BODY_COLOR = glm::vec4(0.65f, 0.3f, 0.85f, 1.0f);
const glm::vec4 AABB_COLOR = glm::vec4(0.2f, 1.0f, 0.3f, 1.0f);

//========================================================================================
// Pyramid Spawning
//========================================================================================

void SpawnPyramid(World &world,
                  const Vec2 &position,
                  uint32_t baseCount)
{
    if (baseCount == 0)
        return;

    const float horizontalSpacing = SPAWN_BOX_WIDTH + PYRAMID_GAP;
    const float verticalSpacing = SPAWN_BOX_HEIGHT + PYRAMID_GAP;

    //-------------------------------------------------------------------------
    // Spawn From Bottom Row To Top Row
    //-------------------------------------------------------------------------

    for (uint32_t row = 0; row < baseCount; row++)
    {
        const uint32_t rowCount = baseCount - row;

        const float startX =
            position.x + row * horizontalSpacing * 0.5f;

        const float rowY =
            position.y + SPAWN_BOX_HEIGHT * 0.5f + row * verticalSpacing;

        for (uint32_t column = 0; column < rowCount; column++)
        {
            BodyDefinition definition;

            definition.position = Vec2(
                startX + column * horizontalSpacing,
                rowY);

            definition.rotation = 0.0f;

            definition.shape = std::make_unique<BoxShape>(
                SPAWN_BOX_WIDTH,
                SPAWN_BOX_HEIGHT);

            definition.mass = SPAWN_MASS;

            definition.linearDamping = 0.3f;
            definition.angularDamping = 1.5f;

            world.AddBody(std::move(definition));
        }
    }

    std::cout
        << "Spawned pyramid: "
        << (baseCount * (baseCount + 1)) / 2
        << " boxes"
        << std::endl;
}

//========================================================================================
// Constructor
//========================================================================================

Application::Application()
{
    //-------------------------------------------------------------------------
    // GLFW Initialization & Configuration
    //-------------------------------------------------------------------------

    glfwInit();

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);

#ifdef __APPLE__
    glfwWindowHint(GLFW_OPENGL_FORWARD_COMPAT, GL_TRUE);
#endif

    //-------------------------------------------------------------------------
    // GLFW Window Creation
    //-------------------------------------------------------------------------

    window = glfwCreateWindow(
        SCREEN_WIDTH,
        SCREEN_HEIGHT,
        "2D Physics Engine",
        NULL,
        NULL);

    if (window == NULL)
    {
        std::cout << "Failed to create GLFW window" << std::endl;
        glfwTerminate();
        std::exit(1);
    }

    glfwMakeContextCurrent(window);

    //-------------------------------------------------------------------------
    // GLAD Initialization
    //-------------------------------------------------------------------------

    if (!gladLoadGL(glfwGetProcAddress))
    {
        std::cout << "Failed to initialize GLAD" << std::endl;
        glfwTerminate();
        std::exit(1);
    }

    //-------------------------------------------------------------------------
    // Configure OpenGL State
    //-------------------------------------------------------------------------

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);

    //-------------------------------------------------------------------------
    // Create Renderer
    //-------------------------------------------------------------------------

    int fbWidth, fbHeight;
    glfwGetFramebufferSize(window, &fbWidth, &fbHeight);

    renderer = std::make_unique<Renderer>(fbWidth, fbHeight);

    //-------------------------------------------------------------------------
    // Create World
    //-------------------------------------------------------------------------

    world = std::make_unique<World>(Vec2(0.0f, -9.8f));

    //-------------------------------------------------------------------------
    // Create Chain Bodies
    //-------------------------------------------------------------------------

    for (uint32_t i = 0; i < CHAIN_BODY_COUNT; i++)
    {
        BodyDefinition definition;

        definition.position = Vec2(
            CHAIN_START_X,
            CHAIN_START_Y - i * CHAIN_SPACING);

        definition.rotation = 0.0f;
        definition.shape = std::make_unique<CircleShape>(CHAIN_RADIUS);

        definition.mass = (i == 0) ? 0.0f : 1.0f;

        if (i == 0)
        {
            definition.type = BodyType::STATIC;
        }
        else
        {
            definition.linearDamping = 0.05f;
            definition.angularDamping = 0.5f;
        }

        world->AddBody(std::move(definition));
    }

    //-------------------------------------------------------------------------
    // Connect Chain Bodies With Distance Joints
    //-------------------------------------------------------------------------

    chainJointIds.reserve(CHAIN_BODY_COUNT - 1);

    for (uint32_t i = 0; i + 1 < CHAIN_BODY_COUNT; i++)
    {
        const BodyId bodyA = world->GetBodyId(i);
        const BodyId bodyB = world->GetBodyId(i + 1);

        DistanceJointDefinition jointDefinition;

        jointDefinition.bodyA = bodyA;
        jointDefinition.bodyB = bodyB;

        jointDefinition.localAnchorA = Vec2(0.0f, 0.0f);
        jointDefinition.localAnchorB = Vec2(0.0f, 0.0f);

        jointDefinition.length = CHAIN_SPACING;

        const JointId jointId = world->AddDistanceJoint(jointDefinition);

        if (jointId.index != UINT32_MAX)
            chainJointIds.push_back(jointId);
    }

    //-------------------------------------------------------------------------
    // Create Static Floor
    //-------------------------------------------------------------------------

    BodyDefinition floorDefinition;

    floorDefinition.position = Vec2(FLOOR_X, FLOOR_Y);
    floorDefinition.rotation = 0.0f;

    floorDefinition.shape = std::make_unique<BoxShape>(
        FLOOR_WIDTH,
        FLOOR_HEIGHT);

    floorDefinition.mass = 0.0f;
    floorDefinition.type = BodyType::STATIC;

    world->AddBody(std::move(floorDefinition));

    //-------------------------------------------------------------------------
    // Create Static Walls
    //-------------------------------------------------------------------------

    BodyDefinition leftWallDefinition;

    leftWallDefinition.position = Vec2(LEFT_WALL_X, WALL_Y);
    leftWallDefinition.rotation = 0.0f;

    leftWallDefinition.shape = std::make_unique<BoxShape>(
        WALL_WIDTH,
        WALL_HEIGHT);

    leftWallDefinition.mass = 0.0f;
    leftWallDefinition.type = BodyType::STATIC;

    world->AddBody(std::move(leftWallDefinition));

    BodyDefinition rightWallDefinition;

    rightWallDefinition.position = Vec2(RIGHT_WALL_X, WALL_Y);
    rightWallDefinition.rotation = 0.0f;

    rightWallDefinition.shape = std::make_unique<BoxShape>(
        WALL_WIDTH,
        WALL_HEIGHT);

    rightWallDefinition.mass = 0.0f;
    rightWallDefinition.type = BodyType::STATIC;

    world->AddBody(std::move(rightWallDefinition));
}

//========================================================================================
// Destructor
//========================================================================================

Application::~Application()
{
    world.reset();
    renderer.reset();

    if (window)
    {
        glfwDestroyWindow(window);
        glfwTerminate();
    }
}

//========================================================================================
// Run
//========================================================================================

void Application::Run()
{
    while (!glfwWindowShouldClose(window))
    {
        //-------------------------------------------------------------------------
        // Per-Frame Time Logic
        //-------------------------------------------------------------------------

        const float currentFrame = static_cast<float>(glfwGetTime());

        deltaTime = currentFrame - lastFrame;
        lastFrame = currentFrame;

        //-------------------------------------------------------------------------
        // FPS Accumulation
        //-------------------------------------------------------------------------

        frameCount++;
        fpsTimer += deltaTime;

        //-------------------------------------------------------------------------
        // Input
        //-------------------------------------------------------------------------

        ProcessInput();

        //-------------------------------------------------------------------------
        // Update & Render
        //-------------------------------------------------------------------------

        Update();
        Render();

        //-------------------------------------------------------------------------
        // Swap Buffers & Poll Events
        //-------------------------------------------------------------------------

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    Shutdown();
}

//========================================================================================
// Input
//========================================================================================

void Application::ProcessInput()
{
    //-------------------------------------------------------------------------
    // Close on Escape
    //-------------------------------------------------------------------------

    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    //-------------------------------------------------------------------------
    // Get Framebuffer Dimensions
    //-------------------------------------------------------------------------

    int fbWidth, fbHeight;
    glfwGetFramebufferSize(window, &fbWidth, &fbHeight);

    //-------------------------------------------------------------------------
    // Update Renderer
    //-------------------------------------------------------------------------

    if (fbWidth > 0 && fbHeight > 0)
        renderer->Resize(fbWidth, fbHeight);

    //-------------------------------------------------------------------------
    // Keyboard Input
    //-------------------------------------------------------------------------

    static bool wasCPressed = false;
    static bool wasPPressed = false;
    static bool wasFPressed = false;

    const bool cPressed = glfwGetKey(window, GLFW_KEY_C) == GLFW_PRESS;
    const bool pPressed = glfwGetKey(window, GLFW_KEY_P) == GLFW_PRESS;
    const bool fPressed = glfwGetKey(window, GLFW_KEY_F) == GLFW_PRESS;

    //-------------------------------------------------------------------------
    // F Key: Toggle Debug Mode
    //-------------------------------------------------------------------------

    if (fPressed && !wasFPressed)
        isDebugMode = !isDebugMode;

    //-------------------------------------------------------------------------
    // Print Benchmark Information
    //-------------------------------------------------------------------------

    if (cPressed && !wasCPressed)
    {
        const float fps = (fpsTimer > 0.0f)
                              ? static_cast<float>(frameCount) / fpsTimer
                              : 0.0f;

        std::cout
            << "\n========== Physics Benchmark ==========\n"
            << "FPS: " << fps << '\n'
            << "=======================================\n";

        world->Log();

        frameCount = 0;
        fpsTimer = 0.0f;
    }

    //-------------------------------------------------------------------------
    // Mouse Input
    //-------------------------------------------------------------------------

    static bool wasLeftPressed = false;
    static bool wasRightPressed = false;
    static bool wasMiddlePressed = false;

    const bool leftPressed =
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS;

    const bool rightPressed =
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS;

    const bool middlePressed =
        glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS;

    const bool ctrlPressed =
        glfwGetKey(window, GLFW_KEY_LEFT_CONTROL) == GLFW_PRESS ||
        glfwGetKey(window, GLFW_KEY_RIGHT_CONTROL) == GLFW_PRESS;

    //-------------------------------------------------------------------------
    // Mouse Button Press Events
    //-------------------------------------------------------------------------

    const bool leftJustPressed = leftPressed && !wasLeftPressed;
    const bool rightJustPressed = rightPressed && !wasRightPressed;
    const bool middleJustPressed = middlePressed && !wasMiddlePressed;

    //-------------------------------------------------------------------------
    // Convert Mouse Position To World Coordinates
    //-------------------------------------------------------------------------

    if (fbWidth > 0 && fbHeight > 0)
    {
        int windowWidth, windowHeight;
        glfwGetWindowSize(window, &windowWidth, &windowHeight);

        double mouseX, mouseY;
        glfwGetCursorPos(window, &mouseX, &mouseY);

        const glm::vec2 worldPosition = renderer->ScreenToWorld(
            mouseX,
            mouseY,
            windowWidth,
            windowHeight,
            fbWidth,
            fbHeight);

        const Vec2 spawnPosition(worldPosition.x, worldPosition.y);

        //-------------------------------------------------------------------------
        // Capsule Spawn Input
        //-------------------------------------------------------------------------

        const bool spawnCapsule =
            middleJustPressed ||
            (ctrlPressed && (leftJustPressed || rightJustPressed));

        if (spawnCapsule)
        {
            BodyDefinition definition;

            definition.position = spawnPosition;
            definition.rotation = 0.0f;

            definition.shape = std::make_unique<CapsuleShape>(
                SPAWN_CAPSULE_RADIUS,
                SPAWN_CAPSULE_HEIGHT);

            definition.mass = SPAWN_MASS;

            definition.linearDamping = 0.3f;
            definition.angularDamping = 1.5f;

            world->AddBody(std::move(definition));
        }

        //-------------------------------------------------------------------------
        // Left Click: Spawn Box
        //-------------------------------------------------------------------------

        else if (leftJustPressed)
        {
            BodyDefinition definition;

            definition.position = spawnPosition;
            definition.rotation = 0.0f;

            definition.shape = std::make_unique<BoxShape>(
                SPAWN_BOX_WIDTH,
                SPAWN_BOX_HEIGHT);

            definition.mass = SPAWN_MASS;

            definition.linearDamping = 0.3f;
            definition.angularDamping = 1.5f;

            world->AddBody(std::move(definition));
        }

        //-------------------------------------------------------------------------
        // Right Click: Spawn Circle
        //-------------------------------------------------------------------------

        else if (rightJustPressed)
        {
            BodyDefinition definition;

            definition.position = spawnPosition;
            definition.rotation = 0.0f;

            definition.shape = std::make_unique<CircleShape>(
                SPAWN_CIRCLE_RADIUS);

            definition.mass = SPAWN_MASS;

            definition.linearDamping = 0.3f;
            definition.angularDamping = 1.5f;

            world->AddBody(std::move(definition));
        }

        //-------------------------------------------------------------------------
        // P Key: Spawn Pyramid
        //-------------------------------------------------------------------------

        if (pPressed && !wasPPressed)
        {
            SpawnPyramid(
                *world,
                spawnPosition,
                PYRAMID_BASE_COUNT);
        }
    }

    wasLeftPressed = leftPressed;
    wasRightPressed = rightPressed;
    wasMiddlePressed = middlePressed;

    wasCPressed = cPressed;
    wasPPressed = pPressed;
    wasFPressed = fPressed;

    //-------------------------------------------------------------------------
    // Apply Force To Last Chain Body
    //-------------------------------------------------------------------------

    const BodyId lastChainBody =
        world->GetBodyId(CHAIN_BODY_COUNT - 1);

    Vec2 force(0.0f, 0.0f);

    if (glfwGetKey(window, GLFW_KEY_W) == GLFW_PRESS)
        force.y += CHAIN_PULL_FORCE;

    if (glfwGetKey(window, GLFW_KEY_S) == GLFW_PRESS)
        force.y -= CHAIN_PULL_FORCE;

    if (glfwGetKey(window, GLFW_KEY_A) == GLFW_PRESS)
        force.x -= CHAIN_PULL_FORCE;

    if (glfwGetKey(window, GLFW_KEY_D) == GLFW_PRESS)
        force.x += CHAIN_PULL_FORCE;

    if (force.x != 0.0f || force.y != 0.0f)
        world->ApplyForce(lastChainBody, force);
}

//========================================================================================
// Update
//========================================================================================

void Application::Update()
{
    constexpr float FIXED_TIME_STEP = 1.0f / 120.0f;
    constexpr float MAX_FRAME_TIME = 0.25f;
    constexpr uint32_t MAX_PHYSICS_STEPS = 8;

    static float accumulator = 0.0f;

    //-------------------------------------------------------------------------
    // Accumulate Frame Time
    //-------------------------------------------------------------------------

    accumulator += std::min(deltaTime, MAX_FRAME_TIME);

    //-------------------------------------------------------------------------
    // Prevent Spiral Of Death
    //-------------------------------------------------------------------------

    const float maximumAccumulatedTime =
        FIXED_TIME_STEP * MAX_PHYSICS_STEPS;

    accumulator = std::min(accumulator, maximumAccumulatedTime);

    //-------------------------------------------------------------------------
    // Fixed Timestep Simulation
    //-------------------------------------------------------------------------

    uint32_t stepCount = 0;

    while (accumulator >= FIXED_TIME_STEP &&
           stepCount < MAX_PHYSICS_STEPS)
    {
        world->Step(FIXED_TIME_STEP);

        accumulator -= FIXED_TIME_STEP;
        stepCount++;
    }
}

//========================================================================================
// Render
//========================================================================================

void Application::Render()
{
    //-------------------------------------------------------------------------
    // Clear
    //-------------------------------------------------------------------------

    glClearColor(0.1f, 0.1f, 0.12f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    //-------------------------------------------------------------------------
    // Begin Frame
    //-------------------------------------------------------------------------

    renderer->BeginFrame();

    //-------------------------------------------------------------------------
    // Draw Chain Joints
    //-------------------------------------------------------------------------

    for (const JointId jointId : chainJointIds)
    {
        DistanceJointView jointView;

        if (!world->GetDistanceJointView(jointId, jointView))
            continue;

        BodyView bodyA;
        BodyView bodyB;

        if (!world->GetBodyView(jointView.bodyA, bodyA) ||
            !world->GetBodyView(jointView.bodyB, bodyB))
        {
            continue;
        }

        const float cosA = std::cos(bodyA.rotation);
        const float sinA = std::sin(bodyA.rotation);

        const float cosB = std::cos(bodyB.rotation);
        const float sinB = std::sin(bodyB.rotation);

        const Vec2 anchorA(
            bodyA.position.x +
                cosA * jointView.localAnchorA.x -
                sinA * jointView.localAnchorA.y,

            bodyA.position.y +
                sinA * jointView.localAnchorA.x +
                cosA * jointView.localAnchorA.y);

        const Vec2 anchorB(
            bodyB.position.x +
                cosB * jointView.localAnchorB.x -
                sinB * jointView.localAnchorB.y,

            bodyB.position.y +
                sinB * jointView.localAnchorB.x +
                cosB * jointView.localAnchorB.y);

        renderer->DrawLine(
            glm::vec3(anchorA.x, anchorA.y, 0.0f),
            glm::vec3(anchorB.x, anchorB.y, 0.0f),
            JOINT_COLOR);
    }

    //-------------------------------------------------------------------------
    // Draw All Existing Bodies
    //-------------------------------------------------------------------------

    const uint32_t bodyCount = world->GetBodyCount();

    for (uint32_t index = 0; index < bodyCount; index++)
    {
        const BodyId id = world->GetBodyId(index);

        BodyView bodyView;

        if (!world->GetBodyView(id, bodyView))
            continue;

        const Shape *shape = bodyView.shape;

        if (shape == nullptr)
            continue;

        const Vec2 &position = bodyView.position;
        const float rotation = bodyView.rotation;

        const glm::vec2 drawPosition(position.x, position.y);

        const bool isStatic =
            bodyView.type == BodyType::STATIC;

        //-------------------------------------------------------------------------
        // Choose Color
        //-------------------------------------------------------------------------

        glm::vec4 color;

        if (isStatic)
        {
            color = STATIC_BODY_COLOR;
        }
        else if (bodyView.isSleeping)
        {
            color = SLEEPING_BODY_COLOR;
        }
        else
        {
            color = world->IsBodyColliding(id)
                        ? COLLIDING_COLOR
                        : DYNAMIC_BODY_COLOR;
        }

        //-------------------------------------------------------------------------
        // Draw By Shape Type
        //-------------------------------------------------------------------------

        switch (shape->GetType())
        {
        case ShapeType::BOX:
        {
            const BoxShape *box =
                static_cast<const BoxShape *>(shape);

            renderer->DrawBoxOutline(
                drawPosition,
                glm::vec2(box->width, box->height),
                rotation,
                color);

            break;
        }

        case ShapeType::POLYGON:
        {
            const PolygonShape *polygon =
                static_cast<const PolygonShape *>(shape);

            std::vector<glm::vec2> points;
            points.reserve(polygon->GetLocalVertices().size());

            for (const Vec2 &vertex : polygon->GetLocalVertices())
                points.emplace_back(vertex.x, vertex.y);

            renderer->DrawPolygon(
                drawPosition,
                rotation,
                points,
                color);

            break;
        }

        case ShapeType::CIRCLE:
        {
            const CircleShape *circle =
                static_cast<const CircleShape *>(shape);

            renderer->DrawCircle(
                drawPosition,
                circle->radius,
                rotation,
                color);

            if (!isStatic)
            {
                const Vec2 direction(
                    std::cos(rotation),
                    std::sin(rotation));

                const Vec2 indicatorEnd =
                    position + direction * circle->radius * 0.8f;

                renderer->DrawLine(
                    glm::vec3(position.x, position.y, 0.0f),
                    glm::vec3(indicatorEnd.x, indicatorEnd.y, 0.0f),
                    ROTATION_COLOR);
            }

            break;
        }

        case ShapeType::CAPSULE:
        {
            const CapsuleShape *capsule =
                static_cast<const CapsuleShape *>(shape);

            renderer->DrawCapsule(
                drawPosition,
                capsule->radius,
                capsule->height,
                rotation,
                color);

            break;
        }
        }

        //-------------------------------------------------------------------------
        // Draw AABB In Debug Mode
        //-------------------------------------------------------------------------

        if (isDebugMode)
        {
            const AABB &aabb = bodyView.aabb;

            const Vec2 &lower = aabb.lowerBound;
            const Vec2 &upper = aabb.upperBound;

            const glm::vec3 bottomLeft(lower.x, lower.y, 0.0f);
            const glm::vec3 bottomRight(upper.x, lower.y, 0.0f);
            const glm::vec3 topRight(upper.x, upper.y, 0.0f);
            const glm::vec3 topLeft(lower.x, upper.y, 0.0f);

            renderer->DrawLine(bottomLeft, bottomRight, AABB_COLOR);
            renderer->DrawLine(bottomRight, topRight, AABB_COLOR);
            renderer->DrawLine(topRight, topLeft, AABB_COLOR);
            renderer->DrawLine(topLeft, bottomLeft, AABB_COLOR);
        }
    }

    //-------------------------------------------------------------------------
    // End Frame
    //-------------------------------------------------------------------------

    renderer->EndFrame();
}

//========================================================================================
// Shutdown
//========================================================================================

void Application::Shutdown()
{
}
