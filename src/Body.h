//*****************************************************************************
// Body.h
//*****************************************************************************

#pragma once

#include "AABB.h"
#include "math/Vec2.h"

#include <vector>
#include <cstdint>
#include <memory>

//===================================================================
// Forward Declarations
//===================================================================

struct Shape;

//===================================================================
// Body ID
//
// Unique handle used to reference a body in BodyStorage.
// The generation prevents stale IDs from referencing reused slots.
//===================================================================

struct BodyId
{
    uint32_t index = UINT32_MAX;
    uint32_t generation = 0;

    bool IsInitialized() const
    {
        return index != UINT32_MAX;
    }

    bool operator==(const BodyId &other) const
    {
        return index == other.index &&
               generation == other.generation;
    }

    bool operator!=(const BodyId &other) const
    {
        return !(*this == other);
    }
};

//===================================================================
// Body Type
//===================================================================

enum class BodyType : uint8_t
{
    STATIC,
    KINEMATIC,
    DYNAMIC
};

//===================================================================
// Body Flags
//
// Stores additional state and simulation settings for a body.
// These properties are independent of its BodyType.
//===================================================================

struct BodyFlags
{
    bool isSleeping = false;
    bool allowSleep = true;
    bool fixedRotation = false;
    bool isEnabled = true;
};

//===================================================================
// Body Definition
//
// Represents the configuration of a rigid body.
// Primarily used to specify parameters when creating a rigid body.
//===================================================================

struct BodyDefinition
{
    // ---------- Type ----------
    BodyType type = BodyType::DYNAMIC;

    // ---------- Transform ----------
    Vec2 position = Vec2(0.0f, 0.0f);
    float rotation = 0.0f;

    // ---------- Shape ----------
    std::unique_ptr<Shape> shape = nullptr;

    // ---------- Mass ----------
    float mass = 1.0f;

    // ---------- Material Properties ----------
    float friction = 0.3f;
    float restitution = 0.5f;
    float rollingResistance = 0.001f;

    // ---------- Damping ----------
    float linearDamping = 0.0f;
    float angularDamping = 0.0f;

    // ---------- Gravity ----------
    float gravityScale = 1.0f;

    // ---------- Flags ----------
    BodyFlags flags{};
};

//===================================================================
// Body View
//
// Read-only representation of a body.
// Provides the information needed by applications to inspect a body.
//===================================================================
struct BodyView
{
    // ---------- Shape ----------
    const Shape* shape = nullptr;

    // ---------- Transform ----------
    Vec2 position{};
    float rotation = 0.0f;

    // ---------- Type & State ----------
    BodyType type = BodyType::STATIC;
    bool isSleeping = false;

    // ---------- Bounding Box ----------
    AABB aabb{};
};

//===================================================================
// Body Storage
//
// Stores body data using a Structure of Arrays (SoA) layout.
// Each array contains one property for every body, with matching
// indices identifying the same body across all arrays.
//
// This is the authoritative storage for body state.
//===================================================================

struct BodyStorage
{
    //---------------------------------------------------------
    // Constructor / Destructor
    //---------------------------------------------------------
    BodyStorage();
    ~BodyStorage();

    //---------------------------------------------------------
    // Management
    //---------------------------------------------------------
    BodyId CreateBody(BodyDefinition definition);

    void DestroyBody(BodyId id);

    uint32_t GetBodiesCount() const;
    BodyId GetBodyId(uint32_t index) const;
    bool IsValid(BodyId id) const;
    void Clear();

    bool GetBodyView(BodyId id, BodyView &view) const;

    static Vec2 LocalToWorld(const Vec2 &position,
                             float rotation,
                             const Vec2 &localPoint);

    static Vec2 WorldToLocal(const Vec2 &position,
                             float rotation,
                             const Vec2 &worldPoint);

    //---------------------------------------------------------
    // Forces & Torques
    //---------------------------------------------------------
    void AddForce(BodyId id, const Vec2 &force);
    void AddTorque(BodyId id, float torque);

    void ClearForces();
    void ClearTorques();

    void IntegrateForces(float dt);
    void IntegrateVelocities(float dt);

    void UpdateTransformData();

    void ApplyImpulseLinear(BodyId id, const Vec2 &impulse);
    void ApplyImpulseAngular(BodyId id, float impulse);

    //---------------------------------------------------------
    // Mass & Inertia
    //---------------------------------------------------------
    void SetMass(BodyId id, float mass);
    void SetInertia(BodyId id, float inertia);

    float GetMass(BodyId id) const;
    float GetInverseMass(BodyId id) const;

    float GetInertia(BodyId id) const;
    float GetInverseInertia(BodyId id) const;

    //---------------------------------------------------------
    // Body Type
    //---------------------------------------------------------
    BodyType GetBodyType(BodyId id) const;
    void SetBodyType(BodyId id, BodyType type);

    bool IsStatic(BodyId id) const;

    //---------------------------------------------------------
    // Bounding Boxes
    //---------------------------------------------------------
    void UpdateAABBs(float dt = 0.0f);

    //---------------------------------------------------------
    // Sleeping
    //---------------------------------------------------------
    void Sleep(BodyId id);
    void WakeUp(BodyId id);
    bool IsSleep(BodyId id) const;
    bool CanSleep(BodyId id) const;

    //---------------------------------------------------------
    // Active Bodies
    //---------------------------------------------------------
    std::vector<uint8_t> activeBodies{};
    uint32_t activeBodiesCount = 0;

    //---------------------------------------------------------
    // Transform
    //---------------------------------------------------------
    std::vector<Vec2> positions{};
    std::vector<float> rotations{};

    //---------------------------------------------------------
    // Center of Mass
    //---------------------------------------------------------
    std::vector<Vec2> localCenters{};
    std::vector<Vec2> worldCenters{};

    //---------------------------------------------------------
    // Motion Properties
    //---------------------------------------------------------
    std::vector<Vec2> linearVelocities{};
    std::vector<Vec2> linearAccelerations{};

    std::vector<float> angularVelocities{};
    std::vector<float> angularAccelerations{};

    //---------------------------------------------------------
    // Material Properties
    //---------------------------------------------------------
    std::vector<float> frictions{};
    std::vector<float> restitutions{};
    std::vector<float> rollingResistances{};

    //---------------------------------------------------------
    // Damping Properties
    //---------------------------------------------------------
    std::vector<float> linearDamping{};
    std::vector<float> angularDamping{};

    //---------------------------------------------------------
    // Gravity
    //---------------------------------------------------------
    std::vector<float> gravityScales{};

    //---------------------------------------------------------
    // Collision Properties
    //---------------------------------------------------------
    std::vector<std::unique_ptr<Shape>> shapes{};
    std::vector<AABB> aabbs{};
    std::vector<uint32_t> collisionLayers{};

    //---------------------------------------------------------
    // Configuration
    //---------------------------------------------------------
    std::vector<BodyType> types{};

    //---------------------------------------------------------
    // State
    //---------------------------------------------------------
    std::vector<BodyFlags> flags{};
    std::vector<float> sleepTimers{};

private:
    //---------------------------------------------------------
    // Mass Properties
    //---------------------------------------------------------
    std::vector<float> masses{};
    std::vector<float> inverseMasses{};

    std::vector<float> inertias{};
    std::vector<float> inverseInertias{};

    //---------------------------------------------------------
    // Body ID Management
    //---------------------------------------------------------
    std::vector<uint32_t> generations{};
    std::vector<uint32_t> freeIndices{};

    //---------------------------------------------------------
    // Accumulated Forces
    //---------------------------------------------------------
    std::vector<Vec2> sumForces{};
    std::vector<float> sumTorques{};
};

//===================================================================
// Solver Body Storage
//
// Independent solver-oriented representation of body state.
//
// Uses the same indices as BodyStorage, but has its own lifecycle.
// BodyStorage does not own or manage this storage.
//
// BodyStorage remains authoritative. SolverBodyStorage is populated
// before solving and committed after solving.
//===================================================================

struct SolverBodyStorage
{
    // ---------- Transform ----------
    std::vector<Vec2> positions{};
    std::vector<float> rotations{};

    // ---------- Center of Mass ----------
    std::vector<Vec2> localCenters{};
    std::vector<Vec2> worldCenters{};

    // ---------- Motion ----------
    std::vector<Vec2> linearVelocities{};
    std::vector<float> angularVelocities{};

    // ---------- Mass Properties ----------
    std::vector<float> inverseMasses{};
    std::vector<float> inverseInertias{};

    // ---------- Material Properties ----------
    std::vector<float> frictions{};
    std::vector<float> rollingResistances{};

    // ---------- Management ----------
    void Resize(uint32_t capacity);
    void Clear();

    // ---------- Synchronization ----------
    void CopyFromBodyStorage(const BodyStorage &bodies);
    void ApplyToBodyStorage(BodyStorage &bodies) const;
};