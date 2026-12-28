
//*****************************************************************************
// World.h
//*****************************************************************************

#pragma once

#include "Body.h"
#include "Joint.h"
#include "Contact.h"
#include "solver/Solver.h"
#include "BroadPhase.h"
#include "Island.h"

#include "math/Vec2.h"

#include <vector>
#include <cstdint>

//*****************************************************************************
// World
//*****************************************************************************

class World
{
public:
    //===================================================================
    // Global API
    //===================================================================

    //---------------------------------------------------------
    // Constructor / Destructor
    //---------------------------------------------------------
    World(const Vec2 &gravity = Vec2(0.0f, -9.8f));
    ~World() = default;

    //---------------------------------------------------------
    // Simulation
    //---------------------------------------------------------
    void Step(float dt);
    void Clear();
    void Log() const;

    //---------------------------------------------------------
    // Body Management
    //---------------------------------------------------------
    BodyId AddBody(BodyDefinition definition);
    void DestroyBody(BodyId id);

    uint32_t GetBodyCount() const;
    BodyId GetBodyId(uint32_t index) const;

    bool GetBodyView(BodyId id, BodyView &view) const;

    void ApplyForce(BodyId id, const Vec2 &force);

    //---------------------------------------------------------
    // Joint Management
    //---------------------------------------------------------
    JointId AddDistanceJoint(const DistanceJointDefinition &definition);
    void DestroyDistanceJoint(JointId id);

    bool GetDistanceJointView(JointId id, DistanceJointView &view) const;

    //---------------------------------------------------------
    // Collision Information
    //---------------------------------------------------------
    bool IsBodyColliding(BodyId id) const;
    const std::vector<ContactManifold> &GetContacts() const;

    //---------------------------------------------------------
    // Gravity
    //---------------------------------------------------------
    void SetGravity(const Vec2 &gravity);
    const Vec2 &GetGravity() const;

private:
    //===================================================================
    // Internal Functions
    //===================================================================

    //---------------------------------------------------------
    // Body Storage Access
    //---------------------------------------------------------
    BodyStorage &GetBodyStorage();
    const BodyStorage &GetBodyStorage() const;

private:
    //===================================================================
    // Private Variables
    //===================================================================

    //---------------------------------------------------------
    // Body Storage
    //---------------------------------------------------------
    BodyStorage bodies;
    std::vector<BodyId> bodyIds;

    //---------------------------------------------------------
    // Joint Storage
    //---------------------------------------------------------
    JointStorage joints;

    //---------------------------------------------------------
    // Collision Data
    //---------------------------------------------------------
    std::vector<BodyId> collidingBodies;

    // Indexed by BodyId.index.
    // 0 = not colliding, 1 = colliding.
    std::vector<uint8_t> collidingBodyFlags;

    // Persistent contact manifolds.
    std::vector<ContactManifold> contacts;

    // Temporary narrow-phase output.
    std::vector<ContactManifold> detectedContacts;

    // Current simulation frame.
    uint64_t contactFrame = 0;

    //---------------------------------------------------------
    // Solver
    //---------------------------------------------------------
    Solver solver{};

    //---------------------------------------------------------
    // Broad Phase
    //---------------------------------------------------------
    BroadPhase broadPhase{};

    //---------------------------------------------------------
    // Island Graph
    //---------------------------------------------------------
    IslandGraph islandGraph{};

    //---------------------------------------------------------
    // World Properties
    //---------------------------------------------------------
    Vec2 gravity = Vec2(0.0f, -9.8f);
};
