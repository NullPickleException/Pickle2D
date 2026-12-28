
//*****************************************************************************
// Constraint.h
//*****************************************************************************

#pragma once

#include "Body.h"
#include "math/Vec2.h"

#include <vector>
#include <cstdint>

//===================================================================
// Contact Block
//===================================================================

struct ContactBlock
{
    // ---------- Contact Constraint Indices ----------

    uint32_t constraintA = UINT32_MAX;
    uint32_t constraintB = UINT32_MAX;

    // ---------- Effective Mass Matrix ----------

    float k11 = 0.0f;
    float k12 = 0.0f;
    float k22 = 0.0f;

    // ---------- Block State ----------

    bool enabled = false;
};

//===================================================================
// Penetration Constraint Storage — SoA
//===================================================================

struct PenetrationConstraintStorage
{
    PenetrationConstraintStorage();

    // ---------- Bodies ----------

    std::vector<uint32_t> a;
    std::vector<uint32_t> b;

    // ---------- Collision Points ----------

    std::vector<float> aCollisionPointX;
    std::vector<float> aCollisionPointY;

    std::vector<float> bCollisionPointX;
    std::vector<float> bCollisionPointY;

    // ---------- Contact Geometry ----------

    std::vector<float> collisionNormalX;
    std::vector<float> collisionNormalY;
    std::vector<float> penetrationDepth;

    // ---------- Contact Arms ----------

    std::vector<float> rAX;
    std::vector<float> rAY;

    std::vector<float> rBX;
    std::vector<float> rBY;

    // ---------- Normal Jacobian ----------

    std::vector<float> linearJacobianAX;
    std::vector<float> linearJacobianAY;
    std::vector<float> angularJacobianA;

    std::vector<float> linearJacobianBX;
    std::vector<float> linearJacobianBY;
    std::vector<float> angularJacobianB;

    // ---------- Tangent Jacobian ----------

    std::vector<float> linearTangentJacobianAX;
    std::vector<float> linearTangentJacobianAY;
    std::vector<float> angularTangentJacobianA;

    std::vector<float> linearTangentJacobianBX;
    std::vector<float> linearTangentJacobianBY;
    std::vector<float> angularTangentJacobianB;

    // ---------- Solver Data ----------

    std::vector<float> bias;
    std::vector<float> effectiveMass;
    std::vector<float> tangentEffectiveMass;

    std::vector<float> friction;
    std::vector<float> rollingResistance;
    std::vector<float> rollingRadius;
    std::vector<float> rollingEffectiveMass;

    // ---------- Accumulated Impulses ----------

    std::vector<float> cachedNormalLambda;
    std::vector<float> cachedTangentLambda;
    std::vector<float> cachedRollingLambda;

    // ---------- Contact Blocks ----------

    // One entry for every valid two-point contact manifold.
    std::vector<ContactBlock> contactBlocks;

    // UINT32_MAX means the constraint is not part of a block.
    // Both constraints belonging to a block store the same block index.
    std::vector<uint32_t> contactBlockIndices;

    // ---------- Storage Management ----------

    void Reserve(uint32_t capacity);
    void Clear();
    uint32_t Size() const;
};

//===================================================================
// Distance Constraint Storage
//===================================================================

struct DistanceConstraintStorage
{
    DistanceConstraintStorage();

    // ---------- Bodies ----------

    std::vector<uint32_t> a;
    std::vector<uint32_t> b;

    // ---------- Joint Identification ----------

    std::vector<uint32_t> jointIndex;
    std::vector<uint32_t> jointGeneration;

    // ---------- Anchors ----------

    std::vector<Vec2> aAnchor;
    std::vector<Vec2> bAnchor;

    // ---------- Distance ----------

    std::vector<float> targetLength;

    // ---------- Spring Parameters ----------

    std::vector<uint8_t> enableSpring;
    std::vector<float> frequencyHz;
    std::vector<float> dampingRatio;
    std::vector<float> gamma;

    // ---------- Jacobian ----------

    std::vector<Vec2> linearJacobianA;
    std::vector<float> angularJacobianA;

    std::vector<Vec2> linearJacobianB;
    std::vector<float> angularJacobianB;

    // ---------- Solver ----------

    std::vector<float> bias;
    std::vector<float> effectiveMass;

    // ---------- Accumulated Impulse ----------

    std::vector<float> cachedLambda;

    // ---------- Storage Management ----------

    void Reserve(uint32_t capacity);
    void Clear();
    uint32_t Size() const;
};
