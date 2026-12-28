
//*****************************************************************************
// Constraint.cpp
//*****************************************************************************

#include "Constraint.h"
#include "Constants.h"

//===================================================================
// Penetration Constraint Storage
//===================================================================

PenetrationConstraintStorage::PenetrationConstraintStorage()
{
    Reserve(PhysicsConstants::RESERVED_CONSTRAINT_CAPACITY);
}

//===================================================================
// Reserve
//===================================================================

void PenetrationConstraintStorage::Reserve(uint32_t capacity)
{
    // ---------- Bodies ----------

    a.reserve(capacity);
    b.reserve(capacity);

    // ---------- Collision Points ----------

    aCollisionPointX.reserve(capacity);
    aCollisionPointY.reserve(capacity);
    bCollisionPointX.reserve(capacity);
    bCollisionPointY.reserve(capacity);

    // ---------- Contact Geometry ----------

    collisionNormalX.reserve(capacity);
    collisionNormalY.reserve(capacity);
    penetrationDepth.reserve(capacity);

    // ---------- Contact Arms ----------

    rAX.reserve(capacity);
    rAY.reserve(capacity);
    rBX.reserve(capacity);
    rBY.reserve(capacity);

    // ---------- Normal Jacobian ----------

    linearJacobianAX.reserve(capacity);
    linearJacobianAY.reserve(capacity);
    angularJacobianA.reserve(capacity);

    linearJacobianBX.reserve(capacity);
    linearJacobianBY.reserve(capacity);
    angularJacobianB.reserve(capacity);

    // ---------- Tangent Jacobian ----------

    linearTangentJacobianAX.reserve(capacity);
    linearTangentJacobianAY.reserve(capacity);
    angularTangentJacobianA.reserve(capacity);

    linearTangentJacobianBX.reserve(capacity);
    linearTangentJacobianBY.reserve(capacity);
    angularTangentJacobianB.reserve(capacity);

    // ---------- Solver Data ----------

    bias.reserve(capacity);
    effectiveMass.reserve(capacity);
    tangentEffectiveMass.reserve(capacity);

    friction.reserve(capacity);
    rollingResistance.reserve(capacity);
    rollingRadius.reserve(capacity);
    rollingEffectiveMass.reserve(capacity);

    // ---------- Accumulated Impulses ----------

    cachedNormalLambda.reserve(capacity);
    cachedTangentLambda.reserve(capacity);
    cachedRollingLambda.reserve(capacity);

    // ---------- Contact Blocks ----------

    contactBlocks.reserve(capacity);
    contactBlockIndices.reserve(capacity);
}

//===================================================================
// Clear
//===================================================================

void PenetrationConstraintStorage::Clear()
{
    // ---------- Bodies ----------

    a.clear();
    b.clear();

    // ---------- Collision Points ----------

    aCollisionPointX.clear();
    aCollisionPointY.clear();
    bCollisionPointX.clear();
    bCollisionPointY.clear();

    // ---------- Contact Geometry ----------

    collisionNormalX.clear();
    collisionNormalY.clear();
    penetrationDepth.clear();

    // ---------- Contact Arms ----------

    rAX.clear();
    rAY.clear();
    rBX.clear();
    rBY.clear();

    // ---------- Normal Jacobian ----------

    linearJacobianAX.clear();
    linearJacobianAY.clear();
    angularJacobianA.clear();

    linearJacobianBX.clear();
    linearJacobianBY.clear();
    angularJacobianB.clear();

    // ---------- Tangent Jacobian ----------

    linearTangentJacobianAX.clear();
    linearTangentJacobianAY.clear();
    angularTangentJacobianA.clear();

    linearTangentJacobianBX.clear();
    linearTangentJacobianBY.clear();
    angularTangentJacobianB.clear();

    // ---------- Solver Data ----------

    bias.clear();
    effectiveMass.clear();
    tangentEffectiveMass.clear();

    friction.clear();
    rollingResistance.clear();
    rollingRadius.clear();
    rollingEffectiveMass.clear();

    // ---------- Accumulated Impulses ----------

    cachedNormalLambda.clear();
    cachedTangentLambda.clear();
    cachedRollingLambda.clear();

    // ---------- Contact Blocks ----------

    contactBlocks.clear();
    contactBlockIndices.clear();
}

//===================================================================
// Size
//===================================================================

uint32_t PenetrationConstraintStorage::Size() const
{
    return static_cast<uint32_t>(a.size());
}

//===================================================================
// Distance Constraint Storage
//===================================================================

DistanceConstraintStorage::DistanceConstraintStorage()
{
    Reserve(PhysicsConstants::RESERVED_CONSTRAINT_CAPACITY);
}

//===================================================================
// Reserve
//===================================================================

void DistanceConstraintStorage::Reserve(uint32_t capacity)
{
    // ---------- Bodies ----------

    a.reserve(capacity);
    b.reserve(capacity);

    // ---------- Joint Identification ----------

    jointIndex.reserve(capacity);
    jointGeneration.reserve(capacity);

    // ---------- Anchors ----------

    aAnchor.reserve(capacity);
    bAnchor.reserve(capacity);

    // ---------- Distance ----------

    targetLength.reserve(capacity);

    // ---------- Spring Parameters ----------

    enableSpring.reserve(capacity);
    frequencyHz.reserve(capacity);
    dampingRatio.reserve(capacity);
    gamma.reserve(capacity);

    // ---------- Jacobian ----------

    linearJacobianA.reserve(capacity);
    angularJacobianA.reserve(capacity);

    linearJacobianB.reserve(capacity);
    angularJacobianB.reserve(capacity);

    // ---------- Solver ----------

    bias.reserve(capacity);
    effectiveMass.reserve(capacity);

    // ---------- Accumulated Impulse ----------

    cachedLambda.reserve(capacity);
}

//===================================================================
// Clear
//===================================================================

void DistanceConstraintStorage::Clear()
{
    // ---------- Bodies ----------

    a.clear();
    b.clear();

    // ---------- Joint Identification ----------

    jointIndex.clear();
    jointGeneration.clear();

    // ---------- Anchors ----------

    aAnchor.clear();
    bAnchor.clear();

    // ---------- Distance ----------

    targetLength.clear();

    // ---------- Spring Parameters ----------

    enableSpring.clear();
    frequencyHz.clear();
    dampingRatio.clear();
    gamma.clear();

    // ---------- Jacobian ----------

    linearJacobianA.clear();
    angularJacobianA.clear();

    linearJacobianB.clear();
    angularJacobianB.clear();

    // ---------- Solver ----------

    bias.clear();
    effectiveMass.clear();

    // ---------- Accumulated Impulse ----------

    cachedLambda.clear();
}

//===================================================================
// Size
//===================================================================

uint32_t DistanceConstraintStorage::Size() const
{
    return static_cast<uint32_t>(a.size());
}
