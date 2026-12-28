
//*****************************************************************************
// PenetrationSolver.cpp
//*****************************************************************************

#include "PenetrationSolver.h"

#include "../simd/Simd.h"
#include "../Constants.h"

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace
{
    constexpr float CONTACT_SLOP = 0.01f;
    constexpr float POSITION_FACTOR = 0.2f;

    //===================================================================
    // Validation
    //===================================================================

    bool IsSolverBodyAvailable(
        const SolverBodyStorage &solverBodies,
        uint32_t index)
    {
        return index < solverBodies.positions.size() &&
               index < solverBodies.rotations.size() &&
               index < solverBodies.localCenters.size() &&
               index < solverBodies.worldCenters.size() &&
               index < solverBodies.linearVelocities.size() &&
               index < solverBodies.angularVelocities.size() &&
               index < solverBodies.inverseMasses.size() &&
               index < solverBodies.inverseInertias.size() &&
               index < solverBodies.frictions.size() &&
               index < solverBodies.rollingResistances.size();
    }

    bool IsDynamicSleeping(
        const BodyStorage &bodies,
        BodyId id)
    {
        return bodies.types[id.index] == BodyType::DYNAMIC &&
               bodies.IsSleep(id);
    }
}

//*****************************************************************************
// Prepare
//*****************************************************************************

void PenetrationSolver::Prepare(
    const BodyStorage &bodies,
    const SolverBodyStorage &solverBodies,
    const std::vector<ContactManifold> &contactManifolds)
{
    constraints.Clear();

    //===================================================================
    // Fill Constraint Storage
    //===================================================================

    for (const ContactManifold &contact : contactManifolds)
    {
        if (!bodies.IsValid(contact.a) || !bodies.IsValid(contact.b))
            continue;

        const uint32_t a = contact.a.index;
        const uint32_t b = contact.b.index;

        if (!IsSolverBodyAvailable(solverBodies, a) ||
            !IsSolverBodyAvailable(solverBodies, b))
        {
            continue;
        }

        if (!bodies.flags[a].isEnabled ||
            !bodies.flags[b].isEnabled)
        {
            continue;
        }

        if (IsDynamicSleeping(bodies, contact.a) ||
            IsDynamicSleeping(bodies, contact.b))
        {
            continue;
        }

        const uint32_t contactCount =
            std::min<uint32_t>(contact.contactCount, 2);

        if (contactCount == 0)
            continue;

        const uint32_t firstConstraint =
            static_cast<uint32_t>(constraints.a.size());

        //===============================================================
        // Create Contact Constraints
        //===============================================================

        for (uint32_t i = 0; i < contactCount; ++i)
        {
            const ContactPoint &point = contact.contactPoints[i];

            const Vec2 localA = BodyStorage::WorldToLocal(
                solverBodies.positions[a],
                solverBodies.rotations[a],
                point.position);

            const Vec2 localB = BodyStorage::WorldToLocal(
                solverBodies.positions[b],
                solverBodies.rotations[b],
                point.position);

            // ---------- Body Indices ----------

            constraints.a.push_back(a);
            constraints.b.push_back(b);

            // ---------- Local Contact Points ----------

            constraints.aCollisionPointX.push_back(localA.x);
            constraints.aCollisionPointY.push_back(localA.y);
            constraints.bCollisionPointX.push_back(localB.x);
            constraints.bCollisionPointY.push_back(localB.y);

            // ---------- Collision Data ----------

            constraints.collisionNormalX.push_back(contact.collisionNormal.x);
            constraints.collisionNormalY.push_back(contact.collisionNormal.y);
            constraints.penetrationDepth.push_back(point.penetrationDepth);

            // ---------- Contact Arms ----------

            constraints.rAX.push_back(0.0f);
            constraints.rAY.push_back(0.0f);
            constraints.rBX.push_back(0.0f);
            constraints.rBY.push_back(0.0f);

            // ---------- Normal Jacobian ----------

            constraints.linearJacobianAX.push_back(0.0f);
            constraints.linearJacobianAY.push_back(0.0f);
            constraints.angularJacobianA.push_back(0.0f);

            constraints.linearJacobianBX.push_back(0.0f);
            constraints.linearJacobianBY.push_back(0.0f);
            constraints.angularJacobianB.push_back(0.0f);

            // ---------- Tangent Jacobian ----------

            constraints.linearTangentJacobianAX.push_back(0.0f);
            constraints.linearTangentJacobianAY.push_back(0.0f);
            constraints.angularTangentJacobianA.push_back(0.0f);

            constraints.linearTangentJacobianBX.push_back(0.0f);
            constraints.linearTangentJacobianBY.push_back(0.0f);
            constraints.angularTangentJacobianB.push_back(0.0f);

            // ---------- Solver Data ----------

            constraints.bias.push_back(0.0f);
            constraints.effectiveMass.push_back(0.0f);
            constraints.tangentEffectiveMass.push_back(0.0f);

            constraints.friction.push_back(0.0f);
            constraints.rollingResistance.push_back(0.0f);
            constraints.rollingRadius.push_back(0.0f);
            constraints.rollingEffectiveMass.push_back(0.0f);

            // ---------- Cached Impulses ----------

            constraints.cachedNormalLambda.push_back(0.0f);
            constraints.cachedTangentLambda.push_back(0.0f);
            constraints.cachedRollingLambda.push_back(0.0f);

            // ---------- Contact Block Index ----------

            constraints.contactBlockIndices.push_back(UINT32_MAX);
        }

        //===============================================================
        // Create Two-Point Contact Block
        //===============================================================

        const uint32_t addedConstraints =
            static_cast<uint32_t>(constraints.a.size()) -
            firstConstraint;

        if (contactCount == 2 && addedConstraints == 2)
        {
            ContactBlock block;

            block.constraintA = firstConstraint;
            block.constraintB = firstConstraint + 1;

            block.k11 = 0.0f;
            block.k12 = 0.0f;
            block.k22 = 0.0f;

            block.enabled = false;

            const uint32_t blockIndex =
                static_cast<uint32_t>(constraints.contactBlocks.size());

            constraints.contactBlocks.push_back(block);

            constraints.contactBlockIndices[firstConstraint] = blockIndex;
            constraints.contactBlockIndices[firstConstraint + 1] = blockIndex;
        }
    }
}

//*****************************************************************************
// Pre-Solve
//*****************************************************************************

void PenetrationSolver::PreSolveColor(
    SolverBodyStorage &solverBodies,
    const ConstraintColor &color,
    float dt,
    uint32_t start,
    uint32_t end,
    uint32_t simdWidth)
{
    (void)simdWidth;

    if (dt <= 0.0f)
        return;

    const std::vector<uint32_t> &indices =
        color.penetrationConstraints;

    end = std::min<uint32_t>(
        end,
        static_cast<uint32_t>(indices.size()));

    start = std::min(start, end);

    //===================================================================
    // Constraint Preparation
    //===================================================================

    for (uint32_t i = start; i < end; ++i)
    {
        const uint32_t index = indices[i];

        const uint32_t a = constraints.a[index];
        const uint32_t b = constraints.b[index];

        const Vec2 localPointA(
            constraints.aCollisionPointX[index],
            constraints.aCollisionPointY[index]);

        const Vec2 localPointB(
            constraints.bCollisionPointX[index],
            constraints.bCollisionPointY[index]);

        const Vec2 worldPointA = BodyStorage::LocalToWorld(
            solverBodies.positions[a],
            solverBodies.rotations[a],
            localPointA);

        const Vec2 worldPointB = BodyStorage::LocalToWorld(
            solverBodies.positions[b],
            solverBodies.rotations[b],
            localPointB);

        const Vec2 normal(
            constraints.collisionNormalX[index],
            constraints.collisionNormalY[index]);

        const Vec2 tangent(-normal.y, normal.x);

        const Vec2 rA =
            worldPointA - solverBodies.worldCenters[a];

        const Vec2 rB =
            worldPointB - solverBodies.worldCenters[b];

        constraints.rAX[index] = rA.x;
        constraints.rAY[index] = rA.y;
        constraints.rBX[index] = rB.x;
        constraints.rBY[index] = rB.y;

        // ---------- Normal Jacobian ----------

        const float jAngularA = -rA.Cross(normal);
        const float jAngularB = rB.Cross(normal);

        constraints.linearJacobianAX[index] = -normal.x;
        constraints.linearJacobianAY[index] = -normal.y;
        constraints.angularJacobianA[index] = jAngularA;

        constraints.linearJacobianBX[index] = normal.x;
        constraints.linearJacobianBY[index] = normal.y;
        constraints.angularJacobianB[index] = jAngularB;

        // ---------- Tangent Jacobian ----------

        constraints.linearTangentJacobianAX[index] = -tangent.x;
        constraints.linearTangentJacobianAY[index] = -tangent.y;
        constraints.angularTangentJacobianA[index] = -rA.Cross(tangent);

        constraints.linearTangentJacobianBX[index] = tangent.x;
        constraints.linearTangentJacobianBY[index] = tangent.y;
        constraints.angularTangentJacobianB[index] = rB.Cross(tangent);

        // ---------- Mass Properties ----------

        const float invMassA = solverBodies.inverseMasses[a];
        const float invMassB = solverBodies.inverseMasses[b];

        const float invIA = solverBodies.inverseInertias[a];
        const float invIB = solverBodies.inverseInertias[b];

        const float normalK =
            invMassA + invMassB +
            invIA * jAngularA * jAngularA +
            invIB * jAngularB * jAngularB;

        constraints.effectiveMass[index] =
            normalK > 0.0f ? 1.0f / normalK : 0.0f;

        const float tangentAngularA =
            constraints.angularTangentJacobianA[index];

        const float tangentAngularB =
            constraints.angularTangentJacobianB[index];

        const float tangentK =
            invMassA + invMassB +
            invIA * tangentAngularA * tangentAngularA +
            invIB * tangentAngularB * tangentAngularB;

        constraints.tangentEffectiveMass[index] =
            tangentK > 0.0f ? 1.0f / tangentK : 0.0f;

        // ---------- Rolling Resistance ----------

        const float radiusA = rA.Magnitude();
        const float radiusB = rB.Magnitude();

        if (invIA > 0.0f && invIB > 0.0f)
            constraints.rollingRadius[index] = std::min(radiusA, radiusB);
        else if (invIA > 0.0f)
            constraints.rollingRadius[index] = radiusA;
        else
            constraints.rollingRadius[index] = radiusB;

        const float rollingK = invIA + invIB;

        constraints.rollingEffectiveMass[index] =
            rollingK > 0.0f ? 1.0f / rollingK : 0.0f;

        // ---------- Material Properties ----------

        constraints.friction[index] =
            std::sqrt(
                solverBodies.frictions[a] *
                solverBodies.frictions[b]);

        constraints.rollingResistance[index] =
            std::sqrt(
                solverBodies.rollingResistances[a] *
                solverBodies.rollingResistances[b]);

        // ---------- Penetration Bias ----------

        const float correction =
            std::max(
                constraints.penetrationDepth[index] - CONTACT_SLOP,
                0.0f);

        constraints.bias[index] =
            -(PhysicsConstants::PENETRATION_BAUMGARTE_FACTOR / dt) *
            correction;
    }

    //===================================================================
    // Prepare Contact Block Matrices
    //===================================================================

    for (uint32_t i = start; i + 1 < end; ++i)
    {
        const uint32_t indexA = indices[i];
        const uint32_t indexB = indices[i + 1];

        const uint32_t blockIndex =
            constraints.contactBlockIndices[indexA];

        if (blockIndex == UINT32_MAX)
            continue;

        if (blockIndex >= constraints.contactBlocks.size())
            continue;

        ContactBlock &block =
            constraints.contactBlocks[blockIndex];

        if (indexA != block.constraintA ||
            indexB != block.constraintB)
        {
            continue;
        }

        const uint32_t a = constraints.a[indexA];
        const uint32_t b = constraints.b[indexA];

        // Both contacts in a manifold share the same pair of bodies.
        if (constraints.a[indexB] != a ||
            constraints.b[indexB] != b)
        {
            block.enabled = false;
            continue;
        }

        const float invMassA = solverBodies.inverseMasses[a];
        const float invMassB = solverBodies.inverseMasses[b];

        const float invIA = solverBodies.inverseInertias[a];
        const float invIB = solverBodies.inverseInertias[b];

        // ---------- Diagonal Terms ----------

        const float k11 =
            constraints.effectiveMass[indexA] > 0.0f
                ? 1.0f / constraints.effectiveMass[indexA]
                : 0.0f;

        const float k22 =
            constraints.effectiveMass[indexB] > 0.0f
                ? 1.0f / constraints.effectiveMass[indexB]
                : 0.0f;

        // ---------- Off-Diagonal Term ----------

        const float k12 =
            invMassA *
                (constraints.linearJacobianAX[indexA] *
                     constraints.linearJacobianAX[indexB] +
                 constraints.linearJacobianAY[indexA] *
                     constraints.linearJacobianAY[indexB]) +

            invIA *
                constraints.angularJacobianA[indexA] *
                constraints.angularJacobianA[indexB] +

            invMassB *
                (constraints.linearJacobianBX[indexA] *
                     constraints.linearJacobianBX[indexB] +
                 constraints.linearJacobianBY[indexA] *
                     constraints.linearJacobianBY[indexB]) +

            invIB *
                constraints.angularJacobianB[indexA] *
                constraints.angularJacobianB[indexB];

        block.k11 = k11;
        block.k12 = k12;
        block.k22 = k22;

        // ---------- Validate Matrix ----------

        const float determinant =
            k11 * k22 - k12 * k12;

        const float determinantThreshold =
            1.0e-6f * k11 * k22;

        block.enabled =
            k11 > 0.0f &&
            k22 > 0.0f &&
            std::isfinite(k11) &&
            std::isfinite(k12) &&
            std::isfinite(k22) &&
            std::isfinite(determinant) &&
            determinant > determinantThreshold;
    }

    //===================================================================
    // Warm Start
    //===================================================================

    for (uint32_t i = start; i < end; ++i)
    {
        const uint32_t index = indices[i];

        const uint32_t a = constraints.a[index];
        const uint32_t b = constraints.b[index];

        const float normalLambda =
            constraints.cachedNormalLambda[index];

        const float tangentLambda =
            constraints.cachedTangentLambda[index];

        const float rollingLambda =
            constraints.cachedRollingLambda[index];

        const Vec2 linearA(
            constraints.linearJacobianAX[index] * normalLambda +
                constraints.linearTangentJacobianAX[index] * tangentLambda,

            constraints.linearJacobianAY[index] * normalLambda +
                constraints.linearTangentJacobianAY[index] * tangentLambda);

        const Vec2 linearB(
            constraints.linearJacobianBX[index] * normalLambda +
                constraints.linearTangentJacobianBX[index] * tangentLambda,

            constraints.linearJacobianBY[index] * normalLambda +
                constraints.linearTangentJacobianBY[index] * tangentLambda);

        const float angularA =
            constraints.angularJacobianA[index] * normalLambda +
            constraints.angularTangentJacobianA[index] * tangentLambda;

        const float angularB =
            constraints.angularJacobianB[index] * normalLambda +
            constraints.angularTangentJacobianB[index] * tangentLambda;

        // ---------- Body A ----------

        if (solverBodies.inverseMasses[a] > 0.0f)
        {
            solverBodies.linearVelocities[a] +=
                linearA * solverBodies.inverseMasses[a];
        }

        if (solverBodies.inverseInertias[a] > 0.0f)
        {
            solverBodies.angularVelocities[a] +=
                angularA * solverBodies.inverseInertias[a] -
                rollingLambda * solverBodies.inverseInertias[a];
        }

        // ---------- Body B ----------

        if (solverBodies.inverseMasses[b] > 0.0f)
        {
            solverBodies.linearVelocities[b] +=
                linearB * solverBodies.inverseMasses[b];
        }

        if (solverBodies.inverseInertias[b] > 0.0f)
        {
            solverBodies.angularVelocities[b] +=
                angularB * solverBodies.inverseInertias[b] +
                rollingLambda * solverBodies.inverseInertias[b];
        }
    }
}

//*****************************************************************************
// Velocity Solve
//*****************************************************************************
void PenetrationSolver::SolveVelocityColor(
    SolverBodyStorage &solverBodies,
    const ConstraintColor &color,
    uint32_t start,
    uint32_t end,
    uint32_t simdWidth)
{
    (void)simdWidth;

    const std::vector<uint32_t> &indices =
        color.penetrationConstraints;

    end = std::min<uint32_t>(
        end,
        static_cast<uint32_t>(indices.size()));

    start = std::min(start, end);

    //===================================================================
    // Apply Normal Impulse
    //===================================================================

    auto ApplyNormalImpulse =
        [&](uint32_t index, float impulse)
    {
        const uint32_t a = constraints.a[index];
        const uint32_t b = constraints.b[index];

        const float invMassA = solverBodies.inverseMasses[a];
        const float invMassB = solverBodies.inverseMasses[b];

        const float invIA = solverBodies.inverseInertias[a];
        const float invIB = solverBodies.inverseInertias[b];

        if (invMassA > 0.0f)
        {
            solverBodies.linearVelocities[a].x +=
                constraints.linearJacobianAX[index] *
                impulse * invMassA;

            solverBodies.linearVelocities[a].y +=
                constraints.linearJacobianAY[index] *
                impulse * invMassA;
        }

        if (invIA > 0.0f)
        {
            solverBodies.angularVelocities[a] +=
                constraints.angularJacobianA[index] *
                impulse * invIA;
        }

        if (invMassB > 0.0f)
        {
            solverBodies.linearVelocities[b].x +=
                constraints.linearJacobianBX[index] *
                impulse * invMassB;

            solverBodies.linearVelocities[b].y +=
                constraints.linearJacobianBY[index] *
                impulse * invMassB;
        }

        if (invIB > 0.0f)
        {
            solverBodies.angularVelocities[b] +=
                constraints.angularJacobianB[index] *
                impulse * invIB;
        }
    };

    //===================================================================
    // Calculate Normal Relative Velocity
    //===================================================================

    auto CalculateNormalVelocity =
        [&](uint32_t index) -> float
    {
        const uint32_t a = constraints.a[index];
        const uint32_t b = constraints.b[index];

        const Vec2 &velocityA =
            solverBodies.linearVelocities[a];

        const Vec2 &velocityB =
            solverBodies.linearVelocities[b];

        const float angularA =
            solverBodies.angularVelocities[a];

        const float angularB =
            solverBodies.angularVelocities[b];

        return constraints.linearJacobianAX[index] * velocityA.x +
               constraints.linearJacobianAY[index] * velocityA.y +
               constraints.angularJacobianA[index] * angularA +

               constraints.linearJacobianBX[index] * velocityB.x +
               constraints.linearJacobianBY[index] * velocityB.y +
               constraints.angularJacobianB[index] * angularB;
    };

    //===================================================================
    // Solve One Contact Independently
    //===================================================================

    auto SolveSingleNormal =
        [&](uint32_t index)
    {
        const float oldLambda =
            constraints.cachedNormalLambda[index];

        const float normalVelocity =
            CalculateNormalVelocity(index);

        const float deltaLambda =
            -(normalVelocity + constraints.bias[index]) *
            constraints.effectiveMass[index];

        const float newLambda =
            std::max(oldLambda + deltaLambda, 0.0f);

        constraints.cachedNormalLambda[index] = newLambda;

        ApplyNormalImpulse(index, newLambda - oldLambda);
    };

    //===================================================================
    // Solve Tangent and Rolling Impulses
    //===================================================================

    auto SolveFriction =
        [&](uint32_t index)
    {
        const uint32_t a = constraints.a[index];
        const uint32_t b = constraints.b[index];

        const float invMassA = solverBodies.inverseMasses[a];
        const float invMassB = solverBodies.inverseMasses[b];

        const float invIA = solverBodies.inverseInertias[a];
        const float invIB = solverBodies.inverseInertias[b];

        Vec2 &velocityA =
            solverBodies.linearVelocities[a];

        Vec2 &velocityB =
            solverBodies.linearVelocities[b];

        float &angularA =
            solverBodies.angularVelocities[a];

        float &angularB =
            solverBodies.angularVelocities[b];

        //===============================================================
        // Tangent Impulse
        //===============================================================

        const float tangentVelocity =
            constraints.linearTangentJacobianAX[index] * velocityA.x +
            constraints.linearTangentJacobianAY[index] * velocityA.y +
            constraints.angularTangentJacobianA[index] * angularA +

            constraints.linearTangentJacobianBX[index] * velocityB.x +
            constraints.linearTangentJacobianBY[index] * velocityB.y +
            constraints.angularTangentJacobianB[index] * angularB;

        const float oldTangentLambda =
            constraints.cachedTangentLambda[index];

        const float deltaTangentLambda =
            -tangentVelocity *
            constraints.tangentEffectiveMass[index];

        const float frictionLimit =
            constraints.friction[index] *
            constraints.cachedNormalLambda[index];

        const float newTangentLambda = std::clamp(
            oldTangentLambda + deltaTangentLambda,
            -frictionLimit,
            frictionLimit);

        constraints.cachedTangentLambda[index] =
            newTangentLambda;

        const float tangentLambdaChange =
            newTangentLambda - oldTangentLambda;

        // ---------- Apply Tangent Impulse ----------

        if (invMassA > 0.0f)
        {
            velocityA.x +=
                constraints.linearTangentJacobianAX[index] *
                tangentLambdaChange * invMassA;

            velocityA.y +=
                constraints.linearTangentJacobianAY[index] *
                tangentLambdaChange * invMassA;
        }

        if (invIA > 0.0f)
        {
            angularA +=
                constraints.angularTangentJacobianA[index] *
                tangentLambdaChange * invIA;
        }

        if (invMassB > 0.0f)
        {
            velocityB.x +=
                constraints.linearTangentJacobianBX[index] *
                tangentLambdaChange * invMassB;

            velocityB.y +=
                constraints.linearTangentJacobianBY[index] *
                tangentLambdaChange * invMassB;
        }

        if (invIB > 0.0f)
        {
            angularB +=
                constraints.angularTangentJacobianB[index] *
                tangentLambdaChange * invIB;
        }

        //===============================================================
        // Rolling Resistance
        //===============================================================

        const float rollingVelocity =
            angularB - angularA;

        const float oldRollingLambda =
            constraints.cachedRollingLambda[index];

        const float deltaRollingLambda =
            -rollingVelocity *
            constraints.rollingEffectiveMass[index];

        const float rollingLimit =
            constraints.rollingResistance[index] *
            constraints.rollingRadius[index] *
            constraints.cachedNormalLambda[index];

        const float newRollingLambda = std::clamp(
            oldRollingLambda + deltaRollingLambda,
            -rollingLimit,
            rollingLimit);

        constraints.cachedRollingLambda[index] =
            newRollingLambda;

        const float rollingLambdaChange =
            newRollingLambda - oldRollingLambda;

        // ---------- Apply Rolling Impulse ----------

        if (invIA > 0.0f)
        {
            angularA -=
                rollingLambdaChange * invIA;
        }

        if (invIB > 0.0f)
        {
            angularB +=
                rollingLambdaChange * invIB;
        }
    };

    //===================================================================
    // Process Constraints
    //===================================================================

    uint32_t i = start;

    while (i < end)
    {
        const uint32_t indexA = indices[i];

        const uint32_t blockIndex =
            constraints.contactBlockIndices[indexA];

        //===============================================================
        // Two-Point Contact Block
        //===============================================================

        if (blockIndex != UINT32_MAX &&
            blockIndex < constraints.contactBlocks.size())
        {
            ContactBlock &block =
                constraints.contactBlocks[blockIndex];

            if (indexA == block.constraintA &&
                i + 1 < end &&
                indices[i + 1] == block.constraintB)
            {
                const uint32_t indexB = block.constraintB;

                if (block.enabled)
                {
                    //===================================================
                    // Calculate Current Relative Velocities
                    //===================================================

                    const float velocity1 =
                        CalculateNormalVelocity(indexA);

                    const float velocity2 =
                        CalculateNormalVelocity(indexB);

                    const float oldLambda1 =
                        constraints.cachedNormalLambda[indexA];

                    const float oldLambda2 =
                        constraints.cachedNormalLambda[indexB];

                    //===================================================
                    // Remove Existing Accumulated Impulses
                    // From the LCP Right-Hand Side
                    //===================================================

                    const float b1 =
                        velocity1 +
                        constraints.bias[indexA] -
                        (block.k11 * oldLambda1 +
                         block.k12 * oldLambda2);

                    const float b2 =
                        velocity2 +
                        constraints.bias[indexB] -
                        (block.k12 * oldLambda1 +
                         block.k22 * oldLambda2);

                    //===================================================
                    // Solve Two-Point LCP
                    //===================================================

                    float newLambda1 = 0.0f;
                    float newLambda2 = 0.0f;

                    bool solved = false;

                    const float determinant =
                        block.k11 * block.k22 -
                        block.k12 * block.k12;

                    //===================================================
                    // Case 1: Both Contact Points Active
                    //===================================================

                    if (determinant > 0.0f)
                    {
                        const float lambda1 =
                            (block.k12 * b2 -
                             block.k22 * b1) /
                            determinant;

                        const float lambda2 =
                            (block.k12 * b1 -
                             block.k11 * b2) /
                            determinant;

                        if (lambda1 >= 0.0f &&
                            lambda2 >= 0.0f &&
                            std::isfinite(lambda1) &&
                            std::isfinite(lambda2))
                        {
                            newLambda1 = lambda1;
                            newLambda2 = lambda2;

                            solved = true;
                        }
                    }

                    //===================================================
                    // Case 2: Only Contact Point B Active
                    //===================================================

                    if (!solved && block.k22 > 0.0f)
                    {
                        const float lambda2 =
                            -b2 / block.k22;

                        const float residual1 =
                            b1 + block.k12 * lambda2;

                        if (lambda2 >= 0.0f &&
                            residual1 >= -1.0e-5f &&
                            std::isfinite(lambda2) &&
                            std::isfinite(residual1))
                        {
                            newLambda1 = 0.0f;
                            newLambda2 = lambda2;

                            solved = true;
                        }
                    }

                    //===================================================
                    // Case 3: Only Contact Point A Active
                    //===================================================

                    if (!solved && block.k11 > 0.0f)
                    {
                        const float lambda1 =
                            -b1 / block.k11;

                        const float residual2 =
                            b2 + block.k12 * lambda1;

                        if (lambda1 >= 0.0f &&
                            residual2 >= -1.0e-5f &&
                            std::isfinite(lambda1) &&
                            std::isfinite(residual2))
                        {
                            newLambda1 = lambda1;
                            newLambda2 = 0.0f;

                            solved = true;
                        }
                    }

                    //===================================================
                    // Case 4: Neither Contact Point Active
                    //===================================================

                    if (!solved &&
                        b1 >= -1.0e-5f &&
                        b2 >= -1.0e-5f)
                    {
                        newLambda1 = 0.0f;
                        newLambda2 = 0.0f;

                        solved = true;
                    }

                    //===================================================
                    // Apply Block Solution
                    //===================================================

                    if (solved)
                    {
                        const float deltaLambda1 =
                            newLambda1 - oldLambda1;

                        const float deltaLambda2 =
                            newLambda2 - oldLambda2;

                        constraints.cachedNormalLambda[indexA] =
                            newLambda1;

                        constraints.cachedNormalLambda[indexB] =
                            newLambda2;

                        ApplyNormalImpulse(
                            indexA,
                            deltaLambda1);

                        ApplyNormalImpulse(
                            indexB,
                            deltaLambda2);
                    }
                    else
                    {
                        // Numerical fallback.
                        // Solve both points independently.
                        SolveSingleNormal(indexA);
                        SolveSingleNormal(indexB);
                    }
                }
                else
                {
                    //===================================================
                    // Scalar Fallback for Invalid Block
                    //===================================================

                    SolveSingleNormal(indexA);
                    SolveSingleNormal(indexB);
                }

                //=======================================================
                // Friction for Both Contact Points
                //=======================================================

                SolveFriction(indexA);
                SolveFriction(indexB);

                i += 2;
                continue;
            }
        }

        //===============================================================
        // Single-Point Contact
        //===============================================================

        SolveSingleNormal(indexA);
        SolveFriction(indexA);

        ++i;
    }
}

//*****************************************************************************
// Position Solve
//*****************************************************************************

void PenetrationSolver::SolvePositionColor(
    SolverBodyStorage &solverBodies,
    const ConstraintColor &color,
    uint32_t start,
    uint32_t end,
    uint32_t simdWidth)
{
    // SIMD is not used in this stage yet.
    (void)simdWidth;

    const std::vector<uint32_t> &indices =
        color.penetrationConstraints;

    end = std::min<uint32_t>(
        end,
        static_cast<uint32_t>(indices.size()));

    start = std::min(start, end);

    //===================================================================
    // Process Constraints
    //===================================================================

    for (uint32_t i = start; i < end; ++i)
    {
        const uint32_t index = indices[i];

        const float penetrationDepth =
            constraints.penetrationDepth[index];

        const float error =
            std::max(penetrationDepth - CONTACT_SLOP, 0.0f);

        if (error <= 0.0f)
            continue;

        const uint32_t a = constraints.a[index];
        const uint32_t b = constraints.b[index];

        const Vec2 normal(
            constraints.collisionNormalX[index],
            constraints.collisionNormalY[index]);

        const Vec2 localPointA(
            constraints.aCollisionPointX[index],
            constraints.aCollisionPointY[index]);

        const Vec2 localPointB(
            constraints.bCollisionPointX[index],
            constraints.bCollisionPointY[index]);

        const Vec2 worldPointA = BodyStorage::LocalToWorld(
            solverBodies.positions[a],
            solverBodies.rotations[a],
            localPointA);

        const Vec2 worldPointB = BodyStorage::LocalToWorld(
            solverBodies.positions[b],
            solverBodies.rotations[b],
            localPointB);

        const Vec2 rA =
            worldPointA - solverBodies.worldCenters[a];

        const Vec2 rB =
            worldPointB - solverBodies.worldCenters[b];

        const float wA = -rA.Cross(normal);
        const float wB = rB.Cross(normal);

        const float invMassA = solverBodies.inverseMasses[a];
        const float invMassB = solverBodies.inverseMasses[b];
        const float invIA = solverBodies.inverseInertias[a];
        const float invIB = solverBodies.inverseInertias[b];

        const float k =
            invMassA + invMassB +
            invIA * wA * wA +
            invIB * wB * wB;

        if (k <= 0.0f)
            continue;

        const float lambda =
            POSITION_FACTOR * error / k;

        const Vec2 deltaPosA =
            -normal * (invMassA * lambda);

        const Vec2 deltaPosB =
            normal * (invMassB * lambda);

        const float deltaRotA =
            wA * invIA * lambda;

        const float deltaRotB =
            wB * invIB * lambda;

        // ---------- Body A ----------

        if (invMassA > 0.0f || invIA > 0.0f)
        {
            const Vec2 newCenterA =
                solverBodies.worldCenters[a] + deltaPosA;

            solverBodies.rotations[a] += deltaRotA;

            const Vec2 rotatedLocalA = BodyStorage::LocalToWorld(
                Vec2(0.0f, 0.0f),
                solverBodies.rotations[a],
                solverBodies.localCenters[a]);

            solverBodies.positions[a] =
                newCenterA - rotatedLocalA;

            solverBodies.worldCenters[a] = newCenterA;
        }

        // ---------- Body B ----------

        if (invMassB > 0.0f || invIB > 0.0f)
        {
            const Vec2 newCenterB =
                solverBodies.worldCenters[b] + deltaPosB;

            solverBodies.rotations[b] += deltaRotB;

            const Vec2 rotatedLocalB = BodyStorage::LocalToWorld(
                Vec2(0.0f, 0.0f),
                solverBodies.rotations[b],
                solverBodies.localCenters[b]);

            solverBodies.positions[b] =
                newCenterB - rotatedLocalB;

            solverBodies.worldCenters[b] = newCenterB;
        }

        // ---------- Update Penetration Depth ----------

        const Vec2 newWorldPointA = BodyStorage::LocalToWorld(
            solverBodies.positions[a],
            solverBodies.rotations[a],
            localPointA);

        const Vec2 newWorldPointB = BodyStorage::LocalToWorld(
            solverBodies.positions[b],
            solverBodies.rotations[b],
            localPointB);

        const Vec2 relativeCorrection =
            (newWorldPointB - worldPointB) -
            (newWorldPointA - worldPointA);

        constraints.penetrationDepth[index] = std::max(
            CONTACT_SLOP,
            penetrationDepth - relativeCorrection.Dot(normal));
    }
}

//*****************************************************************************
// Storage
//*****************************************************************************

void PenetrationSolver::Clear()
{
    constraints.Clear();
}

PenetrationConstraintStorage &PenetrationSolver::GetConstraints()
{
    return constraints;
}

const PenetrationConstraintStorage &PenetrationSolver::GetConstraints() const
{
    return constraints;
}
