//*****************************************************************************
// DistanceSolver.cpp
//*****************************************************************************
#include "DistanceSolver.h"

#include "../Constants.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

//===================================================================
// Solver Body Validation
//===================================================================
namespace
{
    bool HasSolverBody(const SolverBodyStorage &solverBodies, uint32_t index)
    {
        return index < solverBodies.positions.size() &&
               index < solverBodies.rotations.size() &&
               index < solverBodies.localCenters.size() &&
               index < solverBodies.worldCenters.size() &&
               index < solverBodies.linearVelocities.size() &&
               index < solverBodies.angularVelocities.size() &&
               index < solverBodies.inverseMasses.size() &&
               index < solverBodies.inverseInertias.size();
    }
}

//===================================================================
// Constraint Preparation
//===================================================================
void DistanceSolver::Prepare(
    const BodyStorage &bodies,
    const SolverBodyStorage &solverBodies,
    const JointStorage &joints)
{
    constraints.Clear();

    const DistanceJointStorage &storage = joints.distanceJoints;

    // ---------- Resize Persistent Cache ----------

    if (jointLambdas.size() < storage.active.size())
        jointLambdas.resize(storage.active.size(), 0.0f);

    if (jointGenerations.size() < storage.active.size())
        jointGenerations.resize(storage.active.size(), UINT32_MAX);

    // ---------- Prepare Constraints ----------

    for (uint32_t i = 0; i < storage.active.size(); ++i)
    {
        if (!storage.active[i])
            continue;

        // ---------- Validate Joint Storage ----------

        if (i >= storage.generations.size() ||
            i >= storage.bodyA.size() ||
            i >= storage.bodyB.size() ||
            i >= storage.localAnchorsA.size() ||
            i >= storage.localAnchorsB.size() ||
            i >= storage.lengths.size() ||
            i >= storage.enableSpring.size() ||
            i >= storage.frequencyHz.size() ||
            i >= storage.dampingRatio.size())
        {
            continue;
        }

        BodyId a = storage.bodyA[i];
        BodyId b = storage.bodyB[i];

        if (!bodies.IsValid(a) || !bodies.IsValid(b))
            continue;

        const uint32_t aIndex = a.index;
        const uint32_t bIndex = b.index;

        if (!HasSolverBody(solverBodies, aIndex) ||
            !HasSolverBody(solverBodies, bIndex))
            continue;

        if (aIndex >= bodies.flags.size() ||
            bIndex >= bodies.flags.size() ||
            aIndex >= bodies.types.size() ||
            bIndex >= bodies.types.size())
            continue;

        if (!bodies.flags[aIndex].isEnabled ||
            !bodies.flags[bIndex].isEnabled)
            continue;

        // ---------- Sleeping Bodies ----------

        const bool aSleeping =
            bodies.types[aIndex] == BodyType::DYNAMIC &&
            bodies.IsSleep(a);

        const bool bSleeping =
            bodies.types[bIndex] == BodyType::DYNAMIC &&
            bodies.IsSleep(b);

        if (aSleeping &&
            (bodies.types[bIndex] != BodyType::DYNAMIC || bSleeping))
            continue;

        if (bSleeping &&
            (bodies.types[aIndex] != BodyType::DYNAMIC || aSleeping))
            continue;

        // ---------- Validate Joint Generation ----------

        if (jointGenerations[i] != storage.generations[i])
        {
            jointGenerations[i] = storage.generations[i];
            jointLambdas[i] = 0.0f;
        }

        // ---------- Body References ----------

        constraints.a.push_back(aIndex);
        constraints.b.push_back(bIndex);

        // ---------- Joint References ----------

        constraints.jointIndex.push_back(i);
        constraints.jointGeneration.push_back(storage.generations[i]);

        // ---------- Joint Geometry ----------

        constraints.aAnchor.push_back(storage.localAnchorsA[i]);
        constraints.bAnchor.push_back(storage.localAnchorsB[i]);
        constraints.targetLength.push_back(storage.lengths[i]);

        // ---------- Spring Parameters ----------

        constraints.enableSpring.push_back(storage.enableSpring[i]);

        constraints.frequencyHz.push_back(
            std::max(0.0f, storage.frequencyHz[i]));

        constraints.dampingRatio.push_back(
            std::max(0.0f, storage.dampingRatio[i]));

        // ---------- Jacobians ----------

        constraints.linearJacobianA.emplace_back(0.0f, 0.0f);
        constraints.angularJacobianA.push_back(0.0f);

        constraints.linearJacobianB.emplace_back(0.0f, 0.0f);
        constraints.angularJacobianB.push_back(0.0f);

        // ---------- Solver Data ----------

        constraints.bias.push_back(0.0f);
        constraints.effectiveMass.push_back(0.0f);
        constraints.gamma.push_back(0.0f);

        // ---------- Warm Starting ----------

        constraints.cachedLambda.push_back(jointLambdas[i]);
    }
}

//===================================================================
// Velocity Pre-Solve
//===================================================================

void DistanceSolver::PreSolveColor(
    const BodyStorage &,
    SolverBodyStorage &solverBodies,
    const ConstraintColor &color,
    float dt)
{
    if (dt <= 0.0f)
        return;

    //===================================================================
    // Prepare Constraint Data
    //===================================================================

    for (uint32_t index : color.distanceConstraints)
    {
        const uint32_t aIndex = constraints.a[index];
        const uint32_t bIndex = constraints.b[index];

        if (!HasSolverBody(solverBodies, aIndex) ||
            !HasSolverBody(solverBodies, bIndex))
            continue;

        // ---------- World Anchors ----------

        Vec2 worldAnchorA = BodyStorage::LocalToWorld(
            solverBodies.positions[aIndex],
            solverBodies.rotations[aIndex],
            constraints.aAnchor[index]);

        Vec2 worldAnchorB = BodyStorage::LocalToWorld(
            solverBodies.positions[bIndex],
            solverBodies.rotations[bIndex],
            constraints.bAnchor[index]);

        Vec2 rA = worldAnchorA - solverBodies.worldCenters[aIndex];
        Vec2 rB = worldAnchorB - solverBodies.worldCenters[bIndex];

        Vec2 anchorDiff = worldAnchorA - worldAnchorB;

        float currentLengthSquared = anchorDiff.MagnitudeSquared();
        float currentLength = std::sqrt(currentLengthSquared);

        if (currentLength <= 1.0e-6f)
        {
            constraints.effectiveMass[index] = 0.0f;
            constraints.gamma[index] = 0.0f;
            constraints.bias[index] = 0.0f;
            continue;
        }

        // ---------- Jacobians ----------

        constraints.linearJacobianA[index] = anchorDiff * 2.0f;
        constraints.angularJacobianA[index] = rA.Cross(anchorDiff) * 2.0f;

        constraints.linearJacobianB[index] = -anchorDiff * 2.0f;
        constraints.angularJacobianB[index] = rB.Cross(-anchorDiff) * 2.0f;

        // ---------- Inverse Mass and Inertia ----------

        float inverseMassA = solverBodies.inverseMasses[aIndex];
        float inverseMassB = solverBodies.inverseMasses[bIndex];

        float inverseInertiaA = solverBodies.inverseInertias[aIndex];
        float inverseInertiaB = solverBodies.inverseInertias[bIndex];

        // ---------- Effective Mass Denominator ----------

        float denominator =
            inverseMassA *
                constraints.linearJacobianA[index].Dot(
                    constraints.linearJacobianA[index]) +
            inverseInertiaA *
                constraints.angularJacobianA[index] *
                constraints.angularJacobianA[index] +
            inverseMassB *
                constraints.linearJacobianB[index].Dot(
                    constraints.linearJacobianB[index]) +
            inverseInertiaB *
                constraints.angularJacobianB[index] *
                constraints.angularJacobianB[index];

        if (denominator <= 0.0f)
        {
            constraints.effectiveMass[index] = 0.0f;
            constraints.gamma[index] = 0.0f;
            constraints.bias[index] = 0.0f;
            continue;
        }

        // ---------- Distance Error ----------

        float targetLength = constraints.targetLength[index];

        float positionalError =
            currentLengthSquared - targetLength * targetLength;

        // ---------- Rigid Distance Joint ----------

        if (!constraints.enableSpring[index] ||
            constraints.frequencyHz[index] <= 0.0f)
        {
            constraints.gamma[index] = 0.0f;

            constraints.effectiveMass[index] = 1.0f / denominator;

            constraints.bias[index] =
                (PhysicsConstants::DISTANCE_BAUMGARTE_FACTOR / dt) *
                positionalError;

            continue;
        }

        // ---------- Spring Parameters ----------

        constexpr float TWO_PI = 6.28318530718f;

        float frequency = constraints.frequencyHz[index];
        float dampingRatio = constraints.dampingRatio[index];

        float angularFrequency = TWO_PI * frequency;

        // The current Jacobian is scaled by 2 * currentLength.
        // Convert its effective mass into the physical distance axis.

        float jacobianScale = 2.0f * currentLength;
        float jacobianScaleSquared = jacobianScale * jacobianScale;

        float physicalEffectiveMass =
            jacobianScaleSquared / denominator;

        // ---------- Spring Stiffness ----------

        float stiffness =
            physicalEffectiveMass *
            angularFrequency *
            angularFrequency;

        // ---------- Spring Damping ----------

        float damping =
            2.0f *
            physicalEffectiveMass *
            dampingRatio *
            angularFrequency;

        // ---------- Soft Constraint Coefficients ----------

        float softnessDenominator =
            dt * (damping + dt * stiffness);

        if (softnessDenominator <= 1.0e-8f)
        {
            constraints.gamma[index] = 0.0f;
            constraints.effectiveMass[index] = 1.0f / denominator;
            constraints.bias[index] = 0.0f;
            continue;
        }

        float physicalGamma = 1.0f / softnessDenominator;

        float physicalBias =
            positionalError / jacobianScale *
            dt * stiffness * physicalGamma;

        // Convert coefficients to the squared-distance Jacobian scale.

        constraints.gamma[index] =
            jacobianScaleSquared * physicalGamma;

        constraints.bias[index] =
            jacobianScale * physicalBias;

        constraints.effectiveMass[index] =
            1.0f /
            (denominator + constraints.gamma[index]);
    }

    //===================================================================
    // Warm Starting
    //===================================================================

    for (uint32_t index : color.distanceConstraints)
    {
        const uint32_t aIndex = constraints.a[index];
        const uint32_t bIndex = constraints.b[index];

        if (!HasSolverBody(solverBodies, aIndex) ||
            !HasSolverBody(solverBodies, bIndex))
            continue;

        const float lambda = constraints.cachedLambda[index];

        // ---------- Body A Impulse ----------

        const Vec2 impulseA =
            constraints.linearJacobianA[index] * lambda;

        const float angularImpulseA =
            constraints.angularJacobianA[index] * lambda;

        solverBodies.linearVelocities[aIndex] +=
            impulseA * solverBodies.inverseMasses[aIndex];

        solverBodies.angularVelocities[aIndex] +=
            angularImpulseA * solverBodies.inverseInertias[aIndex];

        // ---------- Body B Impulse ----------

        const Vec2 impulseB =
            constraints.linearJacobianB[index] * lambda;

        const float angularImpulseB =
            constraints.angularJacobianB[index] * lambda;

        solverBodies.linearVelocities[bIndex] +=
            impulseB * solverBodies.inverseMasses[bIndex];

        solverBodies.angularVelocities[bIndex] +=
            angularImpulseB * solverBodies.inverseInertias[bIndex];
    }
}

//===================================================================
// Velocity Solver
//===================================================================

void DistanceSolver::SolveVelocityColor(
    const BodyStorage &,
    SolverBodyStorage &solverBodies,
    const ConstraintColor &color)
{
    for (uint32_t index : color.distanceConstraints)
    {
        const uint32_t aIndex = constraints.a[index];
        const uint32_t bIndex = constraints.b[index];

        if (!HasSolverBody(solverBodies, aIndex) ||
            !HasSolverBody(solverBodies, bIndex))
            continue;

        // ---------- Gather Velocities ----------

        const Vec2 velocityA = solverBodies.linearVelocities[aIndex];
        const Vec2 velocityB = solverBodies.linearVelocities[bIndex];

        const float angularVelocityA =
            solverBodies.angularVelocities[aIndex];

        const float angularVelocityB =
            solverBodies.angularVelocities[bIndex];

        // ---------- Calculate Constraint Velocity ----------

        const float constraintVelocity =
            constraints.linearJacobianA[index].Dot(velocityA) +
            constraints.angularJacobianA[index] * angularVelocityA +
            constraints.linearJacobianB[index].Dot(velocityB) +
            constraints.angularJacobianB[index] * angularVelocityB;

        // ---------- Calculate Lambda ----------

        const float oldLambda = constraints.cachedLambda[index];

        const float deltaLambda =
            -constraints.effectiveMass[index] *
            (constraintVelocity +
             constraints.bias[index] +
             constraints.gamma[index] * oldLambda);

        // ---------- Update Accumulated Lambda ----------

        constraints.cachedLambda[index] += deltaLambda;

        // ---------- Calculate Impulses ----------

        const Vec2 impulseA =
            constraints.linearJacobianA[index] * deltaLambda;

        const float angularImpulseA =
            constraints.angularJacobianA[index] * deltaLambda;

        const Vec2 impulseB =
            constraints.linearJacobianB[index] * deltaLambda;

        const float angularImpulseB =
            constraints.angularJacobianB[index] * deltaLambda;

        // ---------- Apply Impulses ----------

        solverBodies.linearVelocities[aIndex] +=
            impulseA * solverBodies.inverseMasses[aIndex];

        solverBodies.angularVelocities[aIndex] +=
            angularImpulseA * solverBodies.inverseInertias[aIndex];

        solverBodies.linearVelocities[bIndex] +=
            impulseB * solverBodies.inverseMasses[bIndex];

        solverBodies.angularVelocities[bIndex] +=
            angularImpulseB * solverBodies.inverseInertias[bIndex];
    }
}

//===================================================================
// Position Solver
//===================================================================

void DistanceSolver::SolvePositionColor(
    const BodyStorage &bodies,
    SolverBodyStorage &solverBodies,
    const ConstraintColor &color)
{
    for (uint32_t index : color.distanceConstraints)
    {
        SolvePosition(bodies, solverBodies, index);
    }
}

//===================================================================
// Individual Position Constraint
//===================================================================

void DistanceSolver::SolvePosition(
    const BodyStorage &,
    SolverBodyStorage &solverBodies,
    uint32_t index)
{
    // ---------- Spring Joints ----------

    // Spring constraints are solved through velocity impulses.
    // Applying rigid positional correction would remove their softness.

    if (constraints.enableSpring[index] &&
        constraints.frequencyHz[index] > 0.0f)
    {
        return;
    }

    const uint32_t aIndex = constraints.a[index];
    const uint32_t bIndex = constraints.b[index];

    if (!HasSolverBody(solverBodies, aIndex) ||
        !HasSolverBody(solverBodies, bIndex))
        return;

    // ---------- World Anchors ----------

    Vec2 worldAnchorA = BodyStorage::LocalToWorld(
        solverBodies.positions[aIndex],
        solverBodies.rotations[aIndex],
        constraints.aAnchor[index]);

    Vec2 worldAnchorB = BodyStorage::LocalToWorld(
        solverBodies.positions[bIndex],
        solverBodies.rotations[bIndex],
        constraints.bAnchor[index]);

    Vec2 anchorDiff = worldAnchorA - worldAnchorB;

    float currentLengthSquared = anchorDiff.MagnitudeSquared();

    float targetLengthSquared =
        constraints.targetLength[index] *
        constraints.targetLength[index];

    float constraintError = currentLengthSquared - targetLengthSquared;

    // ---------- Lever Arms ----------

    Vec2 rA = worldAnchorA - solverBodies.worldCenters[aIndex];
    Vec2 rB = worldAnchorB - solverBodies.worldCenters[bIndex];

    // ---------- Jacobians ----------

    Vec2 linearJacobianA = anchorDiff * 2.0f;
    float angularJacobianA = rA.Cross(anchorDiff) * 2.0f;

    Vec2 linearJacobianB = -anchorDiff * 2.0f;
    float angularJacobianB = rB.Cross(-anchorDiff) * 2.0f;

    // ---------- Inverse Mass and Inertia ----------

    float inverseMassA = solverBodies.inverseMasses[aIndex];
    float inverseMassB = solverBodies.inverseMasses[bIndex];

    float inverseInertiaA = solverBodies.inverseInertias[aIndex];
    float inverseInertiaB = solverBodies.inverseInertias[bIndex];

    // ---------- Effective Mass ----------

    float denominator =
        inverseMassA * linearJacobianA.Dot(linearJacobianA) +
        inverseInertiaA * angularJacobianA * angularJacobianA +
        inverseMassB * linearJacobianB.Dot(linearJacobianB) +
        inverseInertiaB * angularJacobianB * angularJacobianB;

    if (denominator <= 0.0f)
        return;

    float effectiveMass = 1.0f / denominator;

    // ---------- Position Correction ----------

    constexpr float POSITION_CORRECTION_FACTOR = 0.2f;

    float lambda =
        -POSITION_CORRECTION_FACTOR *
        constraintError *
        effectiveMass;

    // ---------- Body A ----------

    if (inverseMassA > 0.0f || inverseInertiaA > 0.0f)
    {
        Vec2 positionCorrection =
            linearJacobianA * (inverseMassA * lambda);

        float rotationCorrection =
            angularJacobianA * (inverseInertiaA * lambda);

        Vec2 newWorldCenter =
            solverBodies.worldCenters[aIndex] + positionCorrection;

        float newRotation =
            solverBodies.rotations[aIndex] + rotationCorrection;

        solverBodies.rotations[aIndex] = newRotation;
        solverBodies.worldCenters[aIndex] = newWorldCenter;

        solverBodies.positions[aIndex] =
            newWorldCenter -
            BodyStorage::LocalToWorld(
                Vec2(0.0f, 0.0f),
                newRotation,
                solverBodies.localCenters[aIndex]);
    }

    // ---------- Body B ----------

    if (inverseMassB > 0.0f || inverseInertiaB > 0.0f)
    {
        Vec2 positionCorrection =
            linearJacobianB * (inverseMassB * lambda);

        float rotationCorrection =
            angularJacobianB * (inverseInertiaB * lambda);

        Vec2 newWorldCenter =
            solverBodies.worldCenters[bIndex] + positionCorrection;

        float newRotation =
            solverBodies.rotations[bIndex] + rotationCorrection;

        solverBodies.rotations[bIndex] = newRotation;
        solverBodies.worldCenters[bIndex] = newWorldCenter;

        solverBodies.positions[bIndex] =
            newWorldCenter -
            BodyStorage::LocalToWorld(
                Vec2(0.0f, 0.0f),
                newRotation,
                solverBodies.localCenters[bIndex]);
    }
}

//===================================================================
// Persistent Joint Cache
//===================================================================

void DistanceSolver::PostSolve()
{
    for (uint32_t i = 0; i < constraints.Size(); ++i)
    {
        uint32_t index = constraints.jointIndex[i];

        if (index >= jointLambdas.size())
            continue;

        if (jointGenerations[index] != constraints.jointGeneration[i])
            continue;

        jointLambdas[index] = constraints.cachedLambda[i];
    }
}

//===================================================================
// Storage
//===================================================================

void DistanceSolver::Clear()
{
    constraints.Clear();

    jointLambdas.clear();
    jointGenerations.clear();
}

//===================================================================
// Constraint Access
//===================================================================

DistanceConstraintStorage &DistanceSolver::GetConstraints()
{
    return constraints;
}

const DistanceConstraintStorage &DistanceSolver::GetConstraints() const
{
    return constraints;
}
