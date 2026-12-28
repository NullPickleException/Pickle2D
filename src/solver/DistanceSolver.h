
//*****************************************************************************
// DistanceSolver.h
//*****************************************************************************
#pragma once

#include "../Body.h"
#include "../Constraint.h"
#include "../ConstraintGraph.h"
#include "../Joint.h"

#include <vector>
#include <cstdint>

class DistanceSolver
{
public:
    //===================================================================
    // Constraint Preparation
    //===================================================================
    void Prepare(const BodyStorage &bodies,
                 const SolverBodyStorage &solverBodies,
                 const JointStorage &joints);

    //===================================================================
    // Velocity Pre-Solve
    //===================================================================

    void PreSolveColor(const BodyStorage &bodies,
                       SolverBodyStorage &solverBodies,
                       const ConstraintColor &color,
                       float dt);

    //===================================================================
    // Velocity Solver
    //===================================================================

    void SolveVelocityColor(const BodyStorage &bodies,
                            SolverBodyStorage &solverBodies,
                            const ConstraintColor &color);

    //===================================================================
    // Position Solver
    //===================================================================

    void SolvePositionColor(const BodyStorage &bodies,
                            SolverBodyStorage &solverBodies,
                            const ConstraintColor &color);

    //===================================================================
    // Storage
    //===================================================================

    void PostSolve();

    void Clear();

    DistanceConstraintStorage &GetConstraints();

    const DistanceConstraintStorage &GetConstraints() const;

private:
    //===================================================================
    // Position Solver
    //===================================================================

    void SolvePosition(const BodyStorage &bodies,
                       SolverBodyStorage &solverBodies,
                       uint32_t index);

private:
    //===================================================================
    // Constraint Data
    //===================================================================

    DistanceConstraintStorage constraints{};

    //===================================================================
    // Persistent Joint Cache
    //===================================================================

    std::vector<float> jointLambdas{};
    std::vector<uint32_t> jointGenerations{};
};
