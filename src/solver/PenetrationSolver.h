
//*****************************************************************************
// PenetrationSolver.h
//*****************************************************************************

#pragma once

#include "../Body.h"
#include "../Contact.h"
#include "../Constraint.h"
#include "../ConstraintGraph.h"

#include <vector>
#include <cstdint>

//*****************************************************************************
// PenetrationSolver
//*****************************************************************************

class PenetrationSolver
{
public:
    // ---------- Preparation ----------
    void Prepare(
        const BodyStorage &bodies,
        const SolverBodyStorage &solverBodies,
        const std::vector<ContactManifold> &contactManifolds);

    // ---------- Solving ----------
    void PreSolveColor(
        SolverBodyStorage &solverBodies,
        const ConstraintColor &color,
        float dt,
        uint32_t start,
        uint32_t end,
        uint32_t simdWidth);

    void SolveVelocityColor(
        SolverBodyStorage &solverBodies,
        const ConstraintColor &color,
        uint32_t start,
        uint32_t end,
        uint32_t simdWidth);

    void SolvePositionColor(
        SolverBodyStorage &solverBodies,
        const ConstraintColor &color,
        uint32_t start,
        uint32_t end,
        uint32_t simdWidth);

    // ---------- Storage ----------

    void Clear();

    PenetrationConstraintStorage &GetConstraints();
    const PenetrationConstraintStorage &GetConstraints() const;

private:
    PenetrationConstraintStorage constraints;
};
