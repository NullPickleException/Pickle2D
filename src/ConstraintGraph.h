
//*****************************************************************************
// ConstraintGraph.h
//*****************************************************************************

#pragma once

#include "Body.h"
#include "Constraint.h"

#include <vector>
#include <cstdint>

//===================================================================
// Constraint Color
//===================================================================

struct ConstraintColor
{
    std::vector<uint32_t> penetrationConstraints;
    std::vector<uint32_t> penetrationBlocks;

    std::vector<uint32_t> distanceConstraints;
};

//===================================================================
// Constraint Graph
//===================================================================

class ConstraintGraph
{
public:
    void Build(
        const BodyStorage &bodies,
        const SolverBodyStorage &solverBodies,
        const PenetrationConstraintStorage &penetrationConstraints,
        const DistanceConstraintStorage &distanceConstraints);

    void Clear();

    const std::vector<ConstraintColor> &GetColors() const;

private:
    std::vector<ConstraintColor> constraintColors;
};
