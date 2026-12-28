//*****************************************************************************
// Island.h
//*****************************************************************************

#pragma once

#include "Body.h"

#include <vector>
#include <cstdint>

// Forward Declarations
struct JointStorage;
struct ContactManifold;

//===================================================================
// Island
//===================================================================
struct Island
{
    std::vector<BodyId> connectedBodies;

    std::vector<uint32_t> penetrationConstraints;
    std::vector<uint32_t> distanceConstraints;
};
//===================================================================
// Island Graph
//===================================================================
class IslandGraph
{
public:
    void Build(
        const BodyStorage &bodies,
        const std::vector<ContactManifold> &contacts,
        const JointStorage &joints);

    void UpdateSleepingState(BodyStorage &bodies, float dt);
    void UpdateWakeState(BodyStorage &bodies);

    const std::vector<Island> &GetIslands() const;

    void Clear();

private:
    std::vector<Island> islands;
};