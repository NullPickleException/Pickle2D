//*****************************************************************************
// BroadPhase.h
//*****************************************************************************
#pragma once

#include "Body.h"

#include <vector>
#include <cstdint>

struct BodyPair
{
    BodyId a{};
    BodyId b{};
};

class BroadPhase
{
public:
    //---------------------------------------------------------
    // Build
    //---------------------------------------------------------
    void Build(const BodyStorage &bodies, const std::vector<BodyId> &bodyIds);

    //---------------------------------------------------------
    // Accessors
    //---------------------------------------------------------
    const std::vector<BodyPair> &GetPairs() const;

    //---------------------------------------------------------
    // Clear
    //---------------------------------------------------------
    void Clear();

private:
    std::vector<BodyId> sortedBodies;
    std::vector<BodyPair> candidateBodies;
};