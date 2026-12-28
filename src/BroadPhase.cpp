
//*****************************************************************************
// BroadPhase.cpp
//*****************************************************************************

#include "BroadPhase.h"

#include <algorithm>

//---------------------------------------------------------
// Build
//---------------------------------------------------------
void BroadPhase::Build(
    const BodyStorage &bodies,
    const std::vector<BodyId> &bodyIds)
{
    sortedBodies.clear();
    candidateBodies.clear();

    //=========================================================
    // 1. Collect Valid Bodies
    //=========================================================

    for (BodyId id : bodyIds)
    {
        if (!bodies.IsValid(id))
            continue;

        if (!bodies.flags[id.index].isEnabled)
            continue;

        sortedBodies.push_back(id);
    }

    if (sortedBodies.size() < 2)
        return;

    //=========================================================
    // 2. Find Broadphase Bounds
    //=========================================================

    float minX = FLT_MAX;
    float maxX = -FLT_MAX;

    float minY = FLT_MAX;
    float maxY = -FLT_MAX;

    for (BodyId id : sortedBodies)
    {
        const AABB &aabb = bodies.aabbs[id.index];

        minX = std::min(minX, aabb.lowerBound.x);
        maxX = std::max(maxX, aabb.upperBound.x);

        minY = std::min(minY, aabb.lowerBound.y);
        maxY = std::max(maxY, aabb.upperBound.y);
    }

    //=========================================================
    // 3. Choose Sorting Axis
    //=========================================================

    const bool sortOnX = (maxX - minX) >= (maxY - minY);

    //=========================================================
    // 4. Sort Bodies
    //=========================================================

    if (sortOnX)
    {
        std::sort(
            sortedBodies.begin(),
            sortedBodies.end(),
            [&bodies](BodyId a, BodyId b)
            {
                return bodies.aabbs[a.index].lowerBound.x <
                       bodies.aabbs[b.index].lowerBound.x;
            });
    }
    else
    {
        std::sort(
            sortedBodies.begin(),
            sortedBodies.end(),
            [&bodies](BodyId a, BodyId b)
            {
                return bodies.aabbs[a.index].lowerBound.y <
                       bodies.aabbs[b.index].lowerBound.y;
            });
    }

    //=========================================================
    // 5. Generate Candidate Pairs
    //=========================================================

    for (uint32_t i = 0; i < sortedBodies.size(); ++i)
    {
        BodyId a = sortedBodies[i];
        const AABB &aabbA = bodies.aabbs[a.index];

        for (uint32_t j = i + 1; j < sortedBodies.size(); ++j)
        {
            BodyId b = sortedBodies[j];
            const AABB &aabbB = bodies.aabbs[b.index];

            // ------------------------------------------------
            // Stop when primary-axis intervals no longer overlap
            // ------------------------------------------------

            if (sortOnX)
            {
                if (aabbB.lowerBound.x > aabbA.upperBound.x)
                    break;

                // Check secondary axis.
                if (aabbB.lowerBound.y > aabbA.upperBound.y ||
                    aabbB.upperBound.y < aabbA.lowerBound.y)
                    continue;
            }
            else
            {
                if (aabbB.lowerBound.y > aabbA.upperBound.y)
                    break;

                // Check secondary axis.
                if (aabbB.lowerBound.x > aabbA.upperBound.x ||
                    aabbB.upperBound.x < aabbA.lowerBound.x)
                    continue;
            }

            // Both AABB axes overlap.
            candidateBodies.push_back({ a, b });
        }
    }
}

//---------------------------------------------------------
// Accessors
//---------------------------------------------------------
const std::vector<BodyPair> &BroadPhase::GetPairs() const
{
    return candidateBodies;
}

//---------------------------------------------------------
// Clear
//---------------------------------------------------------
void BroadPhase::Clear()
{
    sortedBodies.clear();
    candidateBodies.clear();
}
