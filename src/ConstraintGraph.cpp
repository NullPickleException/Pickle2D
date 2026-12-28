
//*****************************************************************************
// ConstraintGraph.cpp
//*****************************************************************************

#include "ConstraintGraph.h"

#include <algorithm>
#include <array>

//===================================================================
// Build Constraint Graph
//===================================================================

void ConstraintGraph::Build(
    const BodyStorage &bodies,
    const SolverBodyStorage &solverBodies,
    const PenetrationConstraintStorage &penetrationConstraints,
    const DistanceConstraintStorage &distanceConstraints)
{
    constraintColors.clear();

    // ---------- Body Color Tracking ----------

    // Each body stores the colors in which it is already used.
    std::vector<std::vector<uint32_t>> bodyColors(
        bodies.activeBodies.size());

    // Temporary color occupancy.
    std::vector<uint8_t> usedColors;

    // ---------- Validate Movable Body ----------

    const auto isMovableBody =
        [&](uint32_t bodyIndex) -> bool
    {
        if (bodyIndex >= bodies.activeBodies.size())
            return false;

        if (!bodies.activeBodies[bodyIndex])
            return false;

        if (bodyIndex >= solverBodies.inverseMasses.size() ||
            bodyIndex >= solverBodies.inverseInertias.size())
        {
            return false;
        }

        return solverBodies.inverseMasses[bodyIndex] != 0.0f ||
               solverBodies.inverseInertias[bodyIndex] != 0.0f;
    };

    // ---------- Find Color ----------

    const auto findColor =
        [&](const std::array<uint32_t, 4> &bodyIndices,
            uint32_t bodyCount) -> uint32_t
    {
        usedColors.assign(constraintColors.size(), 0);

        // Mark colors already occupied by these bodies.
        for (uint32_t i = 0; i < bodyCount; ++i)
        {
            const uint32_t bodyIndex = bodyIndices[i];

            if (!isMovableBody(bodyIndex))
                continue;

            for (uint32_t colorIndex : bodyColors[bodyIndex])
            {
                usedColors[colorIndex] = 1;
            }
        }

        // Find the first available color.
        uint32_t colorIndex = 0;

        while (colorIndex < usedColors.size() &&
               usedColors[colorIndex])
        {
            ++colorIndex;
        }

        // Create a new color if necessary.
        if (colorIndex == constraintColors.size())
        {
            constraintColors.emplace_back();
        }

        // Register this color with the involved bodies.
        for (uint32_t i = 0; i < bodyCount; ++i)
        {
            const uint32_t bodyIndex = bodyIndices[i];

            if (!isMovableBody(bodyIndex))
                continue;

            // Avoid registering the same body twice.
            bool duplicate = false;

            for (uint32_t j = 0; j < i; ++j)
            {
                if (bodyIndices[j] == bodyIndex)
                {
                    duplicate = true;
                    break;
                }
            }

            if (!duplicate)
                bodyColors[bodyIndex].push_back(colorIndex);
        }

        return colorIndex;
    };

    // ---------- Penetration Constraints ----------

    for (uint32_t i = 0; i < penetrationConstraints.Size(); ++i)
    {
        // ---------- Validate Constraint ----------

        if (i >= penetrationConstraints.a.size() ||
            i >= penetrationConstraints.b.size())
        {
            continue;
        }

        // ---------- Check Contact Block ----------

        uint32_t blockIndex = UINT32_MAX;

        if (i < penetrationConstraints.contactBlockIndices.size())
            blockIndex = penetrationConstraints.contactBlockIndices[i];

        const bool isBlock =
            blockIndex < penetrationConstraints.contactBlocks.size();

        // ---------- Contact Block ----------

        if (isBlock)
        {
            const ContactBlock &block =
                penetrationConstraints.contactBlocks[blockIndex];

            // Process each block only once.
            if (i != block.constraintA)
                continue;

            const uint32_t constraintA = block.constraintA;
            const uint32_t constraintB = block.constraintB;

            // ---------- Validate Block ----------

            if (constraintA >= penetrationConstraints.Size() ||
                constraintB >= penetrationConstraints.Size())
            {
                continue;
            }

            if (constraintA >= penetrationConstraints.a.size() ||
                constraintA >= penetrationConstraints.b.size() ||
                constraintB >= penetrationConstraints.a.size() ||
                constraintB >= penetrationConstraints.b.size())
            {
                continue;
            }

            // ---------- Assign Color ----------

            const std::array<uint32_t, 4> bodyIndices =
            {
                penetrationConstraints.a[constraintA],
                penetrationConstraints.b[constraintA],
                penetrationConstraints.a[constraintB],
                penetrationConstraints.b[constraintB]
            };

            const uint32_t colorIndex =
                findColor(bodyIndices, 4);

            ConstraintColor &color =
                constraintColors[colorIndex];

            color.penetrationConstraints.push_back(constraintA);
            color.penetrationConstraints.push_back(constraintB);

            color.penetrationBlocks.push_back(blockIndex);

            continue;
        }

        // ---------- Scalar Penetration Constraint ----------

        const std::array<uint32_t, 4> bodyIndices =
        {
            penetrationConstraints.a[i],
            penetrationConstraints.b[i],
            UINT32_MAX,
            UINT32_MAX
        };

        const uint32_t colorIndex =
            findColor(bodyIndices, 2);

        constraintColors[colorIndex].penetrationConstraints.push_back(i);
    }

    // ---------- Distance Constraints ----------

    for (uint32_t i = 0; i < distanceConstraints.Size(); ++i)
    {
        // ---------- Validate Constraint ----------

        if (i >= distanceConstraints.a.size() ||
            i >= distanceConstraints.b.size())
        {
            continue;
        }

        // ---------- Assign Color ----------

        const std::array<uint32_t, 4> bodyIndices =
        {
            distanceConstraints.a[i],
            distanceConstraints.b[i],
            UINT32_MAX,
            UINT32_MAX
        };

        const uint32_t colorIndex =
            findColor(bodyIndices, 2);

        constraintColors[colorIndex].distanceConstraints.push_back(i);
    }
}

//===================================================================
// Clear
//===================================================================

void ConstraintGraph::Clear()
{
    constraintColors.clear();
}

//===================================================================
// Get Colors
//===================================================================

const std::vector<ConstraintColor> &ConstraintGraph::GetColors() const
{
    return constraintColors;
}
