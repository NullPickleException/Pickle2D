//*****************************************************************************
// Contact.h
//*****************************************************************************
#pragma once

#include "Body.h"
#include "math/Vec2.h"

#include <array>
#include <cstdint>

// Forward Declarations

//===================================================================
// Contact Point
// Represents a single point of contact between two bodies.
// Stores its world-space position and penetration depth.
//===================================================================
struct ContactPoint
{
    Vec2 position;          // World-Space contact point between 2 bodies
    float penetrationDepth; // Amount of overlap along the collision normal
};

//===================================================================
// Contact Manifold
// Groups the contact information for a pair of colliding bodies.
// Contains the bodies involved, the collision normal, and their
// contact points.
//===================================================================
struct ContactManifold
{
    BodyId a{};
    BodyId b{};

    Vec2 collisionNormal = Vec2(0.0f, 0.0f); // Collision Normal pointing from body A toward body B

    std::array<ContactPoint, 2> contactPoints;
    uint8_t contactCount = 0;

    // Frame in which this manifold was last updated.
    uint64_t lastUpdatedFrame = 0;
};
