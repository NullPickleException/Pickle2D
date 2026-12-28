//*****************************************************************************
// CollisionDetection.h
//*****************************************************************************
#pragma once

#include "math/Vec2.h"

#include <array>
#include <vector>

// Forward Declarations
struct BodyId;
struct BodyStorage;
struct PolygonShape;
struct ContactManifold;

class CollisionDetection
{
public:
    //===================================================================
    // General interface
    //===================================================================
    static bool IsColliding(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts);

private:
    //===================================================================
    // Shape-specific interfaces
    //===================================================================
    static bool IsCollidingCircleWithCircle(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts);
    static bool IsCollidingPolygonWithPolygon(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts);
    static bool IsCollidingCapsuleWithCapsule(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts);

    static bool IsCollidingCircleWithPolygon(const BodyStorage &bodies, BodyId circle, BodyId polygon, std::vector<ContactManifold> &contacts);
    static bool IsCollidingCircleWithCapsule(const BodyStorage &bodies, BodyId circle, BodyId capsule, std::vector<ContactManifold> &contacts);
    static bool IsCollidingPolygonWithCapsule(const BodyStorage &bodies, BodyId polygon, BodyId capsule, std::vector<ContactManifold> &contacts);

    //===================================================================
    // Contact Generation
    //===================================================================
    static void GeneratePolygonContacts(
        const std::vector<Vec2> &aWorldVertices,
        const std::vector<Vec2> &bWorldVertices,
        const Vec2 &collisionNormal,
        bool referenceIsA,
        ContactManifold &contactManifold);
};