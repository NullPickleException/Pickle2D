//*****************************************************************************
// CollisionDetection.cpp
//*****************************************************************************

#include "CollisionDetection.h"
#include "Contact.h"
#include "Body.h"
#include "Shape.h"

#include "math/Vec2.h"

#include <iostream>
#include <vector>
#include <cstdint>
#include <limits>
#include <algorithm>
#include <cmath>

//===================================================================
// General interface
//===================================================================
bool CollisionDetection::IsColliding(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts)
{
    if (!bodies.IsValid(a) || !bodies.IsValid(b))
        return false;

    ShapeType shapeTypeA = bodies.shapes[a.index]->GetType();
    ShapeType shapeTypeB = bodies.shapes[b.index]->GetType();

    //---------------------------------------------------------
    // Treat Box as Polygon
    //---------------------------------------------------------
    if (shapeTypeA == ShapeType::BOX)
        shapeTypeA = ShapeType::POLYGON;
    if (shapeTypeB == ShapeType::BOX)
        shapeTypeB = ShapeType::POLYGON;

    //---------------------------------------------------------
    //  Normalize Shape Order
    //---------------------------------------------------------
    if (shapeTypeA > shapeTypeB)
    {
        std::swap(shapeTypeA, shapeTypeB);
        std::swap(a, b);
    }

    if (shapeTypeA == ShapeType::CIRCLE && shapeTypeB == ShapeType::CIRCLE)
    {
        return IsCollidingCircleWithCircle(bodies, a, b, contacts);
    }
    else if (shapeTypeA == ShapeType::POLYGON && shapeTypeB == ShapeType::POLYGON)
    {
        return IsCollidingPolygonWithPolygon(bodies, a, b, contacts);
    }
    else if (shapeTypeA == ShapeType::CAPSULE && shapeTypeB == ShapeType::CAPSULE)
    {
        return IsCollidingCapsuleWithCapsule(bodies, a, b, contacts);
    }
    else if (shapeTypeA == ShapeType::CIRCLE && shapeTypeB == ShapeType::POLYGON)
    {
        return IsCollidingCircleWithPolygon(bodies, a, b, contacts);
    }
    else if (shapeTypeA == ShapeType::CIRCLE && shapeTypeB == ShapeType::CAPSULE)
    {
        return IsCollidingCircleWithCapsule(bodies, a, b, contacts);
    }
    else if (shapeTypeA == ShapeType::POLYGON && shapeTypeB == ShapeType::CAPSULE)
    {
        return IsCollidingPolygonWithCapsule(bodies, a, b, contacts);
    }

    return false;
}

//===================================================================
// Shape-specific interfaces
//===================================================================
bool CollisionDetection::IsCollidingCircleWithCircle(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts)
{
    if (!bodies.IsValid(a) || !bodies.IsValid(b))
        return false;

    uint32_t aIndex = a.index;
    uint32_t bIndex = b.index;

    float radiusA = static_cast<CircleShape *>(bodies.shapes[aIndex].get())->radius;
    float radiusB = static_cast<CircleShape *>(bodies.shapes[bIndex].get())->radius;

    Vec2 ab = (bodies.positions[bIndex] - bodies.positions[aIndex]);
    float distance = ab.Magnitude();

    float radiusSum = radiusA + radiusB;

    //---------------------------------------------------------
    //  No Collision Check
    //---------------------------------------------------------
    if (distance > radiusSum)
    {
        return false;
    }

    //---------------------------------------------------------
    // Fill Contact Information
    //---------------------------------------------------------
    ContactManifold contactManifold;
    contactManifold.a = a;
    contactManifold.b = b;

    contactManifold.collisionNormal = (distance != 0.0f)
                                          ? ab.Normalized()
                                          : Vec2(1.0f, 0.0f);

    Vec2 start = bodies.positions[bIndex] - contactManifold.collisionNormal * radiusB;
    Vec2 end = bodies.positions[aIndex] + contactManifold.collisionNormal * radiusA;

    ContactPoint contactPoint;
    contactPoint.position = (start + end) * 0.5f;
    contactPoint.penetrationDepth = (end - start).Magnitude();

    contactManifold.contactPoints[0] = contactPoint;
    contactManifold.contactCount = 1;

    contacts.push_back(contactManifold);

    return true;
}

//===================================================================
// Polygon vs Polygon
//===================================================================
bool CollisionDetection::IsCollidingPolygonWithPolygon(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts)
{
    if (!bodies.IsValid(a) || !bodies.IsValid(b))
        return false;

    uint32_t aIndex = a.index;
    uint32_t bIndex = b.index;

    PolygonShape *aPolygonShape =
        static_cast<PolygonShape *>(bodies.shapes[aIndex].get());

    PolygonShape *bPolygonShape =
        static_cast<PolygonShape *>(bodies.shapes[bIndex].get());

    Vec2 aPolygonPosition = bodies.positions[aIndex];
    Vec2 bPolygonPosition = bodies.positions[bIndex];
    float aPolygonRotation = bodies.rotations[aIndex];
    float bPolygonRotation = bodies.rotations[bIndex];

    //---------------------------------------------------------
    // Find World Vertices
    //---------------------------------------------------------
    std::vector<Vec2> aWorldVertices;
    aWorldVertices.reserve(aPolygonShape->GetLocalVertices().size());

    std::vector<Vec2> bWorldVertices;
    bWorldVertices.reserve(bPolygonShape->GetLocalVertices().size());

    for (const auto &vertex : aPolygonShape->GetLocalVertices())
        aWorldVertices.push_back(vertex.Rotate(aPolygonRotation) + aPolygonPosition);

    for (const auto &vertex : bPolygonShape->GetLocalVertices())
        bWorldVertices.push_back(vertex.Rotate(bPolygonRotation) + bPolygonPosition);

    if (aWorldVertices.size() < 3 || bWorldVertices.size() < 3)
        return false;

    //---------------------------------------------------------
    // Find Normalized Polygon Normal Vectors
    //---------------------------------------------------------
    std::vector<Vec2> aPolygonNormals;
    aPolygonNormals.reserve(aWorldVertices.size());

    std::vector<Vec2> bPolygonNormals;
    bPolygonNormals.reserve(bWorldVertices.size());

    for (uint32_t i = 0; i < aWorldVertices.size(); i++)
    {
        Vec2 edge = aWorldVertices[(i + 1) % aWorldVertices.size()] - aWorldVertices[i];

        if (edge.MagnitudeSquared() <= 0.0f)
            continue;

        aPolygonNormals.push_back(edge.Perpendicular().Normalized());
    }

    for (uint32_t i = 0; i < bWorldVertices.size(); i++)
    {
        Vec2 edge = bWorldVertices[(i + 1) % bWorldVertices.size()] - bWorldVertices[i];

        if (edge.MagnitudeSquared() <= 0.0f)
            continue;

        bPolygonNormals.push_back(edge.Perpendicular().Normalized());
    }

    //---------------------------------------------------------
    // Separating Axis Theorem
    //---------------------------------------------------------
    float minimumPenetration = std::numeric_limits<float>::max();
    Vec2 collisionNormal(0.0f, 0.0f);
    bool referenceIsA = true;

    auto TestAxes = [&](const std::vector<Vec2> &normals, bool axesBelongToA) -> bool
    {
        for (const Vec2 &axis : normals)
        {
            float aMin = std::numeric_limits<float>::max();
            float aMax = std::numeric_limits<float>::lowest();

            float bMin = std::numeric_limits<float>::max();
            float bMax = std::numeric_limits<float>::lowest();

            //---------------------------------------------
            // Project Polygon A
            //---------------------------------------------
            for (const Vec2 &vertex : aWorldVertices)
            {
                float projection = vertex.Dot(axis);

                aMin = std::min(aMin, projection);
                aMax = std::max(aMax, projection);
            }

            //---------------------------------------------
            // Project Polygon B
            //---------------------------------------------
            for (const Vec2 &vertex : bWorldVertices)
            {
                float projection = vertex.Dot(axis);

                bMin = std::min(bMin, projection);
                bMax = std::max(bMax, projection);
            }

            //---------------------------------------------
            // Check Separation
            //---------------------------------------------
            if (aMax < bMin || bMax < aMin)
                return false;

            //---------------------------------------------
            // Find Minimum Translation Distance
            //---------------------------------------------
            float positiveOverlap = aMax - bMin;
            float negativeOverlap = bMax - aMin;

            float penetration = std::min(positiveOverlap, negativeOverlap);

            if (penetration < minimumPenetration)
            {
                minimumPenetration = penetration;
                referenceIsA = axesBelongToA;

                // Axis oriented so it always points from A toward B
                if (positiveOverlap < negativeOverlap)
                    collisionNormal = axis;
                else
                    collisionNormal = -axis;
            }
        }

        return true;
    };

    if (!TestAxes(aPolygonNormals, true))
        return false;

    if (!TestAxes(bPolygonNormals, false))
        return false;

    // Every edge was degenerate, nothing to collide with
    if (collisionNormal.MagnitudeSquared() <= 0.0f)
        return false;

    //---------------------------------------------------------
    // Create Contact Manifold
    //---------------------------------------------------------
    ContactManifold contactManifold;
    contactManifold.a = a;
    contactManifold.b = b;
    contactManifold.collisionNormal = collisionNormal;

    GeneratePolygonContacts(
        aWorldVertices,
        bWorldVertices,
        collisionNormal,
        referenceIsA,
        contactManifold);

    contacts.push_back(contactManifold);

    return true;
}

bool CollisionDetection::IsCollidingCapsuleWithCapsule(const BodyStorage &bodies, BodyId a, BodyId b, std::vector<ContactManifold> &contacts)
{
    if (!bodies.IsValid(a) || !bodies.IsValid(b))
        return false;

    uint32_t capsuleAIndex = a.index;
    uint32_t capsuleBIndex = b.index;

    CapsuleShape *capsuleA = static_cast<CapsuleShape *>(bodies.shapes[capsuleAIndex].get());
    CapsuleShape *capsuleB = static_cast<CapsuleShape *>(bodies.shapes[capsuleBIndex].get());

    if (!capsuleA || !capsuleB)
        return false;

    const Vec2 &capsuleAPosition = bodies.positions[capsuleAIndex];
    const Vec2 &capsuleBPosition = bodies.positions[capsuleBIndex];

    float capsuleAAngle = bodies.rotations[capsuleAIndex];
    float capsuleBAngle = bodies.rotations[capsuleBIndex];

    //---------------------------------------------------------
    // Find Center Line Endpoints
    //---------------------------------------------------------
    Vec2 capsuleAUpDir = Vec2(0.0f, 1.0f).Rotate(capsuleAAngle);
    Vec2 capsuleBUpDir = Vec2(0.0f, 1.0f).Rotate(capsuleBAngle);

    Vec2 capsuleAStart = capsuleAPosition - capsuleAUpDir * (capsuleA->height * 0.5f);
    Vec2 capsuleAEnd = capsuleAPosition + capsuleAUpDir * (capsuleA->height * 0.5f);
    Vec2 capsuleBStart = capsuleBPosition - capsuleBUpDir * (capsuleB->height * 0.5f);
    Vec2 capsuleBEnd = capsuleBPosition + capsuleBUpDir * (capsuleB->height * 0.5f);

    //---------------------------------------------------------
    // Find Closest Points Between Center Lines
    //---------------------------------------------------------
    Vec2 capsuleADirection = capsuleAEnd - capsuleAStart;
    Vec2 capsuleBDirection = capsuleBEnd - capsuleBStart;
    Vec2 positionDifference = capsuleAStart - capsuleBStart;

    float capsuleALengthSquared = capsuleADirection.Dot(capsuleADirection);
    float directionDotProduct = capsuleADirection.Dot(capsuleBDirection);
    float capsuleBLengthSquared = capsuleBDirection.Dot(capsuleBDirection);
    float offsetDotA = capsuleADirection.Dot(positionDifference);
    float offsetDotB = capsuleBDirection.Dot(positionDifference);

    float capsuleAParameter = 0.0f;
    float capsuleBParameter = 0.0f;

    const float epsilon = 1e-8f;

    if (capsuleALengthSquared <= epsilon && capsuleBLengthSquared <= epsilon)
    {
        capsuleAParameter = 0.0f;
        capsuleBParameter = 0.0f;
    }
    else if (capsuleALengthSquared <= epsilon)
    {
        capsuleAParameter = 0.0f;
        capsuleBParameter = std::clamp(offsetDotB / capsuleBLengthSquared, 0.0f, 1.0f);
    }
    else if (capsuleBLengthSquared <= epsilon)
    {
        capsuleBParameter = 0.0f;
        capsuleAParameter = std::clamp(-offsetDotA / capsuleALengthSquared, 0.0f, 1.0f);
    }
    else
    {
        float denominator = capsuleALengthSquared * capsuleBLengthSquared - directionDotProduct * directionDotProduct;

        if (denominator > epsilon)
            capsuleAParameter = std::clamp((directionDotProduct * offsetDotB - capsuleBLengthSquared * offsetDotA) / denominator, 0.0f, 1.0f);

        capsuleBParameter = (directionDotProduct * capsuleAParameter + offsetDotB) / capsuleBLengthSquared;

        if (capsuleBParameter < 0.0f)
        {
            capsuleBParameter = 0.0f;
            capsuleAParameter = std::clamp(-offsetDotA / capsuleALengthSquared, 0.0f, 1.0f);
        }
        else if (capsuleBParameter > 1.0f)
        {
            capsuleBParameter = 1.0f;
            capsuleAParameter = std::clamp((directionDotProduct - offsetDotA) / capsuleALengthSquared, 0.0f, 1.0f);
        }
    }

    Vec2 closestPointA = capsuleAStart + capsuleADirection * capsuleAParameter;
    Vec2 closestPointB = capsuleBStart + capsuleBDirection * capsuleBParameter;

    //---------------------------------------------------------
    // Distance Test
    //---------------------------------------------------------
    float radiusSum = capsuleA->radius + capsuleB->radius;
    Vec2 normal = closestPointB - closestPointA;

    float distanceSquared = normal.MagnitudeSquared();

    if (distanceSquared > radiusSum * radiusSum)
        return false;

    //---------------------------------------------------------
    // Calculate Contact Normal
    //---------------------------------------------------------
    float distance = std::sqrt(distanceSquared);

    if (distance > epsilon)
    {
        normal /= distance;
    }
    else
    {
        if (capsuleALengthSquared > capsuleBLengthSquared && capsuleALengthSquared > epsilon)
            normal = capsuleADirection.Perpendicular().Normalized();
        else if (capsuleBLengthSquared > epsilon)
            normal = capsuleBDirection.Perpendicular().Normalized();
        else
            normal = Vec2(1.0f, 0.0f);

        if (normal.Dot(capsuleBPosition - capsuleAPosition) < 0.0f)
            normal = -normal;
    }

    //---------------------------------------------------------
    // Calculate Contact Information
    //---------------------------------------------------------
    float penetrationDepth = radiusSum - distance;

    Vec2 surfaceA = closestPointA + normal * capsuleA->radius;
    Vec2 surfaceB = closestPointB - normal * capsuleB->radius;

    ContactPoint contactPoint;
    contactPoint.position = (surfaceA + surfaceB) * 0.5f;
    contactPoint.penetrationDepth = penetrationDepth;

    //---------------------------------------------------------
    // Fill Contact Manifold
    //---------------------------------------------------------
    ContactManifold contactManifold;

    contactManifold.a = a;
    contactManifold.b = b;
    contactManifold.collisionNormal = normal;
    contactManifold.contactPoints[0] = contactPoint;
    contactManifold.contactCount = 1;

    contacts.push_back(contactManifold);

    return true;
}

bool CollisionDetection::IsCollidingCircleWithPolygon(const BodyStorage &bodies, BodyId circle, BodyId polygon, std::vector<ContactManifold> &contacts)
{
    if (!bodies.IsValid(circle) || !bodies.IsValid(polygon))
        return false;

    uint32_t circleIndex = circle.index;
    uint32_t polygonIndex = polygon.index;

    CircleShape *circleShape = static_cast<CircleShape *>(bodies.shapes[circleIndex].get());
    PolygonShape *polygonShape = static_cast<PolygonShape *>(bodies.shapes[polygonIndex].get());

    if (!circleShape || !polygonShape)
        return false;

    float circleRadius = circleShape->radius;
    Vec2 circlePos = bodies.positions[circleIndex];

    Vec2 polygonPos = bodies.positions[polygonIndex];
    float polygonRotation = bodies.rotations[polygonIndex];

    //---------------------------------------------------------
    // Transform Polygon Vertices from Local to World
    //---------------------------------------------------------
    const std::vector<Vec2> &polygonLocalVertices = polygonShape->GetLocalVertices();
    const uint32_t vertexCount = static_cast<uint32_t>(polygonLocalVertices.size());

    if (vertexCount < 3)
        return false;

    std::vector<Vec2> polygonWorldVertices;
    polygonWorldVertices.reserve(vertexCount);

    for (const Vec2 &v : polygonLocalVertices)
        polygonWorldVertices.push_back(v.Rotate(polygonRotation) + polygonPos);

    //---------------------------------------------------------
    // Find Face with Maximum Projection
    //---------------------------------------------------------
    bool isOutside = false;

    Vec2 minCurrVertex = polygonWorldVertices[0];
    Vec2 minNextVertex = polygonWorldVertices[1];
    Vec2 minNormal = (minNextVertex - minCurrVertex).Perpendicular();

    float distanceCircleEdge = std::numeric_limits<float>::lowest();

    for (uint32_t i = 0; i < vertexCount; ++i)
    {
        uint32_t currVertex = i;
        uint32_t nextVertex = (i + 1) % vertexCount;

        Vec2 edge = polygonWorldVertices[nextVertex] - polygonWorldVertices[currVertex];

        if (edge.MagnitudeSquared() <= 0.0f)
            continue;

        Vec2 normal = edge.Perpendicular();

        Vec2 vertexToCircleCenter = circlePos - polygonWorldVertices[currVertex];
        float projection = vertexToCircleCenter.Dot(normal);

        if (projection > distanceCircleEdge)
        {
            distanceCircleEdge = projection;
            minCurrVertex = polygonWorldVertices[currVertex];
            minNextVertex = polygonWorldVertices[nextVertex];
            minNormal = normal;
        }
    }

    isOutside = distanceCircleEdge > 0.0f;

    //---------------------------------------------------------
    // Fill Contact Information
    //---------------------------------------------------------
    ContactManifold contactManifold;
    contactManifold.a = circle;
    contactManifold.b = polygon;

    if (isOutside)
    {
        //---------------------------------------------------------
        // Region A: Closest Feature is minCurrVertex
        //---------------------------------------------------------
        Vec2 v1 = circlePos - minCurrVertex;
        Vec2 v2 = minNextVertex - minCurrVertex;

        if (v1.Dot(v2) < 0.0f)
        {
            float distance = v1.Magnitude();

            if (distance > circleRadius)
                return false;

            Vec2 normal = -v1.Normalized();

            contactManifold.collisionNormal = normal;
            contactManifold.contactPoints[0].position = circlePos + normal * circleRadius;
            contactManifold.contactPoints[0].penetrationDepth = circleRadius - distance;
            contactManifold.contactCount = 1;
        }
        else
        {
            //---------------------------------------------------------
            // Region B: Closest Feature is minNextVertex
            //---------------------------------------------------------
            v1 = circlePos - minNextVertex;
            v2 = minCurrVertex - minNextVertex;

            if (v1.Dot(v2) < 0.0f)
            {
                float distance = v1.Magnitude();

                if (distance > circleRadius)
                    return false;

                Vec2 normal = -v1.Normalized();

                contactManifold.collisionNormal = normal;
                contactManifold.contactPoints[0].position = circlePos + normal * circleRadius;
                contactManifold.contactPoints[0].penetrationDepth = circleRadius - distance;
                contactManifold.contactCount = 1;
            }
            else
            {
                //---------------------------------------------------------
                // Region C: Closest Feature is the Edge
                //---------------------------------------------------------
                if (distanceCircleEdge > circleRadius)
                    return false;

                contactManifold.collisionNormal = -minNormal;
                contactManifold.contactPoints[0].position = circlePos + contactManifold.collisionNormal * circleRadius;
                contactManifold.contactPoints[0].penetrationDepth = circleRadius - distanceCircleEdge;
                contactManifold.contactCount = 1;
            }
        }
    }
    else
    {
        //---------------------------------------------------------
        // Circle Center is Inside the Polygon
        //---------------------------------------------------------
        contactManifold.collisionNormal = -minNormal;
        contactManifold.contactPoints[0].position = circlePos - contactManifold.collisionNormal * circleRadius;
        contactManifold.contactPoints[0].penetrationDepth = circleRadius - distanceCircleEdge;
        contactManifold.contactCount = 1;
    }

    contacts.push_back(contactManifold);

    return true;
}

bool CollisionDetection::IsCollidingCircleWithCapsule(const BodyStorage &bodies, BodyId circle, BodyId capsule, std::vector<ContactManifold> &contacts)
{
    if (!bodies.IsValid(circle) || !bodies.IsValid(capsule))
        return false;

    uint32_t circleIndex = circle.index;
    uint32_t capsuleIndex = capsule.index;

    CircleShape *circleShape = static_cast<CircleShape *>(bodies.shapes[circleIndex].get());
    CapsuleShape *capsuleShape = static_cast<CapsuleShape *>(bodies.shapes[capsuleIndex].get());

    if (!circleShape || !capsuleShape)
        return false;

    Vec2 circlePosition = bodies.positions[circleIndex];
    Vec2 capsulePosition = bodies.positions[capsuleIndex];
    float capsuleRotation = bodies.rotations[capsuleIndex];

    //---------------------------------------------------------
    // Find Closest Point on Capsule Center Line
    //---------------------------------------------------------

    Vec2 capsuleUpDir = Vec2(0.0f, 1.0f).Rotate(capsuleRotation);

    Vec2 capsuleStart = capsulePosition - capsuleUpDir * (capsuleShape->height * 0.5f);
    Vec2 capsuleEnd = capsulePosition + capsuleUpDir * (capsuleShape->height * 0.5f);

    Vec2 capsuleDirection = capsuleEnd - capsuleStart;
    float capsuleLengthSquared = capsuleDirection.MagnitudeSquared();

    float projection = (circlePosition - capsuleStart).Dot(capsuleDirection) / capsuleLengthSquared;
    projection = std::clamp(projection, 0.0f, 1.0f);

    Vec2 closestPointOnCapsule = capsuleStart + capsuleDirection * projection;

    //---------------------------------------------------------
    // Distance Test
    //---------------------------------------------------------
    Vec2 positionDifference = closestPointOnCapsule - circlePosition;
    float distance = positionDifference.Magnitude();

    float radiusSum = circleShape->radius + capsuleShape->radius;

    if (distance > radiusSum)
        return false;

    //---------------------------------------------------------
    // Calculate Contact Information
    //---------------------------------------------------------
    Vec2 normal = distance > 0.0001f ? positionDifference / distance : capsuleUpDir.Perpendicular();

    Vec2 circleSurfacePoint = circlePosition + normal * circleShape->radius;
    Vec2 capsuleSurfacePoint = closestPointOnCapsule - normal * capsuleShape->radius;

    //---------------------------------------------------------
    // Fill Contact Information
    //---------------------------------------------------------
    ContactManifold contactManifold;
    contactManifold.a = circle;
    contactManifold.b = capsule;
    contactManifold.collisionNormal = normal;

    ContactPoint contactPoint;
    contactPoint.position = (circleSurfacePoint + capsuleSurfacePoint) * 0.5f;
    contactPoint.penetrationDepth = radiusSum - distance;

    contactManifold.contactPoints[0] = contactPoint;
    contactManifold.contactCount = 1;

    contacts.push_back(contactManifold);

    return true;
}

bool CollisionDetection::IsCollidingPolygonWithCapsule(
    const BodyStorage &bodies,
    BodyId polygon,
    BodyId capsule,
    std::vector<ContactManifold> &contacts)

{
    if (!bodies.IsValid(polygon) || !bodies.IsValid(capsule))
        return false;

    uint32_t polygonIndex = polygon.index;
    uint32_t capsuleIndex = capsule.index;

    PolygonShape *polygonShape = static_cast<PolygonShape *>(bodies.shapes[polygonIndex].get());
    CapsuleShape *capsuleShape = static_cast<CapsuleShape *>(bodies.shapes[capsuleIndex].get());

    if (!polygonShape || !capsuleShape)
        return false;

    Vec2 polygonPosition = bodies.positions[polygonIndex];
    float polygonRotation = bodies.rotations[polygonIndex];

    Vec2 capsulePosition = bodies.positions[capsuleIndex];
    float capsuleRotation = bodies.rotations[capsuleIndex];

    const std::vector<Vec2> &localVertices = polygonShape->GetLocalVertices();

    if (localVertices.size() < 3)
        return false;

    const float epsilon = 1e-8f;

    //---------------------------------------------------------
    // Find Polygon World Vertices
    //---------------------------------------------------------
    std::vector<Vec2> polygonWorldVertices;
    polygonWorldVertices.reserve(localVertices.size());

    for (const Vec2 &vertex : localVertices)
        polygonWorldVertices.push_back(vertex.Rotate(polygonRotation) + polygonPosition);

    //---------------------------------------------------------
    // Find Capsule Center Line
    //---------------------------------------------------------
    Vec2 capsuleUpDirection = Vec2(0.0f, 1.0f).Rotate(capsuleRotation);

    Vec2 capsuleStart = capsulePosition - capsuleUpDirection * (capsuleShape->height * 0.5f);
    Vec2 capsuleEnd = capsulePosition + capsuleUpDirection * (capsuleShape->height * 0.5f);

    Vec2 capsuleDirection = capsuleEnd - capsuleStart;

    float capsuleLengthSquared = capsuleDirection.MagnitudeSquared();

    //---------------------------------------------------------
    // Find Closest Point on Capsule Center Line
    //---------------------------------------------------------
    auto FindClosestPointOnCapsule = [&](const Vec2 &point) -> Vec2
    {
        if (capsuleLengthSquared <= epsilon)
            return capsuleStart;

        float parameter = (point - capsuleStart).Dot(capsuleDirection) / capsuleLengthSquared;
        parameter = std::clamp(parameter, 0.0f, 1.0f);

        return capsuleStart + capsuleDirection * parameter;
    };

    //---------------------------------------------------------
    // Find Candidate Axes
    //---------------------------------------------------------
    std::vector<Vec2> polygonNormals;
    polygonNormals.reserve(polygonWorldVertices.size());

    std::vector<Vec2> capsuleNormals;
    capsuleNormals.reserve(polygonWorldVertices.size());

    for (uint32_t i = 0; i < polygonWorldVertices.size(); i++)
    {
        Vec2 edge = polygonWorldVertices[(i + 1) % polygonWorldVertices.size()] - polygonWorldVertices[i];

        if (edge.MagnitudeSquared() <= epsilon)
            continue;

        polygonNormals.push_back(edge.Perpendicular());
    }

    //---------------------------------------------------------
    // Find Vertex-to-Capsule Axes
    //---------------------------------------------------------
    for (const Vec2 &vertex : polygonWorldVertices)
    {
        Vec2 closestPoint = FindClosestPointOnCapsule(vertex);
        Vec2 axis = closestPoint - vertex;

        if (axis.MagnitudeSquared() <= epsilon)
            continue;

        capsuleNormals.push_back(axis.Normalized());
    }

    if (polygonNormals.empty())
        return false;

    //---------------------------------------------------------
    // Separating Axis Theorem
    //---------------------------------------------------------
    float minimumPenetration = std::numeric_limits<float>::max();
    Vec2 collisionNormal(0.0f, 0.0f);

    auto TestAxes = [&](const std::vector<Vec2> &normals) -> bool
    {
        for (const Vec2 &axis : normals)
        {
            float polygonMin = std::numeric_limits<float>::max();
            float polygonMax = std::numeric_limits<float>::lowest();

            float capsuleMin = std::numeric_limits<float>::max();
            float capsuleMax = std::numeric_limits<float>::lowest();

            //---------------------------------------------
            // Project Polygon
            //---------------------------------------------
            for (const Vec2 &vertex : polygonWorldVertices)
            {
                float projection = vertex.Dot(axis);

                polygonMin = std::min(polygonMin, projection);
                polygonMax = std::max(polygonMax, projection);
            }

            //---------------------------------------------
            // Project Capsule Center Line
            //---------------------------------------------
            float startProjection = capsuleStart.Dot(axis);
            float endProjection = capsuleEnd.Dot(axis);

            capsuleMin = std::min(startProjection, endProjection) - capsuleShape->radius;
            capsuleMax = std::max(startProjection, endProjection) + capsuleShape->radius;

            //---------------------------------------------
            // Check Separation
            //---------------------------------------------
            if (polygonMax < capsuleMin || capsuleMax < polygonMin)
                return false;

            //---------------------------------------------
            // Find Minimum Translation Distance
            //---------------------------------------------
            float positiveOverlap = polygonMax - capsuleMin;
            float negativeOverlap = capsuleMax - polygonMin;

            float penetration = std::min(positiveOverlap, negativeOverlap);

            if (penetration < minimumPenetration)
            {
                minimumPenetration = penetration;

                if (positiveOverlap < negativeOverlap)
                    collisionNormal = axis;
                else
                    collisionNormal = -axis;
            }
        }

        return true;
    };

    if (!TestAxes(polygonNormals))
        return false;

    if (!TestAxes(capsuleNormals))
        return false;

    //---------------------------------------------------------
    // Find Polygon Support Point
    //---------------------------------------------------------
    Vec2 polygonSupportPoint(0.0f, 0.0f);

    float maximumProjection = std::numeric_limits<float>::lowest();

    for (const Vec2 &vertex : polygonWorldVertices)
    {
        float projection = vertex.Dot(collisionNormal);

        if (projection > maximumProjection)
        {
            maximumProjection = projection;
            polygonSupportPoint = vertex;
        }
    }

    //---------------------------------------------------------
    // Find Capsule Support Point
    //---------------------------------------------------------
    Vec2 capsuleSupportPoint =
        capsuleStart.Dot(collisionNormal) < capsuleEnd.Dot(collisionNormal)
            ? capsuleStart
            : capsuleEnd;

    capsuleSupportPoint -= collisionNormal * capsuleShape->radius;

    //---------------------------------------------------------
    // Create Contact Manifold
    //---------------------------------------------------------
    ContactManifold contactManifold;

    contactManifold.a = polygon;
    contactManifold.b = capsule;
    contactManifold.collisionNormal = collisionNormal;
    contactManifold.contactCount = 1;

    contactManifold.contactPoints[0].position =
        (polygonSupportPoint + capsuleSupportPoint) * 0.5f;

    contactManifold.contactPoints[0].penetrationDepth = minimumPenetration;

    contacts.push_back(contactManifold);

    return true;
}

//===================================================================
// Contact Generation
//===================================================================
void CollisionDetection::GeneratePolygonContacts(
    const std::vector<Vec2> &aWorldVertices,
    const std::vector<Vec2> &bWorldVertices,
    const Vec2 &collisionNormal,
    bool referenceIsA,
    ContactManifold &contactManifold)
{
    const float epsilon = 1e-8f;

    contactManifold.contactCount = 0;

    //---------------------------------------------------------
    // Select Reference and Incident Polygons
    //---------------------------------------------------------
    const std::vector<Vec2> &referenceVertices = referenceIsA ? aWorldVertices : bWorldVertices;
    const std::vector<Vec2> &incidentVertices = referenceIsA ? bWorldVertices : aWorldVertices;

    // Direction pointing from the reference polygon toward the incident polygon
    const Vec2 referenceDirection = referenceIsA ? collisionNormal : -collisionNormal;

    //---------------------------------------------------------
    // Find Face With Outward Normal Closest to a Direction
    //---------------------------------------------------------
    auto FindFace = [&](
                        const std::vector<Vec2> &vertices,
                        const Vec2 &direction,
                        uint32_t &faceIndex,
                        Vec2 &faceNormal)
    {
        const uint32_t vertexCount = static_cast<uint32_t>(vertices.size());

        Vec2 center(0.0f, 0.0f);

        for (const Vec2 &vertex : vertices)
            center = center + vertex;

        center = center * (1.0f / static_cast<float>(vertexCount));

        float maximumAlignment = std::numeric_limits<float>::lowest();

        faceIndex = 0;
        faceNormal = Vec2(0.0f, 0.0f);

        for (uint32_t i = 0; i < vertexCount; i++)
        {
            Vec2 faceStart = vertices[i];
            Vec2 faceEnd = vertices[(i + 1) % vertexCount];
            Vec2 edge = faceEnd - faceStart;

            if (edge.MagnitudeSquared() <= epsilon)
                continue;

            Vec2 normal = Vec2(edge.y, -edge.x).Normalized();

            // Make sure the normal points away from the polygon (any winding order)
            if (normal.Dot((faceStart + faceEnd) * 0.5f - center) < 0.0f)
                normal = -normal;

            float alignment = normal.Dot(direction);

            if (alignment > maximumAlignment)
            {
                maximumAlignment = alignment;
                faceIndex = i;
                faceNormal = normal;
            }
        }
    };

    //---------------------------------------------------------
    // Clip Segment Against Plane (keeps dot(point, normal) <= offset)
    //---------------------------------------------------------
    auto ClipSegment = [&](
                           const Vec2 &segmentStart,
                           const Vec2 &segmentEnd,
                           const Vec2 &planeNormal,
                           float planeOffset,
                           std::array<Vec2, 2> &clippedPoints) -> uint32_t
    {
        uint32_t clippedCount = 0;

        float startDistance = planeNormal.Dot(segmentStart) - planeOffset;
        float endDistance = planeNormal.Dot(segmentEnd) - planeOffset;

        if (startDistance <= 0.0f)
            clippedPoints[clippedCount++] = segmentStart;

        if (endDistance <= 0.0f)
            clippedPoints[clippedCount++] = segmentEnd;

        // Segment crosses the plane, add the intersection point
        if ((startDistance < 0.0f && endDistance > 0.0f) ||
            (startDistance > 0.0f && endDistance < 0.0f))
        {
            float t = startDistance / (startDistance - endDistance);

            clippedPoints[clippedCount++] = segmentStart + (segmentEnd - segmentStart) * t;
        }

        return clippedCount;
    };

    //---------------------------------------------------------
    // Find Reference Face
    //---------------------------------------------------------
    uint32_t referenceFaceIndex = 0;
    Vec2 referenceNormal(0.0f, 0.0f);

    FindFace(referenceVertices, referenceDirection, referenceFaceIndex, referenceNormal);

    Vec2 referenceStart = referenceVertices[referenceFaceIndex];
    Vec2 referenceEnd = referenceVertices[(referenceFaceIndex + 1) % referenceVertices.size()];

    //---------------------------------------------------------
    // Find Incident Face (the face most facing the reference face)
    //---------------------------------------------------------
    uint32_t incidentFaceIndex = 0;
    Vec2 incidentNormal(0.0f, 0.0f);

    FindFace(incidentVertices, -referenceNormal, incidentFaceIndex, incidentNormal);

    Vec2 incidentStart = incidentVertices[incidentFaceIndex];
    Vec2 incidentEnd = incidentVertices[(incidentFaceIndex + 1) % incidentVertices.size()];

    //---------------------------------------------------------
    // Clip Incident Face to the Sides of the Reference Face
    //---------------------------------------------------------
    Vec2 referenceTangent = (referenceEnd - referenceStart).Normalized();

    std::array<Vec2, 2> firstClip;
    std::array<Vec2, 2> secondClip;

    uint32_t clippedCount = ClipSegment(
        incidentStart,
        incidentEnd,
        -referenceTangent,
        -referenceTangent.Dot(referenceStart),
        firstClip);

    if (clippedCount == 2)
    {
        clippedCount = ClipSegment(
            firstClip[0],
            firstClip[1],
            referenceTangent,
            referenceTangent.Dot(referenceEnd),
            secondClip);
    }
    else
    {
        clippedCount = 0;
    }

    //---------------------------------------------------------
    // Keep Points Below the Reference Face
    //---------------------------------------------------------
    for (uint32_t i = 0; i < clippedCount; i++)
    {
        Vec2 incidentPoint = secondClip[i];

        // Positive when the point is behind (inside) the reference face
        float depth = referenceNormal.Dot(referenceStart - incidentPoint);

        if (depth < 0.0f)
            continue;

        ContactPoint &contactPoint = contactManifold.contactPoints[contactManifold.contactCount];

        // Halfway between the incident point and the reference face
        contactPoint.position = incidentPoint + referenceNormal * (depth * 0.5f);
        contactPoint.penetrationDepth = depth;

        contactManifold.contactCount++;
    }

    //---------------------------------------------------------
    // Fallback: Deepest Incident Vertex (corner contacts)
    //---------------------------------------------------------
    if (contactManifold.contactCount == 0)
    {
        Vec2 deepestVertex = incidentVertices[0];
        float minimumProjection = std::numeric_limits<float>::max();

        for (const Vec2 &vertex : incidentVertices)
        {
            float projection = vertex.Dot(referenceNormal);

            if (projection < minimumProjection)
            {
                minimumProjection = projection;
                deepestVertex = vertex;
            }
        }

        float depth = std::max(0.0f, referenceNormal.Dot(referenceStart - deepestVertex));

        contactManifold.contactPoints[0].position = deepestVertex + referenceNormal * (depth * 0.5f);
        contactManifold.contactPoints[0].penetrationDepth = depth;
        contactManifold.contactCount = 1;
    }
}
