
//*****************************************************************************
// Shape.cpp
//*****************************************************************************
#include "Shape.h"

//===================================================================
// Circle Shape
//===================================================================
CircleShape::CircleShape(float radius)
    : radius(radius)
{
}

ShapeType CircleShape::GetType() const
{
    return ShapeType::CIRCLE;
}

float CircleShape::GetMomentOfInertiaPerMass() const
{
    //---------------------------------------------------------
    // Moment of Inertia (Solid Disk)
    //
    // I = (1/2) * m * r^2
    // I/m = (1/2) * r^2
    //---------------------------------------------------------

    return (radius * radius) * 0.5f;
}

Vec2 CircleShape::GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const
{
    //---------------------------------------------------------
    // Support Point
    //
    // S(d) = C + r * normalize(d)
    //
    // C = body position + rotated local offset
    //---------------------------------------------------------

    const Vec2 center = position + localOffset.Rotate(angle);

    if (direction.MagnitudeSquared() == 0.0f)
        return center;

    return center + radius * direction.Normalized();
}

AABB CircleShape::ComputeAABB(const Vec2 &position, float angle) const
{
    const Vec2 center = position + localOffset.Rotate(angle);
    const Vec2 extent(radius, radius);

    return AABB(center - extent, center + extent);
}

//===================================================================
// Polygon Shape
//===================================================================
PolygonShape::PolygonShape(const std::vector<Vec2> &vertices)
{
    localVertices = vertices;
}

ShapeType PolygonShape::GetType() const
{
    return ShapeType::POLYGON;
}

float PolygonShape::GetMomentOfInertiaPerMass() const
{
    //---------------------------------------------------------
    // Moment of Inertia (Uniform Polygon)
    //
    // I/m = [sum(cross * (v1.v1 + v1.v2 + v2.v2))]
    //       / [6 * sum(cross)]
    //
    // cross = v1.x * v2.y - v2.x * v1.y
    //
    // Assumes:
    // - Uniform mass distribution throughout the polygon.
    // - The local origin is at the polygon's center of mass.
    //---------------------------------------------------------

    if (localVertices.size() < 3)
        return 0.0f;

    float numerator = 0.0f;
    float denominator = 0.0f;

    const int n = static_cast<int>(localVertices.size());

    for (int i = 0; i < n; i++)
    {
        const Vec2 &current = localVertices[i];
        const Vec2 &next = localVertices[(i + 1) % n];

        const float cross = current.Cross(next);

        numerator += cross * (current.Dot(current) + current.Dot(next) + next.Dot(next));
        denominator += cross;
    }

    if (denominator == 0.0f)
        return 0.0f;

    return numerator / (6.0f * denominator);
}

Vec2 PolygonShape::GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const
{
    //---------------------------------------------------------
    // Support Point
    //
    // S(d) = argmax(v . d)
    //
    // Returns the world-space vertex furthest along `direction`.
    // `direction` is in world space, so it is rotated into the
    // polygon's local frame, the maximum is found in local space,
    // and the result is transformed back into world space.
    //
    // position : body origin in world space
    // angle    : body rotation
    //---------------------------------------------------------

    const Vec2 center = position + localOffset.Rotate(angle);

    if (localVertices.empty())
        return center;

    const Vec2 localDir = direction.Rotate(-angle);

    float max = -INFINITY;
    Vec2 best = localVertices[0];

    for (const auto &v : localVertices)
    {
        const float proj = v.Dot(localDir);

        if (proj > max)
        {
            max = proj;
            best = v;
        }
    }

    return center + best.Rotate(angle);
}

AABB PolygonShape::ComputeAABB(const Vec2 &position, float angle) const
{
    const Vec2 center = position + localOffset.Rotate(angle);

    if (localVertices.empty())
        return AABB(center, center);

    const Vec2 first = center + localVertices[0].Rotate(angle);

    Vec2 lowerBound = first;
    Vec2 upperBound = first;

    for (uint32_t i = 1; i < localVertices.size(); ++i)
    {
        const Vec2 worldVertex = center + localVertices[i].Rotate(angle);

        if (worldVertex.x < lowerBound.x)
            lowerBound.x = worldVertex.x;

        if (worldVertex.y < lowerBound.y)
            lowerBound.y = worldVertex.y;

        if (worldVertex.x > upperBound.x)
            upperBound.x = worldVertex.x;

        if (worldVertex.y > upperBound.y)
            upperBound.y = worldVertex.y;
    }

    return AABB(lowerBound, upperBound);
}

const std::vector<Vec2> &PolygonShape::GetLocalVertices() const
{
    return localVertices;
}

void PolygonShape::SetLocalVertices(const std::vector<Vec2> &vertices)
{
    localVertices = vertices;
}

Vec2 PolygonShape::EdgeAt(int index) const
{
    //---------------------------------------------------------
    // Get Polygon Edge
    //
    // Returns the local-space edge vector from vertex[index] to
    // vertex[index + 1], wrapping around so the last vertex
    // connects back to the first.
    //---------------------------------------------------------

    const int n = static_cast<int>(localVertices.size());

    if (n == 0)
        return Vec2();

    int current = index % n;

    if (current < 0)
        current += n;

    const int next = (current + 1) % n;

    return localVertices[next] - localVertices[current];
}

//===================================================================
// Box Shape
//===================================================================
BoxShape::BoxShape(float width, float height)
    : width(width), height(height)
{
    localVertices.push_back(Vec2(-width * 0.5f, -height * 0.5f));
    localVertices.push_back(Vec2(+width * 0.5f, -height * 0.5f));
    localVertices.push_back(Vec2(+width * 0.5f, +height * 0.5f));
    localVertices.push_back(Vec2(-width * 0.5f, +height * 0.5f));
}

ShapeType BoxShape::GetType() const
{
    return ShapeType::BOX;
}

float BoxShape::GetMomentOfInertiaPerMass() const
{
    //---------------------------------------------------------
    // Moment of Inertia (Rectangle)
    //
    // I = (1/12) * m * (w^2 + h^2)
    // I/m = (w^2 + h^2) / 12
    //---------------------------------------------------------

    return (width * width + height * height) / 12.0f;
}

Vec2 BoxShape::GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const
{
    //---------------------------------------------------------
    // Support Point
    //
    // A box's support point is a corner selected by the signs
    // of the local direction.
    //
    // Rotating the direction into local space allows the
    // support corner to be found without searching vertices.
    //---------------------------------------------------------

    const Vec2 center = position + localOffset.Rotate(angle);

    if (direction.MagnitudeSquared() == 0.0f)
        return center;

    const Vec2 localDir = direction.Rotate(-angle);

    const Vec2 corner(
        (localDir.x >= 0.0f) ? width * 0.5f : -width * 0.5f,
        (localDir.y >= 0.0f) ? height * 0.5f : -height * 0.5f);

    return center + corner.Rotate(angle);
}

//===================================================================
// Capsule Shape
//===================================================================
CapsuleShape::CapsuleShape(float radius, float height)
    : radius(radius), height(height)
{
}

ShapeType CapsuleShape::GetType() const
{
    return ShapeType::CAPSULE;
}

float CapsuleShape::GetMomentOfInertiaPerMass() const
{
    //---------------------------------------------------------
    // Moment of Inertia (Capsule)
    //
    // I/m = (h^2 + 4rh + 4r^2) / 12
    //
    // h is the height of the cylindrical section only.
    //---------------------------------------------------------

    return (height * height +
            4.0f * radius * height +
            4.0f * radius * radius) /
           12.0f;
}

Vec2 CapsuleShape::GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const
{
    //---------------------------------------------------------
    // Support Point (Capsule = Segment + Radius)
    //
    // The capsule axis is local +Y rotated by `angle`.
    // Select whichever segment endpoint is furthest along
    // `direction`, then offset by the radius along that direction.
    //---------------------------------------------------------

    const Vec2 center = position + localOffset.Rotate(angle);

    if (direction.MagnitudeSquared() == 0.0f)
        return center;

    const Vec2 axis = Vec2(0.0f, 1.0f).Rotate(angle);
    const Vec2 half = axis * (height * 0.5f);

    const Vec2 a = center - half;
    const Vec2 b = center + half;

    const Vec2 endpoint = ((b - a).Dot(direction) > 0.0f) ? b : a;

    return endpoint + direction.Normalized() * radius;
}

AABB CapsuleShape::ComputeAABB(const Vec2 &position, float angle) const
{
    const Vec2 center = position + localOffset.Rotate(angle);

    const Vec2 axis = Vec2(0.0f, 1.0f).Rotate(angle);
    const Vec2 half = axis * (height * 0.5f);

    const Vec2 a = center - half;
    const Vec2 b = center + half;

    const Vec2 extent(radius, radius);

    const Vec2 lowerBound(
        (a.x < b.x ? a.x : b.x) - radius,
        (a.y < b.y ? a.y : b.y) - radius);

    const Vec2 upperBound(
        (a.x > b.x ? a.x : b.x) + radius,
        (a.y > b.y ? a.y : b.y) + radius);

    return AABB(lowerBound, upperBound);
}
