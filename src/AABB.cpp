
//*****************************************************************************
// AABB.cpp
//*****************************************************************************

#include "AABB.h"

#include <algorithm>

//---------------------------------------------------------
// Constructors
//---------------------------------------------------------

AABB::AABB()
    : lowerBound(), upperBound()
{
}

AABB::AABB(const Vec2 &lowerBound, const Vec2 &upperBound)
    : lowerBound(lowerBound), upperBound(upperBound)
{
}

//---------------------------------------------------------
// Overlap
//---------------------------------------------------------

bool AABB::Overlaps(const AABB &other) const
{
    return !(lowerBound.y > other.upperBound.y ||
             lowerBound.x > other.upperBound.x ||
             upperBound.y < other.lowerBound.y ||
             upperBound.x < other.lowerBound.x);
}

//---------------------------------------------------------
// Contains
//---------------------------------------------------------

bool AABB::Contains(const AABB &other) const
{
    return lowerBound.x <= other.lowerBound.x &&
           lowerBound.y <= other.lowerBound.y &&
           upperBound.x >= other.upperBound.x &&
           upperBound.y >= other.upperBound.y;
}

//---------------------------------------------------------
// Perimeter
//---------------------------------------------------------

float AABB::GetPerimeter() const
{
    const float width = upperBound.x - lowerBound.x;
    const float height = upperBound.y - lowerBound.y;

    return 2.0f * (width + height);
}

//---------------------------------------------------------
// Combine
//---------------------------------------------------------

AABB AABB::Combine(const AABB &a, const AABB &b)
{
    return AABB(
        Vec2(
            std::min(a.lowerBound.x, b.lowerBound.x),
            std::min(a.lowerBound.y, b.lowerBound.y)),
        Vec2(
            std::max(a.upperBound.x, b.upperBound.x),
            std::max(a.upperBound.y, b.upperBound.y)));
}

//---------------------------------------------------------
// Resize
//---------------------------------------------------------

void AABB::Resize(
    const Vec2 &newLowerBound,
    const Vec2 &newUpperBound)
{
    lowerBound = newLowerBound;
    upperBound = newUpperBound;
}

//---------------------------------------------------------
// Expand
//---------------------------------------------------------

void AABB::Expand(float horizontalMargin, float verticalMargin)
{
    lowerBound.x -= horizontalMargin;
    lowerBound.y -= verticalMargin;

    upperBound.x += horizontalMargin;
    upperBound.y += verticalMargin;
}
