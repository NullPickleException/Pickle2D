
//*****************************************************************************
// AABB.h
//*****************************************************************************

#pragma once

#include "math/Vec2.h"

struct AABB
{
    AABB();
    AABB(const Vec2 &lowerBound, const Vec2 &upperBound);

    bool Overlaps(const AABB &other) const;
    bool Contains(const AABB &other) const;

    float GetPerimeter() const;

    static AABB Combine(const AABB &a, const AABB &b);

    void Resize(const Vec2 &newLowerBound, const Vec2 &newUpperBound);
    void Expand(float horizontalMargin, float verticalMargin);

    Vec2 lowerBound;
    Vec2 upperBound;
};
