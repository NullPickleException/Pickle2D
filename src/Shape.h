
//*****************************************************************************
// Shape.h
//*****************************************************************************
#pragma once

#include "AABB.h"
#include "math/Vec2.h"

#include <vector>
#include <cstdint>

//===================================================================
// Shape Type
//===================================================================
enum class ShapeType : uint8_t
{
    CIRCLE,
    POLYGON,
    BOX,
    CAPSULE
};

//===================================================================
// Shape
//===================================================================
struct Shape
{
    //---------------------------------------------------------
    // Destructor
    //---------------------------------------------------------
    virtual ~Shape() = default;

    //---------------------------------------------------------
    // Shape Interface
    //---------------------------------------------------------
    virtual ShapeType GetType() const = 0;
    virtual float GetMomentOfInertiaPerMass() const = 0;
    virtual Vec2 GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const = 0;
    virtual AABB ComputeAABB(const Vec2 &position, float angle) const = 0;

    Vec2 localOffset = Vec2(0.0f, 0.0f);
};

//===================================================================
// Circle Shape
//===================================================================
struct CircleShape : public Shape
{
    //---------------------------------------------------------
    // Constructor
    //---------------------------------------------------------
    CircleShape(float radius);

    //---------------------------------------------------------
    // Shape Interface
    //---------------------------------------------------------
    ShapeType GetType() const override;
    float GetMomentOfInertiaPerMass() const override;
    Vec2 GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const override;
    AABB ComputeAABB(const Vec2 &position, float angle) const override;

    //---------------------------------------------------------
    // Properties
    //---------------------------------------------------------
    float radius = 0.5f;
};

//===================================================================
// Polygon Shape
//===================================================================
struct PolygonShape : public Shape
{
    //---------------------------------------------------------
    // Constructor
    //---------------------------------------------------------
    PolygonShape() = default;
    PolygonShape(const std::vector<Vec2> &vertices);

    //---------------------------------------------------------
    // Shape Interface
    //---------------------------------------------------------
    ShapeType GetType() const override;
    float GetMomentOfInertiaPerMass() const override;
    Vec2 GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const override;
    AABB ComputeAABB(const Vec2 &position, float angle) const override;

    const std::vector<Vec2> &GetLocalVertices() const;
    void SetLocalVertices(const std::vector<Vec2> &vertices);

    Vec2 EdgeAt(int index) const;

protected:
    std::vector<Vec2> localVertices{};
};

//===================================================================
// Box Shape
//===================================================================
struct BoxShape : public PolygonShape
{
    //---------------------------------------------------------
    // Constructor
    //---------------------------------------------------------
    BoxShape(float width, float height);

    //---------------------------------------------------------
    // Shape Interface
    //---------------------------------------------------------
    ShapeType GetType() const override;
    float GetMomentOfInertiaPerMass() const override;
    Vec2 GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const override;

    //---------------------------------------------------------
    // Properties
    //---------------------------------------------------------
    float width = 0.0f;
    float height = 0.0f;
};

//===================================================================
// Capsule Shape
//===================================================================
struct CapsuleShape : public Shape
{
    //---------------------------------------------------------
    // Constructor
    //---------------------------------------------------------
    CapsuleShape(float radius, float height);

    //---------------------------------------------------------
    // Shape Interface
    //---------------------------------------------------------
    ShapeType GetType() const override;
    float GetMomentOfInertiaPerMass() const override;
    Vec2 GetSupportPoint(const Vec2 &position, float angle, const Vec2 &direction) const override;
    AABB ComputeAABB(const Vec2 &position, float angle) const override;

    //---------------------------------------------------------
    // Properties
    //---------------------------------------------------------
    float radius = 0.5f;
    float height = 1.0f;
};
