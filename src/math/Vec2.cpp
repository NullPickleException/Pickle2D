//***************************************************************************************
// Vec2.cpp
//***************************************************************************************

#include "Vec2.h"

#include <cmath>

//===============================================================
// Constructors
//===============================================================
Vec2::Vec2() : x(0.0f), y(0.0f)
{
}

Vec2::Vec2(float x, float y) : x(x), y(y)
{
}

//===============================================================
// Mutating Operations
//===============================================================
void Vec2::Add(const Vec2 &v)
{
    x += v.x;
    y += v.y;
}

void Vec2::Sub(const Vec2 &v)
{
    x -= v.x;
    y -= v.y;
}

void Vec2::Scale(const float n)
{
    x *= n;
    y *= n;
}

Vec2 Vec2::Rotate(const float angle) const
{
    const float cosA = std::cos(angle);
    const float sinA = std::sin(angle);

    return Vec2(x * cosA - y * sinA, x * sinA + y * cosA);
}

//===============================================================
// Magnitude Operations
//===============================================================
float Vec2::Magnitude() const
{
    return std::sqrt(x * x + y * y);
}

float Vec2::MagnitudeSquared() const
{
    return x * x + y * y;
}

//===============================================================
// Normalization
//===============================================================
Vec2 &Vec2::Normalize()
{
    const float length = Magnitude();

    if (length != 0.0f)
    {
        x /= length;
        y /= length;
    }

    return *this;
}

Vec2 Vec2::Normalized() const
{
    const float length = Magnitude();

    if (length != 0.0f)
    {
        return Vec2(x / length, y / length);
    }

    return Vec2();
}

Vec2 Vec2::Perpendicular() const
{
    const float len = Magnitude();
    if (len == 0.0f)
        return Vec2(); // (0,0) has no perpendicular
    return Vec2(y / len, -x / len);
}
//===============================================================
// Vector Products
//===============================================================
float Vec2::Dot(const Vec2 &v) const
{
    return x * v.x + y * v.y;
}

float Vec2::Cross(const Vec2 &v) const
{
    return x * v.y - y * v.x;
}

Vec2 Vec2::TripleProduct(const Vec2 &a, const Vec2 &b, const Vec2 &c)
{
    // (A x B) x C = B * (A . C) - A * (B . C)
    return b * a.Dot(c) - a * b.Dot(c);
}

//===============================================================
// Assignment and Comparison Operators
//===============================================================
Vec2 &Vec2::operator=(const Vec2 &v)
{
    x = v.x;
    y = v.y;

    return *this;
}

bool Vec2::operator==(const Vec2 &v) const
{
    return x == v.x && y == v.y;
}

bool Vec2::operator!=(const Vec2 &v) const
{
    return !(*this == v);
}

//===============================================================
// Arithmetic Operators
//===============================================================
Vec2 Vec2::operator+(const Vec2 &v) const
{
    return Vec2(x + v.x, y + v.y);
}

Vec2 Vec2::operator-(const Vec2 &v) const
{
    return Vec2(x - v.x, y - v.y);
}

Vec2 Vec2::operator*(const float n) const
{
    return Vec2(x * n, y * n);
}

Vec2 Vec2::operator/(const float n) const
{
    return Vec2(x / n, y / n);
}

Vec2 Vec2::operator-() const
{
    return Vec2(-x, -y);
}

//===============================================================
// Compound Assignment Operators
//===============================================================
Vec2 &Vec2::operator+=(const Vec2 &v)
{
    x += v.x;
    y += v.y;

    return *this;
}

Vec2 &Vec2::operator-=(const Vec2 &v)
{
    x -= v.x;
    y -= v.y;

    return *this;
}

Vec2 &Vec2::operator*=(const float n)
{
    x *= n;
    y *= n;

    return *this;
}

Vec2 &Vec2::operator/=(const float n)
{
    x /= n;
    y /= n;

    return *this;
}

//===============================================================
// Non-Member Operators
//===============================================================
Vec2 operator*(const float n, const Vec2 &v)
{
    return Vec2(v.x * n, v.y * n);
}