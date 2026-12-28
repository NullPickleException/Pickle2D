//***************************************************************************************
// Vec3.cpp
//***************************************************************************************
#include "Vec3.h"

#include <cmath>

//===============================================================
// Constructors
//===============================================================
Vec3::Vec3() : x(0.0f), y(0.0f), z(0.0f)
{
}

Vec3::Vec3(float x, float y, float z) : x(x), y(y), z(z)
{
}

//===============================================================
// Mutating Operations
//===============================================================
void Vec3::Add(const Vec3 &v)
{
    x += v.x;
    y += v.y;
    z += v.z;
}

void Vec3::Sub(const Vec3 &v)
{
    x -= v.x;
    y -= v.y;
    z -= v.z;
}

void Vec3::Scale(float n)
{
    x *= n;
    y *= n;
    z *= n;
}

//===============================================================
// Magnitude Operations
//===============================================================
float Vec3::Magnitude() const
{
    return sqrtf(x * x + y * y + z * z);
}

float Vec3::MagnitudeSquared() const
{
    return (x * x + y * y + z * z);
}

//===============================================================
// Normalization
//===============================================================
Vec3 &Vec3::Normalize()
{
    float length = Magnitude();

    if (length != 0)
    {
        x /= length;
        y /= length;
        z /= length;
    }

    return *this;
}

Vec3 Vec3::Normalized() const
{
    float length = Magnitude();
    Vec3 result;

    if (length != 0)
    {
        result.x = x / length;
        result.y = y / length;
        result.z = z / length;
    }

    return result;
}

//===============================================================
// Vector Products
//===============================================================
float Vec3::Dot(const Vec3 &v) const
{
    return (x * v.x + y * v.y + z * v.z);
}

Vec3 Vec3::Cross(const Vec3 &v) const
{
    return Vec3(y * v.z - z * v.y,
                z * v.x - x * v.z,
                x * v.y - y * v.x);
}

//===============================================================
// Assignment and Comparison Operators
//===============================================================
Vec3 &Vec3::operator=(const Vec3 &v)
{
    x = v.x;
    y = v.y;
    z = v.z;

    return *this;
}

bool Vec3::operator==(const Vec3 &v) const
{
    return (x == v.x && y == v.y && z == v.z);
}

bool Vec3::operator!=(const Vec3 &v) const
{
    return !(*this == v);
}

//===============================================================
// Arithmetic Operators
//===============================================================
Vec3 Vec3::operator+(const Vec3 &v) const
{
    Vec3 result;
    result.x = x + v.x;
    result.y = y + v.y;
    result.z = z + v.z;

    return result;
}

Vec3 Vec3::operator-(const Vec3 &v) const
{
    Vec3 result;
    result.x = x - v.x;
    result.y = y - v.y;
    result.z = z - v.z;

    return result;
}

Vec3 Vec3::operator*(float n) const
{
    Vec3 result;
    result.x = x * n;
    result.y = y * n;
    result.z = z * n;

    return result;
}

Vec3 Vec3::operator/(float n) const
{
    Vec3 result;
    result.x = x / n;
    result.y = y / n;
    result.z = z / n;

    return result;
}

Vec3 Vec3::operator-() const
{
    Vec3 result;
    result.x = -x;
    result.y = -y;
    result.z = -z;

    return result;
}

//===============================================================
// Compound Assignment Operators
//===============================================================
Vec3 &Vec3::operator+=(const Vec3 &v)
{
    x += v.x;
    y += v.y;
    z += v.z;

    return *this;
}

Vec3 &Vec3::operator-=(const Vec3 &v)
{
    x -= v.x;
    y -= v.y;
    z -= v.z;

    return *this;
}

Vec3 &Vec3::operator*=(float n)
{
    x *= n;
    y *= n;
    z *= n;

    return *this;
}

Vec3 &Vec3::operator/=(float n)
{
    x /= n;
    y /= n;
    z /= n;

    return *this;
}

//===============================================================
// Non-Member Operators
//===============================================================
Vec3 operator*(float n, const Vec3 &v)
{
    return Vec3(v.x * n, v.y * n, v.z * n);
}