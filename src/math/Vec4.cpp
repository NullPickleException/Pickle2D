//***************************************************************************************
// Vec4.cpp
//***************************************************************************************

#include "Vec4.h"
#include "Vec3.h"

#include <cmath>
#include <immintrin.h>

//=======================================================================================
// Layout Verification
//=======================================================================================
static_assert(sizeof(Vec4) == 16,
              "Vec4 must occupy 16 bytes");

static_assert(alignof(Vec4) == 16,
              "Vec4 must be 16-byte aligned");

static_assert(offsetof(Vec4, x) == 0);
static_assert(offsetof(Vec4, y) == 4);
static_assert(offsetof(Vec4, z) == 8);
static_assert(offsetof(Vec4, w) == 12);

//===============================================================
// Constructors
//===============================================================
Vec4::Vec4() : x(0.0f), y(0.0f), z(0.0f), w(0.0f)
{
}

Vec4::Vec4(float x, float y, float z, float w) : x(x), y(y), z(z), w(w)
{
}

Vec4::Vec4(const Vec3 &v, float w) : x(v.x), y(v.y), z(v.z), w(w)
{
}

//===============================================================
// Mutating Operations
//===============================================================
void Vec4::Add(const Vec4 &v)
{
    __m128 a = _mm_load_ps(&x);
    __m128 b = _mm_load_ps(&v.x);

    _mm_store_ps(&x, _mm_add_ps(a, b));
}

void Vec4::Sub(const Vec4 &v)
{
    __m128 a = _mm_load_ps(&x);
    __m128 b = _mm_load_ps(&v.x);

    _mm_store_ps(&x, _mm_sub_ps(a, b));
}

void Vec4::Scale(float n)
{
    __m128 a = _mm_load_ps(&x);
    __m128 b = _mm_set1_ps(n);

    _mm_store_ps(&x, _mm_mul_ps(a, b));
}

//===============================================================
// Magnitude Operations
//===============================================================
float Vec4::Magnitude() const
{
    return sqrtf(x * x + y * y + z * z + w * w);
}

float Vec4::MagnitudeSquared() const
{
    return (x * x + y * y + z * z + w * w);
}

//===============================================================
// Normalization
//===============================================================
Vec4 &Vec4::Normalize()
{
    float length = Magnitude();

    if (length != 0.0f)
    {
        Scale(1.0f / length);
    }

    return *this;
}

Vec4 Vec4::Normalized() const
{
    float length = Magnitude();
    Vec4 result = *this;

    if (length != 0.0f)
    {
        result.Scale(1.0f / length);
    }

    return result;
}

//===============================================================
// Vector Products
//===============================================================
float Vec4::Dot(const Vec4 &v) const
{
    return (x * v.x + y * v.y + z * v.z + w * v.w);
}

//===============================================================
// Conversion
//===============================================================
Vec3 Vec4::ToVec3() const
{
    return Vec3(x, y, z);
}

//===============================================================
// Assignment and Comparison Operators
//===============================================================
Vec4 &Vec4::operator=(const Vec4 &v)
{
    x = v.x;
    y = v.y;
    z = v.z;
    w = v.w;

    return *this;
}

bool Vec4::operator==(const Vec4 &v) const
{
    return (x == v.x && y == v.y && z == v.z && w == v.w);
}

bool Vec4::operator!=(const Vec4 &v) const
{
    return !(*this == v);
}

//===============================================================
// Arithmetic Operators
//===============================================================
Vec4 Vec4::operator+(const Vec4 &v) const
{
    Vec4 result = *this;
    result.Add(v);

    return result;
}

Vec4 Vec4::operator-(const Vec4 &v) const
{
    Vec4 result = *this;
    result.Sub(v);

    return result;
}

Vec4 Vec4::operator*(float n) const
{
    Vec4 result = *this;
    result.Scale(n);

    return result;
}

Vec4 Vec4::operator/(float n) const
{
    Vec4 result = *this;
    result.Scale(1.0f / n);

    return result;
}

Vec4 Vec4::operator-() const
{
    Vec4 result = *this;
    result.Scale(-1.0f);

    return result;
}

//===============================================================
// Compound Assignment Operators
//===============================================================
Vec4 &Vec4::operator+=(const Vec4 &v)
{
    Add(v);

    return *this;
}

Vec4 &Vec4::operator-=(const Vec4 &v)
{
    Sub(v);

    return *this;
}

Vec4 &Vec4::operator*=(float n)
{
    Scale(n);

    return *this;
}

Vec4 &Vec4::operator/=(float n)
{
    Scale(1.0f / n);

    return *this;
}

//===============================================================
// Non-Member Operators
//===============================================================
Vec4 operator*(float n, const Vec4 &v)
{
    return v * n;
}