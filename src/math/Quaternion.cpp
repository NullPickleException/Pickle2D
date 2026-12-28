
 //***************************************************************************************
// Quaternion.cpp
//***************************************************************************************

#include "Quaternion.h"
#include "Mat4.h"
#include "Mat3.h"
#include "Vec3.h"
#include "Vec4.h"

#include <cmath>
#include <cstddef>
#include <immintrin.h>

//=======================================================================================
// Layout Verification
//=======================================================================================

static_assert(sizeof(Quaternion) == 16, "Quaternion must occupy 16 bytes");
static_assert(alignof(Quaternion) == 16, "Quaternion must be 16-byte aligned");

static_assert(offsetof(Quaternion, w) == 0);
static_assert(offsetof(Quaternion, x) == 4);
static_assert(offsetof(Quaternion, y) == 8);
static_assert(offsetof(Quaternion, z) == 12);

//=======================================================================================
// Constructors / Destructor
//=======================================================================================

Quaternion::Quaternion()
    : w(1.0f), x(0.0f), y(0.0f), z(0.0f)
{
}

Quaternion::Quaternion(float w, float x, float y, float z)
    : w(w), x(x), y(y), z(z)
{
}

Quaternion::Quaternion(const Vec3 &axis, float angle)
{
    Vec3 normalizedAxis = axis.Normalized();

    float halfAngle = angle * 0.5f;
    float s = std::sin(halfAngle);

    w = std::cos(halfAngle);
    x = normalizedAxis.x * s;
    y = normalizedAxis.y * s;
    z = normalizedAxis.z * s;
}

//=======================================================================================
// Basic Operations
//=======================================================================================

void Quaternion::Add(const Quaternion &q)
{
    __m128 a = _mm_load_ps(&w);
    __m128 b = _mm_load_ps(&q.w);

    _mm_store_ps(&w, _mm_add_ps(a, b));
}

void Quaternion::Sub(const Quaternion &q)
{
    __m128 a = _mm_load_ps(&w);
    __m128 b = _mm_load_ps(&q.w);

    _mm_store_ps(&w, _mm_sub_ps(a, b));
}

void Quaternion::Mul(const Quaternion &q)
{
    // Hamilton product.
    // Kept scalar because its component dependencies require
    // multiple shuffles and additions in an SSE implementation.

    float newW = w * q.w - x * q.x - y * q.y - z * q.z;
    float newX = w * q.x + x * q.w + y * q.z - z * q.y;
    float newY = w * q.y - x * q.z + y * q.w + z * q.x;
    float newZ = w * q.z + x * q.y - y * q.x + z * q.w;

    w = newW;
    x = newX;
    y = newY;
    z = newZ;
}

void Quaternion::Scale(float n)
{
    __m128 q = _mm_load_ps(&w);
    __m128 scalar = _mm_set1_ps(n);

    _mm_store_ps(&w, _mm_mul_ps(q, scalar));
}

float Quaternion::Magnitude() const
{
    return std::sqrt(MagnitudeSquared());
}

float Quaternion::MagnitudeSquared() const
{
    __m128 q = _mm_load_ps(&w);
    __m128 squared = _mm_mul_ps(q, q);

    // Add the four squared components.
    __m128 high = _mm_movehl_ps(squared, squared);
    __m128 sum = _mm_add_ps(squared, high);

    __m128 second = _mm_shuffle_ps(
        sum, sum,
        _MM_SHUFFLE(1, 1, 1, 1));

    sum = _mm_add_ss(sum, second);

    return _mm_cvtss_f32(sum);
}

Quaternion &Quaternion::Normalize()
{
    float magnitude = Magnitude();

    if (magnitude <= 1e-8f)
    {
        *this = Quaternion();
        return *this;
    }

    Scale(1.0f / magnitude);

    return *this;
}

Quaternion Quaternion::Normalized() const
{
    Quaternion result = *this;
    result.Normalize();

    return result;
}

Quaternion Quaternion::Inverse() const
{
    float magnitudeSquared = MagnitudeSquared();

    if (magnitudeSquared <= 1e-8f)
        return Quaternion();

    Quaternion result = *this;
    result.Conjugate();
    result.Scale(1.0f / magnitudeSquared);

    return result;
}

Quaternion &Quaternion::Conjugate()
{
    __m128 q = _mm_load_ps(&w);

    // Negate x, y, z while keeping w unchanged.
    __m128 signMask = _mm_castsi128_ps(
        _mm_setr_epi32(0, INT_MIN, INT_MIN, INT_MIN));

    q = _mm_xor_ps(q, signMask);

    _mm_store_ps(&w, q);

    return *this;
}

Quaternion Quaternion::Conjugated() const
{
    Quaternion result = *this;
    result.Conjugate();

    return result;
}

//=======================================================================================
// Rotation
//=======================================================================================

Vec3 Quaternion::Rotate(const Vec3 &v) const
{
    // Optimized quaternion-vector rotation.
    // Scalar implementation avoids unnecessary SIMD shuffling.

    float tx = 2.0f * (y * v.z - z * v.y);
    float ty = 2.0f * (z * v.x - x * v.z);
    float tz = 2.0f * (x * v.y - y * v.x);

    float rx = v.x + w * tx + (y * tz - z * ty);
    float ry = v.y + w * ty + (z * tx - x * tz);
    float rz = v.z + w * tz + (x * ty - y * tx);

    return Vec3(rx, ry, rz);
}

//=======================================================================================
// Matrix Conversion
//=======================================================================================

Mat3 Quaternion::ToMat3() const
{
    float xx = x * x;
    float yy = y * y;
    float zz = z * z;

    float xy = x * y;
    float xz = x * z;
    float yz = y * z;

    float wx = w * x;
    float wy = w * y;
    float wz = w * z;

    return Mat3(
        Vec3(1.0f - 2.0f * (yy + zz), 2.0f * (xy - wz), 2.0f * (xz + wy)),
        Vec3(2.0f * (xy + wz), 1.0f - 2.0f * (xx + zz), 2.0f * (yz - wx)),
        Vec3(2.0f * (xz - wy), 2.0f * (yz + wx), 1.0f - 2.0f * (xx + yy)));
}

Mat4 Quaternion::ToMat4() const
{
    Mat3 rotation = ToMat3();

    return Mat4(
        Vec4(rotation[0][0], rotation[0][1], rotation[0][2], 0.0f),
        Vec4(rotation[1][0], rotation[1][1], rotation[1][2], 0.0f),
        Vec4(rotation[2][0], rotation[2][1], rotation[2][2], 0.0f),
        Vec4(0.0f, 0.0f, 0.0f, 1.0f));
}

//=======================================================================================
// Operators
//=======================================================================================

bool Quaternion::operator==(const Quaternion &q) const
{
    return w == q.w && x == q.x && y == q.y && z == q.z;
}

bool Quaternion::operator!=(const Quaternion &q) const
{
    return !(*this == q);
}

Quaternion Quaternion::operator+(const Quaternion &q) const
{
    Quaternion result = *this;
    result.Add(q);

    return result;
}

Quaternion Quaternion::operator-(const Quaternion &q) const
{
    Quaternion result = *this;
    result.Sub(q);

    return result;
}

Quaternion Quaternion::operator*(const Quaternion &q) const
{
    Quaternion result = *this;
    result.Mul(q);

    return result;
}

Quaternion Quaternion::operator*(float n) const
{
    Quaternion result = *this;
    result.Scale(n);

    return result;
}

Quaternion Quaternion::operator-() const
{
    return Quaternion(-w, -x, -y, -z);
}

Quaternion &Quaternion::operator+=(const Quaternion &q)
{
    Add(q);
    return *this;
}

Quaternion &Quaternion::operator-=(const Quaternion &q)
{
    Sub(q);
    return *this;
}

Quaternion &Quaternion::operator*=(const Quaternion &q)
{
    Mul(q);
    return *this;
}

Quaternion &Quaternion::operator*=(float n)
{
    Scale(n);
    return *this;
}

//=======================================================================================
// External Operators
//=======================================================================================

Quaternion operator*(float n, const Quaternion &q)
{
    return q * n;
}
