
//***************************************************************************************
// Mat4.cpp
//***************************************************************************************

#include "Mat4.h"
#include "Vec3.h"
#include "Vec4.h"

#include <cmath>
#include <cstring>
#include <immintrin.h>

#include <cstddef>

//=======================================================================================
// Layout Verification
//=======================================================================================
static_assert(sizeof(Mat4) == 64,
              "Mat4 must occupy 64 bytes");

static_assert(alignof(Mat4) == 16,
              "Mat4 must be 16-byte aligned");

static_assert(offsetof(Mat4, m) == 0);

//===============================================================
// Constructors
//===============================================================
Mat4::Mat4()
{
    __m128 identity0 = _mm_setr_ps(1, 0, 0, 0);
    __m128 identity1 = _mm_setr_ps(0, 1, 0, 0);
    __m128 identity2 = _mm_setr_ps(0, 0, 1, 0);
    __m128 identity3 = _mm_setr_ps(0, 0, 0, 1);

    _mm_store_ps(m[0], identity0);
    _mm_store_ps(m[1], identity1);
    _mm_store_ps(m[2], identity2);
    _mm_store_ps(m[3], identity3);
}

Mat4::Mat4(float diagonal)
{
    __m128 zero = _mm_setzero_ps();

    _mm_store_ps(m[0], _mm_move_ss(zero, _mm_set_ss(diagonal)));
    _mm_store_ps(m[1], _mm_setr_ps(0, diagonal, 0, 0));
    _mm_store_ps(m[2], _mm_setr_ps(0, 0, diagonal, 0));
    _mm_store_ps(m[3], _mm_setr_ps(0, 0, 0, diagonal));
}

Mat4::Mat4(const float elements[16])
{
    std::memcpy(m, elements, 16 * sizeof(float));
}

Mat4::Mat4(const Vec4 &row0, const Vec4 &row1, const Vec4 &row2, const Vec4 &row3)
{
    std::memcpy(m[0], &row0, 4 * sizeof(float));
    std::memcpy(m[1], &row1, 4 * sizeof(float));
    std::memcpy(m[2], &row2, 4 * sizeof(float));
    std::memcpy(m[3], &row3, 4 * sizeof(float));
}

//===============================================================
// Static Factory Methods
//===============================================================
Mat4 Mat4::Identity()
{
    return Mat4();
}

Mat4 Mat4::Zero()
{
    return Mat4(0.0f);
}

//===============================================================
// Translation
//===============================================================
Mat4 Mat4::Translation(float x, float y, float z)
{
    Mat4 result = Mat4::Identity();

    result.m[0][3] = x;
    result.m[1][3] = y;
    result.m[2][3] = z;

    return result;
}

Mat4 Mat4::Translation(const Vec4 &v)
{
    return Translation(v.x, v.y, v.z);
}

//===============================================================
// Scaling
//===============================================================
Mat4 Mat4::Scale(float x, float y, float z)
{
    Mat4 result = Mat4::Identity();

    result.m[0][0] = x;
    result.m[1][1] = y;
    result.m[2][2] = z;

    return result;
}

Mat4 Mat4::Scale(float uniform)
{
    return Scale(uniform, uniform, uniform);
}

//===============================================================
// Rotation
//===============================================================
Mat4 Mat4::RotationX(float angle)
{
    Mat4 result = Mat4::Identity();

    float c = std::cos(angle);
    float s = std::sin(angle);

    result.m[1][1] = c;
    result.m[1][2] = -s;
    result.m[2][1] = s;
    result.m[2][2] = c;

    return result;
}

Mat4 Mat4::RotationY(float angle)
{
    Mat4 result = Mat4::Identity();

    float c = std::cos(angle);
    float s = std::sin(angle);

    result.m[0][0] = c;
    result.m[0][2] = s;
    result.m[2][0] = -s;
    result.m[2][2] = c;

    return result;
}

Mat4 Mat4::RotationZ(float angle)
{
    Mat4 result = Mat4::Identity();

    float c = std::cos(angle);
    float s = std::sin(angle);

    result.m[0][0] = c;
    result.m[0][1] = -s;
    result.m[1][0] = s;
    result.m[1][1] = c;

    return result;
}

Mat4 Mat4::Rotation(float x, float y, float z)
{
    return RotationZ(z) * RotationY(y) * RotationX(x);
}

//===============================================================
// Projection
//===============================================================
Mat4 Mat4::Perspective(float fov, float aspect, float near, float far)
{
    Mat4 result = Mat4::Zero();

    float tanHalfFov = std::tan(fov * 0.5f);

    result.m[0][0] = 1.0f / (aspect * tanHalfFov);
    result.m[1][1] = 1.0f / tanHalfFov;
    result.m[2][2] = -(far + near) / (far - near);
    result.m[2][3] = -(2.0f * far * near) / (far - near);
    result.m[3][2] = -1.0f;

    return result;
}

Mat4 Mat4::Orthographic(float left, float right,
                        float bottom, float top,
                        float near, float far)
{
    Mat4 result = Mat4::Identity();

    result.m[0][0] = 2.0f / (right - left);
    result.m[1][1] = 2.0f / (top - bottom);
    result.m[2][2] = -2.0f / (far - near);

    result.m[0][3] = -(right + left) / (right - left);
    result.m[1][3] = -(top + bottom) / (top - bottom);
    result.m[2][3] = -(far + near) / (far - near);

    return result;
}

//===============================================================
// LookAt
//===============================================================
Mat4 Mat4::LookAt(const Vec4 &eye,
                  const Vec4 &target,
                  const Vec4 &up)
{
    Vec3 eye3 = eye.ToVec3();
    Vec3 target3 = target.ToVec3();
    Vec3 up3 = up.ToVec3();

    Vec3 forward = (target3 - eye3).Normalized();
    Vec3 right = forward.Cross(up3).Normalized();
    Vec3 newUp = right.Cross(forward);

    Mat4 result = Mat4::Identity();

    result.m[0][0] = right.x;
    result.m[0][1] = right.y;
    result.m[0][2] = right.z;
    result.m[0][3] = -right.Dot(eye3);

    result.m[1][0] = newUp.x;
    result.m[1][1] = newUp.y;
    result.m[1][2] = newUp.z;
    result.m[1][3] = -newUp.Dot(eye3);

    result.m[2][0] = -forward.x;
    result.m[2][1] = -forward.y;
    result.m[2][2] = -forward.z;
    result.m[2][3] = forward.Dot(eye3);

    return result;
}

//===============================================================
// Matrix Operations
//===============================================================
Mat4 Mat4::Transpose() const
{
    Mat4 result;

    __m128 row0 = _mm_load_ps(m[0]);
    __m128 row1 = _mm_load_ps(m[1]);
    __m128 row2 = _mm_load_ps(m[2]);
    __m128 row3 = _mm_load_ps(m[3]);

    _MM_TRANSPOSE4_PS(row0, row1, row2, row3);

    _mm_store_ps(result.m[0], row0);
    _mm_store_ps(result.m[1], row1);
    _mm_store_ps(result.m[2], row2);
    _mm_store_ps(result.m[3], row3);

    return result;
}

static float Det3x3(
    float a, float b, float c,
    float d, float e, float f,
    float g, float h, float i)
{
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
}

float Mat4::Determinant() const
{
    float det0 = Det3x3(
        m[1][1], m[1][2], m[1][3],
        m[2][1], m[2][2], m[2][3],
        m[3][1], m[3][2], m[3][3]);

    float det1 = Det3x3(
        m[1][0], m[1][2], m[1][3],
        m[2][0], m[2][2], m[2][3],
        m[3][0], m[3][2], m[3][3]);

    float det2 = Det3x3(
        m[1][0], m[1][1], m[1][3],
        m[2][0], m[2][1], m[2][3],
        m[3][0], m[3][1], m[3][3]);

    float det3 = Det3x3(
        m[1][0], m[1][1], m[1][2],
        m[2][0], m[2][1], m[2][2],
        m[3][0], m[3][1], m[3][2]);

    return m[0][0] * det0 - m[0][1] * det1 + m[0][2] * det2 - m[0][3] * det3;
}

Mat4 Mat4::Inverse() const
{
    Mat4 cofactor;

    for (int row = 0; row < 4; ++row)
    {
        for (int col = 0; col < 4; ++col)
        {
            float sub[3][3];
            int subRow = 0;

            for (int i = 0; i < 4; ++i)
            {
                if (i == row)
                    continue;

                int subCol = 0;

                for (int j = 0; j < 4; ++j)
                {
                    if (j == col)
                        continue;

                    sub[subRow][subCol] = m[i][j];
                    subCol++;
                }

                subRow++;
            }

            float sign = ((row + col) % 2 == 0) ? 1.0f : -1.0f;

            cofactor.m[row][col] =
                sign * Det3x3(
                           sub[0][0], sub[0][1], sub[0][2],
                           sub[1][0], sub[1][1], sub[1][2],
                           sub[2][0], sub[2][1], sub[2][2]);
        }
    }

    float det =
        m[0][0] * cofactor.m[0][0] +
        m[0][1] * cofactor.m[0][1] +
        m[0][2] * cofactor.m[0][2] +
        m[0][3] * cofactor.m[0][3];

    if (std::fabs(det) < 0.000001f)
        return Mat4::Identity();

    float invDet = 1.0f / det;

    Mat4 result;

    for (int i = 0; i < 4; ++i)
    {
        __m128 cofactors = _mm_load_ps(cofactor.m[i]);
        __m128 inverse = _mm_mul_ps(cofactors, _mm_set1_ps(invDet));
        _mm_store_ps(result.m[i], inverse);
    }

    return result.Transpose();
}

//===============================================================
// Element Access
//===============================================================
float *Mat4::operator[](int row)
{
    return m[row];
}

const float *Mat4::operator[](int row) const
{
    return m[row];
}

//===============================================================
// Assignment and Comparison Operators
//===============================================================
Mat4 &Mat4::operator=(const Mat4 &mat)
{
    if (this != &mat)
    {
        __m128 row0 = _mm_load_ps(mat.m[0]);
        __m128 row1 = _mm_load_ps(mat.m[1]);
        __m128 row2 = _mm_load_ps(mat.m[2]);
        __m128 row3 = _mm_load_ps(mat.m[3]);

        _mm_store_ps(m[0], row0);
        _mm_store_ps(m[1], row1);
        _mm_store_ps(m[2], row2);
        _mm_store_ps(m[3], row3);
    }

    return *this;
}

bool Mat4::operator==(const Mat4 &mat) const
{
    __m128 row0 = _mm_cmpeq_ps(_mm_load_ps(m[0]), _mm_load_ps(mat.m[0]));
    __m128 row1 = _mm_cmpeq_ps(_mm_load_ps(m[1]), _mm_load_ps(mat.m[1]));
    __m128 row2 = _mm_cmpeq_ps(_mm_load_ps(m[2]), _mm_load_ps(mat.m[2]));
    __m128 row3 = _mm_cmpeq_ps(_mm_load_ps(m[3]), _mm_load_ps(mat.m[3]));

    return _mm_movemask_ps(row0) == 0xF &&
           _mm_movemask_ps(row1) == 0xF &&
           _mm_movemask_ps(row2) == 0xF &&
           _mm_movemask_ps(row3) == 0xF;
}

bool Mat4::operator!=(const Mat4 &mat) const
{
    return !(*this == mat);
}

//===============================================================
// Arithmetic Operators
//===============================================================
Mat4 Mat4::operator+(const Mat4 &mat) const
{
    Mat4 result;

    for (int i = 0; i < 4; ++i)
    {
        __m128 a = _mm_load_ps(m[i]);
        __m128 b = _mm_load_ps(mat.m[i]);

        _mm_store_ps(result.m[i], _mm_add_ps(a, b));
    }

    return result;
}

Mat4 Mat4::operator-(const Mat4 &mat) const
{
    Mat4 result;

    for (int i = 0; i < 4; ++i)
    {
        __m128 a = _mm_load_ps(m[i]);
        __m128 b = _mm_load_ps(mat.m[i]);

        _mm_store_ps(result.m[i], _mm_sub_ps(a, b));
    }

    return result;
}

Mat4 Mat4::operator*(const Mat4 &mat) const
{
    Mat4 result;

    __m128 b0 = _mm_load_ps(mat.m[0]);
    __m128 b1 = _mm_load_ps(mat.m[1]);
    __m128 b2 = _mm_load_ps(mat.m[2]);
    __m128 b3 = _mm_load_ps(mat.m[3]);

    for (int i = 0; i < 4; ++i)
    {
        __m128 a = _mm_load_ps(m[i]);

        __m128 x = _mm_shuffle_ps(a, a, _MM_SHUFFLE(0, 0, 0, 0));
        __m128 y = _mm_shuffle_ps(a, a, _MM_SHUFFLE(1, 1, 1, 1));
        __m128 z = _mm_shuffle_ps(a, a, _MM_SHUFFLE(2, 2, 2, 2));
        __m128 w = _mm_shuffle_ps(a, a, _MM_SHUFFLE(3, 3, 3, 3));

        __m128 row = _mm_mul_ps(x, b0);
        row = _mm_add_ps(row, _mm_mul_ps(y, b1));
        row = _mm_add_ps(row, _mm_mul_ps(z, b2));
        row = _mm_add_ps(row, _mm_mul_ps(w, b3));

        _mm_store_ps(result.m[i], row);
    }

    return result;
}

Mat4 Mat4::operator*(float scalar) const
{
    Mat4 result;
    __m128 scale = _mm_set1_ps(scalar);

    for (int i = 0; i < 4; ++i)
    {
        __m128 a = _mm_load_ps(m[i]);
        _mm_store_ps(result.m[i], _mm_mul_ps(a, scale));
    }

    return result;
}

//===============================================================
// Compound Assignment Operators
//===============================================================
Mat4 &Mat4::operator+=(const Mat4 &mat)
{
    for (int i = 0; i < 4; ++i)
    {
        __m128 a = _mm_load_ps(m[i]);
        __m128 b = _mm_load_ps(mat.m[i]);

        _mm_store_ps(m[i], _mm_add_ps(a, b));
    }

    return *this;
}

Mat4 &Mat4::operator-=(const Mat4 &mat)
{
    for (int i = 0; i < 4; ++i)
    {
        __m128 a = _mm_load_ps(m[i]);
        __m128 b = _mm_load_ps(mat.m[i]);

        _mm_store_ps(m[i], _mm_sub_ps(a, b));
    }

    return *this;
}

Mat4 &Mat4::operator*=(const Mat4 &mat)
{
    *this = *this * mat;
    return *this;
}

Mat4 &Mat4::operator*=(float scalar)
{
    __m128 scale = _mm_set1_ps(scalar);

    for (int i = 0; i < 4; ++i)
    {
        __m128 a = _mm_load_ps(m[i]);
        _mm_store_ps(m[i], _mm_mul_ps(a, scale));
    }

    return *this;
}

//===============================================================
// Matrix * Vector
// COLUMN VECTOR
//===============================================================
Vec4 Mat4::operator*(const Vec4 &v) const
{
    __m128 vector = _mm_loadu_ps(&v.x);

    __m128 row0 = _mm_mul_ps(_mm_load_ps(m[0]), vector);
    __m128 row1 = _mm_mul_ps(_mm_load_ps(m[1]), vector);
    __m128 row2 = _mm_mul_ps(_mm_load_ps(m[2]), vector);
    __m128 row3 = _mm_mul_ps(_mm_load_ps(m[3]), vector);

    __m128 sum0 = _mm_add_ps(row0, _mm_movehl_ps(row0, row0));
    __m128 sum1 = _mm_add_ps(row1, _mm_movehl_ps(row1, row1));
    __m128 sum2 = _mm_add_ps(row2, _mm_movehl_ps(row2, row2));
    __m128 sum3 = _mm_add_ps(row3, _mm_movehl_ps(row3, row3));

    sum0 = _mm_add_ss(sum0, _mm_shuffle_ps(sum0, sum0, _MM_SHUFFLE(1, 1, 1, 1)));
    sum1 = _mm_add_ss(sum1, _mm_shuffle_ps(sum1, sum1, _MM_SHUFFLE(1, 1, 1, 1)));
    sum2 = _mm_add_ss(sum2, _mm_shuffle_ps(sum2, sum2, _MM_SHUFFLE(1, 1, 1, 1)));
    sum3 = _mm_add_ss(sum3, _mm_shuffle_ps(sum3, sum3, _MM_SHUFFLE(1, 1, 1, 1)));

    return Vec4(_mm_cvtss_f32(sum0),
                _mm_cvtss_f32(sum1),
                _mm_cvtss_f32(sum2),
                _mm_cvtss_f32(sum3));
}

//===============================================================
// Non-Member Operators
//===============================================================
Mat4 operator*(float scalar, const Mat4 &mat)
{
    return mat * scalar;
}

Vec4 operator*(const Vec4 &v, const Mat4 &mat)
{
    __m128 vector = _mm_loadu_ps(&v.x);

    __m128 row0 = _mm_load_ps(mat.m[0]);
    __m128 row1 = _mm_load_ps(mat.m[1]);
    __m128 row2 = _mm_load_ps(mat.m[2]);
    __m128 row3 = _mm_load_ps(mat.m[3]);

    __m128 x = _mm_set1_ps(_mm_cvtss_f32(vector));
    __m128 y = _mm_set1_ps(_mm_cvtss_f32(_mm_shuffle_ps(vector, vector, _MM_SHUFFLE(1, 1, 1, 1))));
    __m128 z = _mm_set1_ps(_mm_cvtss_f32(_mm_shuffle_ps(vector, vector, _MM_SHUFFLE(2, 2, 2, 2))));
    __m128 w = _mm_set1_ps(_mm_cvtss_f32(_mm_shuffle_ps(vector, vector, _MM_SHUFFLE(3, 3, 3, 3))));

    __m128 result = _mm_mul_ps(row0, x);
    result = _mm_add_ps(result, _mm_mul_ps(row1, y));
    result = _mm_add_ps(result, _mm_mul_ps(row2, z));
    result = _mm_add_ps(result, _mm_mul_ps(row3, w));

    alignas(16) float values[4];
    _mm_store_ps(values, result);

    return Vec4(values[0], values[1], values[2], values[3]);
}
