//***************************************************************************************
// Mat3.cpp
//***************************************************************************************

#include "Mat3.h"
#include "Vec2.h"
#include "Vec3.h"

#include <cmath>
#include <cstring>

//===============================================================
// Constructors
//===============================================================
Mat3::Mat3()
{
    // Identity matrix
    m[0][0] = 1.0f;
    m[0][1] = 0.0f;
    m[0][2] = 0.0f;
    m[1][0] = 0.0f;
    m[1][1] = 1.0f;
    m[1][2] = 0.0f;
    m[2][0] = 0.0f;
    m[2][1] = 0.0f;
    m[2][2] = 1.0f;
}

Mat3::Mat3(float diagonal)
{
    m[0][0] = diagonal;
    m[0][1] = 0.0f;
    m[0][2] = 0.0f;
    m[1][0] = 0.0f;
    m[1][1] = diagonal;
    m[1][2] = 0.0f;
    m[2][0] = 0.0f;
    m[2][1] = 0.0f;
    m[2][2] = diagonal;
}

Mat3::Mat3(const float elements[9])
{
    std::memcpy(m, elements, 9 * sizeof(float));
}

Mat3::Mat3(const Vec3 &row0, const Vec3 &row1, const Vec3 &row2)
{
    m[0][0] = row0.x;
    m[0][1] = row0.y;
    m[0][2] = row0.z;
    m[1][0] = row1.x;
    m[1][1] = row1.y;
    m[1][2] = row1.z;
    m[2][0] = row2.x;
    m[2][1] = row2.y;
    m[2][2] = row2.z;
}

//===============================================================
// Static Factory Methods
//===============================================================
Mat3 Mat3::Identity()
{
    return Mat3();
}

Mat3 Mat3::Zero()
{
    return Mat3(0.0f);
}

//===============================================================
// Translation
// COLUMN VECTOR CONVENTION
// v' = M * v
//===============================================================
Mat3 Mat3::Translation(float x, float y)
{
    Mat3 result = Mat3::Identity();

    result.m[0][2] = x;
    result.m[1][2] = y;

    return result;
}

Mat3 Mat3::Translation(const Vec2 &v)
{
    return Translation(v.x, v.y);
}

//===============================================================
// Scaling
//===============================================================
Mat3 Mat3::Scale(float x, float y)
{
    Mat3 result = Mat3::Identity();

    result.m[0][0] = x;
    result.m[1][1] = y;

    return result;
}

Mat3 Mat3::Scale(float uniform)
{
    return Scale(uniform, uniform);
}

//===============================================================
// Rotation
//===============================================================
Mat3 Mat3::Rotation(float angle)
{
    Mat3 result = Mat3::Identity();

    float c = std::cos(angle);
    float s = std::sin(angle);

    result.m[0][0] = c;
    result.m[0][1] = -s;
    result.m[1][0] = s;
    result.m[1][1] = c;

    return result;
}

//===============================================================
// Matrix Operations
//===============================================================
Mat3 Mat3::Transpose() const
{
    Mat3 result;

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            result.m[i][j] = m[j][i];
        }
    }

    return result;
}

float Mat3::Determinant() const
{
    return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
}

Mat3 Mat3::Inverse() const
{
    float det = Determinant();

    if (std::fabs(det) < 0.000001f)
    {
        return Mat3::Identity();
    }

    float invDet = 1.0f / det;

    Mat3 result;

    result.m[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) * invDet;
    result.m[0][1] = -(m[0][1] * m[2][2] - m[0][2] * m[2][1]) * invDet;
    result.m[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) * invDet;

    result.m[1][0] = -(m[1][0] * m[2][2] - m[1][2] * m[2][0]) * invDet;
    result.m[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) * invDet;
    result.m[1][2] = -(m[0][0] * m[1][2] - m[0][2] * m[1][0]) * invDet;

    result.m[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) * invDet;
    result.m[2][1] = -(m[0][0] * m[2][1] - m[0][1] * m[2][0]) * invDet;
    result.m[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) * invDet;

    return result;
}

//===============================================================
// Element Access
//===============================================================
float *Mat3::operator[](int row)
{
    return m[row];
}

const float *Mat3::operator[](int row) const
{
    return m[row];
}

//===============================================================
// Assignment and Comparison Operators
//===============================================================
Mat3 &Mat3::operator=(const Mat3 &mat)
{
    if (this != &mat)
    {
        std::memcpy(m, mat.m, 9 * sizeof(float));
    }

    return *this;
}

bool Mat3::operator==(const Mat3 &mat) const
{
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            if (m[i][j] != mat.m[i][j])
            {
                return false;
            }
        }
    }

    return true;
}

bool Mat3::operator!=(const Mat3 &mat) const
{
    return !(*this == mat);
}

//===============================================================
// Arithmetic Operators
//===============================================================
Mat3 Mat3::operator+(const Mat3 &mat) const
{
    Mat3 result = Mat3::Zero();

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            result.m[i][j] = m[i][j] + mat.m[i][j];
        }
    }

    return result;
}

Mat3 Mat3::operator-(const Mat3 &mat) const
{
    Mat3 result = Mat3::Zero();

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            result.m[i][j] = m[i][j] - mat.m[i][j];
        }
    }

    return result;
}

Mat3 Mat3::operator*(const Mat3 &mat) const
{
    Mat3 result = Mat3::Zero();

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            for (int k = 0; k < 3; ++k)
            {
                result.m[i][j] += m[i][k] * mat.m[k][j];
            }
        }
    }

    return result;
}

Mat3 Mat3::operator*(float scalar) const
{
    Mat3 result = Mat3::Zero();

    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            result.m[i][j] = m[i][j] * scalar;
        }
    }

    return result;
}

//===============================================================
// Compound Assignment Operators
//===============================================================
Mat3 &Mat3::operator+=(const Mat3 &mat)
{
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            m[i][j] += mat.m[i][j];
        }
    }

    return *this;
}

Mat3 &Mat3::operator-=(const Mat3 &mat)
{
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            m[i][j] -= mat.m[i][j];
        }
    }

    return *this;
}

Mat3 &Mat3::operator*=(const Mat3 &mat)
{
    *this = *this * mat;

    return *this;
}

Mat3 &Mat3::operator*=(float scalar)
{
    for (int i = 0; i < 3; ++i)
    {
        for (int j = 0; j < 3; ++j)
        {
            m[i][j] *= scalar;
        }
    }

    return *this;
}

//===============================================================
// Matrix * Vector
// COLUMN VECTOR
//===============================================================
Vec3 Mat3::operator*(const Vec3 &v) const
{
    return Vec3(
        m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
        m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
        m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z);
}

//===============================================================
// Non-Member Operators
//===============================================================
Mat3 operator*(float scalar, const Mat3 &mat)
{
    return mat * scalar;
}

//===============================================================
// Vector * Matrix
// ROW VECTOR
//
// v' = v * M
//===============================================================
Vec3 operator*(const Vec3 &v, const Mat3 &mat)
{
    return Vec3(
        v.x * mat.m[0][0] + v.y * mat.m[1][0] + v.z * mat.m[2][0],
        v.x * mat.m[0][1] + v.y * mat.m[1][1] + v.z * mat.m[2][1],
        v.x * mat.m[0][2] + v.y * mat.m[1][2] + v.z * mat.m[2][2]);
}