
#pragma once

//***************************************************************************************
// Quaternion.h
//***************************************************************************************

struct Vec3;
struct Mat3;
struct Mat4;

struct alignas(16) Quaternion
{
    float w = 1.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    //=======================================================================================
    // Constructors / Destructor
    //=======================================================================================

    Quaternion();                                    // Identity: (1, 0, 0, 0)
    Quaternion(float w, float x, float y, float z);  // q(w, x, y, z)
    Quaternion(const Vec3 &axis, float angle);       // Axis is normalized internally
    ~Quaternion() = default;

    //=======================================================================================
    // Basic Operations
    //=======================================================================================

    void Add(const Quaternion &q);
    void Sub(const Quaternion &q);
    void Mul(const Quaternion &q); // Hamilton product
    void Scale(float n);

    float Magnitude() const;
    float MagnitudeSquared() const;

    Quaternion &Normalize();
    Quaternion Normalized() const;

    Quaternion Inverse() const;

    Quaternion &Conjugate();
    Quaternion Conjugated() const;

    //=======================================================================================
    // Rotation
    //=======================================================================================

    Vec3 Rotate(const Vec3 &v) const;

    //=======================================================================================
    // Matrix Conversion
    //=======================================================================================

    Mat3 ToMat3() const;
    Mat4 ToMat4() const;

    //=======================================================================================
    // Operators
    //=======================================================================================

    Quaternion &operator=(const Quaternion &q) = default;

    bool operator==(const Quaternion &q) const;
    bool operator!=(const Quaternion &q) const;

    Quaternion operator+(const Quaternion &q) const;
    Quaternion operator-(const Quaternion &q) const;
    Quaternion operator*(const Quaternion &q) const;
    Quaternion operator*(float n) const;
    Quaternion operator-() const;

    Quaternion &operator+=(const Quaternion &q);
    Quaternion &operator-=(const Quaternion &q);
    Quaternion &operator*=(const Quaternion &q);
    Quaternion &operator*=(float n);

    Vec3 operator*(const Vec3 &v) const;
};

//=======================================================================================
// External Operators
//=======================================================================================

Quaternion operator*(float n, const Quaternion &q);
