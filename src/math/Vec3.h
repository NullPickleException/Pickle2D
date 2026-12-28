#pragma once
//***************************************************************************************
// Vec3.h
//***************************************************************************************

struct Vec3
{
public:
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    //===============================================================
    // Constructor / Destructor
    //===============================================================
    Vec3();
    Vec3(float x, float y, float z);
    ~Vec3() = default;

    //===============================================================
    // Mutating Operations
    //===============================================================
    void Add(const Vec3 &v); // v1.Add(v2)
    void Sub(const Vec3 &v); // v1.Sub(v2)
    void Scale(float n);     // v1.Scale(n)

    //===============================================================
    // Magnitude Operations
    //===============================================================
    float Magnitude() const;        // v1.Magnitude()
    float MagnitudeSquared() const; // v1.MagnitudeSquared()

    //===============================================================
    // Normalization
    //===============================================================
    Vec3 &Normalize();       // v1.Normalize()
    Vec3 Normalized() const; // v1.Normalized()

    //===============================================================
    // Vector Products
    //===============================================================
    float Dot(const Vec3 &v) const;  // v1.Dot(v2)
    Vec3 Cross(const Vec3 &v) const; // v1.Cross(v2)

    //===============================================================
    // Assignment and Comparison Operators
    //===============================================================
    Vec3 &operator=(const Vec3 &v);       // v1 = v2
    bool operator==(const Vec3 &v) const; // v1 == v2
    bool operator!=(const Vec3 &v) const; // v1 != v2

    //===============================================================
    // Arithmetic Operators
    //===============================================================
    Vec3 operator+(const Vec3 &v) const; // v1 + v2
    Vec3 operator-(const Vec3 &v) const; // v1 - v2
    Vec3 operator*(float n) const;       // v1 * n
    Vec3 operator/(float n) const;       // v1 / n
    Vec3 operator-() const;              // -v1

    //===============================================================
    // Compound Assignment Operators
    //===============================================================
    Vec3 &operator+=(const Vec3 &v); // v1 += v2
    Vec3 &operator-=(const Vec3 &v); // v1 -= v2
    Vec3 &operator*=(float n);       // v1 *= n
    Vec3 &operator/=(float n);       // v1 /= n
};

//===============================================================
// Non-Member Operators
//===============================================================
Vec3 operator*(float n, const Vec3 &v); // n * v1
