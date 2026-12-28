#pragma once
//***************************************************************************************
// Vec4.h
//***************************************************************************************
struct Vec3;


struct alignas(16) Vec4
{
public:
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;

    //===============================================================
    // Constructor / Destructor
    //===============================================================
    Vec4();
    Vec4(float x, float y, float z, float w);
    Vec4(const Vec3 &v, float w); // Convert Vec3 to Vec4
    ~Vec4() = default;

    //===============================================================
    // Mutating Operations
    //===============================================================
    void Add(const Vec4 &v); // v1.Add(v2)
    void Sub(const Vec4 &v); // v1.Sub(v2)
    void Scale(float n);     // v1.Scale(n)

    //===============================================================
    // Magnitude Operations
    //===============================================================
    float Magnitude() const;        // v1.Magnitude()
    float MagnitudeSquared() const; // v1.MagnitudeSquared()

    //===============================================================
    // Normalization
    //===============================================================
    Vec4 &Normalize();       // v1.Normalize()
    Vec4 Normalized() const; // v1.Normalized()

    //===============================================================
    // Vector Products
    //===============================================================
    float Dot(const Vec4 &v) const; // v1.Dot(v2)

    //===============================================================
    // Conversion
    //===============================================================
    Vec3 ToVec3() const; // Convert to Vec3 (drops w)

    //===============================================================
    // Assignment and Comparison Operators
    //===============================================================
    Vec4 &operator=(const Vec4 &v);       // v1 = v2
    bool operator==(const Vec4 &v) const; // v1 == v2
    bool operator!=(const Vec4 &v) const; // v1 != v2

    //===============================================================
    // Arithmetic Operators
    //===============================================================
    Vec4 operator+(const Vec4 &v) const; // v1 + v2
    Vec4 operator-(const Vec4 &v) const; // v1 - v2
    Vec4 operator*(float n) const;       // v1 * n
    Vec4 operator/(float n) const;       // v1 / n
    Vec4 operator-() const;              // -v1

    //===============================================================
    // Compound Assignment Operators
    //===============================================================
    Vec4 &operator+=(const Vec4 &v); // v1 += v2
    Vec4 &operator-=(const Vec4 &v); // v1 -= v2
    Vec4 &operator*=(float n);       // v1 *= n
    Vec4 &operator/=(float n);       // v1 /= n
};

//===============================================================
// Non-Member Operators
//===============================================================
Vec4 operator*(float n, const Vec4 &v); // n * v1