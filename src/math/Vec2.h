#pragma once

//***************************************************************************************
// Vec2.h
//***************************************************************************************

struct Vec2
{
public:
    float x = 0.0f;
    float y = 0.0f;

    //===============================================================
    // Constructors
    //===============================================================
    Vec2();
    Vec2(float x, float y);
    ~Vec2() = default;

    //===============================================================
    // Mutating Operations
    //===============================================================
    void Add(const Vec2 &v);              // v1.Add(v2)
    void Sub(const Vec2 &v);              // v1.Sub(v2)
    void Scale(const float n);            // v1.Scale(n)
    Vec2 Rotate(const float angle) const; // v1.Rotate(angle)

    //===============================================================
    // Magnitude Operations
    //===============================================================
    float Magnitude() const;        // v1.Magnitude()
    float MagnitudeSquared() const; // v1.MagnitudeSquared()

    //===============================================================
    // Normalization
    //===============================================================
    Vec2 &Normalize();       // v1.Normalize()
    Vec2 Normalized() const; // v1.Normalized()
    Vec2 Perpendicular() const;     // v1.Perpendicular()

    //===============================================================
    // Vector Products
    //===============================================================
    float Dot(const Vec2 &v) const;   // v1.Dot(v2)
    float Cross(const Vec2 &v) const; // v1.Cross(v2)

    // 2D vector triple product: (A x B) x C
    static Vec2 TripleProduct(const Vec2 &a, const Vec2 &b, const Vec2 &c);

    //===============================================================
    // Assignment and Comparison Operators
    //===============================================================
    Vec2 &operator=(const Vec2 &v);       // v1 = v2
    bool operator==(const Vec2 &v) const; // v1 == v2
    bool operator!=(const Vec2 &v) const; // v1 != v2

    //===============================================================
    // Arithmetic Operators
    //===============================================================
    Vec2 operator+(const Vec2 &v) const; // v1 + v2
    Vec2 operator-(const Vec2 &v) const; // v1 - v2
    Vec2 operator*(const float n) const; // v1 * n
    Vec2 operator/(const float n) const; // v1 / n
    Vec2 operator-() const;              // -v1

    //===============================================================
    // Compound Assignment Operators
    //===============================================================
    Vec2 &operator+=(const Vec2 &v); // v1 += v2
    Vec2 &operator-=(const Vec2 &v); // v1 -= v2
    Vec2 &operator*=(const float n); // v1 *= n
    Vec2 &operator/=(const float n); // v1 /= n
};

//===============================================================
// Non-Member Operators
//===============================================================
Vec2 operator*(const float n, const Vec2 &v); // n * v1