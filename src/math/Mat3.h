#pragma once

//***************************************************************************************
// Mat3.h
//***************************************************************************************

struct Vec2;
struct Vec3;

struct Mat3
{
    // 3x3 matrix stored in row-major order
    // m[row][col]
    float m[3][3];

    //===============================================================
    // Constructors
    //===============================================================
    Mat3();                        // Identity matrix
    Mat3(float diagonal);          // Diagonal matrix
    Mat3(const float elements[9]); // From array (row-major)
    Mat3(const Vec3 &row0, const Vec3 &row1, const Vec3 &row2);
    ~Mat3() = default;

    //===============================================================
    // Static Factory Methods
    //===============================================================
    static Mat3 Identity(); // Mat3::Identity()
    static Mat3 Zero();     // Mat3::Zero()

    //===============================================================
    // Translation
    //===============================================================
    static Mat3 Translation(float x, float y);
    static Mat3 Translation(const Vec2 &v);

    //===============================================================
    // Scaling
    //===============================================================
    static Mat3 Scale(float x, float y);
    static Mat3 Scale(float uniform);

    //===============================================================
    // Rotation (angle in radians)
    //===============================================================
    static Mat3 Rotation(float angle);

    //===============================================================
    // Matrix Operations
    //===============================================================
    Mat3 Transpose() const;
    Mat3 Inverse() const;
    float Determinant() const;

    //===============================================================
    // Element Access
    //===============================================================
    float *operator[](int row);
    const float *operator[](int row) const;

    //===============================================================
    // Assignment and Comparison Operators
    //===============================================================
    Mat3 &operator=(const Mat3 &mat);
    bool operator==(const Mat3 &mat) const;
    bool operator!=(const Mat3 &mat) const;

    //===============================================================
    // Arithmetic Operators
    //===============================================================
    Mat3 operator+(const Mat3 &mat) const;
    Mat3 operator-(const Mat3 &mat) const;
    Mat3 operator*(const Mat3 &mat) const;
    Mat3 operator*(float scalar) const;

    //===============================================================
    // Compound Assignment Operators
    //===============================================================
    Mat3 &operator+=(const Mat3 &mat);
    Mat3 &operator-=(const Mat3 &mat);
    Mat3 &operator*=(const Mat3 &mat);
    Mat3 &operator*=(float scalar);

    //===============================================================
    // Vector Transformation
    //===============================================================
    Vec3 operator*(const Vec3 &v) const;
};

//===============================================================
// Non-Member Operators
//===============================================================
Mat3 operator*(float scalar, const Mat3 &mat);
Vec3 operator*(const Vec3 &v, const Mat3 &mat);