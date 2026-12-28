
#pragma once
//***************************************************************************************
// Mat4.h
//***************************************************************************************

struct Vec4;

struct alignas(16) Mat4
{
    // 4x4 matrix stored in row-major order
    // m[row][col]
    float m[4][4];

    //===============================================================
    // Constructors
    //===============================================================
    Mat4();
    Mat4(float diagonal);
    Mat4(const float elements[16]);
    Mat4(const Vec4 &row0, const Vec4 &row1, const Vec4 &row2, const Vec4 &row3);
    ~Mat4() = default;

    //===============================================================
    // Static Factory Methods
    //===============================================================
    static Mat4 Identity();
    static Mat4 Zero();

    //===============================================================
    // Translation
    //===============================================================
    static Mat4 Translation(float x, float y, float z);
    static Mat4 Translation(const Vec4 &v);

    //===============================================================
    // Scaling
    //===============================================================
    static Mat4 Scale(float x, float y, float z);
    static Mat4 Scale(float uniform);

    //===============================================================
    // Rotation
    //===============================================================
    static Mat4 RotationX(float angle);
    static Mat4 RotationY(float angle);
    static Mat4 RotationZ(float angle);
    static Mat4 Rotation(float x, float y, float z);

    //===============================================================
    // Projection Matrices
    //===============================================================
    static Mat4 Perspective(float fov, float aspect, float near, float far);
    static Mat4 Orthographic(float left, float right, float bottom, float top, float near, float far);

    //===============================================================
    // View Matrix
    //===============================================================
    static Mat4 LookAt(const Vec4 &eye, const Vec4 &target, const Vec4 &up);

    //===============================================================
    // Matrix Operations
    //===============================================================
    Mat4 Transpose() const;
    Mat4 Inverse() const;
    float Determinant() const;

    //===============================================================
    // Element Access
    //===============================================================
    float *operator[](int row);
    const float *operator[](int row) const;

    //===============================================================
    // Assignment and Comparison Operators
    //===============================================================
    Mat4 &operator=(const Mat4 &mat);
    bool operator==(const Mat4 &mat) const;
    bool operator!=(const Mat4 &mat) const;

    //===============================================================
    // Arithmetic Operators
    //===============================================================
    Mat4 operator+(const Mat4 &mat) const;
    Mat4 operator-(const Mat4 &mat) const;
    Mat4 operator*(const Mat4 &mat) const;
    Mat4 operator*(float scalar) const;

    //===============================================================
    // Compound Assignment Operators
    //===============================================================
    Mat4 &operator+=(const Mat4 &mat);
    Mat4 &operator-=(const Mat4 &mat);
    Mat4 &operator*=(const Mat4 &mat);
    Mat4 &operator*=(float scalar);

    //===============================================================
    // Vector Transformation
    //===============================================================
    Vec4 operator*(const Vec4 &v) const;
};

//===============================================================
// Non-Member Operators
//===============================================================
Mat4 operator*(float scalar, const Mat4 &mat);
Vec4 operator*(const Vec4 &v, const Mat4 &mat);
