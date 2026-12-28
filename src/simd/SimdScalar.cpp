//*****************************************************************************
// SimdScalar.cpp
//*****************************************************************************

#include "SimdScalar.h"

#include <cmath>
#include <algorithm>
#include <cstdint>

namespace SimdScalar
{

    //===================================================================
    // Memory Operations
    //===================================================================

    //---------------------------------------------------------
    // Load & Store
    //---------------------------------------------------------
    Float Load(const float *ptr)
    {
        return *ptr;
    }

    void Store(float *ptr, Float value)
    {
        *ptr = value;
    }

    Float LoadAligned(const float *ptr)
    {
        return *ptr;
    }

    void StoreAligned(float *ptr, Float value)
    {
        *ptr = value;
    }

    //---------------------------------------------------------
    // Gather & Scatter
    //---------------------------------------------------------
    Float Gather(const float *ptr, const uint32_t *indices)
    {
        return ptr[indices[0]];
    }

    void Scatter(float *ptr, const uint32_t *indices, Float value)
    {
        ptr[indices[0]] = value;
    }

    //===================================================================
    // Arithmetic Operations
    //===================================================================

    //---------------------------------------------------------
    // Basic Arithmetic
    //---------------------------------------------------------
    Float Add(Float a, Float b) { return a + b; }
    Float Sub(Float a, Float b) { return a - b; }
    Float Mul(Float a, Float b) { return a * b; }
    Float Div(Float a, Float b) { return a / b; }

    Float Neg(Float f) { return -f; }
    Float Abs(Float f) { return std::fabs(f); }

    //---------------------------------------------------------
    // Fused Operations
    //---------------------------------------------------------
    Float FusedMultiplyAdd(Float a, Float b, Float c)
    {
        return std::fma(a, b, c);
    }

    Float FusedMultiplySub(Float a, Float b, Float c)
    {
        return std::fma(a, b, -c);
    }

    //===================================================================
    // Math Operations
    //===================================================================

    //---------------------------------------------------------
    // Minimum & Maximum
    //---------------------------------------------------------
    Float Min(Float a, Float b) { return std::fmin(a, b); }
    Float Max(Float a, Float b) { return std::fmax(a, b); }

    //---------------------------------------------------------
    // Square Root & Reciprocal Square Root
    //---------------------------------------------------------
    Float Sqrt(Float f) { return std::sqrt(f); }
    Float Reciprocal(Float f) { return 1.0f / f; }
    Float ReciprocalSqrt(Float f) { return 1.0f / std::sqrt(f); }

    //===================================================================
    // Comparison Operations
    //===================================================================

    //---------------------------------------------------------
    // Comparisons
    //---------------------------------------------------------
    Mask CompareEqual(Float a, Float b) { return a == b; }
    Mask CompareNotEqual(Float a, Float b) { return a != b; }
    Mask CompareGreater(Float a, Float b) { return a > b; }
    Mask CompareGreaterEqual(Float a, Float b) { return a >= b; }
    Mask CompareLess(Float a, Float b) { return a < b; }
    Mask CompareLessEqual(Float a, Float b) { return a <= b; }

    //---------------------------------------------------------
    // Mask Operations
    //---------------------------------------------------------
    Mask MaskAnd(Mask a, Mask b) { return a && b; }
    Mask MaskOr(Mask a, Mask b) { return a || b; }
    Mask MaskXor(Mask a, Mask b) { return a != b; }
    Mask MaskNot(Mask m) { return !m; }

    bool MaskAny(Mask m) { return m; }
    bool MaskAll(Mask m) { return m; }
    bool MaskNone(Mask m) { return !m; }

    //===================================================================
    // Selection Operations
    //===================================================================

    //---------------------------------------------------------
    // Select
    //---------------------------------------------------------
    Float Select(Mask mask, Float a, Float b)
    {
        return mask ? a : b;
    }

}