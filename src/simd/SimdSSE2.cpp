
//*****************************************************************************
// SimdSSE2.cpp
//*****************************************************************************
#include "SimdSSE2.h"
#include <immintrin.h>

namespace SimdSSE2
{

    //===================================================================
    // Memory Operations
    //===================================================================

    //---------------------------------------------------------
    // Load & Store
    //---------------------------------------------------------
    Float Load(const float *ptr)
    {
        return _mm_loadu_ps(ptr);
    }

    void Store(float *ptr, Float value)
    {
        _mm_storeu_ps(ptr, value);
    }

    Float LoadAligned(const float *ptr)
    {
        return _mm_load_ps(ptr);
    }

    void StoreAligned(float *ptr, Float value)
    {
        _mm_store_ps(ptr, value);
    }

    //---------------------------------------------------------
    // Gather & Scatter
    //---------------------------------------------------------
    Float Gather(const float *ptr, const uint32_t *indices)
    {
        return _mm_setr_ps(
            ptr[indices[0]],
            ptr[indices[1]],
            ptr[indices[2]],
            ptr[indices[3]]);
    }

    void Scatter(float *ptr, const uint32_t *indices, Float value)
    {
        alignas(16) float lanes[4];
        _mm_store_ps(lanes, value);

        ptr[indices[0]] = lanes[0];
        ptr[indices[1]] = lanes[1];
        ptr[indices[2]] = lanes[2];
        ptr[indices[3]] = lanes[3];
    }

    //===================================================================
    // Arithmetic Operations
    //===================================================================

    //---------------------------------------------------------
    // Basic Arithmetic
    //---------------------------------------------------------
    Float Add(Float a, Float b)
    {
        return _mm_add_ps(a, b);
    }

    Float Sub(Float a, Float b)
    {
        return _mm_sub_ps(a, b);
    }

    Float Mul(Float a, Float b)
    {
        return _mm_mul_ps(a, b);
    }

    Float Div(Float a, Float b)
    {
        return _mm_div_ps(a, b);
    }

    Float Neg(Float f)
    {
        return _mm_sub_ps(_mm_setzero_ps(), f);
    }

    Float Abs(Float f)
    {
        const __m128 signMask = _mm_castsi128_ps(
            _mm_set1_epi32(0x7FFFFFFF));

        return _mm_and_ps(f, signMask);
    }

    //---------------------------------------------------------
    // Fused Operations
    //---------------------------------------------------------
    Float FusedMultiplyAdd(Float a, Float b, Float c)
    {
        return _mm_add_ps(_mm_mul_ps(a, b), c);
    }

    Float FusedMultiplySub(Float a, Float b, Float c)
    {
        return _mm_sub_ps(_mm_mul_ps(a, b), c);
    }

    //===================================================================
    // Math Operations
    //===================================================================

    //---------------------------------------------------------
    // Minimum & Maximum
    //---------------------------------------------------------
    Float Min(Float a, Float b)
    {
        return _mm_min_ps(a, b);
    }

    Float Max(Float a, Float b)
    {
        return _mm_max_ps(a, b);
    }

    //---------------------------------------------------------
    // Square Root & Reciprocal Square Root
    //---------------------------------------------------------
    Float Sqrt(Float f)
    {
        return _mm_sqrt_ps(f);
    }

    Float Reciprocal(Float f)
    {
        return _mm_div_ps(_mm_set1_ps(1.0f), f);
    }

    Float ReciprocalSqrt(Float f)
    {
        return _mm_div_ps(
            _mm_set1_ps(1.0f),
            _mm_sqrt_ps(f));
    }

    //===================================================================
    // Comparison Operations
    //===================================================================

    //---------------------------------------------------------
    // Comparisons
    //---------------------------------------------------------
    Mask CompareEqual(Float a, Float b)
    {
        return _mm_cmpeq_ps(a, b);
    }

    Mask CompareNotEqual(Float a, Float b)
    {
        return _mm_cmpneq_ps(a, b);
    }

    Mask CompareGreater(Float a, Float b)
    {
        return _mm_cmpgt_ps(a, b);
    }

    Mask CompareGreaterEqual(Float a, Float b)
    {
        return _mm_cmpge_ps(a, b);
    }

    Mask CompareLess(Float a, Float b)
    {
        return _mm_cmplt_ps(a, b);
    }

    Mask CompareLessEqual(Float a, Float b)
    {
        return _mm_cmple_ps(a, b);
    }

    //---------------------------------------------------------
    // Mask Operations
    //---------------------------------------------------------
    Mask MaskAnd(Mask a, Mask b)
    {
        return _mm_and_ps(a, b);
    }

    Mask MaskOr(Mask a, Mask b)
    {
        return _mm_or_ps(a, b);
    }

    Mask MaskXor(Mask a, Mask b)
    {
        return _mm_xor_ps(a, b);
    }

    Mask MaskNot(Mask m)
    {
        return _mm_xor_ps(m, _mm_castsi128_ps(
            _mm_set1_epi32(-1)));
    }

    bool MaskAny(Mask m)
    {
        return _mm_movemask_ps(m) != 0;
    }

    bool MaskAll(Mask m)
    {
        return _mm_movemask_ps(m) == 0xF;
    }

    bool MaskNone(Mask m)
    {
        return _mm_movemask_ps(m) == 0;
    }

    //===================================================================
    // Selection Operations
    //===================================================================

    //---------------------------------------------------------
    // Select
    //---------------------------------------------------------
    Float Select(Mask mask, Float a, Float b)
    {
        return _mm_or_ps(
            _mm_and_ps(mask, a),
            _mm_andnot_ps(mask, b));
    }

}
