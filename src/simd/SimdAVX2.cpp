//*****************************************************************************
// SimdAVX2.cpp
//*****************************************************************************

#include "SimdAVX2.h"

#include <cstdint>
#include <immintrin.h>

namespace SimdAVX2
{
    //===================================================================
    // Memory Operations
    //===================================================================

    //---------------------------------------------------------
    // Load & Store
    //---------------------------------------------------------
    Float Load(const float *ptr)
    {
        return _mm256_loadu_ps(ptr);
    }

    void Store(float *ptr, Float value)
    {
        _mm256_storeu_ps(ptr, value);
    }

    Float LoadAligned(const float *ptr)
    {
        return _mm256_load_ps(ptr);
    }

    void StoreAligned(float *ptr, Float value)
    {
        _mm256_store_ps(ptr, value);
    }

    //---------------------------------------------------------
    // Gather & Scatter
    //---------------------------------------------------------
    Float Gather(const float *ptr, const uint32_t *indices)
    {
        const __m256i indexVector = _mm256_loadu_si256(
            reinterpret_cast<const __m256i *>(indices));

        return _mm256_i32gather_ps(ptr, indexVector, sizeof(float));
    }

    void Scatter(float *ptr, const uint32_t *indices, Float value)
    {
        alignas(32) float lanes[8];
        _mm256_store_ps(lanes, value);

        ptr[indices[0]] = lanes[0];
        ptr[indices[1]] = lanes[1];
        ptr[indices[2]] = lanes[2];
        ptr[indices[3]] = lanes[3];
        ptr[indices[4]] = lanes[4];
        ptr[indices[5]] = lanes[5];
        ptr[indices[6]] = lanes[6];
        ptr[indices[7]] = lanes[7];
    }

    //===================================================================
    // Arithmetic Operations
    //===================================================================

    //---------------------------------------------------------
    // Basic Arithmetic
    //---------------------------------------------------------
    Float Add(Float a, Float b)
    {
        return _mm256_add_ps(a, b);
    }

    Float Sub(Float a, Float b)
    {
        return _mm256_sub_ps(a, b);
    }

    Float Mul(Float a, Float b)
    {
        return _mm256_mul_ps(a, b);
    }

    Float Div(Float a, Float b)
    {
        return _mm256_div_ps(a, b);
    }

    Float Neg(Float f)
    {
        return _mm256_sub_ps(_mm256_setzero_ps(), f);
    }

    Float Abs(Float f)
    {
        const __m256 signMask = _mm256_castsi256_ps(
            _mm256_set1_epi32(0x7FFFFFFF));

        return _mm256_and_ps(f, signMask);
    }

    //---------------------------------------------------------
    // Fused Operations
    //---------------------------------------------------------
    Float FusedMultiplyAdd(Float a, Float b, Float c)
    {
        return _mm256_fmadd_ps(a, b, c);
    }

    Float FusedMultiplySub(Float a, Float b, Float c)
    {
        return _mm256_fmsub_ps(a, b, c);
    }

    //===================================================================
    // Math Operations
    //===================================================================

    //---------------------------------------------------------
    // Minimum & Maximum
    //---------------------------------------------------------
    Float Min(Float a, Float b)
    {
        return _mm256_min_ps(a, b);
    }

    Float Max(Float a, Float b)
    {
        return _mm256_max_ps(a, b);
    }

    //---------------------------------------------------------
    // Square Root & Reciprocal Square Root
    //---------------------------------------------------------
    Float Sqrt(Float f)
    {
        return _mm256_sqrt_ps(f);
    }

    Float Reciprocal(Float f)
    {
        return _mm256_div_ps(_mm256_set1_ps(1.0f), f);
    }

    Float ReciprocalSqrt(Float f)
    {
        return _mm256_div_ps(
            _mm256_set1_ps(1.0f),
            _mm256_sqrt_ps(f));
    }

    //===================================================================
    // Comparison Operations
    //===================================================================

    //---------------------------------------------------------
    // Comparisons
    //---------------------------------------------------------
    Mask CompareEqual(Float a, Float b)
    {
        return _mm256_cmp_ps(a, b, _CMP_EQ_OQ);
    }

    Mask CompareNotEqual(Float a, Float b)
    {
        return _mm256_cmp_ps(a, b, _CMP_NEQ_OQ);
    }

    Mask CompareGreater(Float a, Float b)
    {
        return _mm256_cmp_ps(a, b, _CMP_GT_OQ);
    }

    Mask CompareGreaterEqual(Float a, Float b)
    {
        return _mm256_cmp_ps(a, b, _CMP_GE_OQ);
    }

    Mask CompareLess(Float a, Float b)
    {
        return _mm256_cmp_ps(a, b, _CMP_LT_OQ);
    }

    Mask CompareLessEqual(Float a, Float b)
    {
        return _mm256_cmp_ps(a, b, _CMP_LE_OQ);
    }

    //---------------------------------------------------------
    // Mask Operations
    //---------------------------------------------------------
    Mask MaskAnd(Mask a, Mask b)
    {
        return _mm256_and_ps(a, b);
    }

    Mask MaskOr(Mask a, Mask b)
    {
        return _mm256_or_ps(a, b);
    }

    Mask MaskXor(Mask a, Mask b)
    {
        return _mm256_xor_ps(a, b);
    }

    Mask MaskNot(Mask m)
    {
        return _mm256_xor_ps(
            m,
            _mm256_castsi256_ps(_mm256_set1_epi32(-1)));
    }

    bool MaskAny(Mask m)
    {
        return _mm256_movemask_ps(m) != 0;
    }

    bool MaskAll(Mask m)
    {
        return _mm256_movemask_ps(m) == 0xFF;
    }

    bool MaskNone(Mask m)
    {
        return _mm256_movemask_ps(m) == 0;
    }

    //===================================================================
    // Selection Operations
    //===================================================================

    //---------------------------------------------------------
    // Select
    //---------------------------------------------------------
    Float Select(Mask mask, Float a, Float b)
    {
        return _mm256_blendv_ps(b, a, mask);
    }

}
