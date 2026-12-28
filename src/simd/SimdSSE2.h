//*****************************************************************************
// SimdSSE2.h
//*****************************************************************************
#include <cstdint>
#include <immintrin.h>

namespace SimdSSE2
{

    constexpr uint32_t WIDTH = 4;

    using Float = __m128;
    using Mask = __m128;

    //===================================================================
    // Memory Operations
    //===================================================================

    Float Load(const float *ptr);
    void Store(float *ptr, Float value);

    Float LoadAligned(const float *ptr);
    void StoreAligned(float *ptr, Float value);

    Float Gather(const float *ptr, const uint32_t *indices);
    void Scatter(float *ptr, const uint32_t *indices, Float value);

    //===================================================================
    // Arithmetic Operations
    //===================================================================

    Float Add(Float a, Float b);
    Float Sub(Float a, Float b);
    Float Mul(Float a, Float b);
    Float Div(Float a, Float b);

    Float Neg(Float f);
    Float Abs(Float f);

    Float FusedMultiplyAdd(Float a, Float b, Float c);
    Float FusedMultiplySub(Float a, Float b, Float c);

    //===================================================================
    // Math Operations
    //===================================================================

    Float Min(Float a, Float b);
    Float Max(Float a, Float b);

    Float Sqrt(Float f);
    Float Reciprocal(Float f);
    Float ReciprocalSqrt(Float f);

    //===================================================================
    // Comparison Operations
    //===================================================================

    Mask CompareEqual(Float a, Float b);
    Mask CompareNotEqual(Float a, Float b);
    Mask CompareGreater(Float a, Float b);
    Mask CompareGreaterEqual(Float a, Float b);
    Mask CompareLess(Float a, Float b);
    Mask CompareLessEqual(Float a, Float b);

    //===================================================================
    // Mask Operations
    //===================================================================

    Mask MaskAnd(Mask a, Mask b);
    Mask MaskOr(Mask a, Mask b);
    Mask MaskXor(Mask a, Mask b);
    Mask MaskNot(Mask m);

    bool MaskAny(Mask m);
    bool MaskAll(Mask m);
    bool MaskNone(Mask m);

    //===================================================================
    // Selection Operations
    //===================================================================

    Float Select(Mask mask, Float a, Float b);

}
