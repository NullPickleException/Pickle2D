
//*****************************************************************************
// Simd.cpp
//*****************************************************************************

#include "Simd.h"

#include "SimdScalar.h"
#include "SimdSSE2.h"
#include "SimdAVX2.h"

#include <algorithm>
#include <cstring>
#include <cstdint>

#if defined(_MSC_VER)
#include <intrin.h>
#elif defined(__GNUC__) || defined(__clang__)
#include <cpuid.h>
#endif

namespace Simd
{
    //===================================================================
    // Backend State
    //===================================================================

    namespace
    {
        Backend activeBackend = Backend::SCALAR;
    }

    //===================================================================
    // CPU Feature Detection
    //===================================================================

    namespace
    {
        bool SupportsAVX2()
        {
#if defined(_MSC_VER)

            int registers[4];

            __cpuid(registers, 1);

            const bool hasFMA = (registers[2] & (1 << 12)) != 0;
            const bool hasOSXSAVE = (registers[2] & (1 << 27)) != 0;
            const bool hasAVX = (registers[2] & (1 << 28)) != 0;

            if (!hasFMA || !hasOSXSAVE || !hasAVX)
                return false;

            const uint64_t xcr0 = _xgetbv(0);

            if ((xcr0 & 0x6) != 0x6)
                return false;

            __cpuidex(registers, 7, 0);

            return (registers[1] & (1 << 5)) != 0;

#elif defined(__GNUC__) || defined(__clang__)

            unsigned int eax, ebx, ecx, edx;

            if (!__get_cpuid(1, &eax, &ebx, &ecx, &edx))
                return false;

            const bool hasFMA = (ecx & bit_FMA) != 0;
            const bool hasOSXSAVE = (ecx & bit_OSXSAVE) != 0;
            const bool hasAVX = (ecx & bit_AVX) != 0;

            if (!hasFMA || !hasOSXSAVE || !hasAVX)
                return false;

            unsigned int xcr0Low;
            unsigned int xcr0High;

            __asm__ volatile(
                "xgetbv"
                : "=a"(xcr0Low), "=d"(xcr0High)
                : "c"(0));

            const uint64_t xcr0 =
                (static_cast<uint64_t>(xcr0High) << 32) | xcr0Low;

            if ((xcr0 & 0x6) != 0x6)
                return false;

            if (!__get_cpuid_count(7, 0, &eax, &ebx, &ecx, &edx))
                return false;

            return (ebx & (1u << 5)) != 0;

#else

            return false;

#endif
        }

        bool SupportsSSE2()
        {
#if defined(_M_X64) || defined(__x86_64__)

            return true;

#elif defined(_M_IX86)

            int registers[4];
            __cpuid(registers, 1);

            return (registers[3] & (1 << 26)) != 0;

#elif defined(__i386__)

            unsigned int eax, ebx, ecx, edx;

            if (!__get_cpuid(1, &eax, &ebx, &ecx, &edx))
                return false;

            return (edx & bit_SSE2) != 0;

#else

            return false;

#endif
        }
    }

    //===================================================================
    // Internal SIMD Helpers
    //===================================================================

    namespace
    {
        //---------------------------------------------------------
        // Binary Operations
        //---------------------------------------------------------

        template <typename ScalarOperation, typename SSEOperation, typename AVXOperation>
        void ApplyBinary(
            float *output,
            const float *a,
            const float *b,
            uint32_t count,
            ScalarOperation scalarOperation,
            SSEOperation sseOperation,
            AVXOperation avxOperation)
        {
            uint32_t i = 0;

            if (activeBackend == Backend::AVX2)
            {
                for (; i + 8 <= count; i += 8)
                {
                    const auto va = SimdAVX2::Load(a + i);
                    const auto vb = SimdAVX2::Load(b + i);

                    SimdAVX2::Store(
                        output + i,
                        avxOperation(va, vb));
                }
            }
            else if (activeBackend == Backend::SSE2)
            {
                for (; i + 4 <= count; i += 4)
                {
                    const auto va = SimdSSE2::Load(a + i);
                    const auto vb = SimdSSE2::Load(b + i);

                    SimdSSE2::Store(
                        output + i,
                        sseOperation(va, vb));
                }
            }

            for (; i < count; ++i)
                output[i] = scalarOperation(a[i], b[i]);
        }

        //---------------------------------------------------------
        // Unary Operations
        //---------------------------------------------------------

        template <typename ScalarOperation, typename SSEOperation, typename AVXOperation>
        void ApplyUnary(
            float *output,
            const float *input,
            uint32_t count,
            ScalarOperation scalarOperation,
            SSEOperation sseOperation,
            AVXOperation avxOperation)
        {
            uint32_t i = 0;

            if (activeBackend == Backend::AVX2)
            {
                for (; i + 8 <= count; i += 8)
                {
                    const auto value = SimdAVX2::Load(input + i);

                    SimdAVX2::Store(
                        output + i,
                        avxOperation(value));
                }
            }
            else if (activeBackend == Backend::SSE2)
            {
                for (; i + 4 <= count; i += 4)
                {
                    const auto value = SimdSSE2::Load(input + i);

                    SimdSSE2::Store(
                        output + i,
                        sseOperation(value));
                }
            }

            for (; i < count; ++i)
                output[i] = scalarOperation(input[i]);
        }

        //---------------------------------------------------------
        // Ternary Operations
        //---------------------------------------------------------

        template <
            typename ScalarOperation,
            typename SSEOperation,
            typename AVXOperation>
        void ApplyTernary(
            float *output,
            const float *a,
            const float *b,
            const float *c,
            uint32_t count,
            ScalarOperation scalarOperation,
            SSEOperation sseOperation,
            AVXOperation avxOperation)
        {
            uint32_t i = 0;

            if (activeBackend == Backend::AVX2)
            {
                for (; i + 8 <= count; i += 8)
                {
                    const auto va = SimdAVX2::Load(a + i);
                    const auto vb = SimdAVX2::Load(b + i);
                    const auto vc = SimdAVX2::Load(c + i);

                    SimdAVX2::Store(
                        output + i,
                        avxOperation(va, vb, vc));
                }
            }
            else if (activeBackend == Backend::SSE2)
            {
                for (; i + 4 <= count; i += 4)
                {
                    const auto va = SimdSSE2::Load(a + i);
                    const auto vb = SimdSSE2::Load(b + i);
                    const auto vc = SimdSSE2::Load(c + i);

                    SimdSSE2::Store(
                        output + i,
                        sseOperation(va, vb, vc));
                }
            }

            for (; i < count; ++i)
                output[i] = scalarOperation(a[i], b[i], c[i]);
        }

        //---------------------------------------------------------
        // Comparison Operations
        //---------------------------------------------------------

        template <
            typename ScalarOperation,
            typename SSEOperation,
            typename AVXOperation>
        void ApplyComparison(
            uint8_t *output,
            const float *a,
            const float *b,
            uint32_t count,
            ScalarOperation scalarOperation,
            SSEOperation sseOperation,
            AVXOperation avxOperation)
        {
            uint32_t i = 0;

            alignas(32) float lanes[8];

            if (activeBackend == Backend::AVX2)
            {
                for (; i + 8 <= count; i += 8)
                {
                    const auto va = SimdAVX2::Load(a + i);
                    const auto vb = SimdAVX2::Load(b + i);

                    const auto mask = avxOperation(va, vb);

                    SimdAVX2::Store(lanes, mask);

                    for (uint32_t j = 0; j < 8; ++j)
                        output[i + j] = lanes[j] != 0.0f;
                }
            }
            else if (activeBackend == Backend::SSE2)
            {
                for (; i + 4 <= count; i += 4)
                {
                    const auto va = SimdSSE2::Load(a + i);
                    const auto vb = SimdSSE2::Load(b + i);

                    const auto mask = sseOperation(va, vb);

                    SimdSSE2::Store(lanes, mask);

                    for (uint32_t j = 0; j < 4; ++j)
                        output[i + j] = lanes[j] != 0.0f;
                }
            }

            for (; i < count; ++i)
                output[i] = scalarOperation(a[i], b[i]);
        }
    }

    //===================================================================
    // Initialization
    //===================================================================

    void Initialize()
    {
        activeBackend = Backend::SCALAR;

        if (SupportsAVX2())
        {
            activeBackend = Backend::AVX2;
        }
        else if (SupportsSSE2())
        {
            activeBackend = Backend::SSE2;
        }
    }

    //===================================================================
    // Backend Information
    //===================================================================

    Backend GetBackend()
    {
        return activeBackend;
    }

    uint32_t GetWidth()
    {
        switch (activeBackend)
        {
        case Backend::AVX2:
            return SimdAVX2::WIDTH;

        case Backend::SSE2:
            return SimdSSE2::WIDTH;

        default:
            return SimdScalar::WIDTH;
        }
    }

    //===================================================================
    // Memory Operations
    //===================================================================

    //---------------------------------------------------------
    // Copy
    //---------------------------------------------------------

    void CopyFloat(
        float *output,
        const float *input,
        uint32_t count)
    {
        std::memmove(output, input, count * sizeof(float));
    }

    //---------------------------------------------------------
    // Set
    //---------------------------------------------------------

    void SetFloat(
        float *output,
        float value,
        uint32_t count)
    {
        for (uint32_t i = 0; i < count; ++i)
            output[i] = value;
    }

    //---------------------------------------------------------
    // Gather
    //---------------------------------------------------------

    void GatherFloat(
        float *output,
        const float *input,
        const uint32_t *indices,
        uint32_t count)
    {
        uint32_t i = 0;

        if (activeBackend == Backend::AVX2)
        {
            for (; i + 8 <= count; i += 8)
            {
                const auto values =
                    SimdAVX2::Gather(input, indices + i);

                SimdAVX2::Store(output + i, values);
            }
        }
        else if (activeBackend == Backend::SSE2)
        {
            for (; i + 4 <= count; i += 4)
            {
                const auto values =
                    SimdSSE2::Gather(input, indices + i);

                SimdSSE2::Store(output + i, values);
            }
        }

        for (; i < count; ++i)
            output[i] = SimdScalar::Gather(input, indices + i);
    }

    //---------------------------------------------------------
    // Scatter
    //---------------------------------------------------------

    void ScatterFloat(
        float *output,
        const uint32_t *indices,
        const float *input,
        uint32_t count)
    {
        uint32_t i = 0;

        if (activeBackend == Backend::AVX2)
        {
            for (; i + 8 <= count; i += 8)
            {
                const auto values = SimdAVX2::Load(input + i);

                SimdAVX2::Scatter(output, indices + i, values);
            }
        }
        else if (activeBackend == Backend::SSE2)
        {
            for (; i + 4 <= count; i += 4)
            {
                const auto values = SimdSSE2::Load(input + i);

                SimdSSE2::Scatter(output, indices + i, values);
            }
        }

        for (; i < count; ++i)
            SimdScalar::Scatter(output, indices + i, input[i]);
    }

    //===================================================================
    // Arithmetic Operations
    //===================================================================

    //---------------------------------------------------------
    // Basic Arithmetic
    //---------------------------------------------------------

    void AddFloat(
        float *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyBinary(
            output, a, b, count,
            SimdScalar::Add,
            SimdSSE2::Add,
            SimdAVX2::Add);
    }

    void SubFloat(
        float *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyBinary(
            output, a, b, count,
            SimdScalar::Sub,
            SimdSSE2::Sub,
            SimdAVX2::Sub);
    }

    void MulFloat(
        float *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyBinary(
            output, a, b, count,
            SimdScalar::Mul,
            SimdSSE2::Mul,
            SimdAVX2::Mul);
    }

    void DivFloat(
        float *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyBinary(
            output, a, b, count,
            SimdScalar::Div,
            SimdSSE2::Div,
            SimdAVX2::Div);
    }

    //---------------------------------------------------------
    // Unary Arithmetic
    //---------------------------------------------------------

    void NegFloat(
        float *output,
        const float *input,
        uint32_t count)
    {
        ApplyUnary(
            output, input, count,
            SimdScalar::Neg,
            SimdSSE2::Neg,
            SimdAVX2::Neg);
    }

    void AbsFloat(
        float *output,
        const float *input,
        uint32_t count)
    {
        ApplyUnary(
            output, input, count,
            SimdScalar::Abs,
            SimdSSE2::Abs,
            SimdAVX2::Abs);
    }

    //---------------------------------------------------------
    // Fused Operations
    //---------------------------------------------------------

    void FusedMultiplyAddFloat(
        float *output,
        const float *a,
        const float *b,
        const float *c,
        uint32_t count)
    {
        ApplyTernary(
            output, a, b, c, count,
            SimdScalar::FusedMultiplyAdd,
            SimdSSE2::FusedMultiplyAdd,
            SimdAVX2::FusedMultiplyAdd);
    }

    void FusedMultiplySubFloat(
        float *output,
        const float *a,
        const float *b,
        const float *c,
        uint32_t count)
    {
        ApplyTernary(
            output, a, b, c, count,
            SimdScalar::FusedMultiplySub,
            SimdSSE2::FusedMultiplySub,
            SimdAVX2::FusedMultiplySub);
    }

    //===================================================================
    // Math Operations
    //===================================================================

    //---------------------------------------------------------
    // Minimum & Maximum
    //---------------------------------------------------------

    void MinFloat(
        float *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyBinary(
            output, a, b, count,
            SimdScalar::Min,
            SimdSSE2::Min,
            SimdAVX2::Min);
    }

    void MaxFloat(
        float *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyBinary(
            output, a, b, count,
            SimdScalar::Max,
            SimdSSE2::Max,
            SimdAVX2::Max);
    }

    //---------------------------------------------------------
    // Square Root & Reciprocal
    //---------------------------------------------------------

    void SqrtFloat(
        float *output,
        const float *input,
        uint32_t count)
    {
        ApplyUnary(
            output, input, count,
            SimdScalar::Sqrt,
            SimdSSE2::Sqrt,
            SimdAVX2::Sqrt);
    }

    void ReciprocalFloat(
        float *output,
        const float *input,
        uint32_t count)
    {
        ApplyUnary(
            output, input, count,
            SimdScalar::Reciprocal,
            SimdSSE2::Reciprocal,
            SimdAVX2::Reciprocal);
    }

    void ReciprocalSqrtFloat(
        float *output,
        const float *input,
        uint32_t count)
    {
        ApplyUnary(
            output, input, count,
            SimdScalar::ReciprocalSqrt,
            SimdSSE2::ReciprocalSqrt,
            SimdAVX2::ReciprocalSqrt);
    }

    //===================================================================
    // Comparison Operations
    //===================================================================

    void CompareEqualFloat(
        uint8_t *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyComparison(
            output, a, b, count,
            SimdScalar::CompareEqual,
            SimdSSE2::CompareEqual,
            SimdAVX2::CompareEqual);
    }

    void CompareNotEqualFloat(
        uint8_t *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyComparison(
            output, a, b, count,
            SimdScalar::CompareNotEqual,
            SimdSSE2::CompareNotEqual,
            SimdAVX2::CompareNotEqual);
    }

    void CompareGreaterFloat(
        uint8_t *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyComparison(
            output, a, b, count,
            SimdScalar::CompareGreater,
            SimdSSE2::CompareGreater,
            SimdAVX2::CompareGreater);
    }

    void CompareGreaterEqualFloat(
        uint8_t *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyComparison(
            output, a, b, count,
            SimdScalar::CompareGreaterEqual,
            SimdSSE2::CompareGreaterEqual,
            SimdAVX2::CompareGreaterEqual);
    }

    void CompareLessFloat(
        uint8_t *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyComparison(
            output, a, b, count,
            SimdScalar::CompareLess,
            SimdSSE2::CompareLess,
            SimdAVX2::CompareLess);
    }

    void CompareLessEqualFloat(
        uint8_t *output,
        const float *a,
        const float *b,
        uint32_t count)
    {
        ApplyComparison(
            output, a, b, count,
            SimdScalar::CompareLessEqual,
            SimdSSE2::CompareLessEqual,
            SimdAVX2::CompareLessEqual);
    }

    //===================================================================
    // Selection Operations
    //===================================================================

    void SelectFloat(
        float *output,
        const uint8_t *mask,
        const float *a,
        const float *b,
        uint32_t count)
    {
        uint32_t i = 0;

        alignas(32) float maskValues[8]{};
        alignas(32) float zeroValues[8]{};

        if (activeBackend == Backend::AVX2)
        {
            const auto zero = SimdAVX2::Load(zeroValues);

            for (; i + 8 <= count; i += 8)
            {
                for (uint32_t j = 0; j < 8; ++j)
                    maskValues[j] = mask[i + j] != 0 ? 1.0f : 0.0f;

                const auto maskVector = SimdAVX2::Load(maskValues);
                const auto condition =
                    SimdAVX2::CompareNotEqual(maskVector, zero);

                const auto va = SimdAVX2::Load(a + i);
                const auto vb = SimdAVX2::Load(b + i);

                SimdAVX2::Store(
                    output + i,
                    SimdAVX2::Select(condition, va, vb));
            }
        }
        else if (activeBackend == Backend::SSE2)
        {
            const auto zero = SimdSSE2::Load(zeroValues);

            for (; i + 4 <= count; i += 4)
            {
                for (uint32_t j = 0; j < 4; ++j)
                    maskValues[j] = mask[i + j] != 0 ? 1.0f : 0.0f;

                const auto maskVector = SimdSSE2::Load(maskValues);
                const auto condition =
                    SimdSSE2::CompareNotEqual(maskVector, zero);

                const auto va = SimdSSE2::Load(a + i);
                const auto vb = SimdSSE2::Load(b + i);

                SimdSSE2::Store(
                    output + i,
                    SimdSSE2::Select(condition, va, vb));
            }
        }

        for (; i < count; ++i)
            output[i] = mask[i] != 0 ? a[i] : b[i];
    }
}
