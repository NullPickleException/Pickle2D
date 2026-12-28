
//*****************************************************************************
// Simd.h
//*****************************************************************************

#pragma once

#include <cstdint>

//*****************************************************************************
// Simd
//*****************************************************************************

namespace Simd
{
    //===================================================================
    // Backend
    //===================================================================

    enum class Backend
    {
        SCALAR,
        SSE2,
        AVX2
    };

    //===================================================================
    // Initialization
    //===================================================================

    void Initialize();

    //===================================================================
    // Backend Information
    //===================================================================

    Backend GetBackend();
    uint32_t GetWidth();

    //===================================================================
    // Memory Operations
    //===================================================================

    void CopyFloat(float *output, const float *input, uint32_t count);
    void SetFloat(float *output, float value, uint32_t count);

    void GatherFloat(
        float *output,
        const float *input,
        const uint32_t *indices,
        uint32_t count);

    void ScatterFloat(
        float *output,
        const uint32_t *indices,
        const float *input,
        uint32_t count);

    //===================================================================
    // Arithmetic Operations
    //===================================================================

    void AddFloat(float *output, const float *a, const float *b, uint32_t count);
    void SubFloat(float *output, const float *a, const float *b, uint32_t count);
    void MulFloat(float *output, const float *a, const float *b, uint32_t count);
    void DivFloat(float *output, const float *a, const float *b, uint32_t count);

    void NegFloat(float *output, const float *input, uint32_t count);
    void AbsFloat(float *output, const float *input, uint32_t count);

    void FusedMultiplyAddFloat(
        float *output,
        const float *a,
        const float *b,
        const float *c,
        uint32_t count);

    void FusedMultiplySubFloat(
        float *output,
        const float *a,
        const float *b,
        const float *c,
        uint32_t count);

    //===================================================================
    // Math Operations
    //===================================================================

    void MinFloat(float *output, const float *a, const float *b, uint32_t count);
    void MaxFloat(float *output, const float *a, const float *b, uint32_t count);

    void SqrtFloat(float *output, const float *input, uint32_t count);
    void ReciprocalFloat(float *output, const float *input, uint32_t count);
    void ReciprocalSqrtFloat(float *output, const float *input, uint32_t count);

    //===================================================================
    // Comparison Operations
    //===================================================================

    void CompareEqualFloat(uint8_t *output, const float *a, const float *b, uint32_t count);

    void CompareNotEqualFloat(uint8_t *output, const float *a, const float *b, uint32_t count);

    void CompareGreaterFloat(uint8_t *output, const float *a, const float *b, uint32_t count);

    void CompareGreaterEqualFloat(uint8_t *output, const float *a, const float *b, uint32_t count);

    void CompareLessFloat(uint8_t *output, const float *a, const float *b, uint32_t count);

    void CompareLessEqualFloat(uint8_t *output, const float *a, const float *b, uint32_t count);

    //===================================================================
    // Selection Operations
    //===================================================================

    void SelectFloat(
        float *output,
        const uint8_t *mask,
        const float *a,
        const float *b,
        uint32_t count);
}
