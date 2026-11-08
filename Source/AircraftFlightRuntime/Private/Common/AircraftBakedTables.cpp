// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Common/AircraftBakedTables.h"
#include "Configuration/AircraftConfigSnapshot.h"

namespace
{
bool Range(uint32 Offset, uint32 Count, uint32 Size)
{
    return Offset <= Size && Count <= Size - Offset;
}
bool Unit(EAircraftTableUnits U) { return uint8(U) <= uint8(EAircraftTableUnits::SquareMetres); }
bool Axis(const FAircraftCurveTablePoolPhysics& P, uint32 Offset, uint32 Count)
{
    if (Count < 2 || !Range(Offset, Count, P.SampleCount)) return false;
    for (uint32 I = 1; I < Count; ++I)
        if (!(P.Samples[Offset + I] > P.Samples[Offset + I - 1])) return false;
    return true;
}
bool CurveEqual(const FAircraftCurvePhysics& A, const FAircraftCurvePhysics& B)
{
    return A.SampleOffset == B.SampleOffset && A.AxisOffset == B.AxisOffset &&
        A.RegionModeOffset == B.RegionModeOffset && A.bPiecewise == B.bPiecewise &&
        A.SampleCount == B.SampleCount && A.XMin == B.XMin && A.XMax == B.XMax &&
        A.InvXStep == B.InvXStep && A.MaxMeasuredError == B.MaxMeasuredError &&
        A.PreSlope == B.PreSlope && A.PostSlope == B.PostSlope &&
        A.PreExtrapolation == B.PreExtrapolation && A.PostExtrapolation == B.PostExtrapolation &&
        A.InputUnits == B.InputUnits && A.OutputUnits == B.OutputUnits && A.Interpolation == B.Interpolation;
}
bool TableEqual(const FAircraftTablePhysics& A, const FAircraftTablePhysics& B)
{
    if (A.SampleOffset != B.SampleOffset || A.Dimensions != B.Dimensions ||
        A.OutputUnits != B.OutputUnits || A.Interpolation != B.Interpolation ||
        A.Extrapolation != B.Extrapolation) return false;
    for (uint8 I = 0; I < A.Dimensions; ++I)
        if (A.AxisOffsets[I] != B.AxisOffsets[I] || A.AxisCounts[I] != B.AxisCounts[I] ||
            A.AxisUnits[I] != B.AxisUnits[I]) return false;
    return true;
}
}

bool ValidateAircraftCurveTablePool(const FAircraftCurveTablePoolPhysics& P)
{
    if (P.CurveCount > AircraftTableLimits::MaxCurves || P.TableCount > AircraftTableLimits::MaxTables ||
        P.SampleCount > AircraftTableLimits::MaxTableSamples) return false;
    for (uint32 I = 0; I < P.SampleCount; ++I) if (!FMath::IsFinite(P.Samples[I])) return false;
    for (uint16 I = 0; I < P.CurveCount; ++I)
    {
        const auto& C = P.Curves[I];
        if (!C.SampleCount || !Range(C.SampleOffset, C.SampleCount, P.SampleCount) ||
            !FMath::IsFinite(C.XMin) || !FMath::IsFinite(C.XMax) || C.XMax < C.XMin ||
            !FMath::IsFinite(C.InvXStep) || !FMath::IsFinite(C.PreSlope) || !FMath::IsFinite(C.PostSlope) ||
            !FMath::IsFinite(C.MaxMeasuredError) || C.MaxMeasuredError < 0 ||
            !Unit(C.InputUnits) || !Unit(C.OutputUnits) || C.Interpolation != EAircraftInterpolation::Linear ||
            uint8(C.PreExtrapolation) > uint8(EAircraftExtrapolation::Oscillate) ||
            uint8(C.PostExtrapolation) > uint8(EAircraftExtrapolation::Oscillate)) return false;
        if (C.SampleCount == 1) continue;
        if (!(C.XMax > C.XMin) || !FMath::IsFinite(C.XMax - C.XMin)) return false;
        if (C.bPiecewise)
        {
            if (!Axis(P, C.AxisOffset, C.SampleCount) || !Range(C.RegionModeOffset, C.SampleCount, P.SampleCount) ||
                P.Samples[C.AxisOffset] != C.XMin || P.Samples[C.AxisOffset + C.SampleCount - 1] != C.XMax) return false;
            for (uint32 J = 0; J < C.SampleCount; ++J)
                if (P.Samples[C.RegionModeOffset + J] != 0 && P.Samples[C.RegionModeOffset + J] != 1) return false;
        }
        else if (!(C.InvXStep > 0)) return false;
    }
    for (uint16 I = 0; I < P.TableCount; ++I)
    {
        const auto& T = P.Tables[I];
        if (T.Dimensions < 1 || T.Dimensions > 3 || !Unit(T.OutputUnits) ||
            uint8(T.Interpolation) != T.Dimensions - 1 ||
            (T.Extrapolation != EAircraftExtrapolation::Constant && T.Extrapolation != EAircraftExtrapolation::Linear)) return false;
        uint64 Count = 1;
        for (uint8 J = 0; J < T.Dimensions; ++J)
        {
            if (!Unit(T.AxisUnits[J]) || !Axis(P, T.AxisOffsets[J], T.AxisCounts[J])) return false;
            Count *= T.AxisCounts[J];
            if (Count > P.SampleCount) return false;
        }
        if (!Range(T.SampleOffset, uint32(Count), P.SampleCount)) return false;
    }
    return true;
}

bool AircraftCurveTablePoolsMatch(const FAircraftCurveTablePoolPhysics& A, const FAircraftCurveTablePoolPhysics& B)
{
    if (!ValidateAircraftCurveTablePool(A) || !ValidateAircraftCurveTablePool(B) ||
        A.CurveCount != B.CurveCount || A.TableCount != B.TableCount || A.SampleCount != B.SampleCount) return false;
    for (uint16 I = 0; I < A.CurveCount; ++I) if (!CurveEqual(A.Curves[I], B.Curves[I])) return false;
    for (uint16 I = 0; I < A.TableCount; ++I) if (!TableEqual(A.Tables[I], B.Tables[I])) return false;
    return FMemory::Memcmp(A.Samples, B.Samples, A.SampleCount * sizeof(float)) == 0;
}

float EvaluateAircraftCurve(const FAircraftCurveTablePoolPhysics& P, FAircraftCurveHandle H, float X, float Fallback)
{
    const float Value = EvaluateCurve_Internal(P, H, X, Fallback);
    return FMath::IsFinite(Value) ? Value : Fallback;
}
float EvaluateAircraftTable(const FAircraftCurveTablePoolPhysics& P, FAircraftTableHandle H, const FVector& X, float Fallback)
{
    return EvaluateTable_Internal(P, H, X, Fallback);
}
