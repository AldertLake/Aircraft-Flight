// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Common/AircraftTableTypes.h"
#include <type_traits>

namespace AircraftTableLimits
{
    inline constexpr uint32 MaxCurves = 256, MaxTables = 256, MaxTableSamples = 32768;
}

/** Bounded, value-owned curve/table storage shared by flight and native control providers.
 * Handles are local to one installed snapshot; never retain a borrowed pool across calls. */
struct FAircraftCurveHandle { uint16 Index=MAX_uint16; bool IsValid() const { return Index!=MAX_uint16; } };
struct FAircraftTableHandle { uint16 Index=MAX_uint16; };
struct FAircraftCurvePhysics
{
    uint32 SampleOffset=0, AxisOffset=0, RegionModeOffset=0;
    bool bPiecewise=false;
    uint16 SampleCount=0;
    float XMin=0, XMax=0, InvXStep=0, MaxMeasuredError=0;
    float PreSlope=0, PostSlope=0;
    EAircraftExtrapolation PreExtrapolation=EAircraftExtrapolation::Constant, PostExtrapolation=EAircraftExtrapolation::Constant;
    EAircraftTableUnits InputUnits=EAircraftTableUnits::Dimensionless, OutputUnits=EAircraftTableUnits::Dimensionless;
    EAircraftInterpolation Interpolation=EAircraftInterpolation::Linear;
};
struct FAircraftTablePhysics
{
    uint32 SampleOffset=0, AxisOffsets[3]={};
    uint16 AxisCounts[3]={};
    uint8 Dimensions=0;
    EAircraftTableUnits AxisUnits[3]={}, OutputUnits=EAircraftTableUnits::Dimensionless;
    EAircraftInterpolation Interpolation=EAircraftInterpolation::Bilinear;
    EAircraftExtrapolation Extrapolation=EAircraftExtrapolation::Constant;
};
struct FAircraftCurveTablePoolPhysics
{
    uint16 CurveCount=0, TableCount=0;
    uint32 SampleCount=0;
    FAircraftCurvePhysics Curves[AircraftTableLimits::MaxCurves];
    FAircraftTablePhysics Tables[AircraftTableLimits::MaxTables];
    float Samples[AircraftTableLimits::MaxTableSamples]={};
};

struct FRuntimeFloatCurve;
/** GT-only append operations. Bake into a candidate pool and publish only on success. */
AIRCRAFTFLIGHTRUNTIME_API bool BakeAircraftCurve_GameThread(const FRuntimeFloatCurve& Curve,
    FAircraftCurveTablePoolPhysics& Pool, FAircraftCurveHandle& OutHandle, FText& OutError,
    EAircraftTableUnits InputUnits = EAircraftTableUnits::Dimensionless,
    EAircraftTableUnits OutputUnits = EAircraftTableUnits::Dimensionless, float Tolerance = .001f);
AIRCRAFTFLIGHTRUNTIME_API bool BakeAircraftTable_GameThread(const FAircraftRegularTable& Source,
    FAircraftCurveTablePoolPhysics& Pool, FAircraftTableHandle& OutHandle, FText& OutError);

/** Pure bounded PT services. Coordinates use the units declared by the authoring data.
 * Invalid handles/coordinates return the supplied fallback. No UObject access or allocation. */
AIRCRAFTFLIGHTRUNTIME_API float EvaluateAircraftCurve(const FAircraftCurveTablePoolPhysics& Pool,
    FAircraftCurveHandle Handle, float X, float Fallback);
AIRCRAFTFLIGHTRUNTIME_API float EvaluateAircraftTable(const FAircraftCurveTablePoolPhysics& Pool,
    FAircraftTableHandle Handle, const FVector& Coordinates, float Fallback);
/** Full bounded validation for admission, not a per-evaluation scan. */
AIRCRAFTFLIGHTRUNTIME_API bool ValidateAircraftCurveTablePool(const FAircraftCurveTablePoolPhysics& Pool);
/** Compares active descriptors and samples, ignoring padding and unused capacity. */
AIRCRAFTFLIGHTRUNTIME_API bool AircraftCurveTablePoolsMatch(
    const FAircraftCurveTablePoolPhysics& A, const FAircraftCurveTablePoolPhysics& B);

static_assert(std::is_trivially_copyable_v<FAircraftCurveTablePoolPhysics>);
static_assert(sizeof(FAircraftCurveTablePoolPhysics) <= 160 * 1024);
