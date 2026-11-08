// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Controls/AircraftControlLawEvaluator.h"
#include "Controls/PhysicsControls.h"

/** Private migration adapter. The hardware configuration is copied into the admitted
 * payload for now; reflected law/hardware authoring is separated during roster migration. */
struct FAircraftBuiltInLawConfig
{
    FAircraftControlPhysicsConfig Controls;
    float WingAreaM2=0, WingspanM=0, PositiveStructuralG=0, NegativeStructuralG=0;
};
struct FAircraftBuiltInLawState
{
    FAircraftBuiltInControlState Controller;
    FAircraftTrimOutput Trim;
    FAircraftControlStepResult Result;
    FAircraftControlDiagnostics Diagnostics;
};
/** GT identity selection only. PT dispatch is the immutable evaluator binding. */
FAircraftControlLawBinding GetAircraftBuiltInLawBinding_GameThread(EAircraftControlLaw Law);
/** Builds a native entry from a validated baked aircraft snapshot, without UObject access on PT. */
bool BakeAircraftBuiltInLaw_GameThread(const FAircraftPhysicsConfig& Aircraft,EAircraftControlLaw Law,
    FAircraftControlLawBakedEntry& Entry,FAircraftControlLawBinding& Binding);
/** Trusted access for the private arcade/trim/diagnostic adapter. It checks the actual
 * evaluator pointer as well as descriptor identity; custom providers cannot opt into it. */
bool ReadAircraftBuiltInLawState_Internal(const FAircraftControlLawNativeBinding& Binding,
    const uint8* Bytes,uint32 Size,FAircraftBuiltInLawState& Out);
inline bool ReadAircraftBuiltInLawState_Internal(const FAircraftControlLawBinding& Binding,
    const uint8* Bytes,uint32 Size,FAircraftBuiltInLawState& Out)
{return ReadAircraftBuiltInLawState_Internal(Binding.Native(),Bytes,Size,Out);}

/** GT readback for optional built-in AI adapters; authenticates immutable native binding. */
bool ReadAircraftBuiltInLawConfig_Internal(const FAircraftControlLawBinding& Binding,
    const FAircraftControlLawBakedEntry& Entry,FAircraftBuiltInLawConfig& Out);

static_assert(std::is_trivially_copyable_v<FAircraftBuiltInLawConfig>);
static_assert(std::is_trivially_copyable_v<FAircraftBuiltInLawState>);
static_assert(sizeof(FAircraftBuiltInLawConfig)<=AircraftControlLawLimits::MaxConfigBytes);
static_assert(sizeof(FAircraftBuiltInLawState)<=AircraftControlLawLimits::MaxStateBytes);
