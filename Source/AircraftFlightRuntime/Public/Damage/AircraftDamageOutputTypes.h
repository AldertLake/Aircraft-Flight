// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AircraftDamageOutputTypes.generated.h"

/** Applied physical damage and structural loss only, never optimistic GT requests.
 *  Bit positions are resolved domain indices. */
USTRUCT(BlueprintType)
struct FAircraftDamageOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    bool bValid = false;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int32 SeveredAeroStationMask = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int32 LostControlSurfaceMask = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int32 DetachedEngineMask = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int32 LostFuelTankMask = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int32 LostLandingGearMask = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int64 SimulationEpoch = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int64 ConfigurationRevision = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int64 AcknowledgedSequence = 0;

    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    int64 LossTransitionSequence = 0;

    /** Target-index ordered authoritative severity, bounded by the 76-target snapshot limit. */
    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    TArray<float> AppliedSeverity;

    /** Bit 0 jammed, bit 1 severed. */
    UPROPERTY(BlueprintReadOnly, Category = "Damage")
    TArray<uint8> AppliedStatus;
};
