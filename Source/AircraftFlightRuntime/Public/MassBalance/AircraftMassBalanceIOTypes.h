// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AircraftMassBalanceIOTypes.generated.h"

/** Held fuel-system valve, transfer, crossfeed, and dump switch state. */
USTRUCT(BlueprintType)
struct FAircraftFuelInput
{
    GENERATED_BODY()

    /** Open tank boost pumps / supply valves, bits 0..15. Native unsigned mask. */
    UPROPERTY()
    uint32 TankFeedOpenMask = 0xFFFF;

    /** Active authored tank-to-tank transfer routes, bits 0..31. */
    UPROPERTY()
    uint32 FuelTransferEnabledMask = 0;

    UPROPERTY(BlueprintReadWrite, Category = "Fuel Control")
    bool bCrossfeedOpen = false;

    UPROPERTY(BlueprintReadWrite, Category = "Fuel Control")
    bool bFuelDumping = false;
};

/** Authoritative dynamic mass, fuel inventory, COM, inertia tensor, and gravity telemetry output. */
USTRUCT(BlueprintType)
struct FAircraftMassBalanceOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    int32 ValidFields = 0;

    /** End-of-step mass from the current fuel inventory. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float TotalMassKg = 0.f;

    /** Mass installed on the Chaos particle for this force step. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float SimulatedMassKg = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float FuelMassKg = 0.f;

    /** Per-tank fuel mass in kg in authored tank array order. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    TArray<float> TankFuelKg;

    /** COM installed on the Chaos particle for this force step, in datum metres. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FVector CenterOfMassDatum_m = FVector::ZeroVector;

    /** Chaos particle COM in chassis local centimetres, including the datum offset. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FVector CenterOfMassLocal_cm = FVector::ZeroVector;

    /** Installed principal moments about COM, converted from Chaos kg*cm^2 to kg*m^2. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FVector PrincipalInertia_kgm2 = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FVector InertiaOffDiagonal_kgm2 = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    FQuat PrincipalOrientation = FQuat::Identity;

    /** Effective gravity acceleration magnitude applied during this force step, in m/s^2. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float EffectiveGravity_mps2 = 9.80665f;

    /** Downward gravity load: SimulatedMassKg * EffectiveGravity_mps2, in newtons. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float TotalGravityLoad_N = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float LeakedFuelKg = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    float DetachedFuelKg = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry")
    bool bMassApplicationFault = false;
};
