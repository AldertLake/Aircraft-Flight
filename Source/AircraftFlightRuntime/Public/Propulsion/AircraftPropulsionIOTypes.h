// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "AircraftPropulsionIOTypes.generated.h"

/** Complete, value-owned physical command for one engine slot. */
USTRUCT(BlueprintType)
struct FAircraftEngineInput
{
    GENERATED_BODY()

    /** Signed throttle: positive forward power, negative reverse power, zero idle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (ClampMin = "-1", ClampMax = "1", DisplayName = "Signed Throttle"))
    float Throttle = 0.f;

    /** Fuel-air mixture fraction for piston engines. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Mixture Fraction", ClampMin = "0", ClampMax = "1"))
    float Mixture = 1.f;

    /** Governor RPM request as a fraction of authored rated propeller RPM. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Propeller RPM Demand", ClampMin = "0", ClampMax = "1"))
    float PropellerRPM = 1.f;

    /** Signed manual pitch request mapped to authored forward pitch stops. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Manual Propeller Pitch", ClampMin = "-1", ClampMax = "1"))
    float PropellerPitch = 0.f;

    /** Signed normalized mount-local pitch-vector request. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Thrust Vector Pitch", ClampMin = "-1", ClampMax = "1"))
    float ThrustVectorPitch = 0.f;

    /** Signed normalized mount-local yaw-vector request. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Thrust Vector Yaw", ClampMin = "-1", ClampMax = "1"))
    float ThrustVectorYaw = 0.f;

    /** Requests mechanical cranking subject to authored starter disengagement. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Starter"))
    bool bStarter = false;

    /** Enables ignition when speed and admitted fuel permit combustion. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Ignition"))
    bool bIgnition = false;

    /** Cuts combustion while allowing physical cranking or windmilling. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Fuel Cutoff"))
    bool bCutoff = true;

    /** Continuous augmentor demand subject to core, fuel, nozzle and reverse interlocks. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Augmentation Fraction", ClampMin = "0", ClampMax = "1"))
    float AugmentationFraction = 0.f;

    /** Commands authored feather pitch with priority over reverse. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Engine Control", meta = (DisplayName = "Feather Propeller"))
    bool bFeather = false;

    bool IsDefault() const
    {
        return Throttle == 0.f && Mixture == 1.f && PropellerRPM == 1.f && PropellerPitch == 0.f &&
            ThrustVectorPitch == 0.f && ThrustVectorYaw == 0.f && AugmentationFraction == 0.f &&
            !bStarter && !bIgnition && bCutoff && !bFeather;
    }

    /** Sanitize public/native/network input before crossing the physics boundary. */
    FAircraftEngineInput Sanitized() const
    {
        FAircraftEngineInput Result = *this;
        auto Safe = [](float Value, float Min, float Max, float Fallback)
        {
            return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : Fallback;
        };
        Result.Throttle = Safe(Throttle, -1.f, 1.f, 0.f);
        Result.AugmentationFraction = Safe(AugmentationFraction, 0.f, 1.f, 0.f);
        Result.Mixture = Safe(Mixture, 0.f, 1.f, 1.f);
        Result.PropellerRPM = Safe(PropellerRPM, 0.f, 1.f, 1.f);
        Result.PropellerPitch = Safe(PropellerPitch, -1.f, 1.f, 0.f);
        Result.ThrustVectorPitch = Safe(ThrustVectorPitch, -1.f, 1.f, 0.f);
        Result.ThrustVectorYaw = Safe(ThrustVectorYaw, -1.f, 1.f, 0.f);
        return Result;
    }
};

UENUM(BlueprintType)
enum class EAircraftEngineOperatingState : uint8 { Off, Starting, Running, Windmilling, Flameout, Failed };

UENUM(BlueprintType)
enum class EAircraftAfterburnerState : uint8 { Unavailable, Off, Priming, Lighting, Active, Failed };

UENUM(BlueprintType)
enum class EAircraftReverserState : uint8 { Unavailable, Stowed, InTransit, Deployed };

enum class EAircraftEngineTelemetryField : uint32
{
    Thrust = 1,
    AppliedThrottle = 2,
    N1 = 4,
    N2 = 8,
    FuelFlow = 16,
    EGT = 32,
    TIT = 64,
    Nozzle = 128,
    MAP = 256,
    Propeller = 512,
    Shaft = 1024,
    FuelDemand = 2048,
    Inlet = 4096,
    N3 = 8192,
    Crankshaft = 16384,
    Accessory = 32768,
    OilPressure = 65536,
    Reverser = 131072,
    NozzleTravel = 262144,
    NozzleIndication = 524288,
    NozzleHydraulics = 1048576,
    Augmentation = 2097152,
    NozzleCorrections = 4194304
};

/** Shared engine status bit identities used by propulsion, cockpit outputs and diagnostics. */
enum class EAircraftEngineStatus : uint32
{
    UncalibratedPropwashMixing = 1u << 12,
    None = 0,
    Running = 1u << 0,
    SpoolingUp = 1u << 1,
    SpoolingDown = 1u << 2,
    Reverse = 1u << 3,
    Flameout = 1u << 4,
    Starved = 1u << 5,
    Feathered = 1u << 6,
    Starter = 1u << 7,
    Overtemperature = 1u << 8,
    Seized = 1u << 9,
    Detached = 1u << 10,
    Arcade = 1u << 11
};

USTRUCT(BlueprintType)
struct FAircraftEngineOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") int32 ValidFields = 0;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") EAircraftEngineArchetype EngineType = EAircraftEngineArchetype::Turbofan;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") EAircraftEngineOperatingState OperatingState = EAircraftEngineOperatingState::Off;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") EAircraftAfterburnerState AfterburnerState = EAircraftAfterburnerState::Unavailable;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float N1Percent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float N2Percent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float N3Percent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float CrankshaftRPM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float AccessoryRPM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float OilPressurePsi = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float ReverserDeployPercent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") EAircraftReverserState ReverserState = EAircraftReverserState::Unavailable;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float NetThrustN = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float FuelFlowKgPerSecond = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float ExhaustGasTemperatureC = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float TurbineInletTemperatureC = 0.f;
    /** NozzleThroatPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleThroatPosition")) float NozzleThroatPosition = 0.f;
    /** NozzleExitPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleExitPosition")) float NozzleExitPosition = 0.f;
    /** NozzleThroatTargetPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleThroatTargetPosition")) float NozzleThroatTargetPosition = 0.f;
    /** NozzleExitTargetPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleExitTargetPosition")) float NozzleExitTargetPosition = 0.f;
    /** NozzleThroatAreaM2: m2; check the Nozzle validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleThroatAreaM2")) float NozzleThroatAreaM2 = 0.f;
    /** NozzleExitAreaM2: m2; check the Nozzle validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleExitAreaM2")) float NozzleExitAreaM2 = 0.f;
    /** NozzleIndicationPercent: %; check the NozzleIndication validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleIndicationPercent")) float NozzleIndicationPercent = 0.f;
    /** NozzleHydraulicPressurePsi: psi; check the NozzleHydraulics validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleHydraulicPressurePsi")) float NozzleHydraulicPressurePsi = 0.f;
    /** RequestedAugmentationFraction: fraction; check the Augmentation validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "RequestedAugmentationFraction")) float RequestedAugmentationFraction = 0.f;
    /** AppliedAugmentationFraction: fraction; check the Augmentation validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "AppliedAugmentationFraction")) float AppliedAugmentationFraction = 0.f;
    /** NozzleThrustDelta: delta; check the NozzleCorrections validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleThrustDelta")) float NozzleThrustDelta = 0.f;
    /** NozzleFuelDelta: delta; check the NozzleCorrections validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry", meta = (DisplayName = "NozzleFuelDelta")) float NozzleFuelDelta = 0.f;
    /** bNozzleSupplyAvailable; valid for attached jet nozzle outputs. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") bool bNozzleSupplyAvailable = false;
    /** bNozzleLightoffReady; valid for attached jet nozzle outputs. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") bool bNozzleLightoffReady = false;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float NozzleAreaM2 = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float NozzleAreaPercent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float ManifoldAbsolutePressurePa = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float PropellerRPM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float PropellerBladePitchDegrees = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float ShaftPowerW = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float ShaftTorqueNm = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float AppliedThrottle = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float AfterburnerFuelFlowKgPerSecond = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float RequestedFuelFlowKgPerSecond = 0.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") float InletPressureRecovery = 1.f;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") int32 StatusFlags = 0;
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Telemetry") int32 StateTransitionCounter = 0;
};
