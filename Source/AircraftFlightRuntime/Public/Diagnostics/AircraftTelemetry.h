// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "Controls/AircraftTrimTypes.h"
#include "AircraftTelemetry.generated.h"
USTRUCT(BlueprintType)
struct FAircraftOverspeedOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Safety") EAircraftVNEAirspeedBasis AirspeedBasis=EAircraftVNEAirspeedBasis::TAS;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Safety") float SelectedAirspeedMps=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Safety") float LimitRatio=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Safety") float BuffetAmplitude=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Safety") bool bOverspeed=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Safety") bool bDamageThresholdExceeded=false;
};
/** Local-only per-force-step scene-query counters; omitted from network serialization. */
USTRUCT(BlueprintType)
struct FAircraftSurfaceQueryDiagnostics
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 COMRaycasts=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 StationRaycasts=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 BroadphasePasses=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 BroadphaseSkips=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 CacheReuses=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 CollisionSamples=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 OceanSamples=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 CandidateOverflows=0;
};
UENUM(BlueprintType)
enum class EAircraftEngineOperatingState : uint8 { Off, Starting, Running, Windmilling, Flameout, Failed };
UENUM(BlueprintType)
enum class EAircraftAfterburnerState : uint8 { Unavailable, Off, Priming, Lighting, Active, Failed };
UENUM(BlueprintType)
enum class EAircraftReverserState : uint8 { Unavailable, Stowed, InTransit, Deployed };
enum class EAircraftEngineTelemetryField : uint32 { Thrust=1, AppliedThrottle=2, N1=4, N2=8, FuelFlow=16, EGT=32, TIT=64, Nozzle=128, MAP=256, Propeller=512, Shaft=1024, FuelDemand=2048, Inlet=4096, N3=8192, Crankshaft=16384, Accessory=32768, OilPressure=65536, Reverser=131072, NozzleTravel=262144, NozzleIndication=524288, NozzleHydraulics=1048576, Augmentation=2097152, NozzleCorrections=4194304 };
/** Shared engine status bit identities used by propulsion, cockpit outputs and diagnostics. */
enum class EAircraftEngineStatus : uint32
{
    UncalibratedPropwashMixing=1u<<12,
    None=0, Running=1u<<0, SpoolingUp=1u<<1, SpoolingDown=1u<<2, Reverse=1u<<3,
    Flameout=1u<<4, Starved=1u<<5, Feathered=1u<<6, Starter=1u<<7,
    Overtemperature=1u<<8, Seized=1u<<9, Detached=1u<<10, Arcade=1u<<11
};
enum class EAircraftSurfaceTelemetryField : uint32 { Desired=1, Achieved=2, HingeMoment=4, Authority=8, Status=16 };
enum class EAircraftSurfaceStatus : uint32 { None=0, PositionLimited=1, RateLimited=2, BlowbackLimited=4, Damaged=8, Jammed=16, Lost=32, ParentSuppressed=64 };
enum class EAircraftControlStatus : uint32 { None=0, AlphaProtection=1, GLimited=2, GroundMode=4, AllocationFault=8, LawChangeRejected=16, AlphaFloor=32, Autothrottle=64, TAC=128, ScheduleLimited=256, GroundTransition=512 };
USTRUCT(BlueprintType)
struct FAircraftEngineOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 ValidFields = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") EAircraftEngineArchetype EngineType = EAircraftEngineArchetype::Turbofan;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") EAircraftEngineOperatingState OperatingState = EAircraftEngineOperatingState::Off;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") EAircraftAfterburnerState AfterburnerState = EAircraftAfterburnerState::Unavailable;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float N1Percent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float N2Percent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float N3Percent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float CrankshaftRPM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float AccessoryRPM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float OilPressurePsi = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float ReverserDeployPercent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") EAircraftReverserState ReverserState = EAircraftReverserState::Unavailable;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float NetThrustN = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float FuelFlowKgPerSecond = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float ExhaustGasTemperatureC = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float TurbineInletTemperatureC = 0.f;
    /** NozzleThroatPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleThroatPosition")) float NozzleThroatPosition=0.f;
    /** NozzleExitPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleExitPosition")) float NozzleExitPosition=0.f;
    /** NozzleThroatTargetPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleThroatTargetPosition")) float NozzleThroatTargetPosition=0.f;
    /** NozzleExitTargetPosition: fraction; check the NozzleTravel validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleExitTargetPosition")) float NozzleExitTargetPosition=0.f;
    /** NozzleThroatAreaM2: m2; check the Nozzle validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleThroatAreaM2")) float NozzleThroatAreaM2=0.f;
    /** NozzleExitAreaM2: m2; check the Nozzle validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleExitAreaM2")) float NozzleExitAreaM2=0.f;
    /** NozzleIndicationPercent: %; check the NozzleIndication validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleIndicationPercent")) float NozzleIndicationPercent=0.f;
    /** NozzleHydraulicPressurePsi: psi; check the NozzleHydraulics validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleHydraulicPressurePsi")) float NozzleHydraulicPressurePsi=0.f;
    /** RequestedAugmentationFraction: fraction; check the Augmentation validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="RequestedAugmentationFraction")) float RequestedAugmentationFraction=0.f;
    /** AppliedAugmentationFraction: fraction; check the Augmentation validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="AppliedAugmentationFraction")) float AppliedAugmentationFraction=0.f;
    /** NozzleThrustDelta: delta; check the NozzleCorrections validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleThrustDelta")) float NozzleThrustDelta=0.f;
    /** NozzleFuelDelta: delta; check the NozzleCorrections validity bit before consuming. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry", meta=(DisplayName="NozzleFuelDelta")) float NozzleFuelDelta=0.f;
    /** bNozzleSupplyAvailable; valid for attached jet nozzle outputs. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") bool bNozzleSupplyAvailable=false;
    /** bNozzleLightoffReady; valid for attached jet nozzle outputs. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") bool bNozzleLightoffReady=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float NozzleAreaM2 = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float NozzleAreaPercent = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float ManifoldAbsolutePressurePa = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float PropellerRPM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float PropellerBladePitchDegrees = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float ShaftPowerW = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float ShaftTorqueNm = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float AppliedThrottle = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float AfterburnerFuelFlowKgPerSecond = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float RequestedFuelFlowKgPerSecond = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float InletPressureRecovery = 1.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 StatusFlags = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 StateTransitionCounter = 0;
};
USTRUCT(BlueprintType)
struct FAircraftSurfaceOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 SurfaceId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 ValidFields = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float DesiredAngleRadians = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float AchievedAngleRadians = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float AerodynamicHingeMomentNm = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float RemainingAuthority = 1.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 StatusFlags = 0;
};

/** Opt-in local diagnostic sample; never part of cockpit network serialization. */
USTRUCT(BlueprintType)
struct FAircraftStationOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") int32 StationId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float Damage = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float EffectiveAreaM2 = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float AlphaDegrees = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float BetaDegrees = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float CL = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float CD = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float Separation = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") float DynamicPressurePa = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") FVector ForceBodyN = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Diagnostics") FVector MomentBodyNm = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct FAircraftControlSystemOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FAircraftTrimOutput Trim;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") bool bUsesArcadeLoads=false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FVector VirtualDemand = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FVector AchievedVirtualControl = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FVector TrackingIntegrator = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float MeasuredNormalLoadG = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float MeasuredCStar = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float DemandedCStar = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float GroundControlBlend = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float CommandAgeSeconds = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 StatusFlags = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 FCSTickCount = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 LawTransitionCounter = 0;
};
USTRUCT(BlueprintType)
struct FAircraftAeroDeviceOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 DeviceId=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float CommandFraction=0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float AchievedFraction=0;
};
USTRUCT(BlueprintType)
struct FAircraftMassBalanceOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") int32 ValidFields = 0;
    /** End-of-step mass from the current fuel inventory. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float TotalMassKg = 0.f;
    /** Mass installed on the Chaos particle for this force step. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float SimulatedMassKg = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float FuelMassKg = 0.f;
    /** COM installed on the Chaos particle for this force step, in datum metres. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FVector CenterOfMassDatum_m = FVector::ZeroVector;
    /** Chaos particle COM in chassis local centimetres, including the datum offset. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FVector CenterOfMassLocal_cm = FVector::ZeroVector;
    /** Installed principal moments about COM, converted from Chaos kg*cm^2 to kg*m^2. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FVector PrincipalInertia_kgm2 = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FVector InertiaOffDiagonal_kgm2 = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") FQuat PrincipalOrientation = FQuat::Identity;
    /** Effective gravity acceleration magnitude applied during this force step, in m/s^2. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float EffectiveGravity_mps2 = 9.80665f;
    /** Downward gravity load: SimulatedMassKg * EffectiveGravity_mps2, in newtons. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float TotalGravityLoad_N = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float LeakedFuelKg = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") float DetachedFuelKg = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft Telemetry") bool bMassApplicationFault = false;
};
