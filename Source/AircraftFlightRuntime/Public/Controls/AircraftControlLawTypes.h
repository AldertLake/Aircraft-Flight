// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftBakedTables.h"
#include <type_traits>
#include "AircraftControlLawTypes.generated.h"

/** Public, bounded native ABI. No reflected objects, owning pointers, or growing containers. */
namespace AircraftControlLawLimits
{
    inline constexpr uint32 MaxEntries = 8;
    inline constexpr uint32 MaxConfigBytes = 16 * 1024;
    inline constexpr uint32 MaxStateBytes = 64 * 1024;
    inline constexpr uint32 MaxSurfaces = 24;
    inline constexpr uint32 MaxEngines = 8;
    inline constexpr uint32 MaxChannels = 32;
    inline constexpr uint32 StorageAlignment = 64;
    inline constexpr uint8 InvalidSlot = 255;
    inline constexpr uint32 MaxTicksPerStep = 16;
    inline constexpr uint32 ABIVersion = 1;
}

enum class EAircraftControlLawResult : uint8 { Success, InvalidConfiguration, InvalidInput, Failed };
UENUM(BlueprintType)
enum class EAircraftControlLawCommandMode : uint8 { VirtualAxes, SurfaceTargets };
UENUM(BlueprintType)
enum class EAircraftControlLawActivation : uint8 { Initial, Requested, ConfigurationChanged, Fallback, Recreation };
UENUM(BlueprintType)
enum class EAircraftControlLawFault : uint8
{
    None, InvalidRequest, InitializationFailed, ActivationFailed, EvaluationFailed,
    InvalidOutput, FallbackFailed, InvalidTime, IncompatibleConfiguration, AllocationViolation
};

/** Identity describes code and byte layouts, never a UObject address or local class index. */
struct FAircraftControlLawDescriptor
{
    FGuid ProviderId;
    uint32 ABI = AircraftControlLawLimits::ABIVersion;
    uint32 ConfigurationSchema = 1;
    uint32 StateSchema = 1;
    uint32 ConfigurationBytes = 0;
    uint32 StateBytes = 0;
    uint32 ConfigurationAlignment = 1;
    uint32 StateAlignment = 1;
};

struct FAircraftControlLawSetpoints
{
    double Scalars[AircraftControlLawLimits::MaxChannels]{};
    uint32 Switches = 0;
};

/** Held overrides are independent for every prepared law, including fallback. */
struct FAircraftControlLawSetpointOverrides
{
    FAircraftControlLawSetpoints Values;
    uint32 ScalarMask = 0, SwitchMask = 0;
};
struct FAircraftControlLawSetpointBank
{
    FAircraftControlLawSetpointOverrides Entries[AircraftControlLawLimits::MaxEntries];
};

/** Explicit sensor validity; completed-solve feedback has its own age. */
namespace AircraftControlLawSensors
{
    inline constexpr uint32 AirData = 1u << 0;
    inline constexpr uint32 Body = 1u << 1;
    inline constexpr uint32 CompletedSolve = 1u << 2;
    inline constexpr uint32 Ground = 1u << 3;
    inline constexpr uint32 Mass = 1u << 4;
    inline constexpr uint32 Engines = 1u << 5;
    inline constexpr uint32 Surfaces = 1u << 6;
    inline constexpr uint32 AGL = 1u << 7;
    inline constexpr uint32 PressureAirspeed = 1u << 8;
}

struct FAircraftControlLawSurfaceFeedback
{
    int32 SurfaceId = 0;
    double AngleRadians = 0, PreviousTargetRadians = 0;
    double MinimumRadians = 0, MaximumRadians = 0;
    double AvailableTorqueNm = 0;
    uint32 Status = 0;
    bool bAvailable = false;
};

struct FAircraftControlLawEngineFeedback
{
    double PilotThrottle = 0, AppliedThrottle = 0, NetThrustN = 0;
    double PilotVectorPitch = 0, PilotVectorYaw = 0;
    double SpoolRadiansPerSecond[3]{};
    uint32 Status = 0;
};

/** All vectors use SI and body FRD unless World appears in the name.
 * BodyToWorldUE rotates UE body axes into UE world axes; it is not an FRD quaternion.
 * Roll/pitch/yaw inputs and trim are positive right/nose-up/nose-right. */
struct FAircraftControlLawInput
{
    double DeltaSeconds = 0, SimulationTimeSeconds = 0;
    double PilotCommandAgeSeconds = 0, CompletedSolveAgeSeconds = 0;
    /** Age of held air/ground observations used for a revision activation. */
    double AirDataAgeSeconds=0,GroundSampleAgeSeconds=0;
    uint64 SimulationStep = 0, ConfigurationRevision = 0;
    uint32 ValidSensors = 0;
    FVector PilotAxes = FVector::ZeroVector, ShapedPilotAxes = FVector::ZeroVector;
    FVector PilotTrimPosition = FVector::ZeroVector;
    double PreviousAutomaticTrimPitchRadians = 0;
    /** True when an installed primary surface has applied physical damage. */
    bool bHasAppliedSurfaceDamage = false;
    double PilotFlaps = 0, PilotAirbrake = 0;
    double AchievedFlaps = 0, AchievedAirbrake = 0;
    FVector PositionWorldM = FVector::ZeroVector, VelocityWorldMps = FVector::ZeroVector;
    FQuat BodyToWorldUE = FQuat::Identity;
    FVector AngularVelocityFRDRadPerSecond = FVector::ZeroVector;
    FVector SpecificForceFRDMps2 = FVector::ZeroVector;
    FVector RelativeVelocityFRDMps = FVector::ZeroVector;
    double TAS = 0, CAS = 0, EAS = 0, Mach = 0;
    double AlphaRadians = 0, BetaRadians = 0, DynamicPressurePa = 0;
    double DensityKgPerM3 = 0, AltitudeM = 0, AGLM = 0;
    double PreviousNormalLoadG = 0, PreviousPropulsionYawMomentNm = 0;
    double GroundSupportRatio = 0, GroundYawDamperScale = 1;
    bool bHasGroundContact = false;
    double MassKg = 0;
    FVector COMDatumFRDM = FVector::ZeroVector;
    FVector InertiaDiagonalFRDKgM2 = FVector::ZeroVector;
    FVector InertiaOffDiagonalFRDKgM2 = FVector::ZeroVector;
    FVector AchievedVirtualControl = FVector::ZeroVector;
    FVector AllocationTrackingReference = FVector::ZeroVector;
    FVector ActuatorAuthorityLoss = FVector::ZeroVector;
    uint8 SurfaceCount = 0, EngineCount = 0;
    FAircraftControlLawSurfaceFeedback Surfaces[AircraftControlLawLimits::MaxSurfaces];
    FAircraftControlLawEngineFeedback Engines[AircraftControlLawLimits::MaxEngines];
    FAircraftControlLawSetpoints Setpoints;
};

struct FAircraftControlLawTelemetry
{
    uint32 ValidChannels = 0;
    uint32 ProviderStatus = 0;
    double Values[AircraftControlLawLimits::MaxChannels]{};
};

/** No fuel, engine switches, ground commands, force, or torque injection API. */
struct FAircraftControlLawOutput
{
    EAircraftControlLawCommandMode Mode = EAircraftControlLawCommandMode::VirtualAxes;
    FVector VirtualDemand = FVector::ZeroVector;
    /** Explicit equivalent-surface neutral for the common allocator, radians. */
    FVector SurfaceTrimRadians = FVector::ZeroVector;
    double AutoTrimPitchRadians = 0;
    uint8 SurfaceCount = 0;
    double SurfaceTargetsRadians[AircraftControlLawLimits::MaxSurfaces]{};
    uint8 ThrottleMask = 0, ThrustVectorMask = 0;
    /** Signed normalized throttle preserves the propulsion system's reverse convention. */
    double Throttle[AircraftControlLawLimits::MaxEngines]{};
    double VectorPitch[AircraftControlLawLimits::MaxEngines]{};
    double VectorYaw[AircraftControlLawLimits::MaxEngines]{};
    bool bOwnFlaps = false, bOwnAirbrake = false;
    double Flaps = 0, Airbrake = 0;
    FAircraftControlLawTelemetry Telemetry;
};

struct FAircraftControlLawHandoff
{
    EAircraftControlLawActivation Reason = EAircraftControlLawActivation::Initial;
    uint8 PreviousSlot = AircraftControlLawLimits::InvalidSlot;
    bool bHasPreviousCommand = false;
    FAircraftControlLawOutput PreviousCommand;
    /** Current measurements and achieved surfaces are in the Activate input. */
};

struct FAircraftControlLawPermissions
{
    EAircraftControlLawCommandMode Mode = EAircraftControlLawCommandMode::VirtualAxes;
    uint8 ThrottleMask = 0, ThrustVectorMask = 0;
    bool bFlaps = false, bAirbrake = false;
    uint8 ScalarCount = 0, SwitchCount = 0, TelemetryCount = 0;
};

/** Value-owned payload; views borrow it only for the duration of a native call. */
struct alignas(AircraftControlLawLimits::StorageAlignment) FAircraftControlLawPayload
{
    uint8 Bytes[AircraftControlLawLimits::MaxConfigBytes]{};
};

struct FAircraftControlLawBakedEntry
{
    FAircraftControlLawDescriptor Descriptor;
    FAircraftControlLawPermissions Permissions;
    /** Zero evaluates once per solver step; positive values use bounded sampled execution. */
    double PeriodSeconds = 0;
    uint64 ContentFingerprint = 0;
    FAircraftControlLawSetpoints Defaults;
    FAircraftControlLawPayload Configuration;
};

struct FAircraftControlLawBankSnapshot
{
    uint64 Revision = 0;
    /** GT hash of ordered entry names, channel names/units, bindings, and schemas. */
    uint64 LayoutFingerprint = 0;
    uint8 Count = 0, DefaultSlot = 0, FallbackSlot = 0;
    uint8 SurfaceCount = 0, EngineCount = 0;
    FAircraftControlLawBakedEntry Entries[AircraftControlLawLimits::MaxEntries];
};

struct FAircraftControlLawRequest
{
    uint64 Sequence = 0;
    /** InvalidSlot clears the override and selects the bank default. */
    uint8 Slot = AircraftControlLawLimits::InvalidSlot;
};

struct FAircraftControlLawExecutionStatus
{
    uint8 ActiveSlot = AircraftControlLawLimits::InvalidSlot;
    uint8 RequestedSlot = AircraftControlLawLimits::InvalidSlot;
    /** Most recent consumed request, including a rejected activation. */
    uint8 LastRequestedSlot = AircraftControlLawLimits::InvalidSlot;
    uint8 FailedSlot = AircraftControlLawLimits::InvalidSlot;
    EAircraftControlLawFault Fault = EAircraftControlLawFault::None;
    EAircraftControlLawFault LastRejection = EAircraftControlLawFault::None;
    EAircraftControlLawActivation LastActivation = EAircraftControlLawActivation::Initial;
    uint64 FailedRevision = 0;
    uint64 AppliedRevision = 0, LastRequestSequence = 0, TransitionSequence = 0, EvaluationCount = 0;
    double CommandAgeSeconds = 0;
    bool bFaultLatched = false, bScheduleLimited = false, bHasValidCommand = false;
};

/** Bounded numeric publication. GT resolves names against the retained exact revision. */
struct FAircraftControlLawPublication
{
    bool bPresent=false;
    uint64 Revision=0,LayoutFingerprint=0;
    uint8 DefaultSlot=0,FallbackSlot=0,SurfaceCount=0,EngineCount=0;
    FAircraftControlLawExecutionStatus Status;
    FAircraftControlLawOutput Command;
    double AchievedFlaps=0,AchievedAirbrake=0;
    double RequestedSurfaceRadians[AircraftControlLawLimits::MaxSurfaces]{};
    double AchievedSurfaceRadians[AircraftControlLawLimits::MaxSurfaces]{};
    double AppliedThrottle[AircraftControlLawLimits::MaxEngines]{};
};
static_assert(std::is_trivially_copyable_v<FAircraftControlLawPublication>);

/** Captured after solver synchronization, not published every frame. Native dispatch
 * is intentionally absent. Entry bytes allow exact configuration matching on restore. */
struct FAircraftControlLawCheckpoint
{
    bool bValid = false;
    uint64 LayoutFingerprint = 0;
    FAircraftControlLawBakedEntry Entry;
    FAircraftCurveTablePoolPhysics Tables;
    FAircraftControlLawExecutionStatus Status;
    FAircraftControlLawOutput Command;
    double ElapsedSeconds = 0;
    alignas(AircraftControlLawLimits::StorageAlignment) uint8 State[AircraftControlLawLimits::MaxStateBytes]{};
};

static_assert(std::is_trivially_copyable_v<FAircraftControlLawInput>);
static_assert(std::is_trivially_copyable_v<FAircraftControlLawOutput>);
static_assert(std::is_trivially_copyable_v<FAircraftControlLawBankSnapshot>);
static_assert(std::is_trivially_copyable_v<FAircraftControlLawCheckpoint>);
static_assert(sizeof(FAircraftControlLawCheckpoint) <= 256 * 1024, "Control checkpoint exceeds reviewed memory budget");
static_assert(sizeof(FAircraftControlLawBankSnapshot) <= 160 * 1024, "Law bank exceeds reviewed memory budget");
