// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftDataTypes.h"
#include "LandingGear/AircraftGearSystem.h"
#include "Diagnostics/AircraftTelemetry.h"
#include "Controls/AircraftControlLawStatus.h"
#include "Damage/AircraftDamageTypes.h"

#if !UE_BUILD_SHIPPING

/**
 * Diagnostic data snapshot for an individual landing gear wheel.
 */
struct FAircraftWheelDiagnostic
{
    int32 WheelIndex = INDEX_NONE;
    FName BoneName = NAME_None;
    bool bHasPhysicsOutput = false;
    FAircraftWheelOutput WheelOutput;
    FAircraftWheelTraceDiagnostic Trace;

    // Contact & Strut state
    bool bInContact = false;
    float SuspensionOffsetCm = 0.0f;
    float CompressionRatio = 0.0f; // [0..1], droop to bump
    bool bBottomed = false;
    float SuspensionMaxDropCm = 0.0f;
    float SuspensionMaxRaiseCm = 0.0f;

    // Forces & Steering
    float SpringForceN = 0.0f;
    float WheelLoadForceN = 0.0f;
    float SteeringSpeedScale = 1.0f;
    float SteeringTargetAngleDeg = 0.0f;
    float SteeringAngleDeg = 0.0f;

    // Wheel rotation
    float WheelRPM = 0.0f;

    // Braking & Friction
    EGearBrakeSide BrakeSide = EGearBrakeSide::Both;
    float AppliedBrakePressure = 0.0f; // [0..1]
    float AppliedBrakeTorqueNm = 0.0f;
    float SlipAngleDeg = 0.0f;
    bool bIsSkidding = false;
    bool bAntiSkidActive = false;
};

/**
 * Diagnostic data for aircraft flight dynamics and air data.
 */
struct FAircraftFlightDynamicsDiagnostic
{
    FAircraftAirDataOutput AirData;
    FAircraftAeroOutput Aero;
    float AirspeedMps = 0.0f;
    float AirspeedKmh = 0.0f;
    float CalibratedAirspeedMps = 0.0f;
    float GroundSpeedMps = 0.0f;
    float SideslipDegrees = 0.0f;
    float DynamicPressurePa = 0.0f;
    float StaticPressurePa = 0.0f;
    float StaticTemperatureK = 0.0f;
    bool bAtmosphereOutOfRange = false;
    float AltitudeM = 0.0f;
    float Mach = 0.0f;
    float AoADegrees = 0.0f;
    float GForceTotal = 0.0f;
    float PitchAttitudeDegrees = 0.0f;
    float BodyPitchRateDegPerSec = 0.0f;
    float BankAngleDegrees = 0.0f;
    float BodyRollRateDegPerSec = 0.0f;
    float BodyYawRateDegPerSec = 0.0f;
    // All three rates are one GT root-body FRD observation; never mixed with retained PT yaw.
    bool bHasBodyRates = false;
    float GroundYawDamperScale = 1.0f;
    bool bIsStalled = false;
    float StallIntensity = 0.0f;
};

/**
 * Diagnostic data for raw pilot intent and sanitized control outputs.
 */
struct FAircraftPilotInputDiagnostic
{
    FAircraftInput RawControls;
    FAircraftInput AppliedControls;
    float EngineZeroThrottlePercent = 0.0f;
    float StickPitch = 0.0f;
    float StickRoll = 0.0f;
    float RudderYaw = 0.0f;

    // Steering
    float RawSteeringPercent = 0.0f;
    float AppliedSteeringPercent = 0.0f;

    // Wheel brakes
    float RawLeftBrakePercent = 0.0f;
    float RawRightBrakePercent = 0.0f;
    float AppliedLeftBrakePercent = 0.0f;
    float AppliedRightBrakePercent = 0.0f;
    bool bParkingBrakeEngaged = false;

    // Aircraft systems
    bool bEngineRunning = false;
    bool bAfterburnerEngaged = false;
    bool bGearRetracted = false;
    float FlapPercent = 0.0f;
};

/**
 * Diagnostic overview of the landing gear system, contact status, and aggregated loads.
 */
struct FAircraftGearOverviewDiagnostic
{
    bool bGearSystemEnabled = false;
    bool bAnyWheelOnGround = false;
    int32 NumWheelsOnGround = 0;
    bool bGearRetracted = false;
    float GroundSupportRatio = 0.0f;

    // Aggregated loads
    float TotalSpringLoadN = 0.0f;
    float TotalTireLoadN = 0.0f;
    float TotalGravityLoadN = 0.0f;
    float SuspensionLoadRatio = 0.0f; // TotalSpringLoadN / TotalGravityLoadN

    // FBW / Applied commands
    float AppliedSteeringPercent = 0.0f;
    float AppliedLeftBrakePressure = 0.0f;
    float AppliedRightBrakePressure = 0.0f;
    bool bParkingBrakeCommand = false;
    float EffectiveGravityMagnitude = 9.80665f;

    // Individual wheels
    TArray<FAircraftWheelDiagnostic> Wheels;
};

/** Game-thread mesh pose and root-body motion, separate from retained async solver telemetry. */
struct FAircraftSimulatedBodyDiagnostic
{
    FString MeshName;
    bool bHasMesh = false;
    bool bHasValidBody = false;
    bool bIsSimulatingPhysics = false;
    FVector WorldLocationCm = FVector::ZeroVector;
    FRotator WorldRotationDegrees = FRotator::ZeroRotator;
    FVector PhysicsLinearVelocityCmPerSec = FVector::ZeroVector;
};

/** Diagnostic properties for the rigid body physics and mass distribution. */
struct FAircraftMassAndPhysicsDiagnostic
{
    // One authoritative snapshot for installed particle state and fuel/mass telemetry.
    FAircraftMassBalanceOutput MassBalance;

    // Skeletal mesh body instance
    float MeshTotalMassKg = 0.0f;
    float RootBodyMassKg = 0.0f;
    bool bMassOverridden = false;
    float MassOverrideKg = 0.0f;
    bool bIsPhysSimulating = false;

    // Component configuration properties
    float ConfiguredAircraftMassKg = 0.0f;
    FVector ConfiguredCOM = FVector::ZeroVector;
};

/**
 * Root shared non-rendering diagnostic model feeding HUD canvas and log snapshots.
 */
struct FAircraftDiagnosticModel
{
    FString ActorName;
    FString ComponentPath;
    double WorldTimeSeconds = 0.0;
    uint64 FrameCounter = 0;
    int64 SimulationEpoch = 0;
    int64 SimulationStep = 0;
    double SimulationTimeSeconds = 0.0;
    int64 AppliedConfigurationRevision = 0;
    int32 PublishedFieldMask = 0;
    float OutputAgeSeconds = 0.0f;
    FAircraftSafetyOutput Safety;
    FAircraftControlsOutput Control;
    FAircraftControlLawStatus ControlLaw;
    FAircraftDamageOutput Damage;
    TArray<FAircraftEngineOutput> Engines;
    TArray<FAircraftSurfaceOutput> Surfaces;
    TArray<FAircraftAeroDeviceOutput> AeroDevices;
    TArray<FAircraftStationOutput> Stations;
    FAircraftSurfaceQueryDiagnostics SurfaceQueries;

    FAircraftFlightDynamicsDiagnostic Dynamics;
    FAircraftPilotInputDiagnostic Inputs;
    FAircraftGearOverviewDiagnostic Gear;
    FAircraftMassAndPhysicsDiagnostic MassAndPhysics;
    FAircraftSimulatedBodyDiagnostic SimulatedBody;
};

#endif // !UE_BUILD_SHIPPING
