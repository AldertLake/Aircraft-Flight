// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AircraftGearSystem.h"

#if !UE_BUILD_SHIPPING

/**
 * Diagnostic data snapshot for an individual landing gear wheel.
 */
struct FAircraftWheelDiagnostic
{
    int32 WheelIndex = INDEX_NONE;
    FName BoneName = NAME_None;
    bool bHasPhysicsOutput = false;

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
    float AirspeedMps = 0.0f;
    float AirspeedKmh = 0.0f;
    float AltitudeM = 0.0f;
    float Mach = 0.0f;
    float AoADegrees = 0.0f;
    float GForceTotal = 0.0f;
    float BodyYawRateDegPerSec = 0.0f;
    float GroundYawDamperScale = 1.0f;
    bool bIsStalled = false;
    float StallIntensity = 0.0f;
};

/**
 * Diagnostic data for raw pilot intent and sanitized control outputs.
 */
struct FAircraftPilotInputDiagnostic
{
    float ThrottlePercent = 0.0f;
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

/**
 * Diagnostic properties for the rigid body physics and mass distribution.
 */
struct FAircraftMassAndPhysicsDiagnostic
{
    // Chaos solver rigid body particle
    float ParticleMassKg = 0.0f;
    FVector ParticleCOM = FVector::ZeroVector;
    FVector ParticleInertia = FVector::ZeroVector;
    float GravityLoadN = 0.0f;
    float EffectiveGravityMagnitude = 9.80665f;

    // Skeletal mesh body instance
    float MeshTotalMassKg = 0.0f;
    float RootBodyMassKg = 0.0f;
    bool bMassOverridden = false;
    float MassOverrideKg = 0.0f;
    bool bIsPhysSimulating = false;

    // Component configuration properties
    float ConfiguredAircraftMassKg = 0.0f;
    bool bOverrideCOM = false;
    FVector ConfiguredCOM = FVector::ZeroVector;
    FVector ConfiguredInertiaScale = FVector::OneVector;
};

/**
 * Root shared non-rendering diagnostic model feeding HUD canvas and log snapshots.
 */
struct FAircraftDiagnosticModel
{
    FString ActorName;
    float WorldTimeSeconds = 0.0f;
    uint64 FrameCounter = 0;

    FAircraftFlightDynamicsDiagnostic Dynamics;
    FAircraftPilotInputDiagnostic Inputs;
    FAircraftGearOverviewDiagnostic Gear;
    FAircraftMassAndPhysicsDiagnostic MassAndPhysics;
};

#endif // !UE_BUILD_SHIPPING
