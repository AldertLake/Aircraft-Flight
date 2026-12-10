// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/PhysicsSimpleStep.h"

struct FAircraftControlSensorState
{
    FAircraftAirData AirData;
    FVector AngularVelocityFRD=FVector::ZeroVector;
    float PreviousNormalLoadG=0, GroundSupportRatio=0, GroundYawDamperScale=1;
    float PreviousPropulsionYawMomentNm=0;
    bool bHasGroundContact=false;
};

/** Last sampled feedback terms, distinct from held pilot intent and achieved surfaces. */
struct FAircraftControlDiagnostics
{
    FVector P=FVector::ZeroVector,D=FVector::ZeroVector,I=FVector::ZeroVector,Feedforward=FVector::ZeroVector;
    float SideslipCorrection=0,TurnYawRate=0;
    uint32 Tick=0;
};

struct FAircraftSurfaceCommands
{
    uint8 Count=0;
    float DesiredRadians[AircraftLimits::MaxActuators]{};
};

struct FAircraftControlStepResult
{
    FAircraftSurfaceCommands SurfaceCommands;
    FAircraftSurfaceState Surfaces;
    FAircraftForceMoment ArcadeLoads;
    float AutothrottleMinimum=0;
    bool bUseArcadeLoads=false;
};

/** Bounded observations for the shared built-in equations. No whole-aircraft
 * mutable state or pointer graph is available to the controller core. */
struct FAircraftBuiltInControlObservations
{
    FAircraftControlSensorState Sensors;
    FQuat BodyToWorldUE=FQuat::Identity;
    FVector InertiaDiagonalKgM2=FVector::ZeroVector;
    // UE-body tensor XY/XZ/YZ, converted to FRD by the existing inertia adapter.
    FVector InertiaOffDiagonalKgM2=FVector::ZeroVector;
    float WingAreaM2=0, WingspanM=0;
    float PositiveStructuralG=0, NegativeStructuralG=0;
    uint32 UnavailableSurfaceMask=0;
    bool bHasAppliedSurfaceDamage=false;
    float AnglesRadians[AircraftLimits::MaxActuators]{};
};

/** Native built-in equations selected by fixed provider capabilities.
 * The common host owns selection/activation. Trim transport is host-owned;
 * this core owns only interpretation and the built-in sampled command cadence. */
void StepBuiltInControlCore_Internal(const FAircraftStepContext& Step,
    const FAircraftControlPhysicsConfig& Controls, const FAircraftCurveTablePoolPhysics& Tables,
    const FAircraftFlightInput& Pilot, const FAircraftBuiltInControlObservations& Observations,
    FAircraftTrimOutput& TrimOutput, FAircraftBuiltInControlState& Controller,
    FAircraftControlStepResult& OutResult, FAircraftControlDiagnostics* Diagnostics=nullptr,
    bool bActivationSample=false);

struct FAircraftHingeInterval
{
    float MinimumRadians=0, MaximumRadians=0, HingeMomentNm=0;
    bool bBlowbackLimited=false;
};

void StepPilotTrim_Internal(double Dt,const FAircraftControlPhysicsConfig& Config,const FAircraftTrimCommands& Commands,FAircraftTrimState& State);

float ShapeInput_Internal(float Input,float Exponent);

/** Finite-speed powered travel between normalized mechanical stops; no force filtering. */
float StepNormalizedActuator_Internal(double DtSeconds,float CommandFraction,
    double ExtensionSeconds,double RetractionSeconds,double& AchievedFraction);

float StepAirbrakeActuator_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    float CommandFraction,FAircraftPhysicsState& State);

/** Constant-speed powered flap travel, integrated once per solver step in every control law. */
float StepFlapActuator_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    float CommandFraction,FAircraftPhysicsState& State);

FAircraftHingeInterval ComputeHingeInterval_Internal(const FAircraftActuatorPhysics& Actuator,
    float DynamicPressurePa, float AlphaRadians, float TrimTabRadians, float AvailableTorqueNm,
    float CurrentAngleRadians);

FAircraftResolvedControlTrim ResolveControlTrim_Internal(const FAircraftControlPhysicsConfig& Config,
    float GroundBlend,float AirborneAutoTrimPitchRadians);

FVector ReconstructControl_Internal(const FAircraftControlAllocationConfig& Config,const float* Angles,
    const FAircraftResolvedControlTrim& Trim,uint32 UnavailableMask=0);

/** Overspeed evaluation runs once per solver step, independently of FCS scheduling. */
void StepOverspeed_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    const FAircraftAirData& Air,FAircraftPhysicsState& State,FAircraftForceMoment& Loads);

/** Optional tracking reference excludes DLS attenuation but retains unreachable
 *  demand. Mechanical/trim stops remain in the returned surface targets. */
bool AllocateControl_Internal(const FAircraftControlAllocationConfig& Config, const FVector& VirtualDemand,
    const FAircraftResolvedControlTrim& Trim,const float* CurrentAngles, float* OutDesiredRadians, bool& bOutFault,
    FVector* OutTrackingReference=nullptr,FAircraftAllocationDiagnostics* Diagnostics=nullptr);

void StepFlightControls_Internal(const FAircraftStepContext& Step, const FAircraftPhysicsConfig& Config,
    const FAircraftFlightInput& Pilot, const FAircraftBodyState& Body,
    const FAircraftControlSensorState& Sensors, const FAircraftDamageState& Damage,
    FAircraftPhysicsState& State, FAircraftControlStepResult& OutResult,
    FAircraftControlDiagnostics* Diagnostics=nullptr);

void StepActuators_Internal(const FAircraftStepContext& Step, const FAircraftPhysicsConfig& Config,
    const FAircraftBodyState& Body, const FAircraftAtmosphereField& Atmosphere,
    const FAircraftAirData& AirData, const FAircraftDamageState& Damage,
    const FAircraftSurfaceCommands& Commands, FAircraftPhysicsState& State,
    FAircraftSurfaceState& OutSurfaces);

void EvaluateLumpedPhysicalControlLoads_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftAirData& AirData, const FAircraftSurfaceState& Surfaces,
    FAircraftForceMoment& OutLoads);

void WriteControlTelemetry_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftControlSensorState& Sensors, const FAircraftPhysicsState& State,
    FAircraftFlightPhysicsPacket& OutPacket,bool bIncludeSurfaces=true);

/** Native physical availability observation, shared by legacy and provider input paths. */
uint32 ObserveAircraftControlDamage_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Damage,bool& bHasAppliedSurfaceDamage);
