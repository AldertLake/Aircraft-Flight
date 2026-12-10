// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Atmosphere/AircraftAtmosphereConstants.h"
#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "Common/AircraftInputTypes.h"
#include "Diagnostics/AircraftTelemetry.h"
#include "Propulsion/AircraftEngineNozzleTypes.h"
#include "Damage/AircraftDamageTypes.h"
#include "Controls/AircraftControlTypes.h"
#include "Controls/AircraftBuiltInControlLaws.h"
#include "Controls/AircraftControlLawAllocation.h"
#include "Controls/AircraftTrimTransport.h"
#include "Common/AircraftBakedTables.h"
#include "LandingGear/AircraftGearPhysicsTypes.h"
#include <type_traits>

namespace AircraftLimits
{
    inline constexpr uint32 MaxEngines=AircraftInputLimits::MaxEngines, MaxTanks=16, MaxActuators=24, MaxAeroStations=12, MaxGearWheels=16;
    inline constexpr uint32 MaxAeroDevices=16;
    inline constexpr uint32 MaxDamageTargets=MaxAeroStations+MaxActuators+MaxEngines+MaxTanks+MaxGearWheels;
    inline constexpr uint32 MaxDamageMappings=128; // GT authoring bound; names never enter PT.
    inline constexpr uint32 MaxCurves=AircraftTableLimits::MaxCurves, MaxTables=AircraftTableLimits::MaxTables, MaxTableSamples=AircraftTableLimits::MaxTableSamples;
}

namespace AircraftTelemetryFields
{
    inline constexpr uint32 Flight=1u<<0;
    inline constexpr uint32 EngineSurface=1u<<1;
    inline constexpr uint32 Diagnostics=1u<<2;
    inline constexpr uint32 Event=1u<<3;
    inline constexpr uint32 Configuration=1u<<4;
    inline constexpr uint32 BasicRequest=Flight|EngineSurface;
}
struct FAircraftAeroStationConfigPhysics
{
    int32 StationId=0;
    EAircraftAeroStationRole Role=EAircraftAeroStationRole::Wing;
    bool bEnabled=true;
    FVector PositionDatumFRDM=FVector::ZeroVector;
    FVector ChordFRD=FVector::ForwardVector;
    FVector SpanFRD=FVector::RightVector;
    FVector LiftNormalFRD=FVector(0,0,-1);
    float AreaM2=1.f;
    float ChordM=1.f;
    float AspectRatio=1.f;
    uint16 WakeSourceMask=0;
    float CL0=0.f, CLAlphaPerRadian=4.5f, CD0=0.01f, InducedDragFactor=0.08f;
    float CYBetaPerRadian=0.f, Cm0=0.f, CmAlphaPerRadian=0.f;
    FVector ControlInputToIncidenceRadians=FVector::ZeroVector;
    float FallbackControlProfileDragCoefficientPerRadianSquared=0.1f;
    float FlapEffectiveness=0.f, WakeInfluence=1.f;
    bool bEnableGroundEffect=true;
    FAircraftTableHandle LiftTable;
    FAircraftTableHandle DragTable;
    bool bDragTableIncludesControlProfileDrag=false;
    bool bDragTableIncludesInducedDrag=false;
    FAircraftTableHandle MomentTable;
};
struct FAircraftGustConfigPhysics
{
    FVector Direction=FVector::UpVector;
    float PeakMps=0.f;
    float DurationSeconds=2.f;
    float StartTimeSeconds=0.f;
};
struct FAircraftPayloadConfigPhysics
{
    int32 PayloadId=0;
    float MassKg=0.f;
    FVector PositionDatumM=FVector::ZeroVector;
    FVector InertiaKgM2=FVector::ZeroVector;
    bool bIncludedInDryMass=false;
};
struct FAircraftFuelTransferConfigPhysics
{
    int32 SourceTankIndex=INDEX_NONE;
    int32 DestinationTankIndex=INDEX_NONE;
    float MaxFlowKgPerSecond=0.f;
    bool bInitiallyEnabled=false;
};
struct FAircraftAtmospherePhysicsConfig
{
    uint8 GustsCount=0;
    FAircraftGustConfigPhysics Gusts[16];
    float WindReferenceHeightM=10.f;
    float WindShearMinimumHeightM=1.f;
    float WindShearBoundaryHeightM=500.f;
    // Derived on GT after authoring changes; immutable throughout a force step.
    double WindShearBoundaryScale=1.0;
    double SimpleTemperatureK=AircraftAtmosphereConstants::StandardTemperature;
    double SimpleSoundSpeedMps=AircraftAtmosphereConstants::StandardSoundSpeedMps;
    FAircraftTableHandle DrydenIntensityProfile;
    FAircraftTableHandle DrydenScaleProfile;

    float WorldSeaLevelZ_cm = 0.f;
    bool bEnableOceanSurface=false;
    bool bApplyGravity = true;
    float GravityScale = 1.f;
    bool bAltitudeAffectsDensity = true;
    float SeaLevelAirDensity = 1.225f;
    EAircraftAtmosphereModel Model = EAircraftAtmosphereModel::Simple;
    FVector MeanWindMps = FVector::ZeroVector;
    float TemperatureOffsetK = 0.f;
    float WindShearExponent = 0.f;
    FVector DrydenIntensityMps = FVector::ZeroVector;
    FVector DrydenScaleM = FVector(100.0);
    bool bUseMILF8785CLowAltitude=false;
    float SurfaceWindAt20FeetMps=15.f;
    float DrydenMinimumConvectionSpeedMps=1.f;
    float DrydenLowSpeedDecaySeconds=2.f;
    float TerrainQueryDepthM=5000.f;
    float GroundSampleMaxAgeSeconds=0.1f;
    float GroundSampleReuseDistanceM=0.05f;
    int32 Seed = 1;
};
struct FAircraftTrimAxisPhysics
{
    bool bEnabled=false;
    float InitialPosition=0,PositiveRatePerSecond=0,NegativeRatePerSecond=0,ClickStep=0;
    float SurfaceMinimumRadians=0,SurfaceMaximumRadians=0,ReferenceMinimum=0,ReferenceMaximum=0;
    float ArcadeMinimumRateRadiansPerSecond=0,ArcadeMaximumRateRadiansPerSecond=0;
    FAircraftTrimAxisPhysics& operator=(const FAircraftTrimAxisSettings& A)
    {
        bEnabled=A.bEnabled || A.EnabledLaws!=0;
        InitialPosition=A.InitialPosition;PositiveRatePerSecond=A.PositiveRatePerSecond;
        NegativeRatePerSecond=A.NegativeRatePerSecond;ClickStep=A.ClickStep;
        SurfaceMinimumRadians=A.SurfaceMinimumRadians;SurfaceMaximumRadians=A.SurfaceMaximumRadians;
        ReferenceMinimum=A.ReferenceMinimum;ReferenceMaximum=A.ReferenceMaximum;
        ArcadeMinimumRateRadiansPerSecond=A.ArcadeMinimumRateRadiansPerSecond;
        ArcadeMaximumRateRadiansPerSecond=A.ArcadeMaximumRateRadiansPerSecond;return *this;
    }
};
struct FAircraftPilotTrimPhysics
{
    FAircraftTrimAxisPhysics Roll,Pitch,Rudder;
    float MinimumCASMps=0,MaximumCASMps=0;
    FAircraftTrimAxisPhysics& Axis(int32 I){return I==0?Roll:(I==1?Pitch:Rudder);}
    const FAircraftTrimAxisPhysics& Axis(int32 I)const{return I==0?Roll:(I==1?Pitch:Rudder);}
    FAircraftPilotTrimPhysics& operator=(const FAircraftPilotTrimSettings& A)
    {for(int32 I=0;I<3;++I)Axis(I)=A.Axis(I);MinimumCASMps=A.MinimumCASMps;MaximumCASMps=A.MaximumCASMps;return *this;}
};
/** Legacy authoring/oracle adapter; authoritative native providers bake fixed policies. */
inline constexpr FAircraftBuiltInControlPolicy AircraftBuiltInPolicyFromLegacy(EAircraftControlLaw Law)
{
    return GetAircraftBuiltInControlPolicy(Law);
}
struct FAircraftControlPhysicsConfig : public FAircraftControlAllocationConfig
{
    FAircraftPilotTrimPhysics PilotTrim;
    uint32 TrimLayoutHash=0;
    float AutoTrimMinimumRadians=-0.25f, AutoTrimMaximumRadians=0.25f;
    FAircraftTableHandle GainSchedule;
    FVector TrimRadians=FVector::ZeroVector;
    FVector GroundTrimRadians=FVector::ZeroVector;
    bool bEnableAlphaProtection=false, bEnableAlphaFloor=false, bEnableAutothrottle=false;
    bool bEnableThrustAsymmetryCompensation=false, bResetIntegratorsOnGround=true, bEnableAutoTrim=false;
    float ThrustVectoringMaxAngle = 0.f;
    float ThrustVectoringBlend = 0.f;
    float ThrustVectoringTailArm_m = 5.f;
    float MaxPitchRate = 60.f;
    float MaxRollRate = 308.f;
    float MaxYawRate = 28.f;
    float ReferenceAuthoritySpeed = 200.f;
    float ControlResponseGain = 8.f;
    FAircraftCurveHandle PitchAuthorityCurve;
    FAircraftCurveHandle RollAuthorityCurve;
    FAircraftCurveHandle YawAuthorityCurve;
    float PitchInputExponent = 1.5f;
    float RollInputExponent = 1.f;
    float YawInputExponent = 1.5f;
    float PitchMomentScale = 1.f;
    float RollMomentScale = 1.f;
    float YawMomentScale = 1.f;
    float YawRollCouplingFactor = 0.05f;
    float AutoLevelRollStrength = 0.f;
    float AutoLevelPitchStrength = 0.f;
    float CoordinatedTurnAssist = 0.f;
    bool bGLoadControlReduction = true;
    float GLoadAuthorityReductionOnset = 7.5f;
    float GLoadAuthorityMinFraction = 0.15f;
    float MinControllableAirspeed = 20.f;
    FVector ControllerKp=FVector(1.8f,1.8f,1.2f);
    FVector ControllerKi=FVector(0.35f,0.45f,0.2f);
    FVector ControllerKd=FVector(0.08f,0.08f,0.05f);
    FVector TrackingAntiWindupGain=FVector(3.f);
    float CStarCrossoverSpeedMps=120.f, CStarUSpeedGainPerMps=0.01f, TrimCalibratedAirspeedMps=120.f, TrimNormalLoadG=1.f;
    float PositiveGLimit=9.f, NegativeGLimit=-3.f;
    float AlphaProtectionRadians=0.35f, AlphaMaximumRadians=0.44f, AlphaProtectionHysteresisRadians=0.035f;
    float AlphaFloorThrottle=1.f, ThrustAsymmetryCompensationGain=0.f, AutoTrimRateRadiansPerSecond=0.02f;
    float GroundContactReleaseSeconds=0.15f, GroundTransitionSeconds=0.1f;
    float ClDeltaRollPerRadian=0.16f, CmDeltaPitchPerRadian=-1.15f, CnDeltaYawPerRadian=-0.145f;
    float CnDeltaRollPerRadian=-0.012f, ClDeltaYawPerRadian=0.f, CYDeltaYawPerRadian=0.f;
    FAircraftBuiltInControlPolicy NativePolicy;
#if WITH_DEV_AUTOMATION_TESTS
    // Development equation oracle only; no runtime selection field in Shipping.
    EAircraftControlLaw Law=EAircraftControlLaw::SimpleRateDemand;
#endif
    float PeriodSeconds = 0.01f;
};
struct FAircraftFuelTankPhysics
{
    FAircraftTableHandle CentroidVersusFill, InertiaVersusFill;
    bool bAttached = true;
    float CapacityKg = 0.f;
    float InitialFuelKg = 0.f;
    float UnusableFuelKg = 0.f;
    FVector CentroidM = FVector::ZeroVector;
    FVector EmptyCentroidM = FVector::ZeroVector;
    FVector LocalInertiaKgM2 = FVector::ZeroVector;
    FVector EmptyLocalInertiaKgM2 = FVector::ZeroVector;
    int32 Priority = 0;
    float MaxFlowKgPerSecond = 0.f;
    float DumpRateKgPerSecond = 0.f;
};
struct FAircraftMassBalancePhysicsConfig
{
    uint32 FuelLayoutHash=0;
    uint8 PayloadsCount=0;
    FAircraftPayloadConfigPhysics Payloads[16];
    uint8 TransfersCount=0;
    FAircraftFuelTransferConfigPhysics Transfers[32];

    float MomentOfInertia_Roll = 12700.f;
    float MomentOfInertia_Pitch = 75700.f;
    float MomentOfInertia_Yaw = 85500.f;
    float DryMassKg = 1500.f;
    FVector DryCOMDatumM = FVector::ZeroVector;
    FVector InertiaOffDiagonalKgM2 = FVector::ZeroVector;
    EAircraftMassMode Mode = EAircraftMassMode::Fixed;
    float MaximumUpdateIntervalSeconds=0.05f;
    float RelativeMassUpdateThreshold=0.0005f;
    float COMUpdateThresholdM=0.001f;
    float RelativeTensorUpdateThreshold=0.0005f;
    /** Retained dry core after every exclusive detachable target has been partitioned out. */
    double CoreDryMassKg=1500;
    FVector CoreDryCOMDatumM=FVector::ZeroVector;
    FVector CoreDryInertiaDiagonalKgM2=FVector(12700,75700,85500);
    FVector CoreDryInertiaOffDiagonalKgM2=FVector::ZeroVector;
    bool bCorePartitionValid=true;
    uint8 TanksCount=0;
    FAircraftFuelTankPhysics Tanks[AircraftLimits::MaxTanks];
};
struct FAircraftEngineSpoolPhysics
{
    int8 RotorSense=1;
    float RatedRPM = 8000.f;
    float IdlePercent = 25.f;
    float RotorInertiaKgM2 = 1.f;
    float AccelerationSeconds = 2.5f;
    float DecelerationSeconds = 2.5f;
    float CoastdownSeconds = 5.f;
    float WindmillPercentPerMps = 0.15f;
    float MaximumWindmillPercent = 20.f;
    float StarterTorqueNm = 400.f;
    float StarterDisengagePercent = 25.f;
    FAircraftCurveHandle TorqueCurve;
    FAircraftTableHandle TorqueMap;
    FAircraftEngineSpoolPhysics() = default;
    FAircraftEngineSpoolPhysics(float RPM,float Idle,float Acceleration,float Starter)
        : RatedRPM(RPM),IdlePercent(Idle),AccelerationSeconds(Acceleration),StarterTorqueNm(Starter) {}
};
struct FAircraftNozzleLookupPhysics
{
    float Constant=0;
    EAircraftNozzleInput Inputs[3]={EAircraftNozzleInput::ReferenceSpeed,EAircraftNozzleInput::Mach,EAircraftNozzleInput::Augmentation};
    FAircraftTableHandle Table;
};
struct FAircraftNozzleActuatorPhysics
{
    float MinimumPosition=0,MaximumPosition=1,OpeningRate=1,ClosingRate=1,SpringReturnRate=1;
    float MinimumAreaM2=1,MaximumAreaM2=1,LightoffMinimumPosition=0;
    FAircraftCurveHandle PositionToArea;
    FAircraftNozzleLookupPhysics Schedules[7]; // stopped, starting, dry, reverse/idle, priming, lighting, active
    FAircraftNozzleActuatorPhysics(){Schedules[4].Constant=Schedules[5].Constant=Schedules[6].Constant=1.f;}
};
struct FAircraftNozzlePhysics
{
    EAircraftNozzleGeometry Geometry=EAircraftNozzleGeometry::Fixed;
    EAircraftNozzleSupply Supply=EAircraftNozzleSupply::AlwaysAvailable;
    uint8 ReferenceShaft=0,PumpShaft=0;
    FAircraftNozzleActuatorPhysics Actuators[2];
    float PumpDriveRatio=1,RatedPumpRPM=12000,RatedPressurePsi=3000,ReliefPressurePsi=3000,MinimumOperatingPressurePsi=500;
    float BuildSeconds=.25f,DecaySeconds=.25f;
    FAircraftCurveHandle PressureCurve,IndicationCurve;
    FAircraftNozzleLookupPhysics IndicationMap,ThrustDeltaMap,FuelDeltaMap;
};
struct FAircraftAugmentationPhysics
{
    EAircraftAugmentationMode Mode=EAircraftAugmentationMode::Continuous;
    uint8 StageCount=0;
    float DemandThresholds[16]={},PowerFractions[16]={};
    FAircraftCurveHandle ThrustGainCurve,FuelGainCurve;
};
struct FAircraftEnginePhysicsConfig
{
    FAircraftNozzlePhysics Nozzle;
    FAircraftAugmentationPhysics Augmentation;
    uint8 SpoolCount=2;
    FAircraftEngineSpoolPhysics Spools[3] = { {}, {12000.f,55.f,1.5f,600.f}, {15000.f,55.f,1.5f,600.f} };
    float LightoffCorePercent = 15.f;
    float AfterburnerCoreThresholdPercent = 85.f;
    float AfterburnerMinimumThrottleFraction = 1.f;
    float SeizureBrakingTorqueNm = 5000.f;
    bool bReverseRequiresGroundContact = true;
    float MaximumReversePowerFraction = 0.5f;
    float JetReverseEffectiveness = 0.5f;
    float ReverserDeploySeconds = 1.f;
    float ReverserStowSeconds = 1.f;
    float ReverseIdleMarginPercent = 2.f;
    float ArcadeReverseIdlePowerMargin = 0.02f;
    float IdleOilPressurePsi = 30.f;
    float RatedOilPressurePsi = 80.f;
    float OilReliefPressurePsi = 100.f;
    float AccessoryDriveRatio = 1.f;
    float OilPressureResponseSeconds = 0.25f;
    FAircraftCurveHandle OilPressureCurve;
    float StartupEGTPeakCelsius = 650.f;
    float StartupTITPeakCelsius = 1000.f;
    float StartupThermalDecaySeconds = 3.f;
    float CrankshaftInertiaKgM2 = 0.3f;
    int8 CrankshaftRotorSense=1, GearboxRotationSense=1;
    FAircraftCurveHandle PropwashMixingCurve;
    float IdleCrankshaftRPM = 700.f;
    float CrankingLightoffRPM = 200.f;
    float CrankshaftStarterTorqueNm = 40.f;
    float ClosedThrottleMAPFraction = 0.35f;
    float ShaftFrictionNmPerRadPerSecond = 0.03f;
    float MaximumShaftTorqueNm = 1000.f;
    float IdleShaftPowerFraction = 0.05f;
    float ZeroThrustPitchRadians = -0.05f;
    float StaticReversePropellerCT = -0.10f;
    float StaticReversePropellerCQ = 0.018f;
    float HighPitchPropellerCT=0.20f;
    float HighPitchPropellerCQ=0.06f;
    float FeatheredPropellerCT=0.f;
    float FeatheredPropellerCQ=0.001f;
    float PropellerReferenceRadiusFraction = 0.7f;
    float GovernorIntegralLimitRPMSeconds = 1000.f;
    float FeatheredWindmillDragFraction = 0.15f;
    FAircraftTableHandle NetThrustMap;
    FAircraftTableHandle PropellerCTMap;
    FAircraftTableHandle PropellerCQMap;
    FAircraftTableHandle PistonTorqueMap;
    float InletPressureRecovery=1.f;
    float GearRatio=1.f;
    bool bReverseAvailable=false;
    float PropellerMinPitchRadians=0.f;
    float PropellerMaxPitchRadians=1.f;
    float ThermalTimeSeconds=1.f;
    EAircraftThrustDefinition ThrustDefinition = EAircraftThrustDefinition::NetReducedOrder;
    float CoreAirMassFlowKgPerSecond = 0.f;
    float ExhaustVelocityMps = 0.f;
    float PressureThrustN = 0.f;
    float MaxThrust = 10000.f;
    float ThrottleSpoolRate = 1.f;
    bool bHasAfterburner = false;
    float AfterburnerMultiplier = 1.f;
    FAircraftCurveHandle ThrustVsMachCurve;
    EAircraftEngineArchetype Archetype = EAircraftEngineArchetype::Turbofan;
    float AfterburnerPrimeSeconds = 1.5f;
    float AfterburnerLightSeconds = 0.25f;
    float AfterburnerFuelFlowKgPerSecond = 0.f;
    float PropellerDiameterM = 1.f;
    bool bFreeTurbine = false;
    bool bConstantSpeedPropeller = false;
    float IdleFuelFlowKgPerSecond = 0.05f;
    float TSFCKgPerNewtonSecond = 0.000021f;
    float BSFCKgPerJoule = 0.000000125f;
    float IdleEGTCelsius = 420.f;
    float MaxEGTCelsius = 920.f;
    float IdleTITCelsius = 650.f;
    float MaxTITCelsius = 1450.f;
    float MaximumShaftPowerW = 134000.f;
    float MaximumManifoldPressurePa = 101325.f;
    float CompressorPressureRatio = 1.f;
    FAircraftTableHandle CompressorPressureRatioMap;
    float ManifoldPressureTimeSeconds = 0.25f;
    EAircraftPropellerControl PropellerControl = EAircraftPropellerControl::None;
    float PropellerInertiaKgM2 = 1.f;
    float RatedPropellerRPM = 2500.f;
    float GovernorGain = 0.005f;
    float GovernorIntegralGain = 0.001f;
    float PropellerPitchSlewRadiansPerSecond = 0.5f;
    float FeatherPitchRadians = 1.45f;
    float ReversePitchRadians = -0.35f;
    float StaticPropellerCT = 0.10f;
    float StaticPropellerCQ = 0.018f;
    float WindmillDragAreaM2 = 0.5f;
    float WindmillDragCoefficient = 0.8f;
    float StoppedRotorDragCoefficient = 1.1f;
    float ExposedMountDragAreaM2 = 0.f;
};
struct FAircraftFidelityPhysicsConfig
{
    EFlightModel FlightModel = EFlightModel::SemiRealistic;
    bool bEnableAtmosphericWind = false;
    bool bEnableMultiStationAero = false;
    bool bUseSimpleArcadeSpool = true;
    bool bIgnoreAsymmetricThrustTorque = true;
    bool bAlignArcadeThrustWithBodyForward = true;
    bool bInfiniteFuel = true;
    float FlightPeriodSeconds = 0.01f;
    float EngineSurfacePeriodSeconds = 0.02f;
    float DiagnosticPeriodSeconds = 0.1f;
    float NetworkPeriodSeconds = 0.05f;
};
struct FAircraftGeometryPhysicsConfig
{
    uint8 StationsCount=0;
    FAircraftAeroStationConfigPhysics Stations[12];
    EAircraftSweepReference SweepReference=EAircraftSweepReference::LeadingEdge;

    float WingArea = 27.87f;
    float MeanAerodynamicChord_m = 3.f;
    float Wingspan_m = 9.45f;
    float TaperRatio = 1.f;
    float SweepRadians = 0.f;
    FVector RootLeadingEdgeM = FVector::ZeroVector;
    float HorizontalTailAreaM2 = 1.f;
    FVector HorizontalTailPositionM = FVector::ZeroVector;
    float VerticalTailAreaM2 = 1.f;
    FVector VerticalTailPositionM = FVector::ZeroVector;
};
struct FAircraftAeroDevicePhysics
{
    int32 DeviceId=0, StationIndex=-1;
    bool bEnabled=true;
    FVector PositionDatumFRDM=FVector::ZeroVector, ChordFRD=FVector(1,0,0);
    FVector SpanFRD=FVector(0,1,0), LiftNormalFRD=FVector(0,0,-1);
    float ReferenceAreaM2=1, ReferenceChordM=1;
    float ExtensionTimeSeconds=2, RetractionTimeSeconds=2;
    float AirbrakeCommandGain=1, RollCommandGain=0;
    float DragCoefficient=0, MomentCoefficient=0, LiftLossFraction=0;
    FAircraftTableHandle DragTable, MomentTable, LiftLossTable;
};
struct FAircraftAeroPhysicsConfig
{
    uint8 DevicesCount=0;
    FAircraftAeroDevicePhysics Devices[AircraftLimits::MaxAeroDevices];
    FVector CoefficientMomentOriginDatumFRDM=FVector::ZeroVector;
    bool bEnableDynamicStall=false;
    bool bEnableWakeLag=false;
    float SeparationTimeSeconds=0.1f;
    float DynamicStallAngleLagFactor=1.f;
    float DynamicStallMinimumTimeSeconds=0.015f;
    float DynamicStallOnsetRadians=0.314159f;
    float StationSeparationTransitionRadians=FMath::DegreesToRadians(8.f);
    float DynamicStallRecoveryRadians=0.244346f;
    float SeparatedLiftScale=0.65f;
    float DownwashZeroRadians=0.f;
    float DownwashGradient=0.32f;
    float WakeMinimumSpeedMps=5.f;
    float GroundEffectLiftSlopeIncrease=0.1f;
    float GroundEffectQueryResidualTolerance=0.0001f;
    float GroundEffectQueryReachM=0.f; // Derived once on GT from span and residual tolerance.
    float ResidualCD0=0.f, ResidualCYBeta=0.f;
    float ResidualClp=0.f, ResidualCmq=0.f, ResidualCnr=0.f;
    float ResidualCmAlpha=0.f, ResidualCnBeta=0.f;
    EAircraftFlapDragModel FlapDragModel=EAircraftFlapDragModel::IncrementalProfile;
    float MaximumAbsoluteLiftCoefficient=3.f;
    float MaximumDragCoefficient=3.f;
    float MaximumAbsoluteMomentCoefficient=2.f;
    FAircraftTableHandle LiftTable;
    FAircraftTableHandle DragTable;
    bool bDragTableIncludesControlProfileDrag=false;
    FAircraftTableHandle MomentTable;

    float GlobalAeroScale = 1.f;
    float CL_Zero = 0.05f;
    float CL_Alpha = 3.4f;
    FAircraftCurveHandle LiftCurve_AoA;
    FAircraftCurveHandle LiftCurve_Mach;
    float StallAoA_Degrees = 25.f;
    float StallAoA_FullDrop_Degrees = 35.f;
    float StallCL_RetainFraction = 0.35f;
    EStallBehavior StallBehavior = EStallBehavior::SoftDrop;
    float StallTorquePeak = 4000.f;
    float SoftDropPitchMomentFraction = 0.3f;
    float StallBuffetRollFrequency = 6.f;
    float StallBuffetPitchFrequency = 4.1f;
    float StallBuffetPitchFraction = 0.5f;
    float StallBuffetPitchPhaseOffset = 1.2f;
    float StallIntensityInterpRate = 3.f;
    float GroundEffectAltitude = 9.f;
    float GroundEffectMaxMultiplier = 1.15f;
    float FlapExtensionTimeSeconds = 3.f, FlapRetractionTimeSeconds = 3.f;
    float FlapCL_Max = 0.4f;
    float FlapCD_Max = 0.02f;
    float FlapCm_Max = 0.03f;
    float FlapStallAoAOffset = 2.f;
    FAircraftCurveHandle FlapCurve_CL;
    float CD_Parasitic = 0.0175f;
    float CD_InducedFactor = 0.13f;
    float CD_WaveDragPeak = 0.065f;
    float WaveDragMachPeak = 1.0f;
    float WaveDragWidth = 0.10f;
    float WaveDragSupersonicDecayScale=0.5f;
    bool bDragCurveMachIncludesWaveDrag=true;
    bool bStationDragTablesIncludeWaveDrag=false;
    FAircraftCurveHandle DragCurve_Mach;
    float AirbrakeExtensionTimeSeconds = 2.f, AirbrakeRetractionTimeSeconds = 2.f;
    float AirbrakeDragCoefficient = 0.25f;
    float AirbrakePitchMoment = 0.02f;
    float GearDownDragCD = 0.18f;
    float Cmq = -8.f;
    float Clp = -0.35f;
    float Cnr = -0.20f;
    float TrimAoA_Degrees = 3.f;
    float LongitudinalStaticStability = -0.1f;
    float DirectionalStability = 0.1f;
    float DihedralEffect = 0.05f;
    float SideForceDerivative = 0.94f;
    bool bEnableMachEffects = true;
    bool bEnableSideslipForces = true;
};
struct FAircraftSafetyPhysicsConfig
{
    float MaxStructuralG_Positive = 9.f;
    float MaxStructuralG_Negative = 3.f;
    float VNE_Speed = 686.f;
    EAircraftVNEAirspeedBasis VNEAirspeedBasis=EAircraftVNEAirspeedBasis::TAS;
    FAircraftCurveHandle OverspeedBuffetAmplitudeCurve;
    FVector OverspeedBuffetMomentCoefficients=FVector::ZeroVector;
    float OverspeedBuffetFrequencyHz=0;
};

struct FAircraftEngineSlotPhysics
{
    FVector MountPositionDatumFRDM=FVector::ZeroVector;
    FVector InletPositionDatumFRDM=FVector::ZeroVector;
    FVector ThrustAxisFRD=FVector::ForwardVector;
    FVector GimbalPitchAxisFRD=FVector::RightVector;
    FVector GimbalYawAxisFRD=FVector::UpVector;
    FVector RotorAxisFRD=FVector::ForwardVector;
    uint16 PropwashStationMask=0;
    float MaximumVectorPitchRadians=0, MaximumVectorYawRadians=0;
    uint16 FuelTankMask=0;
    EAircraftEngineStartCondition StartCondition=EAircraftEngineStartCondition::Cold;
    FAircraftEnginePhysicsConfig Engine;
};
struct FAircraftExecutionPlan { bool bSimpleAtmosphere=true, bWind=false, bLumpedAero=true, bSimpleSpool=true , bFixedMass=true; };
struct FAircraftTelemetryPolicy { float FlightPeriodSeconds=0.01f, EngineSurfacePeriodSeconds=0.02f, DiagnosticPeriodSeconds=0.1f, NetworkPeriodSeconds=0.05f; uint32 FieldMask=1; };
// Authoring names/aliases stay on GT. Resolved indices are scoped to configuration topology.
struct FAircraftDamageTargetPhysics
{
    FAircraftCurveHandle OverspeedDamageRateCurve;
    EAircraftDamageTargetType TargetType = EAircraftDamageTargetType::AeroStation;
    uint8 DomainIndex = 0;
    int16 ParentTargetIndex = -1;
    float StructuralMassKg = 0;
    bool bExplicitlyMassless = false;
    FVector StructuralCentroidDatumM = FVector::ZeroVector;
    FVector StructuralInertiaDiagonalKgM2 = FVector::ZeroVector;
    FVector StructuralInertiaOffDiagonalKgM2 = FVector::ZeroVector;
    FVector InboardAerodynamicCenterDatumFRDM = FVector::ZeroVector;
    float RaggedDragDeltaCD0 = 0, SeveredRootDragAreaM2 = 0;
    float FailureThreshold = 0.5f, LeakKgPerSecondAtFullDamage = 0;
    EAircraftSurfaceDamageMode SurfaceMode = EAircraftSurfaceDamageMode::DegradeAuthority;
    EAircraftEngineDamageMode EngineMode = EAircraftEngineDamageMode::DegradeThrust;
};
struct FAircraftDamagePhysicsConfig
{
    bool bSupportSurfacesDamage = false;
    uint8 TargetCount = 0;
    FAircraftDamageTargetPhysics Targets[AircraftLimits::MaxDamageTargets];
};
// Delivery uses monotonic absolute severity per target, coalesced from GT increments.
// Retransmit until ack; a packet is one atomic transaction tied to epoch/configuration revision.
// Monotonic cumulative dose within an epoch. GT differences once, then acks transport.
// Physical acceptance remains exclusively the ordinary damage transaction receipt.
struct FAircraftOverspeedDamageRequest
{
    uint64 Epoch=0, Revision=0, Sequence=0;
    uint8 Count=0;
    double TotalDose[AircraftLimits::MaxDamageTargets]{};
};
struct FAircraftDamageCommand
{
    uint8 TargetIndex = 0;
    float RequestedDamage = 0;
};
struct FAircraftDamageCommands
{
    uint64 Sequence = 0, ConfigurationRevision = 0;
    uint8 Count = 0;
    FAircraftDamageCommand Commands[AircraftLimits::MaxDamageTargets];
    void Reset() { Sequence = ConfigurationRevision = 0; Count = 0; }
};
struct FAircraftDamageTargetState
{
    float AppliedDamage = 0, JammedAngleRadians = 0;
    bool bJammed = false, bSevered = false;
};
struct FAircraftDamageState
{
    uint64 AcknowledgedSequence = 0;
    uint64 LossTransitionSequence = 0;
    FAircraftDamageTargetState Targets[AircraftLimits::MaxDamageTargets];
};

struct FAircraftPhysicsConfig
{
    uint64 Revision=0;
    uint32 SchemaVersion=1, TopologyHash=0;
    FAircraftExecutionPlan Execution;
    FAircraftTelemetryPolicy Telemetry;
    FVector DatumInBodyCm=FVector::ZeroVector;
    FAircraftFidelityPhysicsConfig Fidelity;
    FAircraftGeometryPhysicsConfig Geometry;
    FAircraftAeroPhysicsConfig Aerodynamics;
    FAircraftAtmospherePhysicsConfig Atmosphere;
    FAircraftControlPhysicsConfig Controls;
    FAircraftMassBalancePhysicsConfig MassBalance;
    FAircraftSafetyPhysicsConfig Safety;
    FAircraftDamagePhysicsConfig Damage;
    uint8 EngineCount=0;
    FAircraftEngineSlotPhysics Engines[AircraftLimits::MaxEngines];
    FAircraftCurveTablePoolPhysics Tables;
};
struct FAircraftEngineCommand
{
    float Throttle=0, Mixture=1, PropellerRPM=1, PropellerPitch=0;
    float ThrustVectorPitch=0, ThrustVectorYaw=0;
    bool bStarter=false, bIgnition=false, bCutoff=true, bFeather=false;
    float AugmentationFraction=0,PilotThrottle=0;
    float MaximumAugmentationPowerFraction=1.f; // allocation-only limiter; never pilot routing
    bool bPilotThrottlePresent=false;
};
struct FAircraftPropulsionEnvironment { bool bHasGroundContact=false; };
struct FAircraftEngineCommands { uint8 Count=0; FAircraftEngineCommand Engines[AircraftLimits::MaxEngines]; };
struct FAircraftFuelDemand
{
    uint8 Count=0;
    double RequestedKgPerSecond[AircraftLimits::MaxEngines]{};
    double TotalRequestedKgPerSecond=0;
};
struct FAircraftFuelSearchDiagnostics
{
    uint32 FeedRounds=0, Augmentations=0, AugmentationLimit=0, TransferRounds=0;
    bool bNonProgress=false, bCeilingExhausted=false;
};
struct FAircraftFuelAllocation
{
    FAircraftFuelSearchDiagnostics Diagnostics;
    uint8 Count=0;
    double DeliveredKgPerSecond[AircraftLimits::MaxEngines]{};
    double SourceMassKg[AircraftLimits::MaxEngines][AircraftLimits::MaxTanks]{};
    bool Starved[AircraftLimits::MaxEngines]{};
    double TotalReservedKg=0;
};
struct FAircraftEngineState
{
    float AppliedThrottle=0, AppliedPower=0, SpoolRadiansPerSecond[3]{}, PropellerRadiansPerSecond=0;
    float CrankshaftRadiansPerSecond=0, AccessoryRPM=0, OilPressurePsi=0;
    float NetThrustN=0, GrossThrustN=0, RamDragN=0;
    float RequestedFuelFlowKgPerSecond=0, FuelFlowKgPerSecond=0, AfterburnerFuelFlowKgPerSecond=0;
    float NozzlePositions[2]={},NozzleTargets[2]={},NozzleAreasM2[2]={};
    float NozzleHydraulicPressurePsi=0,NozzleIndicationPercent=0,RequestedAugmentation=0,AppliedAugmentation=0;
    float NozzleThrustDelta=0,NozzleFuelDelta=0;
    bool bNozzleSupplyAvailable=true,bNozzleLightoffReady=false;
    float AfterburnerTimer=0, NozzleAreaM2=0, EGT_C=15, TIT_C=15, MAP_Pa=0;
    float StartupElapsedSeconds=0, ReverserDeployPercent=0, ReversePropellerDemand=0;
    float PropellerPitchRadians=0, ShaftPowerW=0, ShaftTorqueNm=0, GovernorIntegral=0;
    float LastRotorAngularMomentum=0, InletRecovery=1.f;
    bool bRotorMomentumPrimed=false, bCombusting=false;
    EAircraftEngineOperatingState OperatingState=EAircraftEngineOperatingState::Off;
    EAircraftAfterburnerState AfterburnerState=EAircraftAfterburnerState::Unavailable;
    EAircraftReverserState ReverserState=EAircraftReverserState::Unavailable;
    uint32 StatusFlags=0, TransitionCounter=0;
};
enum class EAircraftFuelOperation : uint8 { SetMass, RefuelAll, Jettison, Attach };
struct FAircraftFuelCommand
{
    uint64 Sequence=0;
    EAircraftFuelOperation Operation=EAircraftFuelOperation::SetMass;
    int32 TankIndex=0;
    float Value=0;
};
struct FAircraftFuelCommands
{
    uint64 ConfigurationRevision=0;
    uint8 Count=0;
    FAircraftFuelCommand Commands[64];
    void Reset() { ConfigurationRevision=0; Count=0; }
};
struct FAircraftFuelTankState
{
    double FuelKg=0, ReservedKg=0, LeakedKg=0, DetachedFuelKg=0;
    bool bAttached=true, bFeedValveOpen=true;
};
struct FAircraftFuelState
{
    FAircraftFuelTankState Tanks[AircraftLimits::MaxTanks];
    bool TransferEnabled[32]{};
    bool bInitialized=false;
    double TotalLeakedKg=0, TotalDetachedFuelKg=0, TotalDumpedKg=0;
    uint64 AcknowledgedSequence=0;
};
struct FAircraftActuatorState
{
    float AngleRadians=0, DesiredRadians=0, HingeMomentNm=0, RemainingAuthority=1;
    uint32 Status=0;
};
/** LaggedFlowAlphaRadians is wrapped local fluid-flow history, excluding control incidence. */
struct FAircraftAeroStationState { float LaggedFlowAlphaRadians=0, Separation=0, Wake=0; };
struct FAircraftDrydenSecondOrderCache
{
    double A=0, Phi00=1, Phi01=0, Phi11=1;
    double Cholesky00=0, Cholesky10=0, Cholesky11=0;
    double Output0=0, Output1=0;
};
struct FAircraftDrydenState
{
    double Filters[5]={};
    double SpareNormal=0;
    bool bHasSpareNormal=false;
    double CachedDt=-1, CachedSpeed=-1;
    FVector CachedScaleM=FVector::ZeroVector;
    double LongitudinalDecay=1, LongitudinalNoise=0;
    FAircraftDrydenSecondOrderCache Lateral, Vertical;
    uint32 RNGState=1;
    int32 ConfiguredSeed=0;
};
struct FAircraftMassProperties
{
    double MassKg=0;
    FVector COMDatumM=FVector::ZeroVector;
    FVector InertiaDiagonalKgM2=FVector::ZeroVector;
    FVector InertiaOffDiagonalKgM2=FVector::ZeroVector;
    FVector PrincipalKgM2=FVector::ZeroVector;
    FQuat PrincipalOrientation=FQuat::Identity;
    bool bValid=false;
};
struct FAircraftMassApplicationState
{
    FAircraftMassProperties Applied;
    FAircraftMassProperties Reference;
    double ElapsedSinceApplication=0;
    bool bInitialized=false, bFault=false;
};
struct FAircraftPropwashField
{
    FVector VelocityAtStationFRDMps[AircraftLimits::MaxAeroStations]{};
};
struct FAircraftFuelCheckpoint
{
    uint64 Epoch=0, Revision=0, Step=0;
    uint32 LayoutHash=0;
    FAircraftFuelState Fuel;
    FAircraftMassApplicationState Mass;
    bool bValid=false;
};

/** Built-in controller memory only. Physical actuators, trim transport, mass, fuel,
 * propulsion, damage and aerodynamic histories remain in the callback state.
 * Kept as a base during conversion so existing physics telemetry keeps one owner. */
struct FAircraftBuiltInControlState
{
    FVector ControllerIntegral=FVector::ZeroVector;
    FVector ControllerCommand=FVector::ZeroVector;
    FVector AllocatedVirtualControl=FVector::ZeroVector;
    // Same unconstrained allocation scale, with unreachable demand retained.
    FVector AllocationTrackingReference=FVector::ZeroVector;
    // Feasible actuator targets minus allocated targets; excludes lag/slew.
    FVector ActuatorAuthorityLoss=FVector::ZeroVector;
    FVector PreviousControlError=FVector::ZeroVector;
    FVector FilteredControlMeasurement=FVector::ZeroVector;
    FVector AchievedVirtualControl=FVector::ZeroVector;
#if WITH_DEV_AUTOMATION_TESTS
    EAircraftControlLaw ActiveControlLaw=EAircraftControlLaw::SimpleRateDemand;
#endif
    uint32 ControlStatus=0, FCSTickCount=0, LawTransitionCounter=0;
    float AutoTrimPitchRadians=0, AutothrottleMinimum=0;
    FAircraftResolvedControlTrim AppliedControlTrim;
    float MeasuredCStar=0, DemandedCStar=0;
    bool bControlInitialized=false, bControlMeasurementInitialized=false;
    // Seed feedback at its next scheduled sample using current delivered angles.
    bool bPendingControlHandoff=false;
    bool bGroundControlInitialized=false, bGroundControlTarget=false;
    // Contact observed between control samples must still prime D at reentry.
    bool bPrimeControlDerivativeAfterGround=false;
    float GroundControlBlend=0.f, LastAirborneNormalLoadG=1.f;
    double GroundContactFreeSeconds=0;
    bool bAlphaProtectionActive=false, bAlphaFloorActive=false;
    double ControlElapsed=0;
    float DesiredRadians[AircraftLimits::MaxActuators]{};
};
static_assert(std::is_trivially_copyable_v<FAircraftBuiltInControlState>);
static_assert(sizeof(FAircraftBuiltInControlState) <= 64 * 1024);
static_assert(sizeof(FAircraftControlPhysicsConfig) <= 16 * 1024);

struct FAircraftPhysicsState : public FAircraftBuiltInControlState
{
    bool bUsesArcadeControl=false;
    FAircraftDamageState Damage;
    FAircraftOverspeedDamageRequest OverspeedDamage;
    FAircraftSafetyOutput Safety;
    double OverspeedBuffetPhase=0;
    float StallIntensity=0, BuffetRollPhase=0, BuffetPitchPhase=0;
    FAircraftEngineState Engines[AircraftLimits::MaxEngines];
    FAircraftFuelState Fuel;
    FAircraftActuatorState Actuators[AircraftLimits::MaxActuators];
    // Achieved normalized flap travel, owned by this callback across laws/revisions.
    double FlapFraction=0;
    // Achieved physical airbrake stroke, independent of FCS cadence and pilot intent.
    double AirbrakeFraction=0;
    double AeroDeviceFractions[AircraftLimits::MaxAeroDevices]{};
    float AeroDeviceCommands[AircraftLimits::MaxAeroDevices]{};
    FAircraftAeroStationState Stations[AircraftLimits::MaxAeroStations];
    FAircraftDrydenState Dryden;
    FAircraftMassApplicationState Mass;
    FAircraftPropwashField LastPropwash;
    FAircraftTrimState PilotTrim;
    float LastNormalLoadG=0, LastPropulsionYawMomentNm=0;
    double FlightElapsed=0, EngineElapsed=0, DiagnosticElapsed=0;
};
struct FAircraftStepContext
{
    double DtSeconds=0, SimulationTimeSeconds=0;
    uint64 Step=0, Revision=0;
    uint32 DiagnosticMask=0;
    // Absolute Chaos step-end time for scheduled weather; fixtures may use SimulationTimeSeconds.
    double SolverTimeSeconds=-1;
};
struct FAircraftBodyState
{
    FQuat Orientation=FQuat::Identity;
    FVector PositionWorldM=FVector::ZeroVector;
    FVector DatumWorldM=FVector::ZeroVector;
    FVector COMWorldM=FVector::ZeroVector;
    FVector COMDatumFRDM=FVector::ZeroVector;
    FVector VelocityWorldMps=FVector::ZeroVector;
    FVector AngularVelocityFRD=FVector::ZeroVector;
    FAircraftMassProperties Mass;
};
struct FAircraftForceMoment { FVector ForceBodyN=FVector::ZeroVector, MomentBodyNm=FVector::ZeroVector; };
enum class EAircraftAirDataField : uint32
{
    None=0, Atmosphere=1<<0, RelativeWind=1<<1, PressureAirspeed=1<<2, SurfaceAGL=1<<3, OutOfRange=1<<4
};
struct FAircraftAirData
{
    float GeometricAltitudeM=0, GeopotentialAltitudeM=0, AGLM=0, SurfaceHeightLowerBoundM=0;
    EAircraftSurfaceReference SurfaceReference=EAircraftSurfaceReference::Unavailable;
    float TAS=0, EAS=0, CAS=0, GroundSpeed=0;
    float Density=0, PressurePa=0, TemperatureK=0, SoundSpeed=0, Mach=0, DynamicPressure=0;
    float AlphaRadians=0, BetaRadians=0;
    FVector RelativeVelocityWorldMps=FVector::ZeroVector;
    FVector RelativeVelocityFRD=FVector::ZeroVector;
    uint32 ValidFields=0;
    bool Has(EAircraftAirDataField Field) const { return (ValidFields & uint32(Field)) != 0; }
};
struct FAircraftGroundSample
{
    bool bValid=false;
    FVector PointWorldM=FVector::ZeroVector, NormalWorld=FVector::UpVector, VelocityMps=FVector::ZeroVector;
    double TimeSeconds=0; // Original observation time, including during reuse.
    float FootprintM=0; // Retained metadata; never interpreted as a raycast's spatial coverage.
    EAircraftSurfaceReference Source=EAircraftSurfaceReference::Unavailable;
    float SearchDepthM=0;
    bool bQueryComplete=false, bStaticSurface=false;
};
struct FAircraftGroundSamples
{
    uint8 Count=0;
    FAircraftGroundSample Samples[AircraftLimits::MaxAeroStations];
};
struct FAircraftEnvironmentInput { FVector WindOffsetWorldMps=FVector::ZeroVector; };
struct FAircraftAtmosphereField
{
    FVector OriginWorldM=FVector::ZeroVector;
    FVector BaseVelocityWorldMps=FVector::ZeroVector;
    FVector AngularGustWorldRadiansPerSecond=FVector::ZeroVector;
};
struct FAircraftSurfaceState
{
    uint8 AeroDeviceCount=0;
    float AeroDeviceFractions[AircraftLimits::MaxAeroDevices]{};
    float PitchCommand=0, RollCommand=0, YawCommand=0, FlapFraction=0, AirbrakeFraction=0;
    bool bGearDown=true;
    uint8 Count=0;
    float AchievedRadians[AircraftLimits::MaxActuators]{};
    float StationIncidenceRadians[AircraftLimits::MaxAeroStations]{};
    FVector AchievedVirtualControl=FVector::ZeroVector;
};
struct FAircraftAtmosphereDiagnostics
{
    uint32 AtmosphereEvaluations=0, WindEvaluations=0, TurbulenceEvaluations=0, RandomSamples=0;
    uint32 NormalPairsGenerated=0, DrydenCacheBuilds=0;
};
struct FAircraftAeroStationDiagnostic
{
    int32 StationId=0;
    float Damage=0, EffectiveAreaM2=0, AlphaRadians=0, BetaRadians=0, CL=0, CD=0, Separation=0, DynamicPressurePa=0;
    FVector ForceBodyN=FVector::ZeroVector, MomentBodyNm=FVector::ZeroVector;
};
struct FAircraftAeroDiagnostics
{
    uint8 StationCount=0;
    uint32 StationEvaluations=0;
    FAircraftAeroStationDiagnostic Stations[AircraftLimits::MaxAeroStations];
};
struct FAircraftEventCommands
{
    FAircraftDamageCommands Damage;
    void Reset() { Damage.Reset(); }
};
struct FAircraftControlSystemPhysicsPacket
{
    FAircraftTrimOutput Trim;
    bool bUsesArcadeLoads=false;
    FVector VirtualDemand=FVector::ZeroVector;
    FVector AchievedVirtualControl=FVector::ZeroVector;
    FVector TrackingIntegrator=FVector::ZeroVector;
    float MeasuredNormalLoadG=0.f;
    float MeasuredCStar=0.f;
    float DemandedCStar=0.f;
    float GroundControlBlend=0.f;
    float CommandAgeSeconds=0.f;
    int32 StatusFlags=0;
    int32 FCSTickCount=0;
    int32 LawTransitionCounter=0;
};
struct FAircraftMassBalancePhysicsPacket
{
    int32 ValidFields=0;
    float TotalMassKg=0.f;
    float SimulatedMassKg=0.f;
    float FuelMassKg=0.f;
    uint8 TankCount=0;
    float TankFuelKg[AircraftLimits::MaxTanks]{};
    FVector CenterOfMassDatum_m=FVector::ZeroVector;
    FVector CenterOfMassLocal_cm=FVector::ZeroVector;
    FVector PrincipalInertia_kgm2=FVector::ZeroVector;
    FVector InertiaOffDiagonal_kgm2=FVector::ZeroVector;
    FQuat PrincipalOrientation=FQuat::Identity;
    float EffectiveGravity_mps2=9.80665f;
    float TotalGravityLoad_N=0.f;
    float LeakedFuelKg=0.f;
    float DetachedFuelKg=0.f;
    bool bMassApplicationFault=false;
};
struct FAircraftDamagePhysicsPacket
{
    bool bValid=false;
    int32 SeveredAeroStationMask=0, LostControlSurfaceMask=0, DetachedEngineMask=0, LostFuelTankMask=0, LostLandingGearMask=0;
    uint64 SimulationEpoch=0, ConfigurationRevision=0, AcknowledgedSequence=0, LossTransitionSequence=0;
    uint8 TargetCount=0;
    float AppliedSeverity[AircraftLimits::MaxDamageTargets]{};
    uint8 AppliedStatus[AircraftLimits::MaxDamageTargets]{};
};
struct FAircraftFlightPhysicsPacket
{
    FAircraftSafetyOutput Safety;
    FAircraftAirDataOutput AirData;
    FAircraftAeroOutput Aero;
    uint8 EngineCount=0, SurfaceCount=0, AeroDeviceCount=0;
    FAircraftAeroDeviceOutput AeroDevices[AircraftLimits::MaxAeroDevices];
    FAircraftEngineOutput Engines[AircraftLimits::MaxEngines];
    FAircraftSurfaceOutput Surfaces[AircraftLimits::MaxActuators];
    FAircraftControlSystemPhysicsPacket Controls;
    FAircraftMassBalancePhysicsPacket MassBalance;
    FAircraftDamagePhysicsPacket Damage;
    FAircraftAeroDiagnostics AeroDiagnostics;
    FAircraftSurfaceQueryDiagnostics SurfaceQueries;
    void Reset() { Safety={};AirData={};Aero={};EngineCount=SurfaceCount=AeroDeviceCount=0;Controls={};MassBalance={};Damage={};AeroDiagnostics={};SurfaceQueries={}; }
};
struct FAircraftGearPhysicsPacket
{
    uint8 WheelCount=0;
    FAircraftWheelPhysicsPacket Wheels[AircraftLimits::MaxGearWheels];
    bool bAnyWheelOnGround=false;
    uint16 WheelContactMask=0;
    float GroundSupportRatio=0;
    bool bSprungLoadEquilibriumValid=false;
    int32 NumWheelsOnGround=0;
    float AppliedSteeringCommand=0, AppliedLeftBrakePressure=0, AppliedRightBrakePressure=0;
    bool bParkingBrakeCommand=false;
    float EffectiveGravityMagnitude=9.80665f;
    void Reset() { WheelCount=0; bAnyWheelOnGround=false; WheelContactMask=0; GroundSupportRatio=0; bSprungLoadEquilibriumValid=false; NumWheelsOnGround=0; AppliedSteeringCommand=AppliedLeftBrakePressure=AppliedRightBrakePressure=0; bParkingBrakeCommand=false; EffectiveGravityMagnitude=9.80665f; }
};
static_assert(std::is_trivially_copyable_v<FAircraftInput>);
static_assert(std::is_trivially_copyable_v<FAircraftFlightInput>);
static_assert(std::is_trivially_copyable_v<FAircraftTrimState>);
static_assert(std::is_trivially_copyable_v<FAircraftTrimCheckpoint>);
static_assert(std::is_trivially_copyable_v<FAircraftEngineInput>);
static_assert(std::is_trivially_copyable_v<FAircraftGearInput>);
static_assert(std::is_trivially_copyable_v<FAircraftFuelInput>);
static_assert(sizeof(FAircraftPhysicsConfig)<=256*1024, "Snapshot exceeds the reviewed 256 KiB budget");
static_assert(std::is_trivially_copyable_v<FAircraftPhysicsConfig>);
static_assert(std::is_trivially_copyable_v<FAircraftPhysicsState>);
static_assert(std::is_trivially_copyable_v<FAircraftSafetyOutput>);
static_assert(std::is_trivially_copyable_v<FAircraftAirDataOutput>);
static_assert(std::is_trivially_copyable_v<FAircraftAeroOutput>);
static_assert(std::is_trivially_copyable_v<FAircraftEngineOutput>);
static_assert(std::is_trivially_copyable_v<FAircraftSurfaceOutput>);
static_assert(std::is_trivially_copyable_v<FAircraftAeroDeviceOutput>);
static_assert(std::is_trivially_copyable_v<FAircraftControlSystemPhysicsPacket>);
static_assert(std::is_trivially_copyable_v<FAircraftMassBalancePhysicsPacket>);
static_assert(std::is_trivially_copyable_v<FAircraftDamagePhysicsPacket>);
static_assert(std::is_trivially_copyable_v<FAircraftFlightPhysicsPacket>);
static_assert(std::is_trivially_copyable_v<FAircraftWheelPhysicsPacket>);
static_assert(std::is_trivially_copyable_v<FAircraftGearPhysicsPacket>);
static_assert(std::is_trivially_copyable_v<FAircraftWheelPhysicsConfig>);
static_assert(std::is_trivially_copyable_v<FGearWheelRuntimeState>);

static_assert(std::is_trivially_copyable_v<FAircraftEventCommands>);
static_assert(std::is_trivially_copyable_v<FAircraftDamageState>);
