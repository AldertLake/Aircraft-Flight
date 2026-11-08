// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftTableTypes.h"
#include "Engine/DataAsset.h"
#include "Common/AircraftDataTypes.h"
#include "Propulsion/AircraftEngineConfig.h"
#include "Atmosphere/AircraftAtmosphereTypes.h"
#include "Controls/AircraftControlTypes.h"
#include "Controls/AircraftControlLaw.h"
#include "MassBalance/AircraftMassBalanceTypes.h"
#include "Damage/AircraftDamageTypes.h"
#include "Aerodynamics/AircraftAeroDeviceTypes.h"
#include "FlightConfiguration.generated.h"

USTRUCT(BlueprintType)
struct FAircraftAeroStationConfig
{
    GENERATED_BODY()
    /** Stable aerodynamic-station identifier used by control surfaces, wake sources and damage targets. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Station Id"))
    int32 StationId=0;
    /** Classifies this station as wing or tail; wing role enables wing-specific ground effect. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Role", DisplayPriority="0"))
    EAircraftAeroStationRole Role=EAircraftAeroStationRole::Wing;
    /** Includes this station in the aerodynamic force and moment calculation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Enabled"))
    bool bEnabled=true;
    /** Position of this station or payload relative to the aircraft body datum, in metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Position Datum M"))
    FVector PositionDatumM=FVector::ZeroVector;
    /** Rotates the station's local lift, drag and AoA axes relative to the aircraft body. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Orientation"))
    FQuat Orientation=FQuat::Identity;
    /** Planform area used to turn local aerodynamic coefficients into force, in square metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Area (m2)"))
    float AreaM2=1.f;
    /** Local reference chord used for station moment and dynamic-stall lag, in metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Chord M"))
    float ChordM=1.f;
    /** Zero derives a surface aspect ratio from the owning analytical geometry. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Aspect Ratio"))
    float AspectRatio=0.f;
    /** Indices of upstream stations whose wake affects this station's local airflow. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Wake Source Indices"))
    TArray<int32> WakeSourceIndices;
    /** Station lift coefficient at zero local angle of attack. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="CL0"))
    float CL0=0.f;
    /** Change in station lift coefficient per radian of local angle of attack. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Lift Curve Slope (CL Alpha)"))
    float CLAlphaPerRadian=4.5f;
    /** Station profile drag coefficient before induced and flap drag are added. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="CD0"))
    float CD0=0.01f;
    /** Multiplies squared lift coefficient to estimate this station's induced drag. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Induced Drag Factor", EditCondition="!bDragTableIncludesInducedDrag", EditConditionHides))
    float InducedDragFactor=0.08f;
    /** Change in station side-force coefficient per radian of sideslip. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Side Force Sideslip Derivative (CY Beta)"))
    float CYBetaPerRadian=0.f;
    /** Station pitch-moment coefficient at zero local angle of attack. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Cm0"))
    float Cm0=0.f;
    /** Change in station pitch-moment coefficient per radian of local AoA. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Pitch Moment AoA Derivative (Cm Alpha)"))
    float CmAlphaPerRadian=0.f;
    /** X/Y/Z are pitch/roll/yaw command contributions to local incidence, radians at full command. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Control", meta=(DisplayName="Control Input To Incidence (rad)"))
    FVector ControlInputToIncidenceRadians=FVector::ZeroVector;
    /** Profile CD per squared effective incidence for the actuator-free command path, referenced to station area. Provisional calibration. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Control", meta=(ClampMin="0", DisplayName="Fallback Control Profile Drag (1/rad2)"))
    float FallbackControlProfileDragCoefficientPerRadianSquared=0.1f;
    /** Scales shared flap lift, drag, intrinsic pitch moment and stall-onset/recovery shift at this station. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|High Lift", meta=(ClampMin="0.0", DisplayName="Flap Effectiveness"))
    float FlapEffectiveness=0.f;
    /** Scales how strongly upstream wake changes this station's relative airflow. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Wake", meta=(ClampMin="0.0", DisplayName="Wake Influence"))
    float WakeInfluence=1.f;
    /** Applies terrain-based ground effect to a wing-role station. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Ground Effect", meta=(DisplayName="Enable Ground Effect", EditCondition="Role == EAircraftAeroStationRole::Wing", EditConditionHides))
    bool bEnableGroundEffect=true;
    /** Optional aerodynamic lift coefficient grid; an empty grid uses the analytic lift model. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Lift Table"))
    FAircraftRegularTable LiftTable;
    /** Optional aerodynamic drag coefficient grid; an empty grid uses the analytic drag model. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Drag Table"))
    FAircraftRegularTable DragTable;
    /** This table supplies primary-control profile drag. Requires a nonempty 3D alpha/Mach/incidence grid; suppresses the analytic control increment. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Drag Table Includes Control Profile Drag"))
    bool bDragTableIncludesControlProfileDrag=false;
    /** When true, DragTable already contains induced drag; the station path will not add it again. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Drag Table Includes Induced Drag"))
    bool bDragTableIncludesInducedDrag=false;
    /** Optional aerodynamic pitch-moment coefficient grid; an empty grid uses the analytic moment model. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Moment Table"))
    FAircraftRegularTable MomentTable;
};

USTRUCT(BlueprintType)
struct FAircraftFidelitySettings
{
    GENERATED_BODY()
    /** Selects the authoring preset. Changing this in the editor applies its defaults once; later field edits are preserved at bake. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flight Model", DisplayPriority="0"))
    EFlightModel FlightModel = EFlightModel::SemiRealistic;
    /** Enables mean wind, shear, turbulence and gusts from the atmosphere settings. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Enable Atmospheric Wind"))
    bool bEnableAtmosphericWind = false;
    /** Uses physical per-station aerodynamic forces instead of the lumped aerodynamic model. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Enable Multi-Station Aerodynamics"))
    bool bEnableMultiStationAero = false;
    /** Uses the inexpensive throttle interpolation and thrust path instead of the physical engine spool model. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Use Simple Arcade Engine Spool"))
    bool bUseSimpleArcadeSpool = true;
    /** Suppresses torque from off-centre engine thrust when enabled. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Ignore Asymmetric Thrust Torque"))
    bool bIgnoreAsymmetricThrustTorque = true;
    /** Forces the simple-spool thrust axis to aircraft forward instead of the installed engine mount axis. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Align Arcade Thrust With Body Forward", EditCondition="bUseSimpleArcadeSpool", EditConditionHides))
    bool bAlignArcadeThrustWithBodyForward = true;
    /** Supplies engines without depleting tank inventory; authored tanks can still contribute to mass. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Infinite Fuel"))
    bool bInfiniteFuel = true;
    /** Default publication cadence of flight and control telemetry; it does not set Chaos solver Dt. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flight Period (s)"))
    float FlightPeriodSeconds = 0.01f;
    /** Publication cadence of engine and surface telemetry; it does not set engine integration Dt. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Engine Surface Period (s)"))
    float EngineSurfacePeriodSeconds = 0.02f;
    /** Cadence of optional detailed telemetry, independent of the physics solver rate. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Diagnostic Period (s)"))
    float DiagnosticPeriodSeconds = 0.1f;
    /** Server cockpit-state replication target cadence. Debug/configuration payloads are never included. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Network Period (s)"))
    float NetworkPeriodSeconds = 0.05f;
};

USTRUCT(BlueprintType)
struct FAircraftGeometrySettings
{
    GENERATED_BODY()
    /** Explicit physical aerodynamic stations. When empty, conventional stations can be generated from geometry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stations"))
    TArray<FAircraftAeroStationConfig> Stations;
    /** Generates two wings and horizontal/vertical tails when no explicit stations are authored. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Generate Conventional Stations When Empty"))
    bool bGenerateConventionalStationsWhenEmpty=true;
    /** Chooses whether authored sweep is measured at the leading edge or quarter chord of generated wings. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Sweep Reference", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    EAircraftSweepReference SweepReference=EAircraftSweepReference::LeadingEdge;

    /** Wing reference area in square metres; also normalizes lift, drag and control authority. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Wing Area"))
    float WingArea = 27.87f;
    /** Reference chord in metres for aerodynamic moments and generated-station geometry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Mean Aerodynamic Chord (m)"))
    float MeanAerodynamicChord_m = 3.f;
    /** Reference span in metres for roll/yaw moments and generated-station geometry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Wingspan (m)"))
    float Wingspan_m = 9.45f;
    /** Generated wing tip-chord/root-chord ratio; controls the analytical spanwise shape. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Taper Ratio", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    float TaperRatio = 1.f;
    /** Generated wing sweep angle at the selected sweep reference, in radians. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Sweep (rad)", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    float SweepRadians = 0.f;
    /** Generated wing root leading-edge position in body-datum metres; affects aerodynamic moment arms. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Root Leading Edge M", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    FVector RootLeadingEdgeM = FVector::ZeroVector;
    /** Planform area of the generated horizontal-tail aerodynamic station. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Horizontal Tail Area (m2)", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    float HorizontalTailAreaM2 = 1.f;
    /** Generated horizontal-tail aerodynamic-centre position relative to body datum. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Horizontal Tail Position M", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    FVector HorizontalTailPositionM = FVector::ZeroVector;
    /** Planform area of the generated vertical-tail aerodynamic station. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Vertical Tail Area (m2)", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    float VerticalTailAreaM2 = 1.f;
    /** Generated vertical-tail aerodynamic-centre position relative to body datum. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Vertical Tail Position M", EditCondition="bGenerateConventionalStationsWhenEmpty", EditConditionHides))
    FVector VerticalTailPositionM = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct FAircraftAeroSettings
{
    GENERATED_BODY()
    /** Unreal body-datum application point for physical-station residual forces and coefficient moments. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Coefficient Moment Origin Datum M"))
    FVector CoefficientMomentOriginDatumM=FVector::ZeroVector;
    /** Enables local flow-angle lag, separation memory and hysteresis on physical stations; achieved control incidence remains independent. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Enable Dynamic Stall"))
    bool bEnableDynamicStall=false;
    /** Enables transport delay in the wake/downwash applied to downstream stations. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Enable Wake Lag"))
    bool bEnableWakeLag=false;
    /** Time constant for dynamic-stall separation to approach its current equilibrium. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Separation Time (s)", EditCondition="bEnableDynamicStall", EditConditionHides))
    float SeparationTimeSeconds=0.1f;
    /** Scales chord/airspeed lag in the local fluid-flow alpha state, before achieved control incidence. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Dynamic Stall", meta=(ClampMin="0.0", DisplayName="Dynamic Stall Angle Lag Factor", EditCondition="bEnableDynamicStall", EditConditionHides))
    float DynamicStallAngleLagFactor=1.f;
    /** Lower bound on the dynamic-stall AoA lag time constant. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Dynamic Stall", meta=(ClampMin="0.001", Units="s", DisplayName="Dynamic Stall Minimum Time (s)", EditCondition="bEnableDynamicStall", EditConditionHides))
    float DynamicStallMinimumTimeSeconds=0.015f;
    /** AoA where station separation starts; also used by steady separation when dynamic stall is off. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Dynamic Stall", meta=(Units="deg", DisplayName="Dynamic Stall Onset (deg)"))
    float DynamicStallOnsetDegrees=18.f;
    /** AoA interval from station separation onset to fully separated flow in both static and dynamic modes. Default 8 degrees is provisional calibration. Clean/full-flap onset plus width must not exceed 90 degrees. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Dynamic Stall", meta=(ClampMin="0.0", Units="deg", DisplayName="Station Separation Transition (deg)"))
    float StationSeparationTransitionDegrees=8.f;
    /** AoA below which a separated station begins dynamic-stall recovery. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Dynamic Stall", meta=(Units="deg", DisplayName="Dynamic Stall Recovery (deg)", EditCondition="bEnableDynamicStall", EditConditionHides))
    float DynamicStallRecoveryDegrees=14.f;
    /** Scales the separated-flow lift model at high station AoA. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Dynamic Stall", meta=(ClampMin="0.0", DisplayName="Separated Lift Scale"))
    float SeparatedLiftScale=0.65f;
    /** Baseline wake/downwash angle applied to downstream physical stations. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Wake", meta=(Units="rad", DisplayName="Downwash Zero (rad)"))
    float DownwashZeroRadians=0.f;
    /** Change in wake/downwash angle per radian of upstream station AoA. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Wake", meta=(DisplayName="Downwash Gradient"))
    float DownwashGradient=0.32f;
    /** Minimum convection speed used to bound wake transport delay. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Wake", meta=(ClampMin="0.1", Units="m/s", DisplayName="Wake Minimum Speed (m/s)", EditCondition="bEnableWakeLag", EditConditionHides))
    float WakeMinimumSpeedMps=5.f;
    /** Additional near-ground lift slope for physical wing stations. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Ground Effect", meta=(ClampMin="0.0", DisplayName="Ground Effect Lift Slope Increase"))
    float GroundEffectLiftSlopeIncrease=0.1f;
    /** Maximum omitted induced-ground-effect influence outside the station query neighborhood. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Ground Effect", meta=(ClampMin="0.0000001", ClampMax="0.01", DisplayName="Ground Effect Query Residual Tolerance"))
    float GroundEffectQueryResidualTolerance=0.0001f;
    /** Aircraft-wide profile drag left after physical station drag is summed. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Residual CD0"))
    float ResidualCD0=0.f;
    /** Aircraft-wide side-force derivative left after station side forces are summed. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Residual CY Beta"))
    float ResidualCYBeta=0.f;
    /** Residual roll-rate damping coefficient in physical-station mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Residual Clp"))
    float ResidualClp=0.f;
    /** Residual pitch-rate damping coefficient in physical-station mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Residual Cmq"))
    float ResidualCmq=0.f;
    /** Residual yaw-rate damping coefficient in physical-station mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Residual Cnr"))
    float ResidualCnr=0.f;
    /** Residual pitch-stability derivative in physical-station mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Residual Cm Alpha"))
    float ResidualCmAlpha=0.f;
    /** Residual directional-stability derivative in physical-station mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Residual Cn Beta"))
    float ResidualCnBeta=0.f;
    /** Chooses whether flap drag is added to profile drag or treated as part of total drag. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Flap Drag Model"))
    EAircraftFlapDragModel FlapDragModel=EAircraftFlapDragModel::IncrementalProfile;
    /** Clamps the magnitude of physical-station lift coefficients after all increments. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(ClampMin="0.1", DisplayName="Maximum Absolute Lift Coefficient"))
    float MaximumAbsoluteLiftCoefficient=3.f;
    /** Upper bound for physical-station drag coefficients. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(ClampMin="0.01", DisplayName="Maximum Drag Coefficient"))
    float MaximumDragCoefficient=3.f;
    /** Clamps physical-station aerodynamic moment coefficients. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(ClampMin="0.01", DisplayName="Maximum Absolute Moment Coefficient"))
    float MaximumAbsoluteMomentCoefficient=2.f;
    /** Optional per-station lift coefficient fallback grid (alpha, Mach, incidence); station grids override it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Lift Table"))
    FAircraftRegularTable LiftTable;
    /** Optional per-station profile drag coefficient fallback grid (alpha, Mach, incidence); station grids override it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Drag Table"))
    FAircraftRegularTable DragTable;
    /** This table supplies primary-control profile drag. Requires a nonempty 3D alpha/Mach/incidence grid; suppresses the analytic control increment. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Drag Table Includes Control Profile Drag"))
    bool bDragTableIncludesControlProfileDrag=false;
    /** Optional per-station pitch-moment coefficient fallback grid (alpha, Mach, incidence); station grids override it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Moment Table"))
    FAircraftRegularTable MomentTable;

    /** Multiplies aerodynamic forces and moments in both lumped and station models. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Global Aero Scale", ClampMin="0"))
    float GlobalAeroScale = 1.f;
    /** Lumped-mode lift coefficient at zero angle of attack. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Zero-AoA Lift Coefficient (CL0)"))
    float CL_Zero = 0.05f;
    /** Lumped-mode lift coefficient change per radian of angle of attack. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Lift Curve Slope (CL Alpha)"))
    float CL_Alpha = 3.4f;
    /** Optional lumped lift multiplier versus angle of attack; empty uses the authored CL slope. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Lift Curve Ao A"))
    FRuntimeFloatCurve LiftCurve_AoA;
    /** Optional lumped lift multiplier versus Mach when Mach effects are enabled. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Lift Curve Mach", EditCondition="bEnableMachEffects", EditConditionHides))
    FRuntimeFloatCurve LiftCurve_Mach;
    /** Angle of attack where the lumped lift model begins to stall. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Ao A  (deg)"))
    float StallAoA_Degrees = 25.f;
    /** Angle of attack where the lumped model reaches its retained-lift floor. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Ao A Full Drop  (deg)"))
    float StallAoA_FullDrop_Degrees = 35.f;
    /** Fraction of pre-stall lift retained beyond the full-drop AoA in lumped mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall CL Retain Fraction"))
    float StallCL_RetainFraction = 0.35f;
    /** Selects lumped-mode stall torque behavior; non-Custom flight presets overwrite it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Behavior", EditCondition="FlightModel == EFlightModel::Custom"))
    EStallBehavior StallBehavior = EStallBehavior::SoftDrop;
    /** Peak additional aerodynamic torque used by the selected lumped stall response. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Torque Peak", EditCondition="StallBehavior != EStallBehavior::None", EditConditionHides))
    float StallTorquePeak = 4000.f;
    /** Pitch-moment fraction of stall torque in Soft Drop mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Soft Drop Pitch Moment Fraction", EditCondition="StallBehavior == EStallBehavior::SoftDrop", EditConditionHides))
    float SoftDropPitchMomentFraction = 0.3f;
    /** Roll-axis buffet oscillation frequency in Spin Entry mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Buffet Roll Frequency", EditCondition="StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetRollFrequency = 6.f;
    /** Pitch-axis buffet oscillation frequency in Spin Entry mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Buffet Pitch Frequency", EditCondition="StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetPitchFrequency = 4.1f;
    /** Pitch-axis share of stall buffet torque in Spin Entry mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Buffet Pitch Fraction", EditCondition="StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetPitchFraction = 0.5f;
    /** Pitch buffet phase offset relative to roll buffet in Spin Entry mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Buffet Pitch Phase Offset", EditCondition="StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetPitchPhaseOffset = 1.2f;
    /** Response rate of the lumped stall-intensity state. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Stall Intensity Interp Rate"))
    float StallIntensityInterpRate = 3.f;
    /** Height above ground below which lumped lift receives the ground-effect multiplier. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Ground Effect Altitude"))
    float GroundEffectAltitude = 9.f;
    /** Maximum lumped lift multiplier at zero ground clearance. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Ground Effect Max Multiplier", EditCondition="GroundEffectAltitude > 0", EditConditionHides))
    float GroundEffectMaxMultiplier = 1.15f;
    /** Powered flap drive full-stroke extension time, seconds. Positive finite; independent of FCS sample rate. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft|High Lift", meta=(ClampMin="0.001", Units="s", DisplayName="Flap Extension Time"))
    float FlapExtensionTimeSeconds = 3.f;
    /** Powered flap drive full-stroke retraction time, seconds. Existing position survives live calibration changes. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft|High Lift", meta=(ClampMin="0.001", Units="s", DisplayName="Flap Retraction Time"))
    float FlapRetractionTimeSeconds = 3.f;
    /** Maximum additional lift coefficient at full flap deflection. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flap CL Max"))
    float FlapCL_Max = 0.4f;
    /** Maximum additional drag coefficient at full flap deflection. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flap CD Max"))
    float FlapCD_Max = 0.02f;
    /** Full-flap intrinsic pitch coefficient. Positive means nose down in both aero paths; station mode scales by FlapEffectiveness. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flap Cm Max"))
    float FlapCm_Max = 0.03f;
    /** Full-flap reduction of lumped stall onset and station onset/recovery, degrees. Station shift scales by FlapEffectiveness; signed values are supported. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flap Stall Ao A Offset"))
    float FlapStallAoAOffset = 2.f;
    /** Optional flap-lift response curve versus flap fraction; empty uses a linear fraction. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flap Curve CL"))
    FRuntimeFloatCurve FlapCurve_CL;
    /** Baseline lumped parasite-drag coefficient before induced and wave drag. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Parasitic Drag Coefficient (CD0)"))
    float CD_Parasitic = 0.0175f;
    /** Multiplies squared lift coefficient for lumped induced drag. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Induced Drag Factor"))
    float CD_InducedFactor = 0.13f;
    /** Peak transonic wave-drag coefficient when Mach effects are enabled. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Peak Wave Drag Coefficient", EditCondition="bEnableMachEffects", EditConditionHides))
    float CD_WaveDragPeak = 0.065f;
    /** Mach number of the shared analytic wave-drag peak in both aerodynamic modes. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Wave Drag Mach Peak", EditCondition="bEnableMachEffects", EditConditionHides))
    float WaveDragMachPeak = 1.0f;
    /** Positive Mach width of the sub-peak Gaussian rise and smooth supersonic join. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Wave Drag Width", EditCondition="bEnableMachEffects", EditConditionHides))
    float WaveDragWidth = 0.10f;
    /** Positive scale of the regularized supersonic inverse-Mach tail. Default 0.5 is a provisional engineering calibration, not measured aircraft data. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0.001", DisplayName="Wave Drag Supersonic Decay Scale", EditCondition="bEnableMachEffects", EditConditionHides))
    float WaveDragSupersonicDecayScale=0.5f;
    /** A valid lumped DragCurve_Mach already includes wave drag. False adds the shared analytic wave term to the curve. Empty curves always use the analytic term. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Drag Curve Mach Includes Wave Drag", EditCondition="bEnableMachEffects", EditConditionHides))
    bool bDragCurveMachIncludesWaveDrag=true;
    /** The complete station drag-table dataset supplies whole-aircraft wave drag. True suppresses the single aircraft analytic term; requires active Mach-dependent drag data. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Physical Aero", meta=(DisplayName="Station Drag Tables Include Wave Drag", EditCondition="bEnableMachEffects", EditConditionHides))
    bool bStationDragTablesIncludeWaveDrag=false;
    /** Optional complete clean lumped drag coefficient versus Mach; replaces parasite and induced drag. Wave ownership is explicit below. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Drag Curve Mach", EditCondition="bEnableMachEffects", EditConditionHides))
    FRuntimeFloatCurve DragCurve_Mach;
    /** Powered full-stroke extension time; provisional generic default, not aircraft-specific data. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft|Airbrake", meta=(ClampMin="0.001", Units="s", DisplayName="Airbrake Extension Time"))
    float AirbrakeExtensionTimeSeconds = 2.f;
    /** Powered full-stroke retraction time; travel to a partial command uses the same drive speed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft|Airbrake", meta=(ClampMin="0.001", Units="s", DisplayName="Airbrake Retraction Time"))
    float AirbrakeRetractionTimeSeconds = 2.f;
    /** Optional independently travelling airbrakes/spoilers (maximum 16). Nonempty replaces the reduced whole-aircraft airbrake loads. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft|Airbrake", meta=(DisplayName="Aerodynamic Devices"))
    TArray<FAircraftAeroDeviceConfig> Devices;
    /** Nonnegative drag coefficient increment at full airbrake deployment. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0.0", DisplayName="Airbrake Drag Coefficient"))
    float AirbrakeDragCoefficient = 0.25f;
    /** Pitch-moment coefficient increment at full airbrake deployment. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Airbrake Pitch Moment"))
    float AirbrakePitchMoment = 0.02f;
    /** Drag coefficient added while landing gear is down. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Gear Down Drag CD"))
    float GearDownDragCD = 0.18f;
    /** Lumped pitch-rate damping derivative. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Cmq"))
    float Cmq = -8.f;
    /** Lumped roll-rate damping derivative. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Clp"))
    float Clp = -0.35f;
    /** Lumped yaw-rate damping derivative. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Cnr"))
    float Cnr = -0.20f;
    /** Reference AoA for lumped static-stability moment calculations. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Trim Ao A  (deg)"))
    float TrimAoA_Degrees = 3.f;
    /** Flight-model preset tracking member for conditional property editing. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flight Model Mode", EditCondition="false", EditConditionHides))
    EFlightModel FlightModel = EFlightModel::SemiRealistic;
    /** Lumped pitch-moment slope versus AoA; flight-model presets can overwrite it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Longitudinal Static Stability", EditCondition="FlightModel == EFlightModel::Custom"))
    float LongitudinalStaticStability = -0.1f;
    /** Lumped yaw restoring moment versus sideslip; flight-model presets can overwrite it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Directional Stability", EditCondition="FlightModel == EFlightModel::Custom"))
    float DirectionalStability = 0.1f;
    /** Lumped roll restoring moment due to sideslip. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Dihedral Effect"))
    float DihedralEffect = 0.05f;
    /** Lumped lateral-force response to sideslip. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Side Force Derivative", EditCondition="bEnableSideslipForces", EditConditionHides))
    float SideForceDerivative = 0.94f;
    /** Enables lumped lift/drag Mach curves and wave drag; non-Custom flight presets overwrite it. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Enable Mach Effects", EditCondition="FlightModel == EFlightModel::Custom"))
    bool bEnableMachEffects = true;
    /** Enables lumped aerodynamic side force from sideslip; non-Custom flight presets overwrite it. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Enable Sideslip Forces", EditCondition="FlightModel == EFlightModel::Custom"))
    bool bEnableSideslipForces = true;
};

USTRUCT(BlueprintType)
struct FAircraftSafetySettings
{
    GENERATED_BODY()
    /** Positive structural G threshold used by arcade authority reduction. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Max Structural G Positive"))
    float MaxStructuralG_Positive = 9.f;
    /** Negative structural G magnitude used by arcade authority reduction. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Max Structural G Negative"))
    float MaxStructuralG_Negative = 3.f;
    /** Never-exceed speed in the selected airspeed basis; warning is independent of control law. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Never Exceed Speed (m/s)"))
    float VNE_Speed = 686.f;
    /** Selects true, calibrated or equivalent airspeed for the never-exceed limit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="VNE Airspeed Basis")) EAircraftVNEAirspeedBasis VNEAirspeedBasis = EAircraftVNEAirspeedBasis::TAS;
    /** Speed/VNE -> nonnegative buffet amplitude; empty disables buffet. Zero through ratio one. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Overspeed Buffet Amplitude Curve")) FRuntimeFloatCurve OverspeedBuffetAmplitudeCurve;
    /** FRD roll/pitch/yaw moment coefficients, scaled by q*S*(span,chord,span). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Overspeed Buffet Moment Coefficients")) FVector OverspeedBuffetMomentCoefficients = FVector::ZeroVector;
    /** Frequency of the reduced-order unsteady load model; this is not an aeroelastic flutter solver. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Overspeed Buffet Frequency (Hz)")) float OverspeedBuffetFrequencyHz = 0.f;
};

USTRUCT(BlueprintType)
struct FFlightConfiguration
{
    GENERATED_BODY()
    /** Prepared native providers; each entry supplies one ControlLaw or reusable Profile. */
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Aircraft|Control Laws", meta=(DisplayName="Control Laws", ToolTip="Prepared native flight-control providers. Each named entry supplies exactly one ControlLaw or reusable Profile.")) TArray<FAircraftControlLawEntry> ControlLaws;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Aircraft|Control Laws", meta=(DisplayName="Default Control Law", GetOptions="GetControlLawNameOptions", ToolTip="Required roster entry selected when no explicit control-law override is present. Choose a configured name; None leaves this required selection unset.")) FName DefaultControlLaw;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Aircraft|Control Laws", meta=(DisplayName="Fallback Control Law", GetOptions="GetControlLawNameOptions", ToolTip="Required compatible roster entry activated after an evaluator failure or invalid output. Choose a configured name; None leaves this required selection unset.")) FName FallbackControlLaw;
    /** High-level flight-model, physical fidelity and publication-rate settings. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Fidelity"))
    FAircraftFidelitySettings Fidelity;
    /** Aircraft reference dimensions and optional physical aerodynamic stations. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Geometry"))
    FAircraftGeometrySettings Geometry;
    /** Lumped and physical aerodynamic coefficients, tables and response settings. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Aerodynamics"))
    FAircraftAeroSettings Aerodynamics;
    /** Atmospheric density, gravity, wind, turbulence and ground-sample settings. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Atmosphere"))
    FAircraftAtmosphereSettings Atmosphere;
    /** Pilot input shaping, trim motors, allocation and physical actuators. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Controls"))
    FAircraftControlSettings Controls;
    /** Dry mass, fuel, payload and dynamic centre-of-mass settings. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Mass Balance"))
    FAircraftMassBalanceSettings MassBalance;
    /** Structural G thresholds and optional aerodynamic-force clamp. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Safety"))
    FAircraftSafetySettings Safety;
    /** Authoring for detachable physical damage targets and bone mappings. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Damage"))
    FAircraftDamageSettings Damage;
    /** Installed engines in index order, mounts and engine data assets. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Engines"))
    TArray<FAircraftEngineSlot> Engines;
    /** Offset of the flight body datum from the mesh body frame, in centimetres. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Datum In Body Cm"))
    FVector DatumInBodyCm = FVector::ZeroVector;
    void ApplyFlightModelPreset()
    {
        Atmosphere.FlightModel = Fidelity.FlightModel;
        Aerodynamics.FlightModel = Fidelity.FlightModel;
        Controls.FlightModel = Fidelity.FlightModel;

        switch (Fidelity.FlightModel)
        {
        case EFlightModel::Custom: return;

        case EFlightModel::Arcade:
            Atmosphere.bApplyGravity = true;
            Atmosphere.GravityScale = 0.5f;
            Atmosphere.bAltitudeAffectsDensity = false;
            Aerodynamics.bEnableMachEffects = false;
            Aerodynamics.bEnableSideslipForces = false;
            Controls.bGLoadControlReduction = false;
            Controls.AutoLevelRollStrength = 0.6f;
            Controls.AutoLevelPitchStrength = 0.4f;
            Controls.CoordinatedTurnAssist = 0.2f;
            Aerodynamics.LongitudinalStaticStability = -0.3f;
            Aerodynamics.DirectionalStability = 0.5f;
            Aerodynamics.StallBehavior = EStallBehavior::None;
            Controls.ControlResponseGain = 8.f;
            break;

        case EFlightModel::SemiRealistic:
            Atmosphere.bApplyGravity = true;
            Atmosphere.GravityScale = 1.f;
            Atmosphere.bAltitudeAffectsDensity = true;
            Aerodynamics.bEnableMachEffects = true;
            Aerodynamics.bEnableSideslipForces = true;
            Controls.bGLoadControlReduction = true;
            Controls.AutoLevelRollStrength = 0.f;
            Controls.AutoLevelPitchStrength = 0.f;
            Controls.CoordinatedTurnAssist = 0.f;
            Aerodynamics.LongitudinalStaticStability = -0.1f;
            Aerodynamics.DirectionalStability = 0.1f;
            Aerodynamics.StallBehavior = EStallBehavior::SoftDrop;
            Controls.ControlResponseGain = 4.f;
            break;

        case EFlightModel::Realistic:
            Atmosphere.bApplyGravity = true;
            Atmosphere.GravityScale = 1.f;
            Atmosphere.bAltitudeAffectsDensity = true;
            Aerodynamics.bEnableMachEffects = true;
            Aerodynamics.bEnableSideslipForces = true;
            Controls.bGLoadControlReduction = true;
            Controls.AutoLevelRollStrength = 0.f;
            Controls.AutoLevelPitchStrength = 0.f;
            Controls.CoordinatedTurnAssist = 0.f;
            Aerodynamics.LongitudinalStaticStability = -0.1f;
            Aerodynamics.DirectionalStability = 0.1f;
            Aerodynamics.StallBehavior = EStallBehavior::SpinEntry;
            Controls.ControlResponseGain = 2.f;
            break;
        }
    }
};

/** Applies the shipped F-16C Block 50 reference authoring profile and its engine hard reference. */
AIRCRAFTFLIGHTRUNTIME_API void InitializeF16CBlock50Defaults_GameThread(
    FFlightConfiguration& Configuration, UAircraftEngineConfig* EngineAsset);

UCLASS(BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API UFixedWingFlightConfig : public UPrimaryDataAsset
{
    GENERATED_BODY()

public:

    /** Details-panel options, queried from current authoring data. None permits clearing.
     * Does not repair selections or validate/bake providers. Not a Blueprint function. */
    UFUNCTION()
    TArray<FString> GetControlLawNameOptions() const;

    UFixedWingFlightConfig();
    virtual void Serialize(FArchive& Ar) override;
    virtual void PostLoad() override;
    /** In-memory versioned migration. No package save or preset application. */
    bool MigrateLegacyControlLaws_GameThread();

    /** All aircraft flight, control, engine, mass and atmosphere authoring data. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, meta=(DisplayName="Flight Configuration"))
    FFlightConfiguration FlightConfiguration;

private:
    // Load-only compatibility for version 2/3 assets. Never authored or saved again.
    UPROPERTY() TArray<FAircraftControlLawEntry> ControlLaws_DEPRECATED;
    UPROPERTY() FName DefaultControlLaw_DEPRECATED;
    UPROPERTY() FName FallbackControlLaw_DEPRECATED;
    bool bLoadedTopLevelControlLaws=false;
    bool bLoadedLegacyGusts=false;
    bool bLoadedLegacyControlLaws=false;
    bool bLoadedLegacyPilotTrim=false;
    void MigrateLegacyPilotTrimTravel_GameThread();

#if WITH_EDITOR
    virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

};
