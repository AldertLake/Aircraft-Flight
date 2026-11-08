// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "Common/AircraftTableTypes.h"
#include "Curves/CurveFloat.h"
#include "Controls/AircraftTrimTypes.h"
#include "AircraftControlTypes.generated.h"

UENUM(BlueprintType)
enum class EAircraftControlAllocationMode : uint8
{
    AuthoredMixer,
    DampedLeastSquares
};

USTRUCT(BlueprintType)
struct FAircraftActuatorConfig
{
    GENERATED_BODY()
    /** Reserved physical-tab coefficient: production currently supplies zero tab angle. Pilot trim is equivalent surface neutral, not a tab. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Trim Tab Influence")) float TrimTabInfluence=0.f;
    /** Stable surface identifier used by control allocation, damage and telemetry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Surface Id"))
    int32 SurfaceId = 0;
    /** Index of the physical aerodynamic station moved by this actuator. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Station Index"))
    int32 StationIndex = 0;
    /** Minimum mechanical surface angle in radians. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Min (rad)"))
    float MinRadians = -0.5f;
    /** Maximum mechanical surface angle in radians. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Max (rad)"))
    float MaxRadians = 0.5f;
    /** First-order lag of achieved surface angle behind desired angle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Lag (s)"))
    float LagSeconds = 0.1f;
    /** Maximum surface speed toward increasing angle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Rate Up (rad/s)"))
    float RateUpRadiansPerSecond = 1.f;
    /** Maximum surface speed toward decreasing angle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Rate Down (rad/s)"))
    float RateDownRadiansPerSecond = 1.f;
    /** Constant aerodynamic hinge-moment coefficient. Positive moment drives increasing surface angle; powered holding torque opposes it. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Hinge Ch0"))
    float HingeCh0 = 0.f;
    /** Hinge-moment coefficient change per radian of local AoA. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Hinge Ch Alpha"))
    float HingeChAlpha = 0.f;
    /** Hinge-moment coefficient change per radian of surface deflection. A negative slope is restoring; a positive slope is destabilizing. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Hinge Ch Delta"))
    float HingeChDelta = 0.f;
    /** Reference area in the aerodynamic hinge-moment calculation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Hinge Area (m2)"))
    float HingeAreaM2 = 1.f;
    /** Reference chord in the aerodynamic hinge-moment calculation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Hinge Chord M"))
    float HingeChordM = 1.f;
    /** Maximum powered torque resisting aerodynamic hinge load. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Torque Limit (N m)"))
    float TorqueLimitNm = 18000.f;
    /** Multiplies achieved actuator angle before it is added to the owning station incidence. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Station Incidence Scale"))
    float StationIncidenceScale = 1.f;
    /** Incremental profile CD per squared actual mechanical angle, referenced to the owning station planform area (not hinge area). Includes surface-area coverage. Provisional generic calibration. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0", DisplayName="Control Profile Drag (1/rad2)"))
    float ProfileDragCoefficientPerRadianSquared=0.1f;
    /** Passive return rate used when aerodynamic hinge load pushes the surface outside its feasible interval. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Passive Return Rate (rad/s)"))
    float PassiveReturnRateRadiansPerSecond = 0.5f;
    /** Available hydraulic/electric torque fraction. This is not a hydraulic-network simulation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0", ClampMax="1", DisplayName="Powered Torque Fraction"))
    float PoweredTorqueFraction = 1.f;
    /** X/Y/Z are normalized roll/pitch/yaw effectiveness for allocation and achieved-authority feedback. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Allocation"))
    FVector Allocation = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct FAircraftControlSettings
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft|Trim", meta=(DisplayName="Pilot Trim",ToolTip="Independent pilot trim travel, authority and enabled control laws. Disabled until calibrated.")) FAircraftPilotTrimSettings PilotTrim;
    UPROPERTY() float AutoTrimMinimumRadians=-0.25f;
    UPROPERTY() float AutoTrimMaximumRadians=0.25f;
    /** Flight-model preset tracking member for conditional property editing. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Flight Model Mode", EditCondition="false", EditConditionHides))
    EFlightModel FlightModel = EFlightModel::SemiRealistic;
    /** Optional feedback-gain multiplier versus dynamic pressure and Mach; empty uses a multiplier of one. */
    UPROPERTY() FAircraftRegularTable GainSchedule;
    /** Airborne roll/pitch/yaw surface-command trim; blended with Ground Trim through the contact transition before actuator limits. */
    UPROPERTY() FVector TrimRadians=FVector::ZeroVector;
    /** Neutral roll/pitch/yaw surface-command trim on the ground, in radians. Keep takeoff rotation available through pilot input; do not reuse an airborne equilibrium trim without ground calibration. */
    UPROPERTY() FVector GroundTrimRadians=FVector::ZeroVector;
    /** Reduces nose-up demand as AoA approaches the configured maximum. */
    UPROPERTY() bool bEnableAlphaProtection=false;
    /** Detects AoA at the configured maximum and can request throttle protection. */
    UPROPERTY() bool bEnableAlphaFloor=false;
    /** Raises minimum throttle during alpha-floor protection when that feature is enabled. */
    UPROPERTY() bool bEnableAutothrottle=false;
    /** Adds yaw feedback to counter measured asymmetric engine thrust moments. */
    UPROPERTY() bool bEnableThrustAsymmetryCompensation=false;
    /** Gradually unloads feedback-controller integrators as ground blending increases. */
    UPROPERTY() bool bResetIntegratorsOnGround=true;
    /** Slowly adjusts pitch trim from controller integral demand while airborne. */
    UPROPERTY() bool bEnableAutoTrim=false;
    /** Reserved: nonzero legacy thrust vectoring is rejected by snapshot validation; mounted propulsion owns thrust direction. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Thrust Vectoring Max Angle", EditCondition="false", EditConditionHides))
    float ThrustVectoringMaxAngle = 0.f;
    /** Reserved legacy thrust-vectoring blend; it has no effect in the current runtime. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Thrust Vectoring Blend", EditCondition="false", EditConditionHides))
    float ThrustVectoringBlend = 0.f;
    /** Reserved legacy thrust-vectoring lever arm; it has no effect in the current runtime. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Thrust Vectoring Tail Arm m", EditCondition="false", EditConditionHides))
    float ThrustVectoringTailArm_m = 5.f;
    /** Maximum commanded pitch rate in the Simple Rate Demand law, in degrees per second. */
    UPROPERTY()
    float MaxPitchRate = 60.f;
    /** Maximum commanded arcade roll rate and physical roll-rate normalization, in degrees per second. */
    UPROPERTY()
    float MaxRollRate = 308.f;
    /** Maximum commanded arcade yaw rate and physical yaw-rate normalization, in degrees per second. */
    UPROPERTY()
    float MaxYawRate = 28.f;
    /** Airspeed that defines reference dynamic pressure for arcade control authority. */
    UPROPERTY()
    float ReferenceAuthoritySpeed = 200.f;
    /** Arcade rate-demand acceleration gain; selecting a flight preset in the editor initializes it. */
    UPROPERTY()
    float ControlResponseGain = 8.f;
    /** Optional arcade pitch authority versus airspeed; empty uses dynamic-pressure scaling. */
    UPROPERTY()
    FRuntimeFloatCurve PitchAuthorityCurve;
    /** Optional arcade roll authority versus airspeed; empty uses dynamic-pressure scaling. */
    UPROPERTY()
    FRuntimeFloatCurve RollAuthorityCurve;
    /** Optional arcade yaw authority versus airspeed; empty uses dynamic-pressure scaling. */
    UPROPERTY()
    FRuntimeFloatCurve YawAuthorityCurve;
    /** Shapes raw pitch stick response without changing full-stick authority. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Pitch Input Exponent"))
    float PitchInputExponent = 1.5f;
    /** Shapes raw roll stick response without changing full-stick authority. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Roll Input Exponent"))
    float RollInputExponent = 1.f;
    /** Shapes raw yaw pedal response without changing full-pedal authority. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Yaw Input Exponent"))
    float YawInputExponent = 1.5f;
    /** Multiplies arcade pitch rate-response torque. */
    UPROPERTY()
    float PitchMomentScale = 1.f;
    /** Multiplies arcade roll rate-response torque. */
    UPROPERTY()
    float RollMomentScale = 1.f;
    /** Multiplies arcade yaw rate-response torque. */
    UPROPERTY()
    float YawMomentScale = 1.f;
    /** Adds yaw-input roll response in the lumped arcade assist path. */
    UPROPERTY()
    float YawRollCouplingFactor = 0.05f;
    /** Neutral-stick roll leveling strength in the lumped arcade assist path; presets may overwrite it. */
    UPROPERTY()
    float AutoLevelRollStrength = 0.f;
    /** Neutral-stick pitch leveling strength in the lumped arcade assist path; presets may overwrite it. */
    UPROPERTY()
    float AutoLevelPitchStrength = 0.f;
    /** Lumped arcade yaw assist that reduces sideslip during turns; presets may overwrite it. */
    UPROPERTY()
    float CoordinatedTurnAssist = 0.f;
    /** Reduces arcade pitch authority near structural G limits; presets may overwrite it. */
    UPROPERTY()
    bool bGLoadControlReduction = true;
    /** Absolute G level where arcade pitch-authority reduction begins. */
    UPROPERTY()
    float GLoadAuthorityReductionOnset = 7.5f;
    /** Minimum arcade pitch-authority fraction at the structural G limit. */
    UPROPERTY()
    float GLoadAuthorityMinFraction = 0.15f;
    /** Below this speed arcade authority fades and physical alpha protection ignores unreliable AoA. */
    UPROPERTY()
    float MinControllableAirspeed = 20.f;
    /** Controller gains use X/Y/Z = roll/pitch/yaw. */
    UPROPERTY() FVector ControllerKp = FVector(1.8f, 1.8f, 1.2f);
    /** X/Y/Z integral feedback gains for roll, pitch and yaw. */
    UPROPERTY() FVector ControllerKi = FVector(0.35f, 0.45f, 0.2f);
    /** X/Y/Z filtered measurement-rate damping gains for roll, pitch and yaw. */
    UPROPERTY() FVector ControllerKd = FVector(0.08f, 0.08f, 0.05f);
    /** X/Y/Z gains that reconcile requested control with achieved actuator authority. */
    UPROPERTY() FVector TrackingAntiWindupGain = FVector(3.f);
    /** Weights pitch rate relative to normal load in measured C Star feedback. */
    UPROPERTY() float CStarCrossoverSpeedMps = 120.f;
    /** Adds calibrated-airspeed error to C Star U pitch demand. */
    UPROPERTY() float CStarUSpeedGainPerMps = 0.01f;
    /** Reference calibrated airspeed for the C Star U speed-feedback term. */
    UPROPERTY() float TrimCalibratedAirspeedMps = 120.f;
    /** Neutral-stick normal-load target of feedback pitch control. */
    UPROPERTY() float TrimNormalLoadG = 1.f;
    /** Upper normal-load demand limit for C Star feedback. */
    UPROPERTY() float PositiveGLimit = 9.f;
    /** Lower normal-load demand limit for C Star feedback. */
    UPROPERTY() float NegativeGLimit = -3.f;
    /** AoA where positive pitch demand begins to be reduced. */
    UPROPERTY() float AlphaProtectionRadians = 0.35f;
    /** AoA where positive pitch demand reaches its protective limit. */
    UPROPERTY() float AlphaMaximumRadians = 0.44f;
    /** AoA hysteresis that prevents rapid protection on/off transitions. */
    UPROPERTY() float AlphaProtectionHysteresisRadians = 0.035f;
    /** Minimum throttle fraction requested at maximum protected AoA. */
    UPROPERTY() float AlphaFloorThrottle = 1.f;
    /** Scales yaw correction from measured engine thrust asymmetry. */
    UPROPERTY() float ThrustAsymmetryCompensationGain = 0.f;
    /** Maximum airborne pitch auto-trim rate. */
    UPROPERTY() float AutoTrimRateRadiansPerSecond = 0.02f;
    /** Continuous no-contact interval before physical controls return to airborne trim/feedback. CStar/CStarU derivative feedback is suppressed from supporting contact through this release delay. */
    UPROPERTY() float GroundContactReleaseSeconds=0.15f;
    /** Full ground/air trim and proportional-feedback blend, airborne derivative-restoration time, and ground integrator-unloading time constant. Derivative suppression on contact is immediate at the next FCS sample. */
    UPROPERTY() float GroundTransitionSeconds=0.1f;
    /** Regularization strength in damped least-squares surface allocation. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|FBW", meta=(DisplayName="Allocation Damping", EditCondition="(Law != EAircraftControlLaw::SimpleRateDemand) && AllocationMode == EAircraftControlAllocationMode::DampedLeastSquares", EditConditionHides)) float AllocationDamping = 0.02f;
    /** Chooses authored mixer or bounded damped least-squares allocation of physical surfaces. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|FBW", meta=(DisplayName="Allocation Mode", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides)) EAircraftControlAllocationMode AllocationMode = EAircraftControlAllocationMode::AuthoredMixer;
    /** Lumped-mode physical control derivatives, all per radian in FRD conventions. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Derivatives", meta=(DisplayName="Cl Delta Roll Per Radian", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides)) float ClDeltaRollPerRadian = 0.16f;
    /** Pitch-moment derivative per pitch surface deflection in lumped physical mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Derivatives", meta=(DisplayName="Cm Delta Pitch Per Radian", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides)) float CmDeltaPitchPerRadian = 1.15f;
    /** Yaw-moment derivative per yaw surface deflection in lumped physical mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Derivatives", meta=(DisplayName="Cn Delta Yaw Per Radian", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides)) float CnDeltaYawPerRadian = 0.145f;
    /** Yaw-moment coupling from roll surface deflection in lumped physical mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Derivatives", meta=(DisplayName="Cn Delta Roll Per Radian", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides)) float CnDeltaRollPerRadian = -0.012f;
    /** Roll-moment coupling from yaw surface deflection in lumped physical mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Derivatives", meta=(DisplayName="Cl Delta Yaw Per Radian", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides)) float ClDeltaYawPerRadian = 0.f;
    /** Side-force derivative from yaw surface deflection in lumped physical mode. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft|Derivatives", meta=(DisplayName="CY Delta Yaw Per Radian", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides)) float CYDeltaYawPerRadian = 0.f;
    /** Selects direct surface control, C Star feedback, C Star U feedback, or arcade rate demand. Physical laws require actuators. */
    UPROPERTY()
    EAircraftControlLaw Law = EAircraftControlLaw::SimpleRateDemand;
    /** Physics-solver time between physical flight-control-law updates. */
    UPROPERTY()
    float PeriodSeconds = 0.01f;
    /** Physical control surfaces with stops, slew, hinge load, failure and station assignments. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Actuators", EditCondition="Law != EAircraftControlLaw::SimpleRateDemand", EditConditionHides))
    TArray<FAircraftActuatorConfig> Actuators;
};

