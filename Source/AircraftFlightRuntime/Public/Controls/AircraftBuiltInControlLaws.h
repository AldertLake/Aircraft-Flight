// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Controls/AircraftControlLaw.h"
#include "Controls/AircraftControlTypes.h"
#include "AircraftBuiltInControlLaws.generated.h"

/** Built-in law family flags exposed read-only for GT guidance/autopilot consumers. */
struct FAircraftBuiltInControlPolicy
{
    bool bDirectSurface = false;
    bool bArcadeRate = true;
    bool bSpeedReference = false;
};

/** Maps a built-in control-law variant to its fixed equation policy. */
inline constexpr FAircraftBuiltInControlPolicy GetAircraftBuiltInControlPolicy(EAircraftControlLaw Law)
{
    return {
        Law == EAircraftControlLaw::Direct,
        Law == EAircraftControlLaw::SimpleRateDemand,
        Law == EAircraftControlLaw::CStarU
    };
}

/** GT-readable subset of an accepted built-in control law's tuning parameters. */
struct FAircraftBuiltInLawTuning
{
    FAircraftBuiltInControlPolicy Policy;
    bool bEnableAlphaProtection = false;
    bool bGLoadControlReduction = true;
    float AlphaMaximumRadians = 0.44f;
    float PositiveGLimit = 9.f;
    float NegativeGLimit = -3.f;
    float MaxPitchRate = 60.f;
    float MaxRollRate = 308.f;
    float MaxYawRate = 28.f;
    float ReferenceAuthoritySpeed = 200.f;
    float MinControllableAirspeed = 20.f;
    float GLoadAuthorityReductionOnset = 7.5f;
    float GLoadAuthorityMinFraction = 0.15f;
    float CStarCrossoverSpeedMps = 120.f;
    float CStarUSpeedGainPerMps = 0.01f;
    float TrimCalibratedAirspeedMps = 120.f;
    float TrimNormalLoadG = 1.f;
    float PitchInputExponent = 1.5f;
    float RollInputExponent = 1.f;
    float YawInputExponent = 1.5f;
    float GroundContactReleaseSeconds = 0.15f;
    FAircraftCurveHandle PitchAuthorityCurve;
    FAircraftCurveHandle RollAuthorityCurve;
    FAircraftCurveHandle YawAuthorityCurve;
};

/** Immutable GT observation of the physics-accepted built-in control-law revision. */
struct FAircraftBuiltInLawObservation
{
    uint64 Revision = 0;
    FName EntryName;
    FGuid ProviderId;
    FAircraftBuiltInLawTuning Tuning;
    TSharedPtr<const FAircraftCurveTablePoolPhysics> Tables;

    float EvaluateAuthorityCurve(int32 Axis, float TrueAirspeedMps, float Fallback = 0.f) const
    {
        const FAircraftCurveHandle Handle =
            Axis == 0 ? Tuning.RollAuthorityCurve : (Axis == 1 ? Tuning.PitchAuthorityCurve : Tuning.YawAuthorityCurve);
        return (Handle.IsValid() && Tables)
            ? EvaluateAircraftCurve(*Tables, Handle, TrueAirspeedMps, Fallback)
            : Fallback;
    }
};

/** Controller tuning only. Actuators and aerodynamic derivatives remain aircraft-owned. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftBuiltInLawSettings
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Auto Trim Minimum (rad)", ToolTip="Minimum remembered automatic pitch trim, radians. Must be below maximum and at or below zero.")) float AutoTrimMinimumRadians=-0.25f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Auto Trim Maximum (rad)", ToolTip="Maximum remembered automatic pitch trim, radians. Must be above minimum and at or above zero.")) float AutoTrimMaximumRadians=0.25f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Gain Schedule", ToolTip="Optional feedback-gain multiplier versus dynamic pressure and Mach; empty uses a multiplier of one.")) FAircraftRegularTable GainSchedule;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Trim (rad)", ToolTip="Airborne roll/pitch/yaw surface-command trim; blended with Ground Trim through the contact transition before actuator limits.")) FVector TrimRadians=FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Ground Trim (rad)", ToolTip="Neutral roll/pitch/yaw surface-command trim on the ground, in radians. Keep takeoff rotation available through pilot input; do not reuse an airborne equilibrium trim without ground calibration.")) FVector GroundTrimRadians=FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Enable Alpha Protection", ToolTip="Reduces nose-up demand as AoA approaches the configured maximum.")) bool bEnableAlphaProtection=false;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Enable Alpha Floor", ToolTip="Detects AoA at the configured maximum and can request throttle protection.")) bool bEnableAlphaFloor=false;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Enable Autothrottle", ToolTip="Raises minimum throttle during alpha-floor protection when that feature is enabled.")) bool bEnableAutothrottle=false;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Enable Thrust Asymmetry Compensation", ToolTip="Adds yaw feedback to counter measured asymmetric engine thrust moments.")) bool bEnableThrustAsymmetryCompensation=false;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Unload Integrators On Ground", ToolTip="Gradually unloads feedback-controller integrators as ground blending increases.")) bool bResetIntegratorsOnGround=true;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Enable Auto Trim", ToolTip="Slowly adjusts pitch trim from controller integral demand while airborne.")) bool bEnableAutoTrim=false;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Max Pitch Rate", ToolTip="Maximum commanded pitch rate in the Simple Rate Demand law, in degrees per second.")) float MaxPitchRate= 60.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Max Roll Rate", ToolTip="Maximum commanded arcade roll rate and physical roll-rate normalization, in degrees per second.")) float MaxRollRate= 308.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Max Yaw Rate", ToolTip="Maximum commanded arcade yaw rate and physical yaw-rate normalization, in degrees per second.")) float MaxYawRate= 28.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Reference Authority Speed", ToolTip="Airspeed that defines reference dynamic pressure for arcade control authority.")) float ReferenceAuthoritySpeed= 200.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Control Response Gain", ToolTip="Arcade rate-demand acceleration gain; selecting a flight preset in the editor initializes it.")) float ControlResponseGain= 8.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Pitch Authority Curve", ToolTip="Optional arcade pitch authority versus airspeed; empty uses dynamic-pressure scaling.")) FRuntimeFloatCurve PitchAuthorityCurve;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Roll Authority Curve", ToolTip="Optional arcade roll authority versus airspeed; empty uses dynamic-pressure scaling.")) FRuntimeFloatCurve RollAuthorityCurve;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Yaw Authority Curve", ToolTip="Optional arcade yaw authority versus airspeed; empty uses dynamic-pressure scaling.")) FRuntimeFloatCurve YawAuthorityCurve;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Pitch Input Exponent", ToolTip="Shapes raw pitch stick response without changing full-stick authority.")) float PitchInputExponent= 1.5f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Roll Input Exponent", ToolTip="Shapes raw roll stick response without changing full-stick authority.")) float RollInputExponent= 1.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Yaw Input Exponent", ToolTip="Shapes raw yaw pedal response without changing full-pedal authority.")) float YawInputExponent= 1.5f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Pitch Moment Scale", ToolTip="Multiplies arcade pitch rate-response torque.")) float PitchMomentScale= 1.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Roll Moment Scale", ToolTip="Multiplies arcade roll rate-response torque.")) float RollMomentScale= 1.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Yaw Moment Scale", ToolTip="Multiplies arcade yaw rate-response torque.")) float YawMomentScale= 1.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Yaw Roll Coupling Factor", ToolTip="Adds yaw-input roll response in the lumped arcade assist path.")) float YawRollCouplingFactor= 0.05f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Auto Level Roll Strength", ToolTip="Neutral-stick roll leveling strength in the lumped arcade assist path.")) float AutoLevelRollStrength= 0.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Auto Level Pitch Strength", ToolTip="Neutral-stick pitch leveling strength in the lumped arcade assist path.")) float AutoLevelPitchStrength= 0.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Coordinated Turn Assist", ToolTip="Lumped arcade yaw assist that reduces sideslip during turns.")) float CoordinatedTurnAssist= 0.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Reduce Arcade Authority At High G", ToolTip="Reduces arcade pitch authority near structural G limits.")) bool bGLoadControlReduction= true;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="G Load Authority Reduction Onset", ToolTip="Absolute G level where arcade pitch-authority reduction begins.")) float GLoadAuthorityReductionOnset= 7.5f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="G Load Authority Min Fraction", ToolTip="Minimum arcade pitch-authority fraction at the structural G limit.")) float GLoadAuthorityMinFraction= 0.15f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Min Controllable Airspeed", ToolTip="Below this speed arcade authority fades and physical alpha protection ignores unreliable AoA.")) float MinControllableAirspeed= 20.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Controller Proportional Gains", ToolTip="Controller gains use X/Y/Z = roll/pitch/yaw.")) FVector ControllerKp= FVector(1.8f, 1.8f, 1.2f);
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Controller Integral Gains", ToolTip="X/Y/Z integral feedback gains for roll, pitch and yaw.")) FVector ControllerKi= FVector(0.35f, 0.45f, 0.2f);
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Controller Derivative Gains", ToolTip="X/Y/Z filtered measurement-rate damping gains for roll, pitch and yaw.")) FVector ControllerKd= FVector(0.08f, 0.08f, 0.05f);
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Tracking Anti Windup Gain", ToolTip="X/Y/Z gains that reconcile requested control with achieved actuator authority.")) FVector TrackingAntiWindupGain= FVector(3.f);
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="C Star Crossover Speed (m/s)", ToolTip="Weights pitch rate relative to normal load in measured C Star feedback.")) float CStarCrossoverSpeedMps= 120.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="C Star U Airspeed Gain", ToolTip="Adds calibrated-airspeed error to C Star U pitch demand.")) float CStarUSpeedGainPerMps= 0.01f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Trim Calibrated Airspeed (m/s)", ToolTip="Reference calibrated airspeed for the C Star U speed-feedback term.")) float TrimCalibratedAirspeedMps= 120.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Trim Normal Load G", ToolTip="Neutral-stick normal-load target of feedback pitch control.")) float TrimNormalLoadG= 1.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Positive G Limit", ToolTip="Upper normal-load demand limit for C Star feedback.")) float PositiveGLimit= 9.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Negative G Limit", ToolTip="Lower normal-load demand limit for C Star feedback.")) float NegativeGLimit= -3.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Alpha Protection (rad)", ToolTip="AoA where positive pitch demand begins to be reduced.")) float AlphaProtectionRadians= 0.35f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Alpha Maximum (rad)", ToolTip="AoA where positive pitch demand reaches its protective limit.")) float AlphaMaximumRadians= 0.44f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Alpha Protection Hysteresis (rad)", ToolTip="AoA hysteresis that prevents rapid protection on/off transitions.")) float AlphaProtectionHysteresisRadians= 0.035f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Alpha Floor Throttle", ToolTip="Minimum throttle fraction requested at maximum protected AoA.")) float AlphaFloorThrottle= 1.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Thrust Asymmetry Compensation Gain", ToolTip="Scales yaw correction from measured engine thrust asymmetry.")) float ThrustAsymmetryCompensationGain= 0.f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Auto Trim Rate (rad/s)", ToolTip="Maximum airborne pitch auto-trim rate.")) float AutoTrimRateRadiansPerSecond= 0.02f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Ground Contact Release (s)", ToolTip="Continuous no-contact interval before physical controls return to airborne trim/feedback. CStar/CStarU derivative feedback is suppressed from supporting contact through this release delay.")) float GroundContactReleaseSeconds=0.15f;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Tuning", meta=(DisplayName="Ground Transition (s)", ToolTip="Full ground/air trim and proportional-feedback blend, airborne derivative-restoration time, and ground integrator-unloading time constant. Derivative suppression on contact is immediate at the next FCS sample.")) float GroundTransitionSeconds=0.1f;
};

/** Per-provider trim interpretation; physical travel and command sequencing remain host-owned. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftLawTrimAxis
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Enable Pilot Trim", ToolTip="Use persistent pilot trim position in this provider. Physical travel and sequencing are configured on the aircraft.")) bool bEnabled=false;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Surface Minimum (rad)", ToolTip="Equivalent surface-neutral offset at full negative trim, in radians.")) float SurfaceMinimumRadians=0;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Surface Maximum (rad)", ToolTip="Equivalent surface-neutral offset at full positive trim, in radians.")) float SurfaceMaximumRadians=0;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Reference Minimum", ToolTip="Negative FBW reference endpoint: roll rad/s, pitch C-star units, or signed rudder sideslip correction radians.")) float ReferenceMinimum=0;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Reference Maximum", ToolTip="Positive FBW reference endpoint: roll rad/s, pitch C-star units, or signed rudder sideslip correction radians.")) float ReferenceMaximum=0;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Arcade Minimum Rate (rad/s)", ToolTip="Negative rate-reference endpoint for SimpleRateDemand trim, radians per second.")) float ArcadeMinimumRateRadiansPerSecond=0;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Arcade Maximum Rate (rad/s)", ToolTip="Positive rate-reference endpoint for SimpleRateDemand trim, radians per second.")) float ArcadeMaximumRateRadiansPerSecond=0;
};

UCLASS(Abstract, BlueprintType, NotBlueprintable, EditInlineNew, DefaultToInstanced)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftBuiltInControlLaw : public UAircraftControlLaw
{
    GENERATED_BODY()
public:
    UAircraftBuiltInControlLaw();
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law", meta=(DisplayName="Controller Settings", ToolTip="Native controller tuning and schedules. Hardware actuators and aerodynamic derivatives remain aircraft-owned.")) FAircraftBuiltInLawSettings Settings;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Roll Trim", ToolTip="Provider interpretation of persistent normalized roll trim.")) FAircraftLawTrimAxis RollTrim;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Pitch Trim", ToolTip="Provider interpretation of persistent normalized pitch trim.")) FAircraftLawTrimAxis PitchTrim;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Rudder Trim", ToolTip="Provider interpretation of persistent normalized rudder trim.")) FAircraftLawTrimAxis RudderTrim;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Minimum Trim CAS (m/s)", ToolTip="CStarU CAS reference at full positive pitch trim; must be below the baseline reference.")) float MinimumTrimCASMps=0;
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category="Control Law|Trim", meta=(DisplayName="Maximum Trim CAS (m/s)", ToolTip="CStarU CAS reference at full negative pitch trim; must be above the baseline reference.")) float MaximumTrimCASMps=0;
    virtual FAircraftControlLawBinding GetEvaluatorBinding_GameThread() const override;
    virtual double GetExecutionPeriod_GameThread() const override { return 0; }
    virtual bool BakeParameters_GameThread(const FAircraftControlLawBakeContext& Context,
        FAircraftControlLawPayload& Payload, FAircraftControlLawPermissions& Permissions,FText& Error) const override;
    /** Versioned GT migration only; does not apply a preset or alter the source. */
    void ImportLegacySettings_GameThread(const FAircraftControlSettings& Legacy);
protected:
    virtual EAircraftControlLaw GetNativeVariant_GameThread() const PURE_VIRTUAL(UAircraftBuiltInControlLaw::GetNativeVariant_GameThread,return EAircraftControlLaw::Direct;);
};

UCLASS(BlueprintType, NotBlueprintable, EditInlineNew, DefaultToInstanced)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftDirectControlLaw : public UAircraftBuiltInControlLaw
{
    GENERATED_BODY()
protected:
    virtual EAircraftControlLaw GetNativeVariant_GameThread() const override { return EAircraftControlLaw::Direct; }
};

UCLASS(BlueprintType, NotBlueprintable, EditInlineNew, DefaultToInstanced)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftCStarControlLaw : public UAircraftBuiltInControlLaw
{
    GENERATED_BODY()
protected:
    virtual EAircraftControlLaw GetNativeVariant_GameThread() const override { return EAircraftControlLaw::CStar; }
};

UCLASS(BlueprintType, NotBlueprintable, EditInlineNew, DefaultToInstanced)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftCStarUControlLaw : public UAircraftBuiltInControlLaw
{
    GENERATED_BODY()
protected:
    virtual EAircraftControlLaw GetNativeVariant_GameThread() const override { return EAircraftControlLaw::CStarU; }
};

UCLASS(BlueprintType, NotBlueprintable, EditInlineNew, DefaultToInstanced)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftSimpleRateDemandControlLaw : public UAircraftBuiltInControlLaw
{
    GENERATED_BODY()
protected:
    virtual EAircraftControlLaw GetNativeVariant_GameThread() const override { return EAircraftControlLaw::SimpleRateDemand; }
};
