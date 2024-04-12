// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Discord:  https://discord.gg/QpPPfh6WVn
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "JetDataTypes.h"
#include "JetFlightConfig.generated.h"

// =============================================================================
//  ENUMS
// =============================================================================

UENUM(BlueprintType)
enum class EFlightModel : uint8
{
    Arcade          UMETA(DisplayName = "Arcade"),
    SemiRealistic   UMETA(DisplayName = "Semi-Realistic"),
    Realistic       UMETA(DisplayName = "Realistic"),
    Custom          UMETA(DisplayName = "Custom"),
};

UENUM(BlueprintType)
enum class EStallBehavior : uint8
{
    None        UMETA(DisplayName = "No Stall"),
    SoftDrop    UMETA(DisplayName = "Soft Lift Drop"),
    SpinEntry   UMETA(DisplayName = "Spin Entry"),
};

// =============================================================================
//  FJetFlightConfiguration
//
//  Everything that defines what kind of aircraft this is.
//  Set once in the editor or via UpdateFlightConfiguration().
//  Sent to the physics thread once in PostInitializeComponents, and again
//  whenever UpdateFlightConfiguration() is called.
//
//  CURVES (FRuntimeFloatCurve):
//    Edit inline in the Details panel — no UCurveFloat asset required.
//    The physics thread reads via GetRichCurveConst()->Eval(X) on a value-copy.
//    Thread-safe: the physics thread only reads; game thread only writes
//    outside of substep execution.
//
//  EDITCONDITIONS:
//    Variables managed by presets are hidden when FlightModel ≠ Custom.
//    Variables that depend on toggles are hidden when the toggle is off.
//    This prevents users from setting values that will be silently overwritten.
//
//  UNITS (always SI — physics tick converts to Chaos cm internally):
//    Forces: N  |  Torques: N·m  |  MoI: kg·m²  |  Lengths: m  |  Rates: 1/s
// =============================================================================

USTRUCT(BlueprintType)
struct FJetFlightConfiguration
{
    GENERATED_BODY()

    // =========================================================================
    //  WORLD REFERENCE
    // =========================================================================

    /**
     * World Z coordinate (cm) that equals sea level / altitude = 0.
     *
     * Default = 0 → world origin is sea level (correct for most UE maps).
     * Set to the Z of your runway or ocean surface if different.
     * The physics tick computes: Altitude_m = (Pos.Z − WorldSeaLevelZ_cm) × 0.01.
     * Negative values valid (Death Valley, canyons).
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "World")
    float WorldSeaLevelZ_cm = 0.f;

    // =========================================================================
    //  GENERAL
    // =========================================================================

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | General")
    EFlightModel FlightModel = EFlightModel::SemiRealistic;

    /** Scales all aerodynamic forces globally. 1.0 = physically correct. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | General",
        meta = (ClampMin = "0.0", ClampMax = "5.0"))
    float GlobalAeroScale = 1.f;

    // =========================================================================
    //  ENGINE
    // =========================================================================

    /**
     * Peak dry thrust at sea level, full throttle (N).
     * F-16C/D Block 50/52: 76300 N dry | 131600 N afterburner.
     * Cessna 172: 560 N. Spitfire: ~9800 N.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (ClampMin = "0.0"))
    float MaxThrust = 76300.f;

    /**
     * Throttle spool rate (normalized/s).
     * 0.6 ≈ 1.7 s full spool (realistic jet). 2.0 ≈ instant (arcade).
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (ClampMin = "0.01", ClampMax = "10.0"))
    float ThrottleSpoolRate = 0.6f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine")
    bool bHasAfterburner = true;

    /** Thrust multiplier when afterburner fires. F-16: 131600/76300 ≈ 1.725. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (ClampMin = "1.0", ClampMax = "3.0",
            EditCondition = "bHasAfterburner", EditConditionHides))
    float AfterburnerMultiplier = 1.725f;

    /** Fraction of thrust lost per 1000 m altitude. Turbofan: 0.055. Piston: 0.03. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (ClampMin = "0.0", ClampMax = "0.2"))
    float ThrustAltitudeFalloff = 0.055f;

    /**
     * Thrust multiplier vs Mach (X = Mach, Y = multiplier).
     * Set in constructor with F-16 default keys. Leave empty = no Mach correction.
     * Only used when bEnableMachEffects = true.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (EditCondition = "bEnableMachEffects", EditConditionHides))
    FRuntimeFloatCurve ThrustVsMachCurve;

    /** Max TV nozzle deflection (°). 0 = no TV. Su-57/F-22: ~15. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (ClampMin = "0.0", ClampMax = "30.0"))
    float ThrustVectoringMaxAngle = 0.f;

    /**
     * TV blend [0, 1]. 0 = all surfaces. 1 = all TV (authority = 0 at idle).
     * Roll axis never uses TV — ailerons provide full roll authority always.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (ClampMin = "0.0", ClampMax = "1.0",
            EditCondition = "ThrustVectoringMaxAngle > 0", EditConditionHides))
    float ThrustVectoringBlend = 0.f;

    /** CoM → nozzle moment arm (m). F-22: ~5.5 m. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
        meta = (ClampMin = "0.1",
            EditCondition = "ThrustVectoringMaxAngle > 0", EditConditionHides))
    float ThrustVectoringTailArm_m = 5.f;

    // =========================================================================
    //  LIFT
    // =========================================================================

    /** Wing reference area (m²). F-16: 27.87 | A-10: 47.01 | Cessna 172: 16.16. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "1.0"))
    float WingArea = 27.87f;

    /** Mean aerodynamic chord (m) — reference for pitching moments.
     *  F-16: 3.0 | F/A-18: 3.51 | Cessna 172: 1.49. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.1"))
    float MeanAerodynamicChord_m = 3.f;

    /** Wingspan (m) — reference for rolling/yawing moments.
     *  F-16: 9.45 | F/A-18: 12.31 | Cessna 172: 11.0. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.5"))
    float Wingspan_m = 9.45f;

    /** CL at zero AoA. 0 = symmetric. 0.05 = F-16 (slight positive camber). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "-0.5", ClampMax = "0.5"))
    float CL_Zero = 0.05f;

    /**
     * Lift slope (per radian). F-16 delta wing: 3.4.
     * Ignored when LiftCurve_AoA has keys (curve takes priority).
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.5", ClampMax = "10.0"))
    float CL_Alpha = 3.4f;

    /**
     * CL vs AoA (X = degrees −60 to 90, Y = CL).
     * Set in constructor with F-16 default keys.
     * When this has keys it overrides the linear CL_Zero + CL_Alpha × α model.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift")
    FRuntimeFloatCurve LiftCurve_AoA;

    /** CL multiplier vs Mach. Only used when bEnableMachEffects = true. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (EditCondition = "bEnableMachEffects", EditConditionHides))
    FRuntimeFloatCurve LiftCurve_Mach;

    /** AoA (°) where stall onset begins. F-16: ~25°. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "5.0", ClampMax = "45.0"))
    float StallAoA_Degrees = 25.f;

    /** AoA (°) at post-stall CL minimum. Must exceed StallAoA_Degrees. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "5.0", ClampMax = "60.0"))
    float StallAoA_FullDrop_Degrees = 35.f;

    /** Fraction of clean CL at full stall. 0 = total loss. 1 = no effect. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float StallCL_RetainFraction = 0.35f;

    /** Stall behavior. Preset-controlled when FlightModel ≠ Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    EStallBehavior StallBehavior = EStallBehavior::SoftDrop;

    /**
     * Peak stall torque (N·m).
     *   SoftDrop:  nose-down pitch = StallTorquePeak × SoftDropPitchMomentFraction.
     *   SpinEntry: oscillating roll + pitch kick at this amplitude.
     *
     *   WARNING on SpinEntry magnitude: at StallTorquePeak = 12000 N·m the roll
     *   angular acceleration is ~0.94 rad/s² per buffet cycle. At 6 Hz this builds
     *   a sustained spiral within 1–2 seconds. Use 4000–6000 for stable testing.
     *   F-16 SoftDrop: 4000. F-16 SpinEntry aggressive: 8000. Cessna: 800.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.0",
            EditCondition = "StallBehavior != EStallBehavior::None",
            EditConditionHides))
    float StallTorquePeak = 4000.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.0", ClampMax = "1.0",
            EditCondition = "StallBehavior == EStallBehavior::SoftDrop",
            EditConditionHides))
    float SoftDropPitchMomentFraction = 0.3f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.5", ClampMax = "20.0",
            EditCondition = "StallBehavior == EStallBehavior::SpinEntry",
            EditConditionHides))
    float StallBuffetRollFrequency = 6.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.5", ClampMax = "20.0",
            EditCondition = "StallBehavior == EStallBehavior::SpinEntry",
            EditConditionHides))
    float StallBuffetPitchFrequency = 4.1f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.0", ClampMax = "2.0",
            EditCondition = "StallBehavior == EStallBehavior::SpinEntry",
            EditConditionHides))
    float StallBuffetPitchFraction = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.0", ClampMax = "6.28",
            EditCondition = "StallBehavior == EStallBehavior::SpinEntry",
            EditConditionHides))
    float StallBuffetPitchPhaseOffset = 1.2f;

    /**
     * Stall intensity ramp rate [1/s].
     * Higher = faster stall onset/recovery.
     * F-16 SoftDrop: 3. F-16 SpinEntry: 6–8. Cessna: 2.
     * Keep at 3 for default — aggressive interp creates rapid oscillation cycles.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.5", ClampMax = "20.0",
            EditCondition = "StallBehavior != EStallBehavior::None",
            EditConditionHides))
    float StallIntensityInterpRate = 3.f;

    /** Altitude below which ground effect applies (m). ~1 wingspan ≈ 8 m for F-16. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.0"))
    float GroundEffectAltitude = 9.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "1.0", ClampMax = "2.0",
            EditCondition = "GroundEffectAltitude > 0", EditConditionHides))
    float GroundEffectMaxMultiplier = 1.15f;

    // =========================================================================
    //  FLAPS
    // =========================================================================

    /**
     * Max ΔCL at full flap. F-16 LEF (leading edge flap): ~0.4. Cessna full: ~0.8.
     * Fighter aircraft with auto-LEFs: 0.3–0.5. Use FlapCurve_CL for nonlinear.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
        meta = (ClampMin = "0.0", ClampMax = "3.0"))
    float FlapCL_Max = 0.4f;

    /** Max ΔCD at full flap. F-16 LEF: ~0.02. Cessna full flaps: ~0.10. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
        meta = (ClampMin = "0.0", ClampMax = "2.0"))
    float FlapCD_Max = 0.02f;

    /** Nose-down Cm coefficient at full flap. F-16 LEF: ~0.03. Cessna: ~0.08. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
        meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float FlapCm_Max = 0.03f;

    /** Stall AoA shift at full flap (°). F-16 LEF lowers stall: ~2°. Cessna: ~4°. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
        meta = (ClampMin = "0.0", ClampMax = "15.0"))
    float FlapStallAoAOffset = 2.f;

    /** Optional nonlinear CL vs FlapInput curve (X = FlapInput 0–1, Y = ΔCL). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps")
    FRuntimeFloatCurve FlapCurve_CL;

    // =========================================================================
    //  DRAG
    // =========================================================================

    /** Parasitic / zero-lift CD. F-16 clean: 0.0175. Cessna: 0.035. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.001", ClampMax = "1.0"))
    float CD_Parasitic = 0.0175f;

    /** Induced drag factor k (CD_induced = k × CL²). F-16: 0.13. Cessna: 0.045. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.01", ClampMax = "0.5"))
    float CD_InducedFactor = 0.13f;

    /** Peak wave drag at transonic hump. F-16: ~0.065. Only with bEnableMachEffects. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.0", ClampMax = "1.0",
            EditCondition = "bEnableMachEffects", EditConditionHides))
    float CD_WaveDragPeak = 0.065f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.8", ClampMax = "1.5",
            EditCondition = "bEnableMachEffects && CD_WaveDragPeak > 0",
            EditConditionHides))
    float WaveDragMachPeak = 1.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.01", ClampMax = "0.5",
            EditCondition = "bEnableMachEffects && CD_WaveDragPeak > 0",
            EditConditionHides))
    float WaveDragWidth = 0.10f;

    /** Full CD vs Mach override. Overrides formula when it has keys. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (EditCondition = "bEnableMachEffects", EditConditionHides))
    FRuntimeFloatCurve DragCurve_Mach;

    /**
     * Extra CD when speed brakes fully deployed.
     * F-16 centerline speedbrake: ~0.25 (adds ~14× parasitic drag ratio → noticeable but gradual).
     * 0.70 was 40× the parasitic drag — felt instant and unrealistic.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.0", ClampMax = "3.0"))
    float AirbrakeDragCoefficient = 0.25f;

    /** Airbrake nose-up pitch Cm coefficient. Applied as: AirbrakePitchMoment × q × S × chord. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.0",
            EditCondition = "AirbrakeDragCoefficient > 0", EditConditionHides))
    float AirbrakePitchMoment = 0.02f;

    /** Extra CD when landing gear is down. F-16: 0.18. Commercial: 0.025. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float GearDownDragCD = 0.18f;

    // =========================================================================
    //  CONTROL AUTHORITY
    // =========================================================================

    /** Max pitch rate (°/s) at ReferenceAuthoritySpeed. F-16 FBW: 60. Cessna: 20. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "1.0", ClampMax = "720.0"))
    float MaxPitchRate = 60.f;

    /** Max roll rate (°/s). F-16: 308. Cessna: 80. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "1.0", ClampMax = "1080.0"))
    float MaxRollRate = 308.f;

    /** Max yaw rate (°/s). F-16: 28. Cessna: 50. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "1.0", ClampMax = "360.0"))
    float MaxYawRate = 28.f;

    /** Airspeed (m/s) at which max-rate values are defined. F-16: ~200 m/s. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "10.0"))
    float ReferenceAuthoritySpeed = 200.f;

    /**
     * Control response gain [1/s]. τ = 1/Gain. Preset-controlled.
     *   15 → 67 ms (arcade) | 8 → 125 ms (F-16) | 3 → 333 ms (bomber)
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "0.5", ClampMax = "30.0",
            EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    float ControlResponseGain = 8.f;

    /** Roll-axis MoI (body X), kg·m². F-16: 12700. Cessna 172: 1285. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "1.0"))
    float MomentOfInertia_Roll = 12700.f;

    /** Pitch-axis MoI (kg·m²). F-16: 75700. Cessna 172: 3820. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "1.0"))
    float MomentOfInertia_Pitch = 75700.f;

    /** Yaw-axis MoI (kg·m²). F-16: 85500. Cessna 172: 4873. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "1.0"))
    float MomentOfInertia_Yaw = 85500.f;

    /**
     * Per-axis authority vs airspeed curves (X = m/s, Y = multiplier 0–2).
     * Set in constructor with F-16 default keys (linearly ramps with speed).
     * Leave empty → authority derived from dynamic pressure ratio automatically.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls")
    FRuntimeFloatCurve PitchAuthorityCurve;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls")
    FRuntimeFloatCurve RollAuthorityCurve;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls")
    FRuntimeFloatCurve YawAuthorityCurve;

    /** Input shaping. 1.0=linear, <1=sensitive centre, >1=dead centre. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "0.1", ClampMax = "4.0"))
    float PitchInputExponent = 1.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "0.1", ClampMax = "4.0"))
    float RollInputExponent = 1.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "0.1", ClampMax = "4.0"))
    float YawInputExponent = 1.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "0.1", ClampMax = "5.0"))
    float PitchMomentScale = 1.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "0.1", ClampMax = "5.0"))
    float RollMomentScale = 1.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
        meta = (ClampMin = "0.1", ClampMax = "5.0"))
    float YawMomentScale = 1.f;

    // =========================================================================
    //  AERODYNAMIC RATE DAMPING DERIVATIVES (dimensionless, all negative)
    //
    //  These are the physically correct way to model angular velocity damping.
    //  Formula: T = C_rate × q × S × ref² × ω / (2V)
    //    ref = MeanAerodynamicChord_m for pitch (Cmq)
    //    ref = Wingspan_m for roll (Clp) and yaw (Cnr)
    //
    //  This approach is NUMERICALLY STABLE because:
    //    - Zero effect at zero airspeed (no dynamic pressure)
    //    - Scales as q/V — bounded at all speeds
    //    - Does NOT multiply by inertia I, so no double-counting with CtrlTorque
    //
    //  Unlike the old DampTorque (which multiplied by I and caused the spiral),
    //  these are aerodynamic moments, not inertia-scaled rate controllers.
    //
    //  Reference values (negative = stable, opposes rotation):
    //    Cmq: pitch rate damping. F-16: -8.  Cessna 172: -12. Airliner: -20.
    //    Clp: roll rate damping.  F-16: -0.35. Cessna: -0.45. High AR wing: -0.6.
    //    Cnr: yaw rate damping.   F-16: -0.20. Cessna: -0.12. Delta wing: -0.10.
    // =========================================================================

    /**
     * Pitch rate damping derivative Cmq (dimensionless, must be negative).
     * Opposes pitch rate — the heavier the tail, the stronger the damping.
     * F-16: -8.  Cessna 172: -12.  Large airliner: -20.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
        meta = (ClampMin = "-50.0", ClampMax = "0.0"))
    float Cmq = -8.f;

    /**
     * Roll rate damping derivative Clp (dimensionless, must be negative).
     * Opposes roll rate — mainly from the wings.
     * F-16: -0.35.  Cessna 172: -0.45.  High-aspect-ratio sailplane: -0.60.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
        meta = (ClampMin = "-5.0", ClampMax = "0.0"))
    float Clp = -0.35f;

    /**
     * Yaw rate damping derivative Cnr (dimensionless, must be negative).
     * Opposes yaw rate — mainly from the vertical tail.
     * F-16: -0.20.  Cessna 172: -0.12.  Aircraft with large fin: -0.30.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
        meta = (ClampMin = "-5.0", ClampMax = "0.0"))
    float Cnr = -0.20f;

    // =========================================================================
    //  STABILITY  [per radian, dimensionless]
    //  Pitching:  q × S × chord  |  Rolling/Yawing:  q × S × span
    // =========================================================================

    /** Trim AoA (°). F-16: ~3°. Cessna: ~3°. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
        meta = (ClampMin = "-10.0", ClampMax = "20.0"))
    float TrimAoA_Degrees = 3.f;

    /** Cmα: >0 stable, 0 neutral, <0 unstable (FBW). F-16: −0.1. Cessna: +0.8. Preset-controlled. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
        meta = (ClampMin = "-2.0", ClampMax = "2.0",
            EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    float LongitudinalStaticStability = -0.1f;

    /** Cnβ: weathercock. F-16: 0.1. Cessna: 0.1. Preset-controlled. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
        meta = (ClampMin = "0.0", ClampMax = "2.0",
            EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    float DirectionalStability = 0.1f;

    /** Clβ: dihedral roll from sideslip. F-16: 0.05. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
        meta = (ClampMin = "-1.0", ClampMax = "1.0"))
    float DihedralEffect = 0.05f;

    /** CYβ: lateral force per radian of sideslip. F-16: 0.94. Cessna: 0.31. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
        meta = (ClampMin = "0.0", ClampMax = "4.0",
            EditCondition = "bEnableSideslipForces", EditConditionHides))
    float SideForceDerivative = 0.94f;

    /**
     * Yaw-roll coupling: roll torque induced by yaw input (proverse yaw).
     * Dimensionless fraction of max roll rate added as roll torque when yawing.
     * F-16 has mild proverse coupling at low AoA: 0.05.
     * Higher values cause noticeable roll during rudder input.
     * 0 = no coupling.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
        meta = (ClampMin = "0.0", ClampMax = "2.0"))
    float YawRollCouplingFactor = 0.05f;

    // =========================================================================
    //  STABILITY ASSISTS  (preset-controlled when FlightModel ≠ Custom)
    // =========================================================================

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability | Assists",
        meta = (ClampMin = "0.0", ClampMax = "1.0",
            EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    float AutoLevelRollStrength = 0.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability | Assists",
        meta = (ClampMin = "0.0", ClampMax = "1.0",
            EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    float AutoLevelPitchStrength = 0.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability | Assists",
        meta = (ClampMin = "0.0", ClampMax = "1.0",
            EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    float CoordinatedTurnAssist = 0.f;

    // =========================================================================
    //  SEMI-REALISTIC TOGGLES  (preset-controlled when FlightModel ≠ Custom)
    // =========================================================================

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    bool bLiftDependentTurnRate = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    bool bApplyGravity = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (ClampMin = "0.0", ClampMax = "3.0",
            EditCondition = "FlightModel == EFlightModel::Custom && bApplyGravity",
            EditConditionHides))
    float GravityScale = 1.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    bool bAltitudeAffectsDensity = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (ClampMin = "0.1", ClampMax = "3.0",
            EditCondition = "bAltitudeAffectsDensity", EditConditionHides))
    float SeaLevelAirDensity = 1.225f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    bool bEnableMachEffects = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (ClampMin = "200.0",
            EditCondition = "bEnableMachEffects", EditConditionHides))
    float SpeedOfSound_SeaLevel = 343.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Semi-Realistic",
        meta = (EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    bool bEnableSideslipForces = true;

    // =========================================================================
    //  G-LOAD  (preset-controlled)
    // =========================================================================

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | G-Load",
        meta = (EditCondition = "FlightModel == EFlightModel::Custom",
            EditConditionHides))
    bool bGLoadControlReduction = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | G-Load",
        meta = (ClampMin = "1.0",
            EditCondition = "bGLoadControlReduction", EditConditionHides))
    float GLoadAuthorityReductionOnset = 7.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | G-Load",
        meta = (ClampMin = "0.0", ClampMax = "1.0",
            EditCondition = "bGLoadControlReduction", EditConditionHides))
    float GLoadAuthorityMinFraction = 0.15f;

    // =========================================================================
    //  STRUCTURAL LIMITS
    // =========================================================================

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
        meta = (ClampMin = "1.0"))
    float MaxStructuralG_Positive = 9.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
        meta = (ClampMin = "1.0"))
    float MaxStructuralG_Negative = 3.f;

    /** Never-Exceed airspeed (m/s). F-16 ≈ 686 m/s (Mach 2 SSL). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
        meta = (ClampMin = "50.0"))
    float VNE_Speed = 686.f;

    /** Signed axial structural clamp (gravity excluded). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits")
    bool bClampForcesAtStructuralLimit = false;

    /**
     * Below this airspeed (m/s) SpeedFactor fades authority to zero.
     * F-16 has good control authority from ~20 m/s upward (FBW compensates).
     * 65 m/s was too high — it created a dead zone through the entire ground roll
     * where neither the pilot nor damping could prevent angular divergence.
     * Set to 20 m/s: full authority at taxi speed, fades to zero only at near-rest.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
        meta = (ClampMin = "0.0"))
    float MinControllableAirspeed = 20.f;

    // =========================================================================
    //  LANDING
    // =========================================================================

    /** Wheel braking force (N). F-16 anti-skid: ~85000. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Landing",
        meta = (ClampMin = "0.0"))
    float WheelBrakeForce = 85000.f;

    // =========================================================================
    //  PRESET  (C++ only — exposed via UpdateFlightConfiguration() UFUNCTION)
    // =========================================================================

    void ApplyFlightModelPreset()
    {
        switch (FlightModel)
        {
        case EFlightModel::Custom: return;

        case EFlightModel::Arcade:
            bLiftDependentTurnRate = false;
            bApplyGravity = true;
            GravityScale = 0.5f;
            bAltitudeAffectsDensity = false;
            bEnableMachEffects = false;
            bEnableSideslipForces = false;
            bGLoadControlReduction = false;
            AutoLevelRollStrength = 0.6f;
            AutoLevelPitchStrength = 0.4f;
            CoordinatedTurnAssist = 0.2f;   // was 1.0 — caused double yaw controller spiral
            LongitudinalStaticStability = 0.3f;
            DirectionalStability = 0.5f;
            StallBehavior = EStallBehavior::None;
            ControlResponseGain = 8.f;    // was 15 — too fast (67ms), now 125ms
            break;

        case EFlightModel::SemiRealistic:
            bLiftDependentTurnRate = true;
            bApplyGravity = true;
            GravityScale = 1.f;
            bAltitudeAffectsDensity = true;
            bEnableMachEffects = true;
            bEnableSideslipForces = true;
            bGLoadControlReduction = true;
            AutoLevelRollStrength = 0.f;
            AutoLevelPitchStrength = 0.f;
            CoordinatedTurnAssist = 0.f;
            LongitudinalStaticStability = -0.1f;
            DirectionalStability = 0.1f;
            StallBehavior = EStallBehavior::SoftDrop;
            ControlResponseGain = 4.f;    // was 8 — now 250ms response (more natural)
            break;

        case EFlightModel::Realistic:
            bLiftDependentTurnRate = true;
            bApplyGravity = true;
            GravityScale = 1.f;
            bAltitudeAffectsDensity = true;
            bEnableMachEffects = true;
            bEnableSideslipForces = true;
            bGLoadControlReduction = true;
            AutoLevelRollStrength = 0.f;
            AutoLevelPitchStrength = 0.f;
            CoordinatedTurnAssist = 0.f;
            LongitudinalStaticStability = -0.1f;
            DirectionalStability = 0.1f;
            StallBehavior = EStallBehavior::SpinEntry;
            ControlResponseGain = 2.f;    // was 5 — now 500ms response (F-16 FBW realistic)
            break;
        }
    }
};

UCLASS(BlueprintType)
class JETFLIGHT_API UJetFlightConfig : public UPrimaryDataAsset
{
    GENERATED_BODY()

public:

    UJetFlightConfig();

    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly)
    FJetFlightConfiguration FlightConfiguration;

private:

#if WITH_EDITOR
    virtual void PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent) override;
#endif

};