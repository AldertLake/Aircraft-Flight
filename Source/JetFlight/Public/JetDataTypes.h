#pragma once

#include "CoreMinimal.h"
#include "Curves/CurveFloat.h"
#include "JetDataTypes.generated.h"

// =============================================================================
//  FLIGHT CONFIG
//
//  All aircraft-specific data. Stored in SI units throughout.
//  The physics tick converts to Chaos (cm) units internally — never pre-convert.
//
//  AERODYNAMIC REFERENCE LENGTHS:
//    Pitching moment   → Mean Aerodynamic Chord  (MeanAerodynamicChord_m)
//    Rolling  moment   → Wingspan                (Wingspan_m)
//    Yawing   moment   → Wingspan                (Wingspan_m)
//
//  THREAD SAFETY:
//    UCurveFloat* fields are GAME THREAD ONLY.
//    Call BakeCurves() once on the game thread before first tick.
//    Physics tick reads only from BakedCurves (plain float arrays).
//
//  REQUIRED COMPONENT SETUP (BeginPlay / OnComponentCreated):
//    MeshComp->SetEnableGravity(false);      // We own gravity
//    MeshComp->SetLinearDamping(0.0f);       // We own drag
//    MeshComp->SetAngularDamping(0.0f);      // We own angular damping
//    BodyInstance->CustomSleepThresholdMultiplier = 0.0f;  // Never sleep
// =============================================================================



USTRUCT(BlueprintType)
struct FJetDynamics
{
    GENERATED_BODY()

    /**
     * True when the aircraft's main wheels are in contact with the ground.
     *
     * Set this each tick from a wheel sweep / collision event in your pawn.
     * The physics tick uses it to:
     *   - Enable wheel braking forces (BrakeInput > 0 only works on ground).
     *   - Gate drag from gear-down on runway (ground effect context).
     *
     * Example — detect ground contact with a line trace from each wheel:
     *   FHitResult Hit;
     *   DynamicData.bOnGround = GetWorld()->LineTraceSingleByChannel(
     *       Hit, WheelPos, WheelPos - FVector(0,0,50), ECC_WorldStatic);
     */
    UPROPERTY(BlueprintReadWrite, Category = "Jet Dynamics")
    bool bOnGround = true;
};


// =============================================================================
//  FJetPlayerInput
//
//  Everything the pilot actively controls each frame.
//  Drive these from your InputAction bindings in the pawn subclass.
//
//  Sign convention (standard aviation):
//    Pitch: +1 = nose up    (pull stick back)
//    Roll:  +1 = right wing down  (stick right)
//    Yaw:   +1 = nose right       (right rudder)
//
//  HOW TO GET THE JET MOVING (minimum required each tick):
//    PlayerInput.bEngineToggleInput = true;   // turn engine ON
//    PlayerInput.ThrottleInput      = 1.f;    // full throttle
//    — wait ~1.7 s for spool (ThrottleSpoolRate = 0.6/s default) —
//    — jet accelerates; at ~75 m/s pull back: PitchInput = -0.7 —
//    — jet rotates nose-up and lifts off —
// =============================================================================

USTRUCT(BlueprintType)
struct FJetPlayerInput
{
    GENERATED_BODY()

    // ── Flight axes ───────────────────────────────────────────────────────────

    /** Engine throttle [0, 1]. No effect when bEngineToggleInput = false. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float ThrottleInput = 0.f;

    /** Pitch axis [-1, 1]. +1 = nose up. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float PitchInput = 0.f;

    /** Roll axis [-1, 1]. +1 = right wing down. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float RollInput = 0.f;

    /** Yaw axis [-1, 1]. +1 = nose right. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float YawInput = 0.f;

    /** Wheel brake [0, 1]. Applied when on ground with gear down. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float BrakeInput = 0.f;

    // ── Surface controls ──────────────────────────────────────────────────────

    /**
     * Flap deployment [0, 1]. 0 = retracted, 1 = fully extended.
     * Increases CL and CD, creates nose-down pitch moment, lowers stall AoA.
     * Configure magnitudes per aircraft in FJetFlightConfiguration.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float FlapInput = 0.f;

    /** Speed brake / airbrake [0, 1]. 0 = stowed, 1 = fully deployed. */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float AirBrakeInput = 0.f;

    /**
     * Engine master switch.
     *   true  = engine ON  — thrust produced at ThrottleInput × MaxThrust.
     *   false = engine OFF — turbine/propeller stopped, thrust = 0.
     *   Aerodynamic surfaces (pitch/roll/yaw) still work with engine off.
     *   Use for: power-off glide, engine failure simulation.
     *
     *   DEFAULT IS FALSE — remember to set this to true before expecting thrust.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bEngineToggleInput = false;

    /**
     * Gear retraction lever.
     *   false = gear DOWN — adds GearDownDragCD, enables wheel braking.
     *   true  = gear UP   — gear retracted, no gear drag.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bGearRetractionInput = false;

    /**
     * Afterburner enable.
     *   true  = afterburner lit   — thrust × AfterburnerMultiplier.
     *   false = dry thrust only.
     * Only has effect when FJetFlightConfiguration::bHasAfterburner = true.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bAfterburnerInput = false;
};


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
    EStallBehavior StallBehavior = EStallBehavior::SpinEntry;

    /** Peak stall torque (N·m). F-16: ~12000. Cessna 172: ~800. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.0",
            EditCondition = "StallBehavior != EStallBehavior::None",
            EditConditionHides))
    float StallTorquePeak = 12000.f;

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

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
        meta = (ClampMin = "0.5", ClampMax = "20.0",
            EditCondition = "StallBehavior != EStallBehavior::None",
            EditConditionHides))
    float StallIntensityInterpRate = 6.f;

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

    /** Extra CD when speed brakes fully deployed. F-16: 0.70. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
        meta = (ClampMin = "0.0", ClampMax = "3.0"))
    float AirbrakeDragCoefficient = 0.70f;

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
    //  ANGULAR DAMPING  [1/s]
    //  T_damp = -ω × DampRate × I_UE = [kg·cm²/s²] (Chaos torque)
    // =========================================================================

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
        meta = (ClampMin = "0.0", ClampMax = "50.0"))
    float PitchDampingRate = 5.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
        meta = (ClampMin = "0.0", ClampMax = "50.0"))
    float RollDampingRate = 3.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
        meta = (ClampMin = "0.0", ClampMax = "50.0"))
    float YawDampingRate = 4.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping")
    bool bDampingScalesWithDynPressure = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
        meta = (ClampMin = "100.0",
            EditCondition = "bDampingScalesWithDynPressure", EditConditionHides))
    float DampingReferenceDynPressure = 6000.f;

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

    /** Adverse yaw coupling. Dimensionless. F-16: ~0.15. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
        meta = (ClampMin = "0.0", ClampMax = "2.0"))
    float YawRollCouplingFactor = 0.15f;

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

    /** Below this airspeed (m/s) all authority fades to zero. F-16: ~65. Cessna: ~18. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
        meta = (ClampMin = "0.0"))
    float MinControllableAirspeed = 65.f;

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
            CoordinatedTurnAssist = 1.f;
            LongitudinalStaticStability = 0.3f;
            DirectionalStability = 0.5f;
            StallBehavior = EStallBehavior::None;
            ControlResponseGain = 15.f;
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
            StallBehavior = EStallBehavior::SpinEntry;
            ControlResponseGain = 8.f;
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
            ControlResponseGain = 5.f;
            break;
        }
    }
};












USTRUCT(BlueprintType)
struct FFlightOutput
{
    GENERATED_BODY()

    // ── Speed & atmosphere ────────────────────────────────────────────────────

    /** Spooled throttle [0, 1]. Lags toward ThrottleInput at ThrottleSpoolRate. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float CurrentThrottle = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float Airspeed_ms = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float CurrentMach = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float DynPressure = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float AirDensity = 0.f;

    /** Angle of attack (°). +ve = nose above velocity vector. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float AoA_Degrees = 0.f;

    /** Sideslip angle β (°). +ve = nose-right slip. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float SideslipAngle_Degrees = 0.f;

    /** Altitude above WorldSeaLevelZ_cm (m). Negative = below sea level. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float Altitude_m = 0.f;

    // ── G-force ───────────────────────────────────────────────────────────────

    /** Axial g (body +Z, spine). +1g level, +9g hard pull, -1g inverted. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Axial = 1.f;

    /** Lateral g (body +Y, right wing). Non-zero in uncoordinated turns. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Lateral = 0.f;

    /** Longitudinal g (body +X, nose). +ve = accelerating, -ve = braking. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Longitudinal = 0.f;

    /** Vector magnitude of all three g components. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Total = 1.f;

    // ── Surfaces ──────────────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Surfaces")
    float CurrentFlap = 0.f;

    // ── Stall ─────────────────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Stall")
    bool bIsStalled = false;

    /** Smoothed [0, 1]. Drive: buffet audio, cockpit shake, stall warning VFX. */
    UPROPERTY(BlueprintReadOnly, Category = "Stall")
    float StallIntensity = 0.f;

    // ── Engine ────────────────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Engine")
    bool bEngineOn = false;

    UPROPERTY(BlueprintReadOnly, Category = "Engine")
    bool bAfterburnerOn = false;

    // ── Structural limits ─────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Limits")
    bool bExceedingVNE = false;

    UPROPERTY(BlueprintReadOnly, Category = "Limits")
    bool bExceedingPositiveGLimit = false;

    UPROPERTY(BlueprintReadOnly, Category = "Limits")
    bool bExceedingNegativeGLimit = false;
};








USTRUCT(BlueprintType)
struct FJetAnimRates
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Master Controle")
    float EngineRate = 0.0f;

    // --- Flight Control Rates (0.0 to 1.0) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float PitchRate = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float RollRate = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float YawRate = 0.5f;

    // --- Secondary Control Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Secondary Controls")
    float FlapsRate = 0.0f;   

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Secondary Controls")
    float AirbrakeRate = 0.0f;  

    // --- Propulsion Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Propulsion")
    float ThrottleRate = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Propulsion")
    float TurbofanRate = 0.0f; 

    // --- Landing Gear Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float WheelsRetractRate = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float BrakeRate = 0.0f;  
};


UENUM(BlueprintType)
enum class EJetNetSimMode : uint8
{
    /** NIGGA */
    ReplicationDisabled UMETA(DisplayName = "Fully Disabled"),

    /** Server simulates physics, clients follow replicated state (authoritative). */
    ServerAuthoritative UMETA(DisplayName = "Server Authoritative"),

    /** Owning client simulates physics and streams state to server for relay (trust-based). */
    ClientAuthoritative UMETA(DisplayName = "Client Authoritative")
};

USTRUCT(BlueprintType)
struct FJetRepState
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly)
    FVector Location = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly)
    FRotator Rotation = FRotator::ZeroRotator;

    UPROPERTY(BlueprintReadOnly)
    FVector LinearVelocity = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly)
    FVector AngularVelocity = FVector::ZeroVector;
};

struct FJetErrorState
{
    float LocationError;
    float RotationError;
    float LinearVelocityError;
    float AngularVelocityError;
};




















UENUM(BlueprintType)
enum class EJetBindingType : uint8
{
    BoneRotation    UMETA(DisplayName = "Bone Rotation"),
    BoneScale       UMETA(DisplayName = "Bone Scale"),
    BoneLocation    UMETA(DisplayName = "Bone Location") 
};

UENUM(BlueprintType)
enum class ETurbofanAxis : uint8
{
    RollAxis	UMETA(DisplayName = "X Axis (Roll)"),
    PitchAxis	UMETA(DisplayName = "Y Axis (Pitch)"),
    YawAxis		UMETA(DisplayName = "Z Axis (Yaw)")
};

USTRUCT(BlueprintType)
struct FJetTurbofanConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Identity")
    FName BoneName;

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    ETurbofanAxis SpinAxis = ETurbofanAxis::RollAxis;

    /* Max speed in Rotations Per Minute (RPM) at full throttle */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    float MaxRPM = 2500.0f;

    /* If true, blends with other nodes/surfaces (vital for tilt-rotors or vectoring nozzles) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};

// --- MAIN STRUCT (CLEANED) ---

USTRUCT(BlueprintType)
struct FJetSurfaceConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    FName BoneName;

    // --- SELECTOR ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    EJetBindingType TargetType = EJetBindingType::BoneRotation;

    // --- ROTATION SETTINGS (Interpolates Rotators) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneRotation", EditConditionHides))
    FRotator MinRotation = FRotator::ZeroRotator;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneRotation", EditConditionHides))
    FRotator MaxRotation = FRotator::ZeroRotator;

    // --- SCALE SETTINGS (Interpolates Vectors) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneScale", EditConditionHides))
    FVector MinScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneScale", EditConditionHides))
    FVector MaxScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneLocation", EditConditionHides))
    FVector MinLocation = FVector::ZeroVector;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneLocation", EditConditionHides))
    FVector MaxLocation = FVector::ZeroVector;

    // --- LOGIC CONTROL ---
    // If True: Adds this rotation to any existing rotation on the bone (Perfect for Elevons).
    // If False: Overwrites any previous rotation (Last one wins).
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};


UENUM(BlueprintType)
enum class EJetAnimResponseMode : uint8
{
    Smooth    UMETA(DisplayName = "Smooth Response"),
    Instant   UMETA(DisplayName = "Instant Response")
};


USTRUCT(BlueprintType)
struct FJetAnimResponseConfig
{
    GENERATED_BODY()

    // Which interpolation style to use for this surface group.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Mode"))
    EJetAnimResponseMode ResponseMode = EJetAnimResponseMode::Smooth;

    // How fast the surface responds. Higher = faster interpolation.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Speed", ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ResponseSpeed = 1.0f;
};

