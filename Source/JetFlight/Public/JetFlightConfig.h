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
 
USTRUCT(BlueprintType)
struct FJetFlightConfiguration
{
    GENERATED_BODY()
 
    // ── WORLD ────────────────────────────────────────────────────────────────
 
    /** World Z (cm) that equals sea level / altitude = 0.
     *  CASUAL: If your runway is not at Z=0 in Unreal, enter its Z here (in cm).
     *  Default 0 is correct for most UE maps where Z=0 is the ground. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "World",
              meta = (DisplayName = "Sea Level Z Offset (cm)"))
    float WorldSeaLevelZ_cm = 0.f;
 
    // ── GENERAL ──────────────────────────────────────────────────────────────
 
    /** Simulation fidelity preset.
     *  Arcade = forgiving, assisted, action-game feel.
     *  Semi-Realistic = real aerodynamics, no assists, balanced.
     *  Realistic = full simulation including instability and spin entry.
     *  Custom = every parameter is yours; nothing is overridden.
     *  IMPORTANT: Parameters managed by the preset stay VISIBLE but grayed out
     *  so you can see exactly what the preset configures.
     *  Switch to Custom to unlock them. Call UpdateFlightConfiguration() after changing. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | General",
              meta = (DisplayName = "Flight Model"))
    EFlightModel FlightModel = EFlightModel::SemiRealistic;
 
    /** Multiplies ALL aerodynamic forces (lift, drag, side force). Thrust and gravity unaffected.
     *  CASUAL: 1.0 = physically correct. Lower = floatier. Higher = more agile but less real. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | General",
              meta = (ClampMin = "0.0", ClampMax = "5.0", DisplayName = "Global Aero Scale"))
    float GlobalAeroScale = 1.f;
 
    // ── ENGINE ───────────────────────────────────────────────────────────────
 
    /** Maximum dry thrust at sea level, full throttle (Newtons).
     *  CASUAL: Bigger = more powerful engine = faster acceleration.
     *  F-16C Block 50 (F110-GE-129): 76,300 N dry / 131,600 N afterburner.
     *  F/A-18 Hornet (per engine): 71,600 N. Cessna 172: 560 N. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (ClampMin = "0.0", DisplayName = "Max Thrust (N)"))
    float MaxThrust = 76300.f;
 
    /** How fast the throttle responds — fraction of full range per second.
     *  CASUAL: 0.6 = realistic turbofan (spools up in ~1.7 s). 2.0 = arcade (instant).
     *  EXPERT: FInterpConstantTo rate on CurrentThrottle each physics substep. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (ClampMin = "0.01", ClampMax = "10.0", DisplayName = "Throttle Spool Rate (1/s)"))
    float ThrottleSpoolRate = 0.6f;
 
    /** Whether this aircraft has an afterburner (raw thrust boost).
     *  Activate in Blueprint: PlayerInput.bAfterburnerInput = true. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (DisplayName = "Has Afterburner"))
    bool bHasAfterburner = true;
 
    /** Thrust multiplier when the afterburner is lit.
     *  CASUAL: 1.725 = 72.5% more thrust. F-16: 76,300 → 131,600 N = multiplier 1.725. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (ClampMin = "1.0", ClampMax = "3.0", DisplayName = "Afterburner Thrust Multiplier",
                      EditCondition = "bHasAfterburner", EditConditionHides))
    float AfterburnerMultiplier = 1.725f;
 
    /** Fraction of thrust lost per 1000 m of altitude (engine weakens in thinner air).
     *  CASUAL: 0 = thrust never changes. 0.055 = realistic turbofan.
     *  EXPERT: ThrustFactor = max(1 - Falloff × altitude_km, 0.05). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (ClampMin = "0.0", ClampMax = "0.2", DisplayName = "Thrust Altitude Falloff (/km)"))
    float ThrustAltitudeFalloff = 0.055f;
 
    /** Thrust multiplier versus Mach number (X = Mach, Y = multiplier).
     *  CASUAL: Slight ram-boost near Mach 1, then falling off supersonically.
     *  Leave empty = no Mach thrust correction. Only used when Mach Effects are ON.
     *  Default keys model the F110-GE-129 turbofan. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (DisplayName = "Thrust vs Mach Curve",
                      EditCondition = "bEnableMachEffects"))
    FRuntimeFloatCurve ThrustVsMachCurve;
 
    /** Maximum thrust-vectoring nozzle deflection (degrees). 0 = no TV (most aircraft).
     *  TV tilts the exhaust nozzle to help steer. Used on Su-57, F-22. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (ClampMin = "0.0", ClampMax = "30.0", DisplayName = "Thrust Vector Max Angle (°)"))
    float ThrustVectoringMaxAngle = 0.f;
 
    /** Fraction of pitch/yaw control from the nozzle vs surfaces (0=all surfaces, 1=all nozzle).
     *  Roll is NEVER thrust-vectored — it always uses ailerons. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (ClampMin = "0.0", ClampMax = "1.0",
                      DisplayName = "Thrust Vector Blend (0=Surfaces 1=Nozzle)",
                      EditCondition = "ThrustVectoringMaxAngle > 0", EditConditionHides))
    float ThrustVectoringBlend = 0.f;
 
    /** Distance from centre of mass to nozzle pivot (m). Longer = stronger TV torque.
     *  EXPERT: TorqueNm = Thrust × sin(θ_nozzle) × TailArm. F-22: ~5.5 m. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Engine",
              meta = (ClampMin = "0.1", DisplayName = "Thrust Vector Tail Arm (m)",
                      EditCondition = "ThrustVectoringMaxAngle > 0", EditConditionHides))
    float ThrustVectoringTailArm_m = 5.f;
 
    // ── LIFT ─────────────────────────────────────────────────────────────────
 
    /** Wing reference area used in all aerodynamic calculations (m²).
     *  CASUAL: Bigger wings = more lift = can fly slower.
     *  EXPERT: Appears as S in every aero formula. Lift = q × S × CL.
     *  F-16: 27.87 | F/A-18: 37.16 | A-10: 47.01 | Cessna 172: 16.16. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "1.0", DisplayName = "Wing Area (m²)"))
    float WingArea = 27.87f;
 
    /** Average wing depth front-to-back — mean aerodynamic chord (m).
     *  Reference length for pitching moments: M = q × S × chord × Cm.
     *  F-16: 3.0 | F/A-18: 3.51 | Cessna 172: 1.49. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.1", DisplayName = "Mean Aero Chord (m)"))
    float MeanAerodynamicChord_m = 3.f;
 
    /** Wingspan tip-to-tip (m). Reference for roll and yaw moments.
     *  F-16: 9.45 | F/A-18: 12.31 | Cessna 172: 11.0. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.5", DisplayName = "Wingspan (m)"))
    float Wingspan_m = 9.45f;
 
    /** Lift coefficient at zero angle of attack (wings perfectly level).
     *  0 = symmetric wing, no lift when level. 0.05 = slight camber (F-16).
     *  EXPERT: Linear model only: CL = CL_Zero + CL_Alpha × AoA_rad.
     *  Ignored when Lift vs AoA Curve has keys. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "-0.5", ClampMax = "0.5", DisplayName = "CL at Zero AoA"))
    float CL_Zero = 0.05f;
 
    /** How fast lift grows as pitch increases — lift curve slope (per radian).
     *  EXPERT: Linear model: CL = CL_Zero + CL_Alpha × AoA_rad.
     *  Delta wing (F-16): 3.4/rad. Straight wing (Cessna): ~5.0/rad.
     *  Ignored when Lift vs AoA Curve has keys. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.5", ClampMax = "10.0", DisplayName = "Lift Slope (CL per radian)"))
    float CL_Alpha = 3.4f;
 
    /** Lift vs angle of attack curve (X = AoA degrees, Y = CL).
     *  CASUAL: Defines how much lift the wings produce at any pitch angle.
     *  The F-16 default peaks at ~1.65 around 20° then drops sharply (the stall).
     *  Leave empty to use the simple linear CL model above.
     *  EXPERT: When this has keys it replaces CL_Zero + CL_Alpha × α completely.
     *  The curve encodes stall — StallFactor does NOT additionally reduce CL from the curve.
     *  Default: F-16 delta-wing shape. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (DisplayName = "Lift vs AoA Curve (X=degrees Y=CL)"))
    FRuntimeFloatCurve LiftCurve_AoA;
 
    /** Mach correction multiplier on CL (X = Mach, Y = multiplier).
     *  Leave empty = no Mach lift correction. Only used when Mach Effects are ON. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (DisplayName = "Lift vs Mach Curve (multiplier)",
                      EditCondition = "bEnableMachEffects"))
    FRuntimeFloatCurve LiftCurve_Mach;
 
    /** Angle of attack where stall begins (degrees). F-16: ~25. Cessna: ~16. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "5.0", ClampMax = "45.0", DisplayName = "Stall Onset AoA (°)"))
    float StallAoA_Degrees = 25.f;
 
    /** AoA at minimum post-stall lift (degrees). Must exceed Stall Onset AoA. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "5.0", ClampMax = "60.0", DisplayName = "Full Stall AoA (°)"))
    float StallAoA_FullDrop_Degrees = 35.f;
 
    /** Fraction of lift kept at deepest stall (0=total loss, 1=no effect).
     *  EXPERT: Linear lift model only. Ignored when LiftCurve_AoA has keys. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Stall CL Retain Fraction"))
    float StallCL_RetainFraction = 0.35f;
 
    /** What happens when the aircraft stalls.
     *  No Stall = nothing. Soft Drop = gentle nose-down recovery (safe). Spin Entry = violent, realistic.
     *  PRESET-CONTROLLED: Visible but grayed unless Custom flight model. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (DisplayName = "Stall Behavior",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    EStallBehavior StallBehavior = EStallBehavior::SoftDrop;
 
    /** Maximum torque the stall applies (N·m). Soft Drop = gentle nose-push. Spin Entry = violent kick.
     *  F-16 Soft Drop: 4000. Aggressive Spin Entry: 8000. Cessna: 800. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.0", DisplayName = "Stall Torque Peak (N·m)",
                      EditCondition = "StallBehavior != EStallBehavior::None", EditConditionHides))
    float StallTorquePeak = 4000.f;
 
    /** SoftDrop: fraction of peak torque applied as nose-down pitch (0–1). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Soft Drop Pitch Fraction",
                      EditCondition = "StallBehavior == EStallBehavior::SoftDrop", EditConditionHides))
    float SoftDropPitchMomentFraction = 0.3f;
 
    /** SpinEntry: roll buffet frequency (Hz). F-16: ~6. Cessna: ~2. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.5", ClampMax = "20.0", DisplayName = "Stall Roll Buffet (Hz)",
                      EditCondition = "StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetRollFrequency = 6.f;
 
    /** SpinEntry: pitch buffet frequency (Hz). Usually lower than roll. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.5", ClampMax = "20.0", DisplayName = "Stall Pitch Buffet (Hz)",
                      EditCondition = "StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetPitchFrequency = 4.1f;
 
    /** SpinEntry: pitch kick strength relative to roll (0–2). 0.5 = half as strong. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.0", ClampMax = "2.0", DisplayName = "Stall Pitch Buffet Fraction",
                      EditCondition = "StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetPitchFraction = 0.5f;
 
    /** SpinEntry: phase offset between roll and pitch oscillations (rad, 0–2π). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.0", ClampMax = "6.28", DisplayName = "Stall Pitch Phase Offset (rad)",
                      EditCondition = "StallBehavior == EStallBehavior::SpinEntry", EditConditionHides))
    float StallBuffetPitchPhaseOffset = 1.2f;
 
    /** How fast stall intensity builds and fades (1/s). Low = gradual. High = snap stall.
     *  F-16: 3. Snap-stall aerobatic: 6–8. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.5", ClampMax = "20.0", DisplayName = "Stall Intensity Rate (1/s)",
                      EditCondition = "StallBehavior != EStallBehavior::None", EditConditionHides))
    float StallIntensityInterpRate = 3.f;
 
    /** Altitude below which ground effect amplifies lift (m). ~1 wingspan. F-16: ~9 m. 0 = disabled. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "0.0", DisplayName = "Ground Effect Altitude (m)"))
    float GroundEffectAltitude = 9.f;
 
    /** Max CL multiplier at ground level from ground effect. 1.15 = 15% more lift. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Lift",
              meta = (ClampMin = "1.0", ClampMax = "2.0", DisplayName = "Ground Effect Max Multiplier",
                      EditCondition = "GroundEffectAltitude > 0", EditConditionHides))
    float GroundEffectMaxMultiplier = 1.15f;
 
    // ── FLAPS ────────────────────────────────────────────────────────────────
 
    /** Extra CL added at full flap (FlapInput=1). F-16 LEF: ~0.4. Cessna full: ~0.8. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
              meta = (ClampMin = "0.0", ClampMax = "3.0", DisplayName = "Max Flap Lift (ΔCL)"))
    float FlapCL_Max = 0.4f;
 
    /** Extra CD at full flap. F-16 LEF: ~0.02. Cessna full flaps: ~0.10. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
              meta = (ClampMin = "0.0", ClampMax = "2.0", DisplayName = "Max Flap Drag (ΔCD)"))
    float FlapCD_Max = 0.02f;
 
    /** Nose-down pitch moment from flaps (Cm). Moment = -FlapCm × FlapInput × q × S × chord. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Flap Pitch-Down Moment (Cm)"))
    float FlapCm_Max = 0.03f;
 
    /** Stall AoA reduction at full flap (°). F-16 LEF: ~2. Cessna full: ~4. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
              meta = (ClampMin = "0.0", ClampMax = "15.0", DisplayName = "Flap Stall AoA Shift (°)"))
    float FlapStallAoAOffset = 2.f;
 
    /** Optional nonlinear flap lift curve (X = FlapInput 0–1, Y = ΔCL). Overrides linear model. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Flaps",
              meta = (DisplayName = "Custom Flap Lift Curve (optional)"))
    FRuntimeFloatCurve FlapCurve_CL;
 
    // ── DRAG ─────────────────────────────────────────────────────────────────
 
    /** Zero-lift parasitic drag coefficient — the aircraft's base shape drag.
     *  CASUAL: Lower = sleeker aircraft, higher top speed. F-16 clean: 0.0175. Cessna: 0.035.
     *  EXPERT: CD_total = CD0 + k×CL² + wave_drag + gear + airbrake. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.001", ClampMax = "1.0", DisplayName = "Parasitic Drag (CD0)"))
    float CD_Parasitic = 0.0175f;
 
    /** Induced drag efficiency factor (k). CD_induced = k × CL².
     *  Higher = pulling hard costs more speed. F-16 (delta wing): 0.13. Cessna: 0.045. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.01", ClampMax = "0.5", DisplayName = "Induced Drag Factor (k)"))
    float CD_InducedFactor = 0.13f;
 
    /** Peak wave drag at the transonic speed hump (ΔCD near Mach 1).
     *  CASUAL: The "sound barrier" drag spike. 0 = no spike. F-16: ~0.065.
     *  Only active with Mach Effects ON. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Wave Drag Peak (ΔCD)",
                      EditCondition = "bEnableMachEffects", EditConditionHides))
    float CD_WaveDragPeak = 0.065f;
 
    /** Mach number at centre of wave drag spike. Typically 0.95–1.05. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.8", ClampMax = "1.5", DisplayName = "Wave Drag Peak Mach",
                      EditCondition = "bEnableMachEffects && CD_WaveDragPeak > 0", EditConditionHides))
    float WaveDragMachPeak = 1.0f;
 
    /** Width of the wave drag bell-curve in Mach units. Smaller = sharper spike. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.01", ClampMax = "0.5", DisplayName = "Wave Drag Width (Mach)",
                      EditCondition = "bEnableMachEffects && CD_WaveDragPeak > 0", EditConditionHides))
    float WaveDragWidth = 0.10f;
 
    /** Optional full CD vs Mach override (X=Mach, Y=total CD). Gear/airbrake still added on top. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (DisplayName = "Custom CD vs Mach Curve (optional override)",
                      EditCondition = "bEnableMachEffects"))
    FRuntimeFloatCurve DragCurve_Mach;
 
    /** Extra CD when airbrake is fully deployed. F-16 centreline speedbrake: ~0.25 (gradual).
     *  CASUAL: Higher = more aggressive deceleration. Avoid values above 0.5 — they feel instant. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.0", ClampMax = "3.0", DisplayName = "Airbrake Drag Coefficient"))
    float AirbrakeDragCoefficient = 0.25f;
 
    /** Nose-up pitch moment from opening the airbrake (Cm coefficient). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.0", DisplayName = "Airbrake Pitch-Up Moment (Cm)",
                      EditCondition = "AirbrakeDragCoefficient > 0", EditConditionHides))
    float AirbrakePitchMoment = 0.02f;
 
    /** Extra CD when landing gear is deployed. F-16: 0.18. Commercial jet: 0.025. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Drag",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Gear-Down Drag (ΔCD)"))
    float GearDownDragCD = 0.18f;
 
    // ── CONTROLS ─────────────────────────────────────────────────────────────
 
    /** Max pitch rate at Reference Authority Speed (°/s). F-16 FBW: 60. Cessna: 20. B-52: 8. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "1.0", ClampMax = "720.0", DisplayName = "Max Pitch Rate (°/s)"))
    float MaxPitchRate = 60.f;
 
    /** Max roll rate at Reference Authority Speed (°/s). F-16: 308. Cessna: 80. B-52: 15. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "1.0", ClampMax = "1080.0", DisplayName = "Max Roll Rate (°/s)"))
    float MaxRollRate = 308.f;
 
    /** Max yaw rate at Reference Authority Speed (°/s). F-16: 28. Cessna 172: 50. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "1.0", ClampMax = "360.0", DisplayName = "Max Yaw Rate (°/s)"))
    float MaxYawRate = 28.f;
 
    /** Airspeed where the Max Rate values above are defined (m/s). F-16 ~200 m/s. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "10.0", DisplayName = "Reference Authority Speed (m/s)"))
    float ReferenceAuthoritySpeed = 200.f;
 
    /** Control response gain (1/s). τ = 1/Gain — how quickly commanded rate is reached.
     *  CASUAL: Higher = snappier. Lower = sluggish airliner feel.
     *  Arcade=8 (125ms), Semi-Realistic=4 (250ms), Realistic=2 (500ms = real F-16 FBW).
     *  EXPERT: SafeGain = min(Gain × MomentScale, 16/s) for numerical stability (auto-clamped).
     *  PRESET-CONTROLLED: Grayed out unless Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "0.5", ClampMax = "30.0", DisplayName = "Control Response Gain (1/s)",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    float ControlResponseGain = 8.f;
 
    /** Rotational inertia around roll axis — body X (kg·m²). DO NOT pre-convert.
     *  How "heavy" the aircraft feels when rolling. Higher = more resistance.
     *  F-16: 12700. F/A-18: 21000. A-10: 40000. Cessna 172: 1285. B-52: 10500000. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "1.0", DisplayName = "Roll Inertia — Body X (kg·m²)"))
    float MomentOfInertia_Roll = 12700.f;
 
    /** Rotational inertia around pitch axis — body Y (kg·m²). F-16: 75700. Cessna: 3820. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "1.0", DisplayName = "Pitch Inertia — Body Y (kg·m²)"))
    float MomentOfInertia_Pitch = 75700.f;
 
    /** Rotational inertia around yaw axis — body Z (kg·m²). F-16: 85500. Cessna: 4873. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "1.0", DisplayName = "Yaw Inertia — Body Z (kg·m²)"))
    float MomentOfInertia_Yaw = 85500.f;
 
    /** Pitch authority vs airspeed (X=m/s, Y=multiplier). Low speed = mushy. High speed = crisp.
     *  Default: 0→0, 20→0.5, 65→0.8, 100→1.0, 200→1.2, 400→1.4, 686→1.5.
     *  Leave empty = auto pressure-based scaling. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (DisplayName = "Pitch Authority vs Airspeed"))
    FRuntimeFloatCurve PitchAuthorityCurve;
 
    /** Roll authority vs airspeed. Same format as Pitch Authority. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (DisplayName = "Roll Authority vs Airspeed"))
    FRuntimeFloatCurve RollAuthorityCurve;
 
    /** Yaw authority vs airspeed. Same format as Pitch Authority. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (DisplayName = "Yaw Authority vs Airspeed"))
    FRuntimeFloatCurve YawAuthorityCurve;
 
    /** Pitch input shaping. 1.0=linear. 1.5=gentle centre/aggressive extremes (recommended). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "0.1", ClampMax = "4.0", DisplayName = "Pitch Input Shaping (exponent)"))
    float PitchInputExponent = 1.5f;
 
    /** Roll input shaping. 1.0=linear (recommended — players expect direct roll). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "0.1", ClampMax = "4.0", DisplayName = "Roll Input Shaping (exponent)"))
    float RollInputExponent = 1.f;
 
    /** Yaw input shaping. 1.5 = slightly dead-centre, prevents accidental yaw. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "0.1", ClampMax = "4.0", DisplayName = "Yaw Input Shaping (exponent)"))
    float YawInputExponent = 1.5f;
 
    /** Per-axis torque strength multiplier. 1.0=normal. 1.5=50% more torque on this axis.
     *  Use to tune feel per axis without changing overall responsiveness.
     *  EXPERT: SafeGain = min(Gain × MomentScale, 16/s). Clamped automatically. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "0.1", ClampMax = "5.0", DisplayName = "Pitch Torque Scale"))
    float PitchMomentScale = 1.f;
 
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "0.1", ClampMax = "5.0", DisplayName = "Roll Torque Scale"))
    float RollMomentScale = 1.f;
 
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Controls",
              meta = (ClampMin = "0.1", ClampMax = "5.0", DisplayName = "Yaw Torque Scale"))
    float YawMomentScale = 1.f;
 
    // ── AERODYNAMIC RATE DAMPING ─────────────────────────────────────────────
 
    /** Pitch rate damping (Cmq, dimensionless). MUST BE NEGATIVE.
     *  CASUAL: Makes pitch feel "heavy at speed". Without this the aircraft spins forever.
     *  Larger magnitude = heavier, more stable pitch. Comes from horizontal tail sweeping air.
     *  EXPERT: T = Cmq × q × S × chord² × ω / (2V). Zero at rest. Scales with q/V. Stable at all speeds.
     *  F-16: -8. Cessna 172: -12. Large airliner: -20. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
              meta = (ClampMin = "-50.0", ClampMax = "0.0", DisplayName = "Pitch Rate Damping (Cmq)"))
    float Cmq = -8.f;
 
    /** Roll rate damping (Clp, dimensionless). MUST BE NEGATIVE.
     *  CASUAL: Without this the aircraft keeps rolling forever after any input.
     *  Comes from differential drag on advancing vs retreating wing halves.
     *  F-16: -0.35. Cessna 172: -0.45. High-aspect sailplane: -0.60. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
              meta = (ClampMin = "-5.0", ClampMax = "0.0", DisplayName = "Roll Rate Damping (Clp)"))
    float Clp = -0.35f;
 
    /** Yaw rate damping (Cnr, dimensionless). MUST BE NEGATIVE.
     *  CASUAL: Without this the nose keeps swinging indefinitely. Mainly from the vertical tail.
     *  F-16: -0.20. Cessna 172: -0.12. Large-fin aircraft: -0.30. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Damping",
              meta = (ClampMin = "-5.0", ClampMax = "0.0", DisplayName = "Yaw Rate Damping (Cnr)"))
    float Cnr = -0.20f;
 
    // ── STABILITY ────────────────────────────────────────────────────────────
 
    /** AoA the aircraft naturally trims toward with no input (degrees). F-16: ~3. Cessna: ~3. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
              meta = (ClampMin = "-10.0", ClampMax = "20.0", DisplayName = "Trim AoA (°)"))
    float TrimAoA_Degrees = 3.f;
 
    /** Pitch stability (Cmα per radian). Positive = stable (Cessna: +0.8). Negative = unstable (F-16: -0.1).
     *  CASUAL: Positive = aircraft naturally returns to level pitch. Negative = requires active pilot control (FBW).
     *  PRESET-CONTROLLED: Grayed out unless Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
              meta = (ClampMin = "-2.0", ClampMax = "2.0", DisplayName = "Pitch Stability (Cmα per rad)",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    float LongitudinalStaticStability = -0.1f;
 
    /** Directional (weathercock) stability (Cnβ per radian). MUST BE POSITIVE for stability.
     *  CASUAL: How strongly the aircraft yaws nose-into-wind. Higher = more stable yaw.
     *  0 = no correction. Negative = unstable (causes spiral). F-16: 0.1. Large tail: 0.2–0.5.
     *  PRESET-CONTROLLED: Grayed out unless Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
              meta = (ClampMin = "0.0", ClampMax = "2.0", DisplayName = "Yaw Stability (Cnβ per rad)",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    float DirectionalStability = 0.1f;
 
    /** Dihedral roll stability (Clβ per radian). Sideslip induces roll correction.
     *  Positive = stable (V-shaped wings self-level in sideslip). F-16: 0.05. Cessna: 0.09. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
              meta = (ClampMin = "-1.0", ClampMax = "1.0", DisplayName = "Roll-from-Sideslip (Clβ per rad)"))
    float DihedralEffect = 0.05f;
 
    /** Lateral force from sideslip (CYβ per radian) — the "skidding" force during uncoordinated turns.
     *  Only active when Enable Sideslip Forces is ON. F-16: 0.94. Cessna: 0.31. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
              meta = (ClampMin = "0.0", ClampMax = "4.0", DisplayName = "Sideslip Force (CYβ per rad)",
                      EditCondition = "bEnableSideslipForces"))
    float SideForceDerivative = 0.94f;
 
    /** Proverse yaw-roll coupling. Rudder input also induces a roll in the same direction.
     *  0 = no coupling. 0.05 = subtle realistic coupling (F-16 at low AoA). Keep low. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability",
              meta = (ClampMin = "0.0", ClampMax = "2.0", DisplayName = "Yaw-Roll Coupling Factor"))
    float YawRollCouplingFactor = 0.05f;
 
    // ── STABILITY ASSISTS ────────────────────────────────────────────────────
 
    /** Auto-level roll (0=off, 1=strong). Actively corrects banking when not rolling.
     *  PRESET-CONTROLLED: Arcade=0.6, Semi-Realistic/Realistic=0. Grayed out unless Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability | Assists",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Auto-Level Roll Strength",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    float AutoLevelRollStrength = 0.f;
 
    /** Auto-level pitch (0=off, 1=strong). Helps return to level pitch when not pitching.
     *  PRESET-CONTROLLED: Arcade=0.4, Semi-Realistic/Realistic=0. Grayed out unless Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability | Assists",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Auto-Level Pitch Strength",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    float AutoLevelPitchStrength = 0.f;
 
    /** Coordinated turn assist (0=off, 1=full auto-coordination). Automatically reduces sideslip.
     *  CASUAL: Real pilots press rudder during turns to "coordinate". This does it automatically.
     *  PRESET-CONTROLLED: Arcade=0.2, Semi-Realistic/Realistic=0. Grayed out unless Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Stability | Assists",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Coordinated Turn Assist",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    float CoordinatedTurnAssist = 0.f;
 
    // ── SIMULATION TOGGLES ───────────────────────────────────────────────────
 
    /** Lift acts perpendicular to velocity (ON=realistic). OFF=arcade (lift always up, bank ignored).
     *  PRESET-CONTROLLED: Grayed out unless Custom. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (DisplayName = "Lift Depends on Bank (realistic turns)",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    bool bLiftDependentTurnRate = true;
 
    /** Apply gravity. OFF=weightless aircraft (space game). PRESET-CONTROLLED. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (DisplayName = "Apply Gravity",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    bool bApplyGravity = true;
 
    /** Gravity multiplier. 1.0=Earth, 0.38=Mars, 0.5=Arcade (floatier feel).
     *  Only editable when Apply Gravity is ON and Custom model is selected. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (ClampMin = "0.0", ClampMax = "3.0", DisplayName = "Gravity Scale",
                      EditCondition = "FlightModel == EFlightModel::Custom && bApplyGravity",
                      EditConditionHides))
    float GravityScale = 1.f;
 
    /** Air gets thinner at altitude (ISA model). OFF=uniform air at all altitudes.
     *  PRESET-CONTROLLED: Semi-Realistic/Realistic=ON. Arcade=OFF. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (DisplayName = "Altitude Affects Air Density",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    bool bAltitudeAffectsDensity = true;
 
    /** Sea-level air density (kg/m³). ISA=1.225. Change for alien atmospheres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (ClampMin = "0.1", ClampMax = "3.0", DisplayName = "Sea Level Air Density (kg/m³)",
                      EditCondition = "bAltitudeAffectsDensity"))
    float SeaLevelAirDensity = 1.225f;
 
    /** Enable transonic drag spike and Mach-dependent lift/thrust corrections.
     *  OFF=simplified, good for WW2 or low-speed games. PRESET-CONTROLLED. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (DisplayName = "Enable Mach Effects (sound barrier, transonic drag)",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    bool bEnableMachEffects = true;
 
    /** Speed of sound at sea level (m/s). ISA=343. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (ClampMin = "200.0", DisplayName = "Speed of Sound (m/s)",
                      EditCondition = "bEnableMachEffects"))
    float SpeedOfSound_SeaLevel = 343.f;
 
    /** Enable lateral aerodynamic forces during sideslip (skidding forces).
     *  OFF=arcade. ON=uncoordinated turns feel "slidey". PRESET-CONTROLLED. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Simulation",
              meta = (DisplayName = "Enable Sideslip Forces",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    bool bEnableSideslipForces = true;
 
    // ── G-LOAD LIMITING ──────────────────────────────────────────────────────
 
    /** FBW g-load limiting — pitch authority reduces at high g (like real F-16 FBW).
     *  PRESET-CONTROLLED: Semi-Realistic/Realistic=ON. Arcade=OFF. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | G-Load",
              meta = (DisplayName = "FBW G-Load Control Reduction",
                      EditCondition = "FlightModel == EFlightModel::Custom"))
    bool bGLoadControlReduction = true;
 
    /** G-load above which pitch authority begins reducing. F-16 FBW onset: ~7.5g. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | G-Load",
              meta = (ClampMin = "1.0", DisplayName = "G-Load Onset (g)",
                      EditCondition = "bGLoadControlReduction"))
    float GLoadAuthorityReductionOnset = 7.5f;
 
    /** Minimum pitch authority fraction at the structural G limit. 0.15 = 15% authority remains. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | G-Load",
              meta = (ClampMin = "0.0", ClampMax = "1.0", DisplayName = "Min Authority at G-Limit",
                      EditCondition = "bGLoadControlReduction"))
    float GLoadAuthorityMinFraction = 0.15f;
 
    // ── STRUCTURAL LIMITS ────────────────────────────────────────────────────
 
    /** Max positive G before bExceedingPositiveGLimit output flag fires.
     *  Use the flag to apply blackout, GLOC, or damage in your game logic.
     *  F-16: 9g. Cessna: 3.8g. Aerobatic: 6–9g. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
              meta = (ClampMin = "1.0", DisplayName = "Max Structural G (positive)"))
    float MaxStructuralG_Positive = 9.f;
 
    /** Max negative G before bExceedingNegativeGLimit fires. F-16: 3g. Cessna: 1.5g. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
              meta = (ClampMin = "1.0", DisplayName = "Max Structural G (negative)"))
    float MaxStructuralG_Negative = 3.f;
 
    /** Never-Exceed airspeed. bExceedingVNE fires above this.
     *  F-16: ~686 m/s (Mach 2 SSL). Cessna 172: ~72 m/s. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
              meta = (ClampMin = "50.0", DisplayName = "Never-Exceed Speed VNE (m/s)"))
    float VNE_Speed = 686.f;
 
    /** If ON, physics engine hard-clamps aero forces at structural G limit.
     *  OFF=use output flags to handle consequences in your game logic (recommended). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
              meta = (DisplayName = "Clamp Forces at Structural G Limit"))
    bool bClampForcesAtStructuralLimit = false;
 
    /** Below this airspeed all control authority fades to zero (m/s).
     *  CASUAL: At very low speed the control surfaces stop working.
     *  20 m/s = good authority from taxi speed up (F-16 FBW behaviour). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Limits",
              meta = (ClampMin = "0.0", DisplayName = "Min Controllable Airspeed (m/s)"))
    float MinControllableAirspeed = 20.f;
 
    // ── LANDING ──────────────────────────────────────────────────────────────
 
    /** Maximum wheel braking force (N). Only active on ground, gear down, brake input > 0.
     *  F-16 anti-skid: ~85000. Light aircraft: ~5000. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Landing",
              meta = (ClampMin = "0.0", DisplayName = "Wheel Brake Force (N)"))
    float WheelBrakeForce = 85000.f;
 
    // ── PRESET APPLICATION ───────────────────────────────────────────────────
    void ApplyFlightModelPreset()
    {
        switch (FlightModel)
        {
        case EFlightModel::Custom: return;
 
        case EFlightModel::Arcade:
            bLiftDependentTurnRate      = false;
            bApplyGravity               = true;
            GravityScale                = 0.5f;
            bAltitudeAffectsDensity     = false;
            bEnableMachEffects          = false;
            bEnableSideslipForces       = false;
            bGLoadControlReduction      = false;
            AutoLevelRollStrength       = 0.6f;
            AutoLevelPitchStrength      = 0.4f;
            CoordinatedTurnAssist       = 0.2f;
            LongitudinalStaticStability = 0.3f;
            DirectionalStability        = 0.5f;
            StallBehavior               = EStallBehavior::None;
            ControlResponseGain         = 8.f;
            break;
 
        case EFlightModel::SemiRealistic:
            bLiftDependentTurnRate      = true;
            bApplyGravity               = true;
            GravityScale                = 1.f;
            bAltitudeAffectsDensity     = true;
            bEnableMachEffects          = true;
            bEnableSideslipForces       = true;
            bGLoadControlReduction      = true;
            AutoLevelRollStrength       = 0.f;
            AutoLevelPitchStrength      = 0.f;
            CoordinatedTurnAssist       = 0.f;
            LongitudinalStaticStability = -0.1f;
            DirectionalStability        = 0.1f;
            StallBehavior               = EStallBehavior::SoftDrop;
            ControlResponseGain         = 4.f;
            break;
 
        case EFlightModel::Realistic:
            bLiftDependentTurnRate      = true;
            bApplyGravity               = true;
            GravityScale                = 1.f;
            bAltitudeAffectsDensity     = true;
            bEnableMachEffects          = true;
            bEnableSideslipForces       = true;
            bGLoadControlReduction      = true;
            AutoLevelRollStrength       = 0.f;
            AutoLevelPitchStrength      = 0.f;
            CoordinatedTurnAssist       = 0.f;
            LongitudinalStaticStability = -0.1f;
            DirectionalStability        = 0.1f;
            StallBehavior               = EStallBehavior::SpinEntry;
            ControlResponseGain         = 2.f;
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