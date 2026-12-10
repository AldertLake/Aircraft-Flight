// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aerodynamics/PhysicsAerodynamics.h"
#include "Aerodynamics/AircraftAeroCoefficientMath.h"
#include "Aerodynamics/PhysicsAeroDevices.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "Configuration/AircraftConfigSnapshot.h"
#include "Atmosphere/PhysicsAtmosphere.h"
#include "Simulation/PhysicsSceneQueries.h"

namespace
{
float SmoothUnit(float X)
{
    X=FMath::Clamp(X,0.f,1.f);
    return X*X*(3.f-2.f*X);
}
}

float ComputeStallFactor_Internal(float AoADeg, float OnsetDeg,
    float FullDeg, float RetainFraction)
{
    if (AoADeg <= OnsetDeg) return 1.f;
    const float t = FMath::Clamp((AoADeg - OnsetDeg) / FMath::Max(FullDeg - OnsetDeg, 0.1f), 0.f, 1.f);
    return FMath::Lerp(1.f, RetainFraction, t * t * (3.f - 2.f * t));
}

void EvaluateLumpedAerodynamics_Internal(const FAircraftPhysicsConfig& C, float Dt, FAircraftPhysicsState& State, FAircraftSimpleStepScratch& S, FAircraftAirDataOutput&, FAircraftAeroOutput&)
{
    // ── 7.  LIFT ──────────────────────────────────────────────────────────────

    // Stall AoA shifts down with flap deployment.
    S.EffectiveStallAoA = FMath::Max(C.Aerodynamics.StallAoA_Degrees - C.Aerodynamics.FlapStallAoAOffset * S.InFlap, 5.f);
    S.EffectiveStallFullDrop = FMath::Max(C.Aerodynamics.StallAoA_FullDrop_Degrees, S.EffectiveStallAoA + 1.f);

    // Lumped internal stall state also drives buffet. Qualify only its
    // published warning later; station mode owns its separate separation.
    S.StallFactor = ComputeStallFactor_Internal(FMath::Abs(S.AoA_deg),
        S.EffectiveStallAoA, S.EffectiveStallFullDrop, C.Aerodynamics.StallCL_RetainFraction);
    S.bIsStalled = (S.StallFactor < 0.95f);

    float CL;
    if (C.Aerodynamics.LiftCurve_AoA.IsValid())
    {
        // Curve mode: the artist-authored curve already encodes the post-stall CL
        // shape (keys at 25°, 30°, 35°, 45° capture the real drop).
        // Multiplying by S.StallFactor would DOUBLE-DIP, reducing CL to ~67% of the
        // curve value at 30° AoA. The curve IS the stall model — do not touch it.
        CL = EvaluateCurve_Internal(C.Tables, C.Aerodynamics.LiftCurve_AoA, S.AoA_deg, 0.f);
    }
    else
    {
        // Linear model: CL_Zero + CL_Alpha × α has no built-in stall.
        // S.StallFactor is the only thing preventing CL from growing without bound.
        CL = C.Aerodynamics.CL_Zero + C.Aerodynamics.CL_Alpha * S.AoA_rad;
        CL *= S.StallFactor;
    }

    // Retain the curve/stall result before adding flap lift. The analytic
    // drag polar uses this base circulation with the same flow multipliers.
    const float CleanCL = CL;

    // Flap ΔCL is added BEFORE the S.Mach lift correction so that flap
    // effectiveness is correctly reduced near transonic speeds, exactly like
    // the base wing lift. At takeoff/landing speeds (S.Mach ≪ 0.5) LiftCurve_Mach
    // ≈ 1.0 so this makes no practical difference during normal flap use.
    S.FlapDeltaCL = C.Aerodynamics.FlapCurve_CL.IsValid()
        ? EvaluateCurve_Internal(C.Tables, C.Aerodynamics.FlapCurve_CL, S.InFlap, 0.f)
        : (C.Aerodynamics.FlapCL_Max * S.InFlap);
    CL += S.FlapDeltaCL;

    const float MachLiftMultiplier = C.Aerodynamics.bEnableMachEffects
        ? EvaluateCurve_Internal(C.Tables, C.Aerodynamics.LiftCurve_Mach, S.Mach, 1.f) : 1.f;
    CL *= MachLiftMultiplier;

    // Ground effect: clamp Alt to >= 0 and reduce the induced-drag term separately.
    float GroundEffectInducedScale = 1.f;
    float GroundEffectLiftMultiplier = 1.f;
    if (C.Aerodynamics.GroundEffectAltitude > 0.f)
    {
        const float AltGE = FMath::Max(S.AGL_m, 0.f);
        if (S.bGroundSampleValid && AltGE < C.Aerodynamics.GroundEffectAltitude)
        {
            GroundEffectLiftMultiplier = FMath::Lerp(1.f, C.Aerodynamics.GroundEffectMaxMultiplier, 1.f - AltGE / C.Aerodynamics.GroundEffectAltitude);
            CL *= GroundEffectLiftMultiplier;
            const float HeightToHalfSpan = 2.f * AltGE / FMath::Max(C.Geometry.Wingspan_m, 0.01f);
            GroundEffectInducedScale = 1.f - FMath::Exp(-2.48f * FMath::Pow(HeightToHalfSpan, 0.768f));
        }
    }

    S.Lift_N = S.qS * CL * C.Aerodynamics.GlobalAeroScale;

    FVector LiftDir = S.Up;
    if (S.bMoving)
    {
        const FVector VelDir = S.Vel_ms * (1.f / S.Airspeed);
        const FVector LiftNorm = (S.Up - VelDir * static_cast<float>(FVector::DotProduct(S.Up, VelDir))).GetSafeNormal();
        // When body up is parallel to the flow, a lift direction is undefined.
        // A zero direction avoids creating a force along the relative wind.
        LiftDir = LiftNorm;
    }

    S.LiftForce_UE = LiftDir * (S.Lift_N * JetPhysics::kMToCm);

    // ── 8.  DRAG ──────────────────────────────────────────────────────────────

    float CD;
    if (C.Aerodynamics.bEnableMachEffects && C.Aerodynamics.DragCurve_Mach.IsValid())
    {
        CD = EvaluateCurve_Internal(C.Tables, C.Aerodynamics.DragCurve_Mach, S.Mach, C.Aerodynamics.CD_Parasitic);
    }
    else
    {
        // Induced drag is computed from the CLEAN CL (without flap ΔCL) so that
        // FlapCD_Max is the sole and explicit flap drag term. Using the post-flap
        // CL here would double-count flap drag:
        //   CD_induced(CL + FlapΔCL) = k×(CL + FlapΔCL)² ≠ k×CL² + FlapCD
        // Transform the retained base directly instead of subtracting a flap
        // increment from lift that has already received Mach and ground gains.
        const float CL_Clean = CleanCL * MachLiftMultiplier * GroundEffectLiftMultiplier;
        CD = C.Aerodynamics.CD_Parasitic;
        CD += C.Aerodynamics.CD_InducedFactor * (CL_Clean * CL_Clean) * GroundEffectInducedScale;
    }
    const bool bCurveOwnsWave=C.Aerodynamics.bEnableMachEffects && C.Aerodynamics.DragCurve_Mach.IsValid() &&
        C.Aerodynamics.bDragCurveMachIncludesWaveDrag;
    if(!bCurveOwnsWave)CD+=ComputeAircraftWaveDragCoefficient_Internal(C.Aerodynamics,S.Mach);
    CD += C.Aerodynamics.FlapCD_Max * S.InFlap;                          // flap drag — sole explicit term
    if(C.Aerodynamics.DevicesCount==0)CD += C.Aerodynamics.AirbrakeDragCoefficient * S.InAirbrake;
    CD += S.bGearDown ? C.Aerodynamics.GearDownDragCD : 0.f;

    S.Drag_N = S.qS * CD * C.Aerodynamics.GlobalAeroScale;
    S.DragForce_UE = S.bMoving
        ? (-S.Vel_ms / S.Airspeed) * (S.Drag_N * JetPhysics::kMToCm) : FVector::ZeroVector;

    // ── 9.  SIDESLIP LATERAL FORCE ────────────────────────────────────────────

    S.SideForce_UE = FVector::ZeroVector;
    if (C.Aerodynamics.bEnableSideslipForces && FMath::Abs(S.Beta_rad) > 0.001f)
        S.SideForce_UE = S.Right * (S.qS * (-S.Beta_rad * C.Aerodynamics.SideForceDerivative) * JetPhysics::kMToCm * C.Aerodynamics.GlobalAeroScale);

}

void EvaluateSimpleAeroMoments_Internal(const FAircraftPhysicsConfig& C, float Dt, FAircraftPhysicsState& State, FAircraftSimpleStepScratch& S, FAircraftAirDataOutput&, FAircraftAeroOutput&, bool bArcadeAssists)
{
    // ── 15. AERODYNAMIC RATE DAMPING  (Cmq / Clp / Cnr) ─────────────────────
    //
    //  T = C_rate × S.q × S × ref² × ω / (2V)
    //
    //  This is the PHYSICALLY CORRECT angular damping from aerodynamics:
    //    Cmq:  pitch rate damping from horizontal tail sweeping through air.
    //    Clp:  roll rate damping from differential drag on advancing/retreating wing.
    //    Cnr:  yaw rate damping from vertical tail.
    //
    //  Unlike the old DampTorque (which multiplied by I and double-counted the
    //  P-controller gain causing numerical instability), this scales as S.q/V:
    //    - Zero at zero airspeed → no phantom damping at rest
    //    - Grows with airspeed → heavy controls at high speed (realistic)
    //    - Numerically stable: effective rate << 1/dt at all speeds
    //
    //  All derivatives must be negative (stable convention — opposes rotation).

    S.inv2V = S.bMoving ? 0.5f / S.Airspeed : 0.f;

    // Multiply by kNmToUE to convert N·m → Chaos torque units (kg·cm²/s²).
    // Note: these are NOT multiplied by I — that is intentional.
    // The Chaos integrator divides by I internally: ω += InvI × τ × dt.
    S.AeroDampTorque_Local = FVector(
        C.Aerodynamics.Clp * S.q * C.Geometry.WingArea * C.Geometry.Wingspan_m * C.Geometry.Wingspan_m * S.LocalOmega.X * S.inv2V * JetPhysics::kNmToUE,
        C.Aerodynamics.Cmq * S.q * C.Geometry.WingArea * C.Geometry.MeanAerodynamicChord_m * C.Geometry.MeanAerodynamicChord_m * S.LocalOmega.Y * S.inv2V * JetPhysics::kNmToUE,
        C.Aerodynamics.Cnr * S.q * C.Geometry.WingArea * C.Geometry.Wingspan_m * C.Geometry.Wingspan_m * S.LocalOmega.Z * S.inv2V * JetPhysics::kNmToUE);

    S.TrimAoA_rad = FMath::DegreesToRadians(C.Aerodynamics.TrimAoA_Degrees);
    S.StabTorque_Local = FVector::ZeroVector;

    // ── AoA / β CLAMP for stability derivatives ───────────────────────────────
    //
    //  Stability derivatives (Cmα, Cnβ, Clβ) are linear models valid near cruise
    //  AoA (typically 0°–25°). At large angles they are pure extrapolation:
    //
    //  Arcade loop bug: at the top of a 360° pitch loop, AoA ≈ 90° because the
    //  velocity is forward while the nose points up. Arcade's restoring Cmα
    //  at AoA=90° can generate a large moment opposing the loop — more than the
    //  pilot's full pitch authority (634,000 N·m) — making the loop impossible.
    //
    //  Clamp to ±45°:  pilot authority / stability ratio = 0.71 → pilot always wins.
    //  Clamp to ±80°:  ratio = 1.30 → stability BLOCKS the loop (current bug).
    //
    //  The clamp applies only to stability TORQUES. Stall detection, AeroDampTorque,
    //  and g-force calculation still use the raw (unclamped) AoA and Beta values.
    S.kMaxStabAoA = 45.f * (UE_PI / 180.f);  // radians — ±45°
    S.kMaxStabBeta = 30.f * (UE_PI / 180.f);  // radians — ±30°
    S.StabAoA_rad = FMath::Clamp(S.AoA_rad, -S.kMaxStabAoA, S.kMaxStabAoA);
    S.StabBeta_rad = FMath::Clamp(S.Beta_rad, -S.kMaxStabBeta, S.kMaxStabBeta);

    if (FMath::Abs(C.Aerodynamics.LongitudinalStaticStability) > 0.001f)
        S.StabTorque_Local.Y -= (S.StabAoA_rad - S.TrimAoA_rad)
        * C.Aerodynamics.LongitudinalStaticStability * S.qS_chord * JetPhysics::kNmToUE;

    // Directional stability: β < 0 (nose right) → += negative → yaw left (restoring) ✓
    if (C.Aerodynamics.DirectionalStability > 0.001f)
        S.StabTorque_Local.Z += S.StabBeta_rad * C.Aerodynamics.DirectionalStability * S.qS_span * JetPhysics::kNmToUE;

    if (FMath::Abs(C.Aerodynamics.DihedralEffect) > 0.001f)
        S.StabTorque_Local.X += S.StabBeta_rad * C.Aerodynamics.DihedralEffect * S.qS_span * JetPhysics::kNmToUE;

    // ── 16. STABILITY ASSISTS ─────────────────────────────────────────────────
    //
    //  All assist torques use a FIXED gain (S.kAssistGain = 2 /s) independent of
    //  ControlResponseGain. This keeps assist strength determined purely by the
    //  config parameters (AutoLevelRollStrength, CoordinatedTurnAssist, etc.)
    //  and not by the flight-model preset. Without this fix, Arcade (Gain=8)
    //  would produce 4× stronger auto-level than Realistic (Gain=2) for identical
    //  config values, which is wrong — assist feel is an aircraft property.

    S.kAssistGain = 2.f;    // [1/s] — 500 ms time constant, preset-independent
    S.kCoordGain = 1.5f;   // [1/s] — 670 ms washout, prevents double-yaw-controller

    S.AssistTorque_Local = FVector::ZeroVector;

    if (bArcadeAssists && C.Controls.AutoLevelRollStrength > 0.001f)
    {
        // BankSin = sin(bank angle) = DotProduct(Right_world, WorldUp).
        // When rolled RIGHT 30°: S.Right.Z ≈ -0.5 → BankSin < 0.
        // Right wing down requires +X torque to raise it toward level.
        //
        // Using sin(bank) directly instead of Asin(sin(bank)):
        //   Asin at ±1 (±90° bank) = ±π/2 ≈ ±1.571 — produces abrupt torque spike.
        //   Sin stays smoothly bounded [-1, 1] with no discontinuity. ✓
        const float BS = FMath::Clamp(
            static_cast<float>(FVector::DotProduct(S.Right, FVector::UpVector)), -1.f, 1.f);
        const float NeutralWeight = 1.f - SmoothUnit((FMath::Abs(S.InRoll) - 0.02f) / 0.08f);
        S.AssistTorque_Local.X -= BS * NeutralWeight * C.Controls.AutoLevelRollStrength * S.Ixx_UE * S.kAssistGain;
    }

    if (bArcadeAssists && C.Controls.AutoLevelPitchStrength > 0.001f)
    {
        // PitchSin = sin(pitch above horizon) = dot(Fwd_world, WorldUp).
        // Nose up requires +Y torque in Unreal body axes to pitch down.
        // Using sin directly (see AutoLevelRoll comment above for reasoning).
        const float PS = FMath::Clamp(
            static_cast<float>(FVector::DotProduct(S.Fwd, FVector::UpVector)), -1.f, 1.f);
        const float NeutralWeight = 1.f - SmoothUnit((FMath::Abs(S.InPitch) - 0.02f) / 0.08f);
        S.AssistTorque_Local.Y += PS * NeutralWeight * C.Controls.AutoLevelPitchStrength * S.Iyy_UE * S.kAssistGain;
    }

    if (bArcadeAssists && C.Controls.CoordinatedTurnAssist > 0.001f)
    {
        // A banked coordinated turn needs nonzero body yaw rate even at zero sideslip.
        // Add sideslip correction to the steady-turn rate, then cap the demand.
        // S.kCoordGain is separate from S.kAssistGain to allow independent tuning.
        const float BankTurnRate = S.Airspeed>10.f ?
            -float(FVector::DotProduct(S.Right, FVector::UpVector)) *
                S.EffectiveGravityMagnitude_SI / S.Airspeed : 0.f;
        const float SlipCorrection = S.Beta_rad * C.Controls.CoordinatedTurnAssist *
            FMath::DegreesToRadians(C.Controls.MaxYawRate);
        const float TYR = FMath::Clamp(BankTurnRate + SlipCorrection,
            -FMath::DegreesToRadians(C.Controls.MaxYawRate),
            FMath::DegreesToRadians(C.Controls.MaxYawRate));
        const float RudderNeutralWeight = 1.f - SmoothUnit((FMath::Abs(S.InYaw) - 0.02f) / 0.08f);
        S.AssistTorque_Local.Z += RudderNeutralWeight * (TYR - S.LocalOmega.Z) * S.Izz_UE * S.kCoordGain;
    }

    // ── YAW-ROLL COUPLING (in stability torques, kept here for context) ────────
    //  Applied as a roll torque induced by yaw input — proverse coupling.
    //  Uses S.kAssistGain (defined above, function scope) — not ControlResponseGain.
    if (bArcadeAssists && FMath::Abs(C.Controls.YawRollCouplingFactor) > 0.001f)
    {
        const float CR = S.sYaw * C.Controls.YawRollCouplingFactor * S.RAuth * FMath::DegreesToRadians(C.Controls.MaxRollRate);
        S.AssistTorque_Local.X -= CR * S.Ixx_UE * S.kAssistGain;
    }

    // ── 17. AIRBRAKE + FLAP PITCH MOMENTS ────────────────────────────────────
    //  In Unreal body axes, airbrake nose-up is -Y and flap nose-down is +Y.

    S.AirbrakeFlapTorque_Local = FVector(0.f,
        (-(C.Aerodynamics.DevicesCount==0?S.InAirbrake * C.Aerodynamics.AirbrakePitchMoment:0.f) + S.InFlap * C.Aerodynamics.FlapCm_Max) * S.qS_chord * JetPhysics::kNmToUE,
        0.f);

    // ── 18. STALL TORQUES ─────────────────────────────────────────────────────

    State.BuffetRollPhase = FMath::Fmod(State.BuffetRollPhase + C.Aerodynamics.StallBuffetRollFrequency * JetPhysics::kTwoPi * Dt, JetPhysics::kTwoPi);
    State.BuffetPitchPhase = FMath::Fmod(State.BuffetPitchPhase + C.Aerodynamics.StallBuffetPitchFrequency * JetPhysics::kTwoPi * Dt, JetPhysics::kTwoPi);

    State.StallIntensity = FMath::FInterpTo(
        State.StallIntensity, S.bIsStalled ? (1.f - S.StallFactor) : 0.f, Dt, C.Aerodynamics.StallIntensityInterpRate);

    S.StallTorque_Local = FVector::ZeroVector;
    if (State.StallIntensity > 0.001f && C.Aerodynamics.StallBehavior != EStallBehavior::None)
    {
        const float K = State.StallIntensity * C.Aerodynamics.StallTorquePeak * JetPhysics::kNmToUE;
        if (C.Aerodynamics.StallBehavior == EStallBehavior::SoftDrop)
            S.StallTorque_Local.Y += K * C.Aerodynamics.SoftDropPitchMomentFraction;
        else
        {
            S.StallTorque_Local.X = FMath::Sin(State.BuffetRollPhase) * K;
            S.StallTorque_Local.Y = FMath::Sin(State.BuffetPitchPhase + C.Aerodynamics.StallBuffetPitchPhaseOffset)
                * K * C.Aerodynamics.StallBuffetPitchFraction;
        }
    }
    // Scale every aerodynamic moment consistently with the forces. Arcade
    // control and assist torques remain independent of aerodynamic scaling.
    S.AeroDampTorque_Local*=C.Aerodynamics.GlobalAeroScale;
    S.StabTorque_Local*=C.Aerodynamics.GlobalAeroScale;
    S.AirbrakeFlapTorque_Local*=C.Aerodynamics.GlobalAeroScale;
    S.StallTorque_Local*=C.Aerodynamics.GlobalAeroScale;
}

namespace
{
const FAircraftDamageTargetPhysics* FindStationDamageTarget(const FAircraftPhysicsConfig& Config,
    int32 StationIndex, const FAircraftDamageState& Damage, float& OutDamage, bool& bOutSevered)
{
    OutDamage=0; bOutSevered=false;
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        const auto& Target=Config.Damage.Targets[I];
        if (Target.TargetType==EAircraftDamageTargetType::AeroStation && Target.DomainIndex==StationIndex)
        {
            OutDamage=FMath::Clamp(Damage.Targets[I].AppliedDamage,0.f,1.f);
            bOutSevered=Damage.Targets[I].bSevered || OutDamage>=1.f;
            return &Target;
        }
    }
    return nullptr;
}

bool HasTable(const FAircraftCurveTablePoolPhysics& Pool, FAircraftTableHandle Handle)
{
    return Handle.Index<Pool.TableCount;
}

FAircraftTableHandle ResolveAeroTable(const FAircraftCurveTablePoolPhysics& Pool,
    FAircraftTableHandle Station, FAircraftTableHandle Global)
{
    return HasTable(Pool,Station) ? Station : Global;
}

float EvaluateAeroTable(const FAircraftCurveTablePoolPhysics& Pool, FAircraftTableHandle Handle,
    float AlphaRadians, float Mach, float IncidenceRadians, float Fallback)
{
    if(!HasTable(Pool,Handle)) return Fallback;
    const auto& Table=Pool.Tables[Handle.Index];
    const float Alpha=Table.AxisUnits[0]==EAircraftTableUnits::Degrees ?
        FMath::RadiansToDegrees(AlphaRadians) : AlphaRadians;
    const float Incidence=Table.AxisUnits[2]==EAircraftTableUnits::Degrees ?
        FMath::RadiansToDegrees(IncidenceRadians) : IncidenceRadians;
    return EvaluateTable_Internal(Pool,Handle,FVector(Alpha,Mach,Incidence),Fallback);
}

FVector StationWorldPosition(const FAircraftBodyState& Body, const FVector& PositionDatumFRDM)
{
    return Body.DatumWorldM+Body.Orientation.RotateVector(
        AircraftPhysicsMath::PolarUEToFRD_Internal(PositionDatumFRDM));
}

struct FStationPrepared
{
    FVector PositionDatumFRDM=FVector::ZeroVector;
    FVector PositionWorldM=FVector::ZeroVector;
    FVector RelativeVelocityFRD=FVector::ZeroVector;
    float Damage=0, EffectiveAreaM2=0, ControlIncidence=0, PreliminaryAlpha=0;
    bool bSevered=false;
    const FAircraftDamageTargetPhysics* DamageTarget=nullptr;
};

void PrepareStation(const FAircraftPhysicsConfig& Config, int32 Index,
    const FAircraftBodyState& Body, const FAircraftAtmosphereField& Atmosphere,
    const FAircraftAirData& AirData, const FAircraftSurfaceState& Surfaces,
    const FAircraftPropwashField& Propwash, const FAircraftDamageState& Damage,
    FStationPrepared& Out)
{
    const auto& Station=Config.Geometry.Stations[Index];
    bool bSevered=false; float DamageAmount=0;
    Out.DamageTarget=FindStationDamageTarget(Config,Index,Damage,DamageAmount,bSevered);
    Out.Damage=DamageAmount; Out.bSevered=bSevered;
    Out.PositionDatumFRDM=Station.PositionDatumFRDM;
    if (Out.DamageTarget)
        Out.PositionDatumFRDM=FMath::Lerp(Station.PositionDatumFRDM,
            Out.DamageTarget->InboardAerodynamicCenterDatumFRDM,DamageAmount);
    Out.PositionWorldM=StationWorldPosition(Body,Out.PositionDatumFRDM);
    const FVector ArmFRD=Out.PositionDatumFRDM-Body.COMDatumFRDM;
    const FVector AtmosphericDeltaWorld=SampleAtmosphericVelocityDifference_Internal(Atmosphere,Out.PositionWorldM,Body.COMWorldM);
    const FVector AtmosphericDeltaFRD=AircraftPhysicsMath::PolarUEToFRD_Internal(
        Body.Orientation.UnrotateVector(AtmosphericDeltaWorld));
    Out.RelativeVelocityFRD=AirData.RelativeVelocityFRD+
        FVector::CrossProduct(Body.AngularVelocityFRD,ArmFRD)-AtmosphericDeltaFRD+
        Propwash.VelocityAtStationFRDMps[Index];
    Out.ControlIncidence=Surfaces.Count>0 ? Surfaces.StationIncidenceRadians[Index] :
        Surfaces.PitchCommand*Station.ControlInputToIncidenceRadians.X+
        Surfaces.RollCommand*Station.ControlInputToIncidenceRadians.Y+
        Surfaces.YawCommand*Station.ControlInputToIncidenceRadians.Z;
    const float U=FVector::DotProduct(Out.RelativeVelocityFRD,Station.ChordFRD);
    const float W=-FVector::DotProduct(Out.RelativeVelocityFRD,Station.LiftNormalFRD);
    Out.PreliminaryAlpha=FMath::Atan2(W,U)+Out.ControlIncidence;
    Out.EffectiveAreaM2=Station.AreaM2*(1.f-DamageAmount);
}
}

bool CanCommitAerodynamicDamage_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Applied, const FAircraftDamageState& Candidate,
    bool bAllowDomainOnlySeverance)
{
    if (Config.Execution.bLumpedAero) return false;
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        const auto& Before=Applied.Targets[I];
        const auto& After=Candidate.Targets[I];
        if (After.AppliedDamage<=Before.AppliedDamage && After.bSevered==Before.bSevered) continue;
        const auto& Target=Config.Damage.Targets[I];
        if (Target.TargetType!=EAircraftDamageTargetType::AeroStation ||
            Target.DomainIndex>=Config.Geometry.StationsCount) return false;
        if ((After.bSevered || After.AppliedDamage>=1.f) && !bAllowDomainOnlySeverance) return false;
    }
    return true;
}

void EvaluateAerodynamics_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftBodyState& Body,
    const FAircraftAtmosphereField& Atmosphere, const FAircraftAirData& AirData,
    const FAircraftSurfaceState& Surfaces, const FAircraftPropwashField& Propwash,
    const FAircraftGroundSamples& Ground, const FAircraftDamageState& Damage,
    FAircraftPhysicsState& State, FAircraftForceMoment& OutLoads,
    FAircraftAeroDiagnostics* Diagnostics)
{
    OutLoads={};
    if (Diagnostics) *Diagnostics={};
    if (Config.Execution.bLumpedAero) return;
    State.StallIntensity=0.f;
    if (Config.Geometry.StationsCount==0) return;

    FAircraftAeroDeviceEffects DeviceEffects;
    EvaluateAeroDeviceEffects_Internal(Config,Body,Atmosphere,AirData,Surfaces,Propwash,Damage,DeviceEffects);

    float ControlProfileCD[AircraftLimits::MaxAeroStations];
    ComputeAircraftControlProfileDrag_Internal(Config,Surfaces,ControlProfileCD);
    FStationPrepared Prepared[AircraftLimits::MaxAeroStations];
    float SourceAttachedFraction[AircraftLimits::MaxAeroStations]{};
    for(uint8 I=0;I<Config.Geometry.StationsCount;++I)
    {
        const auto& Station=Config.Geometry.Stations[I];
        if (!Station.bEnabled)
        {
            State.Stations[I]={};
            continue;
        }
        PrepareStation(Config,I,Body,Atmosphere,AirData,Surfaces,Propwash,Damage,Prepared[I]);
        if (Prepared[I].bSevered) State.Stations[I]={};
        SourceAttachedFraction[I]=Prepared[I].bSevered ? 0.f :
            (1.f-FMath::Clamp(State.Stations[I].Separation,0.f,1.f))*DeviceEffects.StationLiftRetention[I];
    }

    for(uint8 I=0;I<Config.Geometry.StationsCount;++I)
    {
        const auto& Station=Config.Geometry.Stations[I];
        auto& StationState=State.Stations[I];
        auto& P=Prepared[I];
        if (!Station.bEnabled) continue;
        if (Diagnostics) ++Diagnostics->StationEvaluations;

        FVector Relative=P.RelativeVelocityFRD;
        if (P.bSevered)
        {
            StationState={};
            const float Speed=float(Relative.Size());
            const FVector VHat=Speed>UE_SMALL_NUMBER ? Relative/Speed : Station.ChordFRD;
            const float Q=0.5f*AirData.Density*Speed*Speed;
            const float RootArea=P.DamageTarget ? P.DamageTarget->SeveredRootDragAreaM2 : 0.f;
            const FVector Force=-VHat*(Q*RootArea*Config.Aerodynamics.GlobalAeroScale);
            const FVector Moment=FVector::CrossProduct(P.PositionDatumFRDM-Body.COMDatumFRDM,Force);
            OutLoads.ForceBodyN+=Force; OutLoads.MomentBodyNm+=Moment;
            if (Diagnostics && Diagnostics->StationCount<AircraftLimits::MaxAeroStations)
            {
                auto& D=Diagnostics->Stations[Diagnostics->StationCount++];
                D.StationId=Station.StationId; D.Damage=1.f; D.EffectiveAreaM2=0;
                D.CD=RootArea/FMath::Max(Station.AreaM2,UE_SMALL_NUMBER); D.DynamicPressurePa=Q;
                D.ForceBodyN=Force; D.MomentBodyNm=Moment;
            }
            continue;
        }
        if (Station.WakeSourceMask!=0)
        {
            float WeightedAlpha=0, TotalWeight=0, TotalSourceArea=0;
            float DownstreamDistance=0, AreaWeightedDistance=0;
            for(uint8 SourceIndex=0;SourceIndex<Config.Geometry.StationsCount;++SourceIndex)
            {
                if ((Station.WakeSourceMask&(uint16(1)<<SourceIndex))==0) continue;
                const FStationPrepared& Source=Prepared[SourceIndex];
                if (!Config.Geometry.Stations[SourceIndex].bEnabled || Source.bSevered) continue;
                const float SourceArea=FMath::Max(Source.EffectiveAreaM2,0.f);
                const float Weight=SourceArea*SourceAttachedFraction[SourceIndex];
                WeightedAlpha+=Source.PreliminaryAlpha*Weight;
                const float Distance=FMath::Max(0.f,Source.PositionDatumFRDM.X-P.PositionDatumFRDM.X);
                DownstreamDistance+=Distance*Weight;
                AreaWeightedDistance+=Distance*SourceArea;
                TotalWeight+=Weight;
                TotalSourceArea+=SourceArea;
            }
            if (TotalSourceArea<=UE_SMALL_NUMBER)
                StationState.Wake=0;
            else
            {
                const float TargetWake=TotalWeight>UE_SMALL_NUMBER?(Config.Aerodynamics.DownwashZeroRadians+
                    Config.Aerodynamics.DownwashGradient*(WeightedAlpha/TotalWeight))*
                    (TotalWeight/TotalSourceArea):0.f;
                if (Config.Aerodynamics.bEnableWakeLag)
                {
                    // Zero circulation changes the target, not the finite wake transport time.
                    const float Distance=TotalWeight>UE_SMALL_NUMBER?DownstreamDistance/TotalWeight:
                        AreaWeightedDistance/TotalSourceArea;
                    const float Tau=FMath::Max(Distance/FMath::Max(float(Relative.Size()),Config.Aerodynamics.WakeMinimumSpeedMps),0.001f);
                    StationState.Wake=TargetWake+(StationState.Wake-TargetWake)*FMath::Exp(-float(Step.DtSeconds)/Tau);
                }
                else StationState.Wake=TargetWake;
                Relative+=Station.LiftNormalFRD*(float(Relative.Size())*StationState.Wake*Station.WakeInfluence);
            }
        }

        const float Speed=float(Relative.Size());
        const float QTotal=0.5f*AirData.Density*Speed*Speed;
        const FVector VHat=Speed>UE_SMALL_NUMBER ? Relative/Speed : Station.ChordFRD;
        FVector LiftDirection=FVector::CrossProduct(Station.SpanFRD,VHat).GetSafeNormal();
        if (LiftDirection.IsNearlyZero())
            LiftDirection=(Station.LiftNormalFRD-VHat*FVector::DotProduct(Station.LiftNormalFRD,VHat)).GetSafeNormal();
        if (FVector::DotProduct(LiftDirection,Station.LiftNormalFRD)<0) LiftDirection*=-1.f;
        FVector SideDirection=(Station.SpanFRD-VHat*FVector::DotProduct(Station.SpanFRD,VHat)).GetSafeNormal();
        if (SideDirection.IsNearlyZero()) SideDirection=Station.SpanFRD;
        const float U=FVector::DotProduct(Relative,Station.ChordFRD);
        const float W=-FVector::DotProduct(Relative,Station.LiftNormalFRD);
        const float SpanVelocity=FVector::DotProduct(Relative,Station.SpanFRD);
        const float SectionSpeedSquared=U*U+W*W;
        const float Q=0.5f*AirData.Density*SectionSpeedSquared;
        const float FlowAlpha=Speed>UE_SMALL_NUMBER ? FMath::Atan2(W,U) : 0.f;
        const float Alpha=Speed>UE_SMALL_NUMBER ? FlowAlpha+P.ControlIncidence : 0.f;
        const float Beta=Speed>UE_SMALL_NUMBER ? FMath::Atan2(SpanVelocity,FMath::Sqrt(U*U+W*W)) : 0.f;

        if (Speed<0.5f)
        {
            StationState.LaggedFlowAlphaRadians=0; StationState.Separation=0; StationState.Wake=0;
        }
        const bool bDynamicStall=Config.Aerodynamics.bEnableDynamicStall && Speed>=0.5f;
        float EffectiveFlowAlpha=FlowAlpha;
        if (bDynamicStall)
        {
            const float TauAlpha=FMath::Max(Config.Aerodynamics.DynamicStallAngleLagFactor*Station.ChordM/
                (2.f*Speed),Config.Aerodynamics.DynamicStallMinimumTimeSeconds);
            // Flow history is circular and excludes achieved mechanical incidence.
            // Mixing lagged total alpha with current incidence corrupts 3D table X.
            const float Delta=FMath::UnwindRadians(FlowAlpha-StationState.LaggedFlowAlphaRadians);
            StationState.LaggedFlowAlphaRadians=FMath::UnwindRadians(StationState.LaggedFlowAlphaRadians+
                Delta*(1.f-FMath::Exp(-float(Step.DtSeconds)/TauAlpha)));
            EffectiveFlowAlpha=StationState.LaggedFlowAlphaRadians;
        }
        else StationState.LaggedFlowAlphaRadians=FlowAlpha;
        const float EffectiveAlpha=Speed>UE_SMALL_NUMBER ?
            FMath::UnwindRadians(EffectiveFlowAlpha+P.ControlIncidence) : 0.f;
        const float FlapStallShift=FMath::DegreesToRadians(Config.Aerodynamics.FlapStallAoAOffset)*
            Surfaces.FlapFraction*Station.FlapEffectiveness;
        const float StallOnset=Config.Aerodynamics.DynamicStallOnsetRadians-FlapStallShift;
        const float StallRecovery=Config.Aerodynamics.DynamicStallRecoveryRadians-FlapStallShift;
        const float Threshold=bDynamicStall ? FMath::Lerp(StallOnset,StallRecovery,
            SmoothUnit(StationState.Separation)) : StallOnset;
        // Both modes use the same authored transition; only the dynamic mode
        // adds flow/separation memory and onset/recovery hysteresis.
        const float Equilibrium=SmoothUnit((FMath::Abs(EffectiveAlpha)-Threshold)/
            Config.Aerodynamics.StationSeparationTransitionRadians);
        if (bDynamicStall)
            StationState.Separation=Equilibrium+(StationState.Separation-Equilibrium)*
                FMath::Exp(-float(Step.DtSeconds)/FMath::Max(Config.Aerodynamics.SeparationTimeSeconds,0.001f));
        else StationState.Separation=Equilibrium;
        const float Separation=StationState.Separation;

        // Aggregate status from meaningful local section flow only. Preserve
        // the continuous separation/coefficient state and all loads below it.
        if(P.EffectiveAreaM2>UE_SMALL_NUMBER&&HasMeaningfulStallFlow_Internal(Q))
            State.StallIntensity=FMath::Max(State.StallIntensity,Separation);

        const FAircraftTableHandle LiftTable=ResolveAeroTable(Config.Tables,Station.LiftTable,Config.Aerodynamics.LiftTable);
        const FAircraftTableHandle DragTable=ResolveAeroTable(Config.Tables,Station.DragTable,Config.Aerodynamics.DragTable);
        const FAircraftTableHandle MomentTable=ResolveAeroTable(Config.Tables,Station.MomentTable,Config.Aerodynamics.MomentTable);
        const bool bLiftTable=HasTable(Config.Tables,LiftTable);
        const float AttachedCL=Station.CL0+Station.CLAlphaPerRadian*EffectiveAlpha;
        const float SeparatedCL=Config.Aerodynamics.SeparatedLiftScale*FMath::Sin(2.f*EffectiveAlpha)*FMath::Cos(EffectiveAlpha);
        const float LiftTableAlpha=bLiftTable && Config.Tables.Tables[LiftTable.Index].Dimensions==3 ?
            EffectiveFlowAlpha : EffectiveAlpha;
        const float TableCL=bLiftTable ? EvaluateAeroTable(Config.Tables,LiftTable,LiftTableAlpha,AirData.Mach,P.ControlIncidence,AttachedCL) : AttachedCL;
        float CL=FMath::Lerp(TableCL,SeparatedCL,Separation);
        const float FlapCL=Config.Aerodynamics.FlapCL_Max*Surfaces.FlapFraction*Station.FlapEffectiveness;
        CL+=FlapCL;

        float GroundEffectInducedScale=1.f;
        float GroundEffectLiftMultiplier=1.f;
        if (Station.bEnableGroundEffect && Station.Role==EAircraftAeroStationRole::Wing &&
            (I<Ground.Count || Config.Atmosphere.bEnableOceanSurface))
        {
            const FAircraftGroundSample Sample=ResolveAircraftSurface_Internal(Config.Atmosphere,P.PositionWorldM,
                Step.SimulationTimeSeconds,I<Ground.Count ? Ground.Samples[I] : FAircraftGroundSample{});
            if (Sample.bValid)
            {
                const float Height=FMath::Max(0.f,float(FVector::DotProduct(P.PositionWorldM-Sample.PointWorldM,Sample.NormalWorld)));
                const float Ratio=2.f*Height/FMath::Max(Config.Geometry.Wingspan_m,0.01f);
                const float NearGroundScale=1.f-FMath::Exp(-2.48f*FMath::Pow(FMath::Max(Ratio,0.f),0.768f));
                GroundEffectInducedScale=NearGroundScale;
                GroundEffectLiftMultiplier=1.f+Config.Aerodynamics.GroundEffectLiftSlopeIncrease*(1.f-GroundEffectInducedScale);
                CL*=GroundEffectLiftMultiplier;
            }
        }
        CL=FMath::Clamp(CL,-Config.Aerodynamics.MaximumAbsoluteLiftCoefficient,
            Config.Aerodynamics.MaximumAbsoluteLiftCoefficient);
        const float LiftRetention=DeviceEffects.StationLiftRetention[I];
        CL*=LiftRetention;

        const bool bDragTable=HasTable(Config.Tables,DragTable);
        const float DragTableAlpha=bDragTable && Config.Tables.Tables[DragTable.Index].Dimensions==3 ?
            EffectiveFlowAlpha : EffectiveAlpha;
        float ProfileCD=bDragTable ? EvaluateAeroTable(Config.Tables,DragTable,DragTableAlpha,AirData.Mach,P.ControlIncidence,Station.CD0) :
            Station.CD0+Separation*1.1f*FMath::Square(FMath::Sin(EffectiveAlpha));
        // IncrementalProfile adds profile drag and recomputes induced drag from total circulation.
        // TotalCoefficient treats FlapCD_Max as the complete flap-drag increment, so induced drag
        // remains based on the unflapped circulation and the authored increment is added once.
        const float FlapCD=Config.Aerodynamics.FlapCD_Max*Surfaces.FlapFraction*Station.FlapEffectiveness;
        const float InducedReferenceCL=Config.Aerodynamics.FlapDragModel==EAircraftFlapDragModel::TotalCoefficient ?
            CL-FlapCL*GroundEffectLiftMultiplier*LiftRetention : CL;
        const bool bTableOwnsInducedDrag=bDragTable && Station.bDragTableIncludesInducedDrag;
        float InducedCD=bTableOwnsInducedDrag ? 0.f :
            Station.InducedDragFactor*InducedReferenceCL*InducedReferenceCL*GroundEffectInducedScale;
        const bool bTableOwnsControlDrag=bDragTable && (HasTable(Config.Tables,Station.DragTable)?
            Station.bDragTableIncludesControlProfileDrag:Config.Aerodynamics.bDragTableIncludesControlProfileDrag);
        ProfileCD+=FlapCD+(bTableOwnsControlDrag?0.f:ControlProfileCD[I]);
        const float CD=FMath::Clamp(ProfileCD+InducedCD,0.f,Config.Aerodynamics.MaximumDragCoefficient);
        const bool bMomentTable=HasTable(Config.Tables,MomentTable);
        const float MomentTableAlpha=bMomentTable && Config.Tables.Tables[MomentTable.Index].Dimensions==3 ?
            EffectiveFlowAlpha : EffectiveAlpha;
        float Cm=bMomentTable ?
            EvaluateAeroTable(Config.Tables,MomentTable,MomentTableAlpha,AirData.Mach,P.ControlIncidence,Station.Cm0) :
            Station.Cm0+Station.CmAlphaPerRadian*EffectiveAlpha;
        // FlapCm_Max is authored nose-down-positive (lumped UE +Y). FRD
        // station Cm is nose-up-positive about SpanFRD. This intrinsic moment
        // is separate from the flap force's existing r cross F about the COM.
        Cm-=Config.Aerodynamics.FlapCm_Max*Surfaces.FlapFraction*Station.FlapEffectiveness;
        Cm=FMath::Clamp(Cm,-Config.Aerodynamics.MaximumAbsoluteMomentCoefficient,
            Config.Aerodynamics.MaximumAbsoluteMomentCoefficient);
        const float CY=-Station.CYBetaPerRadian*Beta;

        FVector Force=FVector::ZeroVector;
        FVector Moment=FVector::ZeroVector;
        if (P.EffectiveAreaM2>0)
        {
            Force=P.EffectiveAreaM2*(Q*(CL*LiftDirection-CD*VHat)+QTotal*CY*SideDirection);
            Moment=FVector::CrossProduct(P.PositionDatumFRDM-Body.COMDatumFRDM,Force)+
                Station.SpanFRD*(Q*P.EffectiveAreaM2*Station.ChordM*Cm);
        }
        if (P.DamageTarget && P.Damage>0)
        {
            const float DragArea=Station.AreaM2*P.DamageTarget->RaggedDragDeltaCD0*P.Damage;
            const FVector DamageDrag=-VHat*(QTotal*DragArea);
            Force+=DamageDrag;
            Moment+=FVector::CrossProduct(P.PositionDatumFRDM-Body.COMDatumFRDM,DamageDrag);
        }
        Force*=Config.Aerodynamics.GlobalAeroScale;
        Moment*=Config.Aerodynamics.GlobalAeroScale;
        OutLoads.ForceBodyN+=Force;
        OutLoads.MomentBodyNm+=Moment;

        if (Diagnostics && Diagnostics->StationCount<AircraftLimits::MaxAeroStations)
        {
            auto& D=Diagnostics->Stations[Diagnostics->StationCount++];
            D.StationId=Station.StationId; D.Damage=P.Damage; D.EffectiveAreaM2=P.EffectiveAreaM2;
            D.AlphaRadians=Alpha; D.BetaRadians=Beta; D.CL=CL; D.CD=CD; D.Separation=Separation; D.DynamicPressurePa=Q;
            D.ForceBodyN=Force; D.MomentBodyNm=Moment;
        }
    }

    const float V=FMath::Max(AirData.TAS,0.5f);
    const FVector& Omega=Body.AngularVelocityFRD;
    const float Q=AirData.DynamicPressure;
    const float S=Config.Geometry.WingArea, B=Config.Geometry.Wingspan_m, C=Config.Geometry.MeanAerodynamicChord_m;
    const float WaveCD=Config.Aerodynamics.bStationDragTablesIncludeWaveDrag?0.f:
        ComputeAircraftWaveDragCoefficient_Internal(Config.Aerodynamics,AirData.Mach);
    const float ResidualCD=Config.Aerodynamics.ResidualCD0+WaveCD+
        (Config.Aerodynamics.DevicesCount==0?Config.Aerodynamics.AirbrakeDragCoefficient*Surfaces.AirbrakeFraction:0.f)+
        (Surfaces.bGearDown ? Config.Aerodynamics.GearDownDragCD : 0.f);
    const FVector DragDirection=AirData.TAS>UE_SMALL_NUMBER ? -AirData.RelativeVelocityFRD/AirData.TAS : FVector::ZeroVector;
    const FVector ResidualForce=Q*S*Config.Aerodynamics.GlobalAeroScale*(ResidualCD*DragDirection+
        FVector(0,-Config.Aerodynamics.ResidualCYBeta*AirData.BetaRadians,0));
    OutLoads.ForceBodyN+=ResidualForce;
    OutLoads.MomentBodyNm+=FVector::CrossProduct(
        Config.Aerodynamics.CoefficientMomentOriginDatumFRDM-Body.COMDatumFRDM,ResidualForce);
    OutLoads.MomentBodyNm+=Config.Aerodynamics.GlobalAeroScale*FVector(
        Q*S*B*Config.Aerodynamics.ResidualClp*Omega.X*B/(2.f*V),
        Q*S*C*(Config.Aerodynamics.ResidualCmAlpha*AirData.AlphaRadians+
            Config.Aerodynamics.ResidualCmq*Omega.Y*C/(2.f*V)+
            (Config.Aerodynamics.DevicesCount==0?Config.Aerodynamics.AirbrakePitchMoment*Surfaces.AirbrakeFraction:0.f)),
        Q*S*B*(Config.Aerodynamics.ResidualCnBeta*AirData.BetaRadians+
            Config.Aerodynamics.ResidualCnr*Omega.Z*B/(2.f*V)));
    OutLoads.ForceBodyN+=DeviceEffects.Loads.ForceBodyN;
    OutLoads.MomentBodyNm+=DeviceEffects.Loads.MomentBodyNm;
}
