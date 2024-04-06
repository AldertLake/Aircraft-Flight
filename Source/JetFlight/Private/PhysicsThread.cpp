// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "JetAircraftPawn.h"
#include "Chaos/PhysicsObjectInternalInterface.h"
#include "Chaos/PhysicsObject.h"
#include "Math/UnrealMathUtility.h"
#include "PBDRigidsSolver.h"


#include "Chaos/PBDRigidParticles.h"
#include "Chaos/Matrix.h"
#include "Chaos/SimCallbackObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"



// =============================================================================
//  UNIT SYSTEM
//
//  All FJetFlightConfiguration values stored in SI. Converted once at use.
//
//    Force   N    →  kg·cm/s²   × 100      kMToCm
//    Torque  N·m  →  kg·cm²/s² × 10000    kNmToUE
//    MoI     kg·m² → kg·cm²    × 10000    kMoItoUE
// =============================================================================

namespace JetPhysics
{
    constexpr float kGravity_SI = 9.80665f;
    constexpr float kGravity_UE = 980.665f;
    constexpr float kCmToM = 0.01f;
    constexpr float kMToCm = 100.0f;
    constexpr float kNmToUE = 10000.0f;
    constexpr float kMoItoUE = 10000.0f;
    constexpr float kISALapseRatio = 0.000022557f;   // L/T0 = 0.0065/288.15
    constexpr float kAtmScaleHeight = 8500.0f;
    constexpr float kMinSpeed_ms = 0.5f;
    constexpr float kMaxSubstepDt = 0.05f;
    constexpr float kTwoPi = 2.0f * UE_PI;
}

// =============================================================================
//  FRuntimeFloatCurve helpers (physics-thread reads, game-thread never writes during play)
// =============================================================================

namespace
{
    FORCEINLINE bool HasCurve(const FRuntimeFloatCurve& Curve)
    {
        const FRichCurve* R = Curve.GetRichCurveConst();
        return R && R->Keys.Num() > 0;
    }

    FORCEINLINE float EvalCurve(const FRuntimeFloatCurve& Curve, float X, float Default)
    {
        const FRichCurve* R = Curve.GetRichCurveConst();
        return (R && R->Keys.Num() > 0) ? R->Eval(X, Default) : Default;
    }
}


void AJetAircraftPawn::AsyncPhysicsTickActor(float DeltaTime, float SimTime)
{
    Super::AsyncPhysicsTickActor(DeltaTime, SimTime);

    if (HasAuthority()) {

        SendDataToPhysicsThread();
        ReceiveDataFromPhysicsThread();

    }

}


void AJetAircraftPawn::SendDataToPhysicsThread()
{
    if (!PhysicsJetAsync || !Mesh) return;

    auto* AsyncInput = PhysicsJetAsync->GetProducerInputData_External();
    if (!AsyncInput) return;

    // Only PlayerInput and DynamicData are written here each tick.
    // Configuration is NOT written — it persists from PostInitializeComponents()
    // because FJetAsyncInput::Reset() intentionally skips it.
    AsyncInput->PlayerInput = PlayerInput;
    AsyncInput->DynamicData = DynamicData;
}

void AJetAircraftPawn::ReceiveDataFromPhysicsThread()
{
    if (!PhysicsJetAsync || !Mesh) return;

    auto OutputHandle = PhysicsJetAsync->PopOutputData_External();
    if (OutputHandle.Get())
    {
        FlightDataOutput = OutputHandle->FlightDataOutput;
    }
}

void FPhysicsJetAsync::OnPostInitialize_Internal()
{
    if (!PhysicsObject) return;

    // Acquire the rigid particle from the physics object.
    // FPhysicsObjectInternalInterface::GetWrite() returns an interface with a lock
    // that is valid for the duration of this physics thread call.
    RigidParticle = Chaos::FPhysicsObjectInternalInterface::GetWrite()
        .GetRigidParticle(PhysicsObject);

    if (!RigidParticle)
    {
        UE_LOG(LogTemp, Error,
            TEXT("FPhysicsJetAsync::OnPostInitialize_Internal: RigidParticle is null. "
                "Verify PhysicsObject is set and JetMesh has simulation enabled."));
        return;
    }

    // Never sleep — forces must always be integrated.
    RigidParticle->SetSleepType(Chaos::ESleepType::NeverSleep);

    // Disable Chaos built-in gravity — we are the sole gravity source.
    RigidParticle->SetGravityEnabled(false);

    // Disable linear ether drag — we model all drag via DragForce_UE.
    RigidParticle->SetLinearEtherDrag(0.f);

    // Disable angular ether drag — we model all damping via DampTorque_Local.
    RigidParticle->SetAngularEtherDrag(0.f);

    // Read configuration from the async input buffer to sync inertia and speed cap.
    // OnPostInitialize_Internal runs after the first GetProducerInputData_External()
    // call in PostInitializeComponents, so Configuration is already populated.
    if (const FJetAsyncInput* Input = GetConsumerInput_Internal())
    {
        const FJetFlightConfiguration& Cfg = Input->Configuration;

        // SetI / SetInvI take TVec3<FRealSingle> — the three principal-axis diagonal values.
        // Chaos internally reconstructs the full tensor as R·diag(I)·Rᵀ each integration step.
        // This is the correct API; PMatrix was wrong and caused the compile error.
        using FCR = Chaos::FRealSingle;
        const FCR Ixx = static_cast<FCR>(Cfg.MomentOfInertia_Roll * JetPhysics::kMoItoUE);
        const FCR Iyy = static_cast<FCR>(Cfg.MomentOfInertia_Pitch * JetPhysics::kMoItoUE);
        const FCR Izz = static_cast<FCR>(Cfg.MomentOfInertia_Yaw * JetPhysics::kMoItoUE);

        RigidParticle->SetI(Chaos::TVec3<FCR>(Ixx, Iyy, Izz));
        RigidParticle->SetInvI(Chaos::TVec3<FCR>(1.f / Ixx, 1.f / Iyy, 1.f / Izz));

        const FCR MaxCms = static_cast<FCR>(Cfg.VNE_Speed * JetPhysics::kMToCm * 4.f);
        RigidParticle->SetMaxLinearSpeedSq(MaxCms * MaxCms);
    }
}

void FPhysicsJetAsync::OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject)
{
    if (PhysicsObject == InPhysicsObject)
    {
        PhysicsObject = nullptr;
        RigidParticle = nullptr;
    }
}

// =============================================================================
//  MEMBER HELPERS
// =============================================================================

float FPhysicsJetAsync::ComputeAirDensity(float AltM, float RhoSeaLevel) const
{
    return RhoSeaLevel * FMath::Exp(-AltM / JetPhysics::kAtmScaleHeight);
}

float FPhysicsJetAsync::ShapeInput(float Input, float Exponent) const
{
    return FMath::Sign(Input) * FMath::Pow(FMath::Abs(Input), Exponent);
}

float FPhysicsJetAsync::ComputeStallFactor(float AoADeg, float OnsetDeg,
    float FullDeg, float RetainFraction) const
{
    if (AoADeg <= OnsetDeg) return 1.f;
    const float t = FMath::Clamp((AoADeg - OnsetDeg) / FMath::Max(FullDeg - OnsetDeg, 0.1f), 0.f, 1.f);
    return FMath::Lerp(1.f, RetainFraction, t * t * (3.f - 2.f * t));
}

float FPhysicsJetAsync::ComputeAxisAuthority(const FRuntimeFloatCurve& Curve, float Airspeed,
    float DynPressure, float RefDynPressure,
    float SpeedFactor) const
{
    const float Auth = HasCurve(Curve)
        ? EvalCurve(Curve, Airspeed, 1.f)
        : FMath::Clamp(DynPressure / FMath::Max(RefDynPressure, 1.f), 0.f, 2.5f);
    return Auth * SpeedFactor;
}

// =============================================================================
//  MAIN PHYSICS TICK
// =============================================================================

void FPhysicsJetAsync::OnPreSimulate_Internal()
{
    // ── 0.  ACQUIRE ───────────────────────────────────────────────────────────

    const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();
    FJetAsyncOutput& AsyncOutput = GetProducerOutputData_Internal();
    AsyncOutput.Reset();

    if (!AsyncInput || !RigidParticle) return;

    // GetDeltaTime_Internal() returns the exact Chaos substep Dt for this call.
    // Critical: AsyncPhysicsTickActor fires once per game frame but
    // OnPreSimulate_Internal fires once per substep. With 2 substeps per frame,
    // game-frame Dt (16.7 ms) per substep would make throttle spool 2× too fast.
    const float Dt = FMath::Clamp(
        static_cast<float>(GetDeltaTime_Internal()),
        0.f, JetPhysics::kMaxSubstepDt);
    if (Dt < SMALL_NUMBER) return;

    const FJetFlightConfiguration& C = AsyncInput->Configuration;
    const FJetPlayerInput& P = AsyncInput->PlayerInput;
    const FJetDynamics& D = AsyncInput->DynamicData;
    FFlightOutput& Out = AsyncOutput.FlightDataOutput;

    // ── 1.  INPUTS ────────────────────────────────────────────────────────────

    const float InThrottle = FMath::Clamp(P.ThrottleInput, 0.f, 1.f);
    const float InPitch = FMath::Clamp(P.PitchInput, -1.f, 1.f);
    const float InRoll = FMath::Clamp(P.RollInput, -1.f, 1.f);
    const float InYaw = FMath::Clamp(P.YawInput, -1.f, 1.f);
    const float InBrake = FMath::Clamp(P.BrakeInput, 0.f, 1.f);
    const float InFlap = FMath::Clamp(P.FlapInput, 0.f, 1.f);
    const float InAirbrake = FMath::Clamp(P.AirBrakeInput, 0.f, 1.f);

    const bool bEngineOn = P.bEngineToggleInput;
    const bool bGearDown = !P.bGearRetractionInput;   // lever false = gear DOWN
    const bool bOnGround = D.bOnGround;
    const bool bAB = P.bAfterburnerInput && C.bHasAfterburner && bEngineOn;

    const float sPitch = ShapeInput(InPitch, C.PitchInputExponent);
    const float sRoll = ShapeInput(InRoll, C.RollInputExponent);
    const float sYaw = ShapeInput(InYaw, C.YawInputExponent);

    // ── 2.  RIGID BODY STATE ──────────────────────────────────────────────────

    const FQuat   Q = FQuat(RigidParticle->GetR());
    const FVector Pos_cm = FVector(RigidParticle->GetX());
    const FVector Vel_cm = FVector(RigidParticle->GetV());
    const FVector WorldOmega = FVector(RigidParticle->GetW());
    const float   Mass_kg = static_cast<float>(RigidParticle->M());

    if (Mass_kg < 0.1f)
    {
        ensureMsgf(false, TEXT("FPhysicsJetAsync: mass %.3f kg — check Physics Asset."), Mass_kg);
        return;
    }

    const FVector Fwd = Q.GetForwardVector();
    const FVector Right = Q.GetRightVector();
    const FVector Up = Q.GetUpVector();
    const FVector LocalOmega = Q.UnrotateVector(WorldOmega);
    const FVector Vel_ms = Vel_cm * JetPhysics::kCmToM;
    const FVector LocalVel = Q.UnrotateVector(Vel_ms);
    const float   Airspeed = static_cast<float>(Vel_ms.Size());
    const bool    bMoving = Airspeed > JetPhysics::kMinSpeed_ms;

    // Altitude relative to configured sea-level Z. Clamped for ISA model stability.
    const float Alt_m = FMath::Clamp(
        (static_cast<float>(Pos_cm.Z) - C.WorldSeaLevelZ_cm) * JetPhysics::kCmToM,
        -2000.f, 100000.f);

    const float InvWeight = 1.f / (Mass_kg * JetPhysics::kGravity_SI);

    // ── 3.  ATMOSPHERE ────────────────────────────────────────────────────────

    const float Rho = C.bAltitudeAffectsDensity
        ? ComputeAirDensity(Alt_m, C.SeaLevelAirDensity) : C.SeaLevelAirDensity;

    const float SoS = C.SpeedOfSound_SeaLevel
        * FMath::Sqrt(FMath::Max(1.f - JetPhysics::kISALapseRatio * Alt_m, 0.1f));
    const float TrueMach = Airspeed / FMath::Max(SoS, 1.f);
    const float Mach = C.bEnableMachEffects ? TrueMach : 0.f;

    const float q = 0.5f * Rho * Airspeed * Airspeed;
    const float qS = q * C.WingArea;
    const float qS_chord = qS * C.MeanAerodynamicChord_m;   // pitching moment ref
    const float qS_span = qS * C.Wingspan_m;               // rolling/yawing moment ref

    const float RefQ = 0.5f * C.SeaLevelAirDensity
        * C.ReferenceAuthoritySpeed * C.ReferenceAuthoritySpeed;

    // ── 4.  AoA & SIDESLIP ───────────────────────────────────────────────────

    const float AoA_rad = bMoving ? static_cast<float>(FMath::Atan2(-LocalVel.Z, LocalVel.X)) : 0.f;
    const float AoA_deg = FMath::RadiansToDegrees(AoA_rad);
    const float Beta_rad = bMoving ? static_cast<float>(FMath::Atan2(LocalVel.Y, LocalVel.X)) : 0.f;

    // ── 5.  THROTTLE SPOOL ────────────────────────────────────────────────────

    const float TargetThrottle = bEngineOn ? InThrottle : 0.f;
    CurrentThrottle = FMath::FInterpConstantTo(CurrentThrottle, TargetThrottle, Dt, C.ThrottleSpoolRate);

    // ── 6.  THRUST ────────────────────────────────────────────────────────────
    //  Thrust always along +X (nose). CoM forces produce no torque.
    //  TV authority modelled as explicit torque (step 14).

    const float ThrustAltFactor = FMath::Max(1.f - C.ThrustAltitudeFalloff * (Alt_m * 0.001f), 0.05f);
    const float ThrustMachFactor = C.bEnableMachEffects ? EvalCurve(C.ThrustVsMachCurve, Mach, 1.f) : 1.f;
    const float ABMult = bAB ? C.AfterburnerMultiplier : 1.f;
    const float Thrust_N = C.MaxThrust * CurrentThrottle * ABMult * ThrustAltFactor * ThrustMachFactor;

    const FVector ThrustForce_UE = Fwd * (Thrust_N * JetPhysics::kMToCm);

    // ── 7.  LIFT ──────────────────────────────────────────────────────────────

    // Stall AoA shifts down with flap deployment.
    const float EffectiveStallAoA = FMath::Max(C.StallAoA_Degrees - C.FlapStallAoAOffset * InFlap, 5.f);
    const float EffectiveStallFullDrop = FMath::Max(C.StallAoA_FullDrop_Degrees, EffectiveStallAoA + 1.f);

    // ComputeStallFactor drives bIsStalled and StallIntensity for ALL modes.
    const float StallFactor = ComputeStallFactor(FMath::Abs(AoA_deg),
        EffectiveStallAoA, EffectiveStallFullDrop, C.StallCL_RetainFraction);
    const bool bIsStalled = (StallFactor < 0.95f);

    float CL;
    if (HasCurve(C.LiftCurve_AoA))
    {
        // Curve mode: the artist-authored curve already encodes the post-stall CL
        // shape (keys at 25°, 30°, 35°, 45° capture the real drop).
        // Multiplying by StallFactor would DOUBLE-DIP, reducing CL to ~67% of the
        // curve value at 30° AoA. The curve IS the stall model — do not touch it.
        CL = EvalCurve(C.LiftCurve_AoA, AoA_deg, 0.f);
    }
    else
    {
        // Linear model: CL_Zero + CL_Alpha × α has no built-in stall.
        // StallFactor is the only thing preventing CL from growing without bound.
        CL = C.CL_Zero + C.CL_Alpha * AoA_rad;
        CL *= StallFactor;
    }

    if (C.bEnableMachEffects)
        CL *= EvalCurve(C.LiftCurve_Mach, Mach, 1.f);

    // Flap ΔCL.
    CL += HasCurve(C.FlapCurve_CL)
        ? EvalCurve(C.FlapCurve_CL, InFlap, 0.f)
        : (C.FlapCL_Max * InFlap);

    // Ground effect: clamp Alt to ≥ 0 — negative Alt would over-amplify CL.
    if (C.GroundEffectAltitude > 0.f)
    {
        const float AltGE = FMath::Max(Alt_m, 0.f);
        if (AltGE < C.GroundEffectAltitude)
            CL *= FMath::Lerp(1.f, C.GroundEffectMaxMultiplier, 1.f - AltGE / C.GroundEffectAltitude);
    }

    const float Lift_N = qS * CL * C.GlobalAeroScale;

    FVector LiftDir;
    if (C.bLiftDependentTurnRate && bMoving)
    {
        const FVector VelDir = Vel_ms * (1.f / Airspeed);
        const FVector LiftNorm = (Up - VelDir * static_cast<float>(FVector::DotProduct(Up, VelDir))).GetSafeNormal();
        LiftDir = LiftNorm.IsNearlyZero(0.01f) ? Up : LiftNorm;
    }
    else
    {
        LiftDir = FVector::UpVector;
    }

    const FVector LiftForce_UE = LiftDir * (Lift_N * JetPhysics::kMToCm);

    // ── 8.  DRAG ──────────────────────────────────────────────────────────────

    float CD;
    if (C.bEnableMachEffects && HasCurve(C.DragCurve_Mach))
    {
        CD = EvalCurve(C.DragCurve_Mach, Mach, C.CD_Parasitic);
    }
    else
    {
        CD = C.CD_Parasitic;
        CD += C.CD_InducedFactor * (CL * CL);
        if (C.bEnableMachEffects && C.CD_WaveDragPeak > 0.f)
        {
            const float dM = (Mach - C.WaveDragMachPeak) / FMath::Max(C.WaveDragWidth, 0.01f);
            CD += C.CD_WaveDragPeak * FMath::Exp(-(dM * dM));
        }
    }
    CD += C.FlapCD_Max * InFlap;
    CD += C.AirbrakeDragCoefficient * InAirbrake;
    CD += bGearDown ? C.GearDownDragCD : 0.f;

    const float   Drag_N = qS * CD * C.GlobalAeroScale;
    const FVector DragForce_UE = bMoving
        ? (-Vel_ms / Airspeed) * (Drag_N * JetPhysics::kMToCm) : FVector::ZeroVector;

    // ── 9.  SIDESLIP LATERAL FORCE ────────────────────────────────────────────

    FVector SideForce_UE = FVector::ZeroVector;
    if (C.bEnableSideslipForces && FMath::Abs(Beta_rad) > 0.001f)
        SideForce_UE = Right * (qS * (-Beta_rad * C.SideForceDerivative) * JetPhysics::kMToCm);

    // ── 10. GRAVITY ───────────────────────────────────────────────────────────

    const FVector GravForce_UE = C.bApplyGravity
        ? FVector(0.f, 0.f, -JetPhysics::kGravity_UE * C.GravityScale * Mass_kg)
        : FVector::ZeroVector;

    // ── 11. WHEEL BRAKING ─────────────────────────────────────────────────────

    FVector BrakeForce_UE = FVector::ZeroVector;
    if (bOnGround && bGearDown && InBrake > 0.f && bMoving)
        BrakeForce_UE = (-Vel_ms / Airspeed) * (C.WheelBrakeForce * InBrake * JetPhysics::kMToCm);

    // ── 12. G-FORCE (gravity excluded — matches accelerometer) ──────────────
    //  DotProduct returns double in UE5.6; explicit float cast required.
    //  FMath::Clamp<T> with double arg + float bounds = compile error; use cast.

    const FVector AeroThrust_N = (ThrustForce_UE + LiftForce_UE + DragForce_UE
        + SideForce_UE + BrakeForce_UE) * JetPhysics::kCmToM;

    Out.GForce_Axial = static_cast<float>(FVector::DotProduct(AeroThrust_N, Up)) * InvWeight;
    Out.GForce_Lateral = static_cast<float>(FVector::DotProduct(AeroThrust_N, Right)) * InvWeight;
    Out.GForce_Longitudinal = static_cast<float>(FVector::DotProduct(AeroThrust_N, Fwd)) * InvWeight;
    Out.GForce_Total = static_cast<float>(AeroThrust_N.Size()) * InvWeight;

    // ── 13. CONTROL AUTHORITY ─────────────────────────────────────────────────

    const float SpeedFactor = FMath::Clamp(
        Airspeed / FMath::Max(C.MinControllableAirspeed, 1.f), 0.f, 1.f);

    float PAuth = ComputeAxisAuthority(C.PitchAuthorityCurve, Airspeed, q, RefQ, SpeedFactor);
    float RAuth = ComputeAxisAuthority(C.RollAuthorityCurve, Airspeed, q, RefQ, SpeedFactor);
    float YAuth = ComputeAxisAuthority(C.YawAuthorityCurve, Airspeed, q, RefQ, SpeedFactor);

    if (C.bGLoadControlReduction)
    {
        const float AG = Out.GForce_Axial;
        float GF = 1.f;
        if (AG > C.GLoadAuthorityReductionOnset)
        {
            const float R = FMath::Max(C.MaxStructuralG_Positive - C.GLoadAuthorityReductionOnset, 0.1f);
            GF = FMath::Lerp(1.f, C.GLoadAuthorityMinFraction,
                FMath::Clamp((AG - C.GLoadAuthorityReductionOnset) / R, 0.f, 1.f));
        }
        else if (AG < -C.GLoadAuthorityReductionOnset)
        {
            const float R = FMath::Max(C.MaxStructuralG_Negative - C.GLoadAuthorityReductionOnset, 0.1f);
            GF = FMath::Lerp(1.f, C.GLoadAuthorityMinFraction,
                FMath::Clamp((-AG - C.GLoadAuthorityReductionOnset) / R, 0.f, 1.f));
        }
        PAuth *= GF;
    }

    // ── 14. CONTROL TORQUES ───────────────────────────────────────────────────
    //  I_chaos = I_config (set in OnPostInitialize_Internal).
    //  α = ω_error × Gain (tick-rate independent, τ = 1/Gain).
    //  TV: torque = Thrust × θ_TV × TailArm (sin ≈ θ for small angles).
    //  Roll: never TV — ailerons always provide full roll authority.

    const float Ixx_UE = C.MomentOfInertia_Roll * JetPhysics::kMoItoUE;
    const float Iyy_UE = C.MomentOfInertia_Pitch * JetPhysics::kMoItoUE;
    const float Izz_UE = C.MomentOfInertia_Yaw * JetPhysics::kMoItoUE;

    const float DesiredPitch = FMath::DegreesToRadians(C.MaxPitchRate) * sPitch * PAuth;
    const float DesiredRoll = FMath::DegreesToRadians(C.MaxRollRate) * sRoll * RAuth;
    const float DesiredYaw = FMath::DegreesToRadians(C.MaxYawRate) * sYaw * YAuth;

    const float TVBlend = (C.ThrustVectoringMaxAngle > 0.f) ? C.ThrustVectoringBlend : 0.f;
    const float TVAngle = FMath::DegreesToRadians(C.ThrustVectoringMaxAngle);
    const float TVPitch = FMath::Clamp(sPitch * PAuth * TVAngle, -TVAngle, TVAngle) * TVBlend;
    const float TVYaw_ang = FMath::Clamp(sYaw * YAuth * TVAngle, -TVAngle, TVAngle) * TVBlend;
    const float TVPitchTq = Thrust_N * TVPitch * C.ThrustVectoringTailArm_m * JetPhysics::kNmToUE;
    const float TVYawTq = Thrust_N * TVYaw_ang * C.ThrustVectoringTailArm_m * JetPhysics::kNmToUE;

    FVector CtrlTorque_Local = FVector::ZeroVector;
    CtrlTorque_Local.X = (DesiredRoll - LocalOmega.X) * Ixx_UE * C.ControlResponseGain * C.RollMomentScale;
    CtrlTorque_Local.Y = (DesiredPitch - LocalOmega.Y) * Iyy_UE * C.ControlResponseGain * C.PitchMomentScale
        * (1.f - TVBlend) + TVPitchTq;
    CtrlTorque_Local.Z = (DesiredYaw - LocalOmega.Z) * Izz_UE * C.ControlResponseGain * C.YawMomentScale
        * (1.f - TVBlend) + TVYawTq;

    // ── 15. AERODYNAMIC DAMPING ───────────────────────────────────────────────
    //
    //  T_damp = -ω [rad/s] × DampRate [1/s] × I_UE [kg·cm²] = [kg·cm²/s²]  ✓
    //  Chaos AngularEtherDrag DISABLED → sole angular damping source.
    //
    //  FIX: DampScale floor at 0.1f.
    //  Without this, at runway roll speeds (20–50 m/s) DampScale → near zero:
    //    20 m/s: q = 245 Pa / DampRef = 2000 Pa → DampScale = 0.12  (OK with floor)
    //     5 m/s: q =  15 Pa / DampRef = 2000 Pa → DampScale = 0.007 (catastrophic without floor)
    //  Zero damping means any angular impulse from ground contacts accumulates
    //  unchecked → uncontrolled spin before the pilot can react.
    //  Floor of 0.1 gives 10% of rated damping at all speeds — enough to prevent
    //  runaway rotation on the ground while remaining physically plausible.

    const float DampScale = C.bDampingScalesWithDynPressure
        ? FMath::Max(FMath::Clamp(q / FMath::Max(C.DampingReferenceDynPressure, 1.f), 0.f, 3.f), 0.1f)
        : 1.f;

    const FVector DampTorque_Local(
        -LocalOmega.X * C.RollDampingRate * DampScale * Ixx_UE,
        -LocalOmega.Y * C.PitchDampingRate * DampScale * Iyy_UE,
        -LocalOmega.Z * C.YawDampingRate * DampScale * Izz_UE);

    // ── 16. STABILITY MOMENTS ─────────────────────────────────────────────────

    const float TrimAoA_rad = FMath::DegreesToRadians(C.TrimAoA_Degrees);
    FVector StabTorque_Local = FVector::ZeroVector;

    if (FMath::Abs(C.LongitudinalStaticStability) > 0.001f)
        StabTorque_Local.Y -= (AoA_rad - TrimAoA_rad)
        * C.LongitudinalStaticStability * qS_chord * JetPhysics::kNmToUE;

    // Directional stability (Cnβ): weathervane — yaws nose toward velocity vector.
    //
    // Sign proof (right-hand rule, +Z up, +X forward, +Y right):
    //   ω_z > 0 (nose yawing RIGHT) → body rotates right → LocalVel.Y becomes
    //   negative (wind appears from left) → β < 0.
    //   Correct response: yaw LEFT (negative torque) to restore β → 0.
    //   τ_z = +β × Cnβ × qS_span: when β < 0 → negative torque → yaw left ✓
    //
    //   Previous code used -= which gave POSITIVE torque when β < 0 — added energy
    //   to every yaw perturbation instead of removing it. That was the spiral bug.
    if (C.DirectionalStability > 0.001f)
        StabTorque_Local.Z += Beta_rad * C.DirectionalStability * qS_span * JetPhysics::kNmToUE;

    if (FMath::Abs(C.DihedralEffect) > 0.001f)
        StabTorque_Local.X -= Beta_rad * C.DihedralEffect * qS_span * JetPhysics::kNmToUE;

    if (FMath::Abs(C.YawRollCouplingFactor) > 0.001f)
    {
        const float CR = sYaw * C.YawRollCouplingFactor * RAuth * FMath::DegreesToRadians(C.MaxRollRate);
        StabTorque_Local.X += CR * Ixx_UE * C.ControlResponseGain;
    }

    // ── 17. STABILITY ASSISTS ─────────────────────────────────────────────────

    FVector AssistTorque_Local = FVector::ZeroVector;

    if (C.AutoLevelRollStrength > 0.001f && FMath::Abs(InRoll) < 0.05f)
    {
        // BankSin = DotProduct(Right_world, WorldUp) = Right.Z in world space.
        // When rolled RIGHT 30°: Right.Z = -sin30 = -0.5 → BankSin < 0 → Asin < 0.
        // Correct response: roll LEFT (-X torque) to bring right wing back up.
        // AssistTorque.X += Asin(BankSin): += negative = -X torque = roll left ✓
        // (Previous code used -= which added the negative value → +X → AMPLIFIED bank)
        const float BS = FMath::Clamp(
            static_cast<float>(FVector::DotProduct(Right, FVector::UpVector)), -1.f, 1.f);
        AssistTorque_Local.X += FMath::Asin(BS)
            * C.AutoLevelRollStrength * Ixx_UE * C.ControlResponseGain;
    }

    if (C.AutoLevelPitchStrength > 0.001f && FMath::Abs(InPitch) < 0.05f)
    {
        const float PS = FMath::Clamp(
            static_cast<float>(FVector::DotProduct(Fwd, FVector::UpVector)), -1.f, 1.f);
        AssistTorque_Local.Y -= FMath::Asin(PS)
            * C.AutoLevelPitchStrength * Iyy_UE * C.ControlResponseGain;
    }

    if (C.CoordinatedTurnAssist > 0.001f)
    {
        // TYR = desired yaw rate to null sideslip.
        // β < 0 (nose right of velocity) → TYR must be negative (yaw left) to correct.
        // Previous code negated Beta_rad which made TYR positive for negative β —
        // driving yaw in the same direction as the error (added to the spiral).
        const float TYR = Beta_rad * C.CoordinatedTurnAssist * FMath::DegreesToRadians(C.MaxYawRate);
        AssistTorque_Local.Z += (TYR - LocalOmega.Z) * Izz_UE * C.ControlResponseGain;
    }

    // ── 18. AIRBRAKE + FLAP PITCH MOMENTS ────────────────────────────────────
    //  Airbrake: nose-up (+Y). Flap: nose-down (-Y). Both use qS_chord (Cm scale).

    const FVector AirbrakeFlapTorque_Local(0.f,
        (InAirbrake * C.AirbrakePitchMoment - InFlap * C.FlapCm_Max) * qS_chord * JetPhysics::kNmToUE,
        0.f);

    // ── 19. STALL TORQUES ─────────────────────────────────────────────────────

    BuffetRollPhase = FMath::Fmod(BuffetRollPhase + C.StallBuffetRollFrequency * JetPhysics::kTwoPi * Dt, JetPhysics::kTwoPi);
    BuffetPitchPhase = FMath::Fmod(BuffetPitchPhase + C.StallBuffetPitchFrequency * JetPhysics::kTwoPi * Dt, JetPhysics::kTwoPi);

    CurrentStallIntensity = FMath::FInterpTo(
        CurrentStallIntensity, bIsStalled ? (1.f - StallFactor) : 0.f, Dt, C.StallIntensityInterpRate);

    FVector StallTorque_Local = FVector::ZeroVector;
    if (CurrentStallIntensity > 0.001f && C.StallBehavior != EStallBehavior::None)
    {
        const float K = CurrentStallIntensity * C.StallTorquePeak * JetPhysics::kNmToUE;
        if (C.StallBehavior == EStallBehavior::SoftDrop)
            StallTorque_Local.Y -= K * C.SoftDropPitchMomentFraction;
        else
        {
            StallTorque_Local.X = FMath::Sin(BuffetRollPhase) * K;
            StallTorque_Local.Y = FMath::Sin(BuffetPitchPhase + C.StallBuffetPitchPhaseOffset)
                * K * C.StallBuffetPitchFraction;
        }
    }

    // ── 20. TOTAL TORQUE → WORLD SPACE ───────────────────────────────────────

    const FVector TotalTorque_World = Q.RotateVector(
        CtrlTorque_Local + DampTorque_Local + StabTorque_Local
        + AssistTorque_Local + AirbrakeFlapTorque_Local + StallTorque_Local);

    // ── 21. TOTAL FORCE + SIGNED STRUCTURAL CLAMP ────────────────────────────
    //  Aero forces clamped on the axial axis only (gravity excluded).
    //  Consistent with GForce_Axial which also excludes gravity.

    FVector AeroOnly_UE = ThrustForce_UE + LiftForce_UE + DragForce_UE
        + SideForce_UE + BrakeForce_UE;

    if (C.bClampForcesAtStructuralLimit)
    {
        const float W = Mass_kg * JetPhysics::kGravity_UE;
        const float MaxPosF = C.MaxStructuralG_Positive * W;
        const float MaxNegF = -C.MaxStructuralG_Negative * W;
        const float AxialF = static_cast<float>(FVector::DotProduct(AeroOnly_UE, Up));
        const float ClampF = FMath::Clamp(AxialF, MaxNegF, MaxPosF);
        if (!FMath::IsNearlyEqual(AxialF, ClampF, 1.f))
            AeroOnly_UE += Up * (ClampF - AxialF);
    }

    const FVector TotalForce_UE = AeroOnly_UE + GravForce_UE;

    // ── 22. APPLY TO RIGID PARTICLE ───────────────────────────────────────────
    //  AddForce / AddTorque — UE5.6 Chaos additive API.
    //  Accumulates with contacts/constraints. bInvalidate=false: Chaos syncs at substep end.

    RigidParticle->AddForce(Chaos::FVec3(TotalForce_UE), false);
    RigidParticle->AddTorque(Chaos::FVec3(TotalTorque_World), false);

    // ── 23. OUTPUT ────────────────────────────────────────────────────────────

    Out.CurrentThrottle = CurrentThrottle;
    Out.Airspeed_ms = Airspeed;
    Out.CurrentMach = TrueMach;
    Out.DynPressure = q;
    Out.AirDensity = Rho;
    Out.AoA_Degrees = AoA_deg;
    Out.SideslipAngle_Degrees = FMath::RadiansToDegrees(Beta_rad);
    Out.Altitude_m = Alt_m;
    Out.CurrentFlap = InFlap;
    Out.bIsStalled = bIsStalled;
    Out.StallIntensity = CurrentStallIntensity;
    Out.bEngineOn = bEngineOn;
    Out.bAfterburnerOn = bAB;
    Out.bExceedingVNE = (Airspeed > C.VNE_Speed);
    Out.bExceedingPositiveGLimit = (Out.GForce_Axial > C.MaxStructuralG_Positive);
    Out.bExceedingNegativeGLimit = (Out.GForce_Axial < -C.MaxStructuralG_Negative);
}