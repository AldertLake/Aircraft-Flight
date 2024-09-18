// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "AircraftComponent.h"
#include "AircraftGearMath.h"
#include "Chaos/Collision/CollisionConstraintAllocator.h"
#include "Chaos/Collision/PBDCollisionConstraint.h"
#include "Chaos/Collision/ParticleCollisions.h"
#include "Chaos/PhysicsObjectInternalInterface.h"
#include "Chaos/PhysicsObject.h"
#include "Math/UnrealMathUtility.h"
#include "PBDRigidsSolver.h"


#include "Chaos/PBDRigidParticles.h"
#include "Chaos/Matrix.h"
#include "Chaos/SimCallbackObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"

// Chaos/PBDRigidParticles.h provides TVec3 and all
// particle handle methods. Chaos/Matrix.h is not needed — SetI/SetInvI take
// TVec3<FRealSingle> (diagonal principal values), not a full PMatrix.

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



void UAircraftComponent::AsyncPhysicsTickComponent(float DeltaTime, float SimTime)
{
    Super::AsyncPhysicsTickComponent(DeltaTime, SimTime);

    if (GetOwner() && GetOwner()->HasAuthority())
    {
        SendDataToPhysicsThread();
        ReceiveDataFromPhysicsThread();
    }
}


void UAircraftComponent::SendDataToPhysicsThread()
{
    if (!AircraftPhysicsAsync) return;

    auto* AsyncInput = AircraftPhysicsAsync->GetProducerInputData_External();
    if (!AsyncInput) return;

    AsyncInput->FlightControl_Internal = FlightControlInput;
    AsyncInput->GearControlSettings_Internal = GearControlSettings;
    AsyncInput->bExternalGroundContact = bExternalGroundContact;

    // Pass gear simulation parameters
    AsyncInput->bGearSystemEnabled = bEnableGearSystem && GearWheelSetups.Num() > 0;
    if (AsyncInput->bGearSystemEnabled)
    {
        AsyncInput->GearFBWCommand.bGearDownCommand = !FlightControlInput.bGearRetractionInput;
    }
}

void UAircraftComponent::ReceiveDataFromPhysicsThread()
{
    if (!AircraftPhysicsAsync) return;

    auto OutputHandle = AircraftPhysicsAsync->PopOutputData_External();
    if (OutputHandle.Get())
    {
        AircraftSystemsOutput.FlightAeroOutput = OutputHandle->AircraftSystemsOutput_Internal.FlightAeroOutput;
        AircraftSystemsOutput.FlightControlOutput = OutputHandle->AircraftSystemsOutput_Internal.FlightControlOutput;
        AircraftSystemsOutput.PhysicsOutput = OutputHandle->AircraftSystemsOutput_Internal.PhysicsOutput;
        GearInternalOutput = OutputHandle->GearResultOutput_Internal;
        AircraftSystemsOutput.GearWheelsOutput = CalculateGearWheelsOutput();
    }
}

void FAircraftPhysicsAsync::OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject)
{
    if (PhysicsObject == InPhysicsObject)
    {
        PhysicsObject = nullptr;
        RigidParticle = nullptr;
    }
}

void FAircraftPhysicsAsync::SyncRigidParticleFlightConfiguration(Chaos::FPBDRigidParticleHandle* Particle, const FFlightConfiguration& Configuration)
{
    if (!Particle) return;

    using FCR = Chaos::FRealSingle;
    const FCR Ixx = static_cast<FCR>(Configuration.MomentOfInertia_Roll * JetPhysics::kMoItoUE);
    const FCR Iyy = static_cast<FCR>(Configuration.MomentOfInertia_Pitch * JetPhysics::kMoItoUE);
    const FCR Izz = static_cast<FCR>(Configuration.MomentOfInertia_Yaw * JetPhysics::kMoItoUE);

    Particle->SetI(Chaos::TVec3<FCR>(Ixx, Iyy, Izz));
    Particle->SetInvI(Chaos::TVec3<FCR>(1.f / Ixx, 1.f / Iyy, 1.f / Izz));

    const FCR MaxCms = static_cast<FCR>(Configuration.VNE_Speed * JetPhysics::kMToCm * 4.f);
    Particle->SetMaxLinearSpeedSq(MaxCms * MaxCms);
}

// =============================================================================
//  OnPostInitialize_Internal
//
//  Runs on the physics thread once, right after the callback is registered.
//  Acquires RigidParticle and disables all conflicting Chaos defaults.
//
//  WHY EACH STEP IS NECESSARY:
//    SetSleepType(NeverSleep): Chaos ignores AddForce on sleeping particles.
//    SetGravityEnabled(false): Chaos applies m×g every substep. We apply gravity
//      ourselves so the aircraft doesn't fall at (1+GravityScale)×g.
//    SetLinearEtherDrag(0): Chaos's velocity drag stacks with our DragForce → 2× decel.
//    SetAngularEtherDrag(0): Chaos's angular drag would stack with our control torque — disable it.
//    SetI/SetInvI: AddTorque integrates ω += InvI_chaos × τ × dt. We compute
//      τ = ω_error × I_config × Gain, so we need I_chaos = I_config for α = ω_error × Gain.
//    SetMaxLinearSpeedSq: Physics assets often cap speed at ~3 m/s. F-16 flies at 686 m/s.
// =============================================================================

void FAircraftPhysicsAsync::OnPostInitialize_Internal()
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
            TEXT("FAircraftPhysicsAsync::OnPostInitialize_Internal: RigidParticle is null. "
                "Verify PhysicsObject is set and JetMesh has simulation enabled."));
        return;
    }

    // Never sleep — forces must always be integrated.
    RigidParticle->SetSleepType(Chaos::ESleepType::NeverSleep);

    // Disable Chaos built-in gravity — we are the sole gravity source.
    RigidParticle->SetGravityEnabled(false);

    // Disable linear ether drag — we model all drag via DragForce_UE.
    RigidParticle->SetLinearEtherDrag(0.f);

    // Disable angular ether drag — we do NOT use a separate damping torque — control torque already damps ω.
    RigidParticle->SetAngularEtherDrag(0.f);

    // Read configuration from the async input buffer to sync inertia and speed cap.
    // OnPostInitialize_Internal runs after the first GetProducerInputData_External()
    // call in PostInitializeComponents, so Configuration is already populated.
    if (const FAircraftAsyncInput* Input = GetConsumerInput_Internal())
    {
        SyncRigidParticleFlightConfiguration(RigidParticle, Input->FlightConfiguration_Internal);
    }
}

// =============================================================================
//  MEMBER HELPERS
// =============================================================================

float FAircraftPhysicsAsync::ComputeAirDensity(float AltM, float RhoSeaLevel) const
{
    return RhoSeaLevel * FMath::Exp(-AltM / JetPhysics::kAtmScaleHeight);
}

float FAircraftPhysicsAsync::ShapeInput(float Input, float Exponent) const
{
    return FMath::Sign(Input) * FMath::Pow(FMath::Abs(Input), Exponent);
}

float FAircraftPhysicsAsync::ComputeStallFactor(float AoADeg, float OnsetDeg,
    float FullDeg, float RetainFraction) const
{
    if (AoADeg <= OnsetDeg) return 1.f;
    const float t = FMath::Clamp((AoADeg - OnsetDeg) / FMath::Max(FullDeg - OnsetDeg, 0.1f), 0.f, 1.f);
    return FMath::Lerp(1.f, RetainFraction, t * t * (3.f - 2.f * t));
}

float FAircraftPhysicsAsync::ComputeAxisAuthority(const FRuntimeFloatCurve& Curve, float Airspeed,
    float DynPressure, float RefDynPressure,
    float SpeedFactor) const
{
    const float Auth = HasCurve(Curve)
        ? EvalCurve(Curve, Airspeed, 1.f)
        : FMath::Clamp(DynPressure / FMath::Max(RefDynPressure, 1.f), 0.f, 2.5f);
    return Auth * SpeedFactor;
}

bool FAircraftPhysicsAsync::HasSupportingChaosContact() const
{
    if (!RigidParticle)
    {
        return false;
    }

    bool bHasSupportingContact = false;
    RigidParticle->ParticleCollisions().VisitConstCollisions(
        [this, &bHasSupportingContact](const Chaos::FPBDCollisionConstraint& Constraint)
        {
            if (Constraint.GetIsProbe() || Constraint.GetPhi() > 1.0f)
            {
                return Chaos::ECollisionVisitorResult::Continue;
            }

            FVector SupportNormal = FVector(Constraint.CalculateWorldContactNormal());
            if (Constraint.GetParticle1() == RigidParticle)
            {
                SupportNormal *= -1.0f;
            }
            else if (Constraint.GetParticle0() != RigidParticle)
            {
                return Chaos::ECollisionVisitorResult::Continue;
            }

            if (AircraftGearMath::IsSupportingContactNormal(SupportNormal, FVector::UpVector))
            {
                bHasSupportingContact = true;
                return Chaos::ECollisionVisitorResult::Stop;
            }
            return Chaos::ECollisionVisitorResult::Continue;
        });
    return bHasSupportingContact;
}

// =============================================================================
//  MAIN PHYSICS TICK
// =============================================================================

void FAircraftPhysicsAsync::OnPreSimulate_Internal()
{
    // ── 0.  ACQUIRE ───────────────────────────────────────────────────────────

    const FAircraftAsyncInput* AsyncInput = GetConsumerInput_Internal();
    FAircraftAsyncOutput& AsyncOutput = GetProducerOutputData_Internal();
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

    const FFlightConfiguration& C = AsyncInput->FlightConfiguration_Internal;
    const FFlightControlInput& P = AsyncInput->FlightControl_Internal;
    FFlightAeroOutput& Out = AsyncOutput.AircraftSystemsOutput_Internal.FlightAeroOutput;
    FFlightControlInput& CtrlOut = AsyncOutput.AircraftSystemsOutput_Internal.FlightControlOutput;
    const float EffectiveGravityScale = C.bApplyGravity ? FMath::Clamp(
        FMath::IsFinite(C.GravityScale) ? C.GravityScale : 1.0f,
        0.0f, 3.0f) : 0.0f;
    const float EffectiveGravityMagnitude_SI = JetPhysics::kGravity_SI * EffectiveGravityScale;

    // ── 1.  INPUTS ────────────────────────────────────────────────────────────

    const float InThrottle = FMath::Clamp(P.ThrottleInput, 0.f, 1.f);
    const float InPitch = FMath::Clamp(P.PitchInput, -1.f, 1.f);
    const float InRoll = FMath::Clamp(P.RollInput, -1.f, 1.f);
    const float InYaw = FMath::Clamp(P.YawInput, -1.f, 1.f);
    const float InFlap = FMath::Clamp(P.FlapInput, 0.f, 1.f);
    const float InAirbrake = FMath::Clamp(P.AirBrakeInput, 0.f, 1.f);

    const bool bEngineOn = P.bEngineToggleInput;
    const bool bGearDown = !P.bGearRetractionInput;   // lever false = gear DOWN

    // Raw replicated intent is processed only here, inside the authoritative
    // callback. Applied state therefore advances once per real Chaos substep.
    const FGearControlSettings& GroundControl = AsyncInput->GearControlSettings_Internal;
    const float RawSteering = AircraftGearMath::FiniteClamp(P.GearInput.SteeringInput, -1.0f, 1.0f, 0.0f);
    CurrentSteeringCommand = AircraftGearMath::RateLimitInput(CurrentSteeringCommand, RawSteering, Dt,
        GroundControl.SteeringRiseRate, GroundControl.SteeringFallRate);
    AppliedSteeringCommand = AircraftGearMath::SignedPower(
        CurrentSteeringCommand, GroundControl.SteeringResponseExponent);

    const float RawLeftBrake = AircraftGearMath::FiniteClamp(
        P.GearInput.LeftWheelBrakeInput, 0.0f, 1.0f, 0.0f);
    const float RawRightBrake = AircraftGearMath::FiniteClamp(
        P.GearInput.RightWheelBrakeInput, 0.0f, 1.0f, 0.0f);
    const float TargetLeftBrake = AircraftGearMath::BrakePressureTarget(
        RawLeftBrake, P.GearInput.bParkingBrakeEngaged);
    const float TargetRightBrake = AircraftGearMath::BrakePressureTarget(
        RawRightBrake, P.GearInput.bParkingBrakeEngaged);
    AppliedLeftBrakePressure = AircraftGearMath::RateLimitUnsignedInput(
        AppliedLeftBrakePressure, TargetLeftBrake, Dt,
        GroundControl.WheelBrakeApplicationRate, GroundControl.WheelBrakeReleaseRate);
    AppliedRightBrakePressure = AircraftGearMath::RateLimitUnsignedInput(
        AppliedRightBrakePressure, TargetRightBrake, Dt,
        GroundControl.WheelBrakeApplicationRate, GroundControl.WheelBrakeReleaseRate);

    CtrlOut.ThrottleInput = InThrottle;
    CtrlOut.PitchInput = InPitch;
    CtrlOut.RollInput = InRoll;
    CtrlOut.YawInput = InYaw;
    CtrlOut.FlapInput = InFlap;
    CtrlOut.AirBrakeInput = InAirbrake;
    CtrlOut.bEngineToggleInput = bEngineOn;
    CtrlOut.bGearRetractionInput = P.bGearRetractionInput;
    CtrlOut.GearInput.SteeringInput = AppliedSteeringCommand;
    CtrlOut.GearInput.LeftWheelBrakeInput = AppliedLeftBrakePressure;
    CtrlOut.GearInput.RightWheelBrakeInput = AppliedRightBrakePressure;
    CtrlOut.GearInput.bParkingBrakeEngaged = P.GearInput.bParkingBrakeEngaged;

    // ── LANDING GEAR WHEEL SIMULATION ─────────────────────────────────────
    const bool bGearSystemActive = AsyncInput->bGearSystemEnabled && GearSimulation.IsValid();
    if (GearSimulation.IsValid())
    {
        if (UWorld* CurrentWorld = World.Get())
        {
            FGearFBWCommand GearFBWCommand = AsyncInput->GearFBWCommand;
            GearFBWCommand.bGearDownCommand = AircraftGearMath::ShouldSimulateGearForces(
                bGearSystemActive, GearFBWCommand.bGearDownCommand);
            GearFBWCommand.EffectiveGravityMagnitude = EffectiveGravityMagnitude_SI;
            GearFBWCommand.SteeringCommand = AppliedSteeringCommand;
            GearFBWCommand.LeftBrakeCommand = AppliedLeftBrakePressure;
            GearFBWCommand.RightBrakeCommand = AppliedRightBrakePressure;
            GearFBWCommand.bParkingBrakeCommand = P.GearInput.bParkingBrakeEngaged;
            GearSimulation->Simulate(Dt, GearFBWCommand, RigidParticle, CurrentWorld);
            GearSimulation->FillOutput(AsyncOutput.GearResultOutput_Internal);
        }
    }

    constexpr float FallbackContactGraceSeconds = 0.10f;
    const bool bHasGroundContact = bGearSystemActive ? AsyncOutput.GearResultOutput_Internal.bAnyWheelOnGround :
        AircraftGearMath::ResolveGroundContact(HasSupportingChaosContact(),
            AsyncInput->bExternalGroundContact, Dt, FallbackContactGraceSeconds,
            FallbackGroundContactGraceRemaining);
    Out.bHasGroundContact = bHasGroundContact;
    const float GroundSupportRatio = bGearSystemActive ?
        AsyncOutput.GearResultOutput_Internal.GroundSupportRatio : (bHasGroundContact ? 1.0f : 0.0f);
    const float TargetYawDamperScale =
        AircraftGearMath::FlightYawControllerScale(GroundSupportRatio);
    GroundYawDamperScale = AircraftGearMath::FiniteClamp(
        GroundYawDamperScale, 0.0f, 1.0f, 1.0f);

    // Hand yaw-rate damping between the flight controller and physical ground
    // reactions according to the expected static load share in clean contact.
    // Ground acquisition is quick; airborne restoration is deliberately slower
    // so a one-substep wheel bounce cannot inject a large opposing yaw torque.
    constexpr float GroundYawSuppressionRatePerSecond = 10.0f;
    constexpr float AirborneYawRestorationRatePerSecond = 4.0f;
    const float YawDamperBlendRate = TargetYawDamperScale < GroundYawDamperScale ?
        GroundYawSuppressionRatePerSecond : AirborneYawRestorationRatePerSecond;
    GroundYawDamperScale = FMath::FInterpConstantTo(
        GroundYawDamperScale, TargetYawDamperScale, Dt, YawDamperBlendRate);
    const bool bAB = P.bAfterburnerInput && C.bHasAfterburner && bEngineOn;
    CtrlOut.bAfterburnerInput = bAB;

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
        ensureMsgf(false, TEXT("FAircraftPhysicsAsync: mass %.3f kg — check Physics Asset."), Mass_kg);
        return;
    }

    FAircraftPhysicsOutput& PhysOut = AsyncOutput.AircraftSystemsOutput_Internal.PhysicsOutput;
    PhysOut.ParticleMassKg = Mass_kg;
    PhysOut.ParticleCenterOfMass = FVector(RigidParticle->CenterOfMass());
    PhysOut.ParticleMomentOfInertia = FVector(RigidParticle->I());
    PhysOut.EffectiveGravityMagnitude = EffectiveGravityMagnitude_SI;
    PhysOut.TotalGravityLoadN = Mass_kg * EffectiveGravityMagnitude_SI;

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

    // Flap ΔCL is added BEFORE the Mach lift correction so that flap
    // effectiveness is correctly reduced near transonic speeds, exactly like
    // the base wing lift. At takeoff/landing speeds (Mach ≪ 0.5) LiftCurve_Mach
    // ≈ 1.0 so this makes no practical difference during normal flap use.
    const float FlapDeltaCL = HasCurve(C.FlapCurve_CL)
        ? EvalCurve(C.FlapCurve_CL, InFlap, 0.f)
        : (C.FlapCL_Max * InFlap);
    CL += FlapDeltaCL;

    if (C.bEnableMachEffects)
        CL *= EvalCurve(C.LiftCurve_Mach, Mach, 1.f);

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
        // Induced drag is computed from the CLEAN CL (without flap ΔCL) so that
        // FlapCD_Max is the sole and explicit flap drag term. Using the post-flap
        // CL here would double-count flap drag:
        //   CD_induced(CL + FlapΔCL) = k×(CL + FlapΔCL)² ≠ k×CL² + FlapCD
        // The clean CL for this purpose is CL minus the flap contribution.
        // After Mach scaling FlapDeltaCL was also scaled, so we scale it back:
        const float MachFactor = C.bEnableMachEffects ? EvalCurve(C.LiftCurve_Mach, Mach, 1.f) : 1.f;
        const float CL_Clean = CL - FlapDeltaCL * MachFactor;
        CD = C.CD_Parasitic;
        CD += C.CD_InducedFactor * (CL_Clean * CL_Clean);
        if (C.bEnableMachEffects && C.CD_WaveDragPeak > 0.f)
        {
            const float dM = (Mach - C.WaveDragMachPeak) / FMath::Max(C.WaveDragWidth, 0.01f);
            CD += C.CD_WaveDragPeak * FMath::Exp(-(dM * dM));
        }
    }
    CD += C.FlapCD_Max * InFlap;                          // flap drag — sole explicit term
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

    const FVector GravForce_UE(0.0f, 0.0f,
        -EffectiveGravityMagnitude_SI * JetPhysics::kMToCm * Mass_kg);

    // ── 11. G-FORCE (gravity excluded — matches accelerometer) ──────────────
    //  DotProduct returns double in UE5.6; explicit float cast required.
    //  FMath::Clamp<T> with double arg + float bounds = compile error; use cast.

    const FVector AeroThrust_N = (ThrustForce_UE + LiftForce_UE + DragForce_UE
        + SideForce_UE) * JetPhysics::kCmToM;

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
    //
    //  CtrlTorque = (DesiredRate - ω) × I × Gain × MomentScale
    //
    //  Integration stability requires: Gain × MomentScale × Dt < 1.
    //  Otherwise (1 − Gain×Scale×Dt) < 0 → ω flips sign every substep → spiral.
    //
    //  With kMaxSubstepDt = 0.05s the hard limit is:  Gain × Scale < 20.
    //  Default presets (Gain ≤ 8, Scale ≤ 1) are well within this. But a user in
    //  Custom mode could set Gain=30 + Scale=5 → factor = −1.4 (catastrophic).
    //  We clamp the effective gain at runtime to leave a 20% stability margin.
    //  This only affects pathological custom configs; all default presets are unaffected.

    constexpr float kMaxEffectiveGain = 0.8f / JetPhysics::kMaxSubstepDt;  // = 16 /s
    const float SafePitchGain = FMath::Min(C.ControlResponseGain * C.PitchMomentScale, kMaxEffectiveGain);
    const float SafeRollGain = FMath::Min(C.ControlResponseGain * C.RollMomentScale, kMaxEffectiveGain);
    const float SafeYawGain = FMath::Min(C.ControlResponseGain * C.YawMomentScale, kMaxEffectiveGain);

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
    CtrlTorque_Local.X = (DesiredRoll - LocalOmega.X) * Ixx_UE * SafeRollGain;
    CtrlTorque_Local.Y = (DesiredPitch - LocalOmega.Y) * Iyy_UE * SafePitchGain
        * (1.f - TVBlend) + TVPitchTq;

    // Suppress only the controller's rate-hold term while physical steering is
    // available. Aerodynamic yaw damping and manual rudder authority remain intact.
    const float YawDamperZ = LocalOmega.Z * GroundYawDamperScale;
    CtrlTorque_Local.Z = (DesiredYaw - YawDamperZ) * Izz_UE * SafeYawGain
        * (1.f - TVBlend) + TVYawTq;

    // ── 15. AERODYNAMIC RATE DAMPING  (Cmq / Clp / Cnr) ─────────────────────
    //
    //  T = C_rate × q × S × ref² × ω / (2V)
    //
    //  This is the PHYSICALLY CORRECT angular damping from aerodynamics:
    //    Cmq:  pitch rate damping from horizontal tail sweeping through air.
    //    Clp:  roll rate damping from differential drag on advancing/retreating wing.
    //    Cnr:  yaw rate damping from vertical tail.
    //
    //  Unlike the old DampTorque (which multiplied by I and double-counted the
    //  P-controller gain causing numerical instability), this scales as q/V:
    //    - Zero at zero airspeed → no phantom damping at rest
    //    - Grows with airspeed → heavy controls at high speed (realistic)
    //    - Numerically stable: effective rate << 1/dt at all speeds
    //
    //  All derivatives must be negative (stable convention — opposes rotation).

    const float inv2V = bMoving ? 0.5f / Airspeed : 0.f;

    // Multiply by kNmToUE to convert N·m → Chaos torque units (kg·cm²/s²).
    // Note: these are NOT multiplied by I — that is intentional.
    // The Chaos integrator divides by I internally: ω += InvI × τ × dt.
    const FVector AeroDampTorque_Local(
        C.Clp * q * C.WingArea * C.Wingspan_m * C.Wingspan_m * LocalOmega.X * inv2V * JetPhysics::kNmToUE,
        C.Cmq * q * C.WingArea * C.MeanAerodynamicChord_m * C.MeanAerodynamicChord_m * LocalOmega.Y * inv2V * JetPhysics::kNmToUE,
        C.Cnr * q * C.WingArea * C.Wingspan_m * C.Wingspan_m * LocalOmega.Z * inv2V * JetPhysics::kNmToUE);

    const float TrimAoA_rad = FMath::DegreesToRadians(C.TrimAoA_Degrees);
    FVector StabTorque_Local = FVector::ZeroVector;

    // ── STABILITY Q CAP — prevents Dutch-roll oscillation at high speed ───────
    //
    //  Root cause of gear-up yaw vibration:
    //    DirectionalStability torque = Cnβ × q × S × b × β  — grows as V².
    //    But yaw damping = SafeYawGain + |Cnr|×q/(2V) — grows only as V (linearly).
    //    At high speed the restoring force grows faster than damping → ζ < 1
    //    → Dutch roll oscillation regardless of input.
    //
    //  With gear DOWN, drag is high → aircraft flies slower → q is low → ζ > 1 (stable).
    //  With gear UP,   drag is low  → aircraft flies faster → q is high → ζ < 1 (vibrates).
    //  This exactly matches the reported behaviour.
    //
    //  Fix: cap the q used ONLY for stability moments at the value where ζ = 1.
    //  Derivation (set ζ = 1 and solve for q_stab):
    //    ζ = TotalYawDamp / (2 × √(Cnβ × q_stab × S × b / Izz))  = 1
    //    → q_stab = TotalYawDamp² × Izz / (4 × Cnβ × S × b)
    //  where TotalYawDamp = SafeYawGain + |Cnr| × q × S × b² / (2V × Izz)
    //  This cap is computed each substep so it adjusts automatically with
    //  airspeed. At low speed q < q_stab → uncapped → full stability authority.
    //  AeroDampTorque is NOT capped — it uses raw q (more damping at speed is good).

    const float AeroYawDampRate = (inv2V > 0.f)
        ? FMath::Abs(C.Cnr) * q * C.WingArea * C.Wingspan_m * C.Wingspan_m * inv2V
        / FMath::Max(C.MomentOfInertia_Yaw, 1.f)
        : 0.f;
    const float TotalYawDamp = SafeYawGain + AeroYawDampRate;
    const float CnbetaPos = FMath::Max(C.DirectionalStability, SMALL_NUMBER);
    const float q_stab_max = (TotalYawDamp * TotalYawDamp * C.MomentOfInertia_Yaw)
        / (4.f * CnbetaPos * C.WingArea * C.Wingspan_m);
    const float q_stab = FMath::Min(q, q_stab_max);

    // Use q_stab for stability moment dimensional products.
    // Pitch uses the same cap for consistency (prevents similar LPO on pitch axis).
    const float qS_chord_stab = q_stab * C.WingArea * C.MeanAerodynamicChord_m;
    const float qS_span_stab = q_stab * C.WingArea * C.Wingspan_m;

    // ── AoA / β CLAMP for stability derivatives ───────────────────────────────
    //
    //  Stability derivatives (Cmα, Cnβ, Clβ) are linear models valid near cruise
    //  AoA (typically 0°–25°). At large angles they are pure extrapolation:
    //
    //  Arcade loop bug: at the top of a 360° pitch loop, AoA ≈ 90° because the
    //  velocity is forward while the nose points up. Arcade's positive Cmα = +0.3
    //  at AoA=90° generates ~826,000 N·m opposing the loop — more than the
    //  pilot's full pitch authority (634,000 N·m) — making the loop impossible.
    //
    //  Clamp to ±45°:  pilot authority / stability ratio = 0.71 → pilot always wins.
    //  Clamp to ±80°:  ratio = 1.30 → stability BLOCKS the loop (current bug).
    //
    //  The clamp applies only to stability TORQUES. Stall detection, AeroDampTorque,
    //  and g-force calculation still use the raw (unclamped) AoA and Beta values.
    constexpr float kMaxStabAoA = 45.f * (UE_PI / 180.f);  // radians — ±45°
    constexpr float kMaxStabBeta = 30.f * (UE_PI / 180.f);  // radians — ±30°
    const float StabAoA_rad = FMath::Clamp(AoA_rad, -kMaxStabAoA, kMaxStabAoA);
    const float StabBeta_rad = FMath::Clamp(Beta_rad, -kMaxStabBeta, kMaxStabBeta);

    if (FMath::Abs(C.LongitudinalStaticStability) > 0.001f)
        StabTorque_Local.Y -= (StabAoA_rad - TrimAoA_rad)
        * C.LongitudinalStaticStability * qS_chord_stab * JetPhysics::kNmToUE;

    // Directional stability: β < 0 (nose right) → += negative → yaw left (restoring) ✓
    if (C.DirectionalStability > 0.001f)
        StabTorque_Local.Z += StabBeta_rad * C.DirectionalStability * qS_span_stab * JetPhysics::kNmToUE;

    if (FMath::Abs(C.DihedralEffect) > 0.001f)
        StabTorque_Local.X -= StabBeta_rad * C.DihedralEffect * qS_span_stab * JetPhysics::kNmToUE;

    // ── 16. STABILITY ASSISTS ─────────────────────────────────────────────────
    //
    //  All assist torques use a FIXED gain (kAssistGain = 2 /s) independent of
    //  ControlResponseGain. This keeps assist strength determined purely by the
    //  config parameters (AutoLevelRollStrength, CoordinatedTurnAssist, etc.)
    //  and not by the flight-model preset. Without this fix, Arcade (Gain=8)
    //  would produce 4× stronger auto-level than Realistic (Gain=2) for identical
    //  config values, which is wrong — assist feel is an aircraft property.

    constexpr float kAssistGain = 2.f;    // [1/s] — 500 ms time constant, preset-independent
    constexpr float kCoordGain = 1.5f;   // [1/s] — 670 ms washout, prevents double-yaw-controller

    FVector AssistTorque_Local = FVector::ZeroVector;

    if (C.AutoLevelRollStrength > 0.001f && FMath::Abs(InRoll) < 0.05f)
    {
        // BankSin = sin(bank angle) = DotProduct(Right_world, WorldUp).
        // When rolled RIGHT 30°: Right.Z ≈ -0.5 → BankSin < 0.
        // Correct response: -X torque (roll left, right wing comes up).
        // += BankSin: when negative → -X. ✓
        //
        // Using sin(bank) directly instead of Asin(sin(bank)):
        //   Asin at ±1 (±90° bank) = ±π/2 ≈ ±1.571 — produces abrupt torque spike.
        //   Sin stays smoothly bounded [-1, 1] with no discontinuity. ✓
        const float BS = FMath::Clamp(
            static_cast<float>(FVector::DotProduct(Right, FVector::UpVector)), -1.f, 1.f);
        AssistTorque_Local.X += BS * C.AutoLevelRollStrength * Ixx_UE * kAssistGain;
    }

    if (C.AutoLevelPitchStrength > 0.001f && FMath::Abs(InPitch) < 0.05f)
    {
        // PitchSin = sin(pitch above horizon) = dot(Fwd_world, WorldUp).
        // Nose up → PS > 0 → -Y torque → pitches nose down toward level. ✓
        // Using sin directly (see AutoLevelRoll comment above for reasoning).
        const float PS = FMath::Clamp(
            static_cast<float>(FVector::DotProduct(Fwd, FVector::UpVector)), -1.f, 1.f);
        AssistTorque_Local.Y -= PS * C.AutoLevelPitchStrength * Iyy_UE * kAssistGain;
    }

    if (C.CoordinatedTurnAssist > 0.001f)
    {
        // Drive yaw toward the rate that nulls sideslip (β → 0).
        // β < 0 (nose right of velocity) → TYR < 0 → yaw left to correct. ✓
        // kCoordGain is separate from kAssistGain to allow independent tuning.
        const float TYR = Beta_rad * C.CoordinatedTurnAssist * FMath::DegreesToRadians(C.MaxYawRate);
        AssistTorque_Local.Z += (TYR - LocalOmega.Z) * Izz_UE * kCoordGain;
    }

    // ── YAW-ROLL COUPLING (in stability torques, kept here for context) ────────
    //  Applied as a roll torque induced by yaw input — proverse coupling.
    //  Uses kAssistGain (defined above, function scope) — not ControlResponseGain.
    if (FMath::Abs(C.YawRollCouplingFactor) > 0.001f)
    {
        const float CR = sYaw * C.YawRollCouplingFactor * RAuth * FMath::DegreesToRadians(C.MaxRollRate);
        AssistTorque_Local.X += CR * Ixx_UE * kAssistGain;
    }

    // ── 17. AIRBRAKE + FLAP PITCH MOMENTS ────────────────────────────────────
    //  Airbrake: nose-up (+Y). Flap: nose-down (-Y). Both use qS_chord (Cm scale).

    const FVector AirbrakeFlapTorque_Local(0.f,
        (InAirbrake * C.AirbrakePitchMoment - InFlap * C.FlapCm_Max) * qS_chord * JetPhysics::kNmToUE,
        0.f);

    // ── 18. STALL TORQUES ─────────────────────────────────────────────────────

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

    // ── 19. TOTAL TORQUE → WORLD SPACE ───────────────────────────────────────

    FVector TotalTorque_World = Q.RotateVector(
        CtrlTorque_Local + AeroDampTorque_Local + StabTorque_Local
        + AssistTorque_Local + AirbrakeFlapTorque_Local + StallTorque_Local);

    // ── 20. TOTAL FORCE + SIGNED STRUCTURAL CLAMP ────────────────────────────
    //  Aero forces clamped on the axial axis only (gravity excluded).
    //  Consistent with GForce_Axial which also excludes gravity.

    FVector AeroOnly_UE = ThrustForce_UE + LiftForce_UE + DragForce_UE
        + SideForce_UE;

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

    FVector TotalForce_UE = AeroOnly_UE + GravForce_UE;

    // ── 21. APPLY TO RIGID PARTICLE ───────────────────────────────────────────
    //  AddForce / AddTorque — UE5.6 Chaos additive API.
    //  Accumulates with contacts/constraints. bInvalidate=false: Chaos syncs at substep end.

    RigidParticle->AddForce(Chaos::FVec3(TotalForce_UE), false);
    RigidParticle->AddTorque(Chaos::FVec3(TotalTorque_World), false);

    // ── 22. OUTPUT ────────────────────────────────────────────────────────────

    Out.CurrentThrottle = CurrentThrottle;
    Out.Airspeed_ms = Airspeed;
    Out.CurrentMach = TrueMach;
    Out.DynPressure = q;
    Out.AirDensity = Rho;
    Out.AoA_Degrees = AoA_deg;
    Out.SideslipAngle_Degrees = FMath::RadiansToDegrees(Beta_rad);
    Out.Altitude_m = Alt_m;
    Out.bIsStalled = bIsStalled;
    Out.StallIntensity = CurrentStallIntensity;
    Out.BodyYawRateDegreesPerSecond = FMath::RadiansToDegrees(LocalOmega.Z);
    Out.GroundYawDamperScale = GroundYawDamperScale;


}
