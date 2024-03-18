// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "JetMovementCore.h"
#include "Chaos/PhysicsObjectInternalInterface.h"


void AJetMovementCore::AsyncPhysicsTickActor(float DeltaTime, float SimTime)
{
    Super::AsyncPhysicsTickActor(DeltaTime, SimTime);

    
    // If networking-style replication is disabled or we're offline, just run local physics.
    UWorld* World = GetWorld();
    const ENetMode NetMode = World ? World->GetNetMode() : NM_Standalone;
    const bool bUseNetworking = bFlightJetReplication && (NetMode != NM_Standalone);

    if (!bUseNetworking)
    {
        SendDataToPhysicsThread();
        ReceiveDataFromPhysicsThread();
        return;
    }

    // Mode 1: Server authoritative (default)
    if (NetSimMode == EJetNetSimMode::ServerAuthoritative)
    {
        if (HasAuthority())
        {
            SendDataToPhysicsThread();
            ReceiveDataFromPhysicsThread();
            CaptureServerState();
        }
        else
        {
            MoveSimulatedClient(DeltaTime);
        }
    }
    else
    {
        // Mode 2: Client authoritative (trust-based)
        // - Owning client (server or remote) simulates locally and may stream state to server.
        // - Server relays ReplicationState to others.
        if (IsLocallyControlled())
        {
            SendDataToPhysicsThread();
            ReceiveDataFromPhysicsThread();
            if (HasAuthority())
            {
                // Listen-server / dedicated server owning pawn:
                // run physics and capture state so it replicates to all clients.
                CaptureServerState();
            }
            else
            {
                // Remote owning client: stream its state up to server.
                SendClientStateToServer(DeltaTime);
            }
        }
        else if (!IsLocallyControlled() && !HasAuthority())
        {
            // Remote clients follow server-relayed state
            MoveSimulatedClient(DeltaTime);
        }
        // Server will simulate only when it locally controls this pawn (handled above).
    }
    
}

void AJetMovementCore::SendDataToPhysicsThread() {

    if (!PhysicsJetAsync || !JetMesh) return;

    if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {

        AsyncInput->PlayerInput = PlayerInput;

        AsyncInput->DampingFactor = DampingFactor;
        // SEND CONFIGURATION
        AsyncInput->ThrustPower = ThrustPower;
        AsyncInput->DragInterpolationSpeed = DragInterpolationSpeed;
        AsyncInput->MaxLiftAcceleration = MaxLiftAcceleration;
        AsyncInput->YawIntensity = YawStrength;
        AsyncInput->RollIntensity = RollStrength;
        AsyncInput->PitchIntensity = PitchStrength;
        AsyncInput->SideSlipIntensity = SideSlipIntensity;
        AsyncInput->AirBrakeIntensity = FMath::Max<float>(0.0f, AirBrakeIntensity);
        AsyncInput->InducedDragMultiplier = FMath::Max<float>(0.0f, InducedDragMultiplier);
        AsyncInput->StallAOA = FMath::Max<float>(0.0f, StallAOA);
        AsyncInput->MaxPitchRate = MaxPitchRate;
        AsyncInput->MaxRollRate = MaxRollRate;
        AsyncInput->MaxYawRate = MaxYawRate;
        AsyncInput->RateResponse = RateResponse;
        AsyncInput->MaxAngularAccel = MaxAngularAccel;
        AsyncInput->TorqueControlMethod = TorqueControlMethod;
        AsyncInput->ShouldRunPhysics = bIsEngineOn;

        AsyncInput->bEnableLiftBasedTorque = bEnableLiftBasedTorque;
        AsyncInput->LiftMinEffectiveness = LiftMinEffectiveness;
        AsyncInput->LiftStallAngle = LiftStallAngle;
        AsyncInput->LiftCurveExponent = LiftCurveExponent;
        AsyncInput->TorqueDeadZone = TorqueDeadZone;

        // 1. Apply the single Global Lift Curve
        if (LiftCurve)
        {
            AsyncInput->LiftCurve = LiftCurve->FloatCurve;
        }
        else
        {
            AsyncInput->LiftCurve.Reset();
        }

        // 2. Calculate Coefficients (Lerp for Custom, Direct for others)
        float TargetLiftMult;
        float TargetMinDrag;
        float TargetMaxDrag;

        if (FlapsState.Mode == EFlapMode::FlapCustom)
        {
            const float Alpha = FMath::Clamp(FlapsState.Level, 0.0f, 1.0f);

            // Lerp between Min and Max settings based on Flap Level
            TargetLiftMult = FMath::Lerp(CustomFlapsEffect.MinLevel.LiftMultiplier,
                CustomFlapsEffect.MaxLevel.LiftMultiplier, Alpha);

            TargetMinDrag = FMath::Lerp(CustomFlapsEffect.MinLevel.DragProperties.MinDragCoefficient,
                CustomFlapsEffect.MaxLevel.DragProperties.MinDragCoefficient, Alpha);

            TargetMaxDrag = FMath::Lerp(CustomFlapsEffect.MinLevel.DragProperties.MaxDragCoefficient,
                CustomFlapsEffect.MaxLevel.DragProperties.MaxDragCoefficient, Alpha);
        }
        else
        {
            // Pick the fixed setting for Retracted or Extended
            const FFlapSetting& Current = (FlapsState.Mode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps : FlapsEffectsOnJet.ExtandedFlaps;
            TargetLiftMult = Current.LiftMultiplier;
            TargetMinDrag = Current.DragProperties.MinDragCoefficient;
            TargetMaxDrag = Current.DragProperties.MaxDragCoefficient;
        }

        // 3. Apply values with safety checks
        AsyncInput->LiftMultiplier = TargetLiftMult;
        AsyncInput->MinDragCoefficient = FMath::Max(0.0f, TargetMinDrag);
        AsyncInput->MaxDragCoefficient = FMath::Max(AsyncInput->MinDragCoefficient, TargetMaxDrag);
    }
}

void AJetMovementCore::ReceiveDataFromPhysicsThread() {

    if (!PhysicsJetAsync || !JetMesh) return;

    auto AsyncOutput = PhysicsJetAsync->PopOutputData_External();
    if (AsyncOutput)
    {
        FlightOutput.AOA = AsyncOutput->FlightOutput.AOA;
        FlightOutput.AppliedLift = AsyncOutput->FlightOutput.AppliedLift;
        FlightOutput.AppliedGForce = AsyncOutput->FlightOutput.AppliedGForce;
        FlightOutput.TurnRateDeg = AsyncOutput->FlightOutput.TurnRateDeg;
        FlightOutput.SlipAngleDeg = AsyncOutput->FlightOutput.SlipAngleDeg;
        FlightOutput.StallAlpha = AsyncOutput->FlightOutput.StallAlpha;
        FlightOutput.bIsStalling = AsyncOutput->FlightOutput.bIsStalling;
    }
}

void FPhysicsJetAsync::OnPostInitialize_Internal()
{
    if (PhysicsObject)
    {
        Chaos::FWritePhysicsObjectInterface_Internal Interface = Chaos::FPhysicsObjectInternalInterface::GetWrite();
        if (Chaos::FPBDRigidParticleHandle* Particle = Interface.GetRigidParticle(PhysicsObject))
        {
            Particle->SetSleepType(Chaos::ESleepType::NeverSleep);
        }
    }
}

void FPhysicsJetAsync::OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject)
{
    if (PhysicsObject == InPhysicsObject)
    {
        PhysicsObject = nullptr;
        CachedHandle = nullptr;
        RigidParticle = nullptr;
    }
}

void FPhysicsJetAsync::OnPreSimulate_Internal()
{
    // INITIALIZE INPUT VARIABLES
    const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();
    FJetAsyncOutput& AsyncOutput = GetProducerOutputData_Internal();

    // --- SAFETY CHECKS ---
    if (!AsyncInput || !PhysicsObject) return;

    // Handle Context Switch or Invalid Particle (Low Frequency Path)
    if (PhysicsObject != CachedHandle || !RigidParticle)
    {
        CachedHandle = PhysicsObject;
        RigidParticle = Chaos::FPhysicsObjectInternalInterface::GetWrite().GetRigidParticle(PhysicsObject);

        if (!RigidParticle) return;

        RigidParticle->SetSleepType(Chaos::ESleepType::NeverSleep);

        // Initialize State
        if (SmoothedDragCoeff <= 0.0f || !FMath::IsFinite(SmoothedDragCoeff))
        {
            SmoothedDragCoeff = FMath::Lerp(AsyncInput->MinDragCoefficient, AsyncInput->MaxDragCoefficient, AsyncInput->PlayerInput.ThrottleInput);
        }
        PreviousVelocity = RigidParticle->GetV();
    }

    // Critical NaN Check
    if (RigidParticle->GetV().ContainsNaN() || RigidParticle->GetR().ContainsNaN()) return;

    // --- DATA CACHING ---
    const float DeltaTime = GetDeltaTime_Internal();
    const bool bShouldRunPhysics = AsyncInput->ShouldRunPhysics;

    // Inputs
    const float ThrottleInput = FMath::Clamp(AsyncInput->PlayerInput.ThrottleInput, 0.0f, 1.0f);
    const float BrakeInput = AsyncInput->PlayerInput.AirBrakeInput;

    const float SideSlipIntensity = FMath::Max<float>(0.0f, AsyncInput->SideSlipIntensity);
    const float StallAOA = FMath::Max<float>(0.0f, AsyncInput->StallAOA);

    // Config
    const float Mass = RigidParticle->M();
    FVector JetVelocity = RigidParticle->GetV();
    const FQuat JetRotation = RigidParticle->GetR();
    const FVector JetForwardVector = JetRotation.GetAxisX();
    const FVector JetUpVector = JetRotation.GetAxisZ();
    float Speed = JetVelocity.Size();

    // --------------------------------------------------------------------------
    //                               FLIGHT PHYSICS
    // --------------------------------------------------------------------------

    if (bShouldRunPhysics)
    {
        // -----------------------------------------------------------------
        // 1. ARCADE GRIP CORRECTION
        // -----------------------------------------------------------------
        if (Speed > 50.0f)
        {
            FVector LocalVelocity = JetRotation.UnrotateVector(JetVelocity);

            const float NormalizedSlip = SideSlipIntensity / (SideSlipIntensity + 5.0f);
            const float SlipResponse = FMath::GetMappedRangeValueClamped(
                FVector2D(0.0f, 10.0f),
                FVector2D(14.0f, 3.0f),
                SideSlipIntensity
            );

            const float TargetSide = LocalVelocity.Y * NormalizedSlip;
            LocalVelocity.Y = FMath::FInterpTo(LocalVelocity.Y, TargetSide, DeltaTime, SlipResponse);

            FVector CorrectedVelocity = JetRotation.RotateVector(LocalVelocity);

            if (!CorrectedVelocity.ContainsNaN())
            {
                RigidParticle->SetV(Chaos::FVec3(CorrectedVelocity));
                JetVelocity = CorrectedVelocity;
                Speed = JetVelocity.Size();
            }
        }

        // -----------------------------------------------------------------
        // 2. FORCES (Thrust, Lift, Drag)
        // -----------------------------------------------------------------
        PreviousVelocity = JetVelocity;

        // A. THRUST
        float ThrustVal = CalculateThrust_Internal(AsyncInput->ThrustPower, Mass);
        FVector ThrustForce = JetForwardVector * ThrustVal * ThrottleInput;
        if (ThrustForce.SizeSquared() > UE_SMALL_NUMBER && !ThrustForce.ContainsNaN())
        {
            RigidParticle->AddForce(ThrustForce, true);
        }

        // B. LIFT & AOA
        const float AOA = CalculateAOA_Internal(JetVelocity, JetForwardVector, JetUpVector);
        AsyncOutput.FlightOutput.AOA = AOA;
        const float AbsAOA = FMath::Abs(AOA);
        if (StallAOA > 0.0f && Speed > 1.0f)
        {
            AsyncOutput.FlightOutput.bIsStalling = AbsAOA >= StallAOA;
            AsyncOutput.FlightOutput.StallAlpha = FMath::Clamp((AbsAOA - StallAOA) / StallAOA, 0.0f, 1.0f);
        }
        else
        {
            AsyncOutput.FlightOutput.bIsStalling = false;
            AsyncOutput.FlightOutput.StallAlpha = 0.0f;
        }

        const float MaxLiftForce = Mass * AsyncInput->MaxLiftAcceleration * 100.0f;
        float LiftForceResult = CalculateLift_Internal(MaxLiftForce, Speed, AsyncInput->LiftMultiplier, AsyncInput->LiftCurve, AOA);
        AsyncOutput.FlightOutput.AppliedLift = LiftForceResult;

        const FVector LocalVelocityForSlip = JetRotation.UnrotateVector(JetVelocity);
        AsyncOutput.FlightOutput.SlipAngleDeg = FMath::RadiansToDegrees(FMath::Atan2(LocalVelocityForSlip.Y, LocalVelocityForSlip.X));

        FVector LiftForce = JetUpVector * LiftForceResult;

        // C. DRAG (uses previous frame's turn rate for induced drag – acceptable for arcade)
        const float BaseDrag = FMath::Max<float>(0.0f, FMath::Lerp(AsyncInput->MinDragCoefficient, AsyncInput->MaxDragCoefficient, ThrottleInput));
        const float AirBrakeInput = FMath::Clamp(FMath::Abs(BrakeInput), 0.0f, 1.0f);
        const float AirBrakeDrag = AirBrakeInput * AsyncInput->AirBrakeIntensity;

        const float TurnRateDegPrev = AsyncOutput.FlightOutput.TurnRateDeg; // from last frame
        const float TurnRateScale = FMath::Clamp(TurnRateDegPrev / 90.0f, 0.0f, 2.0f);
        const float BleedDrag = TurnRateScale * AsyncInput->InducedDragMultiplier * BaseDrag;

        const float TotalTargetDrag = FMath::Max<float>(0.0f, BaseDrag + AirBrakeDrag + BleedDrag);
        const float DragInterpSpeed = FMath::Max<float>(0.0f, AsyncInput->DragInterpolationSpeed);
        SmoothedDragCoeff = (DragInterpSpeed > 0.0f)
            ? FMath::FInterpConstantTo(SmoothedDragCoeff, TotalTargetDrag, DeltaTime, DragInterpSpeed)
            : TotalTargetDrag;

        const float SpeedScaled = Speed * 0.01f;
        FVector DragForce = JetVelocity * -1.0f * SpeedScaled * SmoothedDragCoeff;

        if (DragForce.SizeSquared() > UE_SMALL_NUMBER && !DragForce.ContainsNaN())
        {
            RigidParticle->AddForce(DragForce, true);
        }

        // -----------------------------------------------------------------
        // 3. G‑FORCE & TURN RATE (raw, from total force)
        // -----------------------------------------------------------------
        FVector TotalForce = ThrustForce + LiftForce + DragForce;
        FVector AccelerationFromForces = TotalForce / Mass;
        const FVector Gravity = FVector(0.0f, 0.0f, -980.0f);
        FVector ProperAccel = AccelerationFromForces - Gravity;

        float LoadFactor = FVector::DotProduct(ProperAccel, JetUpVector) / 980.0f;
        LoadFactor = FMath::Clamp(LoadFactor, -3.0f, 12.0f); // clamp for safety, but no smoothing
        SmoothedGForce = LoadFactor; // store raw value
        AsyncOutput.FlightOutput.AppliedGForce = SmoothedGForce;

        // Turn rate from lateral proper acceleration
        const FVector LateralProperAccel = ProperAccel - (FVector::DotProduct(ProperAccel, JetForwardVector) * JetForwardVector);
        const float LateralProperAccelMag = LateralProperAccel.Size();
        const float TurnRateRad = (Speed > 1.0f) ? (LateralProperAccelMag / Speed) : 0.0f;
        AsyncOutput.FlightOutput.TurnRateDeg = FMath::RadiansToDegrees(TurnRateRad);
    }
    else
    {
        // Physics off: output last known values (or zeros)
        AsyncOutput.FlightOutput.AOA = 0.0f;
        AsyncOutput.FlightOutput.AppliedLift = 0.0f;
        AsyncOutput.FlightOutput.SlipAngleDeg = 0.0f;
        AsyncOutput.FlightOutput.StallAlpha = 0.0f;
        AsyncOutput.FlightOutput.bIsStalling = false;
        AsyncOutput.FlightOutput.AppliedGForce = SmoothedGForce; // last known G
        AsyncOutput.FlightOutput.TurnRateDeg = 0.0f;             // no turn when physics off
    }

    // -----------------------------------------------------------------
    // 4. TORQUE (Rotation)
    // -----------------------------------------------------------------
    if (bShouldRunPhysics)
    {
        const FVector TorqueForce = CalculateTorques_Internal(AsyncInput);
        if (TorqueForce.SizeSquared() > UE_SMALL_NUMBER && !TorqueForce.ContainsNaN())
        {
            RigidParticle->AddTorque(TorqueForce, true);
        }
    }
}
// ----------------------------------------------------------------------------------
//                                 HELPER FUNCTIONS
// ----------------------------------------------------------------------------------

float FPhysicsJetAsync::CalculateThrust_Internal(float ThrustPower, float Mass)
{
    // Force = Mass * Acceleration
    // 100.0f converts m/s^2 to cm/s^2
    return Mass * ThrustPower * 100.0f;
}

float FPhysicsJetAsync::CalculateAOA_Internal(FVector Velocity, FVector ForwardVector, FVector UpVector)
{
    if (Velocity.SizeSquared() < 1.0f) return 0.0f;

    const FQuat Rotation = FRotationMatrix::MakeFromXZ(ForwardVector, UpVector).ToQuat();
    const FVector LocalVelocity = Rotation.UnrotateVector(Velocity);
    const float ForwardSpeed = FMath::Max<float>(1e-3f, FVector2D(LocalVelocity.X, LocalVelocity.Y).Size());
    const float AoaRad = FMath::Atan2(LocalVelocity.Z, ForwardSpeed);

    return FMath::RadiansToDegrees(AoaRad);
}

float FPhysicsJetAsync::CalculateLift_Internal(float MaxLiftForce, float Speed, float LiftMultiplier, const FRichCurve& LiftCurve, float AOA)
{
    // Lift Formula approx: L = V^2 * Cl * Coeff
    float PoweredSpeed = Speed * Speed;
    float BaseLift = (PoweredSpeed * 0.01f) * LiftMultiplier;

    float ClampedBase = FMath::Clamp(BaseLift, 0.0f, MaxLiftForce);

    // Evaluate Curve safely
    return LiftCurve.Eval(AOA) * ClampedBase;
}

FVector FPhysicsJetAsync::CalculateTorques_Internal(const FJetAsyncInput* Input)
{
    if (!RigidParticle) return FVector::ZeroVector;

    // GET PLAYER INPUT 
    const FJetPhysicsInput PlayerInput = Input->PlayerInput;

    // --------------------------------------------------------------
    // LIFT-BASED TORQUE REDUCTION (new)
    // --------------------------------------------------------------
    float EffectivePitchInput = PlayerInput.PitchInput;
    float EffectiveYawInput = PlayerInput.YawInput;

    if (Input->bEnableLiftBasedTorque)
    {
        // Get world rotation and right vector (local Y in world space)
        FQuat WorldRotation = RigidParticle->GetR();
        FVector RightVec = WorldRotation.RotateVector(FVector::RightVector);

        // |RightVec.Z| = |sin(roll)| -> 0 when wings level, 1 when vertical
        float RollSin = FMath::Abs(RightVec.Z);
        // Clamp to avoid numerical issues, then get roll angle in degrees
        float RollAngleDeg = FMath::RadiansToDegrees(
            FMath::Asin(FMath::Clamp(RollSin, 0.0f, 1.0f))
        ); // Result is between 0 and 90

        // Calculate lift factor based on roll angle
        float LiftFactor = 1.0f;
        if (RollAngleDeg > Input->LiftStallAngle)
        {
            // Normalized t from stall angle to 90°
            float T = (RollAngleDeg - Input->LiftStallAngle) /
                (90.0f - Input->LiftStallAngle);
            T = FMath::Clamp(T, 0.0f, 1.0f);

            // Apply curve exponent if desired (non-linear falloff)
            if (Input->LiftCurveExponent > 0.0f)
            {
                T = FMath::Pow(T, Input->LiftCurveExponent);
            }

            // Lerp between full (1.0) and minimum effectiveness
            LiftFactor = FMath::Lerp(1.0f, Input->LiftMinEffectiveness, T);
        }

        // Apply to pitch and yaw inputs (roll remains unchanged)
        EffectivePitchInput *= LiftFactor;
        EffectiveYawInput *= LiftFactor;
    }

    // 1. Get Local Angular Velocity
    Chaos::FVec3 LocalAngularVel = RigidParticle->GetR().UnrotateVector(RigidParticle->GetW());

    // Sanitize
    if (LocalAngularVel.ContainsNaN())
    {
        LocalAngularVel = Chaos::FVec3(0.0f);
    }

    Chaos::FVec3 LocalAccel = Chaos::FVec3(0.0f);

    // Using Input-> properties directly
    if (Input->TorqueControlMethod == ETorqueControlMethod::SimpleTorque)
    {
        // Simple torque – use adjusted pitch/yaw inputs
        LocalAccel = Chaos::FVec3(
            PlayerInput.RollInput * Input->RollIntensity,
            EffectivePitchInput * Input->PitchIntensity,
            EffectiveYawInput * Input->YawIntensity
        );
    }
    else
    {
        // Advanced torque – use adjusted inputs for desired rates
        const float RollRateRad = FMath::DegreesToRadians(Input->MaxRollRate) * PlayerInput.RollInput * Input->RollIntensity;
        const float PitchRateRad = FMath::DegreesToRadians(Input->MaxPitchRate) * EffectivePitchInput * Input->PitchIntensity;
        const float YawRateRad = FMath::DegreesToRadians(Input->MaxYawRate) * EffectiveYawInput * Input->YawIntensity;

        const Chaos::FVec3 DesiredRate(RollRateRad, PitchRateRad, YawRateRad);
        const float InputMag = FMath::Max3(FMath::Abs(PlayerInput.RollInput),
            FMath::Abs(EffectivePitchInput),
            FMath::Abs(EffectiveYawInput));

        if (InputMag > Input->TorqueDeadZone)
        {
            LocalAccel = (DesiredRate - LocalAngularVel) * Input->RateResponse;
        }
    }

    // 4. Apply Damping
    LocalAccel -= LocalAngularVel * Input->DampingFactor;

    if (Input->TorqueControlMethod == ETorqueControlMethod::AdvancedTorque)
    {
        // 5. Clamp
        const float MaxAccelRad = FMath::DegreesToRadians(Input->MaxAngularAccel);
        LocalAccel.X = FMath::Clamp(LocalAccel.X, -MaxAccelRad, MaxAccelRad);
        LocalAccel.Y = FMath::Clamp(LocalAccel.Y, -MaxAccelRad, MaxAccelRad);
        LocalAccel.Z = FMath::Clamp(LocalAccel.Z, -MaxAccelRad, MaxAccelRad);
    }

    // 6. Calculate Torque: Tau = I * Alpha
    Chaos::FVec3 LocalTorque = LocalAccel * RigidParticle->I();

    // 7. Transform back to World Space
    return RigidParticle->GetR().RotateVector(LocalTorque);
}