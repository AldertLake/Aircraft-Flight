#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"
#include "Components/PrimitiveComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "JetAnimationInstance.h"
#include "FlightWheel.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ChaosVehicleWheel.h"
#include "Kismet/KismetMathLibrary.h"
#include "Math/RotationMatrix.h"
#include "Chaos/SimCallbackObject.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
#include "Chaos/PhysicsObjectInternalInterface.h"

// ----------------------------------------------------------------------------------
//                               MAIN ACTOR CLASS
// ----------------------------------------------------------------------------------

AJetMovementCore::AJetMovementCore()
{
    PrimaryActorTick.bCanEverTick = true;

    if (JetMesh)
    {
        JetMesh->SetSimulatePhysics(true);
        JetMesh->SetEnableGravity(true);
    }
    /*
    // Ensure standard replication is on
    bReplicates = true;
    SetReplicateMovement(true);
    */
}

void AJetMovementCore::PrintError(FString ErrorText)
{
#if WITH_EDITOR
    if (GEngine && EnableDebugMode)
    {
        GEngine->AddOnScreenDebugMessage(-1, 15.f, FColor::Red, ErrorText);
    }
#endif
}

void AJetMovementCore::PostInitializeComponents()
{
    Super::PostInitializeComponents();

    UWorld* World = GetWorld();
    if (World)
    {
        if (FPhysScene* PhysScene = World->GetPhysicsScene())
        {
            if (Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver())
            {
                // Register the physics callback
                PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();

                if (PhysicsJetAsync && JetMesh)
                {
                    // Bind the simulation to this mesh's physics handle
                    PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);
                }
            }
        }
    }

    ChaosRef = Cast<UChaosWheeledVehicleMovementComponent>(GetVehicleMovementComponent());
    JetMesh = GetMesh();

    // Cache default wheels for retraction logic
    if (ChaosRef)
    {
        DefaultWheelClasses.Empty();
        for (const FChaosWheelSetup& Setup : ChaosRef->WheelSetups)
        {
            DefaultWheelClasses.Add(Setup.WheelClass);
        }
    }
}

void AJetMovementCore::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(AJetMovementCore, TargetThrottle);
    DOREPLIFETIME(AJetMovementCore, YawInput);
    DOREPLIFETIME(AJetMovementCore, RollInput);
    DOREPLIFETIME(AJetMovementCore, PitchInput);
    DOREPLIFETIME(AJetMovementCore, BrakeInput);
    DOREPLIFETIME(AJetMovementCore, JetAnimData);
    DOREPLIFETIME(AJetMovementCore, bIsEngineOn);
    DOREPLIFETIME(AJetMovementCore, FlapMode);
    DOREPLIFETIME(AJetMovementCore, CustomFlap);
    DOREPLIFETIME(AJetMovementCore, CameraMode);
    DOREPLIFETIME(AJetMovementCore, bAreWheelsRetracted);
}

void AJetMovementCore::EnableFlightWheels(bool bEnable)
{
    if (bIsFlightWheelsEnabled == bEnable) return;
    if (!ChaosRef) return;

    bIsFlightWheelsEnabled = bEnable;

    UPrimitiveComponent* PrimComp = ChaosRef->UpdatedPrimitive;
    FVector SavedLinearVel = FVector::ZeroVector;
    FVector SavedAngularVel = FVector::ZeroVector;

    // Cache velocities to prevent loss during state recreation
    if (PrimComp)
    {
        SavedLinearVel = PrimComp->GetPhysicsLinearVelocity();
        SavedAngularVel = PrimComp->GetPhysicsAngularVelocityInDegrees();
    }

    if (DefaultWheelClasses.Num() != ChaosRef->WheelSetups.Num()) return;

    // Swap wheel classes
    for (int32 i = 0; i < ChaosRef->WheelSetups.Num(); i++)
    {
        // Fixed C2445 Ambiguity: Explicitly get the UClass* from the TSubclassOf to match types
        ChaosRef->WheelSetups[i].WheelClass = bEnable ? UFlightWheel::StaticClass() : DefaultWheelClasses[i].Get();
    }

    // Safety: Clear physics object reference before recreation to avoid stale pointers
    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->PhysicsObject = nullptr;
    }

    ChaosRef->RecreatePhysicsState();

    // Restore velocities
    if (PrimComp)
    {
        PrimComp->SetPhysicsLinearVelocity(SavedLinearVel);
        PrimComp->SetPhysicsAngularVelocityInDegrees(SavedAngularVel);
    }

    // Re-bind physics object
    if (PhysicsJetAsync && JetMesh)
    {
        PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);
    }
}

void AJetMovementCore::BeginPlay()
{
    Super::BeginPlay();

    if (JetMesh)
    {
        JetAnimationInstance = Cast<UJetAnimationInstance>(JetMesh->GetAnimInstance());
        if (!JetAnimationInstance.IsValid())
        {
            PrintError("Error: Your Animation Instance Is Not A Child Of UJetAnimationInstance.");
        }
    }
}

void AJetMovementCore::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    Super::EndPlay(EndPlayReason);

    if (PhysicsJetAsync)
    {
        if (UWorld* World = GetWorld())
        {
            if (FPhysScene* PhysScene = World->GetPhysicsScene())
            {
                if (Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver())
                {
                    Solver->UnregisterAndFreeSimCallbackObject_External(PhysicsJetAsync);
                }
            }
        }
        PhysicsJetAsync = nullptr;
    }
}

void AJetMovementCore::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    // 1. Handle Throttle Interpolation
    if (bInterpolateThrottle)
    {
        Throttle = FMath::FInterpTo(Throttle, TargetThrottle, DeltaTime, ThrottleInterpolationSpeed);
    }
    else
    {
        Throttle = TargetThrottle;
    }

    // 2. Prepare Data for Physics Thread
    if (!PhysicsJetAsync || !JetMesh) return;

    // NETWORK OPTIMIZATION:
    // Only run physics on the Server (Authority) OR the Local Pilot (AutonomousProxy).
    // Do NOT run physics on Simulated Proxies (other players you see), as they should just follow
    // the replicated location/rotation from the server to avoid jitter/fighting.
    bool bCanSimulate = HasAuthority() || IsLocallyControlled();

    if (!bCanSimulate) return;

    if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        // Player Inputs
        AsyncInput->ThrottleInput = Throttle;
        AsyncInput->YawInput = YawInput;
        AsyncInput->RollInput = RollInput;
        AsyncInput->PitchInput = PitchInput;
        AsyncInput->DampingFactor = DampingFactor;
        AsyncInput->AirBrakeInput = BrakeInput;

        // Configuration
        AsyncInput->ThrustPower = ThrustPower;
        AsyncInput->DragInterpolationSpeed = DragInterpolationSpeed;
        AsyncInput->MaxLiftAcceleration = MaxLiftAcceleration;
        AsyncInput->YawIntensity = YawStrength;
        AsyncInput->RollIntensity = RollStrength;
        AsyncInput->PitchIntensity = PitchStrength;
        AsyncInput->SideSlipIntensity = SideSlipIntensity;
        AsyncInput->AirBrakeIntensity = FMath::Max(0.0f, AirBrakeIntensity);
        AsyncInput->InducedDragMultiplier = FMath::Max(0.0f, InducedDragMultiplier);
        AsyncInput->InducedDragAOA = FMath::Max(0.0f, InducedDragAOA);
        AsyncInput->StallAOA = FMath::Max(0.0f, StallAOA);
        AsyncInput->MaxPitchRate = MaxPitchRate;
        AsyncInput->MaxRollRate = MaxRollRate;
        AsyncInput->MaxYawRate = MaxYawRate;
        AsyncInput->RateResponse = RateResponse;
        AsyncInput->MaxAngularAccel = MaxAngularAccel;
        AsyncInput->TorqueControlMethod = TorqueControlMethod;
        AsyncInput->ShouldRunPhysics = bIsEngineOn;

        // Flaps & Aerodynamics
        const FFlapSetting& Current = (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps :
            (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps :
            FlapsEffectsOnJet.Custom;

        const float FlapAlpha = (FlapMode == EFlapMode::FlapCustom) ? CustomFlap : 1.0f;

        if (Current.LiftProperties.LiftCurve)
        {
            AsyncInput->LiftCurve = Current.LiftProperties.LiftCurve->FloatCurve;
        }
        else
        {
            AsyncInput->LiftCurve.Reset();
        }

        AsyncInput->LiftMultiplier = Current.LiftProperties.LiftMultiplier * FlapAlpha;
        const float MinDrag = FMath::Max(0.0f, Current.DragProperties.MinDragCoefficient * FlapAlpha);
        const float MaxDrag = FMath::Max(MinDrag, Current.DragProperties.MaxDragCoefficient * FlapAlpha);
        AsyncInput->MinDragCoefficient = MinDrag;
        AsyncInput->MaxDragCoefficient = MaxDrag;
    }

    // 3. Retrieve Data from Physics Thread (Visuals/Debug)
    auto AsyncOutput = PhysicsJetAsync->PopOutputData_External();
    if (AsyncOutput)
    {
        AOA = AsyncOutput->AOA;
        AppliedLift = AsyncOutput->AppliedLift;
        AppliedGForce = AsyncOutput->AppliedGForce;
        TurnRateDeg = AsyncOutput->TurnRateDeg;
        SlipAngleDeg = AsyncOutput->SlipAngleDeg;
        StallAlpha = AsyncOutput->StallAlpha;
        bIsStalling = AsyncOutput->bIsStalling;
    }
}

// ----------------------------------------------------------------------------------
//                             PHYSICS THREAD LOGIC
// ----------------------------------------------------------------------------------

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
    const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();
    FJetAsyncOutput& AsyncOutput = GetProducerOutputData_Internal();

    // --- SAFETY CHECKS ---
    if (!AsyncInput || !PhysicsObject) return;

    // Refresh particle handle if changed
    if (!RigidParticle || PhysicsObject != CachedHandle)
    {
        auto Interface = Chaos::FPhysicsObjectInternalInterface::GetWrite();
        RigidParticle = Interface.GetRigidParticle(PhysicsObject);
        CachedHandle = PhysicsObject;

        if (!RigidParticle) return;
        RigidParticle->SetSleepType(Chaos::ESleepType::NeverSleep);

        // Reset tracking variables
        const float BaseDrag = FMath::Lerp(
            AsyncInput->MinDragCoefficient,
            AsyncInput->MaxDragCoefficient,
            AsyncInput->ThrottleInput
        );
        SmoothedDragCoeff = BaseDrag;
        PreviousVelocity = RigidParticle->GetV();
    }

    // Critical Nan Check - Abort if simulation is corrupt
    if (RigidParticle->GetV().ContainsNaN() || RigidParticle->GetR().ContainsNaN()) return;

    // --- DATA CACHING ---
    const float DeltaTime = GetDeltaTime_Internal();
    const bool bShouldRunPhysics = AsyncInput->ShouldRunPhysics;

    // Inputs
    const float ThrottleInput = AsyncInput->ThrottleInput;
    const float YawInput = AsyncInput->YawInput;
    const float RollInput = AsyncInput->RollInput;
    const float PitchInput = AsyncInput->PitchInput;
    const float SideSlipIntensity = FMath::Max(0.0f, AsyncInput->SideSlipIntensity);
    const float StallAOA = FMath::Max(0.0f, AsyncInput->StallAOA);
    const float InducedDragAOA = FMath::Max(0.0f, AsyncInput->InducedDragAOA);

    // Config (Initial Fetch)
    const float Mass = RigidParticle->M();
    FVector JetVelocity = RigidParticle->GetV();
    const FQuat JetRotation = RigidParticle->GetR();
    const FVector JetForwardVector = JetRotation.GetAxisX();
    const FVector JetUpVector = JetRotation.GetAxisZ();
    float Speed = JetVelocity.Size();

    // --- G-FORCE CALCULATION (ARCADE) ---
    if (DeltaTime > 1e-6f)
    {
        const FVector LocalAngularVel = JetRotation.UnrotateVector(RigidParticle->GetW());
        const float TurnRateRad = FVector2D(LocalAngularVel.Y, LocalAngularVel.Z).Size();
        const float CentripetalAccel = Speed * TurnRateRad;
        const float TargetG = 1.0f + (CentripetalAccel / 980.0f);
        SmoothedGForce = FMath::FInterpTo(SmoothedGForce, TargetG, DeltaTime, 6.0f);
        AsyncOutput.AppliedGForce = FMath::Clamp(SmoothedGForce, 0.0f, 12.0f);
        AsyncOutput.TurnRateDeg = FMath::RadiansToDegrees(TurnRateRad);
    }
    PreviousVelocity = JetVelocity;


    // --------------------------------------------------------------------------
    //                               FLIGHT PHYSICS
    // --------------------------------------------------------------------------

    if (bShouldRunPhysics)
    {
        // -----------------------------------------------------------------
        // 1. ARCADE GRIP CORRECTION
        // We correct the velocity BEFORE calculating Aerodynamics (Lift/Drag).
        // This ensures drag doesn't fight the side-slip correction or generate
        // "ghost forces" from lateral components we are about to delete.
        // -----------------------------------------------------------------
        if (Speed > 50.0f)
        {
            FVector LocalVelocity = JetRotation.UnrotateVector(JetVelocity);

            // Calculate Grip Factor
            // Intensity 0.0  -> 0 / 10 = 0.0 Retention (Rail/Arcade)
            // Intensity 10.0 -> 10 / 20 = 0.5 Retention (Hybrid)
            // Intensity High -> ~1.0 Retention (Drift)
            float SlipRetention = SideSlipIntensity / (SideSlipIntensity + 10.0f);
            float SlipResponse = FMath::GetMappedRangeValueClamped(
                FVector2D(0.0f, 10.0f),
                FVector2D(12.0f, 4.0f),
                SideSlipIntensity
            );

            // Apply Retention to Y component (Side) with response smoothing
            const float TargetSide = LocalVelocity.Y * SlipRetention;
            LocalVelocity.Y = FMath::FInterpTo(LocalVelocity.Y, TargetSide, DeltaTime, SlipResponse);

            FVector CorrectedVelocity = JetRotation.RotateVector(LocalVelocity);

            if (!CorrectedVelocity.ContainsNaN())
            {
                // Apply the correction immediately so subsequent physics steps
                // use the "Clean" velocity.
                RigidParticle->SetV(Chaos::FVec3(CorrectedVelocity));

                // Update local variables for the next steps (Lift/Drag/Thrust)
                JetVelocity = CorrectedVelocity;
                Speed = JetVelocity.Size();
            }
        }

        // -----------------------------------------------------------------
        // 2. FORCES (Thrust, Lift, Drag)
        // Now using the Corrected Velocity to ensure stability.
        // -----------------------------------------------------------------

        // A. THRUST (Newton: F = ma)
        float ThrustVal = CalculateThrust_Internal(AsyncInput->ThrustPower, Mass);
        FVector ThrustForce = JetForwardVector * ThrustVal * ThrottleInput;

        if (!ThrustForce.ContainsNaN())
        {
            RigidParticle->AddForce(Chaos::FVec3(ThrustForce));
        }

        // B. LIFT (Aerodynamics)
        const float AOA = CalculateAOA_Internal(JetVelocity, JetForwardVector, JetUpVector);
        AsyncOutput.AOA = AOA;
        const float AbsAOA = FMath::Abs(AOA);
        if (StallAOA > 0.0f)
        {
            AsyncOutput.bIsStalling = AbsAOA >= StallAOA;
            AsyncOutput.StallAlpha = FMath::Clamp((AbsAOA - StallAOA) / StallAOA, 0.0f, 1.0f);
        }
        else
        {
            AsyncOutput.bIsStalling = false;
            AsyncOutput.StallAlpha = 0.0f;
        }

        const float MaxLiftForce = Mass * AsyncInput->MaxLiftAcceleration * 100.0f;
        float LiftForceResult = CalculateLift_Internal(MaxLiftForce, Speed, AsyncInput->LiftMultiplier, AsyncInput->LiftCurve, AOA);
        AsyncOutput.AppliedLift = LiftForceResult;
        const FVector LocalVelocityForSlip = JetRotation.UnrotateVector(JetVelocity);
        AsyncOutput.SlipAngleDeg = FMath::RadiansToDegrees(FMath::Atan2(LocalVelocityForSlip.Y, LocalVelocityForSlip.X));

        FVector LiftForce = JetUpVector * LiftForceResult;

        if (!LiftForce.ContainsNaN())
        {
            RigidParticle->AddForce(Chaos::FVec3(LiftForce));
        }

        // C. DRAG (V^2 Air Resistance)
        float BaseDrag = FMath::Lerp(AsyncInput->MinDragCoefficient, AsyncInput->MaxDragCoefficient, ThrottleInput);
        BaseDrag = FMath::Max(0.0f, BaseDrag);
        const float AirBrakeDrag = FMath::Clamp(AsyncInput->AirBrakeInput, 0.0f, 1.0f) * AsyncInput->AirBrakeIntensity;

        // Induced Drag (AOA based bleeding)
        float BleedDrag = 0.0f;
        if (InducedDragAOA > 0.0f)
        {
            const float InducedAlpha = FMath::Max(0.0f, AbsAOA - InducedDragAOA);
            const float InducedScale = InducedAlpha / InducedDragAOA;
            BleedDrag = (InducedScale * InducedScale) * AsyncInput->InducedDragMultiplier;
        }

        const float TotalTargetDrag = FMath::Max(0.0f, BaseDrag + AirBrakeDrag + BleedDrag);

        const float DragInterpSpeed = FMath::Max(0.0f, AsyncInput->DragInterpolationSpeed);
        SmoothedDragCoeff = FMath::FInterpConstantTo(SmoothedDragCoeff, TotalTargetDrag, DeltaTime, DragInterpSpeed);

        const float SpeedScaled = Speed * 0.01f;
        FVector DragForce = JetVelocity * -1.0f * SpeedScaled * SmoothedDragCoeff;

        if (!DragForce.ContainsNaN())
        {
            RigidParticle->AddForce(Chaos::FVec3(DragForce));
        }
    }

    // -----------------------------------------------------------------
    // 3. TORQUE (Rotation)
    // -----------------------------------------------------------------
    if (bShouldRunPhysics)
    {
        const FVector TorqueForce = CalculateTorques_Internal(
            JetRotation,
            RigidParticle->I(),
            RigidParticle->GetW(),
            PitchInput,
            RollInput,
            YawInput,
            AsyncInput->DampingFactor,
            AsyncInput->PitchIntensity,
            AsyncInput->RollIntensity,
            AsyncInput->YawIntensity,
            AsyncInput->MaxPitchRate,
            AsyncInput->MaxRollRate,
            AsyncInput->MaxYawRate,
            AsyncInput->RateResponse,
            AsyncInput->MaxAngularAccel,
            AsyncInput->TorqueControlMethod
        );

        if (!TorqueForce.IsZero() && !TorqueForce.ContainsNaN())
        {
            RigidParticle->AddTorque(Chaos::FVec3(TorqueForce));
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
    const float ForwardSpeed = FMath::Max(1e-3f, FVector2D(LocalVelocity.X, LocalVelocity.Y).Size());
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

FVector FPhysicsJetAsync::CalculateTorques_Internal(
    FQuat R,
    Chaos::FVec3 I,
    Chaos::FVec3 CurrentAngularVel,
    float Pitch,
    float Roll,
    float Yaw,
    float DF,
    float PitchInt,
    float RollInt,
    float YawInt,
    float MaxPitchRate,
    float MaxRollRate,
    float MaxYawRate,
    float RateResponse,
    float MaxAngularAccel,
    ETorqueControlMethod TorqueControlMethod
)
{
    // 1. Get Local Angular Velocity
    Chaos::FVec3 LocalAngularVel = R.UnrotateVector(CurrentAngularVel);

    // Sanitize to prevent NaN propagation
    if (LocalAngularVel.ContainsNaN())
    {
        LocalAngularVel = Chaos::FVec3(0.0f);
    }

    Chaos::FVec3 LocalAccel = Chaos::FVec3(0.0f);
    if (TorqueControlMethod == ETorqueControlMethod::SimpleTorque)
    {
        // Simple torque: acceleration directly from input
        LocalAccel = Chaos::FVec3(
            Roll * RollInt,
            Pitch * PitchInt,
            Yaw * YawInt
        );
    }
    else
    {
        // Advanced torque: rate-based control
        const float RollRateRad = FMath::DegreesToRadians(MaxRollRate) * Roll * RollInt;
        const float PitchRateRad = FMath::DegreesToRadians(MaxPitchRate) * Pitch * PitchInt;
        const float YawRateRad = FMath::DegreesToRadians(MaxYawRate) * Yaw * YawInt;
        const Chaos::FVec3 DesiredRate(RollRateRad, PitchRateRad, YawRateRad);

        const float InputMag = FMath::Max3(FMath::Abs(Roll), FMath::Abs(Pitch), FMath::Abs(Yaw));
        const bool bHasInput = InputMag > 0.05f;

        if (bHasInput)
        {
            LocalAccel = (DesiredRate - LocalAngularVel) * RateResponse;
        }
    }

    // 4. Apply Damping (Stabilization)
    LocalAccel -= LocalAngularVel * DF;

    if (TorqueControlMethod == ETorqueControlMethod::AdvancedTorque)
    {
        // 5. Clamp Angular Acceleration for Arcade Stability
        const float MaxAccelRad = FMath::DegreesToRadians(MaxAngularAccel);
        LocalAccel.X = FMath::Clamp(LocalAccel.X, -MaxAccelRad, MaxAccelRad);
        LocalAccel.Y = FMath::Clamp(LocalAccel.Y, -MaxAccelRad, MaxAccelRad);
        LocalAccel.Z = FMath::Clamp(LocalAccel.Z, -MaxAccelRad, MaxAccelRad);
    }

    // 6. Calculate Torque: Tau = I * Alpha
    Chaos::FVec3 LocalTorque = LocalAccel * I;

    // 7. Transform back to World Space
    return R.RotateVector(LocalTorque);
}
