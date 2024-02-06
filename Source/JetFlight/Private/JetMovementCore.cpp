#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"
#include "Components/PrimitiveComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "JetAnimationInstance.h"
#include "FlightWheel.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ChaosVehicleWheel.h"
#include "Kismet/KismetMathLibrary.h"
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
    if (!PhysicsJetAsync || !HasAuthority() || !JetMesh) return;

    if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        // Player Inputs
        AsyncInput->ThrottleInput = Throttle;
        AsyncInput->YawInput = YawInput;
        AsyncInput->RollInput = RollInput;
        AsyncInput->PitchInput = PitchInput;
        AsyncInput->DampingFactor = DampingFactor;
        AsyncInput->AirBrakeInput = BrakeInput;
        AsyncInput->AirBrakeIntensity = AirBrakeIntensity;

        // Configuration
        AsyncInput->ThrustPower = ThrustPower;
        AsyncInput->DragInterpolationSpeed = DragInterpolationSpeed;
        AsyncInput->MaxLiftAcceleration = MaxLiftAcceleration;
        AsyncInput->YawIntensity = YawStrength;
        AsyncInput->RollIntensity = RollStrength;
        AsyncInput->PitchIntensity = PitchStrength;
        AsyncInput->SideSlipIntensity = SideSlipIntensity;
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

        AsyncInput->LiftMultiplier = Current.LiftProperties.LiftMultiplier * FlapAlpha;
        AsyncInput->MinDragCoefficient = Current.DragProperties.MinDragCoefficient * FlapAlpha;
        AsyncInput->MaxDragCoefficient = Current.DragProperties.MaxDragCoefficient * FlapAlpha;
        AsyncInput->InducedDragMultiplier = InducedDragMultiplier;
    }

    // 3. Retrieve Data from Physics Thread (Visuals/Debug)
    auto AsyncOutput = PhysicsJetAsync->PopOutputData_External();
    if (AsyncOutput)
    {
        AOA = AsyncOutput->AOA;
        AppliedLift = AsyncOutput->AppliedLift;
        AppliedGForce = AsyncOutput->AppliedGForce;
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
        SmoothedDragCoeff = AsyncInput->MinDragCoefficient;
        PreviousVelocity = RigidParticle->GetV();
    }

    // Critical Nan Check - Abort if simulation is corrupt
    if (RigidParticle->GetV().ContainsNaN() || RigidParticle->GetR().ContainsNaN()) return;

    // --- DATA CACHING ---
    const float DeltaTime = GetDeltaTime_Internal();
    const float bShouldRunPhysics = AsyncInput->ShouldRunPhysics;

    // Inputs
    const float ThrottleInput = AsyncInput->ThrottleInput;
    const float YawInput = AsyncInput->YawInput;
    const float RollInput = AsyncInput->RollInput;
    const float PitchInput = AsyncInput->PitchInput;
    const float SideSlipIntensity = AsyncInput->SideSlipIntensity;

    // Config
    const float Mass = RigidParticle->M();
    const FVector JetVelocity = RigidParticle->GetV();
    const FQuat JetRotation = RigidParticle->GetR();
    const FVector JetForwardVector = JetRotation.GetAxisX();
    const FVector JetUpVector = JetRotation.GetAxisZ();
    const float Speed = JetVelocity.Size();

    // --- G-FORCE CALCULATION ---
    if (DeltaTime > 1e-6f)
    {
        FVector Acceleration = (JetVelocity - PreviousVelocity) / DeltaTime;
        // Project acceleration onto Up vector and normalize by Gravity (980 cm/s^2)
        // Add 1.0G to account for gravity compensation
        float VerticalG = (FVector::DotProduct(Acceleration, JetUpVector) / 980.0f) + 1.0f;
        AsyncOutput.AppliedGForce = VerticalG;
    }
    PreviousVelocity = JetVelocity;


    // --------------------------------------------------------------------------
    //                               FLIGHT PHYSICS
    // --------------------------------------------------------------------------

    if (bShouldRunPhysics)
    {
        // 1. THRUST (Newton: F = ma)
        float ThrustVal = CalculateThrust_Internal(AsyncInput->ThrustPower, Mass);
        FVector ThrustForce = JetForwardVector * ThrustVal * ThrottleInput;

        if (!ThrustForce.ContainsNaN())
        {
            RigidParticle->AddForce(Chaos::FVec3(ThrustForce));
        }

        // 2. LIFT (Aerodynamics)
        const float AOA = CalculateAOA_Internal(JetVelocity, JetForwardVector, JetUpVector);
        AsyncOutput.AOA = AOA;

        const float MaxLiftForce = Mass * AsyncInput->MaxLiftAcceleration * 100.0f;
        float LiftForceResult = CalculateLift_Internal(MaxLiftForce, Speed, AsyncInput->LiftMultiplier, AsyncInput->LiftCurve, AOA);
        AsyncOutput.AppliedLift = LiftForceResult;

        FVector LiftForce = JetUpVector * LiftForceResult;

        if (!LiftForce.ContainsNaN())
        {
            RigidParticle->AddForce(Chaos::FVec3(LiftForce));
        }

        // 3. DRAG (V^2 Air Resistance)
        // A. Base Throttle Drag
        float BaseDrag = FMath::Lerp(AsyncInput->MinDragCoefficient, AsyncInput->MaxDragCoefficient, ThrottleInput);

        // B. Airbrake Drag
        float AirBrakeDrag = FMath::Clamp(AsyncInput->AirBrakeInput, 0.0f, 1.0f) * AsyncInput->AirBrakeIntensity;

        // C. Induced Drag (G-Load based Bleeding)
        // Only bleed energy when actually turning (Generating Lift Gs), not just pitching.
        float LiftGs = FMath::Abs(LiftForceResult) / (Mass * 980.0f);
        float BleedDrag = FMath::Max(0.0f, LiftGs - 1.0f) * AsyncInput->InducedDragMultiplier;

        // Apply Total Drag
        float TotalTargetDrag = BaseDrag + AirBrakeDrag + BleedDrag;
        SmoothedDragCoeff = FMath::FInterpTo(SmoothedDragCoeff, TotalTargetDrag, DeltaTime, AsyncInput->DragInterpolationSpeed);

        // Calculate Drag Force: F = -V * Speed * Coeff
        // (Speed * 0.01) creates the V^2 scaling relative to meters
        float SpeedScaled = Speed * 0.01f;
        FVector DragForce = JetVelocity * -1.0f * SpeedScaled * SmoothedDragCoeff;

        if (!DragForce.ContainsNaN())
        {
            RigidParticle->AddForce(Chaos::FVec3(DragForce));
        }

        // 4. SIDE SLIP (Arcade Grip Logic)
        // If speed > 50 cm/s (not parked)
        if (Speed > 50.0f)
        {
            // Transform velocity to Local Space (Forward, Right, Up)
            FVector LocalVelocity = JetRotation.UnrotateVector(JetVelocity);

            // Calculate Grip Factor
            // Intensity 0.0  -> 0 / 10 = 0.0 Retention (Rail)
            // Intensity 10.0 -> 10 / 20 = 0.5 Retention (Hybrid)
            // Intensity High -> ~1.0 Retention (Drift)
            float SlipRetention = SideSlipIntensity / (SideSlipIntensity + 10.0f);

            // Apply Retention to Y component (Side)
            LocalVelocity.Y *= SlipRetention;

            // Transform back to World Space
            FVector CorrectedVelocity = JetRotation.RotateVector(LocalVelocity);

            // Direct Velocity Modification (The "Rail" Fix)
            if (!CorrectedVelocity.ContainsNaN())
            {
                RigidParticle->SetV(Chaos::FVec3(CorrectedVelocity));
            }
        }
    }

    // 5. TORQUE (Rotation)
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
            AsyncInput->YawIntensity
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

    FVector Vn = Velocity.GetSafeNormal();

    // Acos requires clamped input [-1, 1]
    float Dot = FMath::Clamp(FVector::DotProduct(ForwardVector, Vn), -1.0f, 1.0f);
    float AngleDeg = FMath::RadiansToDegrees(FMath::Acos(Dot));

    // Determine sign based on relation to Up Vector
    float UpDot = FVector::DotProduct(Vn, UpVector);
    float Sign = (UpDot < 0.0f) ? 1.0f : -1.0f;

    return AngleDeg * Sign;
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

FVector FPhysicsJetAsync::CalculateTorques_Internal(FQuat R, Chaos::FVec3 I, Chaos::FVec3 CurrentAngularVel, float Pitch, float Roll, float Yaw, float DF, float PitchInt, float RollInt, float YawInt)
{
    // 1. Get Local Angular Velocity
    Chaos::FVec3 LocalAngularVel = R.UnrotateVector(CurrentAngularVel);

    // Sanitize to prevent NaN propagation
    if (LocalAngularVel.ContainsNaN())
    {
        LocalAngularVel = Chaos::FVec3(0.0f);
    }

    // 2. Calculate Desired Angular Acceleration
    Chaos::FVec3 LocalAccel(
        Roll * RollInt,
        Pitch * PitchInt,
        Yaw * YawInt
    );

    // 3. Apply Damping (Stabilization)
    LocalAccel -= LocalAngularVel * DF;

    // 4. Calculate Torque: Tau = I * Alpha
    Chaos::FVec3 LocalTorque = LocalAccel * I;

    // 5. Transform back to World Space
    return R.RotateVector(LocalTorque);
}