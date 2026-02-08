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

    bReplicates = true;
    SetReplicateMovement(true);
    JetMesh = GetMesh();
    bAlwaysRelevant = true;
    SetNetUpdateFrequency(500.f);
    SetMinNetUpdateFrequency(400.f);
    NetPriority = 100.f;
    SetPhysicsReplicationMode(EPhysicsReplicationMode::Default);

    if (JetMesh) {
        JetMesh->SetSimulatePhysics(true);
        JetMesh->SetEnableGravity(true);
        JetMesh->SetIsReplicated(false);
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
                PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();

                if (PhysicsJetAsync && JetMesh)
                {
                    PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);
                }
            }
        }
    }

    ChaosWheeledVehicleComponent = Cast<UChaosWheeledVehicleMovementComponent>(GetVehicleMovementComponent());

    // Cache default wheels for retraction logic
    if (ChaosWheeledVehicleComponent)
    {
        DefaultWheelClasses.Empty();
        for (const FChaosWheelSetup& Setup : ChaosWheeledVehicleComponent->WheelSetups)
        {
            DefaultWheelClasses.Add(Setup.WheelClass);
        }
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
    else {
        PrintError("Jet Mesh Is Not Valid, Reffear To Docs To Setup The Plugin Correctly !");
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

    if (!PhysicsJetAsync || !JetMesh) return;

    if (bInterpolateThrottle)
    {
        Throttle = FMath::FInterpTo(Throttle, TargetThrottle, DeltaTime, ThrottleInterpolationSpeed);
    }
    else
    {
        Throttle = TargetThrottle;
    }

    if (HasAuthority()) {

        SendDataToPhysicsThread();
        ReceiveDataFromPhysicsThread();

    }
}

void AJetMovementCore::EnableFlightWheels(bool bEnable)
{
    if (bIsFlightWheelsEnabled == bEnable) return;
    if (!ChaosWheeledVehicleComponent) return;

    bIsFlightWheelsEnabled = bEnable;

    UPrimitiveComponent* PrimComp = ChaosWheeledVehicleComponent->UpdatedPrimitive;
    FVector SavedLinearVel = FVector::ZeroVector;
    FVector SavedAngularVel = FVector::ZeroVector;

    // Cache velocities to prevent loss during state recreation
    if (PrimComp)
    {
        SavedLinearVel = PrimComp->GetPhysicsLinearVelocity();
        SavedAngularVel = PrimComp->GetPhysicsAngularVelocityInDegrees();
    }

    if (DefaultWheelClasses.Num() != ChaosWheeledVehicleComponent->WheelSetups.Num()) return;

    // Swap wheel classes
    for (int32 i = 0; i < ChaosWheeledVehicleComponent->WheelSetups.Num(); i++)
    {
        // Fixed C2445 Ambiguity: Explicitly get the UClass* from the TSubclassOf to match types
        ChaosWheeledVehicleComponent->WheelSetups[i].WheelClass = bEnable ? UFlightWheel::StaticClass() : DefaultWheelClasses[i].Get();
    }

    // Safety: Clear physics object reference before recreation to avoid stale pointers
    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->PhysicsObject = nullptr;
    }

    ChaosWheeledVehicleComponent->RecreatePhysicsState();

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

void AJetMovementCore::SendDataToPhysicsThread() {

    if (!PhysicsJetAsync || !JetMesh) return;

    if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        // SEND PLAYER INPUT
        AsyncInput->ThrottleInput = FMath::Clamp(Throttle, 0.0f, 1.0f);
        AsyncInput->YawInput = YawInput;
        AsyncInput->RollInput = RollInput;
        AsyncInput->PitchInput = PitchInput;
        AsyncInput->DampingFactor = DampingFactor;
        AsyncInput->AirBrakeInput = FMath::Clamp(FMath::Abs(BrakeInput), 0.0f, 1.0f);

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

        // SEND FLAP MODE CONFIGURATION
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
}

void AJetMovementCore::ReceiveDataFromPhysicsThread() {

    if (!PhysicsJetAsync || !JetMesh) return;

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
        if (!FMath::IsFinite(SmoothedDragCoeff) || SmoothedDragCoeff <= 0.0f)
        {
            SmoothedDragCoeff = BaseDrag;
        }
        PreviousVelocity = RigidParticle->GetV();
    }

    // Critical Nan Check - Abort if simulation is corrupt
    if (RigidParticle->GetV().ContainsNaN() || RigidParticle->GetR().ContainsNaN()) return;

    // --- DATA CACHING ---
    const float DeltaTime = GetDeltaTime_Internal();
    const bool bShouldRunPhysics = AsyncInput->ShouldRunPhysics;

    // Inputs
    const float ThrottleInput = FMath::Clamp(AsyncInput->ThrottleInput, 0.0f, 1.0f);
    const float YawInput = AsyncInput->YawInput;
    const float RollInput = AsyncInput->RollInput;
    const float PitchInput = AsyncInput->PitchInput;
    const float SideSlipIntensity = FMath::Max<float>(0.0f, AsyncInput->SideSlipIntensity);
    const float StallAOA = FMath::Max<float>(0.0f, AsyncInput->StallAOA);

    // Config (Initial Fetch)
    const float Mass = RigidParticle->M();
    FVector JetVelocity = RigidParticle->GetV();
    const FVector RawVelocity = JetVelocity;
    const FQuat JetRotation = RigidParticle->GetR();
    const FVector JetForwardVector = JetRotation.GetAxisX();
    const FVector JetUpVector = JetRotation.GetAxisZ();
    float Speed = JetVelocity.Size();

    // --- G-FORCE CALCULATION (ARCADE) ---
    const bool bHasValidDt = DeltaTime > UE_SMALL_NUMBER;
    FVector Accel = FVector::ZeroVector;
    if (bHasValidDt)
    {
        Accel = (JetVelocity - PreviousVelocity) / DeltaTime;
    }

    const FVector Gravity = FVector(0.0f, 0.0f, -980.0f);
    const FVector ProperAccel = Accel - Gravity;
    const float LoadFactor = FVector::DotProduct(ProperAccel, JetUpVector) / 980.0f;
    const float TargetG = LoadFactor;
    SmoothedGForce = bHasValidDt ? FMath::FInterpTo(SmoothedGForce, TargetG, DeltaTime, 6.0f) : TargetG;
    SmoothedGForce = FMath::Clamp(SmoothedGForce, -3.0f, 12.0f);
    AsyncOutput.AppliedGForce = SmoothedGForce;

    const FVector LateralProperAccel = ProperAccel - (FVector::DotProduct(ProperAccel, JetForwardVector) * JetForwardVector);
    const float LateralProperAccelMag = LateralProperAccel.Size();
    const float TurnRateRad = (Speed > 1.0f) ? (LateralProperAccelMag / Speed) : 0.0f;
    AsyncOutput.TurnRateDeg = FMath::RadiansToDegrees(TurnRateRad);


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

            const float NormalizedSlip = SideSlipIntensity / (SideSlipIntensity + 5.0f);
            const float SlipResponse = FMath::GetMappedRangeValueClamped(
                FVector2D(0.0f, 10.0f),
                FVector2D(14.0f, 3.0f),
                SideSlipIntensity
            );

            // Apply grip to side component (higher intensity = more drift).
            const float TargetSide = LocalVelocity.Y * NormalizedSlip;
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
        PreviousVelocity = JetVelocity;

        // A. THRUST (Newton: F = ma)
        float ThrustVal = CalculateThrust_Internal(AsyncInput->ThrustPower, Mass);
        FVector ThrustForce = JetForwardVector * ThrustVal * ThrottleInput;

        if (ThrustForce.SizeSquared() > UE_SMALL_NUMBER && !ThrustForce.ContainsNaN())
        {
            RigidParticle->AddForce(ThrustForce, true);
        }

        // B. LIFT (Aerodynamics)
        const float AOA = CalculateAOA_Internal(JetVelocity, JetForwardVector, JetUpVector);
        AsyncOutput.AOA = AOA;
        const float AbsAOA = FMath::Abs(AOA);
        if (StallAOA > 0.0f && Speed > 1.0f)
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

        // C. DRAG (V^2 Air Resistance)
        const float BaseDrag = FMath::Max<float>(
            0.0f,
            FMath::Lerp(AsyncInput->MinDragCoefficient, AsyncInput->MaxDragCoefficient, ThrottleInput)
        );
        const float AirBrakeInput = FMath::Clamp(FMath::Abs(AsyncInput->AirBrakeInput), 0.0f, 1.0f);
        const float AirBrakeDrag = AirBrakeInput * AsyncInput->AirBrakeIntensity;

        // Induced Drag (turning energy bleed) scaled off turn rate to avoid random spikes.
        const float TurnRateDeg = AsyncOutput.TurnRateDeg;
        const float TurnRateScale = FMath::Clamp(TurnRateDeg / 90.0f, 0.0f, 2.0f);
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
