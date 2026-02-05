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


AJetMovementCore::AJetMovementCore()
{
    PrimaryActorTick.bCanEverTick = true;
    JetMesh->SetSimulatePhysics(true);
    JetMesh->SetEnableGravity(true);
}

void AJetMovementCore::PrintError(FString ErrorText)
{
#if WITH_EDITOR

    if (GEngine && EnableDebugMode)
    {
        GEngine->AddOnScreenDebugMessage(
            -1,
            15.f,
            FColor::Red,
            ErrorText
        );
    }
#endif
}

void AJetMovementCore::PostInitializeComponents()
{
    Super::PostInitializeComponents();


    if (UWorld* World = GetWorld())
    {
        if (FPhysScene* PhysScene = World->GetPhysicsScene())
        {
            if (Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver())
            {
                // REGISTERING OBJECT ON THE PHYSICS THREAD
                PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();

                if (PhysicsJetAsync && JetMesh)
                {
                    //LINKING IT WITH THE MESH HANDLE
                    PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);
                }
            }
        }
    }

    ChaosRef = Cast<UChaosWheeledVehicleMovementComponent>(GetVehicleMovementComponent());

    JetMesh = GetMesh();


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

    if (PrimComp)
    {
        SavedLinearVel = PrimComp->GetPhysicsLinearVelocity();
        SavedAngularVel = PrimComp->GetPhysicsAngularVelocityInDegrees();
    }

    if (DefaultWheelClasses.Num() != ChaosRef->WheelSetups.Num()) return;

    for (int32 i = 0; i < ChaosRef->WheelSetups.Num(); i++)
    {
        if (bEnable)
        {
            ChaosRef->WheelSetups[i].WheelClass = UFlightWheel::StaticClass();
        }
        else
        {
            ChaosRef->WheelSetups[i].WheelClass = DefaultWheelClasses[i];
        }
    }

    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->PhysicsObject = nullptr;
        //PhysicsJetAsync->RigidParticle = nullptr;
    }

    ChaosRef->RecreatePhysicsState(); //bech rwayd ytaplikaw (bedlha mnb3d 7itax vurnable.)

    if (PrimComp)
    {
        PrimComp->SetPhysicsLinearVelocity(SavedLinearVel);
        PrimComp->SetPhysicsAngularVelocityInDegrees(SavedAngularVel);
    }

    if (PhysicsJetAsync && JetMesh)
    {
        PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);
    }
}

void AJetMovementCore::BeginPlay() {

    Super::BeginPlay();

    if (JetMesh) {

        JetAnimationInstance = Cast<UJetAnimationInstance>(JetMesh->GetAnimInstance());

        if (!JetAnimationInstance.IsValid())
        {
            PrintError("Error: Your Animation Instance Is Not A Child Of UJetAnimationInstance. Please Reparent Your Animation Instance & Follow The Documentation!");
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
                    // TELLING THE PHYS THREAD TO STOP USING THE CALLBACK & DELETING IT FROM MEMORY
                    Solver->UnregisterAndFreeSimCallbackObject_External(PhysicsJetAsync);
                }
            }
        }

        // JUST TO PREVENT ACCIDENTAL ACCES (WHO KNOWS LOL).
        PhysicsJetAsync = nullptr;
    }
}

void AJetMovementCore::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    // INTERPOLATE THE THROTTLE IF ENABLED BY USER
    if (bInterpolateThrottle) {

        Throttle = FMath::FInterpTo(Throttle, TargetThrottle, DeltaTime, ThrottleInterpolationSpeed);
    }
    else {

        Throttle = TargetThrottle;
    }

    //TRANSFER REQUIRED VALUES TO PHYSICS THREAD FROM GAME THREAD
    if (!PhysicsJetAsync || !HasAuthority() || !JetMesh) return;

    // Produce input to physics thread (single retrieval)
    if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        // Player inputs
        AsyncInput->ThrottleInput = Throttle;
        AsyncInput->YawInput = YawInput;
        AsyncInput->RollInput = RollInput;
        AsyncInput->PitchInput = PitchInput;
        AsyncInput->DampingFactor = DampingFactor;
        AsyncInput->AirBrakeInput = BrakeInput;
        AsyncInput->AirBrakeIntensity = AirBrakeIntensity;

        // Jet Constantes
        AsyncInput->ThrustPower = ThrustPower;
        AsyncInput->DragInterpolationSpeed = DragInterpolationSpeed;
        AsyncInput->MaxLiftAcceleration = MaxLiftAcceleration;
        AsyncInput->YawIntensity = YawStrength;
        AsyncInput->RollIntensity = RollStrength;
        AsyncInput->PitchIntensity = PitchStrength;
        AsyncInput->SideSlipIntensity = SideSlipIntensity; // Pass new variable
        AsyncInput->ShouldRunPhysics = bIsEngineOn;
        const FFlapSetting& Current = (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps : (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps : FlapsEffectsOnJet.Custom;
        const float FlapAlpha = (FlapMode == EFlapMode::FlapCustom) ? CustomFlap : 1.0f;
        if (Current.LiftProperties.LiftCurve) {
            AsyncInput->LiftCurve = Current.LiftProperties.LiftCurve->FloatCurve;
        }
        AsyncInput->LiftMultiplier = Current.LiftProperties.LiftMultiplier * FlapAlpha;
        AsyncInput->MinDragCoefficient = Current.DragProperties.MinDragCoefficient * FlapAlpha;
        AsyncInput->MaxDragCoefficient = Current.DragProperties.MaxDragCoefficient * FlapAlpha;
        AsyncInput->InducedDragMultiplier = InducedDragMultiplier;
    }

    //GET PHYSICS THREAD DATA - FOR DEBUGING
    auto AsyncOutput = PhysicsJetAsync->PopOutputData_External();
    if (AsyncOutput)
    {
        AOA = AsyncOutput->AOA;
        AppliedLift = AsyncOutput->AppliedLift;
        AppliedGForce = AsyncOutput->AppliedGForce;
    }
}

// PHYSICS THREAD OPERATIONS & LOGIC ------ //

void FPhysicsJetAsync::OnPostInitialize_Internal()
{
    if (PhysicsObject)
    {
        Chaos::FWritePhysicsObjectInterface_Internal Interface = Chaos::FPhysicsObjectInternalInterface::GetWrite();
        if (Chaos::FPBDRigidParticleHandle* Particle = Interface.GetRigidParticle(PhysicsObject))
        {
            //PREVENT PAWN FROM GOING TO SLEEP IN PHYSICS
            Particle->SetSleepType(Chaos::ESleepType::NeverSleep);
        }
    }
}

void FPhysicsJetAsync::OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject)
{
    //IF THE OBJECT WE ARE USING IS BEING UNREGISRED THEN WE SHOULD CLEAR IT
    if (PhysicsObject == InPhysicsObject)
    {
        PhysicsObject = nullptr;

        //CLEARING CACHED HANDLE & PARTICLE
        CachedHandle = nullptr;
        RigidParticle = nullptr;
    }
}



void FPhysicsJetAsync::OnPreSimulate_Internal()
{
    const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();
    FJetAsyncOutput& AsyncOutput = GetProducerOutputData_Internal();

    // 1. SAFETY & SETUP
    if (!AsyncInput || !PhysicsObject) return;

    if (!RigidParticle || PhysicsObject != CachedHandle)
    {
        auto Interface = Chaos::FPhysicsObjectInternalInterface::GetWrite();
        RigidParticle = Interface.GetRigidParticle(PhysicsObject);
        CachedHandle = PhysicsObject;

        if (!RigidParticle) return;
        RigidParticle->SetSleepType(Chaos::ESleepType::NeverSleep);

        // Reset History
        SmoothedDragCoeff = AsyncInput->MinDragCoefficient;
        PreviousVelocity = RigidParticle->GetV(); // Prevent G-Force spike on spawn
    }

    if (RigidParticle->GetV().ContainsNaN() || RigidParticle->GetR().ContainsNaN()) return;

    const float bShouldRunPhysics = AsyncInput->ShouldRunPhysics;
    const float DeltaTime = GetDeltaTime_Internal();

    // -------- CACHE INPUTS -------- \\
    
    const float ThrottleInput = AsyncInput->ThrottleInput;
    const float YawInput = AsyncInput->YawInput;
    const float RollInput = AsyncInput->RollInput;
    const float PitchInput = AsyncInput->PitchInput;
    const float DampingFactor = AsyncInput->DampingFactor;

    const float AirBrakeInput = FMath::Clamp(AsyncInput->AirBrakeInput, 0.0f, 1.0f);
    const float AirBrakeIntensity = AsyncInput->AirBrakeIntensity;
    const float DragInterpSpeed = AsyncInput->DragInterpolationSpeed;
    const float InducedDragMultiplier = AsyncInput->InducedDragMultiplier;
    const float SideSlipIntensity = AsyncInput->SideSlipIntensity;

    const FRichCurve& CurrentLiftCurve = AsyncInput->LiftCurve;
    const float CurrentLiftMultiplier = AsyncInput->LiftMultiplier;
    const float MaxDragCoefficient = AsyncInput->MaxDragCoefficient;
    const float MinDragCoefficient = AsyncInput->MinDragCoefficient;
    const float ThrustPower = AsyncInput->ThrustPower;

    // -------- STATE -------- \\

    const FVector JetVelocity = RigidParticle->GetV();
    const FQuat   JetRotation = RigidParticle->GetR();
    const FVector JetForwardVector = JetRotation.GetAxisX();
    const FVector JetUpVector = JetRotation.GetAxisZ();

    const float Mass = RigidParticle->M();
    const float Speed = JetVelocity.Size();

    // -------- G-FORCE -------- \\
    
    if (DeltaTime > 0.0001f)
    {
        FVector Acceleration = (JetVelocity - PreviousVelocity) / DeltaTime;
        float VerticalG = (FVector::DotProduct(Acceleration, JetUpVector) / 980.0f) + 1.0f;
        AsyncOutput.AppliedGForce = VerticalG;
    }
    PreviousVelocity = JetVelocity;

    // -------- FORCES -------- \\

    if (bShouldRunPhysics)
    {
        // --- 1. THRUST (F = m * a) ---
        // ThrustPower is treated as Acceleration in m/s^2.
        // We multiply by Mass to get Force, and by 100 to convert meters to centimeters.
        float ThrustVal = CalculateThrust_Internal(ThrustPower, Mass);
        FVector ThrustForce = JetForwardVector * ThrustVal * ThrottleInput;

        if (!ThrustForce.ContainsNaN()) {
            RigidParticle->AddForce(Chaos::FVec3(ThrustForce));
        }

        // --- 2. LIFT ---
        const float AOA = CalculateAOA_Internal(JetVelocity, JetForwardVector, JetUpVector);
        AsyncOutput.AOA = AOA;

        const float MaxLiftForce = Mass * AsyncInput->MaxLiftAcceleration * 100.0f;
        float LiftForceResult = CalculateLift_Internal(MaxLiftForce, Speed, CurrentLiftMultiplier, CurrentLiftCurve, AOA);
        AsyncOutput.AppliedLift = LiftForceResult;

        FVector LiftForce = JetUpVector * LiftForceResult;

        if (!LiftForce.ContainsNaN()) {
            RigidParticle->AddForce(Chaos::FVec3(LiftForce));
        }

        // --- 3. DRAG (FIXED: V^2 instead of V^3) ---

        // A. Base Drag (Throttle)
        float BaseDrag = FMath::Lerp(MinDragCoefficient, MaxDragCoefficient, ThrottleInput);

        // B. Airbrake
        float AirBrakeDrag = AirBrakeInput * AirBrakeIntensity;

        // C. Induced Drag (Energy Bleed)
        float BleedDrag = FMath::Abs(AOA) * InducedDragMultiplier;

        // Combine
        float TotalTargetDrag = BaseDrag + AirBrakeDrag + BleedDrag;

        // Interpolate (Smooth the transition)
        SmoothedDragCoeff = FMath::FInterpTo(SmoothedDragCoeff, TotalTargetDrag, DeltaTime, DragInterpSpeed);

        // Apply Force
        float SpeedScaled = Speed * 0.01f; // Speed in m/s

        // FIXED LOGIC: Reduced order from SpeedScaled^2 to SpeedScaled.
        // JetVelocity(cm/s) * SpeedScaled(m/s) corresponds to V^2 physics.
        // Old: JetVelocity * SpeedScaled^2 (V^3 physics -> Required massive thrust).
        FVector VelocityFactor = JetVelocity * -1.0f * SpeedScaled;

        FVector DragForce = VelocityFactor * SmoothedDragCoeff;

        if (!DragForce.ContainsNaN()) {
            RigidParticle->AddForce(Chaos::FVec3(DragForce));
        }

        // --- 4. SIDE SLIP CORRECTION (Arcade Grip) ---
        // Calculates lateral velocity and applies counter-force to eliminate drift.
        // If SideSlipIntensity is 0, this block does nothing (Drift Mode).
        if (SideSlipIntensity > 0.0f)
        {
            FVector RightVector = JetRotation.GetAxisY();
            float SideSpeed = FVector::DotProduct(JetVelocity, RightVector);

            // Force = Mass * Acceleration (Correction)
            FVector SideCorrectionForce = -RightVector * SideSpeed * SideSlipIntensity * Mass;

            if (!SideCorrectionForce.ContainsNaN()) {
                RigidParticle->AddForce(Chaos::FVec3(SideCorrectionForce));
            }
        }
    }

    // --- 5. TORQUE ---
    if (bShouldRunPhysics)
    {
        const FVector TorqueForce = CalculateTorques_Internal(JetRotation, RigidParticle->I(), RigidParticle->GetW(), PitchInput, RollInput, YawInput, DampingFactor);

        if (!TorqueForce.IsZero() && !TorqueForce.ContainsNaN()) {
            RigidParticle->AddTorque(Chaos::FVec3(TorqueForce));
        }
    }
}



// --------------------------------------------------------
// HELPERS
// --------------------------------------------------------

float FPhysicsJetAsync::CalculateThrust_Internal(float ThrustPower, float Mass)
{
    // Returns Force (Mass * Acceleration).
    // ThrustPower = Desired Acceleration (m/s^2).
    // 100.0f = Conversion from m/s^2 to cm/s^2.
    return Mass * ThrustPower * 100.0f;
}

float FPhysicsJetAsync::CalculateAOA_Internal(FVector Velocity, FVector ForwardVector, FVector UpVector)
{
    if (Velocity.SizeSquared() < 1.0f) return 0.0f;

    FVector Vn = Velocity.GetSafeNormal();

    // Acos protection
    float Dot = FMath::Clamp(FVector::DotProduct(ForwardVector, Vn), -1.0f, 1.0f);
    float AngleDeg = FMath::RadiansToDegrees(FMath::Acos(Dot));

    float UpDot = FVector::DotProduct(Vn, UpVector);
    float Sign = (UpDot < 0.0f) ? 1.0f : -1.0f;

    return AngleDeg * Sign;
}

float FPhysicsJetAsync::CalculateLift_Internal(float MaxLiftForce, float Speed, float LiftMultiplier, const FRichCurve& LiftCurve, float AOA)
{
    float PoweredSpeed = Speed * Speed;
    float BaseLift = (PoweredSpeed * 0.01f) * LiftMultiplier;

    float ClampedBase = FMath::Clamp(BaseLift, 0.0f, MaxLiftForce);

    return LiftCurve.Eval(AOA) * ClampedBase;
}

FVector FPhysicsJetAsync::CalculateTorques_Internal(FQuat R, Chaos::FVec3 I, Chaos::FVec3 CurrentAngularVel, float Pitch, float Roll, float Yaw, float DF)
{
    const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();

    // 1. Get Local Angular Velocity & Sanitize
    Chaos::FVec3 LocalAngularVel = R.UnrotateVector(CurrentAngularVel);

    // Safety against NaN crashes
    if (LocalAngularVel.ContainsNaN())
    {
        LocalAngularVel = Chaos::FVec3(0.0f);
    }

    // 2. Calculate Desired Acceleration (Input * Intensity)
    // We strictly use your Intensity variables (YawStrength, RollStrength, PitchStrength)
    Chaos::FVec3 LocalAccel(
        Roll * AsyncInput->RollIntensity,
        Pitch * AsyncInput->PitchIntensity,
        Yaw * AsyncInput->YawIntensity
    );

    // 3. Apply Damping (Stabilization)
    LocalAccel -= LocalAngularVel * DF;

    // 4. Compute Torque (Torque = Inertia * Alpha)
    // Multiplying by Inertia (I) ensures the jet rotates at the acceleration defined 
    // by your intensity variables, regardless of the mesh's mass or shape.
    Chaos::FVec3 LocalTorque = LocalAccel * I;

    // 5. Final Safety Check
    if (LocalTorque.ContainsNaN())
    {
        return FVector::ZeroVector;
    }

    return R.RotateVector(LocalTorque);
}