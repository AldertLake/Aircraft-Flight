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
}

float AJetMovementCore::GetJetCurrentSpeed() const {
    return Speed;
}

float AJetMovementCore::GetAppliedLift() const {
    return AppliedLift;
}

bool AJetMovementCore::AreFlightWheelsEnabled() const {
    return bIsFlightWheelsEnabled;
}

float AJetMovementCore::GetAltitudeAboveSea() const {

    if (!JetMesh) return 0.f;

    // Z position minus sea level, still in cm (Unreal units)
    float AltitudeUU = JetMesh->GetComponentLocation().Z - SeaLevel;
    return FMath::Max(0.f, AltitudeUU); // clamp to >= 0

}

bool AJetMovementCore::IsJetFlying() const
{
    if (!ChaosRef) return false;

    if (ChaosRef->Wheels.Num() == 0) return false;

    for (const UChaosVehicleWheel* Wheel : ChaosRef->Wheels)
    {
        if (Wheel && !Wheel->IsInAir())
        {
            return false;
        }
    }

    return true;
}

float AJetMovementCore::GetJetForwardSpeed() const
{
    if (!JetMesh) return 0.0f;

    const float ForwardCmPerSec = FVector::DotProduct(JetMesh->GetComponentVelocity(), JetMesh->GetForwardVector());
    return FMath::Max(ForwardCmPerSec, 0.0f);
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
                // Enregistrement de l'objet sur la Physics Thread
                PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();

                if (PhysicsJetAsync && JetMesh)
                {
                    // Liaison avec le handle physique du Mesh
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

    // input
    DOREPLIFETIME(AJetMovementCore, Throttle);
    DOREPLIFETIME(AJetMovementCore, YawInput);
    DOREPLIFETIME(AJetMovementCore, RollInput);
    DOREPLIFETIME(AJetMovementCore, PitchInput);
    DOREPLIFETIME(AJetMovementCore, BrakeInput);

    DOREPLIFETIME(AJetMovementCore, JetAnimData);
    DOREPLIFETIME(AJetMovementCore, bIsFlying);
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

void AJetMovementCore::BeginPlay()
{
    Super::BeginPlay();

    if (ChaosRef && HasAuthority())
    {
        /*
        ChaosRef->TorqueControl.Enabled = true;
        ChaosRef->TorqueControl.PitchTorqueScaling = PitchTorque;
        ChaosRef->TorqueControl.RollTorqueScaling = RollTorque;
        ChaosRef->TorqueControl.YawTorqueScaling = YawTorque;
        ChaosRef->TorqueControl.RotationDamping = RotationDamping;
        */
    }

    if (JetMesh)
    {

        MaxLiftForce = JetMesh->GetMass() * MaxLiftAcceleration * 100.0f;

        JetAnimationInstance = Cast<UJetAnimationInstance>(JetMesh->GetAnimInstance());

        if (!JetAnimationInstance.IsValid())
        {
            PrintError("Error: Your Animation Instance Is Not A Child Of UJetAnimationInstance. Please Reparent Your Animation Instance & Follow The Documentation!");
        }

        if (!bReplicates)
        {
            JetMesh->SetSimulatePhysics(true);
            JetMesh->SetEnableGravity(true);
        }
        else
        {
            if (SimulatePhysicsIn == EPhysRepMode::Server)
            {
                JetMesh->SetSimulatePhysics(bKeepSimulationEnabled);

                if (HasAuthority())
                {
                    JetMesh->SetSimulatePhysics(true);
                }
            }
            else if (SimulatePhysicsIn == EPhysRepMode::Local)
            {
                JetMesh->SetSimulatePhysics(true);
            }
        }

    }
}


void AJetMovementCore::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    bIsFlying = IsJetFlying();
    //Speed = JetMesh->GetComponentVelocity().Size();

    // Early out if we don't need to do anything this frame
    if (!PhysicsJetAsync || !IsLocallyControlled() || !JetMesh)
        return;

    // Cache values from JetMesh once (fewer virtual calls)
    const float MeshMass = JetMesh->CalculateMass();
    const FVector MeshVelocity = JetMesh->GetComponentVelocity();
    const FVector Forward = JetMesh->GetForwardVector();
    const FVector Up = JetMesh->GetUpVector();
    const FVector Right = JetMesh->GetRightVector();

    // Produce input to physics thread (single retrieval)
    if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        // Player inputs
        AsyncInput->Throttle = Throttle;
        AsyncInput->YawInput = YawInput;
        AsyncInput->RollInput = RollInput;
        AsyncInput->PitchInput = PitchInput;

        // Tunable parameters (linking player->physics)
        AsyncInput->ThrustPower = ThrustPower;
        AsyncInput->MaxLiftForce = MaxLiftForce;
        AsyncInput->YawIntensity = YawStrength;
        AsyncInput->RollIntensity = RollStrength;
        AsyncInput->PitchIntensity = PitchStrength;

        // Core physics state
        AsyncInput->ShouldRunPhysics = bIsEngineOn;
        AsyncInput->Mass = MeshMass;
        AsyncInput->Velocity = MeshVelocity;
        AsyncInput->AngularVelocity = JetMesh->GetPhysicsAngularVelocityInRadians();
        AsyncInput->InertiaTensor = JetMesh->GetInertiaTensor();
        AsyncInput->ForwardVector = Forward;
        AsyncInput->UpVector = Up;
        AsyncInput->RightVector = Right;

        // Flap-dependent coefficients (compute once)
        const FFlapSetting& Current = (FlapMode == EFlapMode::FlapRetracted)
            ? FlapsEffectsOnJet.RetractedFlaps
            : (FlapMode == EFlapMode::FlapExtended)
            ? FlapsEffectsOnJet.ExtandedFlaps
            : FlapsEffectsOnJet.Custom;

        const float FlapAlpha = (FlapMode == EFlapMode::FlapCustom) ? CustomFlap : 1.f;

        AsyncInput->LiftCurve = Current.LiftProperties.LiftCurve;
        AsyncInput->LiftMultiplier = Current.LiftProperties.LiftMultiplier * FlapAlpha;
        AsyncInput->MinDragCoefficient = Current.DragProperties.MinDragCoefficient * FlapAlpha;
        AsyncInput->MaxDragCoefficient = Current.DragProperties.MaxDragCoefficient * FlapAlpha;
    }

    //GET PHYSICS THREAD DATA - FOR DEBUGING
    auto AsyncOutput = PhysicsJetAsync->PopOutputData_External();
    if (AsyncOutput)
    {
        AOA = AsyncOutput->AOA;
        AppliedLift = AsyncOutput->AppliedLift;
    }
}


void AJetMovementCore::ApplyJetPhysics()
{
    bIsFlying = IsJetFlying();
    Speed = JetMesh->GetComponentVelocity().Size();
    
    ApplyThrustForce(Throttle);
    AOA = GetAngleOfAttack();
    ApplyLiftForce();
    ApplyDragForce();
    
}

float AJetMovementCore::CalculateThrustForce(float Acceleration)
{
    if (!JetMesh) return 0.0f;
    return JetMesh->GetMass() * Acceleration * 100.0f;
}

void AJetMovementCore::ApplyThrustForce(float ThrottleInput)
{
    if (!JetMesh) return;

    FVector ForceVector = JetMesh->GetForwardVector() * CalculateThrustForce(ThrustPower) * ThrottleInput;

    FVector ForceLocation = JetMesh->GetSkeletalCenterOfMass();

    JetMesh->AddForceAtLocation(ForceVector, ForceLocation, FName(JetBodyBone));
}

float AJetMovementCore::GetAngleOfAttack()
{
    if (!JetMesh) return 0.0f;

    FVector Vel = JetMesh->GetComponentVelocity();

    if (Vel.SizeSquared() < 1.0f) return 0.0f;

    FVector Vn = Vel.GetSafeNormal();
    FVector Fwd = JetMesh->GetForwardVector();
    FVector Up = JetMesh->GetUpVector();
    FVector Right = JetMesh->GetRightVector();

    float Dot = FVector::DotProduct(Fwd, Vn);
    float AngleDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Dot, -1.0f, 1.0f)));

    float UpDot = FVector::DotProduct(Vn, Up);

    float Sign = (UpDot < 0.0f) ? 1.0f : -1.0f;

    return AngleDeg * Sign;
}

float AJetMovementCore::CalculateLiftForce(UCurveFloat* Curve)
{
    if (!Curve)
    {
        PrintError("Cannot Calculate Lift Cuz Curve is null!");
        return 0.0f;
    }

    float PoweredSpeed = FMath::Pow(Speed, 2.0f);

    float LiftMultiplier = (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps.LiftProperties.LiftMultiplier :
                           (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps.LiftProperties.LiftMultiplier :
                           FlapsEffectsOnJet.Custom.LiftProperties.LiftMultiplier * CustomFlap;

    float CalculatedVal = (PoweredSpeed / 100.0f) * LiftMultiplier;

    float ClampedVal = FMath::Clamp(CalculatedVal, 0.0f, MaxLiftForce);

    float CurveVal = Curve->GetFloatValue(AOA) * ClampedVal;

    return CurveVal;
}

void AJetMovementCore::ApplyLiftForce()
{
    if (!JetMesh) return;

    UCurveFloat* LiftCurve = (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps.LiftProperties.LiftCurve :
                             (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps.LiftProperties.LiftCurve :
                             FlapsEffectsOnJet.Custom.LiftProperties.LiftCurve;

    float LiftForceResult = CalculateLiftForce(LiftCurve);
    AppliedLift = LiftForceResult; // for test n debug shit

    FVector ForceVector = JetMesh->GetUpVector() * LiftForceResult;
    FVector ForceLocation = JetMesh->GetSkeletalCenterOfMass();
    JetMesh->AddForceAtLocation(ForceVector, ForceLocation, FName(JetBodyBone));
}

void AJetMovementCore::ApplyDragForce()
{
    if (!JetMesh) return;

    FVector VelocitySpeed = JetMesh->GetComponentVelocity() * -1 * FMath::Pow(Speed / 100.0f, 2.0f);

    const FDragSettings& Drag =
        (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps.DragProperties :
        (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps.DragProperties :
        FlapsEffectsOnJet.Custom.DragProperties;

    float MinDrag = (FlapMode == EFlapMode::FlapCustom) ? Drag.MinDragCoefficient * CustomFlap : Drag.MinDragCoefficient;
    float MaxDrag = (FlapMode == EFlapMode::FlapCustom) ? Drag.MaxDragCoefficient * CustomFlap : Drag.MaxDragCoefficient;

    float CurrentDragCoeff = FMath::Lerp(MinDrag, MaxDrag, Throttle);

    FVector ForceVector = VelocitySpeed * CurrentDragCoeff;

    FVector ForceLocation = JetMesh->GetSkeletalCenterOfMass();

    JetMesh->AddForceAtLocation(ForceVector, ForceLocation, FName(JetBodyBone));
}   

void FPhysicsJetAsync::OnPostInitialize_Internal()
{
    if (PhysicsObject)
    {
        Chaos::FWritePhysicsObjectInterface_Internal Interface = Chaos::FPhysicsObjectInternalInterface::GetWrite();
        if (Chaos::FPBDRigidParticleHandle* Particle = Interface.GetRigidParticle(PhysicsObject))
        {
            //3mro zamel boh yn3ss hh
            Particle->SetSleepType(Chaos::ESleepType::NeverSleep);
        }
    }
}

void FPhysicsJetAsync::OnPreSimulate_Internal(){ 

   const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();
   FJetAsyncOutput& AsyncOutput = GetProducerOutputData_Internal();
    if (!AsyncInput || !PhysicsObject)
        return;

    Chaos::FWritePhysicsObjectInterface_Internal Interface = Chaos::FPhysicsObjectInternalInterface::GetWrite();
    Chaos::FPBDRigidParticleHandle* Particle = Interface.GetRigidParticle(PhysicsObject);
    if (!Particle) return;

    // --------  GATHER VALUES FROM GAME THREAD TO PHYSICS THREAD  -------- \\

    //GET INPUT FROM GAME THREAD - USED LOCALLY HERE
    const float ThrottleInput = AsyncInput->Throttle;
    const float YawInput = AsyncInput->YawInput;
    const float RollInput = AsyncInput->RollInput;
    const float PitchInput = AsyncInput->PitchInput;
    //LIFT & DRAG INFORMATIONS - SENT TO PHYSICS THREAD VARS
    const UCurveFloat* CurrentLiftCurve = AsyncInput->LiftCurve;
    const float CurrentLiftMultiplier = AsyncInput->LiftMultiplier;
    const float MaxLiftForce = AsyncInput->MaxLiftForce;
    //DRAG INFORMATIONS - CALCULATED & READY FROM GAME THREAD
    const float MaxDragCoefficient = AsyncInput->MaxDragCoefficient;
    const float MinDragCoefficient = AsyncInput->MinDragCoefficient;

    //GET VECTORS & VELOCITY FROM GAME THREAD - SENT TO PHYSICS THREAD VARS
    const FVector JetVelocity = AsyncInput->Velocity;
    const FVector JetForwardVector = AsyncInput->ForwardVector;
    const FVector JetRightVector = AsyncInput->RightVector;
    const FVector JetUpVector = AsyncInput->UpVector;
    const float Speed = JetVelocity.Size();
    const float ThrustPower = AsyncInput->ThrustPower;
    const float Mass = AsyncInput->Mass;

    if (AsyncInput->ShouldRunPhysics)
    {
        //APPLYING THRUST FORCE 
        FVector ThrustForce = JetForwardVector * CalculateThrust_Internal(ThrustPower, Mass) * ThrottleInput;
        Particle->AddForce(Chaos::FVec3(ThrustForce));

        //CALCULATE AOA & APPLY LIFT USING IT
        const float AOA = CalculateAOA_Internal(JetVelocity, JetForwardVector, JetUpVector);
        AsyncOutput.AOA = AOA; // WILL BE SENT TO GAME THREAD
        float LiftForceResult = CalculateLift_Internal(MaxLiftForce, Speed, CurrentLiftMultiplier, CurrentLiftCurve, AOA);
        AsyncOutput.AppliedLift = LiftForceResult; // WILL BE SENT TO GAME THREAD
        FVector LiftForce = JetUpVector * LiftForceResult;
        Particle->AddForce(Chaos::FVec3(LiftForce));

        //APPLY DRAG FORCE
        FVector VelocitySpeed = JetVelocity * -1 * FMath::Pow(Speed / 100.0f, 2.0f);
        float CurrentDragCoeff = FMath::Lerp(MinDragCoefficient, MaxDragCoefficient, ThrottleInput);
        FVector DragForce = VelocitySpeed * CurrentDragCoeff;
        Particle->AddForce(Chaos::FVec3(DragForce));
    }

    // APPLY TORQUE AFTER CALCULATION - TORQUE IS ROTATORS LIKE ROLL, PITCH, YAW
    if (AsyncInput->ShouldRunPhysics){

        const FVector TorqueForce = CalculateTorques_Internal(Particle->R(), Particle->I(), PitchInput, RollInput, YawInput);
        
        if (!TorqueForce.IsZero()) {

            Particle->AddTorque(Chaos::FVec3(TorqueForce));
        }
    }

    //SENDING DATA BACK IS DONE IN RUNTIME OF FORCES APPLICATION - NOTE FOR ME SINCE IT WAS HERE BEFORE !
}

float FPhysicsJetAsync::CalculateThrust_Internal(float ThrustPower, float Mass) {
    return Mass * ThrustPower * 100.0f;
}

float FPhysicsJetAsync::CalculateAOA_Internal(FVector Velocity, FVector ForwardVector, FVector UpVector){

    if (Velocity.SizeSquared() < 1.0f) return 0.0f;

    FVector Vn = Velocity.GetSafeNormal();

    float Dot = FVector::DotProduct(ForwardVector, Vn);
    float AngleDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Dot, -1.0f, 1.0f)));

    float UpDot = FVector::DotProduct(Vn, UpVector);

    float Sign = (UpDot < 0.0f) ? 1.0f : -1.0f;

    return AngleDeg * Sign;
}

float FPhysicsJetAsync::CalculateLift_Internal(float MaxLiftForce, float Speed, float LiftMultiplier,const UCurveFloat* LiftCurve,float AOA) {

    float PoweredSpeed = FMath::Pow(Speed, 2.0f);

    float CalculatedVal = (PoweredSpeed / 100.0f) * LiftMultiplier;

    float ClampedVal = FMath::Clamp(CalculatedVal, 0.0f, MaxLiftForce);

    float CurveVal = LiftCurve->GetFloatValue(AOA) * ClampedVal;

    return CurveVal;
}

FVector FPhysicsJetAsync::CalculateTorques_Internal(FQuat R, Chaos::FVec3 I, float Pitch, float Roll, float Yaw)
{
    const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();

    const float FinalRoll = FMath::Clamp(Roll, -1.f, 1.f) * AsyncInput->RollIntensity * I.X;
    const float FinalPitch = FMath::Clamp(Pitch, -1.f, 1.f) * AsyncInput->PitchIntensity * I.Y;
    const float FinalYaw = FMath::Clamp(Yaw, -1.f, 1.f) * AsyncInput->YawIntensity * I.Z;

    return (R.GetAxisX() * FinalRoll) + (R.GetAxisY() * FinalPitch) + (R.GetAxisZ() * FinalYaw);
}