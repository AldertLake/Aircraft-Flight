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

    if (JetMesh)
    {

        //MaxLiftForce = JetMesh->GetMass() * MaxLiftAcceleration * 100.0f;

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


    // INTERPOLATE THE THROTTLE IF ENABLED BY USER
    if (bInterpolateThrottle && IsLocallyControlled()) {

        Throttle = FMath::FInterpTo(Throttle, TargetThrottle, DeltaTime, ThrottleInterpolationSpeed);
    }

    //UPDATE THIS FOR THE ANIMATION INSTANCE TO READ IT 
    if (IsLocallyControlled()) {

        bIsFlying = IsJetFlying();
    }
    
    //TRANSFER REQUIRED VALUES TO PHYSICS THREAD FROM GAME THREAD
    if (!PhysicsJetAsync || !IsLocallyControlled() || !JetMesh) return;

    // Produce input to physics thread (single retrieval)
    if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        // Player inputs
        AsyncInput->ThrottleInput = Throttle;
        AsyncInput->YawInput = YawInput;
        AsyncInput->RollInput = RollInput;
        AsyncInput->PitchInput = PitchInput;
        AsyncInput->DampingFactor = DampingFactor;

        // Jet Constantes
        AsyncInput->ThrustPower = ThrustPower;
        AsyncInput->MaxLiftAcceleration = MaxLiftAcceleration;
        AsyncInput->YawIntensity = YawStrength;
        AsyncInput->RollIntensity = RollStrength;
        AsyncInput->PitchIntensity = PitchStrength;
        AsyncInput->ShouldRunPhysics = bIsEngineOn;
        const FFlapSetting& Current = (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps : (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps : FlapsEffectsOnJet.Custom;
        const float FlapAlpha = (FlapMode == EFlapMode::FlapCustom) ? CustomFlap : 1.0f;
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
    const float ThrottleInput = AsyncInput->ThrottleInput;
    const float YawInput = AsyncInput->YawInput;
    const float RollInput = AsyncInput->RollInput;
    const float PitchInput = AsyncInput->PitchInput;
    const float DampingFactor = AsyncInput->DampingFactor;

    //LIFT & DRAG & THRUST INFORMATIONS - SENT TO PHYSICS THREAD VARS
    const UCurveFloat* CurrentLiftCurve = AsyncInput->LiftCurve;
    const float CurrentLiftMultiplier = AsyncInput->LiftMultiplier;
    const float MaxDragCoefficient = AsyncInput->MaxDragCoefficient;
    const float MinDragCoefficient = AsyncInput->MinDragCoefficient;
    const float ThrustPower = AsyncInput->ThrustPower;

    //GET VECTORS & VELOCITY & MASS
    const FVector JetVelocity = Particle->GetV();
    const FVector JetForwardVector = Particle->GetR().GetAxisX();
    const FVector JetRightVector = Particle->GetR().GetAxisY();
    const FVector JetUpVector = Particle->GetR().GetAxisZ();
    const float Mass = Particle->M();
    const float Speed = JetVelocity.Size();


    const float MaxLiftForce = Mass * AsyncInput->MaxLiftAcceleration * 100.0f;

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

    // APPLY TORQUE AFTER CALCULATION USING THE CALCULATE TORQUES FUNCTION
    if (AsyncInput->ShouldRunPhysics){

        //PHYSICS VALUES REQUIRED FOR TORQUE FUNCTION
        const FQuat Rotation = Particle->GetR();
        const Chaos::FVec3 InertiaTensor = Particle->I();
        const Chaos::FVec3 AngularVelocity = Particle->GetW();

        const FVector TorqueForce = CalculateTorques_Internal(Rotation, InertiaTensor, AngularVelocity, PitchInput, RollInput, YawInput, DampingFactor);
        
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

FVector FPhysicsJetAsync::CalculateTorques_Internal(FQuat R, Chaos::FVec3 I, Chaos::FVec3 CurrentAngularVel, float Pitch, float Roll, float Yaw, float DF)
{
    const FJetAsyncInput* AsyncInput = GetConsumerInput_Internal();

    Chaos::FVec3 LocalAccel(
        Roll * AsyncInput->RollIntensity,
        Pitch * AsyncInput->PitchIntensity,
        Yaw * AsyncInput->YawIntensity
    );

    Chaos::FVec3 LocalAngularVel = R.UnrotateVector(CurrentAngularVel);
    float DampingFactor = DF;
    LocalAccel -= LocalAngularVel * DampingFactor;

    return R.RotateVector(LocalAccel * I);
}


/////UPDRAGE LOGIC OF FLIGHT


// FUCK CHAOS