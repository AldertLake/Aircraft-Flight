#include "JetMovementCore.h"
//#include "PhysicsEngine/BodyInstance.h"
#include "JetAnimationInstance.h"
#include "FlightWheel.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ChaosVehicleWheel.h"
//#include "Kismet/KismetMathLibrary.h"
//#include "Math/RotationMatrix.h"
//#include "Chaos/SimCallbackObject.h"
//#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
//#include "Chaos/PhysicsObjectInternalInterface.h"

AJetMovementCore::AJetMovementCore()
{

    bAsyncPhysicsTickEnabled = true;
    PrimaryActorTick.bCanEverTick = true;

    bReplicates = true;
    SetReplicateMovement(false);
    JetMesh = GetMesh();
    bAlwaysRelevant = true;
    SetNetUpdateFrequency(150);
    SetMinNetUpdateFrequency(100);
    NetPriority = 300.f;
    SetPhysicsReplicationMode(EPhysicsReplicationMode::Default);


    FlapsState.Mode = EFlapMode::FlapRetracted;
    FlapsState.Level = 0.f;


    if (JetMesh) {
        JetMesh->SetSimulatePhysics(true);
        JetMesh->SetEnableGravity(true);
        JetMesh->SetIsReplicated(false);
        JetMesh->SetAngularDamping(1.5f);
        JetMesh->SetLinearDamping(0.02f);
    }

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

    // For non-authority non-owning proxies, don't run Chaos locally when replication is active.
    // Visuals will follow replicated state to avoid physics/teleport jitter.
    if (bFlightJetReplication && JetMesh && !HasAuthority() && !IsLocallyControlled())
    {
        JetMesh->SetSimulatePhysics(false);
    }

    //Get Refference To Animation Instacne 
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

    //Match Flaps Level With Default Flap Mode.
    switch (FlapsState.Mode)
    {
    case EFlapMode::FlapRetracted:
        FlapsState.Level = 0.0f;
        break;

    case EFlapMode::FlapExtended:
        FlapsState.Level = 1.0f;
        break;

    default:
        FlapsState.Level = 0.0f;
        break;
    }

    /* Apply Brake When Engine Is Off & User Want brake On When Engine Off */
    const float BrakeValue = (bBrakeOnEngineOff && !bIsEngineOn) ? 1.0f : 0.0f;
    GetVehicleMovementComponent()->SetBrakeInput(BrakeValue);

    if (JetMesh)
    {
        ReplicationState.Location = JetMesh->GetComponentLocation();
        ReplicationState.Rotation = JetMesh->GetComponentRotation();
        ReplicationState.LinearVelocity = JetMesh->GetPhysicsLinearVelocity();
        ReplicationState.AngularVelocity = JetMesh->GetPhysicsAngularVelocityInDegrees();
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

    if (!JetMesh) return;

    if (bInterpolateThrottle)
    {
        Throttle = FMath::FInterpConstantTo(Throttle, TargetThrottle, DeltaTime, ThrottleInterpolationSpeed);
    }
    else
    {
        Throttle = TargetThrottle;
    }

    auto AssignRotationInput = [&](float& Out, bool bAffected, float In)
        {
            Out = (bRotationFactorEnabled && bAffected) ? ApplyRotationFactor(In) : In;
        };

    AssignRotationInput(PlayerInput.PitchInput, AffectedRotations.AffectPitch, PitchInput);
    AssignRotationInput(PlayerInput.RollInput, AffectedRotations.AffectRoll, RollInput);
    AssignRotationInput(PlayerInput.YawInput, AffectedRotations.AffectYaw, YawInput);


    PlayerInput.ThrottleInput = Throttle;
    PlayerInput.AirBrakeInput = AirBrakeInput;

    DrawJetDebugUI();
}

void AJetMovementCore::EnableFlightWheels(bool bEnable)
{
    if (!ChaosWheeledVehicleComponent) return;

    UPrimitiveComponent* PrimComp = ChaosWheeledVehicleComponent->UpdatedPrimitive;
    FVector SavedLinearVel = FVector::ZeroVector;
    FVector SavedAngularVel = FVector::ZeroVector;

    if (PrimComp)
    {
        SavedLinearVel = PrimComp->GetPhysicsLinearVelocity();
        SavedAngularVel = PrimComp->GetPhysicsAngularVelocityInDegrees();
    }

    if (DefaultWheelClasses.Num() != ChaosWheeledVehicleComponent->WheelSetups.Num()) return;

    for (int32 i = 0; i < ChaosWheeledVehicleComponent->WheelSetups.Num(); i++)
    {
        ChaosWheeledVehicleComponent->WheelSetups[i].WheelClass = bEnable ? UFlightWheel::StaticClass() : DefaultWheelClasses[i].Get();
    }

    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->PhysicsObject = nullptr;
    }

    ChaosWheeledVehicleComponent->RecreatePhysicsState();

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