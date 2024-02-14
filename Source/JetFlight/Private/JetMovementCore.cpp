#include "JetMovementCore.h"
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
    SetNetUpdateFrequency(100);
    SetMinNetUpdateFrequency(50);
    NetPriority = 100.f;
    SetPhysicsReplicationMode(EPhysicsReplicationMode::Default);

    if (JetMesh) {
        JetMesh->SetSimulatePhysics(true);
        JetMesh->SetEnableGravity(true);
        JetMesh->SetIsReplicated(false);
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

    if (!JetMesh) return;

    // --- 1. LOCAL INTERPOLATION (Keep Existing) ---
    if (bInterpolateThrottle)
    {
        Throttle = FMath::FInterpTo(Throttle, TargetThrottle, DeltaTime, ThrottleInterpolationSpeed);
    }
    else
    {
        Throttle = TargetThrottle;
    }

    // APPLY PHYSICS ON SERVER ONLY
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

