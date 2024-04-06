#include "JetAircraftPawn.h"
#include "JetAnimationInstance.h"
#include "PBDRigidsSolver.h"

#if WITH_CHAOS_VEHICLE
#include "FlightWheel.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ChaosVehicleWheel.h"
#endif


AJetAircraftPawn::AJetAircraftPawn() {

    /* SETUP SKELETAL MESH OF AIRCRAFT JET */
    Mesh = CreateDefaultSubobject<USkeletalMeshComponent>("Aircraft Mesh");
    Mesh->SetCollisionProfileName(UCollisionProfile::Vehicle_ProfileName);
    Mesh->BodyInstance.bSimulatePhysics = false;
    Mesh->BodyInstance.bNotifyRigidBodyCollision = true;
    Mesh->BodyInstance.bUseCCD = true;
    Mesh->SetGenerateOverlapEvents(true);
    Mesh->SetCanEverAffectNavigation(false);
    RootComponent = Mesh;
    Mesh->SetAnimInstanceClass(UJetAnimationInstance::StaticClass());
    
#if WITH_CHAOS_VEHICLE
    /* SETUP CHAOS WHEELED VEHICLE */
    VehicleMovementComponent = CreateDefaultSubobject<UChaosWheeledVehicleMovementComponent>(TEXT("VehicleMovementComponent"));
    VehicleMovementComponent->SetIsReplicated(true);
    VehicleMovementComponent->UpdatedComponent = Mesh;
#endif

    

    /* PHYSICS PROPERTIES SETUP */
    bAsyncPhysicsTickEnabled = true;
    PrimaryActorTick.bCanEverTick = true;
    Mesh->SetSimulatePhysics(true);
    Mesh->SetEnableGravity(false);
    Mesh->SetIsReplicated(false);
    Mesh->SetAngularDamping(0.0f);
    Mesh->SetLinearDamping(0.0f);


    /* REPLICATION PROPERTIES */
    bReplicates = true;
    SetReplicateMovement(false);
    bAlwaysRelevant = true;
    SetNetUpdateFrequency(150);
    SetMinNetUpdateFrequency(100);
    NetPriority = 300.f;
    SetPhysicsReplicationMode(EPhysicsReplicationMode::Default);

}

void AJetAircraftPawn::PostInitializeComponents()
{
    Super::PostInitializeComponents();

    /* Get Required constante variables */
    const UWorld* World = GetWorld();
    if (!World) { PrintError("Invalid World context."); return; }
    if (!Mesh) { PrintError("Aircraft Mesh component is null."); return; }
    const FPhysScene* PhysScene = World->GetPhysicsScene();
    if (!PhysScene) { PrintError("Failed to get Physics Scene."); return; }
    Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver();
    if (!Solver) { PrintError("Chaos Physics Solver is null."); return; }

#if WITH_CHAOS_VEHICLE
    /* Apply Wheels Configuration & Recreate Physics */
    if (VehicleMovementComponent) {
        VehicleMovementComponent->WheelSetups = WheelsConfiguration;
        VehicleMovementComponent->RecreatePhysicsState();
    } else { PrintError("VehicleMovementComponent Is Not Valid !"); return; }
#endif

    /* Register the physics callback */
    PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();
    if (!PhysicsJetAsync)
    {
        PrintError(TEXT("Failed to register flight physics callback. Physics simulation will NOT run !"));
        return;
    }

    /* Bind PhysicsObject so OnPostInitialize_Internal can acquire the particle */
    PhysicsJetAsync->PhysicsObject = Mesh->GetPhysicsObjectByName(NAME_None);
    if (!PhysicsJetAsync->PhysicsObject)
    {
        PrintError(TEXT("No PhysicsObject found on JetMesh. Ensure 'Simulate Physics' is enabled in its Body Instance."));
    }

    /* Load & send initial flight configuration to physics thread */
    SetFlightConfiguration(FlightConfiguration, true);

}


void AJetAircraftPawn::BeginPlay()
{
    Super::BeginPlay();

    /* Get and cache Jet Animation Instance reference */
    JetAnimationInstance = Mesh ? Cast<UJetAnimationInstance>(Mesh->GetAnimInstance()) : nullptr;
    if (!JetAnimationInstance) { PrintError("Failed to get Jet Animation Instance. Check your mesh and AnimBP setup.");}

#if WITH_CHAOS_VEHICLE
    /* Apply Brake When Engine Is Off & User Want brake On When Engine Off */
    const float BrakeValue = (bBrakeOnEngineOff && !PlayerInput.bEngineToggleInput) ? 1.0f : 0.0f;
    GetVehicleMovementComponent()->SetBrakeInput(BrakeValue);
#endif
    
}


void AJetAircraftPawn::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);


    DrawJetDebugUI();

/*  
    if (FlightJetRepMode == EJetNetSimMode::ServerAuthoritative) {

        if (HasAuthority()) {

            ReplicationState = GetSimulatedJetState();
        }
        else ApplySimulatedJetState(DeltaTime, ReplicationState);

    }

    else if (FlightJetRepMode == EJetNetSimMode::ClientAuthoritative) {

        if (HasAuthority()) {

            ApplySimulatedJetState(DeltaTime, ReplicationState);

        }

        else ReplicationState = GetSimulatedJetState();

    }

    else return;
*/      
}


void AJetAircraftPawn::EnableFlightWheels(bool bEnable) {
#if WITH_CHAOS_VEHICLE
    if (!GetVehicleMovementComponent()) return;

    const int32 NumSetups = GetVehicleMovementComponent()->WheelSetups.Num();
    if (WheelsConfiguration.Num() != NumSetups) return;

    /* Swap wheel classes */
    for (int32 i = 0; i < NumSetups; i++)
    {
        GetVehicleMovementComponent()->WheelSetups[i].WheelClass =
            bEnable ? (TSubclassOf<UChaosVehicleWheel>)UFlightWheel::StaticClass() : WheelsConfiguration[i].WheelClass;
    }

    RecreateJetPhysics();
#endif
}



void AJetAircraftPawn::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    if (PhysicsJetAsync)
    {
        const UWorld* World = GetWorld();
        FPhysScene* PhysScene = World ? World->GetPhysicsScene() : nullptr;
        auto* Solver = PhysScene ? PhysScene->GetSolver() : nullptr;

        if (Solver)
        {
            Solver->UnregisterAndFreeSimCallbackObject_External(PhysicsJetAsync);
        }

        PhysicsJetAsync = nullptr;
    }

    Super::EndPlay(EndPlayReason);
}