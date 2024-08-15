#include "AircraftComponent.h"
#include "AircraftAnimationInstance.h"
#include "PBDRigidsSolver.h"

#if WITH_CHAOS_VEHICLE
#include "RetractedWheel.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ChaosVehicleWheel.h"
#endif

namespace {

    float ConvertJetInputToAnimationRate(float Input)
    {
        return FMath::GetMappedRangeValueClamped(FVector2D(-1.0f, 1.0f), FVector2D(0.0f, 1.0f), Input);
    }

    float ResolveJetAnimationRate(float CurrentRate, float TargetRate, const FJetAnimResponseConfig& ResponseConfig, float DeltaSeconds)
    {
        switch (ResponseConfig.ResponseMode)
        {
        case EJetAnimResponseMode::Instant:
            return TargetRate;

        case EJetAnimResponseMode::FastResponse:
            return FMath::FInterpConstantTo(CurrentRate, TargetRate, DeltaSeconds, ResponseConfig.ResponseSpeed);

        case EJetAnimResponseMode::Smooth:
        default:
            return FMath::FInterpTo(CurrentRate, TargetRate, DeltaSeconds, ResponseConfig.ResponseSpeed);
        }
    }
}

UAircraftFlightComponent::UAircraftFlightComponent()
{
    SyncChaosVehicleSetup();
}

void UAircraftFlightComponent::SyncChaosVehicleSetup()
{
    Mass = AircraftMass;
    bEnableCenterOfMassOverride = bOverrideCOM;
    CenterOfMassOverride = CenterOfMass;
    InertiaTensorScale = InertiaScale;
}

void UAircraftFlightComponent::OnCreatePhysicsState()
{
    SyncChaosVehicleSetup();
    Super::OnCreatePhysicsState();
}

void UAircraftFlightComponent::OnDestroyPhysicsState()
{
    Super::OnDestroyPhysicsState();
}

void UAircraftFlightComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
}

void UAircraftFlightComponent::AsyncPhysicsTickComponent(float DeltaTime, float SimTime)
{
}

void UAircraftFlightComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
}

void UAircraftFlightComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
}

#if WITH_EDITOR
void UAircraftFlightComponent::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
    Super::PostEditChangeProperty(PropertyChangedEvent);
    SyncChaosVehicleSetup();
}
#endif


AAircraftPawn::AAircraftPawn() {

    /* SETUP SKELETAL MESH OF AIRCRAFT JET */
    Mesh = CreateDefaultSubobject<USkeletalMeshComponent>("Aircraft Mesh");
    Mesh->SetCollisionProfileName(UCollisionProfile::Vehicle_ProfileName);
    Mesh->BodyInstance.bSimulatePhysics = false;
    Mesh->BodyInstance.bNotifyRigidBodyCollision = true;
    Mesh->BodyInstance.bUseCCD = true;
    Mesh->SetGenerateOverlapEvents(true);
    Mesh->SetCanEverAffectNavigation(false);
    RootComponent = Mesh;
    Mesh->SetAnimInstanceClass(UFixedWingAnimationInstance::StaticClass());
    
#if WITH_CHAOS_VEHICLE
    /* SETUP JET AIRCRAFT CONFIG COMPONENT (CHAOS WHEELED VEHICLE INCLUDED)*/
    JetAircraftConfigComponent = CreateDefaultSubobject<UAircraftFlightComponent>(TEXT("Aircraft Configuration"));
    JetAircraftConfigComponent->SetIsReplicated(true);
    JetAircraftConfigComponent->UpdatedComponent = Mesh;

    /* SET DEFAULT CHAOS CONFIGURATION VALUES */
    JetAircraftConfigComponent->bReverseAsBrake = false;
    JetAircraftConfigComponent->bThrottleAsBrake = false;

    /* DISABLE CHAOS AERODYNAMICS (HANDLED BY JET FLIGHT PLUGIN) */
    JetAircraftConfigComponent->DragCoefficient = 0.0f;
    JetAircraftConfigComponent->DownforceCoefficient = 0.0f;

    /* DISABLE SLEEP (KEEP PHYSICS ACTIVE AT ALL TIMES) */
    JetAircraftConfigComponent->SleepThreshold = 0.0f;
    JetAircraftConfigComponent->SleepSlopeLimit = 0.0f;

    /* DISABLE MECHANICAL SIMULATION (NOT NEEDED FOR JET AIRCRAFT) */
    JetAircraftConfigComponent->bMechanicalSimEnabled = false;
    JetAircraftConfigComponent->TorqueControl.Enabled = false;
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

void AAircraftPawn::PostInitializeComponents()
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
    /* Cache base wheel classes for wheels swap after gear up*/
    if (JetAircraftConfigComponent) {
        BaseWheelClasses.Empty();
        for (const FChaosWheelSetup& Setup : JetAircraftConfigComponent->WheelSetups)
        {
            BaseWheelClasses.Add(Setup.WheelClass);
        }
    } else { PrintError("JetAircraftConfigComponent Is Not Valid !"); return; }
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
    SetFlightConfiguration(JetAircraftConfigComponent->FlightConfiguration, true);

}


void AAircraftPawn::BeginPlay()
{
    Super::BeginPlay();

    /* Get and cache Jet Animation Instance reference */
    JetAnimationInstance = Mesh ? Cast<UFixedWingAnimationInstance>(Mesh->GetAnimInstance()) : nullptr;
    if (!JetAnimationInstance) { PrintError("Failed to get Jet Animation Instance. Check your mesh and AnimBP setup.");}

#if WITH_CHAOS_VEHICLE
    /* Apply Brake When Engine Is Off & User Want brake On When Engine Off */
    const float BrakeValue = (JetAircraftConfigComponent->bBrakeOnEngineOff && !PlayerInput.bEngineToggleInput) ? 1.0f : 0.0f;
    GetVehicleMovementComponent()->SetBrakeInput(BrakeValue);
#endif

    if (!PhysicsJetAsync) { PrintError("PhysicsJetAsync is null at BeginPlay!"); }
    
}


void AAircraftPawn::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    HandleJetAnimation(DeltaTime);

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

void AAircraftPawn::HandleJetAnimation(float DeltaSeconds)
{
    UAircraftFlightComponent* VehicleConfig = JetAircraftConfigComponent.Get();
    if (!VehicleConfig) return;
    if (!VehicleConfig->bSendAnimationRatesToInstance) return;
    if (!VehicleConfig->bEnableJetAnimationConfiguration) return;

    UJetAnimConfig* AnimConfig = VehicleConfig->AnimationConfiguration.Get();
    if (!AnimConfig) return;
    if (!JetAnimationInstance) return;

    const FJetAnimRates CurrentRates = GetJetCurrentAnimationRates();
    FJetAnimRates UpdatedRates = AnimationRates;

    UpdatedRates.PitchRate = ResolveJetAnimationRate(
        CurrentRates.PitchRate,
        ConvertJetInputToAnimationRate(PlayerInput.PitchInput),
        AnimConfig->PitchResponse,
        DeltaSeconds);

    UpdatedRates.RollRate = ResolveJetAnimationRate(
        CurrentRates.RollRate,
        ConvertJetInputToAnimationRate(PlayerInput.RollInput),
        AnimConfig->RollResponse,
        DeltaSeconds);

    UpdatedRates.YawRate = ResolveJetAnimationRate(
        CurrentRates.YawRate,
        ConvertJetInputToAnimationRate(PlayerInput.YawInput),
        AnimConfig->YawResponse,
        DeltaSeconds);

    AnimationRates = UpdatedRates;
}


void AAircraftPawn::EnableFlightWheels(bool bEnable) {
#if WITH_CHAOS_VEHICLE
    auto* VMC = GetVehicleMovementComponent();
    if (!VMC || BaseWheelClasses.Num() != VMC->WheelSetups.Num()) return;

    /* Swap wheel classes using cached original classes */
    for (int32 i = 0; i < VMC->WheelSetups.Num(); i++)
    {
        VMC->WheelSetups[i].WheelClass = bEnable ? (TSubclassOf<UChaosVehicleWheel>)URetractedWheel::StaticClass() : BaseWheelClasses[i];
    }

    RecreateJetPhysics();
#endif
}



void AAircraftPawn::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    if (PhysicsJetAsync)
    {
        if (UWorld* World = GetWorld())
        {
            if (FPhysScene* PhysScene = World->GetPhysicsScene())
            {
                if (auto* Solver = PhysScene->GetSolver())
                {
                    Solver->UnregisterAndFreeSimCallbackObject_External(PhysicsJetAsync);
                }
            }
        }
        PhysicsJetAsync = nullptr;
    }

    Super::EndPlay(EndPlayReason);
}
