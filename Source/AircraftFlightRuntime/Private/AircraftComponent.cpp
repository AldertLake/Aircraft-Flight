#include "AircraftComponent.h"
#include "AircraftAnimationInstance.h"
#include "PBDRigidsSolver.h"
#include "Engine/CollisionProfile.h"

#include "Physics/Experimental/PhysScene_Chaos.h"

// for animaton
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

UAircraftComponent::UAircraftComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
    bAutoActivate = true;
    SetIsReplicatedByDefault(true);

    GearTraceCollisionResponses = FCollisionResponseContainer::GetDefaultResponseContainer();
    GearTraceCollisionResponses.SetResponse(ECollisionChannel::ECC_Vehicle, ECR_Ignore);
    GearTraceCollisionResponses.SetResponse(ECollisionChannel::ECC_WorldDynamic, ECR_Block);
    GearTraceCollisionResponses.SetResponse(ECollisionChannel::ECC_WorldStatic, ECR_Block);

    // CRASH EXPLANATIONS:
    // 1. Do NOT call GetOwner() or GetMesh() inside constructor (CDO is created with null owner -> 0x42 crash).
    // 2. Do NOT call SetAsyncPhysicsTickEnabled(true) here: PhysScene_Chaos asserts check(Component && Component->IsActive()).
    //    We safely activate and enable async physics tick inside OnRegister().
}

void UAircraftComponent::OnRegister()
{
    Super::OnRegister();

    // Ensure component is marked active before enabling async physics tick to satisfy Chaos assertion
    SetActive(true);
    SetAsyncPhysicsTickEnabled(true);
}

// COMPLETED
void UAircraftComponent::SetPhysicsProperties(const FAircraftPhysicsProperties& NewProperties)
{
    PhysicsProperties = NewProperties;
    USkeletalMeshComponent* TargetMesh = GetMesh();
    if (!TargetMesh) return;
    if (FBodyInstance* BI = TargetMesh->GetBodyInstance())
    {
        const float SafeMass = FMath::Max(PhysicsProperties.AircraftMass, 1.0f);
        BI->SetMassOverride(SafeMass, true);
        if (PhysicsProperties.bOverrideCOM)
        {
            BI->COMNudge = PhysicsProperties.CenterOfMass;
        }
        BI->InertiaTensorScale = PhysicsProperties.InertiaScale;
        BI->UpdateMassProperties();
    }
}

// COMPLETED
USkeletalMeshComponent* UAircraftComponent::GetMesh_Implementation() const
{
    // RETURN CACHE IF AVAILABLE
    if (CachedMesh.IsValid())
    {
        return CachedMesh.Get();
    }

	// RESOLVE IF NO CACHE IS AVAILABLE
    if (AActor* Owner = GetOwner())
    {
        if (USkeletalMeshComponent* RootMesh = Cast<USkeletalMeshComponent>(Owner->GetRootComponent()))
        {
            CachedMesh = RootMesh;
            return RootMesh;
        }

        if (USkeletalMeshComponent* FoundMesh = Owner->FindComponentByClass<USkeletalMeshComponent>())
        {
            CachedMesh = FoundMesh;
            return FoundMesh;
        }
    }

    return nullptr;
}

// COMPLETED
void UAircraftComponent::SetFlightConfiguration(UFixedWingFlightConfig* NewConfiguration, bool bPhysicsThread)
{
    FlightConfiguration = NewConfiguration;
    if (!FlightConfiguration) return;

    FJetFlightConfiguration ResolvedConfiguration = FlightConfiguration->FlightConfiguration;
    ResolvedConfiguration.ApplyFlightModelPreset();

    if (!bPhysicsThread || !PhysicsJetAsync) return;

    // 1. Push configuration to the async input buffer
    if (auto* AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        AsyncInput->Configuration = ResolvedConfiguration;
    }

    // 2. Sync Chaos rigid particle inertia and speed limits on the physics thread
    if (UWorld* World = GetWorld())
    {
        if (FPhysScene* PhysScene = World->GetPhysicsScene())
        {
            if (Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver())
            {
                Chaos::FPBDRigidParticleHandle* Particle = PhysicsJetAsync->GetRigidParticle_External();
                Solver->EnqueueCommandImmediate([Particle, ResolvedConfiguration]()
                    {
                        FPhysicsJetAsync::SyncRigidParticleFlightConfiguration(Particle, ResolvedConfiguration);
                    });
            }
        }
    }
}


bool UAircraftComponent::ShouldCreatePhysicsState() const
{
    return true;
}

void UAircraftComponent::OnCreatePhysicsState()
{
    Super::OnCreatePhysicsState();

    // GET MESH IF VALID
    USkeletalMeshComponent* TargetMesh = GetMesh();
    if (!TargetMesh) return;

    // Apply simulation physics flags to the mesh (gravity disabled, zero damping for custom flight physics)
    TargetMesh->bLocalSpaceKinematics = true;
    TargetMesh->SetSimulatePhysics(true);
    TargetMesh->SetEnableGravity(false);
    TargetMesh->SetAngularDamping(0.0f);
    TargetMesh->SetLinearDamping(0.0f);

    // APPLY PHYSICS PROPERTIES
    SetPhysicsProperties(PhysicsProperties);

    // GET CHAOS SOLVER
    UWorld* World = GetWorld();
    if (!World) return;
    FPhysScene* PhysScene = World->GetPhysicsScene();
    if (!PhysScene) return;
    Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver();
    if (!Solver) return;

	// REGISTER FLIGHT PHYSICS CALLBACK
    PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();
    if (!PhysicsJetAsync)
    {
        PrintError(TEXT("Failed to register flight physics callback!")); return; 
    }

    PhysicsJetAsync->World = World;

    PhysicsJetAsync->PhysicsObject = TargetMesh->GetPhysicsObjectByName(NAME_None);
    if (!PhysicsJetAsync->PhysicsObject)
    {
        PrintError(TEXT("No PhysicsObject found on Mesh. Ensure 'Simulate Physics' is checked on the mesh!")); return; 
    }

    // INITIALIZE GEAR SYSTEM IF ENABLED
    if (bEnableGearSystem && GearWheelSetups.Num() > 0)
    {
        PhysicsJetAsync->GearSimulation = MakeUnique<FAircraftGearSimulation>();
        PhysicsJetAsync->GearSimulation->Initialize(GearWheelSetups, TargetMesh, &GearTraceCollisionResponses);
        PhysicsJetAsync->GearSimulation->FixupSkeletalMesh(TargetMesh);
    }

	// APPLY DEFAULT FLIGHT CONFIGURATION
    SetFlightConfiguration(FlightConfiguration);

    // Bind to skeletal mesh physics created delegate so FixupSkeletalMesh is reapplied if physics state is recreated (matches Epic ChaosWheeledVehicleMovementComponent line 1337)
    if (!MeshOnPhysicsStateChangeHandle.IsValid())
    {
        MeshOnPhysicsStateChangeHandle = TargetMesh->RegisterOnPhysicsCreatedDelegate(
            FOnSkelMeshPhysicsCreated::CreateUObject(this, &UAircraftComponent::OnMeshPhysicsCreated));
    }

	PrintError(TEXT("Physics Initialized Successfully")); // to remove later
}


void UAircraftComponent::OnDestroyPhysicsState()
{
    SetAsyncPhysicsTickEnabled(false);

    if (MeshOnPhysicsStateChangeHandle.IsValid())
    {
        if (USkeletalMeshComponent* TargetMesh = GetMesh())
        {
            TargetMesh->UnregisterOnPhysicsCreatedDelegate(MeshOnPhysicsStateChangeHandle);
        }
        MeshOnPhysicsStateChangeHandle.Reset();
    }

	// UNREGISTER CALLBACK FROM CHAOS SOLVER
    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->GearSimulation.Reset();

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

    Super::OnDestroyPhysicsState();
}

void UAircraftComponent::OnMeshPhysicsCreated()
{
    USkeletalMeshComponent* TargetMesh = GetMesh();
    if (!TargetMesh) return;

    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->PhysicsObject = TargetMesh->GetPhysicsObjectByName(NAME_None);

        if (bEnableGearSystem && PhysicsJetAsync->GearSimulation)
        {
            PhysicsJetAsync->GearSimulation->FixupSkeletalMesh(TargetMesh);
        }
    }
}

void UAircraftComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
}

void UAircraftComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    Super::EndPlay(EndPlayReason);
}


AAircraftPawn::AAircraftPawn()
{
    PrimaryActorTick.bCanEverTick = true;
    AircraftMesh = CreateDefaultSubobject<USkeletalMeshComponent>(TEXT("AircraftMesh"));
    SetRootComponent(AircraftMesh);
    AircraftMesh->SetCollisionProfileName(UCollisionProfile::Vehicle_ProfileName);
    AircraftMesh->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    AircraftMesh->bLocalSpaceKinematics = true;
    AircraftMesh->SetSimulatePhysics(true);

    FlightMovementComponent = CreateDefaultSubobject<UAircraftComponent>(TEXT("FlightMovementComponent"));

    if (FlightMovementComponent && AircraftMesh)
    {
        FlightMovementComponent->SetMesh(AircraftMesh);

        AircraftMesh->bLocalSpaceKinematics = true;
        AircraftMesh->SetSimulatePhysics(true);
        AircraftMesh->SetEnableGravity(false);
        AircraftMesh->SetAngularDamping(0.0f);
        AircraftMesh->SetLinearDamping(0.0f);
    }

    // ACTOR REPLICATION SETTINGS
    SetReplicateMovement(false);
    bAlwaysRelevant = true;
    SetNetUpdateFrequency(150.0f);
    SetMinNetUpdateFrequency(100.0f);
    NetPriority = 300.0f;
}

void AAircraftPawn::DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos)
{
    Super::DisplayDebug(Canvas, DebugDisplay, YL, YPos);

#if !UE_BUILD_SHIPPING
    if (FlightMovementComponent)
    {
        FlightMovementComponent->DisplayDebug(Canvas, DebugDisplay, YL, YPos);
    }
#endif
}











/*
void AAircraftPawn::BeginPlay()
{
    Super::BeginPlay();

    // Get and cache Jet Animation Instance reference 
    JetAnimationInstance = Mesh ? Cast<UAircraftAnimationInstance>(Mesh->GetAnimInstance()) : nullptr;
    if (!JetAnimationInstance) { PrintError("Failed to get Jet Animation Instance. Check your mesh and AnimBP setup.");}

#if WITH_CHAOS_VEHICLE
    // Apply Brake When Engine Is Off & User Want brake On When Engine Off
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
    
}

void AAircraftPawn::HandleJetAnimation(float DeltaSeconds)
{
    UAircraftComponent* VehicleConfig = JetAircraftConfigComponent.Get();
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

*/

