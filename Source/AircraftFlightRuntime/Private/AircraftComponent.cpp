#include "AircraftComponent.h"
#include "AircraftAnimationInstance.h"
#include "PBDRigidsSolver.h"
#include "Engine/CollisionProfile.h"
#include "Physics/Experimental/PhysScene_Chaos.h"

namespace
{
    float ConvertAxisInputToRate(float Input)
    {
        return FMath::GetMappedRangeValueClamped(FVector2D(-1.0f, 1.0f), FVector2D(0.0f, 1.0f), Input);
    }

    float ResolveAnimationRate(float CurrentRate, float TargetRate, const FAircraftAnimResponseConfig& ResponseConfig, float DeltaSeconds)
    {
        switch (ResponseConfig.ResponseMode)
        {
        case EAircraftAnimResponseMode::Instant:
            return TargetRate;

        case EAircraftAnimResponseMode::FastResponse:
            return FMath::FInterpConstantTo(CurrentRate, TargetRate, DeltaSeconds, ResponseConfig.ResponseSpeed);

        case EAircraftAnimResponseMode::Smooth:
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
	HandleJetAnimation(DeltaTime);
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
*/


void UAircraftComponent::HandleJetAnimation(float DeltaSeconds)
{
    // ── 1. FLIGHT SURFACES & PROPULSION ANIMATION RATES ─────────────────────
    if (bEnableAircraftAnimation && AnimationConfiguration)
    {
        const UAircraftAnimConfig* AnimConfig = AnimationConfiguration.Get();
        if (AnimConfig)
        {
            // 1. Calculate Target Rates
            const float TargetPitchRate = ConvertAxisInputToRate(PlayerInput.PitchInput);
            const float TargetRollRate = ConvertAxisInputToRate(PlayerInput.RollInput);
            const float TargetYawRate = ConvertAxisInputToRate(PlayerInput.YawInput);

            const float TargetFlapsRate = FMath::Clamp(PlayerInput.FlapInput, 0.0f, 1.0f);
            const float TargetAirbrakeRate = FMath::Clamp(PlayerInput.AirBrakeInput, 0.0f, 1.0f);
            const float TargetBrakeRate = FMath::Clamp(PlayerInput.BrakeInput, 0.0f, 1.0f);

            const float TargetThrottleRate = FMath::Clamp(PlayerInput.ThrottleInput, 0.0f, 1.0f);
            const float TargetEngineRate = PlayerInput.bEngineToggleInput ? 1.0f : 0.0f;
            const float TargetWheelsRetractRate = PlayerInput.bGearRetractionInput ? 1.0f : 0.0f;

            // Rotary Fan: -1.0 = Engine Off (0 RPM), 0.0 = Idle (MinRPM), 1.0 = Full Throttle (MaxRPM)
            const float TargetRotaryFanRate = PlayerInput.bEngineToggleInput ? FMath::Clamp(PlayerInput.ThrottleInput, 0.0f, 1.0f) : -1.0f;

            // 2. Interpolate Rates towards Target
            AnimationRates.PitchRate = ResolveAnimationRate(AnimationRates.PitchRate, TargetPitchRate, AnimConfig->PitchResponse, DeltaSeconds);
            AnimationRates.RollRate = ResolveAnimationRate(AnimationRates.RollRate, TargetRollRate, AnimConfig->RollResponse, DeltaSeconds);
            AnimationRates.YawRate = ResolveAnimationRate(AnimationRates.YawRate, TargetYawRate, AnimConfig->YawResponse, DeltaSeconds);

            AnimationRates.FlapsRate = ResolveAnimationRate(AnimationRates.FlapsRate, TargetFlapsRate, AnimConfig->FlapsResponse, DeltaSeconds);
            AnimationRates.AirbrakeRate = ResolveAnimationRate(AnimationRates.AirbrakeRate, TargetAirbrakeRate, AnimConfig->AirbrakeResponse, DeltaSeconds);
            AnimationRates.BrakeRate = ResolveAnimationRate(AnimationRates.BrakeRate, TargetBrakeRate, AnimConfig->BrakeResponse, DeltaSeconds);

            AnimationRates.ThrottleRate = ResolveAnimationRate(AnimationRates.ThrottleRate, TargetThrottleRate, AnimConfig->ThrottleResponse, DeltaSeconds);
            AnimationRates.EngineRate = ResolveAnimationRate(AnimationRates.EngineRate, TargetEngineRate, AnimConfig->EngineResponse, DeltaSeconds);
            AnimationRates.WheelsRetractRate = ResolveAnimationRate(AnimationRates.WheelsRetractRate, TargetWheelsRetractRate, AnimConfig->WheelsRetractResponse, DeltaSeconds);
            AnimationRates.RotaryFanRate = ResolveAnimationRate(AnimationRates.RotaryFanRate, TargetRotaryFanRate, AnimConfig->RotaryFanResponse, DeltaSeconds);
        }
    }

    // ── 2. LANDING GEAR WHEEL SUSPENSION RATES ──────────────────────────────
    if (bEnableGearSystem)
    {
        if (GearOutput.Wheels.Num() > 0)
        {
            const int32 NumWheels = GearWheelSetups.Num();
            if (AnimationRates.WheelsSuspensionRates.Num() != NumWheels)
            {
                AnimationRates.WheelsSuspensionRates.SetNumZeroed(NumWheels);
            }

            for (int32 i = 0; i < NumWheels && i < GearOutput.Wheels.Num(); ++i)
            {
                const FAircraftWheelConfig& Cfg = GearWheelSetups[i].WheelConfig;
                const float TotalTravel = Cfg.SuspensionMaxRaise + Cfg.SuspensionMaxDrop;

                if (TotalTravel > 0.001f)
                {
                    // SuspensionOffset: [-MaxDrop, +MaxRaise] (0 = resting sag on ground)
                    // Normalized ratio: 0.0 = full droop / hanging in air, 1.0 = full bump / compressed
                    const float NormalizedRatio = (GearOutput.Wheels[i].SuspensionOffset + Cfg.SuspensionMaxDrop) / TotalTravel;
                    AnimationRates.WheelsSuspensionRates[i] = FMath::Clamp(NormalizedRatio, 0.0f, 1.0f);
                }
                else
                {
                    AnimationRates.WheelsSuspensionRates[i] = 0.0f;
                }
            }
        }
    }
    else if (AnimationRates.WheelsSuspensionRates.Num() > 0)
    {
        AnimationRates.WheelsSuspensionRates.Empty();
    }
}



