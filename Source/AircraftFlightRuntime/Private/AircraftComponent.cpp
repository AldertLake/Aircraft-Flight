#include "AircraftComponent.h"
#include "AircraftAnimationInstance.h"
#include "AircraftGearMath.h"
#include "PBDRigidsSolver.h"
#include "Engine/CollisionProfile.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "DrawDebugHelpers.h"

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
    InitializeGearWheelsOutput();
}

void UAircraftComponent::InitializeGearWheelsOutput()
{
    if (!IsGearSystemEnabled())
    {
        ClearGearWheelsOutput();
        return;
    }

    const int32 NumWheels = GearWheelSetups.Num();
    AircraftSystemsOutput.GearWheelsOutput.SetNum(NumWheels);
    GearAnimationSuspensionAxes.SetNum(NumWheels);

    for (int32 WheelIndex = 0; WheelIndex < NumWheels; ++WheelIndex)
    {
        const FAircraftWheelSetup& Setup = GearWheelSetups[WheelIndex];
        FGearWheelOutput& Result = AircraftSystemsOutput.GearWheelsOutput[WheelIndex];
        Result.WheelIndex = WheelIndex;
        Result.BoneName = Setup.BoneName;
        Result.WheelRadiusCm = FMath::IsFinite(Setup.WheelConfig.WheelRadius) ?
            FMath::Max(0.0f, Setup.WheelConfig.WheelRadius) : 0.0f;
        Result.ResetDynamicState();

        FVector SuspensionAxis = Setup.WheelConfig.SuspensionAxis;
        if (SuspensionAxis.ContainsNaN())
        {
            SuspensionAxis = -FVector::UpVector;
        }
        GearAnimationSuspensionAxes[WheelIndex] = SuspensionAxis.GetSafeNormal(
            UE_SMALL_NUMBER, -FVector::UpVector);
    }
}

TArray<FGearWheelOutput> UAircraftComponent::CalculateGearWheelsOutput()
{
    if (!IsGearSystemEnabled())
    {
        ClearGearWheelsOutput();
        return {};
    }

    const int32 NumWheels = GearWheelSetups.Num();
    if (GearAnimationSuspensionAxes.Num() != NumWheels)
    {
        InitializeGearWheelsOutput();
    }

    TArray<FGearWheelOutput> OutWheels;
    OutWheels.SetNum(NumWheels);

    for (int32 WheelIndex = 0; WheelIndex < NumWheels; ++WheelIndex)
    {
        FGearWheelOutput& Result = OutWheels[WheelIndex];
        const FAircraftWheelSetup& Setup = GearWheelSetups[WheelIndex];
        Result.WheelIndex = WheelIndex;
        Result.BoneName = Setup.BoneName;
        Result.WheelRadiusCm = FMath::IsFinite(Setup.WheelConfig.WheelRadius) ?
            FMath::Max(0.0f, Setup.WheelConfig.WheelRadius) : 0.0f;
        Result.ResetDynamicState();

        if (!GearInternalOutput.Wheels.IsValidIndex(WheelIndex))
        {
            continue;
        }

        const FWheelResultOutput& WheelOutput = GearInternalOutput.Wheels[WheelIndex];
        const FAircraftWheelConfig& Config = Setup.WheelConfig;
        const float SuspensionOffsetCm = FMath::IsFinite(WheelOutput.SuspensionOffset) ?
            WheelOutput.SuspensionOffset : 0.0f;
        const float SpinDegrees = FMath::IsFinite(WheelOutput.RotationAngleDegrees) ?
            WheelOutput.RotationAngleDegrees : 0.0f;
        const float SteeringDegrees = FMath::IsFinite(WheelOutput.SteeringAngle) ?
            WheelOutput.SteeringAngle : 0.0f;

        Result.bIsValid = true;
        Result.RotationOffset = FRotator(SpinDegrees, SteeringDegrees, 0.0f);
        Result.LocationOffset = -GearAnimationSuspensionAxes[WheelIndex] * SuspensionOffsetCm;
        Result.WheelRPM = AircraftGearMath::AnimationWheelRPM(
            WheelOutput.AngularVelocityRadPerSecond);
        Result.SuspensionCompression = AircraftGearMath::SuspensionCompression(
            SuspensionOffsetCm, Config.SuspensionMaxRaise, Config.SuspensionMaxDrop);
        Result.SuspensionOffsetCm = SuspensionOffsetCm;
        Result.WheelRadiusCm = FMath::IsFinite(WheelOutput.WheelRadius) &&
            WheelOutput.WheelRadius > UE_SMALL_NUMBER ?
            WheelOutput.WheelRadius : Result.WheelRadiusCm;
        Result.SpringForceN = FMath::IsFinite(WheelOutput.SpringForce) ?
            FMath::Max(0.0f, WheelOutput.SpringForce) : 0.0f;
        Result.AppliedBrakeTorqueNm = FMath::IsFinite(WheelOutput.AppliedBrakeTorqueNm) ?
            FMath::Max(0.0f, WheelOutput.AppliedBrakeTorqueNm) : 0.0f;
        Result.SlipAngleDegrees = FMath::IsFinite(WheelOutput.SlipAngle) ?
            WheelOutput.SlipAngle : 0.0f;
        Result.SlipMagnitudePercent = FMath::IsFinite(WheelOutput.SlipMagnitude) ?
            FMath::Max(0.0f, WheelOutput.SlipMagnitude) : 0.0f;
        Result.SkidMagnitudeDegrees = FMath::IsFinite(WheelOutput.SkidMagnitude) ?
            FMath::Max(0.0f, WheelOutput.SkidMagnitude) : 0.0f;
        Result.bInContact = WheelOutput.bInContact;
        Result.bIsLocked = WheelOutput.bIsLocked;
        Result.bIsSlipping = WheelOutput.bIsSlipping;
        Result.bIsSkidding = WheelOutput.bIsSkidding;
        Result.bAntiSkidActive = WheelOutput.bAntiSkidActive;
    }

    return OutWheels;
}

void UAircraftComponent::ClearGearWheelsOutput()
{
    AircraftSystemsOutput.GearWheelsOutput.Reset();
    GearAnimationSuspensionAxes.Reset();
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

    FFlightConfiguration ResolvedConfiguration = FlightConfiguration->FlightConfiguration;
    ResolvedConfiguration.ApplyFlightModelPreset();

    if (!bPhysicsThread || !AircraftPhysicsAsync) return;

    // 1. Push configuration to the async input buffer
    if (auto* AsyncInput = AircraftPhysicsAsync->GetProducerInputData_External())
    {
        AsyncInput->FlightConfiguration_Internal = ResolvedConfiguration;
    }

    // 2. Sync Chaos rigid particle inertia and speed limits on the physics thread
    if (UWorld* World = GetWorld())
    {
        if (FPhysScene* PhysScene = World->GetPhysicsScene())
        {
            if (Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver())
            {
                Chaos::FPBDRigidParticleHandle* Particle = AircraftPhysicsAsync->GetRigidParticle_External();
                Solver->EnqueueCommandImmediate([Particle, ResolvedConfiguration]()
                    {
                        FAircraftPhysicsAsync::SyncRigidParticleFlightConfiguration(Particle, ResolvedConfiguration);
                    });
            }
        }
    }
}


bool UAircraftComponent::ShouldCreatePhysicsState() const
{
    if (!IsRegistered() || IsBeingDestroyed())
    {
        return false;
    }

    UWorld* World = GetWorld();
    if (!World || !World->IsGameWorld())
    {
        return false;
    }

    USkeletalMeshComponent* TargetMesh = GetMesh();
    if (!TargetMesh || !TargetMesh->GetPhysicsAsset())
    {
        return false;
    }

    return true;
}

bool UAircraftComponent::CanCreateGearSystem() const
{
    if (!bEnableGearSystem || GearWheelSetups.IsEmpty())
    {
        return false;
    }

    USkeletalMeshComponent* Mesh = GetMesh();
    if (!Mesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("CanCreateGearSystem: SkeletalMeshComponent not found on %s."), *GetOwner()->GetName());
        return false;
    }

    if (!Mesh->GetSkinnedAsset())
    {
        UE_LOG(LogTemp, Warning, TEXT("CanCreateGearSystem: SkinnedAsset is null on mesh for %s."), *GetOwner()->GetName());
        return false;
    }

    UPhysicsAsset* PhysAsset = Mesh->GetPhysicsAsset();
    if (!PhysAsset)
    {
        UE_LOG(LogTemp, Warning, TEXT("CanCreateGearSystem: PhysicsAsset is missing on mesh for %s."), *GetOwner()->GetName());
        return false;
    }

    for (int32 WheelIdx = 0; WheelIdx < GearWheelSetups.Num(); ++WheelIdx)
    {
        const FAircraftWheelSetup& Setup = GearWheelSetups[WheelIdx];

        if (Setup.BoneName == NAME_None)
        {
            UE_LOG(LogTemp, Warning, TEXT("CanCreateGearSystem: Wheel %d on %s has BoneName set to None."), WheelIdx, *GetOwner()->GetName());
            return false;
        }

        if (Mesh->GetBoneIndex(Setup.BoneName) == INDEX_NONE)
        {
            UE_LOG(LogTemp, Warning, TEXT("CanCreateGearSystem: Wheel %d on %s specifies bone '%s' which does not exist in skeleton."),
                WheelIdx, *GetOwner()->GetName(), *Setup.BoneName.ToString());
            return false;
        }

        if (Setup.WheelConfig.WheelRadius <= 1.0f)
        {
            UE_LOG(LogTemp, Warning, TEXT("CanCreateGearSystem: Wheel %d on %s has invalid WheelRadius (%.1f cm)."),
                WheelIdx, *GetOwner()->GetName(), Setup.WheelConfig.WheelRadius);
            return false;
        }
    }

    return true;
}

void UAircraftComponent::OnCreatePhysicsState()
{
    Super::OnCreatePhysicsState();

    InitializeGearWheelsOutput();

    UWorld* World = GetWorld();
    if (!World || !World->IsGameWorld())
    {
        return;
    }

    SetAsyncPhysicsTickEnabled(true);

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
    FPhysScene* PhysScene = World->GetPhysicsScene();
    if (!PhysScene) return;
    Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver();
    if (!Solver) return;

	// REGISTER FLIGHT PHYSICS CALLBACK
    AircraftPhysicsAsync = Solver->CreateAndRegisterSimCallbackObject_External<FAircraftPhysicsAsync>();
    if (!AircraftPhysicsAsync)
    {
        PrintError(TEXT("Failed to register flight physics callback!")); return;
    }

    AircraftPhysicsAsync->World = World;

    AircraftPhysicsAsync->PhysicsObject = TargetMesh->GetPhysicsObjectByName(NAME_None);
    if (!AircraftPhysicsAsync->PhysicsObject)
    {
        PrintError(TEXT("No PhysicsObject found on Mesh. Ensure 'Simulate Physics' is checked on the mesh!")); return;
    }

    // INITIALIZE GEAR SYSTEM IF ENABLED AND VALIDATED
    if (CanCreateGearSystem())
    {
        AircraftPhysicsAsync->GearSimulation = MakeUnique<FAircraftGearSimulation>();
        AircraftPhysicsAsync->GearSimulation->Initialize(GearWheelSetups, GearAntiRollPairs,
            TargetMesh, &GearTraceCollisionResponses);
        AircraftPhysicsAsync->GearSimulation->FixupSkeletalMesh(TargetMesh);
        GearConstraintHandles = AircraftPhysicsAsync->GearSimulation->GetConstraintHandles();
    }
    else if (bEnableGearSystem)
    {
        UE_LOG(LogTemp, Warning, TEXT("Gear system is enabled on %s but failed validation; gear simulation disabled."), *GetOwner()->GetName());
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
    if (AircraftPhysicsAsync)
    {
        if (UWorld* World = GetWorld())
        {
            if (FPhysScene* PhysScene = World->GetPhysicsScene())
            {
                if (Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver())
                {
                    // ReleaseConstraint deletes the external constraint immediately. Finish
                    // readers before retiring the callback and releasing the GT-owned handles.
                    Solver->WaitOnPendingTasks_External();
                    Solver->UnregisterAndFreeSimCallbackObject_External(AircraftPhysicsAsync);
                    for (FPhysicsConstraintHandle& ConstraintHandle : GearConstraintHandles)
                    {
                        if (ConstraintHandle.IsValid())
                        {
                            FPhysicsCommand::ExecuteWrite(ConstraintHandle, [&](const FPhysicsConstraintHandle&)
                            {
                                FPhysicsInterface::ReleaseConstraint(ConstraintHandle);
                            });
                        }
                    }
                    GearConstraintHandles.Empty();
                }
            }
        }
        AircraftPhysicsAsync = nullptr;
    }

    Super::OnDestroyPhysicsState();
}

void UAircraftComponent::OnMeshPhysicsCreated()
{
    // Rebind the complete callback and gear state, never mutate a live PT handle array.
    RecreatePhysicsState();
}


void UAircraftComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
	HandleAircraftAnimationRates(DeltaTime);

#if !UE_BUILD_SHIPPING
    UpdateDiagnosticSnapshotLogging(DeltaTime);
#endif

    if (bEnableDebugMode && bEnableGearSystem)
    {
        DrawGearDebugTraces();
    }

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













/*
void AAircraftPawn::BeginPlay()
{
    Super::BeginPlay();

    // Get and cache Jet Animation Instance reference
    JetAnimationInstance = Mesh ? Cast<UAircraftAnimationInstance>(Mesh->GetAnimInstance()) : nullptr;
    if (!JetAnimationInstance) { PrintError("Failed to get Jet Animation Instance. Check your mesh and AnimBP setup.");}

    if (!AircraftPhysicsAsync) { PrintError("AircraftPhysicsAsync is null at BeginPlay!"); }

}


void AAircraftPawn::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    HandleAircraftAnimationRates(DeltaTime);

    DrawJetDebugUI();

}
*/


void UAircraftComponent::DrawGearDebugTraces()
{
#if !UE_BUILD_SHIPPING
    UWorld* World = GetWorld();
    if (!World || !bEnableDebugMode || !bEnableGearSystem || GearWheelSetups.IsEmpty())
    {
        return;
    }

    USkeletalMeshComponent* TargetMesh = GetMesh();
    if (!TargetMesh)
    {
        return;
    }

    const FTransform ComponentTransform = TargetMesh->GetComponentTransform();
    const FGearResultOutput& CurrentGearOut = GetGearOutput();

    for (int32 i = 0; i < GearWheelSetups.Num(); ++i)
    {
        const FAircraftWheelSetup& Setup = GearWheelSetups[i];
        const FAircraftWheelConfig& Config = Setup.WheelConfig;

        FVector TraceStart = FVector::ZeroVector;
        FVector TraceEnd = FVector::ZeroVector;
        FVector ContactPoint = FVector::ZeroVector;
        FVector HitLocation = FVector::ZeroVector;
        FVector HitNormal = FVector::UpVector;
        bool bContact = false;
        float SteerAngle = 0.0f;
        float WheelRadius = Config.WheelRadius;

        if (CurrentGearOut.Wheels.IsValidIndex(i))
        {
            const FWheelResultOutput& WheelOut = CurrentGearOut.Wheels[i];
            bContact = WheelOut.bInContact;
            ContactPoint = WheelOut.ContactPoint;
            HitLocation = WheelOut.HitLocation;
            HitNormal = WheelOut.HitNormal.IsNearlyZero() ? FVector::UpVector : WheelOut.HitNormal;
            SteerAngle = WheelOut.SteeringAngle;
            WheelRadius = FMath::Max(WheelOut.WheelRadius, Config.WheelRadius);

            if (!WheelOut.TraceStart.IsNearlyZero() && !WheelOut.TraceEnd.IsNearlyZero())
            {
                TraceStart = WheelOut.TraceStart;
                TraceEnd = WheelOut.TraceEnd;
            }
        }

        if (TraceStart.IsNearlyZero() || TraceEnd.IsNearlyZero())
        {
            FVector BoneWorldPos = TargetMesh->GetSocketLocation(Setup.BoneName);
            FVector LocalRestPos = Setup.PositionOffset;
            FVector WorldRestPos = BoneWorldPos + ComponentTransform.TransformVector(LocalRestPos);
            FVector WorldAxis = ComponentTransform.TransformVector(Config.SuspensionAxis).GetSafeNormal();

            TraceStart = WorldRestPos - WorldAxis * (Config.SuspensionMaxRaise + Config.RaycastSafetyMargin);
            TraceEnd = WorldRestPos + WorldAxis * (Config.SuspensionMaxDrop + Config.WheelRadius);
        }

        if (bContact)
        {
            // Green line from TraceStart to ContactPoint
            DrawDebugLine(World, TraceStart, ContactPoint, FColor::Green, false, -1.0f, 0, 2.5f);

            // Muted grey line for remaining suspension travel
            DrawDebugLine(World, ContactPoint, TraceEnd, FColor(80, 80, 80), false, -1.0f, 0, 1.0f);

            // Contact point sphere & normal arrow
            DrawDebugSphere(World, ContactPoint, 5.0f, 8, FColor::Yellow, false, -1.0f, 0, 1.5f);
            DrawDebugDirectionalArrow(World, ContactPoint, ContactPoint + HitNormal * 25.0f, 6.0f, FColor::Yellow, false, -1.0f, 0, 2.0f);

            // Wheel sphere/cylinder at wheel center
            const FVector SuspensionDown = ComponentTransform.TransformVectorNoScale(Config.SuspensionAxis).GetSafeNormal(UE_SMALL_NUMBER, -FVector::UpVector);
            const FVector WheelCenter = Config.SweepShape == EGearSweepShape::Spherecast ? HitLocation :
                ContactPoint - SuspensionDown * WheelRadius;
            DrawDebugSphere(World, WheelCenter, WheelRadius, 12, FColor::Cyan, false, -1.0f, 0, 1.5f);

            // Steered direction arrow
            FRotator SteerWorldRot = ComponentTransform.Rotator() + FRotator(0.0f, SteerAngle, 0.0f);
            DrawDebugDirectionalArrow(World, WheelCenter, WheelCenter + SteerWorldRot.Vector() * 40.0f, 10.0f, FColor::Magenta, false, -1.0f, 0, 2.0f);
        }
        else
        {
            // Red line showing full suspension stroke in air
            DrawDebugLine(World, TraceStart, TraceEnd, FColor::Red, false, -1.0f, 0, 1.5f);
            DrawDebugSphere(World, TraceEnd, 4.0f, 6, FColor::Red, false, -1.0f, 0, 1.0f);
        }
    }
#endif
}

void UAircraftComponent::HandleAircraftAnimationRates(float DeltaSeconds)
{
    // ── 1. FLIGHT SURFACES & PROPULSION ANIMATION RATES ─────────────────────
    // AnimationRates is replicated authoritative state. Clients consume it but
    // must not overwrite the received values with local/raw command data.
    const bool bCanAuthorAnimationRates = !GetOwner() || GetOwner()->HasAuthority();
    if (bCanAuthorAnimationRates && bEnableAircraftAnimation && AnimationConfiguration)
    {
        const UAircraftAnimConfig* AnimConfig = AnimationConfiguration.Get();
        if (AnimConfig)
        {
            // 1. Calculate Target Rates
            const float TargetPitchRate = ConvertAxisInputToRate(FlightControlInput.PitchInput);
            const float TargetRollRate = ConvertAxisInputToRate(FlightControlInput.RollInput);
            const float TargetYawRate = ConvertAxisInputToRate(FlightControlInput.YawInput);

            const float TargetFlapsRate = FMath::Clamp(FlightControlInput.FlapInput, 0.0f, 1.0f);
            const float TargetAirbrakeRate = FMath::Clamp(FlightControlInput.AirBrakeInput, 0.0f, 1.0f);
            const float TargetBrakeRate = FMath::Max(
                FMath::Clamp(AircraftSystemsOutput.FlightControlOutput.GearInput.LeftWheelBrakeInput, 0.0f, 1.0f),
                FMath::Clamp(AircraftSystemsOutput.FlightControlOutput.GearInput.RightWheelBrakeInput, 0.0f, 1.0f));

            const float TargetThrottleRate = FMath::Clamp(FlightControlInput.ThrottleInput, 0.0f, 1.0f);
            const float TargetEngineRate = FlightControlInput.bEngineToggleInput ? 1.0f : 0.0f;
            const float TargetWheelsRetractRate = FlightControlInput.bGearRetractionInput ? 1.0f : 0.0f;

            // Rotary Fan: -1.0 = Engine Off (0 RPM), 0.0 = Idle (MinRPM), 1.0 = Full Throttle (MaxRPM)
            const float TargetRotaryFanRate = FlightControlInput.bEngineToggleInput ? FMath::Clamp(FlightControlInput.ThrottleInput, 0.0f, 1.0f) : -1.0f;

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

    if (!IsGearSystemEnabled() &&
        (!AircraftSystemsOutput.GearWheelsOutput.IsEmpty() || !GearAnimationSuspensionAxes.IsEmpty()))
    {
        ClearGearWheelsOutput();
    }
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
