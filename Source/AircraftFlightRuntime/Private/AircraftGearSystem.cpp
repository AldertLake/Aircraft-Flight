// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "AircraftGearSystem.h"
#include "AircraftGearMath.h"
#include "Components/SkeletalMeshComponent.h"
#include "PhysicsEngine/PhysicsAsset.h"
#include "PhysicsEngine/SkeletalBodySetup.h"
#include "PhysicsEngine/ConstraintInstance.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "Chaos/ChaosEngineInterface.h"
#include "Chaos/PBDSuspensionConstraintData.h"
#include "PBDRigidsSolver.h"
#include "PhysicsProxy/SuspensionConstraintProxy.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
#include "Engine/World.h"
#include "Engine/SkinnedAssetCommon.h"
#include "PhysicalMaterials/PhysicalMaterial.h"
#include "Chaos/PhysicsObjectInterface.h"
#include "Chaos/PhysicsObjectInternalInterface.h"

void FAircraftGearSimulation::Initialize(const TArray<FAircraftWheelSetup>& InSetups,
    const TArray<FAircraftAntiRollPair>& InAntiRollPairs, USkeletalMeshComponent* Mesh,
    const FCollisionResponseContainer* InTraceResponses)
{
    bInitialized = false;
    WheelSetups = InSetups;
    int32 NumWheels = WheelSetups.Num();

    WheelStates.Empty();
    WheelStates.SetNum(NumWheels);
    SuspensionStates.Empty();
    SuspensionStates.SetNum(NumWheels);
    SteeringCurves.Empty();
    LateralSlipCurves.Empty();
    AntiRollPairs.Empty();

    if (!Mesh)
    {
        UE_LOG(LogTemp, Warning, TEXT("FAircraftGearSimulation::Initialize - Invalid mesh."));
        return;
    }

    TArray<FVector> WheelPositions;
    float TotalMass = 1000.0f;
    FVector LocalCOM = FVector::ZeroVector;

    if (Mesh->GetBodyInstance())
    {
        TotalMass = Mesh->GetBodyInstance()->GetBodyMass();

        const FTransform RootWorld = Mesh->GetBodyInstance()->GetUnrealWorldTransform();
        LocalCOM = RootWorld.InverseTransformPositionNoScale(Mesh->GetBodyInstance()->GetCOMPosition());
    }

    TraceParams = FCollisionQueryParams(SCENE_QUERY_STAT(AircraftGearSuspensionTrace), false, Mesh->GetOwner());
    TraceParams.AddIgnoredComponent(Mesh);
    TraceParams.bTraceComplex = false;
    TraceParams.bReturnPhysicalMaterial = true;

    if (InTraceResponses)
    {
        TraceResponseParams.CollisionResponse = *InTraceResponses;
    }
    else
    {
        TraceResponseParams.CollisionResponse = FCollisionResponseContainer::GetDefaultResponseContainer();
        TraceResponseParams.CollisionResponse.SetResponse(ECollisionChannel::ECC_WorldDynamic, ECR_Block);
        TraceResponseParams.CollisionResponse.SetResponse(ECollisionChannel::ECC_WorldStatic, ECR_Block);
    }
    TraceResponseParams.CollisionResponse.SetResponse(ECollisionChannel::ECC_Vehicle, ECR_Ignore);

    for (int32 i = 0; i < NumWheels; ++i)
    {
        FAircraftWheelSetup& Setup = WheelSetups[i];
        FAircraftWheelConfig& Config = Setup.WheelConfig;
        if (Setup.PositionOffset.ContainsNaN()) Setup.PositionOffset = FVector::ZeroVector;
        if (Config.SuspensionForceOffset.ContainsNaN()) Config.SuspensionForceOffset = FVector::ZeroVector;
        if (Config.SuspensionAxis.ContainsNaN()) Config.SuspensionAxis = -FVector::UpVector;
        Config.SuspensionAxis = Config.SuspensionAxis.GetSafeNormal();
        if (Config.SuspensionAxis.IsNearlyZero())
        {
            Config.SuspensionAxis = -FVector::UpVector;
        }
        Config.WheelRadius = AircraftGearMath::FiniteClamp(Config.WheelRadius, 1.0f,
            TNumericLimits<float>::Max(), 32.0f);
        Config.CorneringStiffness = AircraftGearMath::FiniteClamp(Config.CorneringStiffness,
            0.0f, TNumericLimits<float>::Max(), 1000.0f);
        Config.FrictionForceMultiplier = AircraftGearMath::FiniteClamp(Config.FrictionForceMultiplier,
            0.0f, TNumericLimits<float>::Max(), 2.0f);
        Config.SideSlipModifier = AircraftGearMath::FiniteClamp(Config.SideSlipModifier, 0.0f, 1.0f, 0.8f);
        Config.SlipThreshold = AircraftGearMath::FiniteClamp(Config.SlipThreshold,
            0.0f, TNumericLimits<float>::Max(), 20.0f);
        Config.SkidThreshold = AircraftGearMath::FiniteClamp(Config.SkidThreshold,
            0.0f, TNumericLimits<float>::Max(), 20.0f);
        Config.MaxSteeringAngleDegrees = AircraftGearMath::FiniteClamp(Config.MaxSteeringAngleDegrees, 0.0f, 90.0f, 50.0f);
        Config.SteeringRateDegreesPerSecond = AircraftGearMath::FiniteClamp(Config.SteeringRateDegreesPerSecond,
            0.0f, TNumericLimits<float>::Max(), 120.0f);
        Config.MaxBrakeTorque = AircraftGearMath::FiniteClamp(Config.MaxBrakeTorque,
            0.0f, TNumericLimits<float>::Max(), 1500.0f);
        Config.SuspensionMaxRaise = AircraftGearMath::FiniteClamp(Config.SuspensionMaxRaise,
            0.0f, TNumericLimits<float>::Max(), 10.0f);
        Config.SuspensionMaxDrop = AircraftGearMath::FiniteClamp(Config.SuspensionMaxDrop,
            0.0f, TNumericLimits<float>::Max(), 10.0f);
        Config.RaycastSafetyMargin = AircraftGearMath::FiniteClamp(Config.RaycastSafetyMargin,
            0.0f, TNumericLimits<float>::Max(), 25.0f);
        Config.SpringRate = AircraftGearMath::FiniteClamp(Config.SpringRate,
            0.0f, TNumericLimits<float>::Max(), 500.0f);
        Config.SuspensionDampingRatio = AircraftGearMath::FiniteClamp(
            Config.SuspensionDampingRatio, 0.0f, 1.0f, 0.5f);
        Config.WheelLoadRatio = AircraftGearMath::FiniteClamp(Config.WheelLoadRatio, 0.0f, 1.0f, 0.5f);
        Config.SuspensionSmoothing = AircraftGearMath::FiniteClamp(Config.SuspensionSmoothing,
            0.0f, 10.0f, 0.0f);
        // Snapshot external UCurveFloat assets on the game thread. The PT reads only FRichCurve values.
        SteeringCurves.Add(*Config.SteeringSpeedCurve.GetRichCurveConst());
        LateralSlipCurves.Add(*Config.LateralSlipGraph.GetRichCurveConst());

        FVector BoneOffset = FVector::ZeroVector;
        if (!LocateBoneOffset(Mesh, Setup.BoneName, BoneOffset))
        {
            UE_LOG(LogTemp, Warning, TEXT("Landing gear disabled: unable to resolve wheel %d."), i);
            return;
        }

        SuspensionStates[i].LocalRestPosition = BoneOffset + Setup.PositionOffset;
        WheelPositions.Add(SuspensionStates[i].LocalRestPosition);

        SuspensionStates[i].MaxLength = Setup.WheelConfig.SuspensionMaxRaise + Setup.WheelConfig.SuspensionMaxDrop;
        SuspensionStates[i].TraceLength = SuspensionStates[i].MaxLength + Setup.WheelConfig.WheelRadius;

        // Initialize suspension at full droop (in-air rest state)
        WheelStates[i].SuspensionOffset = -Setup.WheelConfig.SuspensionMaxDrop;
        WheelStates[i].SmoothedSuspensionOffset = -Setup.WheelConfig.SuspensionMaxDrop;
        SuspensionStates[i].LastDisplacement = -Setup.WheelConfig.SuspensionMaxDrop;

    }

    TArray<FString> AntiRollDiagnostics;
    AircraftGearMath::ResolveAntiRollPairs(WheelSetups, InAntiRollPairs,
        AntiRollPairs, AntiRollDiagnostics);
    for (const FString& Diagnostic : AntiRollDiagnostics)
    {
        UE_LOG(LogTemp, Warning, TEXT("Landing gear anti-roll: %s"), *Diagnostic);
    }
    for (const FResolvedGearAntiRollPair& Pair : AntiRollPairs)
    {
        UE_LOG(LogTemp, Log, TEXT("Landing gear anti-roll resolved %s: bone '%s' [%d] <-> bone '%s' [%d], scaling %.3f."),
            Pair.PairName.IsNone() ? TEXT("unnamed pair") : *Pair.PairName.ToString(),
            *Pair.FirstWheelBone.ToString(), Pair.FirstWheelIndex,
            *Pair.SecondWheelBone.ToString(), Pair.SecondWheelIndex,
            Pair.RollbarScaling);
    }

    TArray<float> SprungMasses;
    ComputeSprungMasses(WheelPositions, LocalCOM, TotalMass, SprungMasses);

    for (int32 i = 0; i < NumWheels; ++i)
    {
        SuspensionStates[i].SprungMass = SprungMasses[i];

        float Mass = FMath::Max(0.001f, SprungMasses[i]);
        // Initialize to Earth gravity. Simulate updates this from the resolved
        // flight configuration before the value is used by suspension or tires.
        SuspensionStates[i].RestingForce = AircraftGearMath::RestingForceNewtons(Mass, 9.80665f);

        // Chaos Vehicles uses MToCm(SpringRate) in its cm-based simple spring model.
        // Consequently the authored value is effectively N/cm (the upstream N/m tooltip is misleading).
        const float Stiffness_N_cm = WheelSetups[i].WheelConfig.SpringRate;
        SuspensionStates[i].EffectiveStiffness_N_cm = Stiffness_N_cm;
        SuspensionStates[i].EffectiveStiffness_N_m = Stiffness_N_cm * 100.0f;
        SuspensionStates[i].NaturalFrequency = FMath::Sqrt(Stiffness_N_cm * 100.0f / Mass);
        SuspensionStates[i].DampingCoefficient = AircraftGearMath::DampingCoefficient(
            Stiffness_N_cm, Mass, WheelSetups[i].WheelConfig.SuspensionDampingRatio);
    }

    bInitialized = true;
}

void FAircraftGearSimulation::FixupSkeletalMesh(USkeletalMeshComponent* Mesh)
{
    if (!bInitialized || !Mesh) return;

    UPhysicsAsset* PhysicsAsset = Mesh->GetPhysicsAsset();
    if (!PhysicsAsset)
    {
        UE_LOG(LogTemp, Warning, TEXT("FAircraftGearSimulation::FixupSkeletalMesh: Mesh has no Physics Asset."));
        return;
    }

    FBodyInstance* ChassisInstance = Mesh->GetBodyInstance();
    // Validate every binding before changing any body or constraint. A chassis/welded
    // binding must never turn the aircraft body kinematic or disable its collision.
    for (const FAircraftWheelSetup& Setup : WheelSetups)
    {
        FBodyInstance* WheelBody = Mesh->GetBodyInstance(Setup.BoneName);
        if (ChassisInstance && WheelBody && (WheelBody == ChassisInstance ||
            WheelBody->GetPhysicsActor() == ChassisInstance->GetPhysicsActor()))
        {
            UE_LOG(LogTemp, Error, TEXT("Landing gear disabled: wheel '%s' resolves to the chassis body."), *Setup.BoneName.ToString());
            bInitialized = false;
            return;
        }
    }

    for (const FAircraftWheelSetup& Setup : WheelSetups)
    {
        if (Setup.BoneName == NAME_None)
        {
            continue;
        }

        // Match Epic ChaosVehiclesPlugin line 1218: query body index in PhysicsAsset directly and resolve BodyInstance
        int32 BodySetupIdx = PhysicsAsset->FindBodyIndex(Setup.BoneName);
        FBodyInstance* BodyInstanceWheel = Mesh->GetBodyInstance(Setup.BoneName);
        if (!BodyInstanceWheel && BodySetupIdx >= 0 && BodySetupIdx < Mesh->Bodies.Num())
        {
            BodyInstanceWheel = Mesh->Bodies[BodySetupIdx];
        }

        if (BodyInstanceWheel)
        {
            BodyInstanceWheel->SetResponseToAllChannels(ECR_Ignore);
            BodyInstanceWheel->SetInstanceSimulatePhysics(false);
        }

        if (BodySetupIdx >= 0)
        {
            // Terminate original constraints connecting the wheel body to the chassis (matches ChaosVehiclesPlugin line 1237-1244)
            TArray<int32> WheelConstraints;
            PhysicsAsset->BodyFindConstraints(BodySetupIdx, WheelConstraints);
            for (int32 ConstraintIdx = 0; ConstraintIdx < WheelConstraints.Num(); ++ConstraintIdx)
            {
                int32 ConIndex = WheelConstraints[ConstraintIdx];
                if (Mesh->Constraints.IsValidIndex(ConIndex) && Mesh->Constraints[ConIndex])
                {
                    Mesh->Constraints[ConIndex]->TermConstraint();
                }
            }
        }
        else
        {
            UE_LOG(LogTemp, Warning, TEXT("FAircraftGearSimulation::FixupSkeletalMesh: Wheel bone '%s' not found in PhysicsAsset."), *Setup.BoneName.ToString());
        }
    }

    // Create Chaos native suspension constraints (matches Epic ChaosWheeledVehicleMovementComponent.cpp lines 1249-1277)
    ConstraintHandles.Empty();
    ConstraintHandles.SetNum(WheelSetups.Num());
    FBodyInstance* TargetInstance = Mesh->GetBodyInstance();
    if (TargetInstance)
    {
        FPhysicsCommand::ExecuteWrite(TargetInstance->GetPhysicsActor(), [&](const FPhysicsActorHandle& Chassis)
        {
            for (int32 WheelIdx = 0; WheelIdx < WheelSetups.Num() && WheelIdx < SuspensionStates.Num(); ++WheelIdx)
            {
                const FAircraftWheelSetup& WheelSetup = WheelSetups[WheelIdx];
                if (WheelSetup.WheelConfig.SuspensionMode == EAircraftSuspensionMode::DirectForce)
                {
                    continue;
                }
                const FVector LocalWheel = SuspensionStates[WheelIdx].LocalRestPosition;
                FPhysicsConstraintHandle ConstraintHandle = FPhysicsInterface::CreateSuspension(Chassis, LocalWheel);

                if (ConstraintHandle.IsValid())
                {
                    ConstraintHandles[WheelIdx] = ConstraintHandle;
                    if (Chaos::FSuspensionConstraint* Constraint = static_cast<Chaos::FSuspensionConstraint*>(ConstraintHandle.Constraint))
                    {
                        Constraint->SetHardstopStiffness(1.0f);
                        // Match Chaos Vehicles' iterative constraint coefficients. Its 0.25
                        // is a solver tuning factor, not a division by the wheel count.
                        Constraint->SetSpringStiffness(WheelSetup.WheelConfig.SpringRate * 100.0f * 0.25f);
                        Constraint->SetEnabled(false);
                        Constraint->SetSpringDamping(WheelSetup.WheelConfig.SuspensionDampingRatio * 5.0f);
                        Constraint->SetMinLength(-WheelSetup.WheelConfig.SuspensionMaxRaise);
                        Constraint->SetMaxLength(WheelSetup.WheelConfig.SuspensionMaxDrop);
                        Constraint->SetAxis(-WheelSetup.WheelConfig.SuspensionAxis);
                    }
                }
            }
        });
    }

    // Enable local space kinematics and skip simulating bones to prevent 1-frame velocity lag detachment (matches ChaosVehiclesPlugin line 791 & 1284)
    Mesh->bLocalSpaceKinematics = true;
    Mesh->KinematicBonesUpdateType = EKinematicBonesUpdateToPhysics::SkipSimulatingBones;
}

void FAircraftGearSimulation::SetConstraintHandles(const TArray<FPhysicsConstraintHandle>& InHandles)
{
    ConstraintHandles = InHandles;
}

void FAircraftGearSimulation::Simulate(float DeltaTime, const FGearFBWCommand& Command, Chaos::FPBDRigidParticleHandle* Handle, UWorld* World)
{
    if (!bInitialized || !Handle || !World || !FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f)
    {
        return;
    }

    LastParticleMass = static_cast<float>(Handle->M());
    LastGravityMagnitude = FMath::IsFinite(Command.EffectiveGravityMagnitude) ?
        FMath::Max(0.0f, Command.EffectiveGravityMagnitude) : 9.80665f;
    LastSteeringCommand = AircraftGearMath::FiniteClamp(
        Command.SteeringCommand, -1.0f, 1.0f, 0.0f);
    LastAppliedLeftBrakePressure = AircraftGearMath::FiniteClamp(
        Command.LeftBrakeCommand, 0.0f, 1.0f, 0.0f);
    LastAppliedRightBrakePressure = AircraftGearMath::FiniteClamp(
        Command.RightBrakeCommand, 0.0f, 1.0f, 0.0f);
    bLastParkingBrakeCommand = Command.bParkingBrakeCommand;
    // Flight gravity is authoritative and may intentionally differ from Earth
    // gravity. Keep the tire reference loads synchronized every substep so a
    // preset or runtime configuration change cannot leave stale 1 g grip.
    for (FGearSuspensionState& SuspensionState : SuspensionStates)
    {
        SuspensionState.RestingForce = AircraftGearMath::RestingForceNewtons(
            SuspensionState.SprungMass, LastGravityMagnitude);
    }

    if (!Command.bGearDownCommand)
    {
        for (int32 WheelIdx = 0; WheelIdx < WheelStates.Num(); ++WheelIdx)
        {
            const double AngularPositionRadians = WheelStates[WheelIdx].AngularPositionRadians;
            WheelStates[WheelIdx] = FGearWheelRuntimeState();
            WheelStates[WheelIdx].AngularPositionRadians = AngularPositionRadians;
            WheelStates[WheelIdx].RotationAngleDegrees =
                AircraftGearMath::AnimationAngleDegrees(AngularPositionRadians);
            SuspensionStates[WheelIdx].LastDisplacement = 0.0f;
            SuspensionStates[WheelIdx].LastSpeed = 0.0f;
            SuspensionStates[WheelIdx].SpringDisplacement = 0.0f;
            if (WheelIdx < ConstraintHandles.Num() && ConstraintHandles[WheelIdx].IsValid())
            {
                if (Chaos::FSuspensionConstraint* Constraint = static_cast<Chaos::FSuspensionConstraint*>(ConstraintHandles[WheelIdx].Constraint))
                {
                    if (Chaos::FSuspensionConstraintPhysicsProxy* Proxy = Constraint->GetProxy<Chaos::FSuspensionConstraintPhysicsProxy>())
                    {
                        if (Chaos::FPhysicsSolver* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>())
                        {
                            Solver->SetSuspensionTarget(Constraint, Chaos::FVec3::ZeroVector, FVector::UpVector, false, nullptr);
                        }
                    }
                }
            }
        }
        return;
    }

    VehicleWorldTransform = FTransform(FQuat(Handle->GetR()), FVector(Handle->GetX()));
    VehicleUpAxis = VehicleWorldTransform.GetUnitAxis(EAxis::Z);
    VehicleRightAxis = VehicleWorldTransform.GetUnitAxis(EAxis::Y);
    VehicleForwardAxis = VehicleWorldTransform.GetUnitAxis(EAxis::X);
    VehicleForwardSpeed = FVector::DotProduct(FVector(Handle->GetV()), VehicleForwardAxis);

    CaptureWheelState(Handle);
    PerformSuspensionTraces(World, Handle);
    ApplySuspensionForces(DeltaTime, Handle);
    ProcessSteering(DeltaTime, Command);
    ApplyWheelFrictionForces(DeltaTime, Command, Handle);
}

void FAircraftGearSimulation::CaptureWheelState(Chaos::FPBDRigidParticleHandle* Handle)
{
    FVector COM = VehicleWorldTransform.TransformPosition(FVector(Handle->CenterOfMass()));
    FVector LinVel = FVector(Handle->GetV());
    FVector AngVel = FVector(Handle->GetW());

    for (int32 i = 0; i < WheelSetups.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FGearSuspensionState& SuspState = SuspensionStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;

        FVector LocalPos = SuspState.LocalRestPosition - Config.SuspensionAxis * State.SuspensionOffset;
        State.LocalLocation = LocalPos;
        State.WorldLocation = VehicleWorldTransform.TransformPosition(LocalPos);

        State.WorldVelocity = AircraftGearMath::VelocityAtPoint(
            LinVel, AngVel, State.WorldLocation, COM);
        State.LocalVelocity = VehicleWorldTransform.InverseTransformVector(State.WorldVelocity);
    }
}

void FAircraftGearSimulation::PerformSuspensionTraces(UWorld* World, Chaos::FPBDRigidParticleHandle* Handle)
{
    ECollisionChannel SpringCollisionChannel = ECollisionChannel::ECC_WorldDynamic;

    for (int32 i = 0; i < WheelSetups.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FGearSuspensionState& SuspState = SuspensionStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;

        const FVector Rest = VehicleWorldTransform.TransformPosition(SuspState.LocalRestPosition);
        const FVector Down = VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionAxis);
        const bool bSphere = Config.SweepShape == EGearSweepShape::Spherecast;
        const FVector ChassisCOM = VehicleWorldTransform.TransformPosition(FVector(Handle->CenterOfMass()));
        const float TraceRaise = (Config.SuspensionMode == EAircraftSuspensionMode::DirectForce) ?
            AircraftGearMath::DirectTraceRaise(Rest, ChassisCOM, Down, Config.SuspensionMaxRaise) :
            Config.SuspensionMaxRaise;
        const AircraftGearMath::FTrace Trace = AircraftGearMath::MakeTrace(Rest, Down,
            TraceRaise, Config.SuspensionMaxDrop, Config.WheelRadius, Config.RaycastSafetyMargin, bSphere);

        State.bWasInContact = State.bInContact;
        State.bWasContactFromPenetration = State.bContactFromPenetration;
        State.bInContact = false;
        State.bContactFromPenetration = false;
        State.ContactPenetration = 0.0f;
        State.TraceResult = FHitResult();
        State.TraceStart = Trace.Start;
        State.TraceEnd = Trace.End;
        TraceParams.bTraceComplex = (Config.SweepType == EGearSweepType::ComplexSweep);

        auto RunSuspensionQuery = [&](const FVector& Start, FHitResult& OutHit)
        {
            if (!bSphere)
            {
                return World->LineTraceSingleByChannel(OutHit, Start, Trace.End,
                    SpringCollisionChannel, TraceParams, TraceResponseParams);
            }
            return World->SweepSingleByChannel(OutHit, Start, Trace.End, FQuat::Identity,
                SpringCollisionChannel, FCollisionShape::MakeSphere(Config.WheelRadius),
                TraceParams, TraceResponseParams);
        };

        State.bInContact = RunSuspensionQuery(Trace.Start, State.TraceResult);
        if (State.bInContact && State.TraceResult.bStartPenetrating && Config.SuspensionMode == EAircraftSuspensionMode::DirectForce)
        {
            const FHitResult OverlapHit = State.TraceResult;
            const FVector RetryStart = Trace.Start - Down * AircraftGearMath::PenetrationRecoveryDistance(
                OverlapHit.PenetrationDepth, Config.RaycastSafetyMargin);
            FHitResult RetryHit;
            if (RunSuspensionQuery(RetryStart, RetryHit) && !RetryHit.bStartPenetrating)
            {
                State.TraceResult = RetryHit;
                State.TraceStart = RetryStart;
            }
            else
            {
                // Retain the overlap only as a direct-mode hard-stop fallback.
                // It has no reliable impact point, so friction/reaction are disabled below.
                State.TraceResult = OverlapHit;
            }
        }

        if (State.bInContact)
        {
            const FVector Center = AircraftGearMath::WheelCenter(State.TraceResult.Location,
                State.TraceResult.ImpactPoint, Down, Config.WheelRadius, bSphere);
            const float Offset = AircraftGearMath::SuspensionOffset(Rest, Center, Down);
            const FVector ContactNormal = State.TraceResult.Normal.IsNearlyZero() ?
                State.TraceResult.ImpactNormal : State.TraceResult.Normal;
            const bool bSupportingNormal = FVector::DotProduct(ContactNormal, -Down) > UE_KINDA_SMALL_NUMBER;
            const bool bLegalDroop = Offset >= -Config.SuspensionMaxDrop - UE_KINDA_SMALL_NUMBER;
            // A direct-force wheel has no native Chaos constraint to recover it
            // after the sweep starts overlapped. Preserve a supporting overlap as
            // a hard-stop contact and use its penetration depth for the barrier.
            const bool bRecoverableOverlap = (Config.SuspensionMode == EAircraftSuspensionMode::DirectForce) &&
                State.TraceResult.bStartPenetrating && bSupportingNormal;
            State.bContactFromPenetration = bRecoverableOverlap;
            State.ContactPenetration = bRecoverableOverlap ?
                FMath::Max(0.0f, State.TraceResult.PenetrationDepth) : 0.0f;
            State.bInContact = State.TraceResult.bBlockingHit && bSupportingNormal &&
                (bLegalDroop || bRecoverableOverlap);
        }
        if (!State.bInContact)
        {
            State.TraceResult = FHitResult();
        }

        if (State.bInContact)
        {
            const FVector ContactPoint = State.TraceResult.ImpactPoint;
            const FVector WheelCenter = State.bContactFromPenetration ? State.WorldLocation :
                AircraftGearMath::WheelCenter(State.TraceResult.Location,
                    State.TraceResult.ImpactPoint, Down, Config.WheelRadius, bSphere);
            if (!State.bContactFromPenetration)
            {
                State.WorldLocation = WheelCenter;
                State.LocalLocation = VehicleWorldTransform.InverseTransformPositionNoScale(WheelCenter);
            }

            // Wheel rolling speed is based on chassis velocity at the wheel
            // center. A moving support is still sampled at its contact point.
            State.WorldVelocity = AircraftGearMath::VelocityAtPoint(
                FVector(Handle->GetV()), FVector(Handle->GetW()), WheelCenter, ChassisCOM);
            if (!State.bContactFromPenetration && State.TraceResult.PhysicsObject)
            {
                if (const Chaos::FGeometryParticleHandle* Support = Chaos::FPhysicsObjectInternalInterface::GetWrite().GetParticle(State.TraceResult.PhysicsObject))
                {
                    if (const Chaos::FKinematicGeometryParticleHandle* MovingSupport = Support->CastToKinematicParticle())
                    {
                        const FTransform SupportTransform(FQuat(Support->GetR()), FVector(Support->GetX()));
                        const Chaos::FPBDRigidParticleHandle* RigidSupport = Support->CastToRigidParticle();
                        const FVector SupportCOM = RigidSupport ? SupportTransform.TransformPosition(FVector(RigidSupport->CenterOfMass())) : SupportTransform.GetLocation();
                        State.WorldVelocity -= AircraftGearMath::VelocityAtPoint(
                            FVector(MovingSupport->GetV()), FVector(MovingSupport->GetW()),
                            ContactPoint, SupportCOM);
                    }
                }
            }
            State.LocalVelocity = VehicleWorldTransform.InverseTransformVectorNoScale(State.WorldVelocity);
        }

        // An overlapped sweep may not provide a useful impact point. It remains
        // excluded from friction, but compression damping uses the captured
        // wheel-center velocity (including chassis angular velocity).

        if (State.bInContact && State.TraceResult.PhysMaterial.IsValid())
        {
            const float MaterialFriction = State.TraceResult.PhysMaterial->Friction;
            State.SurfaceFriction = FMath::IsFinite(MaterialFriction) ? FMath::Max(0.0f, MaterialFriction) : 1.0f;
        }
        else
        {
            State.SurfaceFriction = 1.0f;
        }
    }
}

void FAircraftGearSimulation::ApplySuspensionForces(float DeltaTime, Chaos::FPBDRigidParticleHandle* Handle)
{
    TArray<float> SusForces;
    SusForces.Init(0.0f, WheelSetups.Num());

    for (int32 WheelIdx = 0; WheelIdx < WheelSetups.Num(); ++WheelIdx)
    {
        FGearWheelRuntimeState& State = WheelStates[WheelIdx];
        FGearSuspensionState& SuspState = SuspensionStates[WheelIdx];
        const FAircraftWheelConfig& Config = WheelSetups[WheelIdx].WheelConfig;

        // SECTION 1: Native Chaos suspension constraint target update (matches Epic ChaosWheeledVehicleMovementComponent lines 605-640)
        bool bConstraintActive = false;
        if (Config.SuspensionMode == EAircraftSuspensionMode::NativeChaosConstraint && WheelIdx < ConstraintHandles.Num())
        {
            FPhysicsConstraintHandle& ConstraintHandle = ConstraintHandles[WheelIdx];
            if (ConstraintHandle.IsValid())
            {
                if (Chaos::FSuspensionConstraint* Constraint = static_cast<Chaos::FSuspensionConstraint*>(ConstraintHandle.Constraint))
                {
                    if (Chaos::FSuspensionConstraintPhysicsProxy* Proxy = Constraint->GetProxy<Chaos::FSuspensionConstraintPhysicsProxy>())
                    {
                        Chaos::FVec3 TargetPos;
                        if (State.bInContact)
                        {
                            if (Config.SweepShape == EGearSweepShape::Spherecast)
                            {
                                TargetPos = State.TraceResult.Location;
                            }
                            else
                            {
                                TargetPos = State.TraceResult.ImpactPoint - Config.WheelRadius *
                                    VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionAxis);
                            }
                        }
                        else
                        {
                            // In air: set target at full suspension droop (matches Epic ChaosWheeledVehicleMovementComponent line 688)
                            FVector FullDroopLocal = SuspState.LocalRestPosition + Config.SuspensionAxis * Config.SuspensionMaxDrop;
                            TargetPos = VehicleWorldTransform.TransformPosition(FullDroopLocal);
                        }

                        Chaos::FPhysicsSolver* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>();
                        IPhysicsProxyBase* HitProxy = nullptr;

                        if (Chaos::FPhysicsObjectHandle PhysicsObject = State.TraceResult.PhysicsObject)
                        {
                            HitProxy = Chaos::FPhysicsObjectInterface::GetProxy({ &PhysicsObject, 1 });
                        }

                        if (Solver)
                        {
                            Solver->SetSuspensionTarget(Constraint, TargetPos, State.TraceResult.Normal, State.bInContact, HitProxy);
                            bConstraintActive = true;
                        }
                    }
                }
            }
        }

        // SECTION 2: Suspension spring & damper simulation
        if (State.bInContact)
        {
            const FVector Down = VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionAxis);
            const FVector Rest = VehicleWorldTransform.TransformPosition(SuspState.LocalRestPosition);
            const FVector Center = AircraftGearMath::WheelCenter(State.TraceResult.Location,
                State.TraceResult.ImpactPoint, Down, Config.WheelRadius, Config.SweepShape == EGearSweepShape::Spherecast);
            const float RawDisplacement = State.bContactFromPenetration ?
                Config.SuspensionMaxRaise + State.ContactPenetration :
                AircraftGearMath::SuspensionOffset(Rest, Center, Down);
            const float Displacement = FMath::Clamp(RawDisplacement,
                -Config.SuspensionMaxDrop, Config.SuspensionMaxRaise);
            State.SuspensionOffset = Displacement;
            SuspState.SpringDisplacement = Displacement + Config.SuspensionMaxDrop;

            // Seed landing/reacquisition damping from current velocity, not the stale
            // displacement from a previous runway. Subsequent samples match Chaos' derivative.
            const FVector ContactNormal = State.TraceResult.Normal.IsNearlyZero() ?
                State.TraceResult.ImpactNormal : State.TraceResult.Normal;
            const bool bUseContactVelocity = !State.bWasInContact ||
                State.bContactFromPenetration || State.bWasContactFromPenetration;
            const float Speed = bUseContactVelocity ?
                AircraftGearMath::ContactCompressionSpeed(State.WorldVelocity, ContactNormal, Down) :
                (RawDisplacement - SuspState.LastDisplacement) / DeltaTime;
            SuspState.LastDisplacement = RawDisplacement;
            SuspState.LastSpeed = Speed;
            float SpringForce_N = AircraftGearMath::SpringForce(SuspState.SpringDisplacement,
                Speed, SuspState.EffectiveStiffness_N_cm, SuspState.DampingCoefficient);

            if (Config.SuspensionMode == EAircraftSuspensionMode::DirectForce &&
                (State.bContactFromPenetration || RawDisplacement >= Config.SuspensionMaxRaise))
            {
                const float Penetration = FMath::Max(0.0f,
                    RawDisplacement - Config.SuspensionMaxRaise);
                SpringForce_N = AircraftGearMath::HardstopForce(SpringForce_N,
                    SuspState.RestingForce, SuspState.SprungMass, Penetration, Speed,
                    SuspState.EffectiveStiffness_N_cm, Config.SuspensionDampingRatio);
            }

            State.SpringForce = SpringForce_N;
            State.WheelLoadForce = FMath::Lerp(
                SuspState.RestingForce, SpringForce_N, Config.WheelLoadRatio);
            SusForces[WheelIdx] = State.WheelLoadForce;

            // Apply direct suspension force if constraint is disabled or inactive
            if (!bConstraintActive || Config.SuspensionMode == EAircraftSuspensionMode::DirectForce)
            {
                FVector ForceDir = -VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionAxis);
                FVector ForceVec_UE = ForceDir * (SpringForce_N * 100.0f);
                const FVector ForcePos = Rest - Down * Displacement +
                    VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionForceOffset);
                AddContactForce(Handle, ForceVec_UE, ForcePos, State);
            }
        }
        else
        {
            State.WheelLoadForce = 0.0f;
            State.SpringForce = 0.0f;
            State.SuspensionOffset = -Config.SuspensionMaxDrop;
            SuspState.LastDisplacement = -Config.SuspensionMaxDrop;
            SuspState.LastSpeed = 0.0f;
            SuspState.SpringDisplacement = 0.0f;
        }


        // Visual suspension smoothing filter (matches Epic ChaosWheeledVehicleMovementComponent lines 2874-2878)
        float SmoothMultiplier = 1.0f - (FMath::Clamp(Config.SuspensionSmoothing, 0.0f, 10.0f) / 11.0f);
        State.SmoothedSuspensionOffset += (State.SuspensionOffset - State.SmoothedSuspensionOffset) * SmoothMultiplier;
        State.SmoothedSuspensionOffset = FMath::Clamp(State.SmoothedSuspensionOffset, -Config.SuspensionMaxDrop, Config.SuspensionMaxRaise);
    }

    // Epic's Anti-Roll Bar calculation (ChaosWheeledVehicleMovementComponent line 705-715)
    for (const FResolvedGearAntiRollPair& Pair : AntiRollPairs)
    {
        const int32 Index0 = Pair.FirstWheelIndex;
        const int32 Index1 = Pair.SecondWheelIndex;
        if (!SusForces.IsValidIndex(Index0) || !SusForces.IsValidIndex(Index1))
        {
            continue;
        }

        const float AntiRollForce_N = AircraftGearMath::AntiRollForceNewtons(
            SusForces[Index0], SusForces[Index1], Pair.RollbarScaling);
        if (FMath::Abs(AntiRollForce_N) > 0.01f)
        {
            // Our load is Newtons; Chaos AddForce expects kg*cm/s^2. Convert once, as for the spring force.
            const FVector ForceVector0 = VehicleUpAxis * (AntiRollForce_N * 100.0f);
            const FVector ForceVector1 = VehicleUpAxis * (-AntiRollForce_N * 100.0f);

            const FVector ForcePos0 = VehicleWorldTransform.TransformPosition(
                SuspensionStates[Index0].LocalRestPosition + WheelSetups[Index0].WheelConfig.SuspensionForceOffset);
            const FVector ForcePos1 = VehicleWorldTransform.TransformPosition(
                SuspensionStates[Index1].LocalRestPosition + WheelSetups[Index1].WheelConfig.SuspensionForceOffset);

            AddForceAtPosition(Handle, ForceVector0, ForcePos0);
            AddForceAtPosition(Handle, ForceVector1, ForcePos1);
        }
    }
}

void FAircraftGearSimulation::ProcessSteering(float DeltaTime, const FGearFBWCommand& Command)
{
    const float SteeringCommand = AircraftGearMath::FiniteClamp(Command.SteeringCommand, -1.0f, 1.0f, 0.0f);

    for (int32 i = 0; i < WheelSetups.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;

        if (!FMath::IsFinite(State.SteeringAngle))
        {
            State.SteeringAngle = 0.0f;
        }

        if (Config.bAffectedBySteering)
        {
            // Use speed relative to the contacted support when available. This keeps
            // full steering authority while parked on a moving carrier/deck.
            float ForwardSpeed_cm = VehicleForwardSpeed;
            if (State.bInContact && !State.WorldVelocity.ContainsNaN())
            {
                const FVector RawNormal = State.TraceResult.Normal.IsNearlyZero() ?
                    State.TraceResult.ImpactNormal : State.TraceResult.Normal;
                const FVector GroundNormal = RawNormal.ContainsNaN() ?
                    FVector::ZeroVector : RawNormal.GetSafeNormal();
                FVector GroundForward = FVector::ZeroVector;
                FVector GroundRight = FVector::ZeroVector;
                if (AircraftGearMath::BuildGroundFrame(VehicleForwardAxis,
                    VehicleRightAxis, GroundNormal, GroundForward, GroundRight))
                {
                    ForwardSpeed_cm = FVector::DotProduct(State.WorldVelocity, GroundForward);
                }
            }
            const float AbsForwardSpeed_cm = FMath::Abs(FMath::IsFinite(ForwardSpeed_cm) ? ForwardSpeed_cm : 0.0f);

            // Speed-dependent steering attenuation matching Epic ChaosWheeledVehicleMovementComponent lines 733-741
            float SpeedScale = AircraftGearMath::DefaultSteeringScale(AbsForwardSpeed_cm);
            const FRichCurve* Curve = &SteeringCurves[i];
            if (Curve && !Curve->IsEmpty())
            {
                SpeedScale = AircraftGearMath::FiniteClamp(
                    Curve->Eval(AbsForwardSpeed_cm), 0.0f, 1.0f, SpeedScale);
            }

            const float TargetAngle = SteeringCommand * Config.MaxSteeringAngleDegrees * SpeedScale;
            State.SteeringSpeedScale = SpeedScale;
            State.SteeringTargetAngle = TargetAngle;

            if (Config.SteeringRateDegreesPerSecond > 0.0f && DeltaTime > 0.0001f)
            {
                // Smooth actuator response matching Epic's FVehicleInputRateConfig (RiseRate / FallRate)
                State.SteeringAngle = FMath::FInterpConstantTo(State.SteeringAngle, TargetAngle, DeltaTime, Config.SteeringRateDegreesPerSecond);
            }
            else
            {
                State.SteeringAngle = TargetAngle;
            }
        }
        else
        {
            State.SteeringAngle = 0.0f;
            State.SteeringTargetAngle = 0.0f;
            State.SteeringSpeedScale = 0.0f;
        }
    }
}

void FAircraftGearSimulation::ApplyWheelFrictionForces(float DeltaTime, const FGearFBWCommand& Command, Chaos::FPBDRigidParticleHandle* Handle)
{
    const float VehicleMassPerWheel = FMath::IsFinite(LastParticleMass) ?
        FMath::Max(0.0f, LastParticleMass) / FMath::Max(1, WheelSetups.Num()) : 0.0f;

    for (int32 i = 0; i < WheelSetups.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FGearSuspensionState& SuspState = SuspensionStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;
        const float CommandedBrakePressure = Config.bAffectedByBrake ? ResolveGearBrakePressure(
            Config.BrakeSide, Command.LeftBrakeCommand, Command.RightBrakeCommand) : 0.0f;

        // Contact-only telemetry must never leak from the previous runway sample.
        State.bIsSlipping = false;
        State.SlipMagnitude = 0.0f;
        State.bIsSkidding = false;
        State.SkidMagnitude = 0.0f;
        State.SlipAngle = 0.0f;
        State.bAntiSkidActive = false;
        State.bIsLocked = false;
        State.AppliedBrakeTorqueNm = 0.0f;
        State.AppliedBrakePressure = CommandedBrakePressure;

        if (!FMath::IsFinite(State.AngularVelocityRadPerSecond))
        {
            State.AngularVelocityRadPerSecond = 0.0f;
        }
        if (!FMath::IsFinite(State.AngularPositionRadians))
        {
            State.AngularPositionRadians = 0.0;
        }

        if (!State.bInContact || State.bContactFromPenetration)
        {
            // In air: wheel spin decays gradually or stops if braking
            if (CommandedBrakePressure > 0.01f && Config.bAffectedByBrake)
            {
                State.AngularVelocityRadPerSecond = FMath::FInterpTo(
                    State.AngularVelocityRadPerSecond, 0.0f, DeltaTime, 10.0f);
            }
            else
            {
                State.AngularVelocityRadPerSecond = FMath::FInterpTo(
                    State.AngularVelocityRadPerSecond, 0.0f, DeltaTime, 0.5f);
            }
            State.AngularPositionRadians = AircraftGearMath::IntegrateWrappedAngleRadians(
                State.AngularPositionRadians, State.AngularVelocityRadPerSecond, DeltaTime);
            State.RotationAngleDegrees = AircraftGearMath::AnimationAngleDegrees(
                State.AngularPositionRadians);
            continue;
        }

        // Resolve slip in the contact plane, relative to a moving support.
        const FVector RawGroundNormal = State.TraceResult.Normal.IsNearlyZero() ?
            State.TraceResult.ImpactNormal : State.TraceResult.Normal;
        const FVector GroundZVector = RawGroundNormal.ContainsNaN() ?
            FVector::ZeroVector : RawGroundNormal.GetSafeNormal();
        if (GroundZVector.IsNearlyZero() || State.WorldVelocity.ContainsNaN())
        {
            State.AngularPositionRadians = AircraftGearMath::IntegrateWrappedAngleRadians(
                State.AngularPositionRadians, State.AngularVelocityRadPerSecond, DeltaTime);
            State.RotationAngleDegrees = AircraftGearMath::AnimationAngleDegrees(
                State.AngularPositionRadians);
            continue;
        }

        FVector GroundXVector = FVector::ZeroVector;
        FVector GroundYVector = FVector::ZeroVector;
        if (!AircraftGearMath::BuildGroundFrame(VehicleForwardAxis, VehicleRightAxis,
            GroundZVector, GroundXVector, GroundYVector))
        {
            State.AngularPositionRadians = AircraftGearMath::IntegrateWrappedAngleRadians(
                State.AngularPositionRadians, State.AngularVelocityRadPerSecond, DeltaTime);
            State.RotationAngleDegrees = AircraftGearMath::AnimationAngleDegrees(
                State.AngularPositionRadians);
            continue;
        }
        const FVector GroundVelocity(FVector::DotProduct(State.WorldVelocity, GroundXVector),
            FVector::DotProduct(State.WorldVelocity, GroundYVector), 0.0f);
        const FRotator SteeringRotator(0.f, State.SteeringAngle, 0.f);
        const FVector SteeredLocalVel = SteeringRotator.UnrotateVector(GroundVelocity);

        const float GroundSpeedX = SteeredLocalVel.X;
        const float SafeRadius_cm = FMath::Max(Config.WheelRadius, 1.0f);
        const float SafeRadius_m = SafeRadius_cm * 0.01f;

        // Normal rolling angular velocity without slip (rad/s)
        const float FreeRollAngularVelocityRadS =
            AircraftGearMath::FreeRollingAngularVelocityRadS(GroundSpeedX, SafeRadius_cm);

        // ── Longitudinal Forces (Braking & Rolling Resistance) ──────────
        const float SafeWheelLoad_N = FMath::IsFinite(State.WheelLoadForce) ?
            FMath::Max(0.0f, State.WheelLoadForce) : FMath::Max(0.0f, SuspState.RestingForce);
        const double AvailableGrip = static_cast<double>(SafeWheelLoad_N) *
            Config.FrictionForceMultiplier * State.SurfaceFriction;
        const float AvailableGrip_N = FMath::IsFinite(AvailableGrip) ? static_cast<float>(FMath::Min(
            AvailableGrip, static_cast<double>(TNumericLimits<float>::Max() / 100.0f))) : 0.0f;
        const float LongStopForce_N = AircraftGearMath::StoppingForceMagnitude(
            VehicleMassPerWheel, GroundSpeedX, DeltaTime);
        float LongForce_N = 0.0f;
        const bool bBraking = CommandedBrakePressure > 0.001f && Config.bAffectedByBrake &&
            Config.MaxBrakeTorque > 0.0f;

        if (bBraking)
        {
            const double CommandedTorque = static_cast<double>(CommandedBrakePressure) * Config.MaxBrakeTorque;
            const float CommandedBrakeTorque = FMath::IsFinite(CommandedTorque) ? static_cast<float>(FMath::Min(
                CommandedTorque, static_cast<double>(TNumericLimits<float>::Max()))) : 0.0f;
            const float CommandedBrakeForce_N = static_cast<float>(FMath::Min(
                static_cast<double>(CommandedBrakeTorque) / SafeRadius_m,
                static_cast<double>(TNumericLimits<float>::Max())));
            LongForce_N = -FMath::Sign(GroundSpeedX) *
                FMath::Min(CommandedBrakeForce_N, LongStopForce_N);
        }
        else
        {
            // Rolling resistance (subtle drag)
            const float RollingResistance_N = 0.015f * SafeWheelLoad_N;
            LongForce_N = -FMath::Sign(GroundSpeedX) *
                FMath::Min(RollingResistance_N, LongStopForce_N);
        }

        // ── Lateral Forces (Cornering & Sideslip) ────────────────────────
        // Calculate slip angle in radians matching Epic VehicleUtility::CalculateSlipAngle
        float SlipAngle_rad = 0.0f;
        const float LatSpeedThreshold_cm = 5.0f; // 0.05 m/s = 5 cm/s
        if (FMath::Abs(SteeredLocalVel.Y) > LatSpeedThreshold_cm)
        {
            SlipAngle_rad = FMath::Abs(FMath::Atan2(SteeredLocalVel.Y, GroundSpeedX));
            if (SlipAngle_rad > HALF_PI)
            {
                SlipAngle_rad = UE_PI - SlipAngle_rad;
            }
        }
        State.SlipAngle = FMath::RadiansToDegrees(SlipAngle_rad);

        // Cornering stiffness scaling: Config.CorneringStiffness * 100.0f in Newtons (default 1000 -> 100,000 N/rad)
        const double BaseCorneringStiffness = static_cast<double>(Config.CorneringStiffness) * 100.0;
        float CorneringStiffness_N = FMath::IsFinite(BaseCorneringStiffness) ? static_cast<float>(FMath::Min(
            BaseCorneringStiffness, static_cast<double>(TNumericLimits<float>::Max()))) : 0.0f;

        // For unsteered rear wheels during low-speed taxiing, apply scrub compliance so the tail can swing smoothly around turns
        if (!Config.bAffectedBySteering)
        {
            const float TaxiSpeedThreshold_cm = 1500.0f; // ~15 m/s = 30 knots
            const float AbsContactForwardSpeed = FMath::Abs(GroundSpeedX);
            if (AbsContactForwardSpeed < TaxiSpeedThreshold_cm)
            {
                const float ScrubScale = FMath::Lerp(0.35f, 1.0f,
                    AbsContactForwardSpeed / TaxiSpeedThreshold_cm);
                CorneringStiffness_N *= ScrubScale;
            }
        }

        float LatForce_N = 0.0f;
        const FRichCurve* LateralCurve = &LateralSlipCurves[i];
        if (LateralCurve && !LateralCurve->IsEmpty())
        {
            // Matches Epic WheelSystem.cpp line 161 (X is degrees, Y scaled to Newtons)
            const double CurveForce_N = static_cast<double>(LateralCurve->Eval(State.SlipAngle)) * 100.0;
            LatForce_N = FMath::IsFinite(CurveForce_N) ? FMath::Max(0.0f, static_cast<float>(FMath::Min(
                CurveForce_N, static_cast<double>(TNumericLimits<float>::Max())))) : 0.0f;
        }
        else
        {
            // Matches Epic WheelSystem.cpp line 157: Abs(SlipAngle) * CorneringStiffness without artificial 8-degree clamp
            const double LinearCorneringForce = static_cast<double>(SlipAngle_rad) * CorneringStiffness_N;
            LatForce_N = FMath::IsFinite(LinearCorneringForce) ? static_cast<float>(FMath::Min(
                LinearCorneringForce, static_cast<double>(TNumericLimits<float>::Max()))) : 0.0f;
        }

        // Low-speed stopping clamp to prevent lateral jitter/chatter during taxiing (matches Epic WheelSystem.cpp line 150 & 164)
        // Uses vehicle mass per wheel matching Epic's MassPerWheel = RigidHandle->M() / NumWheels
        const float LatStopForce_N = AircraftGearMath::StoppingForceMagnitude(
            VehicleMassPerWheel, SteeredLocalVel.Y, DeltaTime);
        if (LatForce_N > LatStopForce_N)
        {
            LatForce_N = LatStopForce_N;
        }

        // Direction: oppose lateral slip velocity (matches Epic WheelSystem.cpp lines 168-171)
        if (SteeredLocalVel.Y > 0.0f)
        {
            LatForce_N = -LatForce_N;
        }

        State.bIsSkidding = State.SlipAngle > Config.SkidThreshold;
        State.SkidMagnitude = State.SlipAngle;

        // ── Anti-Skid and Friction Circle (Grip Limit) ───────────────────
        // Aircraft anti-skid releases longitudinal brake force first so that
        // cornering authority is preserved. Below its cutout speed, braking
        // falls back to the ordinary tire limit so the wheel can lock at rest.
        const bool bAntiSkidOperational = bBraking &&
            AircraftGearMath::IsAntiSkidOperational(Config.bAntiSkidEnabled,
                GroundSpeedX, Config.AntiSkidMinimumSpeedKnots);
        if (bAntiSkidOperational)
        {
            State.bAntiSkidActive = AircraftGearMath::ApplyAntiSkidBrakeLimit(
                AvailableGrip_N, LatForce_N, LongForce_N);
        }

        // Any demand still outside the grip circle is tire skid rather than
        // brake lock, and receives the configured skid-grip retention once.
        const bool bFrictionClipped = AircraftGearMath::ApplyFrictionCircle(
            AvailableGrip_N, Config.SideSlipModifier, LongForce_N, LatForce_N);
        if (bBraking)
        {
            State.bIsLocked = FMath::Abs(GroundSpeedX) <= 1.0f ||
                (!bAntiSkidOperational && bFrictionClipped);
            const double AppliedBrakeTorque = static_cast<double>(FMath::Abs(LongForce_N)) *
                SafeRadius_m;
            State.AppliedBrakeTorqueNm = FMath::IsFinite(AppliedBrakeTorque) ?
                static_cast<float>(FMath::Min(AppliedBrakeTorque,
                    static_cast<double>(TNumericLimits<float>::Max()))) : 0.0f;
        }

        // Resolve wheel spin only after the combined grip result is known. The
        // former ordering reported a lock but had already animated a free wheel.
        if (State.bIsLocked)
        {
            State.AngularVelocityRadPerSecond = FMath::Abs(GroundSpeedX) <= 1.0f ?
                0.0f : AircraftGearMath::ResolveLockedAngularVelocityRadS(
                    State.AngularVelocityRadPerSecond,
                    FreeRollAngularVelocityRadS, DeltaTime);
        }
        else
        {
            State.AngularVelocityRadPerSecond = FreeRollAngularVelocityRadS;
        }

        const float WheelLinearSpeed = State.AngularVelocityRadPerSecond * SafeRadius_cm;
        const float SpeedDifference = FMath::Abs(GroundSpeedX - WheelLinearSpeed);
        State.SlipMagnitude = FMath::Abs(GroundSpeedX) > 10.0f ?
            (SpeedDifference / FMath::Abs(GroundSpeedX)) * 100.0f : 0.0f;
        State.bIsSlipping = State.SlipMagnitude > Config.SlipThreshold;

        // Integrate wheel spin after lock/anti-skid resolution.
        State.AngularPositionRadians = AircraftGearMath::IntegrateWrappedAngleRadians(
            State.AngularPositionRadians, State.AngularVelocityRadPerSecond, DeltaTime);
        State.RotationAngleDegrees = AircraftGearMath::AnimationAngleDegrees(
            State.AngularPositionRadians);

        // ── World Force Application ─────────────────────────────────────
        // A passive wheel uses the same orthonormal rotation for velocity and force.
        // The former high-angle guidance injected forces after the grip limit.
        const FVector LocalFrictionForce = SteeringRotator.RotateVector(FVector(LongForce_N, LatForce_N, 0.0f));
        FMatrix GroundMat(GroundXVector, GroundYVector, GroundZVector, FVector::ZeroVector);

        FVector WorldFrictionForce = GroundMat.TransformVector(LocalFrictionForce);

        // Scale by 100.0f to convert from Newtons to UE force units
        FVector WorldFrictionForce_UE = WorldFrictionForce * 100.0f;
        if (!WorldFrictionForce_UE.ContainsNaN())
        {
            AddContactForce(Handle, WorldFrictionForce_UE, State.TraceResult.ImpactPoint, State);
        }
    }
}

void FAircraftGearSimulation::FillOutput(FGearResultOutput& Output) const
{
    int32 NumWheels = WheelSetups.Num();
    Output.Wheels.SetNum(NumWheels);

    Output.bAnyWheelOnGround = false;
    Output.GroundSupportRatio = 0.0f;
    Output.NumWheelsOnGround = 0;
    Output.AppliedSteeringCommand = LastSteeringCommand;
    Output.AppliedLeftBrakePressure = LastAppliedLeftBrakePressure;
    Output.AppliedRightBrakePressure = LastAppliedRightBrakePressure;
    Output.bParkingBrakeCommand = bLastParkingBrakeCommand;
    Output.EffectiveGravityMagnitude = LastGravityMagnitude;

    float TotalExpectedLoad_N = 0.0f;
    float SupportedExpectedLoad_N = 0.0f;
    int32 NumCleanContacts = 0;

    for (int32 i = 0; i < NumWheels; ++i)
    {
        const FGearWheelRuntimeState& State = WheelStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;
        FWheelResultOutput& OutWheel = Output.Wheels[i];

        OutWheel.bInContact = State.bInContact;
        OutWheel.SteeringAngle = State.SteeringAngle;
        OutWheel.SteeringTargetAngle = State.SteeringTargetAngle;
        OutWheel.SteeringSpeedScale = State.SteeringSpeedScale;
        OutWheel.RotationAngleDegrees = State.RotationAngleDegrees;
        OutWheel.AngularVelocityRadPerSecond = State.AngularVelocityRadPerSecond;
        OutWheel.SuspensionOffset = State.SmoothedSuspensionOffset;
        OutWheel.WheelRadius = Config.WheelRadius;
        OutWheel.SpringForce = State.SpringForce;
        OutWheel.WheelLoadForce = State.WheelLoadForce;
        OutWheel.SlipAngle = State.SlipAngle;
        OutWheel.bIsSlipping = State.bIsSlipping;
        OutWheel.SlipMagnitude = State.SlipMagnitude;
        OutWheel.bIsSkidding = State.bIsSkidding;
        OutWheel.SkidMagnitude = State.SkidMagnitude;
        OutWheel.SkidNormal = State.bInContact && !State.WorldVelocity.ContainsNaN() ?
            State.WorldVelocity.GetSafeNormal() : FVector::ZeroVector;
        OutWheel.AppliedBrakeTorqueNm = State.AppliedBrakeTorqueNm;
        OutWheel.AppliedBrakePressure = State.AppliedBrakePressure;
        OutWheel.bAntiSkidActive = State.bAntiSkidActive;
        OutWheel.bIsLocked = State.bIsLocked;
        OutWheel.ContactPoint = State.TraceResult.ImpactPoint;
        OutWheel.HitLocation = State.TraceResult.Location;
        OutWheel.TraceStart = State.TraceStart;
        OutWheel.TraceEnd = State.TraceEnd;
        OutWheel.HitNormal = State.TraceResult.ImpactNormal.IsNearlyZero() ? State.TraceResult.Normal : State.TraceResult.ImpactNormal;

        const float ExpectedLoad_N = SuspensionStates.IsValidIndex(i) &&
            FMath::IsFinite(SuspensionStates[i].RestingForce) ?
            FMath::Max(0.0f, SuspensionStates[i].RestingForce) : 0.0f;
        TotalExpectedLoad_N += ExpectedLoad_N;

        if (State.bInContact)
        {
            Output.bAnyWheelOnGround = true;
            Output.NumWheelsOnGround++;

            // Penetration recovery can keep suspension support alive, but it is not
            // a stable tire contact for handing yaw control from flight to the gear.
            if (!State.bContactFromPenetration)
            {
                SupportedExpectedLoad_N += ExpectedLoad_N;
                ++NumCleanContacts;
            }
        }
    }

    Output.GroundSupportRatio = AircraftGearMath::GroundSupportRatio(
        SupportedExpectedLoad_N, TotalExpectedLoad_N, NumCleanContacts, NumWheels);
}

bool FAircraftGearSimulation::IsAnyWheelOnGround() const
{
    for (const FGearWheelRuntimeState& State : WheelStates)
    {
        if (State.bInContact) return true;
    }
    return false;
}

bool FAircraftGearSimulation::LocateBoneOffset(USkeletalMeshComponent* Mesh, FName BoneName, FVector& OutOffset)
{
    if (!Mesh || !Mesh->GetSkinnedAsset() || !Mesh->GetBodyInstance())
    {
        UE_LOG(LogTemp, Warning, TEXT("LocateBoneOffset: Invalid mesh or body instance."));
        return false;
    }

    UBodySetup* BodySetup = Mesh->GetBodyInstance()->GetBodySetup();
    if (!BodySetup)
    {
        UE_LOG(LogTemp, Warning, TEXT("LocateBoneOffset: Invalid body setup."));
        return false;
    }

    int32 BoneIndex = Mesh->GetBoneIndex(BoneName);
    if (BoneIndex == INDEX_NONE)
    {
        UE_LOG(LogTemp, Warning, TEXT("LocateBoneOffset: Bone %s not found."), *BoneName.ToString());
        return false;
    }

    const FVector BonePosition = Mesh->GetSkinnedAsset()->GetComposedRefPoseMatrix(BoneName).GetOrigin();
    const FTransform RootReference(Mesh->GetSkinnedAsset()->GetComposedRefPoseMatrix(BodySetup->BoneName));
    // Scale positions in component space before removing the root reference rotation.
    // Both root translation and wheel position must be scaled in the same frame.
    OutOffset = RootReference.GetRotation().UnrotateVector(
        (BonePosition - RootReference.GetTranslation()) * Mesh->GetComponentScale());
    return true;
}

void FAircraftGearSimulation::ComputeSprungMasses(const TArray<FVector>& WheelPositions, const FVector& LocalCOM, float TotalMass, TArray<float>& OutSprungMasses)
{
    if (!AircraftGearMath::ComputeSprungMasses(WheelPositions, LocalCOM, TotalMass, OutSprungMasses))
    {
        UE_LOG(LogTemp, Warning, TEXT("Landing gear cannot balance the configured COM using positive wheel loads; using equal masses for damping/load estimates. Check wheel layout and COM."));
    }
}

void FAircraftGearSimulation::AddForceAtPosition(Chaos::FPBDRigidParticleHandle* Handle, const FVector& Force, const FVector& Position) const
{
    if (!Handle) return;

    FVector COM = VehicleWorldTransform.TransformPosition(FVector(Handle->CenterOfMass()));
    FVector Torque = FVector::CrossProduct(Position - COM, Force);

    Handle->AddForce(Chaos::FVec3(Force), false);
    Handle->AddTorque(Chaos::FVec3(Torque), false);
}

void FAircraftGearSimulation::AddContactForce(Chaos::FPBDRigidParticleHandle* Handle, const FVector& Force,
    const FVector& Position, const FGearWheelRuntimeState& State) const
{
    AddForceAtPosition(Handle, Force, Position);
    // An initially-overlapped sweep does not have a reliable impact point for a
    // dynamic support reaction. The chassis hard stop remains authoritative;
    // wait for a clean trace before applying equal-and-opposite support force.
    if (State.bContactFromPenetration) return;
    if (!State.TraceResult.PhysicsObject) return;
    Chaos::FPBDRigidParticleHandle* Support = Chaos::FPhysicsObjectInternalInterface::GetWrite().GetRigidParticle(State.TraceResult.PhysicsObject);
    if (!Support || Support == Handle || Support->ObjectState() != Chaos::EObjectStateType::Dynamic) return;
    const FTransform SupportTransform(FQuat(Support->GetR()), FVector(Support->GetX()));
    const FVector SupportCOM = SupportTransform.TransformPosition(FVector(Support->CenterOfMass()));
    const FVector Reaction = -Force;
    Support->AddForce(Chaos::FVec3(Reaction), false);
    Support->AddTorque(Chaos::FVec3(FVector::CrossProduct(State.TraceResult.ImpactPoint - SupportCOM, Reaction)), false);
}
