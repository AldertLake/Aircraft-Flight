// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "AircraftGearSystem.h"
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
#include "SuspensionUtility.h"

void FAircraftGearSimulation::Initialize(const TArray<FAircraftWheelSetup>& InSetups, USkeletalMeshComponent* Mesh, const FCollisionResponseContainer* InTraceResponses)
{
    WheelSetups = InSetups;
    int32 NumWheels = WheelSetups.Num();
    
    WheelStates.SetNumZeroed(NumWheels);
    SuspensionStates.SetNumZeroed(NumWheels);
    Axles.Empty();
    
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

        // Calculate Center of Mass relative to root body space (matches Epic Chaos Vehicles)
        if (Mesh->GetBodyInstance()->BodySetup.IsValid() && Mesh->GetSkinnedAsset())
        {
            FVector WorldCOM = Mesh->GetBodyInstance()->GetCOMPosition();
            FVector MeshLocalCOM = Mesh->GetComponentTransform().InverseTransformPosition(WorldCOM);
            FMatrix RootBodyMTX = Mesh->GetSkinnedAsset()->GetComposedRefPoseMatrix(Mesh->GetBodyInstance()->BodySetup->BoneName);
            LocalCOM = RootBodyMTX.InverseTransformPosition(MeshLocalCOM);
        }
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

    TMap<EGearAxleType, FGearAxle> AxleMap;

    for (int32 i = 0; i < NumWheels; ++i)
    {
        const FAircraftWheelSetup& Setup = WheelSetups[i];
        
        FVector BoneOffset = FVector::ZeroVector;
        LocateBoneOffset(Mesh, Setup.BoneName, BoneOffset);
        
        SuspensionStates[i].LocalRestPosition = BoneOffset + Setup.AdditionalOffset + Setup.WheelConfig.Offset;
        WheelPositions.Add(SuspensionStates[i].LocalRestPosition);
        
        SuspensionStates[i].MaxLength = Setup.WheelConfig.SuspensionMaxRaise + Setup.WheelConfig.SuspensionMaxDrop;
        SuspensionStates[i].TraceLength = SuspensionStates[i].MaxLength + Setup.WheelConfig.WheelRadius;

        if (Setup.WheelConfig.AxleType != EGearAxleType::Undefined)
        {
            FGearAxle& Axle = AxleMap.FindOrAdd(Setup.WheelConfig.AxleType);
            Axle.WheelIndices.Add(i);
            Axle.RollbarScaling = Setup.WheelConfig.RollbarScaling;
        }
    }
    
    for (auto& Pair : AxleMap)
    {
        Axles.Add(Pair.Value);
    }
    
    TArray<float> SprungMasses;
    ComputeSprungMasses(WheelPositions, LocalCOM, TotalMass, SprungMasses);
    
    for (int32 i = 0; i < NumWheels; ++i)
    {
        SuspensionStates[i].SprungMass = SprungMasses[i];
        
        float Mass = FMath::Max(0.001f, SprungMasses[i]);
        // Resting force in Newtons: balances gravity at rest
        SuspensionStates[i].RestingForce = Mass * 9.80665f;

        // Static sag stiffness: at resting equilibrium (SuspensionOffset = 0), spring force equals RestingForce
        float StaticSag_cm = FMath::Max(WheelSetups[i].WheelConfig.SuspensionMaxDrop, 1.0f);
        float DynamicStiffness_N_cm = SuspensionStates[i].RestingForce / StaticSag_cm;
        float ConfigStiffness_N_cm = WheelSetups[i].WheelConfig.SpringRate * 0.01f;
        float EffectiveStiffness_N_cm = FMath::Max(DynamicStiffness_N_cm, ConfigStiffness_N_cm);

        // Effective stiffness in N/m for natural frequency and Chaos native constraints: 1 N/cm = 100 N/m
        float EffectiveStiffness_N_m = EffectiveStiffness_N_cm * 100.0f;
        SuspensionStates[i].EffectiveStiffness_N_cm = EffectiveStiffness_N_cm;
        SuspensionStates[i].EffectiveStiffness_N_m = EffectiveStiffness_N_m;
        SuspensionStates[i].NaturalFrequency = FMath::Sqrt(EffectiveStiffness_N_m / Mass);
        // Damping coefficient in N/(cm/s)
        SuspensionStates[i].DampingCoefficient = 0.2f * WheelSetups[i].WheelConfig.SuspensionDampingRatio * FMath::Sqrt(EffectiveStiffness_N_cm * Mass);
    }
    
    bInitialized = true;
}

void FAircraftGearSimulation::FixupSkeletalMesh(USkeletalMeshComponent* Mesh)
{
    if (!Mesh) return;
    
    UPhysicsAsset* PhysicsAsset = Mesh->GetPhysicsAsset();
    if (!PhysicsAsset)
    {
        UE_LOG(LogTemp, Warning, TEXT("FAircraftGearSimulation::FixupSkeletalMesh: Mesh has no Physics Asset."));
        return;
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
    FBodyInstance* TargetInstance = Mesh->GetBodyInstance();
    if (TargetInstance)
    {
        FPhysicsCommand::ExecuteWrite(TargetInstance->GetPhysicsActor(), [&](const FPhysicsActorHandle& Chassis)
        {
            for (int32 WheelIdx = 0; WheelIdx < WheelSetups.Num() && WheelIdx < SuspensionStates.Num(); ++WheelIdx)
            {
                const FAircraftWheelSetup& WheelSetup = WheelSetups[WheelIdx];
                const FVector LocalWheel = SuspensionStates[WheelIdx].LocalRestPosition;
                FPhysicsConstraintHandle ConstraintHandle = FPhysicsInterface::CreateSuspension(Chassis, LocalWheel);

                if (ConstraintHandle.IsValid())
                {
                    ConstraintHandles.Add(ConstraintHandle);
                    if (Chaos::FSuspensionConstraint* Constraint = static_cast<Chaos::FSuspensionConstraint*>(ConstraintHandle.Constraint))
                    {
                        Constraint->SetHardstopStiffness(1.0f);
                        // Scale spring stiffness to true aircraft mass/load capacity (in Chaos constraint units)
                        float Stiffness = SuspensionStates[WheelIdx].EffectiveStiffness_N_m * 0.25f;
                        if (Stiffness <= 0.0f)
                        {
                            Stiffness = WheelSetup.WheelConfig.SpringRate * 100.0f * 0.25f;
                        }
                        Constraint->SetSpringStiffness(Stiffness);
                        Constraint->SetSpringPreload(SuspensionStates[WheelIdx].RestingForce * 0.01f);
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

void FAircraftGearSimulation::Simulate(float DeltaTime, const FGearAsyncInput& Input, Chaos::FPBDRigidParticleHandle* Handle, UWorld* World)
{
    if (!bInitialized || !Handle || !World)
    {
        return;
    }

    if (!Input.bGearDown)
    {
        for (int32 WheelIdx = 0; WheelIdx < WheelStates.Num(); ++WheelIdx)
        {
            WheelStates[WheelIdx].bInContact = false;
            WheelStates[WheelIdx].SuspensionOffset = 0.0f; // Flush rest position inside wheel bays
            WheelStates[WheelIdx].SmoothedSuspensionOffset = 0.0f;
            WheelStates[WheelIdx].AngularVelocity = 0.0f;
            WheelStates[WheelIdx].SteeringAngle = 0.0f;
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
    ProcessSteering(DeltaTime, Input);
    ApplyWheelFrictionForces(DeltaTime, Input, Handle);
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
        State.WorldLocation = VehicleWorldTransform.TransformPosition(LocalPos);

        FVector R = State.WorldLocation - COM;
        State.WorldVelocity = LinVel + FVector::CrossProduct(AngVel, R);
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

        float SafetyMargin = Config.RaycastSafetyMargin;
        // Trace starts with configurable safety margin above max raise
        FVector TraceStart = VehicleWorldTransform.TransformPosition(
            SuspState.LocalRestPosition - Config.SuspensionAxis * (Config.SuspensionMaxRaise + SafetyMargin));
        // Trace ends below full extension + wheel radius
        FVector TraceEnd = VehicleWorldTransform.TransformPosition(
            SuspState.LocalRestPosition + Config.SuspensionAxis * (Config.SuspensionMaxDrop + Config.WheelRadius));

        State.bInContact = false;
        State.TraceResult = FHitResult();

        if (Config.SweepShape == EGearSweepShape::Raycast)
        {
            State.bInContact = World->LineTraceSingleByChannel(State.TraceResult, TraceStart, TraceEnd, SpringCollisionChannel, TraceParams, TraceResponseParams);
            if (!State.bInContact)
            {
                State.bInContact = World->LineTraceSingleByChannel(State.TraceResult, TraceStart, TraceEnd, ECollisionChannel::ECC_Visibility, TraceParams, TraceResponseParams);
            }
        }
        else
        {
            FCollisionShape SphereShape = FCollisionShape::MakeSphere(Config.WheelRadius);
            // Offset sweep start along trace normal to ensure exact alignment without geometric shearing on raked struts (matches Epic line 474 & 484)
            FVector TraceNormal = (TraceStart - TraceEnd).GetSafeNormal();
            FVector SweepStart = TraceStart + TraceNormal * Config.WheelRadius;
            State.bInContact = World->SweepSingleByChannel(State.TraceResult, SweepStart, TraceEnd, FQuat::Identity, SpringCollisionChannel, SphereShape, TraceParams, TraceResponseParams);
            if (!State.bInContact)
            {
                State.bInContact = World->SweepSingleByChannel(State.TraceResult, SweepStart, TraceEnd, FQuat::Identity, ECollisionChannel::ECC_Visibility, SphereShape, TraceParams, TraceResponseParams);
            }
        }

        if (State.bInContact && State.TraceResult.PhysMaterial.IsValid())
        {
            State.SurfaceFriction = State.TraceResult.PhysMaterial->Friction;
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
        if (!Config.bDisableConstraintSuspension && WheelIdx < ConstraintHandles.Num())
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
                                TargetPos = State.TraceResult.ImpactPoint + (Config.WheelRadius * VehicleUpAxis);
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
            // Epic's displacement formulation (SuspensionSystem.h lines 124-140):
            // InLength is trace hit distance; subtract safety margin and radius to find compression from full droop
            float InLength = State.TraceResult.Distance;
            float RadiusOffset = (Config.SweepShape == EGearSweepShape::Raycast) ? Config.WheelRadius : 0.0f;
            float DisplacementInput = FMath::Max(0.0f, InLength - Config.RaycastSafetyMargin - RadiusOffset);
            float MaxTravel = SuspState.MaxLength;
            float SpringDisplacement = FMath::Clamp(MaxTravel - DisplacementInput, 0.0f, MaxTravel);

            // SuspensionOffset: offset from resting position [-MaxDrop, +MaxRaise] (0 = resting sag on ground)
            float Displacement = SpringDisplacement - Config.SuspensionMaxDrop;
            State.SuspensionOffset = Displacement;

            float Speed = (Displacement - SuspState.LastDisplacement) / FMath::Max(DeltaTime, 0.0001f);
            SuspState.LastDisplacement = Displacement;
            SuspState.LastSpeed = Speed;

            // Spring force (Newtons): SpringDisplacement * EffectiveStiffness_N_cm equals RestingForce at static sag
            float SpringForce_N = SpringDisplacement * SuspState.EffectiveStiffness_N_cm + (SuspState.DampingCoefficient * Speed);

            // Progressive bump stop beyond 70% of max raise to cushion heavy sink-rate touchdowns
            if (Displacement > Config.SuspensionMaxRaise * 0.7f)
            {
                float BumpExcess = Displacement - (Config.SuspensionMaxRaise * 0.7f);
                float BumpFraction = BumpExcess / FMath::Max(Config.SuspensionMaxRaise * 0.3f, 1.0f);
                SpringForce_N += SuspState.RestingForce * 4.0f * (BumpFraction * BumpFraction);
            }

            SpringForce_N = FMath::Max(SpringForce_N, 0.0f);
            State.SpringForce = SpringForce_N;
            SusForces[WheelIdx] = SpringForce_N;

            State.WheelLoadForce = FMath::Lerp(SuspState.RestingForce, SpringForce_N, Config.WheelLoadRatio);
            
            // Apply direct suspension force if constraint is disabled or inactive
            if (!bConstraintActive || Config.bDisableConstraintSuspension)
            {
                FVector ForceDir = -VehicleWorldTransform.TransformVector(Config.SuspensionAxis);
                FVector ForceVec_UE = ForceDir * (SpringForce_N * 100.0f);
                FVector ForcePos = VehicleWorldTransform.TransformPosition(SuspState.LocalRestPosition + Config.SuspensionForceOffset);
                AddForceAtPosition(Handle, ForceVec_UE, ForcePos);
            }
        }
        else
        {
            State.WheelLoadForce = 0.0f;
            State.SpringForce = 0.0f;
            State.SuspensionOffset = -Config.SuspensionMaxDrop;
            SuspState.LastDisplacement = -Config.SuspensionMaxDrop;
            SuspState.LastSpeed = 0.0f;
        }

        // Visual suspension smoothing filter (matches Epic ChaosWheeledVehicleMovementComponent lines 2874-2878)
        float SmoothMultiplier = 1.0f - (FMath::Clamp(Config.SuspensionSmoothing, 0.0f, 10.0f) / 11.0f);
        State.SmoothedSuspensionOffset += (State.SuspensionOffset - State.SmoothedSuspensionOffset) * SmoothMultiplier;
        State.SmoothedSuspensionOffset = FMath::Clamp(State.SmoothedSuspensionOffset, -Config.SuspensionMaxDrop, Config.SuspensionMaxRaise);
    }

    // Epic's Anti-Roll Bar calculation (ChaosWheeledVehicleMovementComponent line 705-715)
    for (const FGearAxle& Axle : Axles)
    {
        if (Axle.WheelIndices.Num() == 2)
        {
            int32 Index0 = Axle.WheelIndices[0];
            int32 Index1 = Axle.WheelIndices[1];

            float ForceDiffOnAxle = SusForces[Index0] - SusForces[Index1];
            if (FMath::Abs(ForceDiffOnAxle) > 0.01f && Axle.RollbarScaling > 0.001f)
            {
                float FV = Axle.RollbarScaling;
                // Matches Epic lines 706-708: Index0 receives +FV (upward restoring force), Index1 receives -FV (downward restoring force)
                FVector ForceVector0 = VehicleUpAxis * (ForceDiffOnAxle * FV * 100.0f);
                FVector ForceVector1 = VehicleUpAxis * (ForceDiffOnAxle * -FV * 100.0f);

                FVector ForcePos0 = VehicleWorldTransform.TransformPosition(SuspensionStates[Index0].LocalRestPosition + WheelSetups[Index0].WheelConfig.SuspensionForceOffset);
                FVector ForcePos1 = VehicleWorldTransform.TransformPosition(SuspensionStates[Index1].LocalRestPosition + WheelSetups[Index1].WheelConfig.SuspensionForceOffset);

                AddForceAtPosition(Handle, ForceVector0, ForcePos0);
                AddForceAtPosition(Handle, ForceVector1, ForcePos1);
            }
        }
    }
}

void FAircraftGearSimulation::ProcessSteering(float DeltaTime, const FGearAsyncInput& Input)
{
    const float AbsForwardSpeed_cm = FMath::Abs(VehicleForwardSpeed);

    for (int32 i = 0; i < WheelSetups.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;

        if (Config.bAffectedBySteering)
        {
            // Speed-dependent steering attenuation matching Epic ChaosWheeledVehicleMovementComponent lines 733-741
            float SpeedScale = 1.0f;
            const FRichCurve* Curve = Config.SteeringSpeedCurve.GetRichCurveConst();
            if (Curve && !Curve->IsEmpty())
            {
                SpeedScale = FMath::Clamp(Curve->Eval(AbsForwardSpeed_cm), 0.0f, 1.0f);
            }
            else
            {
                // Epic's standard default SpeedVsSteeringCurve:
                // 0 cm/s (0 mph) -> 1.0, 894 cm/s (20 mph) -> 0.8, 2682 cm/s (60 mph) -> 0.4, 5364 cm/s (120 mph) -> 0.3
                if (AbsForwardSpeed_cm <= 894.0f)
                {
                    SpeedScale = FMath::Lerp(1.0f, 0.8f, AbsForwardSpeed_cm / 894.0f);
                }
                else if (AbsForwardSpeed_cm <= 2682.0f)
                {
                    SpeedScale = FMath::Lerp(0.8f, 0.4f, (AbsForwardSpeed_cm - 894.0f) / (2682.0f - 894.0f));
                }
                else if (AbsForwardSpeed_cm <= 5364.0f)
                {
                    SpeedScale = FMath::Lerp(0.4f, 0.3f, (AbsForwardSpeed_cm - 2682.0f) / (5364.0f - 2682.0f));
                }
                else
                {
                    SpeedScale = 0.3f;
                }
            }

            const float TargetAngle = Input.TillerInput * Config.MaxSteerAngle * SpeedScale;

            if (Config.SteeringRate > 0.0f && DeltaTime > 0.0001f)
            {
                // Smooth actuator response matching Epic's FVehicleInputRateConfig (RiseRate / FallRate)
                State.SteeringAngle = FMath::FInterpConstantTo(State.SteeringAngle, TargetAngle, DeltaTime, Config.SteeringRate);
            }
            else
            {
                State.SteeringAngle = TargetAngle;
            }
        }
        else
        {
            State.SteeringAngle = 0.0f;
        }
    }
}

void FAircraftGearSimulation::ApplyWheelFrictionForces(float DeltaTime, const FGearAsyncInput& Input, Chaos::FPBDRigidParticleHandle* Handle)
{
    for (int32 i = 0; i < WheelSetups.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FGearSuspensionState& SuspState = SuspensionStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;

        if (!State.bInContact)
        {
            // In air: wheel spin decays gradually or stops if braking
            if (Input.BrakeInput > 0.01f && Config.bAffectedByBrake)
            {
                State.AngularVelocity = FMath::FInterpTo(State.AngularVelocity, 0.0f, DeltaTime, 10.0f);
            }
            else
            {
                State.AngularVelocity = FMath::FInterpTo(State.AngularVelocity, 0.0f, DeltaTime, 0.5f);
            }
            State.AngularPosition += (double)State.AngularVelocity * DeltaTime;
            State.RotationAngle = -1.0f * (float)FMath::RadiansToDegrees(State.AngularPosition);
            continue;
        }

        // Steered velocity: project local velocity into wheel heading coordinate frame matching Epic lines 524-525
        const FRotator SteeringRotator(0.f, State.SteeringAngle, 0.f);
        const FVector SteeredLocalVel = SteeringRotator.UnrotateVector(State.LocalVelocity);

        const float GroundSpeedX = SteeredLocalVel.X;
        const float SafeRadius_cm = FMath::Max(Config.WheelRadius, 1.0f);
        const float SafeRadius_m = SafeRadius_cm * 0.01f;

        // Normal rolling angular velocity without slip (rad/s)
        const float FreeRollAngVel = GroundSpeedX / SafeRadius_cm;

        // ── Longitudinal Forces (Braking & Rolling Resistance) ──────────
        const float AvailableGrip_N = State.WheelLoadForce * Config.FrictionForceMultiplier * State.SurfaceFriction;
        float LongForce_N = 0.0f;
        State.bABSActivated = false;
        State.bIsLocked = false;
        State.BrakeTorque = 0.0f;

        if (Input.BrakeInput > 0.001f && Config.bAffectedByBrake)
        {
            float CommandedBrakeTorque = Input.BrakeInput * Config.MaxBrakeTorque;
            float MaxBrakeForce_N = CommandedBrakeTorque / SafeRadius_m;

            // Longitudinal slip calculation
            float WheelLinearSpeed = State.AngularVelocity * SafeRadius_cm;
            float SpeedDiff = FMath::Abs(GroundSpeedX - WheelLinearSpeed);
            float SlipRatio = (FMath::Abs(GroundSpeedX) > 10.0f) ? (SpeedDiff / FMath::Abs(GroundSpeedX)) * 100.0f : 0.0f;
            State.SlipMagnitude = SlipRatio;

            // ABS Logic: modulate brake torque if slip exceeds threshold
            if (Config.bABSEnabled && SlipRatio > Config.SlipThreshold)
            {
                State.bABSActivated = true;
                CommandedBrakeTorque = FMath::Min(CommandedBrakeTorque, AvailableGrip_N * SafeRadius_m * 0.98f);
                MaxBrakeForce_N = CommandedBrakeTorque / SafeRadius_m;
            }

            State.BrakeTorque = CommandedBrakeTorque;
            State.bIsSlipping = SlipRatio > Config.SlipThreshold;

            // Brake force opposes forward wheel motion
            if (FMath::Abs(GroundSpeedX) > 1.0f)
            {
                if (!Config.bABSEnabled && MaxBrakeForce_N > AvailableGrip_N)
                {
                    // Wheel lockup without ABS (matches Epic WheelSystem.cpp line 154)
                    State.bIsLocked = true;
                    State.AngularVelocity *= 0.9f;
                    if (FMath::Abs(State.AngularVelocity) < 0.1f)
                    {
                        State.AngularVelocity = 0.0f;
                    }
                    LongForce_N = -FMath::Sign(GroundSpeedX) * AvailableGrip_N * Config.SideSlipModifier;
                }
                else
                {
                    LongForce_N = -FMath::Sign(GroundSpeedX) * FMath::Min(MaxBrakeForce_N, AvailableGrip_N);
                    float BrakeRatio = FMath::Clamp(CommandedBrakeTorque / FMath::Max(AvailableGrip_N * SafeRadius_m + 1.0f, 1.0f), 0.0f, 1.0f);
                    float TargetAngVel = FreeRollAngVel * (1.0f - BrakeRatio);
                    State.AngularVelocity = FMath::FInterpTo(State.AngularVelocity, TargetAngVel, DeltaTime, 20.0f);
                }
            }
            else
            {
                State.AngularVelocity = 0.0f;
                State.bIsLocked = true;
                LongForce_N = -FMath::Clamp(GroundSpeedX * 50.0f, -AvailableGrip_N, AvailableGrip_N);
            }
        }
        else
        {
            // Rolling resistance (subtle drag)
            float RollingResistance_N = 0.015f * State.WheelLoadForce;
            if (FMath::Abs(GroundSpeedX) > 1.0f)
            {
                LongForce_N = -FMath::Sign(GroundSpeedX) * RollingResistance_N;
            }
            State.AngularVelocity = FreeRollAngVel;
            State.bIsSlipping = false;
            State.SlipMagnitude = 0.0f;
        }

        // Integrate wheel spin rotation (matches Epic ChaosVehicleWheel.cpp line 73: negative pitch for forward roll)
        State.AngularPosition += (double)State.AngularVelocity * DeltaTime;
        State.RotationAngle = -1.0f * (float)FMath::RadiansToDegrees(State.AngularPosition);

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
        float CorneringStiffness_N = Config.CorneringStiffness * 100.0f;

        // For unsteered rear wheels during low-speed taxiing, apply scrub compliance so the tail can swing smoothly around turns
        if (!Config.bAffectedBySteering)
        {
            const float TaxiSpeedThreshold_cm = 1500.0f; // ~15 m/s = 30 knots
            if (FMath::Abs(VehicleForwardSpeed) < TaxiSpeedThreshold_cm)
            {
                const float ScrubScale = FMath::Lerp(0.35f, 1.0f, FMath::Abs(VehicleForwardSpeed) / TaxiSpeedThreshold_cm);
                CorneringStiffness_N *= ScrubScale;
            }
        }

        float LatForce_N = 0.0f;
        const FRichCurve* LateralCurve = Config.LateralSlipGraph.GetRichCurveConst();
        if (LateralCurve && !LateralCurve->IsEmpty())
        {
            // Matches Epic WheelSystem.cpp line 161 (X is degrees, Y scaled to Newtons)
            LatForce_N = LateralCurve->Eval(State.SlipAngle) * 100.0f;
        }
        else
        {
            // Matches Epic WheelSystem.cpp line 157: Abs(SlipAngle) * CorneringStiffness without artificial 8-degree clamp
            LatForce_N = SlipAngle_rad * CorneringStiffness_N;
        }

        // Low-speed stopping clamp to prevent lateral jitter/chatter during taxiing (matches Epic WheelSystem.cpp line 150 & 164)
        // Uses vehicle mass per wheel matching Epic's MassPerWheel = RigidHandle->M() / NumWheels
        const float VehicleMassPerWheel = (SuspensionStates[i].SprungMass > 0.0f) ? SuspensionStates[i].SprungMass * 3.0f : 4000.0f;
        const float LatVelocity_mps = FMath::Abs(SteeredLocalVel.Y) * 0.01f;
        const float LatStopForce_N = (VehicleMassPerWheel * 0.4f * LatVelocity_mps) / FMath::Max(DeltaTime, 0.001f);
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

        // ── Friction Circle (Grip Limit) ─────────────────────────────────
        // Matches Epic WheelSystem.cpp lines 177-198
        float LengthSquared = LongForce_N * LongForce_N + LatForce_N * LatForce_N;
        if (LengthSquared > 0.05f)
        {
            float Length = FMath::Sqrt(LengthSquared);
            float Clip = AvailableGrip_N / Length;
            if (Clip < 1.0f)
            {
                if (Input.BrakeInput > 0.001f && Config.bAffectedByBrake)
                {
                    State.bIsLocked = true;
                }
                LongForce_N *= Clip * Config.SideSlipModifier;
                LatForce_N *= Clip * Config.SideSlipModifier;
            }
        }

        // ── World Force Application ─────────────────────────────────────
        FVector LocalFrictionForce;
        if (Config.bAffectedBySteering && FMath::Abs(State.SteeringAngle) > 0.01f)
        {
            // For a steerable wheel on an aircraft:
            // Standard passive rotation:
            //   F_veh.X = LongForce_N * cos(delta) - LatForce_N * sin(delta)
            //   F_veh.Y = LongForce_N * sin(delta) + LatForce_N * cos(delta)
            // For an unpowered nosewheel (LongForce ≈ 0), as delta -> 90 deg, cos(delta) -> 0,
            // which causes the lateral turning force F_veh.Y to drop to zero and purely brake the nose.
            // In Epic Chaos Vehicles, driven front wheels pull the car sideways via drive torque * sin(delta).
            // For an aircraft, the steered nosewheel guides the forward momentum into the turn.
            // We ensure turning traction along vehicle Y scales with sin(SteeringAngle) so that 50° and 90°
            // produce powerful, crisp turning moments without falling into the zero-torque singularity.

            const float SteerRad = FMath::DegreesToRadians(State.SteeringAngle);
            const float SinSteer = FMath::Sin(SteerRad);
            const float CosSteer = FMath::Cos(SteerRad);

            // Forward component (rolling resistance / braking and partial drag)
            float ForceX = LongForce_N * CosSteer - LatForce_N * SinSteer;

            // Lateral turning component:
            // Standard geometric term (LongForce * sin + LatForce * cos) plus
            // steered lateral guidance force that tracks the tiller deflection
            const float ForwardSpeed_mps = VehicleForwardSpeed * 0.01f;
            const float TaxiMotionScale = FMath::Clamp(FMath::Abs(ForwardSpeed_mps) / 0.5f, 0.0f, 1.0f);
            const float SteerGuidance_N = FMath::Sign(State.SteeringAngle) * FMath::Abs(SinSteer) * AvailableGrip_N * TaxiMotionScale * (VehicleForwardSpeed >= 0.0f ? 1.0f : -1.0f);

            // Blend standard friction with steering guidance to guarantee full authority at 50°–90°
            float ForceY = (LongForce_N * SinSteer + LatForce_N * CosSteer);
            if (FMath::Abs(SinSteer) > 0.5f) // Angles above ~30 degrees
            {
                float BlendFactor = (FMath::Abs(SinSteer) - 0.5f) / 0.5f; // 0 at 30°, 1 at 90°
                ForceY = FMath::Lerp(ForceY, SteerGuidance_N, BlendFactor);
            }

            LocalFrictionForce = FVector(ForceX, ForceY, 0.0f);
        }
        else
        {
            // Unsteered wheel: standard transformation matching Epic line 532
            LocalFrictionForce = SteeringRotator.RotateVector(FVector(LongForce_N, LatForce_N, 0.0f));
        }

        // Build ground orthonormal frame matching Epic ChaosWheeledVehicleMovementComponent lines 534-539
        FVector GroundZVector = State.TraceResult.Normal;
        FVector GroundXVector = FVector::CrossProduct(VehicleRightAxis, GroundZVector).GetSafeNormal();
        FVector GroundYVector = FVector::CrossProduct(GroundZVector, GroundXVector).GetSafeNormal();
        FMatrix GroundMat(GroundXVector, GroundYVector, GroundZVector, FVector::ZeroVector);

        FVector WorldFrictionForce = GroundMat.TransformVector(LocalFrictionForce);

        // Scale by 100.0f to convert from Newtons to UE force units
        FVector WorldFrictionForce_UE = WorldFrictionForce * 100.0f;
        AddForceAtPosition(Handle, WorldFrictionForce_UE, State.TraceResult.ImpactPoint);
    }
}

void FAircraftGearSimulation::FillOutput(FGearSystemOutput& Output) const
{
    int32 NumWheels = WheelSetups.Num();
    Output.Wheels.SetNum(NumWheels);
    
    Output.bAnyWheelOnGround = false;
    Output.NumWheelsOnGround = 0;

    for (int32 i = 0; i < NumWheels; ++i)
    {
        const FGearWheelRuntimeState& State = WheelStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;
        FGearWheelOutput& OutWheel = Output.Wheels[i];
        
        OutWheel.bInContact = State.bInContact;
        OutWheel.SteeringAngle = State.SteeringAngle;
        OutWheel.RotationAngle = State.RotationAngle;
        OutWheel.AngularVelocity = FMath::RadiansToDegrees(State.AngularVelocity);
        OutWheel.SuspensionOffset = State.SmoothedSuspensionOffset;
        OutWheel.WheelRadius = Config.WheelRadius;
        OutWheel.SpringForce = State.SpringForce;
        OutWheel.SlipAngle = State.SlipAngle;
        OutWheel.bIsSlipping = State.bIsSlipping;
        OutWheel.SlipMagnitude = State.SlipMagnitude;
        OutWheel.bIsSkidding = State.bIsSkidding;
        OutWheel.SkidMagnitude = State.SkidMagnitude;
        OutWheel.BrakeTorque = State.BrakeTorque;
        OutWheel.bABSActivated = State.bABSActivated;
        OutWheel.bIsLocked = State.bIsLocked;
        OutWheel.ContactPoint = State.TraceResult.ImpactPoint;
        OutWheel.HitLocation = State.TraceResult.Location;
        
        if (State.bInContact)
        {
            Output.bAnyWheelOnGround = true;
            Output.NumWheelsOnGround++;
        }
    }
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

    FVector BonePosition = Mesh->GetSkinnedAsset()->GetComposedRefPoseMatrix(BoneName).GetOrigin() * Mesh->GetRelativeScale3D();
    FMatrix RootBodyMTX = Mesh->GetSkinnedAsset()->GetComposedRefPoseMatrix(BodySetup->BoneName);
    OutOffset = RootBodyMTX.InverseTransformPosition(BonePosition);
    return true;
}

void FAircraftGearSimulation::ComputeSprungMasses(const TArray<FVector>& WheelPositions, const FVector& LocalCOM, float TotalMass, TArray<float>& OutSprungMasses)
{
    int32 NumWheels = WheelPositions.Num();
    OutSprungMasses.SetNumZeroed(NumWheels);
    if (NumWheels == 0) return;

    // Call Epic's authentic Lagrange multiplier optimization solver from ChaosVehiclesCore (balancing pitch & roll moments about COM)
    if (!FSuspensionUtility::ComputeSprungMasses(WheelPositions, LocalCOM, TotalMass, OutSprungMasses))
    {
        // Fallback to even distribution if calculation fails (matches Epic ChaosWheeledVehicleMovementComponent lines 1651-1654)
        float EvenMass = TotalMass / (float)NumWheels;
        for (int32 i = 0; i < NumWheels; ++i)
        {
            OutSprungMasses[i] = EvenMass;
        }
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
