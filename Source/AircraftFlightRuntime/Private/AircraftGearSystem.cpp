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

    if (Mesh->GetBodyInstance())
    {
        TotalMass = Mesh->GetBodyInstance()->GetBodyMass();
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
    ComputeSprungMasses(WheelPositions, TotalMass, SprungMasses);
    
    for (int32 i = 0; i < NumWheels; ++i)
    {
        SuspensionStates[i].SprungMass = SprungMasses[i];
        
        float Mass = FMath::Max(0.001f, SprungMasses[i]);
        // Resting force in Newtons: balances gravity at rest
        SuspensionStates[i].RestingForce = Mass * 9.80665f;

        // Dynamic stiffness scaled to sprung mass so the suspension supports the aircraft at mid-travel
        float DynamicStiffness_N_cm = (SuspensionStates[i].RestingForce * 1.5f) / FMath::Max(WheelSetups[i].WheelConfig.SuspensionMaxRaise, 5.0f);
        float ConfigStiffness_N_cm = WheelSetups[i].WheelConfig.SpringRate * 0.01f;
        float EffectiveStiffness_N_cm = FMath::Max(DynamicStiffness_N_cm, ConfigStiffness_N_cm);

        // Effective stiffness in N/m for natural frequency: 1 N/cm = 100 N/m
        float EffectiveStiffness_N_m = EffectiveStiffness_N_cm * 100.0f;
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
                        // Matches Epic ChaosWheeledVehicleMovementComponent line 1267: Chaos::MToCm(SpringRate) * 0.25f
                        Constraint->SetSpringStiffness(WheelSetup.WheelConfig.SpringRate * 100.0f * 0.25f);
                        Constraint->SetSpringPreload(WheelSetup.WheelConfig.SpringPreload * 100.0f);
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
    ProcessSteering(Input);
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

        // Trace starts with 40cm safety margin above max raise to prevent starting inside terrain during fast descent
        FVector TraceStart = VehicleWorldTransform.TransformPosition(
            SuspState.LocalRestPosition - Config.SuspensionAxis * (Config.SuspensionMaxRaise + 40.0f));
        // Trace ends below full extension + wheel radius + 20cm safety margin
        FVector TraceEnd = VehicleWorldTransform.TransformPosition(
            SuspState.LocalRestPosition + Config.SuspensionAxis * (Config.SuspensionMaxDrop + Config.WheelRadius + 20.0f));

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
            FVector SweepStart = TraceStart + VehicleUpAxis * Config.WheelRadius;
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
        if (WheelIdx < ConstraintHandles.Num())
        {
            FPhysicsConstraintHandle& ConstraintHandle = ConstraintHandles[WheelIdx];
            if (ConstraintHandle.IsValid())
            {
                if (Chaos::FSuspensionConstraint* Constraint = static_cast<Chaos::FSuspensionConstraint*>(ConstraintHandle.Constraint))
                {
                    if (Chaos::FSuspensionConstraintPhysicsProxy* Proxy = Constraint->GetProxy<Chaos::FSuspensionConstraintPhysicsProxy>())
                    {
                        Chaos::FVec3 TargetPos;
                        if (Config.SweepShape == EGearSweepShape::Spherecast)
                        {
                            TargetPos = State.TraceResult.Location;
                        }
                        else
                        {
                            TargetPos = State.TraceResult.ImpactPoint + (Config.WheelRadius * VehicleUpAxis);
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
            // Epic's robust displacement formula (ChaosWheeledVehicleMovementComponent line 646):
            // Height of wheel local rest position above ground impact point along vehicle up axis
            FVector WheelWorldLocation = VehicleWorldTransform.TransformPosition(SuspState.LocalRestPosition);
            float HeightAboveGround = FVector::DotProduct(WheelWorldLocation - State.TraceResult.ImpactPoint, VehicleUpAxis);
            float Displacement = Config.WheelRadius - HeightAboveGround;
            Displacement = FMath::Clamp(Displacement, -Config.SuspensionMaxDrop, Config.SuspensionMaxRaise);
            
            // SuspensionOffset is how much the wheel bone has moved along suspension travel
            State.SuspensionOffset = Displacement;

            float Speed = (Displacement - SuspState.LastDisplacement) / FMath::Max(DeltaTime, 0.0001f);
            SuspState.LastDisplacement = Displacement;
            SuspState.LastSpeed = Speed;

            // Effective stiffness scaled to aircraft sprung mass
            float DynamicStiffness_N_cm = (SuspState.RestingForce * 1.5f) / FMath::Max(Config.SuspensionMaxRaise, 5.0f);
            float ConfigStiffness_N_cm = Config.SpringRate * 0.01f;
            float EffectiveStiffness = FMath::Max(DynamicStiffness_N_cm, ConfigStiffness_N_cm);

            // Spring force (Newtons): RestingForce counteracts gravity at rest; displacement provides restoring force
            float SpringForce_N = SuspState.RestingForce + (EffectiveStiffness * Displacement) + (SuspState.DampingCoefficient * Speed);

            // Progressive bump stop beyond 70% of max raise to prevent bottoming out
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
            
            // Apply direct suspension force if constraint is not active or as fallback
            if (!bConstraintActive)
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
                FVector ForceVector0 = VehicleUpAxis * (ForceDiffOnAxle * -FV * 100.0f);
                FVector ForceVector1 = VehicleUpAxis * (ForceDiffOnAxle * FV * 100.0f);

                FVector ForcePos0 = VehicleWorldTransform.TransformPosition(SuspensionStates[Index0].LocalRestPosition + WheelSetups[Index0].WheelConfig.SuspensionForceOffset);
                FVector ForcePos1 = VehicleWorldTransform.TransformPosition(SuspensionStates[Index1].LocalRestPosition + WheelSetups[Index1].WheelConfig.SuspensionForceOffset);

                AddForceAtPosition(Handle, ForceVector0, ForcePos0);
                AddForceAtPosition(Handle, ForceVector1, ForcePos1);
            }
        }
    }
}

void FAircraftGearSimulation::ProcessSteering(const FGearAsyncInput& Input)
{
    for (int32 i = 0; i < WheelSetups.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FAircraftWheelConfig& Config = WheelSetups[i].WheelConfig;

        if (Config.bAffectedBySteering)
        {
            State.SteeringAngle = Input.TillerInput * Config.MaxSteerAngle;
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
            State.AngularPosition += State.AngularVelocity * DeltaTime;
            State.AngularPosition = FMath::Fmod(State.AngularPosition, 2.0f * UE_PI);
            State.RotationAngle = -1.0f * FMath::RadiansToDegrees(State.AngularPosition);
            State.RotationAngle = FMath::Fmod(State.RotationAngle, 360.0f);
            continue;
        }

        // Steered velocity: project local velocity into wheel heading coordinate frame
        float SteerRad = FMath::DegreesToRadians(State.SteeringAngle);
        float CosS = FMath::Cos(SteerRad);
        float SinS = FMath::Sin(SteerRad);
        
        FVector SteeredLocalVel;
        SteeredLocalVel.X = State.LocalVelocity.X * CosS + State.LocalVelocity.Y * SinS;
        SteeredLocalVel.Y = -State.LocalVelocity.X * SinS + State.LocalVelocity.Y * CosS;
        SteeredLocalVel.Z = State.LocalVelocity.Z;

        float GroundSpeedX = SteeredLocalVel.X;
        float SafeRadius_cm = FMath::Max(Config.WheelRadius, 1.0f);
        float SafeRadius_m = SafeRadius_cm * 0.01f;

        // Normal rolling angular velocity without slip (rad/s)
        float FreeRollAngVel = GroundSpeedX / SafeRadius_cm;

        // ── Longitudinal Forces (Braking & Rolling Resistance) ──────────
        float AvailableGrip_N = State.WheelLoadForce * Config.FrictionForceMultiplier * State.SurfaceFriction;
        float LongForce_N = 0.0f;
        State.bABSActivated = false;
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
                CommandedBrakeTorque *= 0.3f;
                MaxBrakeForce_N *= 0.3f;
            }

            State.BrakeTorque = CommandedBrakeTorque;
            State.bIsSlipping = SlipRatio > Config.SlipThreshold;

            // Brake force opposes forward wheel motion
            if (FMath::Abs(GroundSpeedX) > 1.0f)
            {
                LongForce_N = -FMath::Sign(GroundSpeedX) * FMath::Min(MaxBrakeForce_N, AvailableGrip_N);
                float TargetAngVel = FreeRollAngVel * (1.0f - FMath::Clamp(CommandedBrakeTorque / (Config.MaxBrakeTorque + 1.0f), 0.0f, 0.95f));
                State.AngularVelocity = FMath::FInterpTo(State.AngularVelocity, TargetAngVel, DeltaTime, 15.0f);
            }
            else
            {
                State.AngularVelocity = 0.0f;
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
        State.AngularPosition += State.AngularVelocity * DeltaTime;
        State.AngularPosition = FMath::Fmod(State.AngularPosition, 2.0f * UE_PI);
        State.RotationAngle = -1.0f * FMath::RadiansToDegrees(State.AngularPosition);
        State.RotationAngle = FMath::Fmod(State.RotationAngle, 360.0f);

        // ── Lateral Forces (Cornering & Sideslip) ────────────────────────
        float SlipAngle_deg = 0.0f;
        if (FMath::Abs(GroundSpeedX) > 5.0f)
        {
            SlipAngle_deg = FMath::RadiansToDegrees(FMath::Atan2(SteeredLocalVel.Y, FMath::Abs(GroundSpeedX)));
        }
        else if (FMath::Abs(SteeredLocalVel.Y) > 1.0f)
        {
            SlipAngle_deg = FMath::Sign(SteeredLocalVel.Y) * 90.0f;
        }
        State.SlipAngle = SlipAngle_deg;

        float NormalizedSlip = FMath::Clamp(FMath::Abs(SlipAngle_deg) / 10.0f, 0.0f, 1.0f);
        float LatForce_N = -FMath::Sign(SteeredLocalVel.Y) * (Config.CorneringStiffness * NormalizedSlip);

        State.bIsSkidding = FMath::Abs(SlipAngle_deg) > Config.SkidThreshold;
        State.SkidMagnitude = FMath::Abs(SlipAngle_deg);

        // ── Friction Circle (Grip Limit) ─────────────────────────────────
        float TotalForce_N = FMath::Sqrt(LongForce_N * LongForce_N + LatForce_N * LatForce_N);
        if (TotalForce_N > AvailableGrip_N && TotalForce_N > 0.001f)
        {
            float Ratio = AvailableGrip_N / TotalForce_N;
            LongForce_N *= Ratio;
            LatForce_N *= Ratio;
        }

        // ── World Force Application ─────────────────────────────────────
        FVector LocalFrictionForce(
            LongForce_N * CosS - LatForce_N * SinS,
            LongForce_N * SinS + LatForce_N * CosS,
            0.0f
        );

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
        OutWheel.SuspensionOffset = State.SuspensionOffset;
        OutWheel.WheelRadius = Config.WheelRadius;
        OutWheel.SpringForce = State.SpringForce;
        OutWheel.SlipAngle = State.SlipAngle;
        OutWheel.bIsSlipping = State.bIsSlipping;
        OutWheel.SlipMagnitude = State.SlipMagnitude;
        OutWheel.bIsSkidding = State.bIsSkidding;
        OutWheel.SkidMagnitude = State.SkidMagnitude;
        OutWheel.BrakeTorque = State.BrakeTorque;
        OutWheel.bABSActivated = State.bABSActivated;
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

void FAircraftGearSimulation::ComputeSprungMasses(const TArray<FVector>& WheelPositions, float TotalMass, TArray<float>& OutSprungMasses)
{
    int32 NumWheels = WheelPositions.Num();
    OutSprungMasses.SetNumZeroed(NumWheels);
    if (NumWheels == 0) return;

    FVector Centroid = FVector::ZeroVector;
    for (const FVector& Pos : WheelPositions)
    {
        Centroid += Pos;
    }
    Centroid /= NumWheels;

    TArray<float> Weights;
    Weights.SetNumZeroed(NumWheels);
    float TotalWeight = 0.0f;

    for (int32 i = 0; i < NumWheels; ++i)
    {
        float Dist = FVector::Distance(WheelPositions[i], Centroid);
        if (Dist < KINDA_SMALL_NUMBER)
        {
            Dist = 1.0f;
        }
        Weights[i] = 1.0f / Dist;
        TotalWeight += Weights[i];
    }

    if (TotalWeight > 0.0f)
    {
        for (int32 i = 0; i < NumWheels; ++i)
        {
            OutSprungMasses[i] = (Weights[i] / TotalWeight) * TotalMass;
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
