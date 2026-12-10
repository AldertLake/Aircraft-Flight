// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "LandingGear/AircraftGearSystem.h"
#include "LandingGear/AircraftGearSimulation.h"
#include "Chaos/PBDRigidParticles.h"
#include "Chaos/PBDSuspensionConstraints.h"
#include "Simulation/AircraftPhysicsTypes.h"
#include "LandingGear/AircraftGearMath.h"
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
#include "LandingGear/AircraftGearPhysicsStorage.h"
#include "Configuration/AircraftConfigSnapshot.h"
#include "Engine/SkinnedAssetCommon.h"
#include "Misc/ScopeExit.h"

#include "Chaos/PhysicsObjectInterface.h"
#include "Chaos/PhysicsObjectInternalInterface.h"

namespace
{
struct FResolvedSuspensionContact
{
    FVector Target = FVector::ZeroVector;
    FVector Normal = FVector::ZeroVector;
};

FResolvedSuspensionContact ResolveSuspensionContact(const FAircraftNativeGroundHit& Hit,
    const FVector& Down, float Radius, bool bSphere)
{
    FResolvedSuspensionContact Result;
    const FVector RawNormal = Hit.Normal.IsNearlyZero() ? Hit.ImpactNormal : Hit.Normal;
    if (RawNormal.ContainsNaN()) return Result;
    Result.Normal = RawNormal.GetSafeNormal();
    if (Hit.bStartPenetrating)
    {
        // MTD is measured along its normal. Convert it to travel along the
        // strut before supplying a wheel-center target to the native hard stop.
        const double Projection = FVector::DotProduct(Result.Normal, -Down);
        if (Projection <= UE_KINDA_SMALL_NUMBER || !FMath::IsFinite(Hit.PenetrationDepth))
        {
            Result.Normal = FVector::ZeroVector;
            return Result;
        }
        Result.Target = Hit.Location - Down *
            (FMath::Max(0.f, Hit.PenetrationDepth) / Projection + (bSphere ? 0.f : Radius));
    }
    else
    {
        Result.Target = AircraftGearMath::WheelCenter(Hit.Location, Hit.ImpactPoint, Down, Radius, bSphere);
    }
    return Result;
}

bool SolveSurvivingSprungMasses(const TArray<FGearSuspensionState,TFixedAllocator<16>>& Suspensions,
    const bool* Lost,const FVector& COM,float TotalMass,float* OutMasses)
{
    FVector Positions[16]{};float Loads[16]{};int32 Indices[16]{},Count=0;
    for(int32 I=0;I<Suspensions.Num();++I)
    {
        OutMasses[I]=0;
        if(!Lost[I]){Positions[Count]=Suspensions[I].LocalRestPosition;Indices[Count++]=I;}
    }
    const bool bBalanced=AircraftGearMath::ComputeSprungMassesBounded(Positions,Count,COM,TotalMass,Loads);
    for(int32 I=0;I<Count;++I)OutMasses[Indices[I]]=Loads[I];
    return bBalanced;
}
}

FAircraftGearSimulation::FAircraftGearSimulation() : PhysicsStorage(MakeUnique<FAircraftGearPhysicsStorage>()) {}
FAircraftGearSimulation::~FAircraftGearSimulation() { RetireBrakeContacts(); }

void FAircraftGearSimulation::RetireBrakeContacts()
{
    // No solver pointer, contact index, or other PT state is read on shutdown.
    PhysicsStorage->BrakeOwner->bRetired.Store(true);
}

void FAircraftGearSimulation::DisableBrakeContacts()
{
    for (int32 I = 0; I < WheelStates.Num(); ++I)
    {
        WheelStates[I].SuspensionReaction = {};
        DisableSuspensionContact(I);
    }
    if (PhysicsStorage->Brakes)
        for (int32 Index : PhysicsStorage->BrakeContacts)
            if (Index != INDEX_NONE) PhysicsStorage->Brakes->SetConstraintEnabled(Index, false);
}

void FAircraftGearSimulation::FinalizeSimulation(float DeltaTime)
{
    if (!PhysicsStorage->Brakes || DeltaTime <= 0) return;
    for (int32 I = 0; I < WheelStates.Num(); ++I)
    {
        const int32 Index = PhysicsStorage->BrakeContacts[I];
        if (Index == INDEX_NONE || !PhysicsStorage->Brakes->IsConstraintEnabled(Index)) continue;
        auto& State = WheelStates[I]; const auto& Config = WheelConfigs[I];
        const auto& Result = PhysicsStorage->Brakes->GetResult(Index);
        if (!Result.bValid) { State.bBrakeSolveFailed = true; continue; }
        State.AppliedBrakeTorqueNm = float(FMath::Abs(Result.LongitudinalForceN) * Config.WheelRadius * .01);
        State.bAntiSkidActive = Result.bAntiSkidActive;
        State.bIsLocked = FMath::Abs(Result.RelativeSpeedCmS) <= 1.0 ||
            (!AircraftGearMath::IsAntiSkidOperational(Config.bAntiSkidEnabled,
                float(Result.RelativeSpeedCmS), Config.AntiSkidMinimumSpeedKnots) && Result.bGripClipped);
        const float FreeSpin = AircraftGearMath::FreeRollingAngularVelocityRadS(float(Result.RelativeSpeedCmS), Config.WheelRadius);
        State.AngularVelocityRadPerSecond = State.bIsLocked ?
            (FMath::Abs(Result.RelativeSpeedCmS) <= 1.0 ? 0.f : AircraftGearMath::ResolveLockedAngularVelocityRadS(
                State.AngularVelocityRadPerSecond, FreeSpin, DeltaTime)) : FreeSpin;
        const float SpeedDifference = FMath::Abs(float(Result.RelativeSpeedCmS) - State.AngularVelocityRadPerSecond * Config.WheelRadius);
        State.SlipMagnitude = FMath::Abs(Result.RelativeSpeedCmS) > 10 ?
            SpeedDifference / float(FMath::Abs(Result.RelativeSpeedCmS)) * 100.f : 0.f;
        State.bIsSlipping = State.SlipMagnitude > Config.SlipThreshold;
        State.AngularPositionRadians = AircraftGearMath::IntegrateWrappedAngleRadians(
            State.AngularPositionRadians, State.AngularVelocityRadPerSecond, DeltaTime);
        State.RotationAngleDegrees = AircraftGearMath::AnimationAngleDegrees(State.AngularPositionRadians);
    }
}

void FAircraftGearSimulation::UpdateAppliedMassAndDamage(float TotalMassKg, const FVector& LocalCOMCm,
    float EffectiveGravityMagnitude, uint16 LostWheelMask, const float* Authority, int32 AuthorityCount)
{
    if (!bInitialized) return;
    const float Gravity = FMath::IsFinite(EffectiveGravityMagnitude) ? FMath::Max(0.f, EffectiveGravityMagnitude) : 9.80665f;
    for (int32 I = 0; I < WheelConfigs.Num(); ++I)
    {
        WheelAuthority[I] = Authority && I < AuthorityCount ? AircraftGearMath::FiniteClamp(Authority[I], 0.f, 1.f, 1.f) : 1.f;
        bWheelLost[I] = (LostWheelMask & (uint16(1) << I)) != 0;
    }
    if (!FMath::IsFinite(TotalMassKg) || TotalMassKg <= 0.f || LocalCOMCm.ContainsNaN())
    {
        bSprungLoadEquilibriumValid = false;
        LastSprungMassKg = 0.f; // Require a fresh geometry solve after valid input returns.
        return;
    }
    const bool bGeometryChanged = LastSprungMassKg <= 0.f || LostWheelMask != LastLostWheelMask ||
        !LocalCOMCm.Equals(LastAppliedCOMCm, 0.01f);
    const bool bLoadsChanged = bGeometryChanged || TotalMassKg != LastParticleMass || Gravity != LastGravityMagnitude;
    LastParticleMass = TotalMassKg;
    LastGravityMagnitude = Gravity;
    if (!bLoadsChanged) return;
    if (bGeometryChanged)
    {
        float Sprung[16]{};
#if WITH_DEV_AUTOMATION_TESTS
        ++SprungMassSolveCount;
#endif
        bSprungLoadEquilibriumValid = SolveSurvivingSprungMasses(SuspensionStates, bWheelLost, LocalCOMCm, TotalMassKg, Sprung);
        CacheSprungMassFractions(Sprung, TotalMassKg, LocalCOMCm, LostWheelMask);
    }
    // Static equilibrium is homogeneous in total mass. Always scale from the
    // solved fractions, never from the preceding (rounded) delivered masses.
    for (int32 I = 0; I < SuspensionStates.Num(); ++I)
    {
        auto& S = SuspensionStates[I];
        S.SprungMass = bWheelLost[I] ? 0.f : float(SprungMassFractions[I] * TotalMassKg);
        S.RestingForce = AircraftGearMath::RestingForceNewtons(S.SprungMass, Gravity);
        const float Mass = FMath::Max(.001f, S.SprungMass);
        S.NaturalFrequency = FMath::Sqrt(S.EffectiveStiffness_N_cm * 100.f / Mass);
        S.DampingCoefficient = AircraftGearMath::DampingCoefficient(S.EffectiveStiffness_N_cm, Mass, WheelConfigs[I].SuspensionDampingRatio);
    }
}

void FAircraftGearSimulation::CacheSprungMassFractions(const float* SprungMasses, float TotalMassKg,
    const FVector& LocalCOMCm, uint16 LostWheelMask)
{
    double Sum = 0;
    for (int32 I = 0; I < SuspensionStates.Num(); ++I) Sum += FMath::Max(0.f, SprungMasses[I]);
    for (int32 I = 0; I < 16; ++I)
        SprungMassFractions[I] = I < SuspensionStates.Num() && Sum > 0 ? FMath::Max(0.f, SprungMasses[I]) / Sum : 0;
    LastSprungMassKg = TotalMassKg;
    LastAppliedCOMCm = LocalCOMCm;
    LastLostWheelMask = LostWheelMask;
}

void FAircraftGearSimulation::Initialize(const TArray<FAircraftWheelSetup>& InSetups,
    const TArray<FAircraftAntiRollPair>& InAntiRollPairs, USkeletalMeshComponent* Mesh,
    const FCollisionResponseContainer* InTraceResponses)
{
    bInitialized = false;
    check(IsInGameThread());
    if (InSetups.Num() > 16) return;
    auto WheelSetups = InSetups;
    int32 NumWheels = WheelSetups.Num();
    WheelConfigs.SetNum(NumWheels);
    *PhysicsStorage = {};

    WheelStates.Empty();
    WheelStates.SetNum(NumWheels);
    SuspensionStates.Empty();
    SuspensionStates.SetNum(NumWheels);
    LastSprungMassKg=0;bSprungLoadEquilibriumValid=false;LastLostWheelMask=0;LastAppliedCOMCm=FVector(MAX_flt,MAX_flt,MAX_flt);
    for (double& Fraction : SprungMassFractions) Fraction = 0;
#if WITH_DEV_AUTOMATION_TESTS
    SprungMassSolveCount = 0;
#endif
    for(int32 I=0;I<16;++I){bWheelLost[I]=false;WheelAuthority[I]=1.f;}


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

    const FCollisionResponseContainer Responses=InTraceResponses ? *InTraceResponses :
        FCollisionResponseContainer::GetDefaultResponseContainer();
    PhysicsStorage->Filter=BuildAircraftGroundQueryFilter_GameThread(Responses,Mesh);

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
        FText Error;
        if (!BakeAircraftCurve_GameThread(Config.SteeringSpeedCurve, PhysicsStorage->Curves, PhysicsStorage->Steering[i], Error) ||
            !BakeAircraftCurve_GameThread(Config.LateralSlipGraph, PhysicsStorage->Curves, PhysicsStorage->Lateral[i], Error))
        {
            UE_LOG(LogTemp, Error, TEXT("Landing gear curve rejected: %s"), *Error.ToString());
            return;
        }
        WheelConfigs[i].WheelRadius = Config.WheelRadius;
        WheelConfigs[i].CorneringStiffness = Config.CorneringStiffness;
        WheelConfigs[i].FrictionForceMultiplier = Config.FrictionForceMultiplier;
        WheelConfigs[i].SideSlipModifier = Config.SideSlipModifier;
        WheelConfigs[i].SlipThreshold = Config.SlipThreshold;
        WheelConfigs[i].SkidThreshold = Config.SkidThreshold;
        WheelConfigs[i].MaxSteeringAngleDegrees = Config.MaxSteeringAngleDegrees;
        WheelConfigs[i].bAffectedBySteering = Config.bAffectedBySteering;
        WheelConfigs[i].SteeringRateDegreesPerSecond = Config.SteeringRateDegreesPerSecond;
        WheelConfigs[i].MaxBrakeTorque = Config.MaxBrakeTorque;
        WheelConfigs[i].bAffectedByBrake = Config.bAffectedByBrake;
        WheelConfigs[i].BrakeSide = Config.BrakeSide;
        WheelConfigs[i].bAntiSkidEnabled = Config.bAntiSkidEnabled;
        WheelConfigs[i].AntiSkidMinimumSpeedKnots = Config.AntiSkidMinimumSpeedKnots;
        WheelConfigs[i].SuspensionAxis = Config.SuspensionAxis;
        WheelConfigs[i].SuspensionForceOffset = Config.SuspensionForceOffset;
        WheelConfigs[i].SuspensionMaxRaise = Config.SuspensionMaxRaise;
        WheelConfigs[i].SuspensionMaxDrop = Config.SuspensionMaxDrop;
        WheelConfigs[i].SpringRate = Config.SpringRate;
        WheelConfigs[i].SuspensionDampingRatio = Config.SuspensionDampingRatio;
        WheelConfigs[i].WheelLoadRatio = Config.WheelLoadRatio;
        WheelConfigs[i].RaycastSafetyMargin = Config.RaycastSafetyMargin;
        WheelConfigs[i].SuspensionMode = Config.SuspensionMode;
        WheelConfigs[i].SweepShape = Config.SweepShape;
        WheelConfigs[i].SweepType = Config.SweepType;
        WheelConfigs[i].SuspensionSmoothing = Config.SuspensionSmoothing;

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

    TArray<FResolvedGearAntiRollPair> AntiRollPairs;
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

    for (const auto& Pair : AntiRollPairs)
        PhysicsStorage->AntiRollPairs.Add({Pair.FirstWheelIndex, Pair.SecondWheelIndex, Pair.RollbarScaling});
    TArray<float> SprungMasses;
    bSprungLoadEquilibriumValid=ComputeSprungMasses(WheelPositions, LocalCOM, TotalMass, SprungMasses);
#if WITH_DEV_AUTOMATION_TESTS
    ++SprungMassSolveCount;
#endif
    CacheSprungMassFractions(SprungMasses.GetData(), TotalMass, LocalCOM, 0);
    LastParticleMass = TotalMass;
    LastGravityMagnitude = 9.80665f;

    for (int32 i = 0; i < NumWheels; ++i)
    {
        SuspensionStates[i].SprungMass = float(SprungMassFractions[i] * TotalMass);

        float Mass = FMath::Max(0.001f, SuspensionStates[i].SprungMass);
        // Initialize to Earth gravity. Simulate updates this from the resolved
        // flight configuration before the value is used by suspension or tires.
        SuspensionStates[i].RestingForce = AircraftGearMath::RestingForceNewtons(SuspensionStates[i].SprungMass, 9.80665f);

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

void FAircraftGearSimulation::FixupSkeletalMesh(USkeletalMeshComponent* Mesh, const TArray<FAircraftWheelSetup>& WheelSetups,
    TArray<FPhysicsConstraintHandle>& ConstraintHandles)
{
    check(IsInGameThread());
    if (!bInitialized || !Mesh) return;

    UPhysicsAsset* PhysicsAsset = Mesh->GetPhysicsAsset();
    if (!PhysicsAsset)
    {
        bInitialized=false;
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
    ConstraintProxies.SetNumZeroed(WheelSetups.Num());
    FBodyInstance* TargetInstance = Mesh->GetBodyInstance();
    if (TargetInstance)
    {
        FPhysicsCommand::ExecuteWrite(TargetInstance->GetPhysicsActor(), [&](const FPhysicsActorHandle& Chassis)
        {
            for (int32 WheelIdx = 0; WheelIdx < WheelSetups.Num() && WheelIdx < SuspensionStates.Num(); ++WheelIdx)
            {
                const FAircraftWheelPhysicsConfig& WheelConfig = WheelConfigs[WheelIdx];
                if (WheelConfig.SuspensionMode == EAircraftSuspensionMode::DirectForce)
                {
                    continue;
                }
                const FVector LocalWheel = SuspensionStates[WheelIdx].LocalRestPosition + WheelConfig.SuspensionForceOffset;
                FPhysicsConstraintHandle ConstraintHandle = FPhysicsInterface::CreateSuspension(Chassis, LocalWheel);

                if (ConstraintHandle.IsValid())
                {
                    ConstraintHandles[WheelIdx] = ConstraintHandle;
                    if (Chaos::FSuspensionConstraint* Constraint = static_cast<Chaos::FSuspensionConstraint*>(ConstraintHandle.Constraint))
                    {
                        ConstraintProxies[WheelIdx] = Constraint->GetProxy<Chaos::FSuspensionConstraintPhysicsProxy>();
                        Constraint->SetHardstopStiffness(1.0f);
                        // Native row retains hard stops/registration. The compliant
                        // plugin row owns the physical spring and damper once per step.
                        Constraint->SetSpringStiffness(0);
                        Constraint->SetEnabled(false);
                        Constraint->SetSpringDamping(0);
                        Constraint->SetMinLength(-WheelConfig.SuspensionMaxRaise);
                        Constraint->SetMaxLength(WheelConfig.SuspensionMaxDrop);
                        Constraint->SetAxis(-WheelConfig.SuspensionAxis);

                    }
                }
            }
        });
    }

    PrepareSuspensionContacts_GameThread();

    // Enable local space kinematics and skip simulating bones to prevent 1-frame velocity lag detachment (matches ChaosVehiclesPlugin line 791 & 1284)
    Mesh->bLocalSpaceKinematics = true;
    Mesh->KinematicBonesUpdateType = EKinematicBonesUpdateToPhysics::SkipSimulatingBones;
}

void FAircraftGearSimulation::PrepareSuspensionContacts_GameThread()
{
    check(IsInGameThread());
    for (int32 I = 0; I < ConstraintProxies.Num(); ++I)
    {
        auto* Proxy = ConstraintProxies[I];
        if (!Proxy || WheelConfigs[I].SuspensionMode != EAircraftSuspensionMode::NativeChaosConstraint ||
            PhysicsStorage->SpringContacts[I] != INDEX_NONE) continue;
        auto* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>();
        check(Solver);
        if (!PhysicsStorage->Springs) PhysicsStorage->Springs = FAircraftSuspensionConstraints::ForSolver(*Solver);
        Solver->WaitOnPendingTasks_External();
        Proxy->GetConstraint()->SetSpringStiffness(0);
        Proxy->GetConstraint()->SetSpringDamping(0);
        PhysicsStorage->SpringContacts[I] = PhysicsStorage->Springs->AddContact(PhysicsStorage->BrakeOwner, Proxy);
    }
}

void FAircraftGearSimulation::PrepareBrakeContacts_GameThread(Chaos::FPBDRigidsSolver& Solver,
    const FPhysicsActorHandle& Chassis, TArray<FPhysicsConstraintHandle>& OutHandles)
{
    check(IsInGameThread());
    check(!PhysicsStorage->Brakes);
    PrepareSuspensionContacts_GameThread();
    PhysicsStorage->Brakes = FAircraftBrakeConstraints::ForSolver(Solver);
    FPhysicsCommand::ExecuteWrite(Chassis, [&](const FPhysicsActorHandle& Actor)
    {
        for (int32 I = 0; I < WheelConfigs.Num(); ++I)
        {
            FPhysicsConstraintHandle Handle = FPhysicsInterface::CreateSuspension(Actor, FVector::ZeroVector);
            check(Handle.IsValid());
            auto* Registration = static_cast<Chaos::FSuspensionConstraint*>(Handle.Constraint);
            Registration->SetEnabled(false);
            Registration->SetSpringStiffness(0);
            Registration->SetSpringDamping(0);
            Registration->SetHardstopStiffness(0);
            OutHandles.Add(Handle);
            PhysicsStorage->BrakeContacts[I] = PhysicsStorage->Brakes->AddContact(PhysicsStorage->BrakeOwner,
                Registration->GetProxy<Chaos::FSuspensionConstraintPhysicsProxy>());
        }
    });
}

void FAircraftGearSimulation::Simulate(float DeltaTime, const FAircraftGearCommand& Command, Chaos::FPBDRigidParticleHandle* Handle, const FAircraftSceneQueryContext& Queries)
{
    for (auto& Wheel : WheelStates) Wheel.SuspensionReaction = {};
    // Leave refreshed contacts in the graph. Clear only wheels that did not
    // prepare a valid brake reaction, including every early-return path.
    for (bool& Updated : PhysicsStorage->BrakeContactsUpdated) Updated = false;
    for (bool& Updated : PhysicsStorage->SpringContactsUpdated) Updated = false;
    ON_SCOPE_EXIT
    {
        if (PhysicsStorage->Springs)
            for (int32 I = 0; I < WheelConfigs.Num(); ++I)
                if (!PhysicsStorage->SpringContactsUpdated[I] && PhysicsStorage->SpringContacts[I] != INDEX_NONE)
                    PhysicsStorage->Springs->SetConstraintEnabled(PhysicsStorage->SpringContacts[I], false);
        if (PhysicsStorage->Brakes)
            for (int32 I = 0; I < WheelConfigs.Num(); ++I)
                if (!PhysicsStorage->BrakeContactsUpdated[I] && PhysicsStorage->BrakeContacts[I] != INDEX_NONE)
                    PhysicsStorage->Brakes->SetConstraintEnabled(PhysicsStorage->BrakeContacts[I], false);
    };
    if (!bInitialized || !Handle || !FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f ||
        PhysicsStorage->BrakeOwner->bRetired.Load())
    {
        for (int32 I = 0; I < WheelStates.Num(); ++I)
        {
            WheelStates[I].SuspensionReaction.Reason = PhysicsStorage->BrakeOwner->bRetired.Load() ?
                EAircraftSuspensionFallback::Retired : EAircraftSuspensionFallback::InvalidReaction;
            DisableSuspensionContact(I);
        }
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

    for(int32 WheelIdx=0;WheelIdx<WheelConfigs.Num();++WheelIdx)if(bWheelLost[WheelIdx])
    {
        const double Angle=WheelStates[WheelIdx].AngularPositionRadians;
        WheelStates[WheelIdx]=FGearWheelRuntimeState();WheelStates[WheelIdx].AngularPositionRadians=Angle;
        if(ConstraintProxies.IsValidIndex(WheelIdx))if(auto* Proxy=ConstraintProxies[WheelIdx])if(Proxy->GetHandle())
            if(auto* Solver=Proxy->GetSolver<Chaos::FPhysicsSolver>())
                Proxy->UpdateTargetOnPhysicsThread(Solver,FVector::ZeroVector,nullptr,FVector::UpVector,false);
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
            if (ConstraintProxies.IsValidIndex(WheelIdx))
            {
                auto* Proxy = ConstraintProxies[WheelIdx];
                if (Proxy && Proxy->GetHandle())
                    if (auto* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>())
                        Proxy->UpdateTargetOnPhysicsThread(Solver, FVector::ZeroVector, nullptr, FVector::UpVector, false);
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
    PerformSuspensionTraces(Queries, Handle);
    ApplySuspensionForces(DeltaTime, Handle);
    ProcessSteering(DeltaTime, Command);
#if WITH_DEV_AUTOMATION_TESTS
    bCaptureTirePhase=true;
#endif
    ApplyWheelFrictionForces(DeltaTime, Command, Handle);
#if WITH_DEV_AUTOMATION_TESTS
    bCaptureTirePhase=false;
#endif
    for (auto& Wheel : WheelStates) Wheel.TraceResult.Support = nullptr;
}

void FAircraftGearSimulation::CaptureWheelState(Chaos::FPBDRigidParticleHandle* Handle)
{
    FVector COM = VehicleWorldTransform.TransformPosition(FVector(Handle->CenterOfMass()));
    FVector LinVel = FVector(Handle->GetV());
    FVector AngVel = FVector(Handle->GetW());

    for (int32 i = 0; i < WheelConfigs.Num(); ++i)
    {
        if(bWheelLost[i])continue;
        FGearWheelRuntimeState& State = WheelStates[i];
        const FGearSuspensionState& SuspState = SuspensionStates[i];
        const FAircraftWheelPhysicsConfig& Config = WheelConfigs[i];

        FVector LocalPos = SuspState.LocalRestPosition - Config.SuspensionAxis * State.SuspensionOffset;
        State.LocalLocation = LocalPos;
        State.WorldLocation = VehicleWorldTransform.TransformPosition(LocalPos);

        State.WorldVelocity = AircraftGearMath::VelocityAtPoint(
            LinVel, AngVel, State.WorldLocation, COM);
        State.LocalVelocity = VehicleWorldTransform.InverseTransformVector(State.WorldVelocity);
    }
}

void FAircraftGearSimulation::PerformSuspensionTraces(const FAircraftSceneQueryContext& Queries, Chaos::FPBDRigidParticleHandle* Handle)
{

    for (int32 i = 0; i < WheelConfigs.Num(); ++i)
    {
        if(bWheelLost[i])continue;
        FGearWheelRuntimeState& State = WheelStates[i];
        const FGearSuspensionState& SuspState = SuspensionStates[i];
        const FAircraftWheelPhysicsConfig& Config = WheelConfigs[i];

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
        State.TraceResult = FAircraftNativeGroundHit();
        State.TraceStart = Trace.Start;
        State.TraceEnd = Trace.End;

        auto RunSuspensionQuery = [&](const FVector& Start, FAircraftNativeGroundHit& OutHit)
        {
#if WITH_DEV_AUTOMATION_TESTS
            // Fault injection leaves the original native overlap intact, so
            // tests exercise production classification and recovery ownership.
            if (bFailSuspensionRecoveryQueryForTest && Start != Trace.Start) return false;
#endif
            return QueryGround_Internal(Queries, PhysicsStorage->Filter, Start, Trace.End,
                bSphere ? Config.WheelRadius : 0.f, Config.SweepType == EGearSweepType::ComplexSweep, OutHit);
        };

        State.bInContact = RunSuspensionQuery(Trace.Start, State.TraceResult);
        if (State.bInContact && State.TraceResult.bStartPenetrating)
        {
            const FAircraftNativeGroundHit OverlapHit = State.TraceResult;
            const auto OverlapGeometry = ResolveSuspensionContact(OverlapHit, Down, Config.WheelRadius, bSphere);
            const double Projection = FVector::DotProduct(OverlapGeometry.Normal, -Down);
            const float RecoveryDepth = Projection > UE_KINDA_SMALL_NUMBER ?
                float(OverlapHit.PenetrationDepth / Projection) : OverlapHit.PenetrationDepth;
            const FVector RetryStart = Trace.Start - Down * AircraftGearMath::PenetrationRecoveryDistance(
                RecoveryDepth, Config.RaycastSafetyMargin);
            FAircraftNativeGroundHit RetryHit;
            if (RunSuspensionQuery(RetryStart, RetryHit) && !RetryHit.bStartPenetrating)
            {
                State.TraceResult = RetryHit;
                State.TraceStart = RetryStart;
            }
            else
            {
                // Preserve a supporting MTD as recovery-only contact in either
                // mode. Its impact point cannot authorize tire/bar reactions.
                State.TraceResult = OverlapHit;
            }
        }

        if (State.bInContact)
        {
            const auto Contact = ResolveSuspensionContact(State.TraceResult, Down, Config.WheelRadius, bSphere);
            const float Offset = AircraftGearMath::SuspensionOffset(Rest, Contact.Target, Down);
            const bool bSupportingNormal = FVector::DotProduct(Contact.Normal, -Down) > UE_KINDA_SMALL_NUMBER;
            const bool bLegalDroop = Offset >= -Config.SuspensionMaxDrop - UE_KINDA_SMALL_NUMBER;
            State.bInContact = State.TraceResult.bBlockingHit && bSupportingNormal &&
                !Contact.Target.ContainsNaN() && (bLegalDroop || State.TraceResult.bStartPenetrating);
            State.bContactFromPenetration = State.bInContact && State.TraceResult.bStartPenetrating;
            State.ContactPenetration = State.bContactFromPenetration ? FMath::Max(0.f, State.TraceResult.PenetrationDepth) : 0.f;
            State.TraceResult.Normal = Contact.Normal;
        }
        if (!State.bInContact)
        {
            State.TraceResult = FAircraftNativeGroundHit();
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

            // Slip, damping and stopping impulses use velocities at one spatial
            // contact point. Center rolling kinematics are resolved separately.
            State.WorldVelocity = AircraftGearMath::VelocityAtPoint(
                FVector(Handle->GetV()), FVector(Handle->GetW()), State.bContactFromPenetration?WheelCenter:ContactPoint, ChassisCOM);
            if (!State.bContactFromPenetration && State.TraceResult.Support)
            {
                if (const Chaos::FGeometryParticleHandle* Support = State.TraceResult.Support)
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

        State.SurfaceFriction = State.bInContact ? State.TraceResult.Friction : 1.f;
    }
}

void FAircraftGearSimulation::DisableSuspensionContact(int32 WheelIdx)
{
    auto& State = WheelStates[WheelIdx];
    State.bInContact = false;
    State.SpringForce = State.WheelLoadForce = 0;
    State.SuspensionReaction.bNativeSpringPrepared = false;
    State.SuspensionReaction.bNativeHardstopPrepared = false;
    State.SuspensionReaction.bDirectSpring = State.SuspensionReaction.bDirectHardstop = false;
    State.SuspensionReaction.NormalForceN = 0;
    PhysicsStorage->SpringContactsUpdated[WheelIdx] = false;
    if (PhysicsStorage->Springs && PhysicsStorage->SpringContacts[WheelIdx] != INDEX_NONE)
        PhysicsStorage->Springs->SetConstraintEnabled(PhysicsStorage->SpringContacts[WheelIdx], false);
    if (ConstraintProxies.IsValidIndex(WheelIdx))
        if (auto* Proxy = ConstraintProxies[WheelIdx]) if (Proxy->GetHandle())
            if (auto* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>())
                Proxy->UpdateTargetOnPhysicsThread(Solver, FVector::ZeroVector, nullptr, FVector::UpVector, false);
}

void FAircraftGearSimulation::ApplySuspensionForces(float DeltaTime, Chaos::FPBDRigidParticleHandle* Handle)
{
    TArray<float, TFixedAllocator<16>> SusForces;
    SusForces.Init(0.0f, WheelConfigs.Num());

    for (int32 WheelIdx = 0; WheelIdx < WheelConfigs.Num(); ++WheelIdx)
    {
        FGearWheelRuntimeState& State = WheelStates[WheelIdx];
        FGearSuspensionState& SuspState = SuspensionStates[WheelIdx];
        const FAircraftWheelPhysicsConfig& Config = WheelConfigs[WheelIdx];
        if(bWheelLost[WheelIdx])
        {
            if(ConstraintProxies.IsValidIndex(WheelIdx))if(auto* Proxy=ConstraintProxies[WheelIdx])if(Proxy->GetHandle())
                if(auto* Solver=Proxy->GetSolver<Chaos::FPhysicsSolver>())
                    Proxy->UpdateTargetOnPhysicsThread(Solver,FVector::ZeroVector,nullptr,FVector::UpVector,false);
            continue;
        }

        const FVector Down = VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionAxis);
        const FVector Rest = VehicleWorldTransform.TransformPosition(SuspState.LocalRestPosition);
        const auto Contact = ResolveSuspensionContact(State.TraceResult, Down, Config.WheelRadius,
            Config.SweepShape == EGearSweepShape::Spherecast);

        auto& Reaction = State.SuspensionReaction;
        Reaction = {};
        if (PhysicsStorage->BrakeOwner->bRetired.Load())
        {
            Reaction.Reason = EAircraftSuspensionFallback::Retired;
            DisableSuspensionContact(WheelIdx);
            continue;
        }
        double Projection = 0;
        if (State.bInContact && (!AircraftGearMath::SuspensionNormalProjection(Down, Contact.Normal, Projection) ||
            Contact.Target.ContainsNaN() || (!State.bContactFromPenetration && State.TraceResult.ImpactPoint.ContainsNaN())))
        {
            Reaction.Reason = EAircraftSuspensionFallback::InvalidGeometry;
            DisableSuspensionContact(WheelIdx);
            continue;
        }
        Reaction.Projection = Projection;
        Reaction.PointCm = (State.bContactFromPenetration ? Contact.Target : State.TraceResult.ImpactPoint) +
            VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionForceOffset);

        if (State.bInContact && Reaction.PointCm.ContainsNaN())
        {
            Reaction.Reason = EAircraftSuspensionFallback::InvalidReaction;
            DisableSuspensionContact(WheelIdx);
            continue;
        }

        // Native travel and compliant spring have independent ownership. A
        // rejected companion may fall back without duplicating the hard stop.
        if (Config.SuspensionMode == EAircraftSuspensionMode::NativeChaosConstraint && ConstraintProxies.IsValidIndex(WheelIdx))
        {
            auto* Proxy = ConstraintProxies[WheelIdx];
            if (Proxy && Proxy->GetHandle())
                if (auto* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>())
                {
                    const FVector GeometryTarget = State.bInContact ? Contact.Target :
                        Rest + Down * Config.SuspensionMaxDrop;
                    Proxy->UpdateTargetOnPhysicsThread(Solver,
                        GeometryTarget + VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionForceOffset),
                        !State.bContactFromPenetration && State.TraceResult.Support ? State.TraceResult.Support->PhysicsProxy() : nullptr,
                        Contact.Normal, State.bInContact);
                    const auto* Native = Proxy->GetHandle();
                    Reaction.bNativeHardstopPrepared = State.bInContact && Native->GetSettings().Enabled &&
                        Native->GetSettings().HardstopStiffness > 0 && Native->GetConstrainedParticles()[0] == Handle;
                    const int32 SpringIndex = PhysicsStorage->SpringContacts[WheelIdx];
                    if (Reaction.bNativeHardstopPrepared && PhysicsStorage->Springs && SpringIndex != INDEX_NONE)
                    {
                        FAircraftSuspensionContact Spring;
                        Spring.Chassis = Handle;
                        Spring.Support = !State.bContactFromPenetration ? State.TraceResult.Support : nullptr;
                        Spring.PointCm = Rest + VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionForceOffset);
                        Spring.Axis = Contact.Normal;
                        Spring.CompressionCm = (Config.SuspensionMaxDrop + FVector::DotProduct(Rest - Contact.Target, Down)) * Projection;
                        Spring.StiffnessNPerM = SuspState.EffectiveStiffness_N_m / (Projection * Projection);
                        Spring.DampingNsPerM = SuspState.DampingCoefficient * 100. / (Projection * Projection);
                        Reaction.bNativeSpringPrepared = PhysicsStorage->Springs->SetContact(SpringIndex, Spring);
                        if (Reaction.bNativeSpringPrepared) Reaction.PointCm = Spring.PointCm;
                        PhysicsStorage->SpringContactsUpdated[WheelIdx] = Reaction.bNativeSpringPrepared;
                        if (!Reaction.bNativeSpringPrepared) Reaction.Reason = EAircraftSuspensionFallback::RejectedSpring;
                    }
                    else if (Reaction.bNativeHardstopPrepared) Reaction.Reason = EAircraftSuspensionFallback::MissingSpring;
                }
        }
        if (State.bInContact && !Reaction.bNativeHardstopPrepared && ConstraintProxies.IsValidIndex(WheelIdx))
            if (auto* Proxy = ConstraintProxies[WheelIdx]) if (Proxy->GetHandle())
                if (auto* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>())
                    Proxy->UpdateTargetOnPhysicsThread(Solver, FVector::ZeroVector, nullptr, FVector::UpVector, false);
        if (!Reaction.bNativeSpringPrepared && PhysicsStorage->Springs && PhysicsStorage->SpringContacts[WheelIdx] != INDEX_NONE)
        {
            PhysicsStorage->SpringContactsUpdated[WheelIdx] = false;
            PhysicsStorage->Springs->SetConstraintEnabled(PhysicsStorage->SpringContacts[WheelIdx], false);
        }
        if (State.bInContact)
        {
            Reaction.bDirectSpring = !Reaction.bNativeSpringPrepared;
            Reaction.bDirectHardstop = !Reaction.bNativeHardstopPrepared;
            if (Config.SuspensionMode == EAircraftSuspensionMode::DirectForce) Reaction.Reason = EAircraftSuspensionFallback::ConfiguredDirect;
            else if (!Reaction.bNativeHardstopPrepared) Reaction.Reason = EAircraftSuspensionFallback::MissingTravel;
        }

        // SECTION 2: Suspension spring & damper simulation
        if (State.bInContact)
        {
            const float RawDisplacement = AircraftGearMath::SuspensionOffset(Rest, Contact.Target, Down);
            if (Reaction.bDirectSpring && (!FMath::IsFinite(RawDisplacement) ||
                !FMath::IsFinite(SuspState.EffectiveStiffness_N_cm) || SuspState.EffectiveStiffness_N_cm < 0 ||
                !FMath::IsFinite(SuspState.DampingCoefficient) || SuspState.DampingCoefficient < 0))
            {
                Reaction.Reason = EAircraftSuspensionFallback::InvalidReaction;
                DisableSuspensionContact(WheelIdx);
                continue;
            }
            const float Displacement = FMath::Clamp(RawDisplacement,
                -Config.SuspensionMaxDrop, Config.SuspensionMaxRaise);
            State.SuspensionOffset = Displacement;
            SuspState.SpringDisplacement = Displacement + Config.SuspensionMaxDrop;

            // Seed landing/reacquisition damping from current velocity, not the stale
            // displacement from a previous runway. Subsequent samples match Chaos' derivative.
            const FVector ContactNormal = Contact.Normal;
            const bool bUseContactVelocity = !State.bWasInContact ||
                State.bContactFromPenetration || State.bWasContactFromPenetration;
            float Speed = bUseContactVelocity ?
                AircraftGearMath::ContactCompressionSpeed(State.WorldVelocity, ContactNormal, Down) :
                (RawDisplacement - SuspState.LastDisplacement) / DeltaTime;
            if (Reaction.bDirectSpring)
            {
                const FVector ChassisCOM = VehicleWorldTransform.TransformPosition(FVector(Handle->CenterOfMass()));
                FVector RelativeVelocity = FVector(Handle->GetV()) + FVector::CrossProduct(
                    FVector(Handle->GetW()), Reaction.PointCm - ChassisCOM);
                if (!State.bContactFromPenetration && State.TraceResult.Support)
                    if (auto* Support = State.TraceResult.Support->CastToKinematicParticle())
                    {
                        const FTransform Pose(FQuat(Support->GetR()), FVector(Support->GetX()));
                        const auto* Rigid = State.TraceResult.Support->CastToRigidParticle();
                        const FVector SupportCOM = Rigid ? Pose.TransformPosition(FVector(Rigid->CenterOfMass())) : Pose.GetLocation();
                        RelativeVelocity -= FVector(Support->GetV()) + FVector::CrossProduct(
                            FVector(Support->GetW()), Reaction.PointCm - SupportCOM);
                    }
                double AxialSpeed = 0;
                if (Reaction.PointCm.ContainsNaN() || !AircraftGearMath::SuspensionAxialSpeed(RelativeVelocity, ContactNormal, Projection, AxialSpeed))
                {
                    Reaction.Reason = EAircraftSuspensionFallback::InvalidReaction;
                    DisableSuspensionContact(WheelIdx);
                    continue;
                }
                Speed = float(AxialSpeed);
            }
            SuspState.LastDisplacement = RawDisplacement;
            SuspState.LastSpeed = Speed;
            float SpringForce_N = AircraftGearMath::SpringForce(SuspState.SpringDisplacement,
                Speed, SuspState.EffectiveStiffness_N_cm, SuspState.DampingCoefficient);

            if (Reaction.bDirectHardstop &&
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

            if (Reaction.bDirectSpring)
            {
                FVector ForceWorldN;
                if (!AircraftGearMath::SuspensionNormalReaction(SpringForce_N, ContactNormal, Projection, ForceWorldN))
                {
                    Reaction.Reason = EAircraftSuspensionFallback::InvalidReaction;
                    DisableSuspensionContact(WheelIdx);
                    continue;
                }
                Reaction.NormalForceN = SpringForce_N / Projection;
                AddContactForce(Handle, ForceWorldN * 100., Reaction.PointCm, State);
            }
        }
        else
        {
            DisableSuspensionContact(WheelIdx);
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

    // Retain the authored reduced load-difference coupling, but complete its
    // wheel/support transactions. The massless-wheel model requires two clean
    // contacts; an unloaded contact cannot carry tensile suspension reaction.
    for(const auto& Pair:PhysicsStorage->AntiRollPairs)
    {
        const int32 A=Pair.FirstWheelIndex,B=Pair.SecondWheelIndex;
        if(!WheelStates.IsValidIndex(A)||!WheelStates.IsValidIndex(B)||A==B||bWheelLost[A]||bWheelLost[B])continue;
        auto& SA=WheelStates[A];auto& SB=WheelStates[B];
        if(!SA.bInContact||!SB.bInContact||SA.bContactFromPenetration||SB.bContactFromPenetration)continue;
        const float ProjectionA=float(FVector::DotProduct(VehicleUpAxis,-VehicleWorldTransform.TransformVectorNoScale(WheelConfigs[A].SuspensionAxis)));
        const float ProjectionB=float(FVector::DotProduct(VehicleUpAxis,-VehicleWorldTransform.TransformVectorNoScale(WheelConfigs[B].SuspensionAxis)));
        if(ProjectionA<=UE_SMALL_NUMBER||ProjectionB<=UE_SMALL_NUMBER)continue;
        const float Requested=AircraftGearMath::AntiRollForceNewtons(SusForces[A],SusForces[B],Pair.RollbarScaling);
        const float Transfer=FMath::Clamp(Requested,-SA.SpringForce/ProjectionA,SB.SpringForce/ProjectionB);
        // The bar is attached to the chassis, not to terrain-dependent tire
        // patches. Deliberately staggered mounts retain their physical moment.
        const FVector MountA = VehicleWorldTransform.TransformPosition(
            SuspensionStates[A].LocalRestPosition + WheelConfigs[A].SuspensionForceOffset);
        const FVector MountB = VehicleWorldTransform.TransformPosition(
            SuspensionStates[B].LocalRestPosition + WheelConfigs[B].SuspensionForceOffset);
        AddContactForce(Handle,VehicleUpAxis*(Transfer*100.f),MountA,SA);
        AddContactForce(Handle,VehicleUpAxis*(-Transfer*100.f),MountB,SB);
        SA.SpringForce+=Transfer*ProjectionA;SB.SpringForce-=Transfer*ProjectionB;
        SA.WheelLoadForce=FMath::Lerp(SuspensionStates[A].RestingForce,SA.SpringForce,WheelConfigs[A].WheelLoadRatio);
        SB.WheelLoadForce=FMath::Lerp(SuspensionStates[B].RestingForce,SB.SpringForce,WheelConfigs[B].WheelLoadRatio);
    }
}

void FAircraftGearSimulation::ProcessSteering(float DeltaTime, const FAircraftGearCommand& Command)
{
    const float SteeringCommand = AircraftGearMath::FiniteClamp(Command.SteeringCommand, -1.0f, 1.0f, 0.0f);

    for (int32 i = 0; i < WheelConfigs.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FAircraftWheelPhysicsConfig& Config = WheelConfigs[i];
        if(bWheelLost[i]){State.SteeringAngle=State.SteeringTargetAngle=State.SteeringSpeedScale=0;continue;}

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
            const auto Curve = PhysicsStorage->Steering[i];
            if (Curve.IsValid())
            {
                SpeedScale = AircraftGearMath::FiniteClamp(
                    EvaluateCurve_Internal(PhysicsStorage->Curves, Curve, AbsForwardSpeed_cm, SpeedScale), 0.0f, 1.0f, SpeedScale);
            }

            const float TargetAngle = SteeringCommand * WheelAuthority[i] * Config.MaxSteeringAngleDegrees * SpeedScale;
            State.SteeringSpeedScale = SpeedScale;
            State.SteeringTargetAngle = TargetAngle;

            if (Config.SteeringRateDegreesPerSecond > 0.0f)
            {
                // Sole physical steering actuator; valid positive DeltaTime is checked by Simulate.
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

void FAircraftGearSimulation::ApplyWheelFrictionForces(float DeltaTime, const FAircraftGearCommand& Command, Chaos::FPBDRigidParticleHandle* Handle)
{
    int32 SurvivingWheels=0;for(int32 I=0;I<WheelConfigs.Num();++I)SurvivingWheels+=bWheelLost[I]?0:1;
    const float VehicleMassPerWheel = FMath::IsFinite(LastParticleMass) ?
        FMath::Max(0.0f, LastParticleMass) / FMath::Max(1, SurvivingWheels) : 0.0f;

    for (int32 i = 0; i < WheelConfigs.Num(); ++i)
    {
        FGearWheelRuntimeState& State = WheelStates[i];
        const FGearSuspensionState& SuspState = SuspensionStates[i];
        const FAircraftWheelPhysicsConfig& Config = WheelConfigs[i];
        if(bWheelLost[i]){State=FGearWheelRuntimeState();continue;}
        const float CommandedBrakePressure = Config.bAffectedByBrake ? ResolveGearBrakePressure(
            Config.BrakeSide, Command.LeftBrakeCommand, Command.RightBrakeCommand)*WheelAuthority[i] : 0.0f;

        // Contact-only telemetry must never leak from the previous runway sample.
        State.bIsSlipping = false;
        State.SlipMagnitude = 0.0f;
        State.bIsSkidding = false;
        State.SkidMagnitude = 0.0f;
        State.SlipAngle = 0.0f;
        State.bAntiSkidActive = false;
        State.bBrakeFallbackActive = State.bBrakeSolveFailed = false;
#if WITH_DEV_AUTOMATION_TESTS
        State.CapturedGripN=0;
#endif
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

        if (const auto* ChassisProxy = Handle->PhysicsProxy(); ChassisProxy && State.TraceResult.Support)
        {
            const auto* Support = State.TraceResult.Support;
            const auto* SupportProxy = Support->PhysicsProxy();
            if ((SupportProxy && SupportProxy->GetSolverBase() != ChassisProxy->GetSolverBase()) ||
                (!SupportProxy && Support->ObjectState() != Chaos::EObjectStateType::Static))
            { State.bBrakeSolveFailed = true; continue; }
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

        // Wheel-center rolling/spin uses both bodies at the center. Contact
        // lateral/longitudinal demand and its stopping bound keep GroundSpeedX.
        FVector RelativeW(Handle->GetW());
        if(State.TraceResult.Support)if(auto* Moving=State.TraceResult.Support->CastToKinematicParticle())
            RelativeW-=FVector(Moving->GetW());
        const FVector CenterVelocity=State.WorldVelocity+FVector::CrossProduct(RelativeW,State.WorldLocation-State.TraceResult.ImpactPoint);
        const FVector CenterGround(FVector::DotProduct(CenterVelocity,GroundXVector),FVector::DotProduct(CenterVelocity,GroundYVector),0);
        const float RollingSpeed=float(SteeringRotator.UnrotateVector(CenterGround).X);
        const float FreeRollAngularVelocityRadS =
            AircraftGearMath::FreeRollingAngularVelocityRadS(RollingSpeed, SafeRadius_cm);

        // ── Longitudinal Forces (Braking & Rolling Resistance) ──────────
        const float SafeWheelLoad_N = FMath::IsFinite(State.WheelLoadForce) ?
            FMath::Max(0.0f, State.WheelLoadForce) : FMath::Max(0.0f, SuspState.RestingForce);
        // WheelLoadForce is the axial analytic/rest-load blend, not a
        // contact-normal reaction. Project it once for every tire load consumer.
        // SuspensionAxis is normalized at initialization; rotation adds no scale.
        const FVector StrutForceDirection = -VehicleWorldTransform.TransformVectorNoScale(Config.SuspensionAxis);
        const float NormalLoadProjection = static_cast<float>(FMath::Max(0.0,
            FVector::DotProduct(StrutForceDirection, GroundZVector)));
        const float NormalWheelLoad_N = SafeWheelLoad_N * NormalLoadProjection;
        const double AvailableGrip = static_cast<double>(NormalWheelLoad_N) *
            Config.FrictionForceMultiplier * State.SurfaceFriction;
        const float AvailableGrip_N = FMath::IsFinite(AvailableGrip) ? static_cast<float>(FMath::Min(
            AvailableGrip, static_cast<double>(TNumericLimits<float>::Max() / 100.0f))) : 0.0f;
#if WITH_DEV_AUTOMATION_TESTS
        if(bCaptureBalance)State.CapturedGripN=AvailableGrip_N;
#endif
        const float LongStopForce_N = AircraftGearMath::StoppingForceMagnitude(
            VehicleMassPerWheel, GroundSpeedX, DeltaTime);
        float LongForce_N = 0.0f;
        const bool bBraking = CommandedBrakePressure > 0.001f && Config.bAffectedByBrake &&
            Config.MaxBrakeTorque > 0.0f;

        if (!bBraking)
        {
            const float RollingResistance_N = 0.015f * NormalWheelLoad_N;
            LongForce_N = -FMath::Sign(GroundSpeedX) *
                FMath::Min(RollingResistance_N, LongStopForce_N);
        }

        // ── Lateral Forces (Cornering & Sideslip) ────────────────────────
        // Do not suppress sub-threshold slip: a warm rotor/contact transient
        // can leave residual lateral speed. The stopping bound below makes
        // its force vanish continuously at rest without disabling resistance.
        const float SlipAngle_rad = AircraftGearMath::LateralSlipAngleRadians(
            SteeredLocalVel.Y,GroundSpeedX);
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
        const auto LateralCurve = PhysicsStorage->Lateral[i];
        if (LateralCurve.IsValid())
        {
            // Matches Epic WheelSystem.cpp line 161 (X is degrees, Y scaled to Newtons)
            const double CurveForce_N = static_cast<double>(EvaluateCurve_Internal(PhysicsStorage->Curves, LateralCurve, State.SlipAngle, 0.f)) * 100.0;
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

        // Bound an impulse against point-relative speed, including chassis
        // rotation and dynamic support reaction. Split the effective mass among
        // surviving wheels because all tire impulses are accumulated together.
        const FVector LateralInGround=SteeringRotator.RotateVector(FVector::RightVector);
        const FVector LateralWorld=GroundXVector*LateralInGround.X+GroundYVector*LateralInGround.Y;
        auto PointInverseMass=[&](Chaos::FPBDRigidParticleHandle* Particle, const FVector& Axis)
        {
            const FQuat BodyToWorld(Particle->GetR());
            const FVector COMWorld=FVector(Particle->GetX())+BodyToWorld.RotateVector(FVector(Particle->CenterOfMass()));
            return AircraftGearMath::PointInverseEffectiveMass(Particle->InvM(),FVector(Particle->InvI()),
                BodyToWorld*FQuat(Particle->RotationOfMass()),State.TraceResult.ImpactPoint-COMWorld,Axis);
        };
        double InverseEffectiveMass=PointInverseMass(Handle, LateralWorld);
        if(State.TraceResult.Support)
        {
            auto* Support=State.TraceResult.Support->CastToRigidParticle();
            if(Support&&Support!=Handle&&Support->IsDynamic())
                InverseEffectiveMass+=PointInverseMass(Support, LateralWorld);
        }
        const float LateralStoppingMass=InverseEffectiveMass>0?static_cast<float>(FMath::Min(
            double(VehicleMassPerWheel),1./(InverseEffectiveMass*FMath::Max(1,SurvivingWheels)))):0.f;
        const float LatStopForce_N = AircraftGearMath::StoppingForceMagnitude(
            LateralStoppingMass, SteeredLocalVel.Y, DeltaTime);
        if (LatForce_N > LatStopForce_N)
        {
            LatForce_N = LatStopForce_N;
        }

        // Direction: oppose lateral slip velocity (matches Epic WheelSystem.cpp lines 168-171)
        if (SteeredLocalVel.Y > 0.0f)
        {
            LatForce_N = -LatForce_N;
        }

        const bool bSkidMotionValid=AircraftGearMath::HasMeaningfulSkidMotion(SteeredLocalVel.Y,GroundSpeedX);
        State.bIsSkidding = bSkidMotionValid&&State.SlipAngle > Config.SkidThreshold;
        State.SkidMagnitude = bSkidMotionValid?State.SlipAngle:0.f;

        if (bBraking && PhysicsStorage->Brakes && AvailableGrip_N > 0)
        {
            const FVector LongitudinalInGround = SteeringRotator.RotateVector(FVector::ForwardVector);
            FAircraftBrakeContact Contact;
#if WITH_DEV_AUTOMATION_TESTS
            Contact.bCaptureBalance=bCaptureBalance;
#endif
            Contact.Chassis = Handle; Contact.Support = State.TraceResult.Support;
            Contact.PointCm = State.TraceResult.ImpactPoint;
            Contact.Longitudinal = GroundXVector * LongitudinalInGround.X + GroundYVector * LongitudinalInGround.Y;
            Contact.Lateral = LateralWorld;
            Contact.MaximumBrakeForceN = double(CommandedBrakePressure) * Config.MaxBrakeTorque / SafeRadius_m;
            Contact.GripN = AvailableGrip_N; Contact.LateralForceN = LatForce_N;
            Contact.SkidRetention = Config.SideSlipModifier;
            Contact.bAntiSkidOperational = AircraftGearMath::IsAntiSkidOperational(
                Config.bAntiSkidEnabled, GroundSpeedX, Config.AntiSkidMinimumSpeedKnots);
            const int32 ContactIndex = PhysicsStorage->BrakeContacts[i];
            const bool Accepted = PhysicsStorage->Brakes->SetContact(ContactIndex, Contact);
            // A refreshed, rejected pair retains its quarantine until contact
            // loss/release. It owns no native reaction and takes fallback below.
            PhysicsStorage->BrakeContactsUpdated[i] = ContactIndex >= 0 && ContactIndex < PhysicsStorage->Brakes->GetNumConstraints();
            if (Accepted) continue;
        }
        double BrakeForceN = 0, RollingForceN = LongForce_N;
        if (bBraking)
        {
            State.bBrakeFallbackActive = true;
            const FVector LongInGround = SteeringRotator.RotateVector(FVector::ForwardVector);
            const FVector LongWorld = GroundXVector * LongInGround.X + GroundYVector * LongInGround.Y;
            double K = PointInverseMass(Handle, LongWorld);
            if (State.TraceResult.Support)
                if (auto* Support = State.TraceResult.Support->CastToRigidParticle(); Support && Support != Handle && Support->IsDynamic())
                    K += PointInverseMass(Support, LongWorld);
            const double StoppingMass = K > 0 ? FMath::Min(double(VehicleMassPerWheel), 1. / (K * FMath::Max(1, SurvivingWheels))) : 0;
            const double StopN = StoppingMass * FMath::Abs(double(GroundSpeedX)) * .01 / DeltaTime;
            RollingForceN = -FMath::Sign(GroundSpeedX) * FMath::Min(.015 * NormalWheelLoad_N, StopN);
            const double CapacityN = double(CommandedBrakePressure) * Config.MaxBrakeTorque / SafeRadius_m;
            BrakeForceN = -FMath::Sign(GroundSpeedX) * FMath::Min(CapacityN, FMath::Max(0., StopN - FMath::Abs(RollingForceN)));
            if (AircraftGearMath::IsAntiSkidOperational(Config.bAntiSkidEnabled, GroundSpeedX, Config.AntiSkidMinimumSpeedKnots))
            {
                double Combined = RollingForceN + BrakeForceN;
                State.bAntiSkidActive = AircraftGearMath::ApplyAntiSkidBrakeLimit(double(AvailableGrip_N), double(LatForce_N), Combined);
                BrakeForceN = FMath::Sign(BrakeForceN) * FMath::Max(0., FMath::Abs(Combined) - FMath::Abs(RollingForceN));
            }
        }
        double CombinedLongN = RollingForceN + BrakeForceN, CombinedLatN = LatForce_N;
        const double BeforeGrip = CombinedLongN;
        const bool GripClipped = AircraftGearMath::ApplyFrictionCircle(double(AvailableGrip_N), double(Config.SideSlipModifier), CombinedLongN, CombinedLatN);
        const double GripScale = BeforeGrip != 0 ? FMath::Abs(CombinedLongN / BeforeGrip) : 0;
        State.AppliedBrakeTorqueNm = float(FMath::Abs(BrakeForceN) * GripScale * SafeRadius_m);
        LongForce_N = float(CombinedLongN); LatForce_N = float(CombinedLatN);
        // Zero grip cannot react on the chassis; hydraulic braking may still
        // lock the wheel. Operational anti-skid otherwise preserves rolling spin.
        State.bIsLocked = bBraking && (AvailableGrip_N <= 0 || FMath::Abs(GroundSpeedX) <= 1 ||
            (GripClipped && !AircraftGearMath::IsAntiSkidOperational(Config.bAntiSkidEnabled, GroundSpeedX, Config.AntiSkidMinimumSpeedKnots)));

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

void FAircraftGearSimulation::FillOutput(FAircraftGearPhysicsPacket& Output) const
{
    int32 NumWheels = WheelConfigs.Num();
    Output.Reset();
    if(!bInitialized || NumWheels>AircraftLimits::MaxGearWheels)return;
    Output.WheelCount=uint8(NumWheels);
    Output.bSprungLoadEquilibriumValid=bSprungLoadEquilibriumValid;

    Output.bAnyWheelOnGround = false;
    Output.WheelContactMask = 0;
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
        const FAircraftWheelPhysicsConfig& Config = WheelConfigs[i];
        FAircraftWheelPhysicsPacket& OutWheel = Output.Wheels[i];
        if(bWheelLost[i]){OutWheel={};continue;}

        OutWheel.bInContact = State.bInContact;
        OutWheel.SteeringAngleDegrees = State.SteeringAngle;
        OutWheel.SteeringTargetAngleDegrees = State.SteeringTargetAngle;
        OutWheel.SteeringSpeedScale = State.SteeringSpeedScale;
        OutWheel.SpinAngleDegrees = State.RotationAngleDegrees;
        OutWheel.AngularVelocityRadPerSecond = State.AngularVelocityRadPerSecond;
        OutWheel.SuspensionOffsetCm = State.SmoothedSuspensionOffset;
        OutWheel.SmoothedSuspensionOffsetCm = State.SmoothedSuspensionOffset;
        OutWheel.WheelRadiusCm = Config.WheelRadius;
        OutWheel.SpringForceN = State.SpringForce;
        OutWheel.WheelLoadForceN = State.WheelLoadForce;
        OutWheel.SlipAngleDegrees = State.SlipAngle;
        OutWheel.bIsSlipping = State.bIsSlipping;
        OutWheel.SlipMagnitudePercent = State.SlipMagnitude;
        OutWheel.bIsSkidding = State.bIsSkidding;
        OutWheel.SkidMagnitudeDegrees = State.SkidMagnitude;
        OutWheel.SkidNormal = State.bInContact && !State.WorldVelocity.ContainsNaN() ?
            State.WorldVelocity.GetSafeNormal() : FVector::ZeroVector;
        OutWheel.AppliedBrakeTorqueNm = State.AppliedBrakeTorqueNm;
        OutWheel.AppliedBrakePressure = State.AppliedBrakePressure;
        OutWheel.bBrakeFallbackActive = State.bBrakeFallbackActive;
        OutWheel.bBrakeSolveFailed = State.bBrakeSolveFailed;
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
            Output.WheelContactMask |= uint16(1u << i);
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

    int32 SurvivingWheels=0;for(int32 I=0;I<NumWheels;++I)SurvivingWheels+=bWheelLost[I]?0:1;
    Output.GroundSupportRatio = AircraftGearMath::GroundSupportRatio(
        SupportedExpectedLoad_N, TotalExpectedLoad_N, NumCleanContacts, SurvivingWheels);
}

bool FAircraftGearSimulation::IsAnyWheelOnGround() const
{
    for (int32 I=0;I<WheelStates.Num();++I)
    {
        if (!bWheelLost[I] && WheelStates[I].bInContact) return true;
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

bool FAircraftGearSimulation::ComputeSprungMasses(const TArray<FVector>& WheelPositions, const FVector& LocalCOM, float TotalMass, TArray<float>& OutSprungMasses)
{
    const bool bBalanced=AircraftGearMath::ComputeSprungMasses(WheelPositions, LocalCOM, TotalMass, OutSprungMasses);
    if (!bBalanced)
    {
        UE_LOG(LogTemp, Warning, TEXT("Landing gear initialization cannot balance the imported root-body COM using positive wheel loads; using preliminary equal-load estimates (mass %.3f kg, local COM %.3f/%.3f/%.3f cm). The physics callback refreshes loads from the installed aircraft mass/COM before gear simulation; verify authoritative equilibrium diagnostics."),TotalMass,LocalCOM.X,LocalCOM.Y,LocalCOM.Z);
    }
    return bBalanced;
}

void FAircraftGearSimulation::AddForceAtPosition(Chaos::FPBDRigidParticleHandle* Handle, const FVector& Force, const FVector& Position) const
{
    if (!Handle) return;

    FVector COM = VehicleWorldTransform.TransformPosition(FVector(Handle->CenterOfMass()));
    FVector Torque = FVector::CrossProduct(Position - COM, Force);

#if WITH_DEV_AUTOMATION_TESTS
    if(bCaptureBalance) { DirectForceWorldN+=Force*.01; DirectMomentWorldNm+=Torque*.0001; }
#endif
    Handle->AddForce(Chaos::FVec3(Force), false);
    Handle->AddTorque(Chaos::FVec3(Torque), false);
}

void FAircraftGearSimulation::AddContactForce(Chaos::FPBDRigidParticleHandle* Handle, const FVector& Force,
    const FVector& Position, const FGearWheelRuntimeState& State) const
{
    AddForceAtPosition(Handle, Force, Position);
#if WITH_DEV_AUTOMATION_TESTS
    if(bCaptureBalance && Handle)for(int32 I=0;I<WheelStates.Num();++I)if(&WheelStates[I]==&State)
    {
        auto& W=CapturedWheelForces[I];const FVector Moment=FVector::CrossProduct(Position-VehicleWorldTransform.TransformPosition(FVector(Handle->CenterOfMass())),Force)*.0001;
        if(bCaptureTirePhase){W.TireForceWorldN+=Force*.01;W.TireMomentWorldNm+=Moment;}
        else {W.SuspensionForceWorldN+=Force*.01;W.SuspensionMomentWorldNm+=Moment;}
        break;
    }
#endif
    // An initially-overlapped sweep does not have a reliable impact point for a
    // dynamic support reaction. The chassis hard stop remains authoritative;
    // wait for a clean trace before applying equal-and-opposite support force.
    if (State.bContactFromPenetration) return;
    if (!State.TraceResult.Support) return;
    Chaos::FPBDRigidParticleHandle* Support = State.TraceResult.Support->CastToRigidParticle();
    if (!Support || Support == Handle || !Support->IsDynamic()) return;
    // Sleeping rigid bodies still have finite mass. AddForce only accumulates
    // acceleration, so wake through the owning evolution to update active views
    // and island sleep state before this reaction is integrated. A zero force
    // must not wake an otherwise resting support.
    if (Support->IsSleeping() && !Force.IsZero())
        if (auto* Proxy = Support->PhysicsProxy())
            if (auto* Solver = Proxy->GetSolver<Chaos::FPhysicsSolver>())
                Solver->GetEvolution()->WakeParticle(Support);
    const FTransform SupportTransform(FQuat(Support->GetR()), FVector(Support->GetX()));
    const FVector SupportCOM = SupportTransform.TransformPosition(FVector(Support->CenterOfMass()));
    const FVector Reaction = -Force;
    Support->AddForce(Chaos::FVec3(Reaction), false);
    Support->AddTorque(Chaos::FVec3(FVector::CrossProduct(Position - SupportCOM, Reaction)), false);
}

#if WITH_DEV_AUTOMATION_TESTS
void FAircraftGearSimulation::CaptureBalance(FAircraftGroundBalance& Out,const FTransform& PreSolveChassis) const
{
    Out.WheelCount=uint32(WheelStates.Num());Out.bSprungEquilibriumValid=bSprungLoadEquilibriumValid;
    Out.DirectForceWorldN=DirectForceWorldN;Out.DirectMomentWorldNm=DirectMomentWorldNm;
    for(uint32 I=0;I<Out.WheelCount;++I)
    {
        auto& W=Out.Wheels[I];const auto& S=WheelStates[I];const auto& C=WheelConfigs[I];
        const auto& Reaction=S.SuspensionReaction;
        W.RequestedSuspensionMode=uint8(C.SuspensionMode);W.SuspensionFallbackReason=uint8(Reaction.Reason);
        W.bNativeSpringPrepared=Reaction.bNativeSpringPrepared;W.bNativeHardstopPrepared=Reaction.bNativeHardstopPrepared;
        W.bDirectSpring=Reaction.bDirectSpring;W.bDirectHardstop=Reaction.bDirectHardstop;
        W.ReactionPointM=Reaction.PointCm*.01;W.SuspensionProjection=Reaction.Projection;W.AppliedNormalForceN=Reaction.NormalForceN;
        W.MountWorldM=PreSolveChassis.TransformPosition(SuspensionStates[I].LocalRestPosition+C.SuspensionForceOffset)*.01;
        W.ContactWorldM=S.TraceResult.ImpactPoint*.01;W.Normal=S.TraceResult.Normal;
        W.RelativeVelocityMps=S.WorldVelocity*.01;W.ReferenceLoadN=S.WheelLoadForce;W.SpringReferenceN=S.SpringForce;
        W.GripN=S.CapturedGripN;W.MaterialFriction=S.SurfaceFriction;W.RadiusM=C.WheelRadius*.01;
        W.TireForceWorldN=CapturedWheelForces[I].TireForceWorldN;W.TireMomentWorldNm=CapturedWheelForces[I].TireMomentWorldNm;
        W.SuspensionForceWorldN=CapturedWheelForces[I].SuspensionForceWorldN;W.SuspensionMomentWorldNm=CapturedWheelForces[I].SuspensionMomentWorldNm;
        W.SteeringTarget=S.SteeringTargetAngle;W.SteeringActual=S.SteeringAngle;W.Pressure=S.AppliedBrakePressure;
        W.bContact=S.bInContact;W.bRecovery=S.bContactFromPenetration;W.bLost=bWheelLost[I];W.bFallback=S.bBrakeFallbackActive;W.bSolveFailed=S.bBrakeSolveFailed;
        if(!W.bLost && W.bContact && ConstraintProxies.IsValidIndex(I) && C.SuspensionMode==EAircraftSuspensionMode::NativeChaosConstraint)
            if(auto* Proxy=ConstraintProxies[I])if(auto* H=Proxy->GetHandle())if(H->GetSettings().Enabled)
                if(auto* Solver=Proxy->GetSolver<Chaos::FPhysicsSolver>())
                {
                    const auto& R=Solver->GetSuspensionConstraints().GetResults(H->GetConstraintIndex());
                    W.SpringPushOut=FVector(R.NetPushOut);W.HardStopPushOut=FVector(R.HardStopNetPushOut);W.HardStopImpulse=FVector(R.HardStopNetImpulse);
                    const int32 SpringIndex = PhysicsStorage->SpringContacts[I];
                    if (PhysicsStorage->Springs && SpringIndex != INDEX_NONE)
                    {
                        const auto& Spring = PhysicsStorage->Springs->GetResult(SpringIndex);
                        W.bNativeSpringSolved=Spring.bValid;
                        if (Spring.bValid) W.SpringPushOut += Spring.PushOut;
                    }
                    W.bNativeSuspension=true;
                }
        const int32 Index=PhysicsStorage->BrakeContacts[I];
        if(PhysicsStorage->Brakes && Index!=INDEX_NONE && PhysicsStorage->Brakes->IsConstraintEnabled(Index))
        {
            const auto& R=PhysicsStorage->Brakes->GetResult(Index);W.bNativeBrake=R.bValid;
            if(R.bValid){W.TangentialImpulseNs=R.ImpulseWorldNs;W.TangentialAngularImpulseNms=R.AngularImpulseWorldNms;}
        }
    }
}
#endif
