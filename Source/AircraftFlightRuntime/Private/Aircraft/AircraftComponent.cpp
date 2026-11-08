// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aircraft/AircraftComponent.h"
#include "Animation/AircraftGearAnimation.h"
#include "LandingGear/AircraftGearConstraintStorage.h"
#include "LandingGear/AircraftGearSimulation.h"
#include "Simulation/AircraftPhysicsAsync.h"
#include "Configuration/AircraftConfigSnapshot.h"
#include "Controls/AircraftControlLawRuntime.h"
#include "Controls/AircraftBuiltInControlLaws.h"
#include "Controls/AircraftTrimTransport.h"
#include "Propulsion/PhysicsPropulsion.h"
#include "MassBalance/PhysicsMassBalance.h"
#include "Damage/AircraftDamageTransport.h"
#include "MassBalance/AircraftFuelTransport.h"
#include "Animation/AircraftAnimationInstance.h"
#include "LandingGear/AircraftGearMath.h"
#include "Simulation/PhysicsSceneQueries.h"
#include "PBDRigidsSolver.h"
#include "Aircraft/AircraftRootBodyPolicy.h"
#include "Physics/Experimental/PhysScene_Chaos.h"
#include "DrawDebugHelpers.h"
#if WITH_DEV_AUTOMATION_TESTS
#include "HAL/IConsoleManager.h"
DEFINE_LOG_CATEGORY_STATIC(LogJetFlightGroundTrace,Log,All);
static TAutoConsoleVariable<int32> CVarAircraftGroundTrace(TEXT("JetFlight.GroundTrace"),0,
    TEXT("Development ground balance records for every completed solver step. 0 off, 1 on. GT formatting; no force changes."));
#endif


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

UAircraftComponent::UAircraftComponent(FVTableHelper& Helper) : Super(Helper) {}
UAircraftComponent::~UAircraftComponent() = default;

UAircraftComponent::UAircraftComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.bRunOnAnyThread = false;
    PrimaryComponentTick.TickGroup = TG_PrePhysics;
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
    SetAsyncPhysicsTickEnabled(false);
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
        if (!TryNormalizeAircraftSpindleAxis(Setup.SpindleAxis, Result.SpindleAxis))
            UE_LOG(LogTemp, Warning, TEXT("Gear wheel %d (%s) has invalid SpindleAxis; animation uses bone-local +Y."),
                WheelIndex, *Setup.BoneName.ToString());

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
        Result.SpindleAxis = NormalizeAircraftSpindleAxis(Setup.SpindleAxis);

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
        Result.SpinAngleDegrees = SpinDegrees;
        Result.SteeringAngleDegrees = SteeringDegrees;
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

bool UAircraftComponent::RebuildPhysicsConfiguration_GameThread(FText& OutError)
{
    check(IsInGameThread());
    if(!FlightConfiguration)
        FlightConfiguration=LoadObject<UFixedWingFlightConfig>(nullptr,
            TEXT("/AircraftFlight/Airframes/DA_F16C_B50_Realistic.DA_F16C_B50_Realistic"));
    if(!FlightConfiguration)
    {
        OutError=FText::FromString(TEXT("The shipped F-16 flight asset could not be loaded from /AircraftFlight/Airframes/DA_F16C_B50_Realistic."));
        return false;
    }
    auto Candidate=MakeShared<FAircraftPhysicsConfig>();
    TArray<FText> Errors;
    if(!BuildAircraftPhysicsSnapshot_GameThread(*FlightConfiguration,ConfigurationRevision+1,*Candidate,Errors))
    {
        FString Combined;for(const auto& Error:Errors){Combined+=Error.ToString()+TEXT("\n");}
        OutError=FText::FromString(Combined);return false;
    }
    auto Laws=MakeShared<FAircraftPreparedControlLaws>();
    if(!BuildAircraftControlLawBank_GameThread(*FlightConfiguration,*Candidate,Laws->Bank,Laws->Bindings,Laws->Metadata,Errors))
    {
        FString Combined;for(const auto& E:Errors)Combined+=E.ToString()+TEXT("\n");
        OutError=FText::FromString(Combined);return false;
    }
    Laws->Tables=Candidate->Tables;
    for(uint8 I=0;I<Laws->Bank.SurfaceCount;++I)Laws->SurfaceIds[I]=Candidate->Controls.Actuators[I].SurfaceId;
    const bool bLawLayoutChanged=CachedControlLaws && !AircraftControlLawBindingsCompatible(*CachedControlLaws,*Laws);
    if(AircraftPhysicsAsync && CachedPhysicsConfiguration && Candidate->Controls.TrimLayoutHash!=CachedPhysicsConfiguration->Controls.TrimLayoutHash)
    {OutError=FText::FromString(TEXT("Live trim travel change rejected; destroy physics state before installing and recreating."));return false;}
    CaptureFuelCheckpoint_GameThread();
    if(!FuelLedger)FuelLedger=MakeShared<FAircraftFuelLedger>();
    const bool bSameFuelLayout=FuelLedger->bBound && FuelLedger->LayoutHash==Candidate->MassBalance.FuelLayoutHash;
    if(bSameFuelLayout && FuelLedger->Checkpoint.bValid)
        for(uint8 I=0;I<Candidate->MassBalance.TanksCount;++I)
            if(FuelLedger->Checkpoint.Fuel.Tanks[I].FuelKg>Candidate->MassBalance.Tanks[I].CapacityKg)
            {OutError=FText::FromString(TEXT("Live fuel capacity reduction below inventory rejected; drain fuel first."));return false;}
    const bool bTopologyChanged=CachedPhysicsConfiguration && Candidate->TopologyHash!=CachedPhysicsConfiguration->TopologyHash;
    if(!ValidateAircraftDamageBindings_GameThread(FlightConfiguration->FlightConfiguration.Damage,GetMesh(),GearWheelSetups,OutError)) return false;
    if(!DamageLedger) DamageLedger=MakeShared<FAircraftDamageLedger>();
    if(!DamageLedger->Bind(FlightConfiguration->FlightConfiguration.Damage,
        AircraftDamageBindingTopology_GameThread(GetMesh(),GearWheelSetups,Candidate->TopologyHash),SimulationEpoch,Candidate->Revision))
    {OutError=FText::FromString(TEXT("Live damage topology edit rejected: respawn or explicitly reset the aircraft first."));return false;}
    const bool bFirstFuelBinding = !FuelLedger->bBound;
    const bool bFuelLayoutChanged = FuelLedger->Bind(Candidate->MassBalance.FuelLayoutHash);
    if(bFirstFuelBinding || bFuelLayoutChanged)
    {
        if(bFuelLayoutChanged)
        {
            UE_LOG(LogTemp,Warning,TEXT("Fuel layout changed: resetting inventory and reseeding tank/route switches."));
            RawAircraftInput.FuelCommandInput.TankFeedOpenMask = 0xFFFF;
        }
        RawAircraftInput.FuelCommandInput.FuelTransferEnabledMask =
            MakeInitialFuelCommandInput_Internal(Candidate->MassBalance).FuelTransferEnabledMask;
    }
    if(!TrimLedger)TrimLedger=MakeShared<FAircraftTrimLedger>();
    if(TrimLedger->bBound&&TrimLedger->LayoutHash!=Candidate->Controls.TrimLayoutHash)RawAircraftInput.FlightControlInput.Trim={};
    TrimLedger->Bind(Candidate->Controls.TrimLayoutHash);
    RebindControlLawIntent_GameThread(*Laws);
    CachedPhysicsConfiguration=Candidate;CachedControlLaws=Laws;ConfigurationRevision=Candidate->Revision;
    if(ControlLawRuntime)ControlLawRuntime->Sources.Add(Laws);
    RawAircraftInput.EnginesNumber = Candidate->EngineCount;
    if((bTopologyChanged||bLawLayoutChanged) && AircraftPhysicsAsync) RecreatePhysicsState();
    return true;
}

void UAircraftComponent::SetFlightConfiguration(UFixedWingFlightConfig* NewConfiguration)
{
    check(IsInGameThread());
    UFixedWingFlightConfig* Previous=FlightConfiguration;
    FlightConfiguration=NewConfiguration;
    FText Error;
    if(!RebuildPhysicsConfiguration_GameThread(Error))
    {
        FlightConfiguration=Previous;
        UE_LOG(LogTemp,Error,TEXT("Aircraft configuration rejected: %s"),*Error.ToString());
    }
    else if(!AircraftPhysicsAsync && IsRegistered() && ShouldCreatePhysicsState())
    {
        RecreatePhysicsState();
    }
}

EAircraftDamageReportResult UAircraftComponent::ReportDamageAtBone(FName HitBoneName, float DamageAmount)
{
    check(IsInGameThread());
    if (!GetOwner() || !GetOwner()->HasAuthority()) return EAircraftDamageReportResult::NotAuthority;
    if (!FMath::IsFinite(DamageAmount) || DamageAmount < 0.f || DamageAmount > 1.f)
        return EAircraftDamageReportResult::InvalidAmount;
    if (HitBoneName.IsNone()) return EAircraftDamageReportResult::InvalidBone;
    if (!FlightConfiguration || !FlightConfiguration->FlightConfiguration.Damage.bSupportSurfacesDamage)
        return EAircraftDamageReportResult::Disabled;
    if (!DamageLedger || !CachedPhysicsConfiguration) return EAircraftDamageReportResult::NotReady;
    const auto& Damage=FlightConfiguration->FlightConfiguration.Damage;
    bool bMapped=false;
    bool Targets[AircraftLimits::MaxDamageTargets]{};
    for(const auto& Mapping:Damage.BoneMappings) if(Mapping.BoneName==HitBoneName)
        for(uint8 I=0;I<DamageLedger->Count;++I)
            if(DamageLedger->Types[I]==Mapping.TargetType && DamageLedger->Ids[I]==Mapping.TargetId)
            { Targets[I]=true; bMapped=true; }
    if(!bMapped) return EAircraftDamageReportResult::Unmapped;
    for(uint8 I=0;I<DamageLedger->Count;++I) if(Targets[I])
    {
        const auto& Target=CachedPhysicsConfiguration->Damage.Targets[I];
        if(Target.TargetType==EAircraftDamageTargetType::ControlSurface)
        {
            const FName Active=GetActiveControlLaw().IsNone()?FlightConfiguration->FlightConfiguration.DefaultControlLaw:GetActiveControlLaw();
            const auto* Entry=FlightConfiguration->FlightConfiguration.ControlLaws.FindByPredicate([&](const auto& E){return E.Name==Active;});
            if(Entry && Entry->Resolve() && Entry->Resolve()->IsA<UAircraftSimpleRateDemandControlLaw>())
                return EAircraftDamageReportResult::InvalidConfiguration;
        }
        if(Target.TargetType==EAircraftDamageTargetType::AeroStation && CachedPhysicsConfiguration->Execution.bLumpedAero)
            return EAircraftDamageReportResult::InvalidConfiguration;
        const bool bWouldSever=FMath::Min(1.f,DamageLedger->Requested[I]+DamageAmount)>=1.f;
        if(bWouldSever && Target.StructuralMassKg>0 && CachedPhysicsConfiguration->MassBalance.Mode!=EAircraftMassMode::Dynamic)
            return EAircraftDamageReportResult::InvalidConfiguration;
        if(bWouldSever && Target.StructuralMassKg<=0 && !Target.bExplicitlyMassless)
            return EAircraftDamageReportResult::InvalidConfiguration;
    }
    if(DamageAmount==0.f) return EAircraftDamageReportResult::NoChange;
    return DamageLedger->Increment(Targets,DamageAmount) ? EAircraftDamageReportResult::Accepted :
        EAircraftDamageReportResult::NoChange;
}

void UAircraftComponent::CaptureFuelCheckpoint_GameThread()
{
    check(IsInGameThread());
    if(!AircraftPhysicsAsync || !FuelLedger)return;
    if(UWorld* World=GetWorld())if(FPhysScene* Scene=World->GetPhysicsScene())
        if(Chaos::FPhysicsSolver* Solver=Scene->GetSolver())
        {
            Solver->WaitOnPendingTasks_External();
            FuelLedger->Receive(AircraftPhysicsAsync->CaptureFuelCheckpoint_External());
            if(TrimLedger)TrimLedger->Receive(AircraftPhysicsAsync->CaptureTrimCheckpoint_External());
            if(DamageLedger && GetOwner() && GetOwner()->HasAuthority())DamageLedger->ReceiveOverspeed(AircraftPhysicsAsync->CaptureOverspeedDamage_External());
        }
}

void UAircraftComponent::SendDataToPhysicsThread()
{
    check(IsInGameThread());
    if(!GetOwner() || !GetOwner()->HasAuthority() ||
        !AircraftPhysicsAsync || !CachedPhysicsConfiguration)return;
    auto* Input=AircraftPhysicsAsync->GetProducerInputData_External();
    if(!Input)return;
    Input->TrimCommands_Internal={};Input->TrimRestore_Internal={};
    if(TrimLedger){Input->TrimCommands_Internal=TrimLedger->Pending;if(AcknowledgedConfigurationRevision==0)Input->TrimRestore_Internal=TrimLedger->Checkpoint;}
    Input->FuelCommands_Internal.Reset();Input->FuelRestore_Internal={};
    if(FuelLedger)
    {
        Input->FuelCommands_Internal=FuelLedger->Pending;
        Input->FuelCommands_Internal.ConfigurationRevision=ConfigurationRevision;
        if(AcknowledgedConfigurationRevision==0)Input->FuelRestore_Internal=FuelLedger->Checkpoint;
    }
#if WITH_DEV_AUTOMATION_TESTS
    Input->bCaptureGroundBalance=CVarAircraftGroundTrace.GetValueOnGameThread()!=0;
#endif
    Input->OverspeedAcknowledgedSequence=DamageLedger?DamageLedger->OverspeedSequence:0;
    Input->Events_Internal.Reset();
    if(DamageLedger) DamageLedger->Publish(Input->Events_Internal.Damage);
    Input->InputSequence=++InputSequence;Input->SimulationEpoch=SimulationEpoch;
    Input->RequestedTelemetryMask=AircraftTelemetryFields::BasicRequest |
        (bEnableDebugMode ? AircraftTelemetryFields::Diagnostics : 0u);
    Input->bHasConfiguration=AcknowledgedConfigurationRevision<ConfigurationRevision;
    Input->bHasControlLawBank=Input->bHasConfiguration && CachedControlLaws.IsValid();
    if(Input->bHasConfiguration)
    {
        Input->FlightConfiguration_Internal=*CachedPhysicsConfiguration;
        if(CachedControlLaws)Input->ControlLawBank_Internal=CachedControlLaws->Bank;
    }
    RawAircraftInput.EnginesNumber = CachedPhysicsConfiguration->EngineCount;
    Input->ControlLawRevision_Internal=ConfigurationRevision;
    Input->ControlLawLayout_Internal=CachedControlLaws?CachedControlLaws->Bank.LayoutFingerprint:0;
    Input->ControlLawRequest_Internal={};Input->ControlLawSetpoints_Internal={};
    if(ControlLawCommands)
    {
        Input->ControlLawRequest_Internal.Sequence=ControlLawCommands->Sequence;
        const int32 Slot=ResolveControlLawEntry_GameThread(RequestedControlLaw);
        Input->ControlLawRequest_Internal.Slot=RequestedControlLaw.IsNone() || Slot==INDEX_NONE?
            AircraftControlLawLimits::InvalidSlot:uint8(Slot);
        Input->ControlLawSetpoints_Internal=ControlLawCommands->Setpoints;
    }
    Input->RawAircraftInput_Internal=RawAircraftInput;
    Input->Environment_Internal.WindOffsetWorldMps=EnvironmentWindOffsetWorldMps;
    Input->GearControlSettings_Internal=GearControlSettings;
    Input->bExternalGroundContact=bExternalGroundContact;
    Input->bGearSystemEnabled=IsGearSystemEnabled();
    Input->GearFBWCommand={};Input->GearFBWCommand.bGearDownCommand=!RawAircraftInput.GroundControlInput.bGearRetractionInput;
}

void UAircraftComponent::ReceiveDataFromPhysicsThread()
{
    check(IsInGameThread());
    if(!AircraftPhysicsAsync)return;
    if(!GetOwner() || !GetOwner()->HasAuthority())
    {
        // A role change can precede the next component tick. Recycle pending
        // local packets without overwriting the server's replicated presentation.
        while(auto Handle=AircraftPhysicsAsync->PopOutputData_External()) {}
        return;
    }
    uint32 DrainedFieldMask=0;
    while(auto Handle=AircraftPhysicsAsync->PopOutputData_External())
    {
        if(Handle->SimulationEpoch!=SimulationEpoch)continue;
        if(DamageLedger)
        {
            DamageLedger->Receive(Handle->DamageReceipt,Handle->AppliedDamage);
            DamageLedger->ReceiveOverspeed(Handle->OverspeedDamageRequest);
        }
        if(FuelLedger)FuelLedger->Receive(Handle->FuelCheckpoint);
        if(TrimLedger&&Handle->bValid)TrimLedger->Receive(Handle->TrimCheckpoint);
        AcknowledgedConfigurationRevision=FMath::Max(AcknowledgedConfigurationRevision,Handle->AppliedConfigurationRevision);
        if(Handle->SimulationStep<=LastOutputStep)continue;
        LastOutputStep=Handle->SimulationStep;
#if WITH_DEV_AUTOMATION_TESTS
        if(Handle->bHasGroundBalance)
            UE_LOG(LogJetFlightGroundTrace,Display,TEXT("Actor=%s Component=%s\n%s"),*GetOwner()->GetPathName(),*GetPathName(),*FormatAircraftGroundBalance(Handle->GroundBalance));
        if(Handle->bHasActivationFailure)
        {
            const auto& D=Handle->ActivationFailure;
            UE_LOG(LogJetFlightGroundTrace,Display,TEXT("GROUND_ACTIVATION_V1 actor=%s epoch=%llu step=%llu pre_state=%u pre_policy=%u prepared_state=%u prepared_policy=%u reason=%u attempted=%d prepared=%d failure=%u solve_observed=0"),
                *GetOwner()->GetPathName(),Handle->SimulationEpoch,Handle->SimulationStep,D.BeforeState,D.BeforePolicy,D.AfterState,D.AfterPolicy,
                uint8(D.Reason),int(D.bAttempted),int(D.bPrepared),uint8(D.Failure));
        }
#endif
        if(!Handle->bValid)
        {
            const auto PreviousFault=AircraftSystemsOutput.NumericalFault;
            AircraftSystemsOutput.Reset();ResultAircraftInput={};GearInternalOutput.Reset();
            AircraftSystemsOutput.NumericalFault=Handle->NumericalFault;
            ApplyControlLawPublication_GameThread(Handle->ControlLawPublication,Handle->ResultAircraftInput);
            AircraftSystemsOutput.SimulationEpoch=int64(Handle->SimulationEpoch);AircraftSystemsOutput.SimulationStep=int64(Handle->SimulationStep);
            AircraftSystemsOutput.PublishedFieldMask=int32(Handle->PublishedFieldMask);
            if(Handle->NumericalFault!=EAircraftNumericalFault::None && Handle->NumericalFault!=PreviousFault)
                UE_LOG(LogTemp,Error,TEXT("AircraftFlight latched numerical fault stage=%d epoch=%llu step=%llu. Flight loads rejected; correct the cause and call RecoverFlightSimulation."),uint8(Handle->NumericalFault),Handle->SimulationEpoch,Handle->SimulationStep);
            DrainedFieldMask=0;
            continue;
        }
        ApplyControlLawPublication_GameThread(Handle->ControlLawPublication,Handle->ResultAircraftInput);
        DrainedFieldMask|=Handle->PublishedFieldMask;
        const auto& Packet=Handle->AircraftSystemsOutput_Internal;
        // Station records belong to a configuration topology. A new lumped
        // configuration has no station packet to overwrite old records.
        if((Handle->PublishedFieldMask&AircraftTelemetryFields::Configuration)!=0)
        {
            AircraftSystemsOutput.StationDiagnostics.Reset();
            AircraftSystemsOutput.SurfaceQueryDiagnostics={};
        }
        if((Handle->PublishedFieldMask&AircraftTelemetryFields::Flight)!=0)
        {
            AircraftSystemsOutput.FlightAeroOutput=Packet.FlightAeroOutput;
            AircraftSystemsOutput.OverspeedOutput=Packet.Overspeed;
            AircraftSystemsOutput.NumericalFault=Handle->NumericalFault;
            ResultAircraftInput=Handle->ResultAircraftInput;
            AircraftSystemsOutput.ControlSystemOutput=Packet.Controls;
            AircraftSystemsOutput.MassBalanceOutput=Packet.MassBalance;
        }
        if((Handle->PublishedFieldMask&AircraftTelemetryFields::EngineSurface)!=0)
        {
            AircraftSystemsOutput.EngineOutputs.SetNum(Packet.EngineCount);
            for(uint8 I=0;I<Packet.EngineCount;++I)AircraftSystemsOutput.EngineOutputs[I]=Packet.Engines[I];
            AircraftSystemsOutput.SurfaceOutputs.SetNum(Packet.SurfaceCount);
            for(uint8 I=0;I<Packet.SurfaceCount;++I)AircraftSystemsOutput.SurfaceOutputs[I]=Packet.Surfaces[I];
            AircraftSystemsOutput.AeroDeviceOutputs.SetNum(Packet.AeroDeviceCount);
            for(uint8 I=0;I<Packet.AeroDeviceCount;++I)AircraftSystemsOutput.AeroDeviceOutputs[I]=Packet.AeroDevices[I];
        }
        if((Handle->PublishedFieldMask&AircraftTelemetryFields::Diagnostics)!=0)
        {
            AircraftSystemsOutput.SurfaceQueryDiagnostics=Packet.SurfaceQueries;
            const auto& Diag=Packet.AeroDiagnostics;
            AircraftSystemsOutput.StationDiagnostics.SetNum(Diag.StationCount);
            for(uint8 I=0;I<Diag.StationCount;++I)
            {
                const auto& Source=Diag.Stations[I];
                auto& Dest=AircraftSystemsOutput.StationDiagnostics[I];
                Dest.StationId=Source.StationId;Dest.Damage=Source.Damage;
                Dest.EffectiveAreaM2=Source.EffectiveAreaM2;
                Dest.AlphaDegrees=FMath::RadiansToDegrees(Source.AlphaRadians);
                Dest.BetaDegrees=FMath::RadiansToDegrees(Source.BetaRadians);
                Dest.CL=Source.CL;Dest.CD=Source.CD;Dest.Separation=Source.Separation;
                Dest.DynamicPressurePa=Source.DynamicPressurePa;
                Dest.ForceBodyN=Source.ForceBodyN;Dest.MomentBodyNm=Source.MomentBodyNm;
            }
        }
        auto& PublicDamage=AircraftSystemsOutput.DamageOutput;
        PublicDamage.bValid=Packet.Damage.bValid;
        PublicDamage.SeveredAeroStationMask=Packet.Damage.SeveredAeroStationMask;
        PublicDamage.LostControlSurfaceMask=Packet.Damage.LostControlSurfaceMask;
        PublicDamage.DetachedEngineMask=Packet.Damage.DetachedEngineMask;
        PublicDamage.LostFuelTankMask=Packet.Damage.LostFuelTankMask;
        PublicDamage.LostLandingGearMask=Packet.Damage.LostLandingGearMask;
        PublicDamage.SimulationEpoch=int64(Packet.Damage.SimulationEpoch);
        PublicDamage.ConfigurationRevision=int64(Packet.Damage.ConfigurationRevision);
        PublicDamage.AcknowledgedSequence=int64(Packet.Damage.AcknowledgedSequence);
        PublicDamage.LossTransitionSequence=int64(Packet.Damage.LossTransitionSequence);
        PublicDamage.AppliedSeverity.SetNum(Packet.Damage.TargetCount);
        PublicDamage.AppliedStatus.SetNum(Packet.Damage.TargetCount);
        for(uint8 I=0;I<Packet.Damage.TargetCount;++I)
        {PublicDamage.AppliedSeverity[I]=Packet.Damage.AppliedSeverity[I];PublicDamage.AppliedStatus[I]=Packet.Damage.AppliedStatus[I];}
        AircraftSystemsOutput.SimulationEpoch=int64(Handle->SimulationEpoch);
        AircraftSystemsOutput.SimulationStep=int64(Handle->SimulationStep);
        AircraftSystemsOutput.AppliedConfigurationRevision=int64(Handle->AppliedConfigurationRevision);
        AircraftSystemsOutput.SimulationTimeSeconds=Handle->SimulationTimeSeconds;
        LastOutputReceiveWorldSeconds=GetWorld()?GetWorld()->GetTimeSeconds():0;
        AircraftSystemsOutput.OutputAgeSeconds=0;
        {
            const auto& G=Handle->GearResultOutput_Internal;
            GearInternalOutput.Wheels.SetNum(G.WheelCount);
            for(uint8 I=0;I<G.WheelCount;++I)GearInternalOutput.Wheels[I]=G.Wheels[I];
            GearInternalOutput.bAnyWheelOnGround=G.bAnyWheelOnGround;
            GearInternalOutput.GroundSupportRatio=G.GroundSupportRatio;
            GearInternalOutput.bSprungLoadEquilibriumValid=G.bSprungLoadEquilibriumValid;
            GearInternalOutput.NumWheelsOnGround=G.NumWheelsOnGround;
            GearInternalOutput.AppliedSteeringCommand=G.AppliedSteeringCommand;
            GearInternalOutput.AppliedLeftBrakePressure=G.AppliedLeftBrakePressure;
            GearInternalOutput.AppliedRightBrakePressure=G.AppliedRightBrakePressure;
            GearInternalOutput.bParkingBrakeCommand=G.bParkingBrakeCommand;
            GearInternalOutput.EffectiveGravityMagnitude=G.EffectiveGravityMagnitude;
        }
    }
    if(DrainedFieldMask!=0)AircraftSystemsOutput.PublishedFieldMask=int32(DrainedFieldMask);
    AircraftSystemsOutput.GearWheelsOutput=CalculateGearWheelsOutput();
    if(const UWorld* World=GetWorld())AircraftSystemsOutput.OutputAgeSeconds=FMath::Max(0.f,float(World->GetTimeSeconds()-LastOutputReceiveWorldSeconds));
}

bool UAircraftComponent::RecoverFlightSimulation()
{
    check(IsInGameThread());
    if(!GetOwner() || !GetOwner()->HasAuthority() || !IsRegistered() || !ShouldCreatePhysicsState())return false;
#if WITH_DEV_AUTOMATION_TESTS
    if(CVarAircraftGroundTrace.GetValueOnGameThread()!=0)UE_LOG(LogJetFlightGroundTrace,Display,TEXT("GROUND_LIFECYCLE_V1 actor=%s reason=RecoverFlightSimulation old_epoch=%llu"),*GetOwner()->GetPathName(),SimulationEpoch);
#endif
    RecreatePhysicsState();return AircraftPhysicsAsync!=nullptr;
}

bool UAircraftComponent::ResetAircraftDamage()
{
    check(IsInGameThread());
    if(!GetOwner()||!GetOwner()->HasAuthority()||!FlightConfiguration)return false;
#if WITH_DEV_AUTOMATION_TESTS
    if(CVarAircraftGroundTrace.GetValueOnGameThread()!=0)UE_LOG(LogJetFlightGroundTrace,Display,TEXT("GROUND_LIFECYCLE_V1 actor=%s reason=ResetAircraftDamage old_epoch=%llu"),*GetOwner()->GetPathName(),SimulationEpoch);
#endif
    DamageLedger=MakeShared<FAircraftDamageLedger>();
    AircraftSystemsOutput.DamageOutput={};
    if(IsRegistered()&&ShouldCreatePhysicsState())RecreatePhysicsState();
    else
    {
        FText Error;
        if(!RebuildPhysicsConfiguration_GameThread(Error))return false;
    }
    return true;
}

bool UAircraftComponent::ShouldCreatePhysicsState() const
{
    if (!IsRegistered() || IsBeingDestroyed() || !GetOwner() || !GetOwner()->HasAuthority())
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

void UAircraftComponent::InitializeNewEngineControls_GameThread(const FAircraftPhysicsConfig& Config)
{
    check(IsInGameThread());
    // Seed new slots once. Recreation retains explicit pilot commands.
    FAircraftInput SpawnInputs;
    InitializeEngineControlInputs_Internal(Config, SpawnInputs, InitializedEngineControlCount);
    for (uint8 I = InitializedEngineControlCount; I < Config.EngineCount; ++I)
    {
        auto& Engine = RawAircraftInput.EngineCommandInput[I];
        const auto& Spawn = SpawnInputs.EngineCommandInput[I];
        if (!EnginePowerStateCommanded[I])
        {
            Engine.bStarter = Spawn.bStarter;
            Engine.bIgnition = Spawn.bIgnition;
            Engine.bCutoff = Spawn.bCutoff;
        }
        if (!EngineThrottleCommanded[I]) Engine.Throttle = Spawn.Throttle;
    }
    InitializedEngineControlCount = Config.EngineCount;
    RawAircraftInput.EnginesNumber = Config.EngineCount;

}

void UAircraftComponent::OnCreatePhysicsState()
{
    Super::OnCreatePhysicsState();

    UWorld* World = GetWorld();
    // Match TickComponent's ownership before touching configuration, mesh flags
    // or native gear constraints. Proxies consume replicated presentation only.
    if (!World || !World->IsGameWorld() || !GetOwner() || !GetOwner()->HasAuthority())
    {
        return;
    }

    InitializeGearWheelsOutput();
    SetAsyncPhysicsTickEnabled(false);

    // GET MESH IF VALID
    USkeletalMeshComponent* TargetMesh = GetMesh();
    if (!TargetMesh) return;

    FText ConfigurationError;
    // Revalidate live authoring on recreation too. Reusing an old topology hash
    // with newly edited target IDs could otherwise silently discard actor damage.
    if(!RebuildPhysicsConfiguration_GameThread(ConfigurationError))
    {
        UE_LOG(LogTemp,Error,TEXT("Flight activation prevented: %s"),*ConfigurationError.ToString());return;
    }
    if(GearWheelSetups.Num()>AircraftLimits::MaxGearWheels)
    {
        UE_LOG(LogTemp,Error,TEXT("Flight activation prevented: wheel capacity is 16."));return;
    }
    ++SimulationEpoch;AcknowledgedConfigurationRevision=0;LastOutputStep=0;
    if(!ValidateAircraftDamageBindings_GameThread(FlightConfiguration->FlightConfiguration.Damage,TargetMesh,GearWheelSetups,ConfigurationError))
    {UE_LOG(LogTemp,Error,TEXT("Flight activation prevented: %s"),*ConfigurationError.ToString());return;}
    if(DamageLedger && !DamageLedger->Bind(FlightConfiguration->FlightConfiguration.Damage,
        AircraftDamageBindingTopology_GameThread(TargetMesh,GearWheelSetups,CachedPhysicsConfiguration->TopologyHash),SimulationEpoch,ConfigurationRevision))
    {UE_LOG(LogTemp,Error,TEXT("Damaged aircraft mesh topology changed; callback recreation rejected."));return;}

    // Apply simulation physics flags to the mesh (gravity disabled, zero damping for custom flight physics)
    TargetMesh->AddTickPrerequisiteComponent(this);
    TargetMesh->bLocalSpaceKinematics = true;
    TargetMesh->SetSimulatePhysics(true);
    TargetMesh->SetEnableGravity(false);
    TargetMesh->SetAngularDamping(0.0f);
    TargetMesh->SetLinearDamping(0.0f);
    if(FBodyInstance* RootBody=TargetMesh->GetBodyInstance())
        RootBody->SetGyroscopicTorqueEnabled(true);

    // GET CHAOS SOLVER
    FPhysScene* PhysScene = World->GetPhysicsScene();
    if (!PhysScene) return;
    Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver();
    if (!Solver) return;

    const auto PhysicsObject = TargetMesh->GetPhysicsObjectByName(NAME_None);
    if (!PhysicsObject)
    {
        PrintError(TEXT("No PhysicsObject found on Mesh. Ensure 'Simulate Physics' is checked on the mesh!")); return;
    }

    if(!RootBodyPolicy)RootBodyPolicy=MakeUnique<FAircraftRootBodyPolicy>();
    if(!RootBodyPolicy->Acquire(*TargetMesh))
    {
        UE_LOG(LogTemp,Error,TEXT("Flight activation prevented: root sleep-policy ownership unavailable."));return;
    }

    InitializeNewEngineControls_GameThread(*CachedPhysicsConfiguration);

    // INITIALIZE GEAR SYSTEM IF ENABLED AND VALIDATED
    TUniquePtr<FAircraftGearSimulation> Gear;
    if (CanCreateGearSystem())
    {
        if (!GearConstraints) GearConstraints = MakeUnique<FAircraftGearConstraintStorage>();
        Gear = MakeUnique<FAircraftGearSimulation>();
        Gear->Initialize(GearWheelSetups, GearAntiRollPairs,
            TargetMesh, &GearTraceCollisionResponses);
        Gear->FixupSkeletalMesh(TargetMesh, GearWheelSetups, GearConstraints->Handles);
        if(!Gear->IsInitialized()) Gear.Reset();
        else Gear->PrepareBrakeContacts_GameThread(*Solver, TargetMesh->GetBodyInstance()->GetPhysicsActor(), GearConstraints->Handles);
    }
    else if (bEnableGearSystem)
    {
        UE_LOG(LogTemp, Warning, TEXT("Gear system is enabled on %s but failed validation; gear simulation disabled."), *GetOwner()->GetName());
    }

    ControlLawRuntime=MakeShared<FAircraftControlLawRuntime>();
    ControlLawRuntime->Host=MakeUnique<FAircraftControlLawHost>();
    ControlLawRuntime->Source.Reset(FlightConfiguration);
    for(const auto& Entry:FlightConfiguration->FlightConfiguration.ControlLaws)
        ControlLawRuntime->Authors.Emplace(const_cast<UAircraftControlLaw*>(Entry.Resolve()));
    if(CachedControlLaws)ControlLawRuntime->RegisteredBindings=CachedControlLaws->Bindings;
    const bool bLawReady=CachedControlLaws && ControlLawRuntime->Host->Prepare(
        CachedControlLaws->Bank,CachedControlLaws->Bindings,&CachedPhysicsConfiguration->Tables);
    const uint32 BindingTopology=AircraftDamageBindingTopology_GameThread(TargetMesh,GearWheelSetups,CachedPhysicsConfiguration->TopologyHash);
    ControlLawRuntime->BindingTopology=BindingTopology;ControlLawRuntime->World=World;
    const FAircraftControlLawPhysicalCheckpoint* PhysicalRestore=nullptr;
    if(bLawReady && ControlLawRecreation && ControlLawRecreation->World.Get()==World && ControlLawRecreation->BindingTopology==BindingTopology &&
        ValidateAircraftControlLawPhysicalCheckpoint(ControlLawRecreation->Physical,*CachedPhysicsConfiguration))
    {
        PhysicalRestore=&ControlLawRecreation->Physical;
        ControlLawRuntime->Sources=ControlLawRecreation->Sources;
        if(!ControlLawRuntime->Host->RestoreCheckpoint(ControlLawRecreation->Controller))
        {
            auto RemapSlot=[&](uint8 OldSlot)
            {
                for(const auto& Source:ControlLawRecreation->Sources)
                    if(Source->Bank.Revision==ControlLawRecreation->Controller.Status.AppliedRevision && Source->Metadata.IsValidIndex(OldSlot))
                    {const int32 Index=ResolveControlLawEntry_GameThread(Source->Metadata[OldSlot].Name);return Index==INDEX_NONE?AircraftControlLawLimits::InvalidSlot:uint8(Index);}
                return AircraftControlLawLimits::InvalidSlot;
            };
            const auto& Old=ControlLawRecreation->Controller.Status;
            ControlLawRuntime->Host->PrepareRecreationHandoff(ControlLawRecreation->Controller,
                RemapSlot(Old.ActiveSlot),RemapSlot(Old.RequestedSlot),RemapSlot(Old.LastRequestedSlot));
        }
    }
    if(bLawReady)ControlLawRuntime->Sources.Add(CachedControlLaws);
    else UE_LOG(LogTemp,Error,TEXT("Aircraft native control-law bootstrap rejected."));

    // Constructor completes immutable bootstrap data before registration can schedule PT work.
#if WITH_DEV_AUTOMATION_TESTS
    if(!bRejectCallbackRegistrationForTest && bLawReady)
#else
    if(bLawReady)
#endif
    AircraftPhysicsAsync = Solver->CreateAndRegisterSimCallbackObject_External<FAircraftPhysicsAsync>(
        SimulationEpoch, PhysicsObject, MoveTemp(Gear),
        BuildAircraftGroundQueryFilter_GameThread(GearTraceCollisionResponses,TargetMesh),ControlLawRuntime->Host.Get(),PhysicalRestore,&ControlLawRuntime->Retirement);
    if(!AircraftPhysicsAsync)
    {
        if(Gear)Gear->RetireBrakeContacts();
        Solver->WaitOnPendingTasks_External();
        RootBodyPolicy->Release();
        if(GearConstraints)for(auto& Handle:GearConstraints->Handles)if(Handle.IsValid())
            FPhysicsCommand::ExecuteWrite(Handle,[&](const FPhysicsConstraintHandle&){FPhysicsInterface::ReleaseConstraint(Handle);});
        if(GearConstraints)GearConstraints->Handles.Reset();
        return;
    }
    // APPLY DEFAULT FLIGHT CONFIGURATION
    SendDataToPhysicsThread();

    // Bind to skeletal mesh physics created delegate so FixupSkeletalMesh is reapplied if physics state is recreated (matches Epic ChaosWheeledVehicleMovementComponent line 1337)
    if (!MeshOnPhysicsStateChangeHandle.IsValid())
    {
        MeshOnPhysicsStateChangeHandle = TargetMesh->RegisterOnPhysicsCreatedDelegate(
            FOnSkelMeshPhysicsCreated::CreateUObject(this, &UAircraftComponent::OnMeshPhysicsCreated));
    }

}


void UAircraftComponent::OnDestroyPhysicsState()
{
    const bool bHadCallback=AircraftPhysicsAsync!=nullptr;
    const bool bKeepRecreation=!IsBeingDestroyed() && !HasAnyFlags(RF_BeginDestroyed|RF_FinishDestroyed) &&
        GetOwner() && GetOwner()->HasAuthority() && !GetOwner()->IsActorBeingDestroyed();
    bool bSynchronizedRetirement=false;
    if(!bKeepRecreation)ControlLawRecreation.Reset();
    SetAsyncPhysicsTickEnabled(false);
    if(USkeletalMeshComponent* Mesh=GetMesh())Mesh->RemoveTickPrerequisiteComponent(this);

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
                    if(DamageLedger && GetOwner() && GetOwner()->HasAuthority())
                        DamageLedger->ReceiveOverspeed(AircraftPhysicsAsync->CaptureOverspeedDamage_External());
                    if(FuelLedger && GetOwner() && GetOwner()->HasAuthority())
                        FuelLedger->Receive(AircraftPhysicsAsync->CaptureFuelCheckpoint_External());
                    if(TrimLedger)
                    {
                        TrimLedger->Receive(AircraftPhysicsAsync->CaptureTrimCheckpoint_External());
                        if(!GetOwner()||!GetOwner()->HasAuthority()){TrimLedger->StopHeldRates();LastSubmittedTrim={};}
                    }
                    if(bKeepRecreation && ControlLawRuntime && ControlLawRuntime->Host)
                    {
                        if(!ControlLawRecreation)ControlLawRecreation=MakeShared<FAircraftControlLawRecreationState>();
                        auto& Saved=*ControlLawRecreation;
                        AircraftPhysicsAsync->CaptureControlLawPhysicalCheckpoint_External(Saved.Physical);
                        if(ControlLawRuntime->Host->GetStatus().bHasValidCommand || !Saved.Physical.bValid)
                            ControlLawRuntime->Host->CaptureCheckpoint(Saved.Controller);
                        Saved.BindingTopology=ControlLawRuntime->BindingTopology;Saved.World=ControlLawRuntime->World;Saved.Sources.Reset();
                        for(const auto& Source:ControlLawRuntime->Sources)
                            if(Source->Bank.Revision==Saved.Controller.Status.AppliedRevision ||
                                Source->Bank.Revision==Saved.Controller.Status.FailedRevision)
                            {
                                auto History=MakeShared<FAircraftControlLawRevisionMetadata>();
                                History->Bank=Source->Bank;History->Metadata=Source->Metadata;
                                FMemory::Memcpy(History->SurfaceIds,Source->SurfaceIds,sizeof(History->SurfaceIds));
                                Saved.Sources.Add(History);
                            }
                    }
                    else ControlLawRecreation.Reset();
                    Solver->UnregisterAndFreeSimCallbackObject_External(AircraftPhysicsAsync);
                    Solver->WaitOnPendingTasks_External();
                    if(ControlLawRuntime && !ControlLawRuntime->Retirement.bHostUseFinished.load(std::memory_order_acquire))
                        AircraftPhysicsAsync->CompleteControlLawRetirement_External();
                    bSynchronizedRetirement=true;
                    if (GearConstraints)
                    {
                        for (FPhysicsConstraintHandle& ConstraintHandle : GearConstraints->Handles)
                        {
                            if (ConstraintHandle.IsValid())
                            {
                                FPhysicsCommand::ExecuteWrite(ConstraintHandle, [&](const FPhysicsConstraintHandle&)
                                {
                                    FPhysicsInterface::ReleaseConstraint(ConstraintHandle);
                                });
                            }
                        }
                        GearConstraints->Handles.Empty();
                    }
                }
            }
        }
        AircraftPhysicsAsync = nullptr;
    }
    if(bHadCallback && ControlLawRuntime)RetainRetiringAircraftControlLawRuntime_GameThread(ControlLawRuntime);
    if(bHadCallback && !bSynchronizedRetirement)ControlLawRecreation.Reset();
    ControlLawRuntime.Reset();

    if(RootBodyPolicy)RootBodyPolicy->Release();
    Super::OnDestroyPhysicsState();
    // Authority loss may already have delivered a server presentation snapshot.
    // Teardown owns local solver state, not that replicated proxy snapshot.
    if(!GetOwner() || GetOwner()->HasAuthority())
    {AircraftSystemsOutput.Reset();ResultAircraftInput={};}
    GearInternalOutput.Reset();LastOutputStep=0;
}

void UAircraftComponent::OnMeshPhysicsCreated()
{
    // The former native actor is gone; never restore its policy onto this replacement.
    if(RootBodyPolicy)RootBodyPolicy->Invalidate();
    // Rebind the complete callback and gear state, never mutate a live PT handle array.
    RecreatePhysicsState();
}


void UAircraftComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
    check(IsInGameThread());
    if(GetOwner() && GetOwner()->HasAuthority()){ReceiveDataFromPhysicsThread();SendDataToPhysicsThread();}
    else
    {
        if(GetOwner()&&GetOwner()->HasLocalNetOwner())
        {
            FlushTrimAnalog_GameThread();
            // A newly initialized trim domain has no accepted request. Permit the hardware to resubmit its unchanged absolute value.
            if(AircraftSystemsOutput.AppliedConfigurationRevision>0)
                for(int32 Axis=0;Axis<3;++Axis)
                    if(RawAircraftInput.FlightControlInput.Trim.Axis(Axis).Sequence==0&&AircraftSystemsOutput.ControlSystemOutput.Trim.Axis(Axis).AcknowledgedSequence==0)
                        LastSubmittedTrim.Axis(Axis).Sequence=0;
        }
        else
        {
            LastSubmittedTrim={};
            for(bool& Pending:PendingTrimAnalogAxes)Pending=false;
        }
        if(LastObservedTrimRejection!=TrimTransportRejectedOperations){LastObservedTrimRejection=TrimTransportRejectedOperations;LastSubmittedTrim={};}
        // Normal proxies never create flight physics. Retire an existing owner
        // callback if its role changed after registration, including its queue
        // and native constraints, through the synchronized lifecycle path.
        if(IsPhysicsStateCreated())DestroyPhysicsState();
        if(AircraftSystemsOutput.SimulationStep!=LastClientObservedOutputStep)
        {
            LastClientObservedOutputStep=AircraftSystemsOutput.SimulationStep;
            AircraftSystemsOutput.OutputAgeSeconds=0.f;
        }
        else AircraftSystemsOutput.OutputAgeSeconds+=FMath::Max(DeltaTime,0.f);
    }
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
    // ── 1. FLIGHT SURFACE ANIMATION RATES ─────────────────────
    // AnimationRates is replicated authoritative state. Clients consume it but
    // must not overwrite the received values with local/raw command data.
    const bool bCanAuthorAnimationRates = !GetOwner() || GetOwner()->HasAuthority();
    if (bCanAuthorAnimationRates && bEnableAircraftAnimation && AnimationConfiguration)
    {
        const UAircraftAnimConfig* AnimConfig = AnimationConfiguration.Get();
        if (AnimConfig)
        {
            // 1. Calculate Target Rates
            const float TargetPitchRate = ConvertAxisInputToRate(RawAircraftInput.FlightControlInput.PitchInput);
            const float TargetRollRate = ConvertAxisInputToRate(RawAircraftInput.FlightControlInput.RollInput);
            const float TargetYawRate = ConvertAxisInputToRate(RawAircraftInput.FlightControlInput.YawInput);

            const float TargetFlapsRate = FMath::Clamp(ResultAircraftInput.FlightControlInput.FlapInput, 0.0f, 1.0f);
            const float TargetAirbrakeRate = FMath::Clamp(ResultAircraftInput.FlightControlInput.AirBrakeInput, 0.0f, 1.0f);
            const float TargetBrakeRate = FMath::Max(
                FMath::Clamp(ResultAircraftInput.GroundControlInput.LeftChannelBrake, 0.0f, 1.0f),
                FMath::Clamp(ResultAircraftInput.GroundControlInput.RightChannelBrake, 0.0f, 1.0f));

            const float TargetWheelsRetractRate = RawAircraftInput.GroundControlInput.bGearRetractionInput ? 1.0f : 0.0f;

            // 2. Interpolate Rates towards Target
            AnimationRates.PitchRate = ResolveAnimationRate(AnimationRates.PitchRate, TargetPitchRate, AnimConfig->PitchResponse, DeltaSeconds);
            AnimationRates.RollRate = ResolveAnimationRate(AnimationRates.RollRate, TargetRollRate, AnimConfig->RollResponse, DeltaSeconds);
            AnimationRates.YawRate = ResolveAnimationRate(AnimationRates.YawRate, TargetYawRate, AnimConfig->YawResponse, DeltaSeconds);

            AnimationRates.FlapsRate = ResolveAnimationRate(AnimationRates.FlapsRate, TargetFlapsRate, AnimConfig->FlapsResponse, DeltaSeconds);
            AnimationRates.AirbrakeRate = ResolveAnimationRate(AnimationRates.AirbrakeRate, TargetAirbrakeRate, AnimConfig->AirbrakeResponse, DeltaSeconds);
            AnimationRates.BrakeRate = ResolveAnimationRate(AnimationRates.BrakeRate, TargetBrakeRate, AnimConfig->BrakeResponse, DeltaSeconds);

            AnimationRates.WheelsRetractRate = ResolveAnimationRate(AnimationRates.WheelsRetractRate, TargetWheelsRetractRate, AnimConfig->WheelsRetractResponse, DeltaSeconds);
        }
    }

    if (!IsGearSystemEnabled() &&
        (!AircraftSystemsOutput.GearWheelsOutput.IsEmpty() || !GearAnimationSuspensionAxes.IsEmpty()))
    {
        ClearGearWheelsOutput();
    }
}
