// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAIController.h"
#include "Addons/AircraftAIGuidance.h"
#include "Aircraft/AircraftComponent.h"
#include "Controls/AircraftControlLawRuntime.h"
#include "Controls/AircraftBuiltInControlLaw.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Misc/ScopeExit.h"
#include "PhysicsEngine/BodyInstance.h"

DEFINE_LOG_CATEGORY_STATIC(LogAircraftAI, Log, All);

UAircraftAIController::UAircraftAIController()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
    PrimaryComponentTick.TickGroup = TG_PrePhysics;
    PrimaryComponentTick.bRunOnAnyThread = false;
    // Editable starting values. UObject/Blueprint serialization applies authored overrides after construction.
    Settings.StallSpeedCAS=65.f;Settings.RotationSpeedCAS=90.f;
    Settings.ClimbSpeedCAS=110.f;Settings.CruiseSpeedCAS=120.f;
    Settings.ApproachSpeedCAS=95.f;Settings.MaximumSpeedCAS=250.f;
    Settings.MaximumClimbMps=15.f;
    Settings.BodyHalfExtentM=FVector(5,4,0.5);Settings.GroundDatumHeightM=2.f;
    Settings.TakeoffAccelerationMps2=4.f;Settings.BrakingDecelerationMps2=6.f;
    DefaultPatrolSettings.Airspace.HalfSizeM=FVector2D(10000,10000);
    DefaultPatrolSettings.Airspace.MinimumWorldAltitudeM=500.f;
    DefaultPatrolSettings.Airspace.MaximumWorldAltitudeM=1500.f;
    Settings.RetractionSpeedCAS=90.f;Settings.MaximumGearSpeedCAS=150.f;Settings.MaximumFlapSpeedCAS=150.f;
}

void UAircraftAIController::BeginPlay()
{
	Super::BeginPlay();
    FString Reason;
    if (!ResolveMovement(Reason)) Warn(Reason);
}

void UAircraftAIController::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    bEndingPlay=true;ReleaseAIControl();FlushMissionEvents();
    ClearDebugText();
    if (Movement.IsValid()) Movement->RemoveTickPrerequisiteComponent(this);
    Movement.Reset();
    CachedFlightConfiguration.Reset();
    Super::EndPlay(EndPlayReason);
}

void UAircraftAIController::Warn(const FString& Reason)
{
    const double Now=GetWorld()?GetWorld()->GetTimeSeconds():0;
    // Ignore changing measurements when identifying a repeated warning; new failure categories still surface.
    FString Key;bool bInNumber=false;
    for(const TCHAR C:Reason)
    {
        if(FChar::IsDigit(C) || (bInNumber && (C=='.' || C=='-')))
        { if(!bInNumber)Key.AppendChar('#');bInNumber=true; }
        else { Key.AppendChar(C);bInNumber=false; }
    }
    if ((Key!=LastWarningReason && Now-LastWarningSeconds>=0.25) || Now-LastWarningSeconds>=5)
    {
        UE_LOG(LogAircraftAI, Warning, TEXT("%s / %s: %s"), *GetNameSafe(GetOwner()), *GetName(), *Reason);
        LastWarningSeconds=Now;LastWarningReason=Key;
    }
}
FAircraftAICommandResult UAircraftAIController::Reject(const FString& Reason,const FAircraftAIHazard* Hazard)
{
    LastCommandRejection=Reason;LastCommandHazard=Hazard?*Hazard:FAircraftAIHazard{};
    Warn(Reason);FAircraftAICommandResult R;R.Reason=Reason;return R;
}

bool UAircraftAIController::ResolveMovement(FString& Reason)
{
    if (!GetOwner()) { Reason=TEXT("Aircraft AI requires an owner.");return false; }
    TInlineComponentArray<UAircraftComponent*> Found;GetOwner()->GetComponents(Found);
    Found.RemoveAll([](UAircraftComponent* C){ return !IsValid(C) || !C->IsRegistered(); });
    if (Found.Num()!=1)
    {
        if(Movement.IsValid())Movement->RemoveTickPrerequisiteComponent(this);
        Movement.Reset();CachedFlightConfiguration.Reset();
        Reason=Found.IsEmpty()?TEXT("No registered UAircraftComponent on owner; attach the movement component before commanding AI."):
            TEXT("Multiple UAircraftComponents on owner; AI requires exactly one movement component.");
        return false;
    }
    if (Movement.Get()!=Found[0])
    {
        if (bOwnsControl || !PendingTakeoffRunway.IsNone())EnterDefaultBehavior(TEXT("Movement component changed; waiting to revalidate the retained task."));
        if (Movement.IsValid()) Movement->RemoveTickPrerequisiteComponent(this);
        Movement=Found[0]; Movement->AddTickPrerequisiteComponent(this);
        CachedFlightConfiguration.Reset();
        LastEpoch=LastRevision=ObservedPacketEpoch=ObservedPacketStep=0;LastFlightSeenWorldSeconds=-1000.0;
        bHasReceivedFreshFlightTelemetry=false;bWindValid=false;
    }
    UFixedWingFlightConfig* Config=Found[0]->FlightConfiguration;
    if(!IsValid(Config))
    { CachedFlightConfiguration.Reset();Reason=TEXT("Detected UAircraftComponent has no valid flight configuration asset.");return false; }
    if(CachedFlightConfiguration.Get()!=Config)
    {
        const bool bInvalidateMission=bOwnsControl || !PendingTakeoffRunway.IsNone();
        CachedFlightConfiguration=Config;
        ObservedPacketEpoch=ObservedPacketStep=0;LastFlightSeenWorldSeconds=-1000.0;bHasReceivedFreshFlightTelemetry=false;
        if(bInvalidateMission)EnterDefaultBehavior(TEXT("Flight configuration reference changed; waiting to revalidate the retained task."));
    }
    return true;
}

bool UAircraftAIController::HasFreshFlightTelemetry() const
{
    const auto* C=Movement.Get();if(!C)return false;
    const auto& Systems=C->AircraftSystemsOutput;
    const double Now=GetWorld()?GetWorld()->GetTimeSeconds():0;
    if(ObservedPacketEpoch!=Systems.SimulationEpoch)
    { ObservedPacketEpoch=Systems.SimulationEpoch;ObservedPacketStep=0;LastFlightSeenWorldSeconds=-1000.0; }
    if(ObservedPacketStep!=Systems.SimulationStep)
    {
        ObservedPacketStep=Systems.SimulationStep;
        // Public field-mask bit zero marks flight/control/mass. Engine-only publications cannot refresh air data.
        constexpr int32 FlightPublicationBit=1<<0;
        if((Systems.PublishedFieldMask&FlightPublicationBit)!=0 && FMath::IsFinite(Systems.OutputAgeSeconds) && Systems.OutputAgeSeconds>=0)
            LastFlightSeenWorldSeconds=Now-Systems.OutputAgeSeconds;
    }
    const bool Fresh=Systems.SimulationEpoch>0 && Systems.SimulationStep>0 && Systems.AppliedConfigurationRevision>0 &&
        FMath::IsFinite(Systems.OutputAgeSeconds) && Systems.OutputAgeSeconds>=0 &&
        Systems.OutputAgeSeconds<=Settings.TelemetryTimeoutSeconds && Now-LastFlightSeenWorldSeconds<=Settings.TelemetryTimeoutSeconds;
    bHasReceivedFreshFlightTelemetry|=Fresh;
    return Fresh;
}

bool UAircraftAIController::Observe(FAircraftAIObservation& O,FString& Reason) const
{
    const UAircraftComponent* C=Movement.Get();
    const USkeletalMeshComponent* Mesh=C?C->GetMesh():nullptr;
    const auto* Config=CachedFlightConfiguration.Get();
    if (!C || !IsValid(Mesh) || !Mesh->IsSimulatingPhysics(NAME_None) || !IsValid(Config))
    { Reason=TEXT("AI requires a valid flight configuration and a simulating aircraft root mesh.");return false; }
    const FBodyInstance* RootBody=Mesh->GetBodyInstance(NAME_None);
    if(!RootBody || !RootBody->IsValidBodyInstance()) {Reason=TEXT("Aircraft physics root body is unavailable.");return false;}
    const FTransform RootPose=RootBody->GetUnrealWorldTransform();
    O.PositionM=RootPose.GetLocation()*0.01;O.Orientation=RootPose.GetRotation();
    O.VelocityMps=Mesh->GetPhysicsLinearVelocity(NAME_None)*0.01;
    const FVector Angular=O.Orientation.UnrotateVector(Mesh->GetPhysicsAngularVelocityInRadians(NAME_None));
    O.RatesFRD=FVector(-Angular.X,-Angular.Y,Angular.Z);
    const FVector Right=O.Orientation.GetRightVector(),Up=O.Orientation.GetUpVector(),Forward=O.Orientation.GetForwardVector();
    O.BankDegrees=FMath::RadiansToDegrees(FMath::Atan2(float(-Right.Z),float(Up.Z)));
    O.PitchDegrees=FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(float(Forward.Z),-1.f,1.f)));
    const auto& Systems=C->AircraftSystemsOutput;const auto& Aero=C->GetFlightAeroOutput();
    O.CAS=Aero.CalibratedAirspeedMps;O.TAS=Aero.TrueAirspeedMps;O.AoADegrees=Aero.AoA_Degrees;O.BetaDegrees=Aero.SideslipAngle_Degrees;
    O.bGround=Aero.bHasGroundContact;O.bStalled=Aero.bIsStalled;
    O.GroundSpeed=O.VelocityMps.Size2D();O.Gravity=Systems.MassBalanceOutput.EffectiveGravity_mps2;
    O.GroundBlend=Systems.ControlSystemOutput.GroundControlBlend;
    const auto& LawStatus=Systems.ControlLawStatus;
    TSharedPtr<const FAircraftControlLawRevisionMetadata> SourceOwner;
    const FAircraftControlLawRevisionMetadata* Source=nullptr;
    if(C->CachedControlLaws && C->CachedControlLaws->Bank.Revision==uint64(LawStatus.Revision))SourceOwner=C->CachedControlLaws;
    if(!SourceOwner && C->ControlLawRuntime)for(const auto& R:C->ControlLawRuntime->Sources)
        if(R->Bank.Revision==uint64(LawStatus.Revision)){SourceOwner=R;break;}
    Source=SourceOwner.Get();
    if(!LawStatus.bPrepared || !Source || !C->CachedControlLaws || Source->Bank.LayoutFingerprint!=C->CachedControlLaws->Bank.LayoutFingerprint)
    {Reason=TEXT("Waiting for an exact prepared native control-law observation.");return false;}
    const int32 Slot=Source->Metadata.IndexOfByPredicate([&](const auto& E){return E.Name==LawStatus.ActiveEntry;});
    if(Slot<0 || Slot>=Source->Bank.Count){Reason=TEXT("Native active control-law identity is unavailable.");return false;}
    const auto& Entry=Source->Bank.Entries[Slot];
    if(!CachedNativePilotModel || CachedNativePilotModel->Source.Get()!=Source || CachedNativePilotModel->Revision!=Source->Bank.Revision ||
        CachedNativePilotModel->Entry!=LawStatus.ActiveEntry || CachedNativePilotModel->ProviderId!=Entry.Descriptor.ProviderId)
    {
        FAircraftBuiltInLawConfig Native;
        if(!ReadAircraftBuiltInLawConfig_Internal(C->CachedControlLaws->Bindings.Entries[Slot],Entry,Native))
        {Reason=TEXT("The selected custom law has no built-in AI stick adapter; use its native autopilot/setpoint interface or select a supported law.");return false;}
        auto Model=MakeShared<FAircraftAIPilotModel>();Model->Revision=Source->Bank.Revision;
        Model->Entry=LawStatus.ActiveEntry;Model->ProviderId=Entry.Descriptor.ProviderId;
        Model->Controls=Native.Controls;Model->Source=SourceOwner;CachedNativePilotModel=MoveTemp(Model);
    }
    O.NativePilot=CachedNativePilotModel;O.ControlLawEntry=CachedNativePilotModel->Entry;O.ProviderId=CachedNativePilotModel->ProviderId;
    O.StaticPressurePa=Aero.StaticPressurePa;O.SoundSpeedMps=Aero.SpeedOfSoundMps;
    O.Density=Aero.AirDensity;O.DynamicPressure=Aero.DynPressure;O.NormalLoadG=Systems.ControlSystemOutput.MeasuredNormalLoadG;
    O.Configuration=&Config->FlightConfiguration;
    O.StructuralPositiveG=O.Configuration->Safety.MaxStructuralG_Positive;
    O.StructuralNegativeG=O.Configuration->Safety.MaxStructuralG_Negative;
    O.Controls=nullptr; // Live control tuning is the accepted native provider revision.
    O.Epoch=Systems.SimulationEpoch;O.Revision=Systems.AppliedConfigurationRevision;
    O.bFresh=HasFreshFlightTelemetry();
    const int32 Engines=O.Configuration->Engines.Num();
    O.bEngineTelemetryValid=Engines>0 && Engines<=AircraftInputLimits::MaxEngines && Systems.EngineOutputs.Num()==Engines;
    O.bEnginesRunning=true;
    for (const auto& E : Systems.EngineOutputs)
    { O.bEngineTelemetryValid &= E.ValidFields!=0;O.bEnginesRunning &= E.OperatingState==EAircraftEngineOperatingState::Running; }
    O.bEnginesRunning &= O.bEngineTelemetryValid;
    if(O.bEngineTelemetryValid)
        for(int32 I=0;I<Engines;++I)
        {
            const auto* Asset=O.Configuration->Engines[I].EngineAsset.Get();const auto& Output=Systems.EngineOutputs[I];
            if(!IsValid(Asset))continue;
            const auto& Engine=Asset->Settings;
            O.bAfterburnerAvailable|=Engine.bHasAfterburner &&
                (Engine.Archetype==EAircraftEngineArchetype::Turbofan || Engine.Archetype==EAircraftEngineArchetype::Turbojet) &&
                Output.OperatingState==EAircraftEngineOperatingState::Running && Output.AfterburnerState!=EAircraftAfterburnerState::Failed &&
                Output.AfterburnerState!=EAircraftAfterburnerState::Unavailable;
        }
    bool bBrakes=false,bSteering=false;
    for (const auto& Setup:C->GetGearWheelSetups())
    { const auto& Wheel=Setup.WheelConfig;bBrakes|=Wheel.bAffectedByBrake && Wheel.MaxBrakeTorque>0; bSteering|=Wheel.bAffectedBySteering && Wheel.MaxSteeringAngleDegrees>0; }
    const auto& Gear=C->GetGearOutput();
    O.bGearUsable=C->IsGearSystemEnabled() && bBrakes && bSteering && Systems.DamageOutput.LostLandingGearMask==0 &&
        Gear.Wheels.Num()==C->GetGearWheelSetups().Num();
    O.bWheelSupport=Gear.NumWheelsOnGround>0 && Gear.GroundSupportRatio>0;
    O.bGearRetracted=C->GetGroundControlInput().bGearRetractionInput;
    // Air data measures COM distance along the surface normal. Subtract the full root/COM
    // separation to obtain a conservative root clearance without inventing a surface normal.
    const FVector COMLocal=Systems.MassBalanceOutput.CenterOfMassLocal_cm;
    O.bSurfaceClearanceValid=(Aero.SurfaceReference==EAircraftSurfaceReference::Collision || Aero.SurfaceReference==EAircraftSurfaceReference::Ocean) &&
        FMath::IsFinite(Aero.HeightAboveSurfaceM) && Aero.HeightAboveSurfaceM>=0 && !COMLocal.ContainsNaN();
    if(O.bSurfaceClearanceValid)
    {
        O.SurfaceClearanceM=Aero.HeightAboveSurfaceM-COMLocal.Size()*0.01f-Settings.GroundDatumHeightM;
        O.bSurfaceClearanceValid=FMath::IsFinite(O.SurfaceClearanceM);
    }
    if (O.PositionM.ContainsNaN() || O.VelocityMps.ContainsNaN() || O.RatesFRD.ContainsNaN() || O.Orientation.ContainsNaN() ||
        !FMath::IsFinite(O.CAS) || !FMath::IsFinite(O.TAS) || !FMath::IsFinite(O.AoADegrees) || !FMath::IsFinite(O.BetaDegrees) ||
        !FMath::IsFinite(O.Gravity) || !FMath::IsFinite(O.Density) || !FMath::IsFinite(O.DynamicPressure) || !FMath::IsFinite(O.NormalLoadG) ||
        O.Gravity<=0 || O.CAS<0 || O.TAS<0)
    { Reason=TEXT("Invalid aircraft observation; refusing non-finite control.");return false; }
    O.WindMps=Aero.WindVelocityWorldMps;
    if(O.WindMps.ContainsNaN()){Reason=TEXT("Invalid published atmospheric velocity.");return false;}
    return true;
}

FAircraftAICommandResult UAircraftAIController::Prepare(FAircraftAIObservation& O,bool bAllowStartupWait)
{
    FString Reason;
    if(bEndingPlay)return Reject(TEXT("AI component is ending play."));
    if(MissionNotifications.Num()>60)return Reject(TEXT("Mission notification budget reached; retry after the next component tick."));
    if (!GetOwner() || !GetOwner()->HasAuthority()) return Reject(TEXT("AI commands must execute on the authoritative owner/server."));
    if (!AircraftAI::ValidateSettings(Settings,Reason) || !ResolveMovement(Reason)) return Reject(Reason);
    const auto* Mesh=Movement->GetMesh();
    if(!IsValid(Mesh) || !Mesh->IsSimulatingPhysics(NAME_None) || !Mesh->GetBodyInstance(NAME_None) ||
        !Mesh->GetBodyInstance(NAME_None)->IsValidBodyInstance())return Reject(TEXT("AI requires a simulating aircraft root mesh/body before accepting a mission."));
    if(!HasFreshFlightTelemetry())
    {
        const auto& Systems=Movement->AircraftSystemsOutput;
        if(bAllowStartupWait && !bHasReceivedFreshFlightTelemetry && (!bOwnsControl || bDefaultBehaviorActive))
        {
            FAircraftAICommandResult Waiting;Waiting.bAccepted=Waiting.bPending=true;
            Waiting.Reason=TEXT("Takeoff queued until the first fresh authoritative flight publication; no AI controls are being written.");
            return Waiting;
        }
        return Reject(FString::Printf(TEXT("Fresh authoritative flight telemetry is required before acquiring AI control "
            "(epoch=%lld step=%lld revision=%lld packet_age=%.3fs). BeginPlay can precede the first physics publication; TakeOff supports startup waiting."),
            Systems.SimulationEpoch,Systems.SimulationStep,Systems.AppliedConfigurationRevision,Systems.OutputAgeSeconds));
    }
    if(!Observe(O,Reason) || !AircraftAI::ValidateAircraftConfiguration(Settings,CachedFlightConfiguration->FlightConfiguration,Reason,&O))return Reject(Reason);
    FAircraftAICommandResult R;R.bAccepted=true;return R;
}
void UAircraftAIController::Acquire(EAircraftAIPhase Phase,const FAircraftAIObservation& O)
{
    ClearPredictionDebug();
    bDefaultBehaviorActive=false;bDefaultBehaviorArmed=true;bDefaultPatrolAnchored=false;bResumeWhenSensorsRecover=false;MissionRetryElapsed=0;
    ++MissionSerial;
    PendingTakeoffRunway=NAME_None;
    LastCommandRejection.Reset();LastCommandHazard={};
    const bool bHadControl=bOwnsControl;
    if(!bHadControl)bHasDepartureDatum=false;
    bHasNavigationSample=false;
    bOwnsControl=true;bCompletionSent=bFailureSent=false;bResumeLanding=false;
    Status={};Status.Phase=Phase;Status.TargetSpeedCAS=Settings.CruiseSpeedCAS;
    // Mission changes under continuous ownership retain already learned aircraft trim and engine bias.
    // A fresh acquisition or changed epoch/law starts with clean feedback state.
    if(LastEpoch!=O.Epoch || LastRevision!=O.Revision || (LastControlLawEntry!=O.ControlLawEntry || LastProviderId!=O.ProviderId) || !bHadControl)
    {DirectIntegral=RateIntegral=FVector::ZeroVector;SpeedIntegral=LastThrottle=FormationPowerIntegral=0;bFormationPowerActive=false;bThrottleHandoffPending=false;}
    if(!bHadControl || !Movement.IsValid() || Movement->GetGroundControlInput().bGearRetractionInput)GearDownSeconds=0;
    if(!bHadControl || O.bGround || O.bWheelSupport)AirborneSeconds=0;
    PhaseSeconds=StoppedSeconds=FlareInitialSinkMps=LandingCorrectionSeconds=0;
    bGroundPitchMemory=O.bGround;
    DepartureCorridorReason.Reset();DepartureCorridorHazard={};
    PlanningElapsed=Settings.PlanningPeriodSeconds;EscapeSeconds=0;Route.Reset();
    LastEpoch=O.Epoch;LastRevision=O.Revision;LastControlLawEntry=O.ControlLawEntry;LastProviderId=O.ProviderId;
    WindMps=O.WindMps;bWindValid=true;
}
void UAircraftAIController::SetPhase(EAircraftAIPhase Phase)
{
    UE_LOG(LogAircraftAI, Log, TEXT("%s: AI phase %s -> %s"),*GetNameSafe(GetOwner()),
        *StaticEnum<EAircraftAIPhase>()->GetNameStringByValue(int64(Status.Phase)),
        *StaticEnum<EAircraftAIPhase>()->GetNameStringByValue(int64(Phase)));
    Status.Phase=Phase;PhaseSeconds=0;StoppedSeconds=0;Route.Reset();PlanningElapsed=Settings.PlanningPeriodSeconds;
}
void UAircraftAIController::Complete()
{
    if(bCompletionSent || ActiveMission.Kind==EAircraftAIMissionKind::Patrol || ActiveMission.Kind==EAircraftAIMissionKind::Formation)return;
    bCompletionSent=true;
    if(ActiveMission.Kind!=EAircraftAIMissionKind::None && ActiveMission.Kind!=EAircraftAIMissionKind::Patrol && !bMissionCompleted)
    {bMissionCompleted=true;QueueMissionEvent(EAIMissionState::Completed);}
}
void UAircraftAIController::Fail(const FString& Reason)
{
    Status.Reason=Reason;Warn(Reason);
    if(Status.Phase==EAircraftAIPhase::RejectedTakeoff)CancelMission();
    if (!bFailureSent) { bFailureSent=true;OnMissionFailed.Broadcast(Status); }
}
void UAircraftAIController::Neutralize()
{
    if (!bOwnsControl || !GetOwner() || !GetOwner()->HasAuthority() || !Movement.IsValid()) return;
    Movement->SetPitchInput(0);Movement->SetRollInput(0);Movement->SetYawInput(0);
    Movement->SetSteeringInput(0);Movement->SetWheelBrakeInput(0);
    // Parking brake, throttle, gear, flaps and airbrake are held switch/device states, not transient inputs.
}
void UAircraftAIController::ReleaseAIControl()
{
    CancelMission();LandingCorrectionSeconds=0;ClearPredictionDebug();
    bDefaultBehaviorActive=false;bDefaultBehaviorArmed=false;bDefaultPatrolAnchored=false;bResumeWhenSensorsRecover=false;MissionRetryElapsed=0;
    Neutralize();++MissionSerial;PendingTakeoffRunway=NAME_None;bOwnsControl=false;bHasNavigationSample=bHasDepartureDatum=false;Status={};Route.Reset();DirectIntegral=RateIntegral=FVector::ZeroVector;SpeedIntegral=LastThrottle=FormationPowerIntegral=0;bFormationPowerActive=false;bThrottleHandoffPending=false;
}

void UAircraftAIController::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);
    FAircraftAIObservation O;bool bObserved=false;
    const auto InitialSafety=Status.Safety;
    ON_SCOPE_EXIT
    {
        DrawLiveDebug(bObserved?&O:nullptr);PublishMissionUpdate();
        // Safety listeners may release/replace tasks; dispatch has already finished.
        if(InitialSafety!=Status.Safety)OnSafetyChanged.Broadcast(Status);
        FlushMissionEvents();
    };
    if (!GetOwner() || !GetOwner()->HasAuthority())
    {
        if (bOwnsControl || !PendingTakeoffRunway.IsNone())
        { CancelMission();++MissionSerial;PendingTakeoffRunway=NAME_None;bOwnsControl=false;bHasNavigationSample=bHasDepartureDatum=false;Status={};Route.Reset();DirectIntegral=RateIntegral=FVector::ZeroVector;SpeedIntegral=LastThrottle=FormationPowerIntegral=0;bFormationPowerActive=false;bThrottleHandoffPending=false; }
        ClearPredictionDebug();return;
    }
    if(bEndingPlay || !FMath::IsFinite(DeltaTime) || DeltaTime<=0)return;
    const bool WantsControl=bOwnsControl || !PendingTakeoffRunway.IsNone() || (bStartWithDefaultBehavior && bDefaultBehaviorArmed);
    FString Reason;
    // Target validity is independent of our own telemetry/body, including during sensor holds.
    if(ActiveMission.Kind==EAircraftAIMissionKind::Formation && !RefreshFormationTarget(DeltaTime,Reason))BreakFormation(Reason);
    if(!ResolveMovement(Reason))
    {
        if(WantsControl){EnterDefaultBehavior(Reason);StopForInvalidAircraft();}
        else Warn(Reason);
        return;
    }
    HasFreshFlightTelemetry(); // Also track publications while explicitly released.
    if(!WantsControl)return;
    if(!AircraftAI::ValidateSettings(Settings,Reason) ||
        !Observe(O,Reason) || !AircraftAI::ValidateAircraftConfiguration(Settings,CachedFlightConfiguration->FlightConfiguration,Reason,&O))
    {
        if(!PendingTakeoffRunway.IsNone() && !bHasReceivedFreshFlightTelemetry &&
            GetWorld()->GetTimeSeconds()-PendingTakeoffStartWorldSeconds>=Settings.StartupTelemetryTimeoutSeconds)
            Reason=TEXT("Takeoff startup readiness timed out; task retained. Check movement tick, simulating root and flight/engine publications. ")+Reason;
        EnterDefaultBehavior(Reason);StopForInvalidAircraft();return;
    }
    bObserved=true;
    if(!O.bFresh && !bHasReceivedFreshFlightTelemetry)
    {
        const bool TimedOut=!PendingTakeoffRunway.IsNone() && GetWorld()->GetTimeSeconds()-PendingTakeoffStartWorldSeconds>=Settings.StartupTelemetryTimeoutSeconds;
        EnterDefaultBehavior(TimedOut?TEXT("Takeoff startup readiness timed out; task retained. Check movement tick, simulating root and flight/engine publications."):
            TEXT("Waiting for first authoritative flight observations; task retained and no flight commands issued."));
        return;
    }
    if(!bOwnsControl)EnterDefaultBehavior(TEXT("No valid task; using configured default behavior."));
    if(O.Epoch!=LastEpoch || O.Revision!=LastRevision || (LastControlLawEntry!=O.ControlLawEntry || LastProviderId!=O.ProviderId))
    {
        bResumeWhenSensorsRecover=false;
        DirectIntegral=RateIntegral=FVector::ZeroVector;SpeedIntegral=LastThrottle=FormationPowerIntegral=0;bFormationPowerActive=false;bThrottleHandoffPending=false;
        bHasNavigationSample=bHasDepartureDatum=false;EscapeSeconds=LandingCorrectionSeconds=0;
        LastEpoch=O.Epoch;LastRevision=O.Revision;LastControlLawEntry=O.ControlLawEntry;LastProviderId=O.ProviderId;
        EnterDefaultBehavior(TEXT("Aircraft physics/configuration changed; revalidating the retained task."));
    }
    const bool Hitch=DeltaTime>Settings.MaximumControlDeltaSeconds;
    const float Dt=FMath::Min(DeltaTime,Settings.MaximumControlDeltaSeconds);
    PhaseSeconds+=Dt;PlanningElapsed+=DeltaTime;MissionRetryElapsed+=DeltaTime;
    EscapeSeconds=FMath::Max(0.f,EscapeSeconds-Dt);
    AirborneSeconds=(O.bGround || O.bWheelSupport)?0.f:AirborneSeconds+Dt;
    GearDownSeconds=Movement->GetGroundControlInput().bGearRetractionInput?0.f:GearDownSeconds+Dt;
    if(O.bFresh)
    {WindMps=bWindValid?FMath::Lerp(WindMps,O.WindMps,1.f-FMath::Exp(-Dt)):O.WindMps;bWindValid=true;}
    O.WindMps=WindMps;
    FAircraftAIGuidance G;
    if(!O.bFresh || Hitch)
    {
        const bool CanRestore=!bDefaultBehaviorActive && ActiveMission.Id!=0;
        EnterDefaultBehavior(TEXT("Stale telemetry/frame hitch; task retained until aircraft observations recover."));
        bResumeWhenSensorsRecover|=CanRestore;
        bHasNavigationSample=false;G.bPreserveDevices=true;
        G.TargetM=O.PositionM;G.SpeedCAS=Settings.ClimbSpeedCAS;G.bForcePitch=true;G.PitchDegrees=0;
        G.ThrottleOverride=O.bGround?0.f:Settings.CruiseThrottle;G.bGroundTrack=O.bGround;G.Brake=O.bGround?1.f:0.f;
        Status.Safety=EAircraftAISafety::DegradedSensors;
    }
    else
    {
        if(bDefaultBehaviorActive && bResumeWhenSensorsRecover && ValidateMission(O,Reason) &&
            (!O.bGround || ResumeMissionPhase==EAircraftAIPhase::TakeoffRoll || ResumeMissionPhase==EAircraftAIPhase::Rotate ||
                ResumeMissionPhase==EAircraftAIPhase::Rollout || ResumeMissionPhase==EAircraftAIPhase::Stopped))
        {
            bResumeWhenSensorsRecover=false;bDefaultBehaviorActive=false;
            Status.bUsingDefaultBehavior=Status.bMissionSuspended=false;Status.SuspensionReason.Reset();
            SetPhase(ResumeMissionPhase);Status.Reason=TEXT("Aircraft observations recovered; resuming retained guidance.");
        }
        if(!bDefaultBehaviorActive && !ValidateMission(O,Reason))EnterDefaultBehavior(Reason);
        if(!PendingTakeoffRunway.IsNone() && !bDefaultBehaviorActive)
            EnterDefaultBehavior(TEXT("Startup takeoff awaits complete departure validation."));
        if(bDefaultBehaviorActive)
        {
            const float Retry=DefaultPatrolSettings.MissionRetryPeriodSeconds;
            if(!FMath::IsFinite(MissionRetryElapsed))MissionRetryElapsed=0;
            if(FMath::IsFinite(Retry) && Retry>0 && !PendingTakeoffRunway.IsNone() && !bPendingTakeoffValidated && O.bEngineTelemetryValid)
            {bPendingTakeoffValidated=true;MissionRetryElapsed=Retry;}
            if(!FMath::IsFinite(Retry) || Retry<=0)
                Status.SuspensionReason=TEXT("DefaultPatrolSettings.MissionRetryPeriodSeconds must be finite and positive.");
            if(FMath::IsFinite(Retry) && Retry>0 && MissionRetryElapsed>=Retry)
            {
                MissionRetryElapsed=0;
                if(!ResumeMission(O,Reason) && !Reason.IsEmpty())Status.SuspensionReason=Reason;
            }
            if(bDefaultBehaviorActive && !DefaultGuidance(O,Dt,G,Reason))
            {EnterDefaultBehavior(Reason);StopForInvalidAircraft();return;}
        }
        const uint32 UpdateSerial=MissionSerial;
        if(!bDefaultBehaviorActive)UpdateMission(O,Dt,G);
        if(!bOwnsControl || MissionSerial!=UpdateSerial)return;
        Status.RequestedClimbMps=G.ClimbMps;
        if(Status.Phase!=EAircraftAIPhase::GroundStop)UpdateSafety(O,Dt,G);
        if(!bOwnsControl || MissionSerial!=UpdateSerial)return;
        if(!bDefaultBehaviorActive)
        {
            Status.bMissionSuspended=ActiveMission.Id!=0 && !bMissionCompleted &&
                (Status.bGroundSafetyHold || Status.Safety!=EAircraftAISafety::None || (Status.Phase==EAircraftAIPhase::GoAround && bResumeLanding));
            Status.SuspensionReason=Status.bMissionSuspended?Status.Reason:FString{};
        }
    }
    if(ActiveMission.Kind==EAircraftAIMissionKind::Formation && O.bFresh && !Hitch && !bDefaultBehaviorActive &&
        UpdateFormationTimeout(O,Dt,G))
    {
        if(!DefaultGuidance(O,Dt,G,Reason)){EnterDefaultBehavior(Reason);StopForInvalidAircraft();return;}
        if(Status.Phase!=EAircraftAIPhase::GroundStop)UpdateSafety(O,Dt,G);
    }
    Status.TargetBankDegrees=G.BankDegrees;Status.TargetClimbMps=G.ClimbMps;Status.TargetSpeedCAS=G.SpeedCAS;
    Dispatch(O,Dt,G);
    DiagnosticElapsed+=DeltaTime;
    if(Settings.bLogDiagnostics && DiagnosticElapsed>=Settings.DiagnosticPeriodSeconds && Movement.IsValid())
    {
        DiagnosticElapsed=0;const auto& Raw=Movement->GetFlightControlInput();
        const auto& Input=Movement->RawAircraftInput;const auto& Accepted=Movement->ResultAircraftInput;
        for(int32 Index=0;Index<FMath::Min(int32(Input.EnginesNumber),8);++Index)
            UE_LOG(LogAircraftAI,Log,TEXT("%s AI engine=%d throttle_ai=%.3f throttle_raw=%.3f throttle_accepted=%.3f throttle_override=%.3f speed_integral=%.3f"),
                *GetNameSafe(GetOwner()),Index,LastThrottle,Input.EngineCommandInput[Index].Throttle,
                Accepted.EngineCommandInput[Index].Throttle,G.ThrottleOverride,SpeedIntegral);
        UE_LOG(LogAircraftAI,Log,TEXT("%s AI gear_decision=%s height_valid=%d height_m=%.2f retract_height_m=%.2f airborne_s=%.2f retract_delay_s=%.2f landing_extend_height_m=%.2f"),
            *GetNameSafe(GetOwner()),*Status.GearDecision,Status.bGearRetractionHeightValid,Status.GearRetractionHeightM,
            Settings.RetractionClearanceM,AirborneSeconds,Settings.GearRetractionDelaySeconds,Settings.LandingGearExtensionHeightM);
        UE_LOG(LogAircraftAI,Log,TEXT("%s AI mission_id=%lld landing_correction=%d suspended=%d default_behavior=%d suspension_reason=%s"),
            *GetNameSafe(GetOwner()),Status.MissionId,Status.bLandingCorrection,Status.bMissionSuspended,Status.bUsingDefaultBehavior,*Status.SuspensionReason);
        UE_LOG(LogAircraftAI, Log, TEXT("%s AI phase=%s safety=%s runway=%s direction=%s epoch=%lld rev=%lld law=%s pos_m=%s vel_mps=%s CAS=%.2f TAS=%.2f bank=%.2f pitch=%.2f aoa=%.2f ground=%d target_m=%s bank_cmd=%.2f climb_cmd=%.2f speed_cmd=%.2f stick_pry=(%.3f,%.3f,%.3f) clear_s=%.2f outside=%d stationary=%d moving_candidates=%d relevant_movers=%d runway_surface_z_m=%.2f height_above_gear_m=%.2f desired_height_m=%.2f along_m=%.2f cross_m=%.2f track_offset_m=%.2f mission_climb_mps=%.2f actual_climb_mps=%.2f forecast=%s reason=%s"),
            *GetNameSafe(GetOwner()),*StaticEnum<EAircraftAIPhase>()->GetNameStringByValue(int64(Status.Phase)),
            *StaticEnum<EAircraftAISafety>()->GetNameStringByValue(int64(Status.Safety)),*Status.RunwayName.ToString(),
            Status.bReverseRunway?TEXT("End->Start"):TEXT("Start->End"),O.Epoch,O.Revision,*O.ControlLawEntry.ToString(),
            *O.PositionM.ToCompactString(),*O.VelocityMps.ToCompactString(),O.CAS,O.TAS,O.BankDegrees,O.PitchDegrees,O.AoADegrees,O.bGround,
            *G.TargetM.ToCompactString(),G.BankDegrees,G.ClimbMps,G.SpeedCAS,Raw.PitchInput,Raw.RollInput,Raw.YawInput,
            Status.PredictedClearSeconds,Status.bOutsidePatrolBox,Status.StationarySensingComponents,Status.MovingSensingCandidates,Status.RelevantMovingObstacles,
            Status.RunwaySurfaceWorldAltitudeM,Status.HeightAboveRunwayM,Status.DesiredHeightAboveRunwayM,Status.AlongRunwayM,Status.CrossTrackM,Status.RunwayTrackOffsetM,
            Status.RequestedClimbMps,O.VelocityMps.Z,*PredictionPurpose,*Status.Reason);
        if(Status.bRunwayGuidance)UE_LOG(LogAircraftAI,Log,TEXT("%s AI runway_support=%s forecast_contact_supported=%d forecast_contact_s=%.3f landing_forecast=%s"),
            *GetNameSafe(GetOwner()),*Status.RunwaySupportDecision,Status.bPredictedSupportedTouchdown,
            Status.PredictedTouchdownSeconds,*Status.LandingForecastReason);
        UE_LOG(LogAircraftAI,Log,TEXT("%s AI pitch_attitude_target=%d pitch_target_deg=%.2f pitch_rate_degps=%.2f pitch_rate_cmd_degps=%.2f ground_blend=%.3f pitch_integral=%.3f rate_pitch_integral=%.3f normal_load_g=%.3f normal_load_cmd_g=%.3f pitch_positive_saturated=%d flight_path_recovery=%d"),
            *GetNameSafe(GetOwner()),Status.bPitchAttitudeTarget,Status.TargetPitchDegrees,FMath::RadiansToDegrees(float(O.RatesFRD.Y)),
            Status.TargetPitchRateDegreesPerSecond,O.GroundBlend,DirectIntegral.Y,RateIntegral.Y,O.NormalLoadG,Status.TargetNormalLoadG,bPositivePitchSaturated,bFlightPathRecovery);
    }
}

void UAircraftAIController::Dispatch(const FAircraftAIObservation& O,float Dt,const FAircraftAIGuidance& G)
{
    if (!bOwnsControl || !Movement.IsValid() || !GetOwner()->HasAuthority()) return;
    if(O.bGround)bGroundPitchMemory=true;
    else if(bGroundPitchMemory && O.Controls && AirborneSeconds>=O.Controls->GroundContactReleaseSeconds)
    {
        // Ground gear-loading compensation is not airborne trim. Ignore brief contact losses, then
        // discard it once sustained liftoff releases the gear moment instead of carrying it into a pitch overshoot.
        DirectIntegral.Y=RateIntegral.Y=0;bGroundPitchMemory=false;
    }
    FAircraftAIControlMemory M;M.DirectIntegral=DirectIntegral;M.RateIntegral=RateIntegral;M.SpeedIntegral=SpeedIntegral;M.LastThrottle=LastThrottle;M.bThrottleHandoffPending=bThrottleHandoffPending;
    M.FormationPowerIntegral=FormationPowerIntegral;M.bFormationPowerActive=bFormationPowerActive;
    auto Pilot=G;
    Pilot.bFormationPowerControl&=ActiveMission.Kind==EAircraftAIMissionKind::Formation && !Status.bMissionSuspended &&
        !bDefaultBehaviorActive && Status.Safety==EAircraftAISafety::None && O.bFresh;
    FAircraftAIControls C=AircraftAI::Control(O,Pilot,Settings,Dt,M);
    FormationPowerIntegral=M.FormationPowerIntegral;bFormationPowerActive=M.bFormationPowerActive;
    Status.bPitchAttitudeTarget=G.bForcePitch;Status.TargetPitchDegrees=G.PitchDegrees;
    Status.TargetPitchRateDegreesPerSecond=C.PitchRateDemandDegrees;Status.TargetNormalLoadG=C.NormalLoadDemand;
    bPositivePitchSaturated=O.NativePilot && O.NativePilot->Controls.NativePolicy.bDirectSurface && !O.bGround && !G.bForcePitch && C.Stick.Y>=1.f;
    DirectIntegral=M.DirectIntegral;RateIntegral=M.RateIntegral;SpeedIntegral=M.SpeedIntegral;LastThrottle=M.LastThrottle;bThrottleHandoffPending=M.bThrottleHandoffPending;
    if (G.bGroundTrack) C.Stick.Z=G.Steering;
    if (C.Stick.ContainsNaN() || !FMath::IsFinite(C.Throttle) || !FMath::IsFinite(C.Afterburner)) {EnterDefaultBehavior(TEXT("AI control calculation is invalid; task retained pending valid aircraft data."));StopForInvalidAircraft();return;}
    Movement->SetRollInput(C.Stick.X);Movement->SetPitchInput(C.Stick.Y);Movement->SetYawInput(C.Stick.Z);
    Movement->SetThrottleInput(C.Throttle,AircraftEngineSelection::AllEngines);
    Status.AfterburnerDemand=C.Afterburner;
    Movement->SetEngineAfterburner(Status.AfterburnerDemand,AircraftEngineSelection::AllEngines);
    Movement->SetSteeringInput(G.bGroundTrack?G.Steering:0);Movement->SetWheelBrakeInput(G.Brake);
    Movement->SetParkingBrakeInput(G.bParking);
    auto Devices=G;
    if(G.bFormationSpeedPrediction && C.Throttle>0)Devices.Airbrake=0;
    UpdateDevices(O,Devices);
}

bool UAircraftAIController::RetractionHeight(const FAircraftAIObservation& O,float& Height) const
{
    bool Valid=false;
    if(bHasDepartureDatum)
    {Height=O.PositionM.Z-DepartureWorldAltitudeM-Settings.GroundDatumHeightM;Valid=FMath::IsFinite(Height);}
    if(O.bSurfaceClearanceValid && FMath::IsFinite(O.SurfaceClearanceM))
    {Height=Valid?FMath::Min(Height,O.SurfaceClearanceM):O.SurfaceClearanceM;Valid=true;}
    return Valid;
}

void UAircraftAIController::UpdateDevices(const FAircraftAIObservation& O,const FAircraftAIGuidance& G)
{
    float Height=0;const bool Valid=RetractionHeight(O,Height);
    Status.bGearRetractionHeightValid=Valid;Status.GearRetractionHeightM=Height;
    const bool CurrentUp=Movement->GetGroundControlInput().bGearRetractionInput;
    const auto Gear=AircraftAI::GearCommand(O,G,Settings,CurrentUp,Valid,Height,AirborneSeconds);
    Status.GearDecision=Gear.Reason;
    if(Gear.bRetracted!=CurrentUp)Movement->SetGearRetraction(Gear.bRetracted);
    if(!O.bFresh || G.bPreserveDevices)return;
    Movement->SetAirBrakeInput(G.Airbrake);
    const bool Departure=Status.Phase==EAircraftAIPhase::ClimbOut || Status.Phase==EAircraftAIPhase::GoAround;
    const bool RetractingFlap=G.Flap<Movement->GetFlightControlInput().FlapInput;
    if(G.Flap>=0 && O.CAS<=Settings.MaximumFlapSpeedCAS && (!Departure || !RetractingFlap ||
        (!O.bGround && !O.bWheelSupport && O.VelocityMps.Z>0 && O.CAS>=Settings.RetractionSpeedCAS &&
            Valid && Height>=Settings.RetractionClearanceM)))Movement->SetFlapInput(G.Flap);
}
