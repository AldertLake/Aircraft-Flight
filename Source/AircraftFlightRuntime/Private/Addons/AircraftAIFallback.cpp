// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAIController.h"
#include "Addons/AircraftAIGuidance.h"
#include "Aircraft/AircraftComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"

void UAircraftAIController::EnterDefaultBehavior(const FString& Reason,EAircraftAIPhase Phase)
{
    if(bEndingPlay || !GetOwner() || !GetOwner()->HasAuthority())return;
    if(!bDefaultBehaviorActive)
    {
        ResumeMissionPhase=Status.Phase;bDefaultBehaviorActive=true;bDefaultPatrolAnchored=false;
        MissionRetryElapsed=0;++MissionSerial;Route.Reset();ClearPredictionDebug();
    }
    bOwnsControl=true;Status.bUsingDefaultBehavior=true;
    Status.bMissionSuspended=ActiveMission.Id!=0 && !bMissionCompleted;
    Status.SuspensionReason=Status.Reason=Reason;Status.Safety=EAircraftAISafety::DegradedSensors;
    Status.bRunwayGuidance=false;Status.bGroundSafetyHold=false;
    if(Status.Phase!=Phase)SetPhase(Phase);
    Warn(Status.MissionId!=0?FString::Printf(TEXT("Task %lld retained in default behavior: %s"),Status.MissionId,*Reason):
        FString::Printf(TEXT("Default behavior: %s"),*Reason));
}

void UAircraftAIController::StopForInvalidAircraft()
{
    // Without usable aircraft observations a patrol cannot be computed. Ground contact
    // can still be independently usable when air data/configuration is the invalid field.
    if(!bOwnsControl || !Movement.IsValid() || !GetOwner() || !GetOwner()->HasAuthority() || !HasFreshFlightTelemetry())return;
    const auto* Mesh=Movement->GetMesh();
    if(!IsValid(Mesh) || !Mesh->IsSimulatingPhysics(NAME_None))return;
    const auto& Gear=Movement->GetGearOutput();
    if(!Movement->GetFlightAeroOutput().bHasGroundContact && !(Gear.NumWheelsOnGround>0 && Gear.GroundSupportRatio>0))return;
    Movement->SetThrottleInput(0,AircraftEngineSelection::AllEngines);Movement->SetEngineAfterburner(0,AircraftEngineSelection::AllEngines);
    Movement->SetRollInput(0);Movement->SetPitchInput(0);Movement->SetYawInput(0);Movement->SetSteeringInput(0);
    Movement->SetParkingBrakeInput(false);Movement->SetWheelBrakeInput(1);
    Status.Phase=EAircraftAIPhase::GroundStop;
}

bool UAircraftAIController::DefaultGuidance(const FAircraftAIObservation& O,float Dt,FAircraftAIGuidance& G,FString& Reason)
{
    Status.bUsingDefaultBehavior=true;Status.bMissionSuspended=ActiveMission.Id!=0 && !bMissionCompleted;Status.bRunwayGuidance=false;Status.bOutsidePatrolBox=false;
    if(O.bGround || O.bWheelSupport)
    {
        if(Status.Phase!=EAircraftAIPhase::GroundStop)SetPhase(EAircraftAIPhase::GroundStop);
        bDefaultPatrolAnchored=false;G={};G.TargetM=O.PositionM;G.bGroundTrack=true;G.bGearDown=true;
        G.ThrottleOverride=0;G.Brake=1;G.bForcePitch=true;G.PitchDegrees=O.PitchDegrees;
        StoppedSeconds=O.GroundSpeed<=Settings.StoppedSpeedMps?StoppedSeconds+Dt:0;
        if(StoppedSeconds>=1){G.bParking=true;G.Brake=0;}
        Status.Safety=EAircraftAISafety::None;return true;
    }
    if(!FMath::IsFinite(DefaultPatrolSettings.MissionRetryPeriodSeconds) || DefaultPatrolSettings.MissionRetryPeriodSeconds<=0)
    {Reason=TEXT("DefaultPatrolSettings.MissionRetryPeriodSeconds must be finite and positive.");return false;}
    if(!bDefaultPatrolAnchored)
    {
        DefaultPatrolAnchorM=O.PositionM;DefaultPatrolAltitudeM=O.PositionM.Z;
        if(O.bSurfaceClearanceValid)
            DefaultPatrolAltitudeM=FMath::Max(DefaultPatrolAltitudeM,float(O.PositionM.Z)-O.SurfaceClearanceM+Settings.MinimumTerrainClearanceM+Settings.BodyHalfExtentM.Z+Settings.CollisionMarginM);
        bDefaultPatrolAnchored=true;
    }
    auto Airspace=DefaultPatrolSettings.Airspace;
    if(DefaultPatrolSettings.bCenterOnEntry)
    {Airspace.Center.X=DefaultPatrolAnchorM.X*100;Airspace.Center.Y=DefaultPatrolAnchorM.Y*100;}
    if(DefaultPatrolSettings.bUseEntryAltitude)
    {
        const float HalfBand=(Airspace.MaximumWorldAltitudeM-Airspace.MinimumWorldAltitudeM)*0.5f;
        Airspace.MinimumWorldAltitudeM=DefaultPatrolAltitudeM-HalfBand;Airspace.MaximumWorldAltitudeM=DefaultPatrolAltitudeM+HalfBand;
    }
    const float PatrolTAS=Settings.CruiseSpeedCAS*FMath::Max(O.TAS/FMath::Max(O.CAS,1.f),1.f);
    if(!AircraftAI::ValidateAirspace(Airspace,Settings,O,PatrolTAS,Reason))
    {Reason=TEXT("Invalid DefaultPatrolSettings.Airspace: ")+Reason;return false;}
    if(Status.Phase!=EAircraftAIPhase::DefaultPatrol)SetPhase(EAircraftAIPhase::DefaultPatrol);
    G=AircraftAI::PatrolGuidance(O,Airspace,Settings);Status.bOutsidePatrolBox=!AircraftAI::InsideAirspace(O.PositionM,Airspace);
    Status.Safety=EAircraftAISafety::None;Status.TargetLocation=G.TargetM*100;
    return true;
}

bool UAircraftAIController::ValidateMission(const FAircraftAIObservation& O,FString& Reason) const
{
    if(ActiveMission.Id==0)
    {Reason=TEXT("No valid task; using configured default behavior.");return false;}
    if(bMissionCompleted && ActiveMission.Kind!=EAircraftAIMissionKind::FlyLocation)return true;
    if(ActiveMission.Kind==EAircraftAIMissionKind::Formation)
    {
        if(!bFormationSampleValid || !ActiveMission.FormationTarget.IsValid())
        {Reason=TEXT("Formation target has no valid motion sample.");return false;}
        if(!FMath::IsFinite(O.StaticPressurePa) || O.StaticPressurePa<=0 || !FMath::IsFinite(O.SoundSpeedMps) || O.SoundSpeedMps<=0)
        {Reason=TEXT("Formation awaits valid static pressure and speed of sound.");return false;}
    }
    if(ActiveMission.Kind==EAircraftAIMissionKind::Takeoff || ActiveMission.Kind==EAircraftAIMissionKind::Landing)
    {
        const auto* R=Runways.FindByPredicate([&](const auto& Entry){return Entry.Name==ActiveMission.Runway;});
        if(!R || !AircraftAI::ValidateRunway(*R,Reason))
        {Reason=TEXT("Retained task runway is missing or invalid; waiting to revalidate it. ")+Reason;return false;}
        if(R->Start!=ActiveRunway.Start || R->End!=ActiveRunway.End || R->WidthM!=ActiveRunway.WidthM || R->bBidirectional!=ActiveRunway.bBidirectional)
        {Reason=TEXT("Retained task runway geometry changed; replanning before resuming.");return false;}
    }
    if(ActiveMission.Kind==EAircraftAIMissionKind::FlyLocation && (ActiveMission.Location.ContainsNaN() || !FMath::IsFinite(ActiveMission.Speed) ||
        ActiveMission.Speed<Settings.StallSpeedCAS*Settings.StallMargin || ActiveMission.Speed>Settings.MaximumSpeedCAS))
    {Reason=TEXT("Retained fly-to destination/speed is invalid for the current aircraft envelope.");return false;}
    if(ActiveMission.Kind==EAircraftAIMissionKind::Patrol)
        return AircraftAI::ValidateAirspace(ActiveMission.Airspace,Settings,O,Settings.CruiseSpeedCAS*FMath::Max(O.TAS/FMath::Max(O.CAS,1.f),1.f),Reason);
    return true;
}

bool UAircraftAIController::ResumeMission(const FAircraftAIObservation& O,FString& Reason)
{
    if(ActiveMission.Id==0){Reason.Reset();return false;}
    if(ActiveMission.Kind==EAircraftAIMissionKind::Formation)
    {
        if(!ValidateMission(O,Reason))return false;
        // Public FlyInFormation would recapture the slot; recovery must retain the committed one.
        bDefaultBehaviorActive=bResumeWhenSensorsRecover=false;
        Status.bUsingDefaultBehavior=Status.bMissionSuspended=false;Status.SuspensionReason.Reset();
        SetPhase(EAircraftAIPhase::Formation);return true;
    }
    if(bMissionCompleted)
    {
        if(!ValidateMission(O,Reason))return false;
        if(!O.bGround && !O.bWheelSupport && ResumeMissionPhase==EAircraftAIPhase::Stopped)
        {Reason=TEXT("Completed ground task now has airborne state; retaining default patrol.");return false;}
        if((O.bGround || O.bWheelSupport) && ResumeMissionPhase!=EAircraftAIPhase::Stopped)
        {Reason=TEXT("Completed airborne task now has ground contact; retaining default stop.");return false;}
        bDefaultBehaviorActive=false;Status.bUsingDefaultBehavior=Status.bMissionSuspended=false;Status.SuspensionReason.Reset();
        SetPhase(ResumeMissionPhase);return true;
    }
    if(ActiveMission.Kind==EAircraftAIMissionKind::Takeoff && !O.bGround && !O.bWheelSupport && bMissionStarted)
    {
        const auto* R=Runways.FindByPredicate([&](const auto& Entry){return Entry.Name==ActiveMission.Runway;});
        if(!R || !AircraftAI::ValidateRunway(*R,Reason)){Reason=TEXT("Airborne departure still lacks a valid runway direction.");return false;}
        ActivateRunway(*R,Status.bReverseRunway,ActiveRunwayOffsetM);
        DepartureWorldAltitudeM=RunwayThreshold.Z;bHasDepartureDatum=true;
        bDefaultBehaviorActive=false;Status.bUsingDefaultBehavior=Status.bMissionSuspended=false;Status.SuspensionReason.Reset();
        SetPhase(EAircraftAIPhase::ClimbOut);return true;
    }
    if(ActiveMission.Kind==EAircraftAIMissionKind::Landing && (O.bGround || O.bWheelSupport))
    {
        const auto* LiveRunway=Runways.FindByPredicate([&](const auto& Entry){return Entry.Name==ActiveMission.Runway;});
        if(!LiveRunway || !AircraftAI::ValidateRunway(*LiveRunway,Reason)){Reason=TEXT("Landing rollout still lacks valid runway data.");return false;}
        ActivateRunway(*LiveRunway,Status.bReverseRunway,ActiveRunwayOffsetM);
        FAircraftAIRunwayPrediction R;R.ThresholdM=RunwayThreshold;R.EndM=(Status.bReverseRunway?ActiveRunway.Start:ActiveRunway.End)*0.01;R.WidthM=ActiveRunway.WidthM;
        if(!AircraftAI::InsideRunway(O.PositionM,R)){Reason=TEXT("Landing task cannot resume rollout outside its selected runway.");return false;}
        bDefaultBehaviorActive=false;Status.bUsingDefaultBehavior=Status.bMissionSuspended=false;Status.SuspensionReason.Reset();SetPhase(EAircraftAIPhase::Rollout);return true;
    }
    if(ActiveMission.Kind==EAircraftAIMissionKind::Takeoff && !O.bEngineTelemetryValid)
    {Reason=TEXT("Retained takeoff awaits valid installed-engine observations.");return false;}
    const auto Task=ActiveMission;const FString OldRejection=LastCommandRejection;const auto OldHazard=LastCommandHazard;
    FAircraftAICommandResult Result;
    switch(Task.Kind)
    {
    case EAircraftAIMissionKind::Takeoff:Result=TakeOff(Task.Runway);break;
    case EAircraftAIMissionKind::Landing:Result=LandAtRunway(Task.Runway);break;
    case EAircraftAIMissionKind::FlyLocation:Result=FlyToLocation(Task.Location,Task.Speed);break;
    case EAircraftAIMissionKind::Patrol:Result=PatrolAirspace(Task.Airspace);break;
    default:Reason=TEXT("Retained task has no executable mission kind.");return false;
    }
    if(!Result.bAccepted || Result.bPending)
    {Reason=Result.Reason;LastCommandRejection=OldRejection;LastCommandHazard=OldHazard;return false;}
    Status.Reason=TEXT("Aircraft/task data recovered; resumed retained mission.");return true;
}
