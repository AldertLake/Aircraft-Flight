// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAIController.h"
#include "Addons/AircraftAIGuidance.h"
#include "Aircraft/AircraftComponent.h"
#include "DrawDebugHelpers.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Misc/Paths.h"

namespace
{
uint64 ScreenKey(const UAircraftAIController& AI)
{
    return (uint64(0xA1) << 56) | uint64(AI.GetUniqueID());
}
FString WrapScreenText(const FString& Text)
{
    TArray<FString> Lines;Text.ParseIntoArrayLines(Lines,false);FString Wrapped;
    for(FString Line:Lines)
    {
        while(Line.Len()>120)
        {
            int32 Split=120;
            for(int32 I=119;I>40;--I)if(Line[I]==TEXT(' ')){Split=I;break;}
            Wrapped+=Line.Left(Split)+TEXT("\n");Line=Line.Mid(Split).TrimStart();
        }
        Wrapped+=Line+TEXT("\n");
    }
    return Wrapped;
}
}

void UAircraftAIController::ClearPredictionDebug()
{
    RequestedPrediction.Reset();SelectedPrediction.Reset();PredictionWorldSeconds=-1;
    PredictionPurpose.Reset();bRequestedPredictionClear=bSelectedPredictionClear=false;
    LandingCorrectionSeconds=0;Status.bLandingCorrection=false;
    bPositivePitchSaturated=bFlightPathRecovery=false;
    Status.RunwaySupportDecision.Reset();Status.LandingForecastReason.Reset();
    Status.PredictedTouchdownSeconds=-1;Status.bPredictedSupportedTouchdown=false;
}

void UAircraftAIController::ClearDebugText()
{
    if(GEngine && bScreenDebugVisible)GEngine->RemoveOnScreenDebugMessage(ScreenKey(*this));
    bScreenDebugVisible=false;
}

void UAircraftAIController::DrawLiveDebug(const FAircraftAIObservation* Observation)
{
    UWorld* World=GetWorld();if(!World)return;
    if(!Settings.bDrawDebug && !Settings.bLogDiagnostics) { ClearDebugText();DebugText.Reset();return; }
    FAircraftAIObservation Body;FString BodyReason;
    if(Observation)Body=*Observation;
    // Idle/waiting/fault overlays can still show the live body without acquiring AI control.
    const bool Observed=Observation || (Settings.bDrawDebug && Observe(Body,BodyReason));
    const double Age=PredictionWorldSeconds>=0?FMath::Max(0.0,World->GetTimeSeconds()-PredictionWorldSeconds):-1;
    const bool PredictionValid=Observed && Body.bFresh && Age>=0 && Age<=Settings.TelemetryTimeoutSeconds &&
        GetOwner() && GetOwner()->HasAuthority() && bOwnsControl;
    const FString Phase=StaticEnum<EAircraftAIPhase>()->GetNameStringByValue(int64(Status.Phase));
    const FString Safety=StaticEnum<EAircraftAISafety>()->GetNameStringByValue(int64(Status.Safety));
    DebugText=FString::Printf(TEXT("%s | AI %s | safety %s | control %s | %s\n"),
        *GetNameSafe(GetOwner()),*Phase,*Safety,bOwnsControl?TEXT("ACQUIRED"):TEXT("RELEASED"),
        GetOwner() && GetOwner()->HasAuthority()?TEXT("AUTHORITY"):TEXT("PROXY: NO AI WRITES"));
    if(ActiveMission.Kind==EAircraftAIMissionKind::Formation)
        DebugText+=FString::Printf(TEXT("Formation %s | range %.2fm [%.2f,%.2f] | correction %.2fm | closing %.2fm/s | bands R/A/H %d/%d/%d formed %d\n"
            "Bearing %.2fdeg [%.2f,%.2f] | height offset %.2fm [%.2f,%.2f] | relative velocity %s m/s | unmatchable %.2f/%.2fs | %s\n"),
            *GetNameSafe(Status.FormationTarget.Get()),Status.FormationRangeM,ActiveMission.FormationMinimumRangeM,ActiveMission.FormationMaximumRangeM,
            Status.FormationSlotErrorM,Status.FormationClosingSpeedMps,Status.bWithinFormationRange,Status.bWithinFormationAngle,Status.bWithinFormationHeight,Status.bInFormation,
            Status.FormationBearingDegrees,FormationSettings.AngleRangeDegrees.X,FormationSettings.AngleRangeDegrees.Y,
            Status.FormationHeightOffsetM,FormationSettings.HeightOffsetRangeM.X,FormationSettings.HeightOffsetRangeM.Y,*Status.FormationRelativeVelocityMps.ToCompactString(),
            Status.FormationUnmatchableSeconds,FormationSettings.UnmatchableTimeoutSeconds,*Status.FormationMatchReason);
    DebugText+=FString::Printf(TEXT("Default behavior %d | task suspended %d | %s\n"),Status.bUsingDefaultBehavior,Status.bMissionSuspended,*Status.SuspensionReason);
    if(Observed)
    {
        DebugText+=FString::Printf(TEXT("Root world Z %.2fm | CAS %.1f -> %.1fm/s | TAS %.1f | vertical %.2f -> %.2fm/s (mission %.2f)\n"
            "Bank %.1f -> %.1fdeg | pitch %.1fdeg | AoA %.1fdeg | ground %d wheels %d gear usable %d | telemetry %s\n"),
            Body.PositionM.Z,Body.CAS,Status.TargetSpeedCAS,Body.TAS,Body.VelocityMps.Z,Status.TargetClimbMps,Status.RequestedClimbMps,
            Body.BankDegrees,Status.TargetBankDegrees,Body.PitchDegrees,Body.AoADegrees,Body.bGround,Body.bWheelSupport,Body.bGearUsable,
            Body.bFresh?TEXT("FRESH"):TEXT("STALE: prediction invalid"));
        if(Movement.IsValid())
        {
            const auto& Raw=Movement->GetFlightControlInput();const auto& Ground=Movement->GetGroundControlInput();
            DebugText+=FString::Printf(TEXT("AI throttle %.3f | departure handoff pending %d | speed integral %.3f\n"),
                LastThrottle,bThrottleHandoffPending,SpeedIntegral);
            const auto& Engines=Movement->AircraftSystemsOutput.EngineOutputs;
            for(int32 Index=0;Index<Engines.Num();++Index)
                DebugText+=FString::Printf(TEXT("Engine %d | applied throttle %.3f | augmentation requested/applied %.3f/%.3f | %s\n"),Index,
                    Engines[Index].AppliedThrottle,Engines[Index].RequestedAugmentationFraction,Engines[Index].AppliedAugmentationFraction,*UEnum::GetValueAsString(Engines[Index].AfterburnerState));
            DebugText+=FString::Printf(TEXT("Input pitch %.3f roll %.3f yaw %.3f | brakes L/R %.2f/%.2f | gear down %d\n"),
                Raw.PitchInput,Raw.RollInput,Raw.YawInput,Ground.LeftChannelBrake,Ground.RightChannelBrake,!Ground.bGearRetractionInput);
        }
        DebugText+=FString::Printf(TEXT("Pitch attitude target %s %.1fdeg | pitch rate %.2f -> %.2fdeg/s | FCS ground blend %.2f\n"),
            Status.bPitchAttitudeTarget?TEXT("ACTIVE"):TEXT("RATE/PATH"),Status.TargetPitchDegrees,
            FMath::RadiansToDegrees(float(Body.RatesFRD.Y)),Status.TargetPitchRateDegreesPerSecond,Body.GroundBlend);
    }
    else DebugText+=TEXT("Body observation unavailable; no valid flight prediction. ")+BodyReason+TEXT("\n");
    if(Status.bRunwayGuidance)
        DebugText+=FString::Printf(TEXT("Runway %s %s | surface world Z %.2fm | gear datum %.2fm | height above gear datum %.2fm -> %.2fm\n"
            "Along %.1fm | cross-track %.1fm | track offset %.1fm | touchdown distance %.1fm | flare gate %.2fm | gear command time %.1fs\n"),
            *Status.RunwayName.ToString(),Status.bReverseRunway?TEXT("End->Start"):TEXT("Start->End"),
            Status.RunwaySurfaceWorldAltitudeM,Settings.GroundDatumHeightM,Status.HeightAboveRunwayM,Status.DesiredHeightAboveRunwayM,
            Status.AlongRunwayM,Status.CrossTrackM,Status.RunwayTrackOffsetM,Settings.TouchdownDistanceM-Status.AlongRunwayM,Status.FlareEntryHeightM,GearDownSeconds);
    DebugText+=FString::Printf(TEXT("Gear: %s | height reference %s %.2fm / %.2fm | airborne %.2fs / %.2fs | landing extension %.2fm\n"),
        *Status.GearDecision,Status.bGearRetractionHeightValid?TEXT("VALID"):TEXT("UNAVAILABLE"),
        Status.GearRetractionHeightM,Settings.RetractionClearanceM,AirborneSeconds,Settings.GearRetractionDelaySeconds,Settings.LandingGearExtensionHeightM);
    DebugText+=FString::Printf(TEXT("Afterburner request %.2f | ground safety hold %d | hazard %.2f/%.2fs | clear %.2f/%.2fs\n"),
        Status.AfterburnerDemand,Status.bGroundSafetyHold,Status.GroundHazardSeconds,Settings.GroundHazardConfirmationSeconds,
        Status.GroundClearSeconds,Settings.GroundHazardConfirmationSeconds);
    DebugText+=FString::Printf(TEXT("Forecast %s | age %.3fs | clear %.2fs | stationary %d movers %d relevant %d | query %s\n%s\n"),
        PredictionValid?TEXT("CURRENT"):TEXT("UNAVAILABLE/STALE"),Age,Status.PredictedClearSeconds,
        Status.StationarySensingComponents,Status.MovingSensingCandidates,Status.RelevantMovingObstacles,
        *UEnum::GetValueAsString(Settings.CollisionChannel.GetValue()),*PredictionPurpose);
    if(Status.bRunwayGuidance)
        DebugText+=FString::Printf(TEXT("Runway support: %s\nForecast contact supported=%d time=%.3fs | %s\n"),
            *Status.RunwaySupportDecision,Status.bPredictedSupportedTouchdown,Status.PredictedTouchdownSeconds,*Status.LandingForecastReason);
    if(!Status.MissionReason.IsEmpty())DebugText+=TEXT("Mission decision: ")+Status.MissionReason+TEXT("\n");
    if(!Status.Reason.IsEmpty() && Status.Reason!=Status.MissionReason)DebugText+=TEXT("Safety/status: ")+Status.Reason+TEXT("\n");
    if(!LastCommandRejection.IsEmpty())DebugText+=TEXT("Last rejected command (historical): ")+LastCommandRejection+TEXT("\n");
    const auto& Hazard=Status.Hazard.bValid?Status.Hazard:Status.MissionHazard.bValid?Status.MissionHazard:LastCommandHazard;
    if(Hazard.bValid)
        DebugText+=FString::Printf(TEXT("%s %s | %s | t=%.2fs segment [%.2f,%.2f]s initial overlap %d\n%s\n"),
            Status.Hazard.bValid?TEXT("REQUESTED PATH BLOCKER:"):Status.MissionHazard.bValid?TEXT("MISSION DECISION BLOCKER (retained):"):TEXT("LAST COMMAND BLOCKER (historical):"),
            *Hazard.Check,*Hazard.ActorLabel,Hazard.PredictionSeconds,Hazard.SegmentStartSeconds,Hazard.SegmentEndSeconds,
            Hazard.bInitialOverlap,*Hazard.ComponentPath);
    DebugText+=TEXT("WHITE body/runway | BLUE velocity | YELLOW guidance waypoint | GREEN/RED requested forecast | CYAN recovery | MAGENTA landing reference");
    if(!Settings.bDrawDebug) { ClearDebugText();return; }
    if(GEngine)
    {
        GEngine->AddOnScreenDebugMessage(ScreenKey(*this),0.25f,FColor::White,WrapScreenText(DebugText),false,FVector2D(0.85f));
        bScreenDebugVisible=true;
    }

    // All world primitives are single-frame; no persistent lines and no global flush of other systems' debug data.
    const auto Label=[&](const FVector& P,const FString& Text,FColor Color)
    { DrawDebugString(World,P+FVector(0,0,120),Text,nullptr,Color,0.f,true,0.85f); };
    const FColor GuidanceColor(255,195,0);
    DebugText+=FString::Printf(TEXT("Default behavior %d | task suspended %d | %s\n"),Status.bUsingDefaultBehavior,Status.bMissionSuspended,*Status.SuspensionReason);
    if(Observed)
    {
        const FVector Center=(Body.PositionM+Body.Orientation.RotateVector(Settings.BodyCenterOffsetM))*100;
        DrawDebugBox(World,Center,Settings.BodyHalfExtentM*100,Body.Orientation,FColor::White,false,0,0,2);
        Label(Center,TEXT("CURRENT body (tires excluded)"),FColor::White);
        DrawDebugDirectionalArrow(World,Body.PositionM*100,(Body.PositionM+Body.VelocityMps*2)*100,100,FColor::Blue,false,0,0,2);
        if(bOwnsControl && Status.Safety!=EAircraftAISafety::DegradedSensors)
        {
            DrawDebugLine(World,Body.PositionM*100,Status.TargetLocation,GuidanceColor,false,0,0,1);
            DrawDebugSphere(World,Status.TargetLocation,100,10,GuidanceColor,false,0);
            Label(Status.TargetLocation,TEXT("GUIDANCE waypoint (not flight prediction)"),GuidanceColor);
        }
    }
    for(const auto& R:Runways)
    {
        const FVector Side=(R.End-R.Start).GetSafeNormal2D().RotateAngleAxis(90,FVector::UpVector)*R.WidthM*50;
        DrawDebugDirectionalArrow(World,R.Start,R.End,300,FColor::White,false,0,0,2);
        DrawDebugLine(World,R.Start+Side,R.End+Side,FColor::White,false,0);
        DrawDebugLine(World,R.Start-Side,R.End-Side,FColor::White,false,0);
        DrawDebugLine(World,R.Start+Side,R.Start-Side,FColor::White,false,0);
        DrawDebugLine(World,R.End+Side,R.End-Side,FColor::White,false,0);
        Label(R.Start,FString::Printf(TEXT("%s START surface Z=%.2fm%s"),*R.Name.ToString(),R.Start.Z*0.01,
            R.bBidirectional?TEXT(" (bidirectional)"):TEXT(" (one way)")),FColor::White);
        Label(R.End,R.Name.ToString()+TEXT(" END"),FColor::White);
    }
    if(Status.Phase==EAircraftAIPhase::Arrival && Route.Num()>1)
    {
        for(int32 I=1;I<Route.Num();++I)DrawDebugLine(World,Route[I-1]*100,Route[I]*100,FColor::Yellow,false,0);
        Label(Route[0]*100,TEXT("ARRIVAL reference: curved route + runway-heading lead (not achieved flight)"),FColor::Yellow);
    }
    if(Status.bRunwayGuidance)
    {
        FAircraftAIRunwayPrediction R;R.ThresholdM=RunwayThreshold;R.EndM=(Status.bReverseRunway?ActiveRunway.Start:ActiveRunway.End)*0.01;
        const float Slope=FMath::Tan(FMath::DegreesToRadians(Settings.GlideSlopeDegrees));
        const FVector TrackThreshold=RunwayThreshold+FVector(-RunwayDirection.Y,RunwayDirection.X,0)*ActiveRunwayOffsetM;
        FVector Touchdown=TrackThreshold+RunwayDirection*Settings.TouchdownDistanceM;
        Touchdown.Z=AircraftAI::RunwaySurfaceZ(Touchdown,R)+Settings.GroundDatumHeightM;
        FVector Gate=TrackThreshold-RunwayDirection*Settings.FinalLengthM;
        Gate.Z=RunwayThreshold.Z+Settings.GroundDatumHeightM+(Settings.FinalLengthM+Settings.TouchdownDistanceM)*Slope;
        const float FlareHeight=Status.FlareEntryHeightM;
        FVector Flare=TrackThreshold+RunwayDirection*(Settings.TouchdownDistanceM-FlareHeight/Slope);
        Flare.Z=AircraftAI::RunwaySurfaceZ(Flare,R)+Settings.GroundDatumHeightM+FlareHeight;
        DrawDebugLine(World,Gate*100,Touchdown*100,FColor::Magenta,false,0,0,2);
        const TPair<FVector,FString> Marks[]={{Gate,TEXT("FINAL gate")},{Flare,TEXT("FLARE reference")},{Touchdown,TEXT("TOUCHDOWN root / gear datum")}};
        for(const auto& Mark:Marks)
        {
            DrawDebugSphere(World,Mark.Key*100,150,12,FColor::Magenta,false,0);
            Label(Mark.Key*100,Mark.Value,FColor::Magenta);
        }
        if(Observed)
        {
            const FVector Surface(Body.PositionM.X,Body.PositionM.Y,Status.RunwaySurfaceWorldAltitudeM);
            DrawDebugLine(World,Surface*100,Body.PositionM*100,FColor::Magenta,false,0);
            Label(Surface*100,FString::Printf(TEXT("surface %.2fm | root height above gear datum %.2fm"),
                Status.RunwaySurfaceWorldAltitudeM,Status.HeightAboveRunwayM),FColor::Magenta);
        }
    }
    const auto DrawPath=[&](const TArray<FAircraftAITrajectoryPoint>& Path,FColor Color,const TCHAR* Name)
    {
        if(!PredictionValid)return;
        const int32 Stride=FMath::Max(1,(Path.Num()-1)/6);
        FAircraftAIRunwayPrediction Surface;Surface.ThresholdM=RunwayThreshold;
        Surface.EndM=(Status.bReverseRunway?ActiveRunway.Start:ActiveRunway.End)*0.01;Surface.WidthM=ActiveRunway.WidthM;
        const bool Support=Status.RunwaySupportDecision.StartsWith(TEXT("authorized:"));
        for(int32 I=1;I<Path.Num();++I)
        {
            const auto& P=Path[I];DrawDebugLine(World,Path[I-1].PositionM*100,P.PositionM*100,Color,false,0,0,2);
            if(I%Stride==0 || I==Path.Num()-1)
            {
                if(Support)
                {
                    const auto& Previous=Path[I-1];FAircraftAIRunwayQueryVolume Volumes[5];
                    const FVector Offset=P.Orientation.RotateVector(Settings.BodyCenterOffsetM);
                    const int32 Count=AircraftAI::RunwayQueryVolumes(Previous.PositionM+Offset,P.PositionM+Offset,
                        P.Orientation,Settings.BodyHalfExtentM,Surface,Settings.RunwaySurfaceToleranceM,Volumes);
                    for(int32 J=0;J<Count;++J)DrawDebugBox(World,Volumes[J].CenterM*100,Volumes[J].HalfExtentM*100,Volumes[J].Orientation,Color,false,0);
                }
                else DrawDebugBox(World,(P.PositionM+P.Orientation.RotateVector(Settings.BodyCenterOffsetM))*100,
                    Settings.BodyHalfExtentM*100,P.Orientation,Color,false,0);
                Label(P.PositionM*100,FString::Printf(TEXT("%s +%.1fs%s"),Name,P.Time,P.bGround?TEXT(" predicted gear support"):TEXT("")),Color);
            }
        }
    };
    DrawPath(RequestedPrediction,bRequestedPredictionClear?FColor::Green:FColor::Red,TEXT("REQUESTED"));
    DrawPath(SelectedPrediction,bSelectedPredictionClear?FColor::Cyan:FColor::Orange,TEXT("RECOVERY"));
    if(Hazard.bValid)
    {
        DrawDebugSphere(World,Hazard.WorldLocation,100,12,FColor::Red,false,0,0,3);
        Label(Hazard.WorldLocation,FString::Printf(TEXT("%s %s\n%s +%.2fs initial_overlap=%d"),
            *Hazard.ActorLabel,*Hazard.Check,*FPaths::GetCleanFilename(Hazard.ComponentPath),Hazard.PredictionSeconds,Hazard.bInitialOverlap),FColor::Red);
        if(Hazard.bHasPredictedBody && (PredictionValid || !Status.Hazard.bValid))
        {
            DrawDebugBox(World,Hazard.PredictedBodyCenter,Hazard.PredictedBodyHalfExtent,Hazard.PredictedBodyRotation.Quaternion(),FColor::Red,false,0,0,4);
            DrawDebugLine(World,Hazard.PredictedBodyCenter,Hazard.WorldLocation,FColor::Red,false,0,0,2);
            Label(Hazard.PredictedBodyCenter,Hazard.PredictionSeconds>=0?TEXT("FAILING future query box (includes margins)"):TEXT("FAILING corridor query box (retained)"),FColor::Red);
        }
    }
}
