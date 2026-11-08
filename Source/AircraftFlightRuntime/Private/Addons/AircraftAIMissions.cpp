// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAIController.h"
#include "Addons/AircraftAIGuidance.h"
#include "Aircraft/AircraftComponent.h"
#include "Engine/World.h"

bool UAircraftAIController::ValidateRunways(FString& Reason) const
{
    TSet<FName> Names;
    for (const auto& R:Runways)
    {
        if (!AircraftAI::ValidateRunway(R,Reason)) return false;
        if (Names.Contains(R.Name)) { Reason=FString::Printf(TEXT("Duplicate runway name '%s'; names must be unique."),*R.Name.ToString());return false; }
        Names.Add(R.Name);
    }
    if(Runways.IsEmpty()) { Reason=TEXT("Configure at least one named runway on the AI component.");return false; }
    return true;
}

void UAircraftAIController::ActivateRunway(const FAircraftAIRunway& R,bool bReverse,float LateralOffsetM)
{
    ActiveRunwayOffsetM=LateralOffsetM;Status.RunwayTrackOffsetM=LateralOffsetM;
    ActiveRunway=R;Status.RunwayName=R.Name;Status.bReverseRunway=bReverse;
    RunwayThreshold=(bReverse?R.End:R.Start)*0.01;
    RunwayDirection=((bReverse?R.Start:R.End)-(bReverse?R.End:R.Start)).GetSafeNormal2D();
}

bool UAircraftAIController::SelectRunway(const FAircraftAIRunway& R,bool bTakeoff,const FAircraftAIObservation& O,
    bool& bReverse,FString& Reason,FAircraftAIHazard* Hazard) const
{
    Reason.Reset();if(Hazard)*Hazard={};
    const FString Runway=FString::Printf(TEXT("Runway '%s'"),*R.Name.ToString());
    if(!O.bGearUsable) { Reason=Runway+TEXT(": requires intact enabled landing gear with steering and wheel brakes.");return false; }
    const float RequiredWidth=AircraftAI::WingspanM(O)+2*Settings.CollisionMarginM+
        (bTakeoff?0.f:2*FMath::Abs(Settings.LandingLateralOffsetM));
    if(R.WidthM<RequiredWidth)
    { Reason=FString::Printf(TEXT("%s: width=%.1fm required>=%.1fm (configuration wingspan + lateral margins)."),*Runway,R.WidthM,RequiredWidth);return false; }
    float BestCost=MAX_flt;bool bFound=false;TArray<FString> Directions;
    for(int32 Reverse=0;Reverse<=(R.bBidirectional?1:0);++Reverse)
    {
        TArray<FString> Failures;
        const FVector Threshold=(Reverse?R.End:R.Start)*0.01;
        const FVector D=((Reverse?R.Start:R.End)-(Reverse?R.End:R.Start)).GetSafeNormal2D();
        const float Length=FVector::Dist2D(R.Start,R.End)*0.01;
        const float AlongWind=FVector::DotProduct(O.WindMps,D);
        const float Crosswind=FMath::Abs(O.WindMps.X*D.Y-O.WindMps.Y*D.X);
        if(AlongWind>Settings.MaximumTailwindMps)Failures.Add(FString::Printf(TEXT("tailwind=%.2fm/s limit=%.2fm/s"),AlongWind,Settings.MaximumTailwindMps));
        if(Crosswind>Settings.MaximumCrosswindMps)Failures.Add(FString::Printf(TEXT("crosswind=%.2fm/s limit=%.2fm/s"),Crosswind,Settings.MaximumCrosswindMps));
        const float Ratio=O.CAS>10?O.TAS/O.CAS:FMath::Sqrt(1.225f/FMath::Max(O.Density,0.01f));
        const float ApproachGround=FMath::Max(Settings.ApproachSpeedCAS*Ratio+AlongWind,1.f);
        float DepartureAlong=bTakeoff?0.f:-Settings.FinalLengthM,TrackOffset=Settings.LandingLateralOffsetM;
        if(bTakeoff)
        {
            float Along,Across;AircraftAI::RunwayCoordinates(O.PositionM,Threshold,D,Along,Across);
            DepartureAlong=Along;TrackOffset=Across;
            const float Alignment=FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(float(FVector::DotProduct(O.Orientation.GetForwardVector().GetSafeNormal2D(),D)),-1.f,1.f)));
            const float LateralLimit=R.WidthM*0.5f-Settings.BodyHalfExtentM.Y-Settings.CollisionMarginM;
            if(!O.bGround || !O.bWheelSupport)Failures.Add(FString::Printf(TEXT("grounded=%d wheel_support=%d (both required)"),O.bGround,O.bWheelSupport));
            if(Along<0 || Along>Length)Failures.Add(FString::Printf(TEXT("along=%.1fm outside [0, %.1f]m"),Along,Length));
            if(FMath::Abs(Across)>LateralLimit)Failures.Add(FString::Printf(TEXT("cross_track=%.1fm allowed=+/-%.1fm"),Across,LateralLimit));
            if(Alignment>Settings.AlignmentToleranceDegrees)Failures.Add(FString::Printf(TEXT("heading_error=%.1fdeg limit=%.1fdeg; automatic turnaround is unavailable"),Alignment,Settings.AlignmentToleranceDegrees));
            const auto Distances=AircraftAI::DepartureDistances(O.GroundSpeed,Settings.RotationSpeedCAS*Ratio,AlongWind,Settings);
            const float Required=Distances.RequiredM();
            if(Length-Along<Required)Failures.Add(FString::Printf(TEXT("remaining=%.1fm required=max(takeoff=%.1fm, accelerate_stop=%.1fm)=%.1fm deficit=%.1fm (rotation_TAS=%.1fm/s accel=%.2fm/s^2 brake=%.2fm/s^2)"),
                Length-Along,Distances.TakeoffM,Distances.AccelerateStopM,Required,Required-(Length-Along),Settings.RotationSpeedCAS*Ratio,Settings.TakeoffAccelerationMps2,Settings.BrakingDecelerationMps2));
        }
        else
        {
            const float Required=Settings.TouchdownDistanceM+AircraftAI::StopDistance(ApproachGround,Settings);
            if(Length<Required)Failures.Add(FString::Printf(TEXT("length=%.1fm required_touchdown_and_stop=%.1fm approach_ground_speed=%.1fm/s"),Length,Required,ApproachGround));
        }
        // Preserve query budgets: expensive corridor checks only run after non-query checks pass.
        if(Failures.IsEmpty())
        {
            FString CorridorReason;FAircraftAIHazard CorridorHazard;
            if(!IsRunwayCorridorClear(R,Reverse!=0,!bTakeoff,DepartureAlong,&CorridorReason,&CorridorHazard,TrackOffset))
            { Failures.Add(CorridorReason);if(Hazard && !Hazard->bValid)*Hazard=CorridorHazard; }
        }
        if(!Failures.IsEmpty())
        {
            Directions.Add(FString::Printf(TEXT("%s (heading=%.1fdeg): %s"),Reverse?TEXT("End->Start"):TEXT("Start->End"),D.Rotation().Yaw,*FString::Join(Failures,TEXT("; "))));
            continue;
        }
        const FVector TrackThreshold=Threshold+FVector(-D.Y,D.X,0)*TrackOffset;
        const float TrackWidth=R.WidthM-2*FMath::Abs(TrackOffset);
        float Cost=float(FVector::Dist2D(O.PositionM,TrackThreshold));
        if(!bTakeoff)
        {
            if(AircraftAI::CanCaptureFinal(O,TrackThreshold,D,TrackWidth,Settings))Cost=0;
            else
            {
                FVector Gate=TrackThreshold-D*Settings.FinalLengthM;
                Gate.Z=Threshold.Z+Settings.GroundDatumHeightM+(Settings.FinalLengthM+Settings.TouchdownDistanceM)*FMath::Tan(FMath::DegreesToRadians(Settings.GlideSlopeDegrees));
                FString Detail;TArray<FVector> Verified;FAircraftAIHazard RouteHazard;
                if(!FindArrivalRoute(O,Gate,D,Verified,Detail,RouteHazard))
                {Directions.Add(FString::Printf(TEXT("%s: %s"),Reverse?TEXT("End->Start"):TEXT("Start->End"),*Detail));if(Hazard && !Hazard->bValid)*Hazard=RouteHazard;continue;}
                Cost=0;for(int32 I=1;I<Verified.Num();++I)Cost+=FVector::Dist(Verified[I-1],Verified[I]);
            }
        }
        if(Cost<BestCost) { BestCost=Cost;bReverse=Reverse!=0;bFound=true; }
    }
    if(!bFound)Reason=FString::Printf(TEXT("%s: no feasible %s direction. %s%s"),*Runway,bTakeoff?TEXT("departure"):TEXT("landing"),
        *FString::Join(Directions,TEXT(" | ")),R.bBidirectional?TEXT(""):TEXT(" | End->Start is disabled (one-way runway)."));
    else if(Hazard)*Hazard={};
    return bFound;
}

FAircraftAICommandResult UAircraftAIController::TakeOff(FName Name)
{
    FAircraftAIObservation O;auto Result=Prepare(O,true);if(!Result.bAccepted)return Result;
    FString Reason;if(!ValidateRunways(Reason))return Reject(Reason);
    const auto* R=Runways.FindByPredicate([Name](const FAircraftAIRunway& Entry){return Entry.Name==Name;});
    if(!R)return Reject(FString::Printf(TEXT("Unknown runway '%s'; inspect Aircraft AI > Runways names."),*Name.ToString()));
    const int32 Engines=CachedFlightConfiguration->FlightConfiguration.Engines.Num();
    if(Engines<1 || Engines>AircraftInputLimits::MaxEngines)return Reject(TEXT("Takeoff requires a valid installed-engine configuration."));
    if(!Result.bPending && !O.bEngineTelemetryValid && (!bOwnsControl || bDefaultBehaviorActive))
    { Result.bPending=true;Result.Reason=TEXT("Takeoff queued until valid installed-engine telemetry arrives; no AI controls are being written."); }
    if(Result.bPending)
    {
        if(PendingTakeoffRunway.IsNone()){PendingTakeoffStartWorldSeconds=GetWorld()->GetTimeSeconds();bPendingTakeoffValidated=false;}
        PendingTakeoffRunway=Name;++MissionSerial;bCompletionSent=bFailureSent=false;
        LastCommandRejection.Reset();LastCommandHazard={};Status={};Status.Phase=EAircraftAIPhase::AwaitingTelemetry;Status.RunwayName=Name;Status.Reason=Result.Reason;
        CommitMission(EAircraftAIMissionKind::Takeoff,false);return Result;
    }
    if(!O.bEnginesRunning)return Reject(TEXT("Start all installed engines before takeoff; AI does not manage ignition or fuel."));
    FAircraftAIHazard Hazard;bool Reverse=false;if(!SelectRunway(*R,true,O,Reverse,Reason,&Hazard))return Reject(Reason,&Hazard);
    Acquire(EAircraftAIPhase::TakeoffRoll,O);
    float Along,Across;const FVector D=((Reverse?R->Start:R->End)-(Reverse?R->End:R->Start)).GetSafeNormal2D();
    AircraftAI::RunwayCoordinates(O.PositionM,(Reverse?R->End:R->Start)*0.01,D,Along,Across);
    ActivateRunway(*R,Reverse,Across);
    DepartureWorldAltitudeM=O.PositionM.Z-Settings.GroundDatumHeightM;bHasDepartureDatum=true;
    CruiseWorldAltitudeM=O.PositionM.Z+Settings.ClimbOutHeightM;
    CommitMission(EAircraftAIMissionKind::Takeoff,true);return Result;
}
FAircraftAICommandResult UAircraftAIController::FlyToLocation(FVector Location,float Speed)
{
    FAircraftAIObservation O;auto Result=Prepare(O);if(!Result.bAccepted)return Result;
    if(O.bGround)return Reject(TEXT("Take off before issuing an airborne navigation mission."));
    if(Location.ContainsNaN() || !FMath::IsFinite(Speed) || Speed<Settings.StallSpeedCAS*Settings.StallMargin || Speed>Settings.MaximumSpeedCAS)
        return Reject(TEXT("Navigation requires a finite world destination and an airspeed inside the configured envelope."));
    auto PreviousRoute=MoveTemp(Route);
    const FVector Destination=Location*0.01;
    if(!AircraftAI::ReachedLocation(O.PositionM,O.PositionM,Destination,Settings) && !BuildRoute(O,Destination))
    {Route=MoveTemp(PreviousRoute);return Reject(RouteFailureReason,&RouteFailureHazard);}
    auto InitialRoute=MoveTemp(Route);
    Acquire(EAircraftAIPhase::Navigate,O);Route=MoveTemp(InitialRoute);Status.TargetLocation=Location;Status.TargetSpeedCAS=Speed;
    HoldCenter=Destination;CruiseWorldAltitudeM=HoldCenter.Z;
    PreviousNavigationPositionM=O.PositionM;bHasNavigationSample=true;
    CommitMission(EAircraftAIMissionKind::FlyLocation,true);return Result;
}
FAircraftAICommandResult UAircraftAIController::PatrolAirspace(FAircraftAIAirspace Airspace)
{
    FAircraftAIObservation O;auto Result=Prepare(O);if(!Result.bAccepted)return Result;
    if(O.bGround)return Reject(TEXT("Take off before issuing patrol."));
    FString Reason;
    const float PatrolTAS=Settings.CruiseSpeedCAS*FMath::Max(O.TAS/FMath::Max(O.CAS,1.f),1.f);
    if(!AircraftAI::ValidateAirspace(Airspace,Settings,O,PatrolTAS,Reason))return Reject(Reason);
    Acquire(EAircraftAIPhase::Patrol,O);ActiveAirspace=Airspace;
    HoldCenter=Airspace.Center*0.01;HoldCenter.Z=(Airspace.MinimumWorldAltitudeM+Airspace.MaximumWorldAltitudeM)*0.5f;
    CruiseWorldAltitudeM=HoldCenter.Z;
    CommitMission(EAircraftAIMissionKind::Patrol,true);return Result;
}
FAircraftAICommandResult UAircraftAIController::LandAtRunway(FName Name)
{
    FAircraftAIObservation O;auto Result=Prepare(O);if(!Result.bAccepted)return Result;
    if(O.bGround)return Reject(TEXT("Aircraft is already grounded; taxi is outside the AI mission scope."));
    FString Reason;if(!ValidateRunways(Reason))return Reject(Reason);
    const auto* R=Runways.FindByPredicate([Name](const FAircraftAIRunway& Entry){return Entry.Name==Name;});
    if(!R)return Reject(FString::Printf(TEXT("Unknown runway '%s'; inspect Aircraft AI > Runways names."),*Name.ToString()));
    FAircraftAIHazard Hazard;bool Reverse=false;if(!SelectRunway(*R,false,O,Reverse,Reason,&Hazard))return Reject(Reason,&Hazard);
    const FVector Center=(Reverse?R->End:R->Start)*0.01;
    const FVector D=((Reverse?R->Start:R->End)-(Reverse?R->End:R->Start)).GetSafeNormal2D();
    const FVector T=Center+FVector(-D.Y,D.X,0)*Settings.LandingLateralOffsetM;
    FVector Gate=T-D*Settings.FinalLengthM;
    Gate.Z=T.Z+Settings.GroundDatumHeightM+(Settings.FinalLengthM+Settings.TouchdownDistanceM)*FMath::Tan(FMath::DegreesToRadians(Settings.GlideSlopeDegrees));
    auto PreviousRoute=MoveTemp(Route);
    const bool DirectFinal=AircraftAI::CanCaptureFinal(O,T,D,R->WidthM-2*FMath::Abs(Settings.LandingLateralOffsetM),Settings);
    if(!DirectFinal && !BuildArrivalRoute(O,Gate,D)){Route=MoveTemp(PreviousRoute);return Reject(RouteFailureReason,&RouteFailureHazard);}
    if(DirectFinal)Route.Reset();
    auto InitialRoute=MoveTemp(Route);
    Acquire(DirectFinal?EAircraftAIPhase::Final:EAircraftAIPhase::Arrival,O);Route=MoveTemp(InitialRoute);ActivateRunway(*R,Reverse,Settings.LandingLateralOffsetM);
    DepartureWorldAltitudeM=T.Z;bHasDepartureDatum=true;CommitMission(EAircraftAIMissionKind::Landing,true);return Result;
}
FAircraftAICommandResult UAircraftAIController::LandAtClosestRunway()
{
    FAircraftAIObservation O;auto Result=Prepare(O);if(!Result.bAccepted)return Result;
    FString Reason;if(!ValidateRunways(Reason))return Reject(Reason);
    struct FCandidate { FName Name;double Distance; };
    TArray<FCandidate> Ordered;TArray<FString> Rejections;FAircraftAIHazard FirstHazard;
    for(const auto& R:Runways)
    {
        bool Reverse=false;FAircraftAIHazard Hazard;
        if(!SelectRunway(R,false,O,Reverse,Reason,&Hazard))
        { Rejections.Add(Reason);if(!FirstHazard.bValid)FirstHazard=Hazard;continue; }
        const double Distance=FVector::DistSquared(O.PositionM*100,Reverse?R.End:R.Start);
        FCandidate Candidate;Candidate.Name=R.Name;Candidate.Distance=Distance;Ordered.Add(Candidate);
    }
    // Also test route feasibility, rather than choosing a close runway whose arrival cannot be reached.
    if(Ordered.IsEmpty())return Reject(TEXT("No suitable runway. ")+FString::Join(Rejections,TEXT(" | ")),&FirstHazard);
    Ordered.Sort([](const FCandidate& A,const FCandidate& B)
    {
        return A.Distance==B.Distance?A.Name.LexicalLess(B.Name):A.Distance<B.Distance;
    });
    for(const auto& R:Ordered)
    {
        auto Candidate=LandAtRunway(R.Name);if(Candidate.bAccepted)return Candidate;
        Rejections.Add(R.Name.ToString()+TEXT(": ")+Candidate.Reason);
        if(!FirstHazard.bValid)FirstHazard=LastCommandHazard;
    }
    return Reject(TEXT("No verified arrival. ")+FString::Join(Rejections,TEXT(" | ")),&FirstHazard);
}
FAircraftAICommandResult UAircraftAIController::GoAround()
{
    FAircraftAIObservation O;auto Result=Prepare(O);if(!Result.bAccepted)return Result;
    if(!bOwnsControl || (Status.Phase!=EAircraftAIPhase::Arrival && Status.Phase!=EAircraftAIPhase::Final && Status.Phase!=EAircraftAIPhase::Flare))
        return Reject(TEXT("GoAround requires an active airborne landing approach."));
    if(O.bGround)return Reject(TEXT("GoAround is not permitted after ground contact; finish the rollout."));
    LandingCorrectionSeconds=0;Status.bLandingCorrection=false;
    SetPhase(EAircraftAIPhase::GoAround);bResumeLanding=true;
    CruiseWorldAltitudeM=FMath::Max(float(O.PositionM.Z),float(RunwayThreshold.Z))+Settings.ClimbOutHeightM;
    Status.Reason=TEXT("Commanded go-around.");return Result;
}

void UAircraftAIController::UpdateMission(const FAircraftAIObservation& O,float Dt,FAircraftAIGuidance& G)
{
    const uint32 UpdateSerial=MissionSerial;
    const auto Phase=Status.Phase;
    const bool RunwayMission=Phase==EAircraftAIPhase::TakeoffRoll || Phase==EAircraftAIPhase::Rotate || Phase==EAircraftAIPhase::ClimbOut ||
        Phase==EAircraftAIPhase::Arrival || Phase==EAircraftAIPhase::Final || Phase==EAircraftAIPhase::Flare || Phase==EAircraftAIPhase::Rollout ||
        Phase==EAircraftAIPhase::GoAround || Phase==EAircraftAIPhase::RejectedTakeoff || Phase==EAircraftAIPhase::Stopped;
    const float Length=FVector::Dist2D(ActiveRunway.Start,ActiveRunway.End)*0.01;
    float Along=0,Across=0;
    AircraftAI::RunwayCoordinates(O.PositionM,RunwayThreshold,RunwayDirection,Along,Across);
    const FVector TrackShift=FVector(-RunwayDirection.Y,RunwayDirection.X,0)*ActiveRunwayOffsetM;
    const FVector TrackThreshold=RunwayThreshold+TrackShift;
    const FVector End=(Status.bReverseRunway?ActiveRunway.Start:ActiveRunway.End)*0.01+TrackShift;
    const float SurfaceZ=FMath::Lerp(float(RunwayThreshold.Z),float(End.Z),FMath::Clamp(Along/FMath::Max(Length,1.f),0.f,1.f));
    const float Height=float(O.PositionM.Z)-SurfaceZ-Settings.GroundDatumHeightM;
    Status.bRunwayGuidance=RunwayMission;Status.RunwaySurfaceWorldAltitudeM=SurfaceZ;
    Status.HeightAboveRunwayM=Height;Status.AlongRunwayM=Along;Status.CrossTrackM=Across;
    const float FlareSink=Phase==EAircraftAIPhase::Flare?FlareInitialSinkMps:FMath::Max(Settings.TouchdownSinkMps,float(-O.VelocityMps.Z));
    Status.FlareEntryHeightM=AircraftAI::FlareEntryHeightM(O.GroundSpeed,Settings,FlareSink);
    Status.DesiredHeightAboveRunwayM=0;
    G.SpeedCAS=Settings.CruiseSpeedCAS;G.TargetM=O.PositionM;
    if(RunwayMission)
    {
        const FVector Forward=O.Orientation.GetForwardVector().GetSafeNormal2D();
        const float HeadingError=FMath::Atan2(Forward.X*RunwayDirection.Y-Forward.Y*RunwayDirection.X,FVector::DotProduct(Forward,RunwayDirection));
        G.Steering=FMath::Clamp(HeadingError*Settings.SteeringHeadingKp-(Across-ActiveRunwayOffsetM)*Settings.SteeringCrossTrackKp-
            float(O.RatesFRD.Z)*Settings.SteeringYawDamping,-1.f,1.f);
    }
    if(Phase==EAircraftAIPhase::TakeoffRoll || Phase==EAircraftAIPhase::Rotate)
    {
        G.TargetM=End+FVector(0,0,Settings.GroundDatumHeightM);G.SpeedCAS=Settings.ClimbSpeedCAS;
        G.bGroundTrack=O.bGround;G.bGearDown=true;G.Flap=Settings.TakeoffFlap;G.ThrottleOverride=1;G.bMatchThrottleOnRelease=true;
        G.Afterburner=Settings.bUseAfterburnerOnDeparture?1.f:0.f;
        if(Phase==EAircraftAIPhase::TakeoffRoll && O.CAS>=Settings.RotationSpeedCAS)
        {
            DirectIntegral.Y=RateIntegral.Y=0;
            SetPhase(EAircraftAIPhase::Rotate);
        }
        G.bForcePitch=Status.Phase==EAircraftAIPhase::Rotate;
        // Gear owns resting pitch during the roll. Do not integrate attitude error against its constrained equilibrium.
        G.PitchDegrees=G.bForcePitch?Settings.RotationPitchDegrees:O.PitchDegrees;
        // Three time constants capture about 95% of the attitude target within the authored rotation travel time.
        G.PitchResponseSeconds=Settings.RotationTimeSeconds/3.f;
        G.ClimbMps=G.bForcePitch?FMath::Clamp(float(O.WindMps.Z)+O.TAS*FMath::Sin(FMath::DegreesToRadians(G.PitchDegrees-O.AoADegrees)),-Settings.MaximumClimbMps,Settings.MaximumClimbMps):0.f;
        TArray<FString> Problems;
        const float LateralLimit=ActiveRunway.WidthM*0.5f-Settings.BodyHalfExtentM.Y-Settings.CollisionMarginM;
        if(FMath::Abs(Across)>LateralLimit)Problems.Add(FString::Printf(TEXT("cross_track=%.1fm allowed=+/-%.1fm"),Across,LateralLimit));
        if(!O.bEnginesRunning)Problems.Add(TEXT("one or more installed engines are not running"));
        if(!O.bGearUsable)Problems.Add(TEXT("landing gear, steering or wheel brakes unavailable"));
        const bool Unsafe=!Problems.IsEmpty();
        if(Unsafe)
        {
            const float Stop=AircraftAI::StopDistance(O.GroundSpeed,Settings);
            const FString Detail=FString::Printf(TEXT("runway=%s remaining=%.1fm required_stop=%.1fm ground_speed=%.1fm/s: %s"),
                *ActiveRunway.Name.ToString(),Length-Along,Stop,O.GroundSpeed,*FString::Join(Problems,TEXT("; ")));
            if(O.bGround && Length-Along>=Stop)
            {
                SetPhase(EAircraftAIPhase::RejectedTakeoff);G.ThrottleOverride=0;G.Brake=1;
                G.PitchDegrees=0;
                Status.Reason=Status.MissionReason=TEXT("Rejected takeoff: ")+Detail;Warn(Status.Reason);
            }
            else
            {
                if(O.bGround){G.ThrottleOverride=0;G.Brake=1;G.PitchDegrees=0;}
                Status.MissionReason=TEXT("Unsafe departure beyond verified stopping distance; best available recovery. ")+Detail;Fail(Status.MissionReason);
                if(MissionSerial!=UpdateSerial)return; // A failure callback can release or replace this mission.
            }
        }
        if(!O.bGround && AirborneSeconds>=Settings.RotationTimeSeconds)
        { SetPhase(EAircraftAIPhase::ClimbOut);G.bForcePitch=false;G.ClimbMps=Settings.MaximumClimbMps; }
    }
    else if(Phase==EAircraftAIPhase::ClimbOut || Phase==EAircraftAIPhase::GoAround)
    {
        FVector Target=O.PositionM+RunwayDirection*FMath::Max(O.TAS*Settings.PredictionSeconds,Settings.FinalLengthM);
        Target.Z=CruiseWorldAltitudeM;G=AircraftAI::GuideTo(O,Target,Settings.ClimbSpeedCAS,Settings);
        // Departure/go-around height is a minimum acquisition gate. Overshoot while accelerating
        // calls for leveling, not a commanded descent back toward the runway.
        G.ClimbMps=FMath::Max(0.f,G.ClimbMps);
        G.Afterburner=Settings.bUseAfterburnerOnDeparture?1.f:0.f;
        // Reheat is departure power, not a reason to accelerate through the gear operating gate.
        G.ThrottleOverride=O.CAS<Settings.ClimbSpeedCAS?1.f:-1.f;G.bMatchThrottleOnRelease=true;
        G.Afterburner=Settings.bUseAfterburnerOnDeparture && O.CAS<Settings.ClimbSpeedCAS?1.f:0.f;
        G.Flap=O.CAS>=Settings.RetractionSpeedCAS?0.f:Settings.TakeoffFlap;
        // Retraction is gated centrally and the up lever remains latched. Descending below
        // the takeoff threshold must not repeatedly extend/retract gear during recovery.
        G.bGearDown=O.bGround;
        if(O.bGround && Phase==EAircraftAIPhase::GoAround)
        { SetPhase(EAircraftAIPhase::Rollout);G.ThrottleOverride=0;G.Brake=1;G.bGearDown=true; }
        else if(!O.bGround && O.VelocityMps.Z>=0 && !O.bStalled &&
            O.AoADegrees<=AircraftAI::MaximumAoADegrees(O) && FMath::Abs(O.BankDegrees)<=Settings.AlignmentToleranceDegrees &&
            O.PositionM.Z>=CruiseWorldAltitudeM-Settings.FlareHeightM &&
            O.CAS>=FMath::Max(Settings.ClimbSpeedCAS*0.95f,Settings.StallSpeedCAS*Settings.StallMargin))
        {
            if(bResumeLanding)
            {
                SetPhase(EAircraftAIPhase::Arrival);bResumeLanding=false;
            }
            else
            {
                SetPhase(EAircraftAIPhase::Hold);
                const float Radius=AircraftAI::TurnRadius(O.TAS,O.Gravity,AircraftAI::FeasibleBank(Settings,O));
                const FVector Right=O.Orientation.GetRightVector().GetSafeNormal2D();
                HoldCenter=O.PositionM+Right*Radius;HoldCenter.Z=CruiseWorldAltitudeM;Complete();
            }
        }
    }
    else if(Phase==EAircraftAIPhase::RejectedTakeoff || Phase==EAircraftAIPhase::Rollout || Phase==EAircraftAIPhase::Stopped)
    {
        G.TargetM=TrackThreshold+RunwayDirection*Length;G.bGroundTrack=true;G.bGearDown=true;
        G.ThrottleOverride=0;G.SpeedCAS=0;G.bForcePitch=true;G.PitchDegrees=0;G.Flap=Settings.LandingFlap;
        const float Required=FMath::Square(O.GroundSpeed)/(2*FMath::Max(Length-Along-Settings.RunwayEndMarginM,1.f));
        G.Airbrake=O.GroundSpeed>Settings.StoppedSpeedMps?1.f:0.f;
        const float Blend=FMath::Clamp(1.f-O.GroundSpeed/Settings.WheelBrakeTransitionMps,0.f,1.f);
        // Once supporting wheels are observed, use the available wheel brakes. The native gear
        // owns tire traction/torque limits; low commanded fractions at high speed underused that authority.
        G.Brake=O.bWheelSupport?1.f:FMath::Max(Blend,FMath::Clamp(Required/Settings.BrakingDecelerationMps2,0.f,1.f));
        if(Phase==EAircraftAIPhase::RejectedTakeoff)G.Brake=1;
        StoppedSeconds=O.bGround && O.GroundSpeed<=Settings.StoppedSpeedMps?StoppedSeconds+Dt:0;
        if(StoppedSeconds>=1 || Phase==EAircraftAIPhase::Stopped)
        {
            G.bParking=true;G.Brake=0;G.Steering=0;
            if(Phase!=EAircraftAIPhase::Stopped)
            {
                SetPhase(EAircraftAIPhase::Stopped);
                if(Phase==EAircraftAIPhase::RejectedTakeoff)Fail(TEXT("Rejected takeoff completed; aircraft stopped."));
                else if(Along<0 || Along>=Length || FMath::Abs(Across)>=ActiveRunway.WidthM*.5f)
                {
                    Status.MissionReason=FString::Printf(TEXT("Landing stopped outside runway '%s': along=%.3fm length=%.3fm cross=%.3fm half_width=%.3fm. Check measured aircraft stopping performance and approach calibration."),
                        *ActiveRunway.Name.ToString(),Along,Length,Across,ActiveRunway.WidthM*.5f);
                    CancelMission();Fail(Status.MissionReason); // Hold normal parking controls; never report an overrun as Completed.
                }
                else Complete();
            }
        }
        if(!O.bGround && Phase==EAircraftAIPhase::Rollout)
        { G.bGroundTrack=false;G.Brake=0;G.Airbrake=0;G.bForcePitch=true;G.PitchDegrees=0; }
    }
    else if(Phase==EAircraftAIPhase::Arrival || Phase==EAircraftAIPhase::Final || Phase==EAircraftAIPhase::Flare)
    {
        FVector Gate=TrackThreshold-RunwayDirection*Settings.FinalLengthM;
        const float Slope=FMath::Tan(FMath::DegreesToRadians(Settings.GlideSlopeDegrees));
        Gate.Z=RunwayThreshold.Z+Settings.GroundDatumHeightM+(Settings.FinalLengthM+Settings.TouchdownDistanceM)*Slope;
        if(O.bGround)
        { SetPhase(EAircraftAIPhase::Rollout);G.bGearDown=true;G.bGroundTrack=true;G.ThrottleOverride=0;G.Brake=1;return; }
        G.SpeedCAS=Settings.ApproachSpeedCAS;
        G.bGearDown=!O.bGearRetracted || Height<=Settings.LandingGearExtensionHeightM;
        G.Flap=Settings.LandingFlap;
        if(Phase==EAircraftAIPhase::Flare)G.FlareEntrySinkMps=FlareInitialSinkMps;
        if(Phase==EAircraftAIPhase::Arrival && AircraftAI::CanCaptureFinal(O,TrackThreshold,RunwayDirection,ActiveRunway.WidthM-2*FMath::Abs(ActiveRunwayOffsetM),Settings))
            SetPhase(EAircraftAIPhase::Final);
        if(Status.Phase==EAircraftAIPhase::Arrival)
        {
            if(Route.IsEmpty() && EscapeSeconds>0)
            {G.BankDegrees=EscapeBank;G.ClimbMps=EscapeClimb;G.ThrottleOverride=1;return;}
            if(Route.IsEmpty() && !BuildArrivalRoute(O,Gate,RunwayDirection))
            {
                G.BankDegrees=0;G.ClimbMps=FMath::Max(0.f,float(O.VelocityMps.Z));G.ThrottleOverride=1;
                Status.MissionReason=RouteFailureReason;Status.MissionHazard=RouteFailureHazard;return;
            }
            const float Lookahead=FMath::Max(O.TAS*Settings.BankResponseSeconds,1.f);
            const FVector Target=AircraftAI::RouteTarget(O.PositionM,Route,FMath::Max(O.TAS*Settings.GuidanceResponseSeconds,Lookahead));
            auto Flight=AircraftAI::GuideTo(O,Target,Settings.ApproachSpeedCAS,Settings);
            G.BankDegrees=Flight.BankDegrees;G.ClimbMps=Flight.ClimbMps;G.TargetM=Target;
            // Never chase an exhausted gate backwards. An unsuccessful capture becomes an explicit
            // go-around, rather than an unreported orbit around the terminal waypoint.
            if(FVector::DotProduct(O.PositionM-Gate,RunwayDirection)>0 && Route.Num()<=2)
            {
                SetPhase(EAircraftAIPhase::GoAround);bResumeLanding=true;CruiseWorldAltitudeM=O.PositionM.Z+Settings.ClimbOutHeightM;
                G.BankDegrees=0;G.ClimbMps=Settings.MaximumClimbMps;G.ThrottleOverride=1;
                G.Afterburner=Settings.bUseAfterburnerOnDeparture?1.f:0.f;
                Status.Reason=Status.MissionReason=TEXT("Arrival passed the final capture corridor without a reachable stabilized intercept; go-around.");Warn(Status.Reason);
            }
        }
        else
        {
            const float Lookahead=FMath::Max(O.TAS*Settings.GuidanceResponseSeconds,AircraftAI::WingspanM(O));
            FVector Target=TrackThreshold+RunwayDirection*(Along+Lookahead);
            const float DesiredHeight=FMath::Max(0.f,(Settings.TouchdownDistanceM-Along)*Slope);
            Status.DesiredHeightAboveRunwayM=DesiredHeight;
            Target.Z=SurfaceZ+Settings.GroundDatumHeightM+DesiredHeight;
            auto Flight=AircraftAI::GuideTo(O,Target,Settings.ApproachSpeedCAS,Settings);
            G.BankDegrees=Flight.BankDegrees;G.TargetM=Target;
            G.ClimbMps=AircraftAI::LandingClimbMps(O.GroundSpeed,Height,Along,Settings,FlareSink);
            const float Align=FVector::DotProduct(O.VelocityMps.GetSafeNormal2D(),RunwayDirection);
            TArray<FString> Problems;
            if(FMath::Abs(Across)>ActiveRunway.WidthM*0.5f-Settings.BodyHalfExtentM.Y)
                Problems.Add(FString::Printf(TEXT("cross_track=%.1fm allowed=+/-%.1fm"),Across,ActiveRunway.WidthM*0.5f-Settings.BodyHalfExtentM.Y));
            const float Heading=FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Align,-1.f,1.f)));
            if(Align<FMath::Cos(FMath::DegreesToRadians(Settings.AlignmentToleranceDegrees)))
                Problems.Add(FString::Printf(TEXT("track_error=%.1fdeg limit=%.1fdeg"),Heading,Settings.AlignmentToleranceDegrees));
            if(O.CAS<Settings.StallSpeedCAS*Settings.StallMargin || O.CAS>Settings.ApproachSpeedCAS*(1+Settings.ApproachSpeedToleranceFraction))
                Problems.Add(FString::Printf(TEXT("CAS=%.1fm/s allowed=[%.1f,%.1f]m/s"),O.CAS,Settings.StallSpeedCAS*Settings.StallMargin,Settings.ApproachSpeedCAS*(1+Settings.ApproachSpeedToleranceFraction)));
            if(O.VelocityMps.Z<-Settings.MaximumFinalSinkMps)
                Problems.Add(FString::Printf(TEXT("sink=%.1fm/s limit=%.1fm/s"),-O.VelocityMps.Z,Settings.MaximumFinalSinkMps));
            if(GearDownSeconds<Settings.GearExtensionSeconds)
                Problems.Add(FString::Printf(TEXT("gear_down_time=%.2fs required=%.2fs"),GearDownSeconds,Settings.GearExtensionSeconds));
            if(!O.bGearUsable)Problems.Add(TEXT("landing gear, steering or wheel brakes unavailable"));
            const float Stop=AircraftAI::StopDistance(O.GroundSpeed,Settings);
            if(Length-Along<Stop)Problems.Add(FString::Printf(TEXT("remaining=%.1fm required_stop=%.1fm"),Length-Along,Stop));
            if(Along>Settings.TouchdownDistanceM+Settings.TouchdownZoneLengthM)
                Problems.Add(FString::Printf(TEXT("along=%.1fm beyond touchdown_zone_end=%.1fm"),Along,Settings.TouchdownDistanceM+Settings.TouchdownZoneLengthM));
            const bool Unstable=Height<Settings.StabilizationHeightM && !Problems.IsEmpty();
            FString CorridorReason;FAircraftAIHazard CorridorHazard;
            const bool Obstructed=!Unstable && PlanningElapsed>=Settings.PlanningPeriodSeconds &&
                !IsRunwayCorridorClear(ActiveRunway,Status.bReverseRunway,true,Along,&CorridorReason,&CorridorHazard,ActiveRunwayOffsetM);
            if(Unstable || Obstructed)
            {
                SetPhase(EAircraftAIPhase::GoAround);bResumeLanding=true;CruiseWorldAltitudeM=O.PositionM.Z+Settings.ClimbOutHeightM;
                G.BankDegrees=0;G.ClimbMps=Settings.MaximumClimbMps;G.ThrottleOverride=1;G.Airbrake=0;
                G.Afterburner=Settings.bUseAfterburnerOnDeparture?1.f:0.f;
                Status.Reason=Status.MissionReason=FString::Printf(TEXT("Automatic go-around runway=%s height=%.1fm: %s"),
                    *ActiveRunway.Name.ToString(),Height,Unstable?*FString::Join(Problems,TEXT("; ")):*CorridorReason);
                Status.MissionHazard=Obstructed?CorridorHazard:FAircraftAIHazard{};
                if(Obstructed)Status.Hazard=CorridorHazard;Warn(Status.Reason);
            }
            else if(Height<=Status.FlareEntryHeightM)
            {
                if(Phase!=EAircraftAIPhase::Flare){FlareInitialSinkMps=FlareSink;SetPhase(EAircraftAIPhase::Flare);}
                G.FlareEntrySinkMps=FlareInitialSinkMps;
                const float Blend=FMath::Clamp(Height/Status.FlareEntryHeightM,0.f,1.f);
                G.ClimbMps=AircraftAI::LandingClimbMps(O.GroundSpeed,Height,Along,Settings,FlareSink);
                G.ThrottleOverride=Settings.FlareThrottle*Blend;
            }
        }
    }
    else
    {
        FVector Target=HoldCenter;
        // Status reports the most recently dispatched (possibly recovery) command. It is
        // not storage for the mission's requested speed or destination.
        float Speed=ActiveMission.Kind==EAircraftAIMissionKind::FlyLocation?ActiveMission.Speed:
            (ActiveMission.Kind==EAircraftAIMissionKind::Takeoff?Settings.ClimbSpeedCAS:Settings.CruiseSpeedCAS);
        if(Phase==EAircraftAIPhase::Navigate)
        {
            const FVector Previous=bHasNavigationSample?PreviousNavigationPositionM:O.PositionM;
            const bool Reached=O.bFresh && !O.bGround && AircraftAI::ReachedLocation(Previous,O.PositionM,HoldCenter,Settings);
            PreviousNavigationPositionM=O.PositionM;bHasNavigationSample=O.bFresh && !O.bGround;
            if(Reached){SetPhase(EAircraftAIPhase::Hold);Complete();}
            else
            {
                // Safety resets PlanningElapsed after each bounded replan. A failed route
                // cannot launch a full route-tree search on every frame.
                if(Route.IsEmpty() && PlanningElapsed>=Settings.PlanningPeriodSeconds)BuildRoute(O,HoldCenter);
                if(Route.IsEmpty())
                {
                    G.TargetM=HoldCenter;G.SpeedCAS=Speed;G.BankDegrees=0;
                    G.ClimbMps=FMath::Max(0.f,float(O.VelocityMps.Z));G.ThrottleOverride=1;
                    Status.MissionReason=RouteFailureReason;Status.MissionHazard=RouteFailureHazard;return;
                }
                Target=AircraftAI::RouteTarget(O.PositionM,Route,FMath::Max(O.TAS*Settings.GuidanceResponseSeconds,1.f));
            }
        }
        if(Status.Phase==EAircraftAIPhase::Hold || Phase==EAircraftAIPhase::Patrol)
        {
            Speed=Phase==EAircraftAIPhase::Patrol?Settings.CruiseSpeedCAS:Speed;
            const float MinimumRadius=AircraftAI::TurnRadius(O.TAS,O.Gravity,AircraftAI::FeasibleBank(Settings,O));
            float Radius=MinimumRadius*1.25f;
            if(Phase==EAircraftAIPhase::Patrol)
            {
                Radius=ActiveAirspace.HalfSizeM.GetMin()-AircraftAI::WingspanM(O)-Settings.CollisionMarginM-O.TAS*Settings.GuidanceResponseSeconds;
                Status.bOutsidePatrolBox=!AircraftAI::InsideAirspace(O.PositionM,ActiveAirspace);
            }
            const FVector Radial=(O.PositionM-HoldCenter).GetSafeNormal2D();
            const FVector SafeRadial=Radial.IsNearlyZero()?FVector::ForwardVector:Radial;
            const float LookaheadAngle=FMath::Min(O.TAS*Settings.GuidanceResponseSeconds/FMath::Max(Radius,1.f),0.6f);
            Target=HoldCenter+SafeRadial.RotateAngleAxis(FMath::RadiansToDegrees(LookaheadAngle),FVector::UpVector)*Radius;
            Target.Z=CruiseWorldAltitudeM;
            if(Status.bOutsidePatrolBox && FVector::Dist2D(O.PositionM,HoldCenter)>Radius*2)Target=HoldCenter;
        }
        G=AircraftAI::GuideTo(O,Target,Speed,Settings);G.Flap=0;
    }
    if(Status.Phase==EAircraftAIPhase::Formation)UpdateFormation(O,G,Dt);
    if(MissionSerial==UpdateSerial)Status.TargetLocation=G.TargetM*100;
}

void UAircraftAIController::QueueMissionEvent(EAIMissionState State)
{
    if(ActiveMission.Kind==EAircraftAIMissionKind::None)return;
    auto Event=ActiveMission;Event.State=State;Event.Phase=State==EAIMissionState::Canceled?ActiveMission.Phase:Status.Phase;
    if(State==EAIMissionState::Updated)
    {
        // Coalesce progress within a tick, preserving Requested/Started/Canceled ordering.
        for(auto& Pending:MissionNotifications)
            if(Pending.Id==Event.Id && Pending.State==State){Pending=Event;return;}
    }
    MissionNotifications.Add(Event);
}
void UAircraftAIController::CancelMission()
{
    if(!bMissionCompleted)QueueMissionEvent(EAIMissionState::Canceled);
    if(ActiveMission.Kind==EAircraftAIMissionKind::Formation)ClearFormation();
    ActiveMission={};bMissionStarted=bMissionCompleted=false;Status.MissionId=0;
}
void UAircraftAIController::CommitMission(EAircraftAIMissionKind Kind,bool bStarted,AActor* FormationTarget,float MinimumRangeM,float MaximumRangeM)
{
    const bool Same=ActiveMission.Kind==Kind && ActiveMission.Id!=0 && !bMissionCompleted;
    if(!Same){CancelMission();ActiveMission.Kind=Kind;ActiveMission.Id=++NextMissionId;}
    ActiveMission.Phase=Status.Phase;ActiveMission.Runway=Status.RunwayName;ActiveMission.Airspace=ActiveAirspace;
    ActiveMission.Location=HoldCenter*100;ActiveMission.Speed=Status.TargetSpeedCAS;
    if(Kind==EAircraftAIMissionKind::Formation)
    {ActiveMission.FormationTarget=FormationTarget;ActiveMission.FormationMinimumRangeM=MinimumRangeM;ActiveMission.FormationMaximumRangeM=MaximumRangeM;}
    Status.MissionId=ActiveMission.Id;
    if(!Same)QueueMissionEvent(EAIMissionState::Requested);
    if(bStarted && !bMissionStarted){bMissionStarted=true;QueueMissionEvent(EAIMissionState::Started);}
    else if(Same)QueueMissionEvent(EAIMissionState::Updated);
    PublishedMissionPhase=Status.Phase;PublishedMissionSafety=Status.Safety;
    bPublishedLandingCorrection=Status.bLandingCorrection;bPublishedMissionSuspended=Status.bMissionSuspended;
}
void UAircraftAIController::PublishMissionUpdate()
{
    if(ActiveMission.Id==0)return;
    ActiveMission.Phase=Status.Phase;
    if(bMissionCompleted)return;
    if(PublishedMissionPhase!=Status.Phase || PublishedMissionSafety!=Status.Safety ||
        bPublishedLandingCorrection!=Status.bLandingCorrection || bPublishedMissionSuspended!=Status.bMissionSuspended)
        QueueMissionEvent(EAIMissionState::Updated);
    PublishedMissionPhase=Status.Phase;PublishedMissionSafety=Status.Safety;
    bPublishedLandingCorrection=Status.bLandingCorrection;bPublishedMissionSuspended=Status.bMissionSuspended;
}
void UAircraftAIController::FlushMissionEvents()
{
    if(bPublishingMissionEvents)return;
    bPublishingMissionEvents=true;
    // Callback-issued commands enqueue for the next flush, never recursively publish new missions.
    auto Batch=MoveTemp(MissionNotifications);MissionNotifications.Reset();
    for(const auto& Event:Batch)
    {
        if((Event.State==EAIMissionState::Started || Event.State==EAIMissionState::Updated) && Event.Id!=ActiveMission.Id)continue;
#if WITH_DEV_AUTOMATION_TESTS
        if(MissionEventObserver)MissionEventObserver(Event);
#endif
        switch(Event.Kind)
        {
        case EAircraftAIMissionKind::Landing:OnLandingMission.Broadcast(Event.State,Event.Id,Event.Phase,Event.Runway);break;
        case EAircraftAIMissionKind::Takeoff:OnTakeOffMission.Broadcast(Event.State,Event.Id,Event.Phase,Event.Runway);break;
        case EAircraftAIMissionKind::Patrol:OnPatrolMission.Broadcast(Event.State,Event.Id,Event.Phase,Event.Airspace);break;
        case EAircraftAIMissionKind::FlyLocation:OnFlyLocationMission.Broadcast(Event.State,Event.Id,Event.Phase,Event.Location,Event.Speed);break;
        case EAircraftAIMissionKind::Formation:OnFormationMission.Broadcast(Event.State,Event.Id,Event.Phase,Event.FormationTarget.Get(),Event.FormationMinimumRangeM,Event.FormationMaximumRangeM);break;
        default:break;
        }
    }
    bPublishingMissionEvents=false;
}
