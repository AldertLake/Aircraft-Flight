// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAIController.h"
#include "Addons/AircraftAIGuidance.h"
#include "Aircraft/AircraftComponent.h"
#include "Components/PrimitiveComponent.h"
#include "Engine/World.h"
#include "CollisionQueryParams.h"
#include "Engine/OverlapResult.h"

namespace
{
struct FMovingObstacle
{
    FVector CenterM, VelocityMps, ExtentM;
    UPrimitiveComponent* Component=nullptr; // Game-thread local; never retained across sensing passes.
};
struct FPathScore
{
    float ClearSeconds=0,MinimumSeparation=MAX_flt;
    bool bClear=false;
    FString Reason;
    FAircraftAIHazard Hazard;
    int32 RelevantMoving=0;
    FString SupportDecision;
    FAircraftAILandingPrediction Landing;
};
FAircraftAIHazard HitHazard(const TCHAR* Check,const FHitResult& Hit,const FVector& OriginM,float Time=-1.f)
{
    FAircraftAIHazard H;H.bValid=true;H.Check=Check;
    H.ActorLabel=Hit.GetActor()?Hit.GetActor()->GetActorNameOrLabel():TEXT("<none>");
    H.ActorPath=GetPathNameSafe(Hit.GetActor());H.ComponentPath=GetPathNameSafe(Hit.GetComponent());
    H.WorldLocation=Hit.ImpactPoint;H.DistanceM=FVector::Dist(OriginM,Hit.ImpactPoint*0.01);
    H.PredictionSeconds=Time;H.bInitialOverlap=Hit.bStartPenetrating;return H;
}
FString DescribeHazard(const FAircraftAIHazard& H,ECollisionChannel Channel)
{
    return FString::Printf(TEXT("%s: label='%s' actor=%s component=%s world_cm=(%s) distance=%.1fm prediction=%.2fs separation=%.2fm initial_overlap=%d channel=%s support=%s"),
        *H.Check,*H.ActorLabel,*H.ActorPath,*H.ComponentPath,*H.WorldLocation.ToCompactString(),H.DistanceM,H.PredictionSeconds,H.SeparationM,
        H.bInitialOverlap,*UEnum::GetValueAsString(Channel),*H.RunwaySupportDecision);
}
FCollisionQueryParams QueryParams(const AActor* Owner)
{
    FCollisionQueryParams P(SCENE_QUERY_STAT(AircraftAI),false,Owner);
    P.bFindInitialOverlaps=true;return P;
}
FVector ObstacleVelocity(const UPrimitiveComponent& C)
{
    return (C.IsSimulatingPhysics()?C.GetPhysicsLinearVelocity():C.GetComponentVelocity())*0.01;
}
bool IsDynamicChannel(const UPrimitiveComponent& C,const FAircraftAISettings& S)
{ return S.DynamicObstacleObjectChannels.Contains(C.GetCollisionObjectType()); }
FCollisionObjectQueryParams DynamicChannels(const FAircraftAISettings& S)
{
    FCollisionObjectQueryParams P;
    for(const auto Channel:S.DynamicObstacleObjectChannels)P.AddObjectTypesToQuery(Channel);
    return P;
}
struct FBodyQueryBox { FQuat Orientation;FVector HalfExtent; };
FBodyQueryBox BodyQueryBox(const FQuat& BodyRotation,const FAircraftAISettings& S,const FVector& Expansion,bool ContactAware)
{
    FBodyQueryBox Box{BodyRotation,S.BodyHalfExtentM};
    if(ContactAware)
    {
        // Local X/Y inflation also grows downward on a pitched/rolled aircraft. This upright bound
        // contains the entire rotated body while preserving its true vertical corner extent.
        Box.Orientation=FRotator(0,BodyRotation.Rotator().Yaw,0).Quaternion();
        const FQuat Relative=Box.Orientation.Inverse()*BodyRotation;
        Box.HalfExtent=Relative.GetForwardVector().GetAbs()*S.BodyHalfExtentM.X+
            Relative.GetRightVector().GetAbs()*S.BodyHalfExtentM.Y+Relative.GetUpVector().GetAbs()*S.BodyHalfExtentM.Z;
    }
    Box.HalfExtent+=Expansion;return Box;
}
bool SweepBody(UWorld* World,const AActor* Owner,ECollisionChannel Channel,const FVector& A,const FVector& B,
    const FQuat& Orientation,const FAircraftAISettings& S,float Expansion,bool bRunway,FHitResult& Hit,
    const FCollisionQueryParams* Params=nullptr,const FAircraftAIRunwayPrediction* Runway=nullptr,
    FBodyQueryBox* UsedBox=nullptr,FVector* UsedOffsetM=nullptr,FString* SupportDecision=nullptr)
{
    const FVector Margin(Expansion,Expansion,bRunway?0.f:Expansion);
    const auto Box=BodyQueryBox(Orientation,S,Margin,bRunway);
    const FVector Offset=Orientation.RotateVector(S.BodyCenterOffsetM);
    if(UsedBox)*UsedBox=Box;if(UsedOffsetM)*UsedOffsetM=Offset;
    const auto DefaultParams=QueryParams(Owner);
    const auto Sweep=[&](const FVector& CenterA,const FVector& CenterB,const FQuat& Rotation,const FVector& Extent,FHitResult& Result)
    {
        if(Params)
            return World->SweepSingleByChannel(Result,CenterA*100,CenterB*100,Rotation,Channel,
                FCollisionShape::MakeBox(Extent*100),*Params);
        // Spatial route/runway checks have no arrival times. They check fixed geometry; moving
        // traffic belongs to timed local prediction, never to a present-time runway reservation.
        // Overlap response collects every hit without a first blocking hit truncating discovery.
        TArray<FHitResult> Hits,DynamicHits;
        World->SweepMultiByChannel(Hits,CenterA*100,CenterB*100,Rotation,Channel,
            FCollisionShape::MakeBox(Extent*100),DefaultParams,FCollisionResponseParams(ECR_Overlap));
        const auto Objects=DynamicChannels(S);
        if(Objects.IsValid())World->SweepMultiByObjectType(DynamicHits,CenterA*100,CenterB*100,Rotation,Objects,
            FCollisionShape::MakeBox(Extent*100),DefaultParams);
        Hits.Append(DynamicHits);
        bool Found=false;
        for(auto& H:Hits)
        {
            const auto* C=H.GetComponent();if(!IsValid(C))continue;
            if(C->GetCollisionResponseToChannel(Channel)!=ECR_Block && !IsDynamicChannel(*C,S))continue;
            const FVector Velocity=ObstacleVelocity(*C);
            if(!Velocity.ContainsNaN() && !Velocity.IsNearlyZero())continue;
            if(!Found || H.Time<Result.Time){Result=H;Result.bBlockingHit=true;Found=true;}
        }
        return Found;
    };
    // Support intent defines query geometry BEFORE any collision result. Never infer it from
    // an arbitrary box impact point/normal or exact agreement with an authored resting root height.
    if(!bRunway || !Runway || Runway->WidthM<=0 || FVector::Dist2D(Runway->ThresholdM,Runway->EndM)<1)
    {
        if(SupportDecision)*SupportDecision=TEXT("full_body:no_authorized_runway_support");
        return Sweep(A+Offset,B+Offset,Box.Orientation,Box.HalfExtent,Hit);
    }
    FAircraftAIRunwayQueryVolume Volumes[5];
    const int32 Count=AircraftAI::RunwayQueryVolumes(A+Offset,B+Offset,Box.Orientation,Box.HalfExtent,
        *Runway,S.RunwaySurfaceToleranceM,Volumes);
    if(SupportDecision)*SupportDecision=TEXT("authorized:runway_prism_surface_is_support");
    for(int32 I=0;I<Count;++I)
    {
        const auto& V=Volumes[I];
        // A fixed box encloses this segment's swept volume. A hit is conservatively dated to the
        // segment start, not presented as an exact future impact time. Work is bounded at five regions.
        if(!Sweep(V.CenterM,V.CenterM,V.Orientation,V.HalfExtentM,Hit))continue;
        Hit.Time=0;
        if(UsedBox)*UsedBox={V.Orientation,V.HalfExtentM};
        if(UsedOffsetM)*UsedOffsetM=V.CenterM-A;
        if(SupportDecision)*SupportDecision=FString::Printf(TEXT("authorized:blocked_region=%s"),V.Region);
        return true;
    }
    return false;
}
}

bool UAircraftAIController::IsRunwayCorridorClear(const FAircraftAIRunway& R,bool bReverse,bool bApproach,float MinimumAlongM,
    FString* Reason,FAircraftAIHazard* Hazard,float LateralOffsetM) const
{
    if(Reason)Reason->Reset();if(Hazard)*Hazard={};
    UWorld* World=GetWorld();if(!World){if(Reason)*Reason=TEXT("Runway query has no world.");return false;}
    const FVector Start=(bReverse?R.End:R.Start)*0.01,End=(bReverse?R.Start:R.End)*0.01;
    const FVector D=(End-Start).GetSafeNormal2D();const FQuat Q=D.Rotation().Quaternion();
    FHitResult Hit;FBodyQueryBox UsedBox;FVector UsedOffset;FString SupportDecision;
    const float Length=FVector::Dist2D(Start,End);
    const FVector TrackShift=FVector(-D.Y,D.X,0)*LateralOffsetM;
    FAircraftAIRunwayPrediction Surface;Surface.ThresholdM=Start;Surface.EndM=End;Surface.WidthM=R.WidthM;
    FVector A=TrackShift+FMath::Lerp(Start,End,FMath::Clamp(MinimumAlongM/FMath::Max(Length,1.f),0.f,1.f))+FVector(0,0,Settings.GroundDatumHeightM);
    const FVector B=End+TrackShift+FVector(0,0,Settings.GroundDatumHeightM);
    const auto Blocked=[&](const FAircraftAIHazard& H,const FString& Detail)
    {
        const FString Message=Detail+TEXT("; ")+DescribeHazard(H,Settings.CollisionChannel);
        if(Reason)*Reason=Message;if(Hazard)*Hazard=H;
        return false;
    };
    if(SweepBody(World,GetOwner(),Settings.CollisionChannel,A,B,Q,Settings,Settings.CollisionMarginM,true,Hit,nullptr,&Surface,&UsedBox,&UsedOffset,&SupportDecision))
    {
        auto H=HitHazard(TEXT("RunwayBody"),Hit,A);H.bHasPredictedBody=true;H.bRunwayContactMargin=true;H.RunwaySupportDecision=SupportDecision;
        H.PredictedBodyCenter=(FMath::Lerp(A,B,Hit.Time)+UsedOffset)*100;
        H.PredictedBodyHalfExtent=UsedBox.HalfExtent*100;
        H.PredictedBodyRotation=UsedBox.Orientation.Rotator();
        return Blocked(H,FString::Printf(
            TEXT("Runway body clearance blocked: body_half_m=(%s) center_offset_m=(%s) ground_datum=%.2fm lateral_margin=%.2fm (tire contact is excluded from this box)"),
            *Settings.BodyHalfExtentM.ToCompactString(),*Settings.BodyCenterOffsetM.ToCompactString(),Settings.GroundDatumHeightM,Settings.CollisionMarginM));
    }
    // Verify ground exists along the entire runway; world coordinates alone do not establish a usable surface.
    for(int32 I=0;I<=8;++I)
    {
        const FVector Ground=FMath::Lerp(A-FVector(0,0,Settings.GroundDatumHeightM),End+TrackShift,I/8.f);
        TArray<FHitResult> SurfaceHits;
        World->LineTraceMultiByChannel(SurfaceHits,(Ground+FVector(0,0,Settings.GroundDatumHeightM))*100,
            (Ground-FVector(0,0,Settings.GroundDatumHeightM))*100,Settings.CollisionChannel,QueryParams(GetOwner()),FCollisionResponseParams(ECR_Overlap));
        bool Found=false;
        for(const auto& SurfaceHit:SurfaceHits)
        {
            const auto* C=SurfaceHit.GetComponent();
            if(!IsValid(C) || C->GetCollisionResponseToChannel(Settings.CollisionChannel)!=ECR_Block)continue;
            const FVector V=ObstacleVelocity(*C);if(!V.ContainsNaN() && !V.IsNearlyZero())continue;
            if(!Found || SurfaceHit.Time<Hit.Time){Hit=SurfaceHit;Found=true;}
        }
        if(!Found)
        {
            FAircraftAIHazard H;H.bValid=true;H.Check=TEXT("RunwaySurface");H.WorldLocation=Ground*100;H.DistanceM=FVector::Dist(A,Ground);
            H.ActorLabel=H.ActorPath=H.ComponentPath=TEXT("<no blocking surface>");
            return Blocked(H,FString::Printf(TEXT("Surface sample %d/8 missed; expected surface world_z=%.2fm, trace +/-%.2fm. Check runway endpoint Z and collision response"),I,Ground.Z,Settings.GroundDatumHeightM));
        }
        const float HeightError=FMath::Abs(Hit.ImpactPoint.Z*0.01-Ground.Z);
        if(Hit.ImpactNormal.Z<0.95 || HeightError>Settings.RunwaySurfaceToleranceM)
            return Blocked(HitHazard(TEXT("RunwaySurface"),Hit,A),FString::Printf(
                TEXT("Surface sample %d/8 invalid: normal_z=%.3f required>=0.950; height_error=%.2fm allowed<=%.2fm; expected_z=%.2fm actual_z=%.2fm. Endpoints must lie on the runway surface"),
                I,Hit.ImpactNormal.Z,HeightError,Settings.RunwaySurfaceToleranceM,Ground.Z,Hit.ImpactPoint.Z*0.01));
    }
    if(!bApproach || MinimumAlongM>=Settings.TouchdownDistanceM)return true;
    const float Slope=FMath::Tan(FMath::DegreesToRadians(Settings.GlideSlopeDegrees));
    const float GateAlong=FMath::Max(-Settings.FinalLengthM,MinimumAlongM);
    FVector Gate=Start+TrackShift+D*GateAlong;
    Gate.Z=AircraftAI::RunwaySurfaceZ(Gate,Surface)+Settings.GroundDatumHeightM+(Settings.TouchdownDistanceM-GateAlong)*Slope;
    FVector Touchdown=Start+TrackShift+D*Settings.TouchdownDistanceM;Touchdown.Z=AircraftAI::RunwaySurfaceZ(Touchdown,Surface)+Settings.GroundDatumHeightM;
    // Segment approach geometry and preserve the body clearance instead of ignoring the runway actor.
    FVector Previous=Gate;
    for(int32 I=1;I<=Settings.PredictionSteps;++I)
    {
        const FVector Next=FMath::Lerp(Gate,Touchdown,float(I)/Settings.PredictionSteps);
        if(SweepBody(World,GetOwner(),Settings.CollisionChannel,Previous,Next,Q,Settings,Settings.CollisionMarginM,true,Hit,nullptr,&Surface,&UsedBox,&UsedOffset,&SupportDecision))
        {
            auto H=HitHazard(TEXT("ApproachBody"),Hit,Gate);H.bHasPredictedBody=true;H.bRunwayContactMargin=true;H.RunwaySupportDecision=SupportDecision;
            H.PredictedBodyCenter=(FMath::Lerp(Previous,Next,Hit.Time)+UsedOffset)*100;
            H.PredictedBodyHalfExtent=UsedBox.HalfExtent*100;
            H.PredictedBodyRotation=UsedBox.Orientation.Rotator();
            return Blocked(H,FString::Printf(TEXT("Final approach body clearance blocked at segment %d/%d"),I,Settings.PredictionSteps));
        }
        Previous=Next;
    }
    return true;
}

bool UAircraftAIController::BuildArrivalRoute(const FAircraftAIObservation& O,const FVector& Gate,const FVector& Direction)
{
    return FindArrivalRoute(O,Gate,Direction,Route,RouteFailureReason,RouteFailureHazard);
}
bool UAircraftAIController::FindArrivalRoute(const FAircraftAIObservation& O,const FVector& Gate,const FVector& Direction,
    TArray<FVector>& OutPoints,FString& Reason,FAircraftAIHazard& Hazard) const
{
    Reason.Reset();Hazard={};
    TArray<FAircraftAIArrivalPath> Candidates;
    if(!AircraftAI::ArrivalPaths(O,Gate,Direction,Settings,Candidates,Reason))return false;
    UWorld* World=GetWorld();if(!World){Reason=TEXT("Arrival query has no world.");return false;}
    for(const auto& Candidate:Candidates)
    {
        bool Clear=true;
        for(int32 I=1;I<Candidate.Points.Num();++I)
        {
            const FVector Delta=Candidate.Points[I]-Candidate.Points[I-1];
            const float Sagitta=FMath::Square(float(Delta.Size2D()))/(8*Candidate.RadiusM);
            FHitResult Hit;
            if(SweepBody(World,GetOwner(),Settings.CollisionChannel,Candidate.Points[I-1],Candidate.Points[I],Delta.Rotation().Quaternion(),
                Settings,Settings.CollisionMarginM+AircraftAI::WingspanM(O)+Sagitta,false,Hit))
            {
                if(!Hazard.bValid)Hazard=HitHazard(TEXT("ArrivalRouteBody"),Hit,O.PositionM);
                Clear=false;break;
            }
        }
        if(Clear)
        {
            OutPoints=Candidate.Points;Reason.Reset();Hazard={};return true;
        }
    }
    Reason=TEXT("No clear turn-feasible arrival with runway-heading capture and roll-out lead. ")+
        DescribeHazard(Hazard,Settings.CollisionChannel);return false;
}

bool UAircraftAIController::BuildRoute(const FAircraftAIObservation& O,const FVector& Goal)
{
    RouteFailureReason.Reset();RouteFailureHazard={};
    UWorld* World=GetWorld();if(!World){RouteFailureReason=TEXT("Route query has no world.");return false;}
    int32 BlockedEdges=0;
    const auto RecordBlock=[&](const FHitResult& Hit)
    {
        ++BlockedEdges;
        if(!RouteFailureHazard.bValid)RouteFailureHazard=HitHazard(TEXT("RouteBody"),Hit,O.PositionM);
    };
    // Bounded best-first route tree. Each edge follows a reachable roll/turn/climb trajectory, not a point teleport.
    struct FNode { FAircraftAIObservation O;int32 Parent=-1;float Cost=0;bool bExpanded=false; };
    TArray<FNode> Nodes;Nodes.Reserve(Settings.MaximumRouteNodes);FNode Root;Root.O=O;Nodes.Add(Root);
    const float Radius=AircraftAI::TurnRadius(O.TAS,O.Gravity,AircraftAI::FeasibleBank(Settings,O));
    const float StepTime=FMath::Max(Settings.BankResponseSeconds*2,Settings.PredictionSeconds*0.5f);
    auto PredictSettings=Settings;PredictSettings.PredictionSeconds=StepTime;
    PredictSettings.PredictionSteps=FMath::Clamp(Settings.PredictionSteps/2,8,32);
    TArray<FAircraftAITrajectoryPoint> Points;Points.Reserve(PredictSettings.PredictionSteps+1);
    int32 Winner=-1;
    for(int32 Iteration=0;Iteration<Settings.MaximumRouteNodes && Nodes.Num()<Settings.MaximumRouteNodes;++Iteration)
    {
        int32 Best=INDEX_NONE;double BestCost=DBL_MAX;
        for(int32 I=0;I<Nodes.Num();++I)if(!Nodes[I].bExpanded)
        {
            const double Cost=Nodes[I].Cost+FVector::Dist(Nodes[I].O.PositionM,Goal);
            if(Cost<BestCost){Best=I;BestCost=Cost;}
        }
        if(Best==INDEX_NONE)break;
        Nodes[Best].bExpanded=true;const FNode Current=Nodes[Best];
        FHitResult Hit;
        const FVector Delta=Goal-Current.O.PositionM;
        const float Angle=FMath::Acos(FMath::Clamp(float(FVector::DotProduct(Delta.GetSafeNormal2D(),Current.O.Orientation.GetForwardVector().GetSafeNormal2D())),-1.f,1.f));
        const float ClimbNeeded=FMath::Abs(float(Delta.Z))/FMath::Max(float(Delta.Size2D())/FMath::Max(O.TAS,1.f),1.f);
        // Only bridge a direct edge when heading, climb and turn acquisition fit the available distance.
        if(Angle<UE_PI*0.5f && Delta.Size2D()>2*Radius*FMath::Sin(Angle)+
            O.TAS*(Settings.BankResponseSeconds+Settings.PlanningRateResponseSeconds)*Angle && ClimbNeeded<=Settings.MaximumClimbMps &&
            !SweepBody(World,GetOwner(),Settings.CollisionChannel,Current.O.PositionM,Goal,Delta.Rotation().Quaternion(),
                Settings,Settings.CollisionMarginM+AircraftAI::WingspanM(O),false,Hit))
        { Winner=Best;break; }
        if(Hit.bBlockingHit)RecordBlock(Hit);
        const float Bank=AircraftAI::FeasibleBank(Settings,O);
        const auto Nominal=AircraftAI::GuideTo(Current.O,Goal,Settings.CruiseSpeedCAS,Settings);
        const FVector2D Actions[]={{Nominal.BankDegrees,Nominal.ClimbMps},{-Bank,0},{Bank,0},{0,Settings.MaximumClimbMps},
            {-Bank,Settings.MaximumClimbMps},{Bank,Settings.MaximumClimbMps},{0,0}};
        for(const auto& Action:Actions)
        {
            if(Nodes.Num()>=Settings.MaximumRouteNodes)break;
            auto G=Nominal;G.BankDegrees=Action.X;G.ClimbMps=Action.Y;
            AircraftAI::Predict(Current.O,G,PredictSettings,Points);
            bool Clear=true;
            for(int32 I=1;I<Points.Num();++I)
            {
                const float ArcMargin=O.TAS*StepTime/PredictSettings.PredictionSteps*0.1f;
                if(SweepBody(World,GetOwner(),Settings.CollisionChannel,Points[I-1].PositionM,Points[I].PositionM,
                    Points[I].Orientation,Settings,Settings.CollisionMarginM+ArcMargin,false,Hit)) { RecordBlock(Hit);Clear=false;break; }
            }
            if(!Clear)continue;
            const auto& Last=Points.Last();bool Duplicate=false;
            for(const auto& Existing:Nodes)
                if(FVector::DistSquared(Existing.O.PositionM,Last.PositionM)<FMath::Square(O.TAS*StepTime*0.2f) &&
                    FVector::DotProduct(Existing.O.Orientation.GetForwardVector(),Last.Orientation.GetForwardVector())>0.9)
                { Duplicate=true;break; }
            if(Duplicate)continue;
            FNode Next;Next.O=Current.O;Next.O.PositionM=Last.PositionM;Next.O.Orientation=Last.Orientation;
            Next.O.BankDegrees=Last.Orientation.Rotator().Roll;Next.O.VelocityMps=(Last.PositionM-Points[Points.Num()-2].PositionM)/(StepTime/PredictSettings.PredictionSteps);
            Next.O.RatesFRD.X=FMath::DegreesToRadians(FMath::FindDeltaAngleDegrees(Points[Points.Num()-2].Orientation.Rotator().Roll,Next.O.BankDegrees))/(StepTime/PredictSettings.PredictionSteps);
            Next.Parent=Best;Next.Cost=Current.Cost+O.TAS*StepTime;Nodes.Add(Next);
        }
    }
    if(Winner==INDEX_NONE)
    {
        RouteFailureReason=FString::Printf(TEXT("Route not verified: nodes=%d/%d blocked_edges=%d turn_radius=%.1fm goal_world_cm=(%s). %s"),
            Nodes.Num(),Settings.MaximumRouteNodes,BlockedEdges,Radius,*(Goal*100).ToCompactString(),
            RouteFailureHazard.bValid?*DescribeHazard(RouteFailureHazard,Settings.CollisionChannel):TEXT("No collision hit recorded; heading/climb reachability or search budget prevented a route."));
        Route.Reset();return false;
    }
    RouteFailureReason.Reset();RouteFailureHazard={};
    TArray<FVector> NewRoute;
    for(int32 I=Winner;I>0;I=Nodes[I].Parent)NewRoute.Insert(Nodes[I].O.PositionM,0);
    NewRoute.Insert(O.PositionM,0); // RouteTarget needs the first segment, including a direct route.
    NewRoute.Add(Goal);Route=MoveTemp(NewRoute);return true;
}

void UAircraftAIController::UpdateSafety(const FAircraftAIObservation& O,float Dt,FAircraftAIGuidance& G)
{
    const uint32 UpdateSerial=MissionSerial;
    const bool LandingPhase=Status.Phase==EAircraftAIPhase::Final || Status.Phase==EAircraftAIPhase::Flare;
    const auto RecoveryPower=[&]()
    {
        // Authored climb capability assumes available power. Retained recovery must not
        // inherit an arrival/navigation idle request while commanding a powered climb.
        if(!LandingPhase && G.ClimbMps>0 && O.CAS<=Settings.MaximumSpeedCAS){G.ThrottleOverride=1;G.Airbrake=0;}
    };
    const bool WasLandingCorrection=LandingCorrectionSeconds>0;
    LandingCorrectionSeconds=LandingPhase?FMath::Max(0.f,LandingCorrectionSeconds-Dt):0.f;
    Status.bLandingCorrection=LandingCorrectionSeconds>0;
    if(WasLandingCorrection && LandingCorrectionSeconds<=0 && Status.Phase==EAircraftAIPhase::Flare)
    {
        FlareInitialSinkMps=FMath::Max(Settings.TouchdownSinkMps,float(-O.VelocityMps.Z));
        G.FlareEntrySinkMps=FlareInitialSinkMps;
        float Along,Across;AircraftAI::RunwayCoordinates(O.PositionM,RunwayThreshold,RunwayDirection,Along,Across);
        FAircraftAIRunwayPrediction Surface;Surface.ThresholdM=RunwayThreshold;
        Surface.EndM=(Status.bReverseRunway?ActiveRunway.Start:ActiveRunway.End)*0.01;
        G.ClimbMps=AircraftAI::LandingClimbMps(O.GroundSpeed,
            O.PositionM.Z-AircraftAI::RunwaySurfaceZ(O.PositionM,Surface)-Settings.GroundDatumHeightM,Along,Settings,FlareInitialSinkMps);
    }
    const bool LowEnergy=!O.bGround && (O.bStalled || O.CAS<Settings.StallSpeedCAS*Settings.StallMargin ||
        O.AoADegrees>AircraftAI::MaximumAoADegrees(O) || FMath::Abs(O.BankDegrees)>80);
    if(LowEnergy || O.bGround || !(O.NativePilot?O.NativePilot->Controls.NativePolicy.bDirectSurface:O.PilotPolicy.bDirectSurface) || O.CAS>Settings.MaximumSpeedCAS)
        bFlightPathRecovery=false;
    else if(bFlightPathRecovery && O.VelocityMps.Z>=0)bFlightPathRecovery=false;
    else if(!G.bForcePitch && G.ClimbMps>=0 && O.VelocityMps.Z<0 && bPositivePitchSaturated &&
        O.NormalLoadG<Status.TargetNormalLoadG)bFlightPathRecovery=true;
    const bool AuthorityRecovery=bFlightPathRecovery;
    if(LowEnergy)
    {
        G.BankDegrees=0;G.ThrottleOverride=1;G.bForcePitch=true;
        // Reduce AoA by following measured flight path; do not command an indiscriminate terrain pull-up in a stall.
        const float Gamma=FMath::RadiansToDegrees(FMath::Atan2(float(O.VelocityMps.Z),FMath::Max(float(O.VelocityMps.Size2D()),1.f)));
        G.PitchDegrees=FMath::Clamp(Gamma+Settings.RecoveryAoADegrees,-Settings.MaximumPitchDegrees,Settings.MaximumPitchDegrees);
        G.ClimbMps=FMath::Min(float(O.VelocityMps.Z),0.f);G.Airbrake=0;
        Status.Safety=EAircraftAISafety::EnvelopeRecovery;Status.Reason=FString::Printf(
            TEXT("Envelope recovery: stalled=%d CAS=%.2fm/s minimum=%.2fm/s AoA=%.2fdeg limit=%.2fdeg bank=%.2fdeg; unload and recover airflow before climbing."),
            O.bStalled,O.CAS,Settings.StallSpeedCAS*Settings.StallMargin,O.AoADegrees,AircraftAI::MaximumAoADegrees(O),O.BankDegrees);
        EscapeSeconds=0;
    }
    else if(AuthorityRecovery)
    {
        // Free the available lift from the turn before asking it to arrest descent. This
        // changes pilot demands only; never assume the requested load was achieved.
        G.BankDegrees=0;G.ClimbMps=0;G.bForcePitch=false;G.ThrottleOverride=1;G.Airbrake=0;
        EscapeSeconds=0;Status.Safety=EAircraftAISafety::EnvelopeRecovery;
        Status.Reason=FString::Printf(TEXT("Flight-path authority recovery: positive pitch saturated; measured_load=%.3fg prior_requested_load=%.3fg vertical=%.2fm/s. Level wings and restore power until descent is arrested."),
            O.NormalLoadG,Status.TargetNormalLoadG,O.VelocityMps.Z);
        if(LandingPhase)
        {
            Status.MissionReason=Status.Reason;SetPhase(EAircraftAIPhase::GoAround);bResumeLanding=true;
            CruiseWorldAltitudeM=O.PositionM.Z+Settings.ClimbOutHeightM;
        }
    }
    else if(O.CAS>Settings.MaximumSpeedCAS)
    {
        G.ThrottleOverride=0;G.Airbrake=1;G.BankDegrees=0;
        G.ClimbMps=FMath::Max(G.ClimbMps,0.f);
        Status.Safety=EAircraftAISafety::EnvelopeRecovery;Status.Reason=FString::Printf(TEXT("Overspeed recovery: CAS=%.2fm/s limit=%.2fm/s."),O.CAS,Settings.MaximumSpeedCAS);
    }
    else Status.Safety=EAircraftAISafety::None;
    if(Status.Safety==EAircraftAISafety::EnvelopeRecovery)
    {LandingCorrectionSeconds=0;Status.bLandingCorrection=false;}
    // Emergency envelope commands are still collision-checked; safety decisions never bypass the sensing layer.
    if(PlanningElapsed<Settings.PlanningPeriodSeconds && !O.bGround)
    {
        if(Status.Safety!=EAircraftAISafety::EnvelopeRecovery && LandingPhase && LandingCorrectionSeconds>0)
        {G.BankDegrees=LandingCorrectionBank;G.ClimbMps=LandingCorrectionClimb;G.bForcePitch=false;Status.Safety=EAircraftAISafety::Avoidance;}
        else if(Status.Safety!=EAircraftAISafety::EnvelopeRecovery && EscapeSeconds>0)
        { G.BankDegrees=EscapeBank;G.ClimbMps=EscapeClimb;G.bForcePitch=false;Status.Safety=EAircraftAISafety::Avoidance; }
        if(EscapeSeconds>0 || LandingCorrectionSeconds>0)RecoveryPower();
        return;
    }
    // Ground safety runs every control tick. Preserve the accumulator between planning periods so these
    // fast checks cannot starve the mission's periodic full runway-corridor revalidation.
    const bool PlanningDue=PlanningElapsed>=Settings.PlanningPeriodSeconds;
    if(PlanningDue)PlanningElapsed=0;
    UWorld* World=GetWorld();if(!World)return;
    auto PredictionSettings=Settings;
    if(O.bGround)
    {
        PredictionSettings.PredictionSeconds=FMath::Max(Settings.PlanningPeriodSeconds,
            FMath::Min(Settings.PredictionSeconds,(O.GroundSpeed+Settings.TakeoffAccelerationMps2*Settings.MaximumControlDeltaSeconds)/Settings.BrakingDecelerationMps2+Settings.MaximumControlDeltaSeconds));
    }
    const float Horizon=Settings.PredictionSeconds;
    const float ForecastTAS=G.bFormationSpeedPrediction?FMath::Max(O.TAS,AircraftAI::FormationTAS(O,G.SpeedCAS)):O.TAS;
    const float Travel=O.bGround?O.GroundSpeed*Horizon+0.5f*Settings.TakeoffAccelerationMps2*Horizon*Horizon:
        (ForecastTAS+O.WindMps.Size())*Horizon;
    const float Range=Travel+Settings.MaximumObstacleSpeedMps*Horizon+Settings.BodyHalfExtentM.Size()+
        Settings.BodyCenterOffsetM.Size()+Settings.CollisionMarginM+Settings.ObstacleUncertaintyMps*Horizon;
    TArray<FOverlapResult> Overlaps;
    // Object type and mobility are independent. Discover any query-enabled object that actually moves.
    World->OverlapMultiByObjectType(Overlaps,O.PositionM*100,FQuat::Identity,FCollisionObjectQueryParams::AllObjects,
        FCollisionShape::MakeSphere(Range*100),QueryParams(GetOwner()));
    TArray<FMovingObstacle> Moving;Moving.Reserve(Settings.MaximumMovingObstacles);
    FCollisionQueryParams StationaryParams=QueryParams(GetOwner());
    TSet<UPrimitiveComponent*> Seen;
    Status.StationarySensingComponents=0;
    const auto AddObstacle=[&](UPrimitiveComponent* C,bool bLeader)
    {
        if(!IsValid(C) || C->GetOwner()==GetOwner() ||
            (!bLeader && C->GetCollisionResponseToChannel(Settings.CollisionChannel)!=ECR_Block && !IsDynamicChannel(*C,Settings)))return;
        if(Seen.Contains(C))return;Seen.Add(C); // Multi-body overlap results must not consume multiple component slots.
        const FVector Velocity=bLeader?FormationVelocityMps:ObstacleVelocity(*C);
        // Stationary geometry, including WorldDynamic components, stays in the world body sweeps.
        if(Velocity.IsNearlyZero() && C->GetCollisionResponseToChannel(Settings.CollisionChannel)==ECR_Block)
        { ++Status.StationarySensingComponents;return; }
        if(Velocity.ContainsNaN())return; // Invalid motion cannot produce a valid translated prediction; current geometry remains sensed.
        StationaryParams.AddIgnoredComponent(C);
        FMovingObstacle Obstacle;Obstacle.Component=C;Obstacle.CenterM=C->Bounds.Origin*0.01;
        Obstacle.ExtentM=C->Bounds.BoxExtent*0.01;Obstacle.VelocityMps=Velocity;Moving.Add(Obstacle);
    };
    for(const auto& Overlap:Overlaps)AddObstacle(Overlap.GetComponent(),ActiveMission.Kind==EAircraftAIMissionKind::Formation && Overlap.GetActor()==ActiveMission.FormationTarget.Get());
    if(ActiveMission.Kind==EAircraftAIMissionKind::Formation)
    {
        if(auto* Target=ActiveMission.FormationTarget.Get())
        {
            TInlineComponentArray<UPrimitiveComponent*> Components;Target->GetComponents(Components);
            for(auto* C:Components)if(IsValid(C) && C->IsRegistered() && C->IsQueryCollisionEnabled())AddObstacle(C,true);
        }
    }
    Status.MovingSensingCandidates=Moving.Num();
    TArray<FAircraftAITrajectoryPoint> Points,TrafficPoints;Points.Reserve(Settings.PredictionSteps+1);TrafficPoints.Reserve(Settings.PredictionSteps+1);
    float InitialClearance=Settings.MinimumTerrainClearanceM;
    FHitResult InitialGround;
    if(World->LineTraceSingleByChannel(InitialGround,O.PositionM*100,
        (O.PositionM-FVector(0,0,Settings.MinimumTerrainClearanceM+Settings.BodyHalfExtentM.Z))*100,
        Settings.CollisionChannel,StationaryParams))
        InitialClearance=FMath::Max(0.f,float(O.PositionM.Z-InitialGround.ImpactPoint.Z*0.01)-Settings.BodyHalfExtentM.Z);
    FAircraftAIRunwayPrediction Landing;
    Landing.ThresholdM=RunwayThreshold;Landing.EndM=(Status.bReverseRunway?ActiveRunway.Start:ActiveRunway.End)*0.01;Landing.WidthM=ActiveRunway.WidthM;Landing.TrackOffsetM=ActiveRunwayOffsetM;Landing.bGearReady=GearDownSeconds>=Settings.GearExtensionSeconds;
    const bool LandingForecast=!LowEnergy && Status.Safety==EAircraftAISafety::None &&
        (Status.Phase==EAircraftAIPhase::Final || Status.Phase==EAircraftAIPhase::Flare);
    if(LandingForecast && LandingCorrectionSeconds>0)
    {G.BankDegrees=LandingCorrectionBank;G.ClimbMps=LandingCorrectionClimb;G.bForcePitch=false;}
    const auto Evaluate=[&](const FAircraftAIGuidance& Candidate,bool bLanding=false,float CorrectionSeconds=0.f)
    {
        auto Forecast=Candidate;Forecast.bStoppingEnvelope=O.bGround;
        auto LandingContext=Landing;LandingContext.CorrectionSeconds=CorrectionSeconds;
        FPathScore Score;AircraftAI::Predict(O,Forecast,PredictionSettings,Points,bLanding?&LandingContext:nullptr,&Score.Landing);
        // Fixed obstacles must fit the reaction/stopping envelope. Moving traffic must intersect
        // the intended motion; predicting our emergency stop alone manufactures rear collisions.
        if(O.bGround)AircraftAI::Predict(O,Candidate,Settings,TrafficPoints);
        else TrafficPoints=Points;
        const bool Departure=Status.Phase==EAircraftAIPhase::TakeoffRoll || Status.Phase==EAircraftAIPhase::Rotate ||
            Status.Phase==EAircraftAIPhase::ClimbOut || Status.Phase==EAircraftAIPhase::GoAround;
        const bool RunwayOperation=Departure || Status.Phase==EAircraftAIPhase::Final || Status.Phase==EAircraftAIPhase::Flare ||
            Status.Phase==EAircraftAIPhase::Rollout || Status.Phase==EAircraftAIPhase::RejectedTakeoff || Status.Phase==EAircraftAIPhase::Stopped;
        const bool GearReady=O.bGearUsable && Candidate.bGearDown && ((O.bGround && O.bWheelSupport) || Landing.bGearReady);
        const bool SupportReady=RunwayOperation && GearReady && Landing.WidthM>0;
        Score.SupportDecision=SupportReady?TEXT("authorized:runway_prism_surface_is_support"):
            !RunwayOperation?TEXT("disabled:not_a_runway_operation"):!GearReady?TEXT("disabled:gear_not_ready"):TEXT("disabled:no_runway_geometry");
        if(Score.Landing.bRejected)
        {
            auto& H=Score.Hazard;H.bValid=true;H.Check=TEXT("LandingContact");
            H.ActorLabel=TEXT("<landing envelope>");H.ActorPath=H.ComponentPath=TEXT("<forecast policy>");
            H.WorldLocation=Score.Landing.ContactPositionM*100;H.PredictionSeconds=Score.Landing.ContactSeconds;
            H.DistanceM=FVector::Dist(O.PositionM,Score.Landing.ContactPositionM);H.RunwaySupportDecision=Score.SupportDecision;
            Score.Reason=TEXT("Landing contact rejected: ")+Score.Landing.Reason+TEXT(" support=")+Score.SupportDecision;
            Score.ClearSeconds=Score.Landing.ContactSeconds;
            // Check the airborne prefix as well: an earlier real obstacle takes precedence over
            // a later landing-envelope rejection. Prediction has already stopped at that contact.
        }
        if(CorrectionSeconds>0 && (!Score.Landing.bContact || Score.Landing.bRejected))
        {
            if(Score.Reason.IsEmpty())Score.Reason=TEXT("Landing correction cannot verify touchdown within prediction horizon.");
            return Score; // A correction without valid contact cannot win; do not spend collision queries on it.
        }
        const auto ContactMarginAt=[&](const FVector&)
        { return SupportReady || (O.bGround && O.bWheelSupport && O.bGearUsable); };
        // Cheap conservative bounds identify relevant movers BEFORE spending the component-query budget.
        const auto ExpansionAt=[&](int32 I)
        {
            const auto& A=TrafficPoints[I-1];const auto& B=TrafficPoints[I];
            // Supporting wheels justify contact-aware margins even if a conservative forecast crosses a
            // runway boundary. Never grow the body box down into the supporting floor. Actual body still sweeps.
            const bool Runway=ContactMarginAt(B.PositionM);
            const float Dt=B.Time-A.Time;
            const float TurnRate=O.bGround?FMath::Abs(float(O.RatesFRD.Z)):
                O.Gravity*FMath::Tan(FMath::DegreesToRadians(Settings.MaximumBankDegrees))/FMath::Max(O.TAS,1.f);
            const float ArcError=(O.bGround?O.GroundSpeed:O.TAS)*TurnRate*Dt*Dt/8;
            const float RotationMargin=Settings.BodyHalfExtentM.Size()*A.Orientation.AngularDistance(B.Orientation);
            const float Expansion=Settings.CollisionMarginM+ArcError+(Runway?0:RotationMargin)+FMath::Max(A.SpeedUncertaintyM,B.SpeedUncertaintyM);
            return FVector(Expansion,Expansion,Runway?0.f:Expansion)+FVector(Settings.ObstacleUncertaintyMps*B.Time);
        };
        const auto BoundsIntersect=[&](const FMovingObstacle& Obstacle,int32 I)
        {
            const auto& A=TrafficPoints[I-1];const auto& B=TrafficPoints[I];
            // Rotate world AABB extents into the box frame. This is a broad phase only, never a collision verdict.
            const auto Query=BodyQueryBox(B.Orientation,Settings,ExpansionAt(I),ContactMarginAt(B.PositionM));
            const FVector ObjectExtent=FBox(-Obstacle.ExtentM,Obstacle.ExtentM).TransformBy(FTransform(Query.Orientation.Inverse())).GetExtent();
            const FVector Extent=ObjectExtent+Query.HalfExtent;
            const FVector Offset=B.Orientation.RotateVector(Settings.BodyCenterOffsetM);
            const FVector Start=Query.Orientation.UnrotateVector(A.PositionM+Offset-Obstacle.CenterM-Obstacle.VelocityMps*A.Time);
            const FVector End=Query.Orientation.UnrotateVector(B.PositionM+Offset-Obstacle.CenterM-Obstacle.VelocityMps*B.Time);
            return FMath::LineBoxIntersection(FBox(-Extent,Extent),Start,End,End-Start);
        };
        TArray<const FMovingObstacle*> Relevant;Relevant.Reserve(Settings.MaximumMovingObstacles);
        for(const auto& Obstacle:Moving)
        {
            bool bRelevant=false;
            for(int32 I=1;I<TrafficPoints.Num() && !bRelevant;++I)bRelevant=BoundsIntersect(Obstacle,I);
            if(!bRelevant)continue;
            ++Score.RelevantMoving;
            if(Score.RelevantMoving>Settings.MaximumMovingObstacles)
            {
                Score.Reason=FString::Printf(TEXT("Relevant moving-obstacle budget exceeded: candidates=%d relevant_at_least=%d limit=%d horizon=%.2fs; stationary geometry is handled by body sweeps. First excess component=%s; trajectory remains unverified."),
                    Moving.Num(),Score.RelevantMoving,Settings.MaximumMovingObstacles,Horizon,*Obstacle.Component->GetPathName());
                return Score;
            }
            Relevant.Add(&Obstacle);
        }
        const auto EvaluateFixed=[&]()
        {
            FPathScore Fixed=Score;
            for(int32 I=1;I<Points.Num();++I)
            {
                const auto& A=Points[I-1];const auto& B=Points[I];
                const bool Runway=ContactMarginAt(B.PositionM);
                // Account for chord error and rotating box corners between samples.
                const float SegmentDt=B.Time-A.Time;
                const float TurnRate=O.bGround?FMath::Abs(float(O.RatesFRD.Z)):
                    O.Gravity*FMath::Tan(FMath::DegreesToRadians(Settings.MaximumBankDegrees))/FMath::Max(O.TAS,1.f);
                const float ArcError=(O.bGround?O.GroundSpeed:O.TAS)*TurnRate*SegmentDt*SegmentDt/8;
                const float RotationMargin=Settings.BodyHalfExtentM.Size()*A.Orientation.AngularDistance(B.Orientation);
                const auto BelowPlane=[&](const FAircraftAITrajectoryPoint& P)
                {return SupportReady && AircraftAI::InsideRunway(P.PositionM,Landing) && P.PositionM.Z<AircraftAI::RunwaySurfaceZ(P.PositionM,Landing);};
                const auto* Below=BelowPlane(A)?&A:BelowPlane(B)?&B:nullptr;
                if(Below)
                {
                    auto& H=Fixed.Hazard;H.bValid=true;H.Check=TEXT("RunwayRootClearance");H.WorldLocation=Below->PositionM*100;
                    H.ActorLabel=TEXT("<runway plane>");H.ActorPath=H.ComponentPath=TEXT("<predicted root below surface>");
                    H.PredictionSeconds=Below->Time;H.RunwaySupportDecision=Fixed.SupportDecision;
                    Fixed.Reason=FString::Printf(TEXT("Predicted root crosses below the runway surface: root_z=%.3fm surface_z=%.3fm time=%.3fs support=%s"),
                        Below->PositionM.Z,AircraftAI::RunwaySurfaceZ(Below->PositionM,Landing),Below->Time,*Fixed.SupportDecision);return Fixed;
                }
                FHitResult Hit;FBodyQueryBox UsedBox;FVector UsedOffset;FString QuerySupport;
                if(SweepBody(World,GetOwner(),Settings.CollisionChannel,A.PositionM,B.PositionM,B.Orientation,Settings,
                    Settings.CollisionMarginM+ArcError+(Runway?0:RotationMargin)+FMath::Max(A.SpeedUncertaintyM,B.SpeedUncertaintyM),Runway,Hit,&StationaryParams,
                    SupportReady?&Landing:nullptr,&UsedBox,&UsedOffset,&QuerySupport))
                {
                    Fixed.Hazard=HitHazard(TEXT("PredictedBody"),Hit,O.PositionM,FMath::Lerp(A.Time,B.Time,Hit.Time));
                    auto& H=Fixed.Hazard;H.bHasPredictedBody=true;H.SegmentStartSeconds=A.Time;H.SegmentEndSeconds=B.Time;
                    H.bRunwayContactMargin=Runway;H.RunwaySupportDecision=QuerySupport+TEXT(" authorization=")+Fixed.SupportDecision;
                    Fixed.SupportDecision=H.RunwaySupportDecision;
                    H.PredictedBodyCenter=(FMath::Lerp(A.PositionM,B.PositionM,Hit.Time)+UsedOffset)*100;
                    H.PredictedBodyHalfExtent=UsedBox.HalfExtent*100;H.PredictedBodyRotation=UsedBox.Orientation.Rotator();
                    Fixed.Reason=DescribeHazard(H,Settings.CollisionChannel)+FString::Printf(
                        TEXT(" segment=[%.2f,%.2f]s body_center_m=(%s) body_half_m=(%s) runway_margin=%d forecast=%s"),
                        A.Time,B.Time,*(H.PredictedBodyCenter*0.01).ToCompactString(),*(H.PredictedBodyHalfExtent*0.01).ToCompactString(),Runway,
                        O.bGround?TEXT("reaction_then_stop"):bLanding?TEXT("final_flare_contact_rollout"):TEXT("airborne"));return Fixed;
                }
                // A takeoff/recovery may begin below cruise clearance. Require increasing clearance rather than
                // declaring every physically reachable initial climb unsafe because of its starting altitude.
                const float RequiredClearance=FMath::Min(Settings.MinimumTerrainClearanceM,InitialClearance+
                    FMath::Max(0.f,Candidate.ClimbMps)*A.Time*0.25f);
                float Along,Across;AircraftAI::RunwayCoordinates(B.PositionM,Landing.ThresholdM,
                    (Landing.EndM-Landing.ThresholdM).GetSafeNormal2D(),Along,Across);
                // A final approach deliberately descends below cruise terrain clearance before
                // the threshold. This relaxes only the clearance buffer; the complete body is
                // still collision-tested outside the physical runway prism above.
                const bool FinalApproach=bLanding && GearReady && Along>=-Settings.FinalLengthM && Along<0 &&
                    FMath::Abs(Across)<=Landing.WidthM*0.5f-FMath::Max(Settings.BodyHalfExtentM.Y,AircraftAI::WingspanM(O)*0.5f) &&
                    B.PositionM.Z>=AircraftAI::RunwaySurfaceZ(B.PositionM,Landing);
                const bool ApproachClearance=FinalApproach || (SupportReady && AircraftAI::InsideRunway(B.PositionM,Landing)) ||
                    (O.bGround && O.bWheelSupport && O.bGearUsable);
                if(!ApproachClearance && World->LineTraceSingleByChannel(Hit,B.PositionM*100,
                    (B.PositionM-FVector(0,0,RequiredClearance+Settings.BodyHalfExtentM.Z))*100,
                    Settings.CollisionChannel,StationaryParams))
                {
                    Fixed.Hazard=HitHazard(TEXT("TerrainClearance"),Hit,O.PositionM,B.Time);
                    Fixed.Reason=DescribeHazard(Fixed.Hazard,Settings.CollisionChannel)+FString::Printf(
                        TEXT(" body_clearance=%.2fm required=%.2fm"),B.PositionM.Z-Hit.ImpactPoint.Z*0.01-Settings.BodyHalfExtentM.Z,RequiredClearance);return Fixed;
                }
                Fixed.ClearSeconds=B.Time;
            }
            Fixed.bClear=!Fixed.Landing.bRejected;
            if(Fixed.Landing.bRejected)Fixed.ClearSeconds=Fixed.Landing.ContactSeconds;
            return Fixed;
        };
        auto FixedScore=EvaluateFixed();
        for(int32 I=1;I<TrafficPoints.Num();++I)
        {
            const auto& A=TrafficPoints[I-1];const auto& B=TrafficPoints[I];
            const bool Runway=ContactMarginAt(B.PositionM);
            for(const FMovingObstacle* Obstacle:Relevant)
            {
                const FVector Offset=B.Orientation.RotateVector(Settings.BodyCenterOffsetM);
                // Bounds separation ranks ALREADY verified paths; it never establishes a collision.
                const float BoundsSeparation=AircraftAI::MovingSeparation(A.PositionM+Offset,B.PositionM+Offset,
                    Obstacle->CenterM+Obstacle->VelocityMps*A.Time,Obstacle->CenterM+Obstacle->VelocityMps*B.Time)-
                    Obstacle->ExtentM.Size()-Settings.BodyHalfExtentM.Size()-ExpansionAt(I).Size();
                Score.MinimumSeparation=FMath::Min(Score.MinimumSeparation,BoundsSeparation);
                if(!BoundsIntersect(*Obstacle,I))continue;
                // Translate the aircraft path into the obstacle's current frame, without moving any body/UObject.
                // Sweep the authored aircraft BOX against actual component collision, not a bounding sphere.
                const auto Query=BodyQueryBox(B.Orientation,Settings,ExpansionAt(I),Runway);
                FHitResult Hit;
                if(Obstacle->Component->SweepComponent(Hit,(A.PositionM+Offset-Obstacle->VelocityMps*A.Time)*100,
                    (B.PositionM+Offset-Obstacle->VelocityMps*B.Time)*100,Query.Orientation,
                    FCollisionShape::MakeBox(Query.HalfExtent*100),false))
                {
                    const float Time=FMath::Lerp(A.Time,B.Time,Hit.Time);
                    Hit.ImpactPoint+=Obstacle->VelocityMps*Time*100;
                    Score.Hazard=HitHazard(TEXT("MovingObstacle"),Hit,O.PositionM,Time);
                    auto& H=Score.Hazard;
                    H.ActorLabel=Obstacle->Component->GetOwner()?Obstacle->Component->GetOwner()->GetActorNameOrLabel():TEXT("<none>");
                    H.ActorPath=GetPathNameSafe(Obstacle->Component->GetOwner());H.ComponentPath=Obstacle->Component->GetPathName();
                    H.SeparationM=Hit.bStartPenetrating?-Hit.PenetrationDepth*0.01f:0.f;
                    H.bHasPredictedBody=true;H.SegmentStartSeconds=A.Time;H.SegmentEndSeconds=B.Time;H.bRunwayContactMargin=Runway;
                    H.PredictedBodyCenter=(FMath::Lerp(A.PositionM,B.PositionM,Hit.Time)+Offset)*100;
                    H.PredictedBodyHalfExtent=Query.HalfExtent*100;H.PredictedBodyRotation=Query.Orientation.Rotator();
                    Score.Reason=DescribeHazard(H,Settings.CollisionChannel)+FString::Printf(
                        TEXT(" velocity_mps=(%s) relative_velocity_mps=(%s) object_channel=%s uncertainty=%.2fm segment=[%.2f,%.2f]s; relative box sweep against component collision (translation-only prediction)"),
                        *Obstacle->VelocityMps.ToCompactString(),*(Obstacle->VelocityMps-O.VelocityMps).ToCompactString(),
                        *UEnum::GetValueAsString(Obstacle->Component->GetCollisionObjectType()),Settings.ObstacleUncertaintyMps*B.Time,A.Time,B.Time);
                    Score.ClearSeconds=A.Time;
                    // Both domains must agree. Rank an unsafe escape by its earliest actual hazard,
                    // not by whichever independent forecast happened to execute first.
                    if(!FixedScore.bClear && FixedScore.Hazard.PredictionSeconds<=Time)
                    { FixedScore.MinimumSeparation=Score.MinimumSeparation;return FixedScore; }
                    return Score;
                }
            }
        }
        FixedScore.MinimumSeparation=Score.MinimumSeparation;
        return FixedScore;
    };
    auto NominalScore=Evaluate(G,LandingForecast,LandingCorrectionSeconds);Status.RelevantMovingObstacles=NominalScore.RelevantMoving;
    RequestedPrediction=Points;SelectedPrediction.Reset();bRequestedPredictionClear=NominalScore.bClear;
    PredictionWorldSeconds=World->GetTimeSeconds();
    PredictionPurpose=O.bGround?TEXT("GROUND: fixed-geometry reaction/stop envelope; traffic follows commanded ground motion (not liftoff prediction)"):
        LandingForecast?TEXT("LANDING: final / flare / predicted gear contact / rollout"):TEXT("AIRBORNE: held guidance with response limits");
    Status.Hazard=NominalScore.Hazard;
    Status.RunwaySupportDecision=NominalScore.SupportDecision;
    Status.LandingForecastReason=LandingForecast?(NominalScore.Landing.bContact?NominalScore.Landing.Reason:TEXT("airborne:no_contact_within_horizon")):TEXT("not_landing_forecast");
    Status.PredictedTouchdownSeconds=NominalScore.Landing.ContactSeconds;
    Status.bPredictedSupportedTouchdown=NominalScore.Landing.bContact && !NominalScore.Landing.bRejected;
    Status.PredictedClearSeconds=NominalScore.ClearSeconds;
    const bool GroundDeparture=O.bGround && (Status.Phase==EAircraftAIPhase::TakeoffRoll || Status.Phase==EAircraftAIPhase::Rotate);
    if(GroundDeparture)
    {
        float Along,Across;AircraftAI::RunwayCoordinates(O.PositionM,RunwayThreshold,RunwayDirection,Along,Across);
        if(PlanningDue)
            IsRunwayCorridorClear(ActiveRunway,Status.bReverseRunway,false,Along,&DepartureCorridorReason,&DepartureCorridorHazard,ActiveRunwayOffsetM);
        const bool Blocked=!NominalScore.bClear || !DepartureCorridorReason.IsEmpty();
        if(Blocked)
        {
            Status.bGroundSafetyHold=true;Status.GroundClearSeconds=0;Status.GroundHazardSeconds+=Dt;
            Status.Hazard=!NominalScore.bClear?NominalScore.Hazard:DepartureCorridorHazard;
            const FString Why=!NominalScore.bClear?NominalScore.Reason:DepartureCorridorReason;
            Status.Safety=EAircraftAISafety::NoVerifiedPath;
            Status.Reason=FString::Printf(TEXT("Ground safety hold; braking until hazard clears (%.2fs blocked). %s"),Status.GroundHazardSeconds,*Why);
            Status.MissionHazard=Status.Hazard;Warn(Status.Reason);
        }
        else if(Status.bGroundSafetyHold)
        {
            Status.GroundHazardSeconds=0;Status.GroundClearSeconds+=Dt;
            Status.Safety=EAircraftAISafety::NoVerifiedPath;
            Status.Reason=FString::Printf(TEXT("Ground safety hold: path clear %.2f/%.2fs; braking until stable clearance."),
                Status.GroundClearSeconds,Settings.GroundHazardConfirmationSeconds);
            if(Status.GroundClearSeconds>=Settings.GroundHazardConfirmationSeconds)
            {
                const float Ratio=O.CAS>10?O.TAS/O.CAS:FMath::Sqrt(1.225f/FMath::Max(O.Density,0.01f));
                const float Required=AircraftAI::DepartureDistances(O.GroundSpeed,Settings.RotationSpeedCAS*Ratio,float(FVector::DotProduct(O.WindMps,RunwayDirection)),Settings).RequiredM();
                const float Remaining=FVector::Dist2D(ActiveRunway.Start,ActiveRunway.End)*0.01f-Along;
                Status.bGroundSafetyHold=false;
                if(Remaining<Required)
                {
                    Status.bGroundSafetyHold=true;Status.GroundClearSeconds=0;
                    Status.MissionReason=FString::Printf(TEXT("Ground hazard cleared, but departure remains held: remaining=%.1fm required=%.1fm after braking."),Remaining,Required);
                    Status.Reason=Status.MissionReason;Warn(Status.Reason);
                }
                else
                {
                    DirectIntegral.Y=RateIntegral.Y=0;
                    if(Status.Phase==EAircraftAIPhase::Rotate && O.CAS<Settings.RotationSpeedCAS)
                    {SetPhase(EAircraftAIPhase::TakeoffRoll);G.bForcePitch=false;G.PitchDegrees=O.PitchDegrees;G.ClimbMps=0;}
                    Status.Safety=EAircraftAISafety::None;Status.Reason=TEXT("Ground hazard cleared; verified remaining takeoff/stop performance, resuming departure.");
                }
            }
        }
        else {Status.GroundHazardSeconds=Status.GroundClearSeconds=0;}
        if(Status.bGroundSafetyHold || Status.Phase==EAircraftAIPhase::RejectedTakeoff)
        {G.ThrottleOverride=0;G.Afterburner=0;G.Brake=1;G.Airbrake=0;G.bForcePitch=true;G.PitchDegrees=0;}
        return;
    }
    Status.bGroundSafetyHold=false;Status.GroundHazardSeconds=Status.GroundClearSeconds=0;
    if(LandingForecast && !NominalScore.bClear)
    {
        // Each candidate is a temporary correction followed by landing guidance, never a held
        // escape relabeled as landing. Require verified contact AND the collision-checked rollout.
        const float Step=Settings.PredictionSeconds/Settings.PredictionSteps;
        const float Durations[]={Step,FMath::CeilToFloat(Settings.FlightPathResponseSeconds*0.5f/Step)*Step,
            FMath::CeilToFloat(Settings.FlightPathResponseSeconds/Step)*Step};
        const float BankLimit=FMath::Min(AircraftAI::FeasibleBank(Settings,O),Settings.AlignmentToleranceDegrees);
        const float Banks[]={0,-BankLimit,BankLimit};
        const float Climbs[]={0,Settings.MaximumClimbMps,-Settings.TouchdownSinkMps,G.ClimbMps*0.5f};
        bool Found=false;float BestCost=MAX_flt,BestDuration=0;FAircraftAIGuidance Correction=G;
        FPathScore CorrectionScore;TArray<FAircraftAITrajectoryPoint> CorrectionPoints;
        for(float Duration:Durations)for(float Bank:Banks)for(float Climb:Climbs)
        {
            auto Candidate=G;Candidate.BankDegrees=Bank;Candidate.ClimbMps=Climb;Candidate.bForcePitch=false;
            const auto Score=Evaluate(Candidate,true,Duration);
            if(!Score.bClear || !Score.Landing.bContact || Score.Landing.bRejected || !Points.Last().bGround)continue;
            const float Cost=FMath::Abs(Bank-G.BankDegrees)/FMath::Max(BankLimit,1.f)+
                FMath::Abs(Climb-G.ClimbMps)/Settings.MaximumClimbMps+Duration/Settings.FlightPathResponseSeconds;
            if(Found && Cost>=BestCost)continue;
            Found=true;BestCost=Cost;BestDuration=Duration;Correction=Candidate;CorrectionScore=Score;CorrectionPoints=Points;
        }
        if(Found)
        {
            G=Correction;RecoveryPower();LandingCorrectionSeconds=BestDuration;LandingCorrectionBank=G.BankDegrees;LandingCorrectionClimb=G.ClimbMps;
            EscapeSeconds=0;Status.bLandingCorrection=true;Status.Safety=EAircraftAISafety::Avoidance;
            Status.PredictedClearSeconds=CorrectionScore.ClearSeconds;Status.bPredictedSupportedTouchdown=true;
            Status.PredictedTouchdownSeconds=CorrectionScore.Landing.ContactSeconds;Status.LandingForecastReason=CorrectionScore.Landing.Reason;
            SelectedPrediction=MoveTemp(CorrectionPoints);bSelectedPredictionClear=true;
            Status.Reason=FString::Printf(TEXT("Landing preserved: correction bank=%.2fdeg climb=%.2fm/s duration=%.2fs; rejected_nominal=[%s] verified_touchdown=[%s]"),
                G.BankDegrees,G.ClimbMps,BestDuration,*NominalScore.Reason,*CorrectionScore.Landing.Reason);
            return;
        }
        // None of the bounded candidates proves a safe landing. General recovery/go-around below.
        LandingCorrectionSeconds=0;Status.bLandingCorrection=false;Points=RequestedPrediction;
    }
    if(NominalScore.bClear && EscapeSeconds<=0)
    {
        if(LandingForecast && LandingCorrectionSeconds>0)
        {
            Status.Safety=EAircraftAISafety::Avoidance;
            Status.Reason=FString::Printf(TEXT("Landing preserved: continuing verified correction for %.2fs; touchdown=[%s]"),
                LandingCorrectionSeconds,*NominalScore.Landing.Reason);
        }
        if(Status.Safety==EAircraftAISafety::None)Status.Reason=Status.MissionReason;
        return;
    }
    if(O.bGround)
    {
        if(!NominalScore.bClear)
        {
            G.ThrottleOverride=0;G.Brake=1;G.Airbrake=0;
            Status.Safety=EAircraftAISafety::NoVerifiedPath;
            Status.Reason=TEXT("Ground corridor unverified; braking while retaining the task. ")+NominalScore.Reason;Warn(Status.Reason);
        }
        return;
    }
    const float Limit=LowEnergy || AuthorityRecovery?0.f:AircraftAI::FeasibleBank(Settings,O);
    const float Climb=LowEnergy?FMath::Min(float(O.VelocityMps.Z),0.f):AuthorityRecovery?0.f:Settings.MaximumClimbMps;
    const FVector2D Actions[]={{EscapeBank,EscapeClimb},{0,Climb},{-Limit,0},{Limit,0},{-Limit,Climb},{Limit,Climb},
        {0,0},{-Limit*0.5f,0},{Limit*0.5f,0},{0,-Settings.MaximumClimbMps}};
    FAircraftAIGuidance Best=G;FPathScore BestScore=NominalScore;float BestProgress=-MAX_flt;
    TArray<FAircraftAITrajectoryPoint> BestPoints=Points;
    for(int32 Index=0;Index<UE_ARRAY_COUNT(Actions);++Index)
    {
        if(Index==0 && EscapeSeconds<=0)continue;
        auto Candidate=G;Candidate.BankDegrees=LowEnergy?0.f:Actions[Index].X;
        if(!LowEnergy)Candidate.bForcePitch=false; // An airborne avoidance climb owns pitch guidance.
        Candidate.ClimbMps=LowEnergy || AuthorityRecovery?Climb:Actions[Index].Y;
        auto Score=Evaluate(Candidate);
        const float Progress=-FMath::Abs(Candidate.BankDegrees-G.BankDegrees)-FMath::Abs(Candidate.ClimbMps-G.ClimbMps);
        // Fully clear trajectories outrank longer unsafe ones. Among clear paths prefer separation, then mission progress.
        const bool Better=Score.bClear!=BestScore.bClear?Score.bClear:
            (!Score.bClear?Score.ClearSeconds>BestScore.ClearSeconds:
                (Score.MinimumSeparation>BestScore.MinimumSeparation ||
                    (Score.MinimumSeparation==BestScore.MinimumSeparation && Progress>BestProgress)));
        if(Better || (Index==0 && Score.bClear && EscapeSeconds>0))
        { Best=Candidate;BestScore=Score;BestProgress=Progress;BestPoints=Points; }
        if(Index==0 && Score.bClear && EscapeSeconds>0)break;
    }
    G=Best;RecoveryPower();Status.PredictedClearSeconds=BestScore.ClearSeconds;
    SelectedPrediction=MoveTemp(BestPoints);bSelectedPredictionClear=BestScore.bClear;
    if(!LowEnergy && !AuthorityRecovery)
    {
        const bool Changed=!FMath::IsNearlyEqual(EscapeBank,G.BankDegrees) || !FMath::IsNearlyEqual(EscapeClimb,G.ClimbMps);
        EscapeBank=G.BankDegrees;EscapeClimb=G.ClimbMps;
        // Retaining a clear escape must not restart its timer every sensing pass: that prevents mission re-entry forever.
        if(!NominalScore.bClear || Changed)EscapeSeconds=Settings.EscapeHoldSeconds;
        Status.Safety=BestScore.bClear?EAircraftAISafety::Avoidance:EAircraftAISafety::NoVerifiedPath;
        Status.Reason=FString::Printf(TEXT("%s requested_path=[%s] selected_bank=%.1fdeg selected_climb=%.1fm/s verified_horizon=%.2fs%s"),
            BestScore.bClear?TEXT("Following verified escape."):TEXT("No verified path; maximizing time to collision."),
            NominalScore.bClear?TEXT("Clear; retaining escape hysteresis"):*NominalScore.Reason,G.BankDegrees,G.ClimbMps,BestScore.ClearSeconds,
            BestScore.bClear?TEXT(""):*(TEXT(" best_path=[")+BestScore.Reason+TEXT("]")));
    }
    else if(!NominalScore.bClear)Status.Reason+=TEXT(" Collision constraint: ")+NominalScore.Reason;
    if(!BestScore.bClear)Warn(Status.Reason); // Environmental danger suspends, never fails/cancels the task.
    if(MissionSerial!=UpdateSerial)return;
    if(Status.Phase==EAircraftAIPhase::Final || Status.Phase==EAircraftAIPhase::Flare)
    {
        LandingCorrectionSeconds=0;Status.bLandingCorrection=false;
        Status.MissionReason=Status.Reason;Status.MissionHazard=Status.Hazard;
        SetPhase(EAircraftAIPhase::GoAround);bResumeLanding=true;CruiseWorldAltitudeM=O.PositionM.Z+Settings.ClimbOutHeightM;
        if(!LowEnergy){G.ThrottleOverride=1;G.Afterburner=Settings.bUseAfterburnerOnDeparture?1.f:0.f;}
    }
    Route.Reset();
}
