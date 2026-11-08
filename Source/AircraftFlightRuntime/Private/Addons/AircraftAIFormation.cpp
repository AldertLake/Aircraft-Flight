// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAIController.h"
#include "Addons/AircraftAIGuidance.h"
#include "Aircraft/AircraftComponent.h"
#include "Atmosphere/PhysicsAtmosphere.h"
#include "Components/PrimitiveComponent.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "PhysicsEngine/BodyInstance.h"

namespace AircraftAI
{
float FormationCAS(const FAircraftAIObservation& O,float TAS)
{
    return float(ComputeCalibratedAirspeed_Internal(ComputePitotImpactPressure_Internal(O.StaticPressurePa,TAS/O.SoundSpeedMps)));
}
float FormationTAS(const FAircraftAIObservation& O,float CAS)
{
    // Monotonic pitot relation, including the supersonic branch. Bounded GT-only inversion.
    float Low=0,High=FMath::Max(O.SoundSpeedMps,CAS);
    for(int32 I=0;I<16 && FormationCAS(O,High)<CAS;++I)High*=2;
    for(int32 I=0;I<32;++I)
    {
        const float Mid=(Low+High)*0.5f;
        if(FormationCAS(O,Mid)<CAS)Low=Mid;else High=Mid;
    }
    return (Low+High)*0.5f;
}
bool ValidateFormationSettings(const FAircraftAIFormationSettings& F,float MinimumRangeM,float MaximumRangeM,FString& Reason)
{
    if(!FMath::IsFinite(MinimumRangeM) || !FMath::IsFinite(MaximumRangeM) || MinimumRangeM<=0 || MaximumRangeM<=MinimumRangeM)
        Reason=TEXT("Formation ranges require finite metres with 0 < minimum < maximum.");
    else if(F.AngleRangeDegrees.ContainsNaN() || F.AngleRangeDegrees.X < -180 || F.AngleRangeDegrees.Y > 180 || F.AngleRangeDegrees.X>F.AngleRangeDegrees.Y)
        Reason=TEXT("Formation angle bounds require finite -180 <= X <= Y <= 180 degrees.");
    else if(F.HeightOffsetRangeM.ContainsNaN() || F.HeightOffsetRangeM.X>F.HeightOffsetRangeM.Y)
        Reason=TEXT("Formation height offsets require finite metres with X <= Y.");
    else if(F.HeightOffsetRangeM.X>=MaximumRangeM || F.HeightOffsetRangeM.Y<=-MaximumRangeM)
        Reason=TEXT("Formation height and distance bands have no feasible horizontal separation.");
    else if(!FMath::IsFinite(F.UnmatchableTimeoutSeconds) || F.UnmatchableTimeoutSeconds<0)
        Reason=TEXT("Formation timeout must be finite and nonnegative.");
    else if(!FMath::IsFinite(F.RejoinResponseSeconds) || F.RejoinResponseSeconds<=0 || !FMath::IsFinite(F.SpeedResponseSeconds) || F.SpeedResponseSeconds<=0)
        Reason=TEXT("Formation response times must be finite and positive.");
    else {Reason.Reset();return true;}
    return false;
}
static float RegionBearing(const FVector& Local,const FAircraftAIFormationSettings& F)
{
    float Angle=FMath::RadiansToDegrees(FMath::Atan2(float(Local.Y),float(Local.X)));
    // Both representations of directly astern describe the same bearing.
    if(Angle==180.f && F.AngleRangeDegrees.X==-180)Angle=-180;
    if(Angle==-180.f && F.AngleRangeDegrees.Y==180)Angle=180;
    return Angle;
}
static double RecoverCoordinate(double Value,double Low,double High,bool bCenter)
{
    const double Mid=(Low+High)*.5,HalfWidth=(High-Low)*.5;
    if(bCenter || HalfWidth==0)return Mid;
    const double Boundary=FMath::Clamp(Value,Low,High),Penetration=FMath::Abs(Value-Boundary);
    // Continuous boundary feedback: a larger forecast violation aims further inside the band.
    // Width determines the recovery reserve; there is no extra tolerance or physical clamp.
    return Boundary+(Mid-Boundary)*Penetration/(HalfWidth+Penetration);
}
FVector FormationRegionOffset(const FVector& Local,float MinimumRangeM,float MaximumRangeM,const FAircraftAIFormationSettings& F,bool bCenter,const FVector& CenterAxes)
{
    const double LowHeight=FMath::Max(F.HeightOffsetRangeM.X,-double(MaximumRangeM));
    const double HighHeight=FMath::Min(F.HeightOffsetRangeM.Y,double(MaximumRangeM));
    double Height=RecoverCoordinate(Local.Z,LowHeight,HighHeight,bCenter || CenterAxes.Z!=0);
    if(FMath::Abs(Height)>=MaximumRangeM)Height=(LowHeight+HighHeight)*.5;
    const double MinimumRadius=FMath::Max(double(MinimumRangeM),FMath::Abs(Height));
    const double Radius=RecoverCoordinate(Local.Size(),MinimumRadius,MaximumRangeM,bCenter || CenterAxes.X!=0 || Local.Size2D()<UE_DOUBLE_SMALL_NUMBER);
    double Angle=RegionBearing(Local,F);
    if(bCenter || CenterAxes.Y!=0)Angle=(F.AngleRangeDegrees.X+F.AngleRangeDegrees.Y)*.5;
    else if(Angle<F.AngleRangeDegrees.X || Angle>F.AngleRangeDegrees.Y)
    {
        const double Boundary=FMath::Abs(FMath::FindDeltaAngleDegrees(Angle,F.AngleRangeDegrees.X))<=FMath::Abs(FMath::FindDeltaAngleDegrees(Angle,F.AngleRangeDegrees.Y))?F.AngleRangeDegrees.X:F.AngleRangeDegrees.Y;
        const double Mid=(F.AngleRangeDegrees.X+F.AngleRangeDegrees.Y)*.5,HalfWidth=(F.AngleRangeDegrees.Y-F.AngleRangeDegrees.X)*.5;
        const double Penetration=FMath::Abs(FMath::FindDeltaAngleDegrees(Angle,Boundary));
        Angle=HalfWidth>0?Boundary+(Mid-Boundary)*Penetration/(HalfWidth+Penetration):Mid;
    }
    const double Horizontal=FMath::Sqrt(FMath::Max(0.,Radius*Radius-Height*Height));
    return FVector(Horizontal*FMath::Cos(FMath::DegreesToRadians(Angle)),Horizontal*FMath::Sin(FMath::DegreesToRadians(Angle)),Height);
}
FAircraftAIFormationSolution FormationGuidance(const FAircraftAIObservation& O,const FAircraftAIFormationMotion& Target,
    float MinimumRangeM,float MaximumRangeM,const FAircraftAISettings& S,const FAircraftAIFormationSettings& Formation,bool bJoined,FVector* RecoverySides)
{
    FAircraftAIFormationSolution Result;
    const FVector Right(-Target.Heading.Y,Target.Heading.X,0),Omega(0,0,Target.HeadingRateRadians);
    FVector GuidanceVelocity=Target.VelocityMps;
    if(Target.bUseMeanVerticalVelocity)GuidanceVelocity.Z=Target.MeanVerticalVelocityMps;
    const auto ToLocal=[&](const FVector& V){return FVector(FVector::DotProduct(V,Target.Heading),FVector::DotProduct(V,Right),V.Z);};
    const auto ToWorld=[&](const FVector& V){return Target.Heading*V.X+Right*V.Y+FVector::UpVector*V.Z;};
    const auto Inside=[&](const FVector& V)
    {
        const float Bearing=RegionBearing(V,Formation);
        return V.Size()>=MinimumRangeM && V.Size()<=MaximumRangeM && V.Size2D()>UE_DOUBLE_SMALL_NUMBER &&
            Bearing>=Formation.AngleRangeDegrees.X && Bearing<=Formation.AngleRangeDegrees.Y &&
            V.Z>=Formation.HeightOffsetRangeM.X && V.Z<=Formation.HeightOffsetRangeM.Y;
    };
    const FVector Relative=O.PositionM-Target.PositionM,Local=ToLocal(Relative);
    const FVector RegionVelocity=GuidanceVelocity+FVector::CrossProduct(Omega,Relative);
    const FVector RelativeVelocity=O.VelocityMps-RegionVelocity;
    FVector Predicted=Local+ToLocal(RelativeVelocity)*Formation.SpeedResponseSeconds;
    // Height capture matches the vertical-speed response rather than the slower navigation-altitude loop.
    // Reserve both response intervals before a boundary departure.
    Predicted.Z=Local.Z+RelativeVelocity.Z*(S.FlightPathResponseSeconds+S.FlightPathResponseSeconds);
    FVector CenterAxes=FVector::ZeroVector;
    if(RecoverySides)
    {
        if(!bJoined)*RecoverySides=FVector::ZeroVector;
        else
        {
            // Complete an interior capture after a predicted departure. This avoids settling
            // on a boundary where small real disturbances repeatedly leave the authored band.
            const auto Capture=[](double Value,double Low,double High,double& Side)
            {
                const double Error=Value-(Low+High)*.5;
                if(Side!=0 && Side*Error<=0)Side=0;
                if(Side==0 && (Value<Low || Value>High))Side=FMath::Sign(Error);
            };
            Capture(Predicted.Size(),MinimumRangeM,MaximumRangeM,RecoverySides->X);
            const double MidAngle=(Formation.AngleRangeDegrees.X+Formation.AngleRangeDegrees.Y)*.5;
            const double AngleError=FMath::FindDeltaAngleDegrees(MidAngle,double(RegionBearing(Predicted,Formation)));
            Capture(AngleError,Formation.AngleRangeDegrees.X-MidAngle,Formation.AngleRangeDegrees.Y-MidAngle,RecoverySides->Y);
            Capture(Predicted.Z,Formation.HeightOffsetRangeM.X,Formation.HeightOffsetRangeM.Y,RecoverySides->Z);
        }
        CenterAxes=*RecoverySides;
    }
    const FVector AimLocal=FormationRegionOffset(bJoined?Predicted:Local,MinimumRangeM,MaximumRangeM,Formation,!bJoined,CenterAxes);
    const FVector Offset=ToWorld(AimLocal);
    const FVector Error=ToWorld(AimLocal-(bJoined?Predicted:Local));
    // In-band feedback has zero position correction until the response forecast leaves a band.
    const FVector MotionOffset=bJoined?Relative:Offset;
    const FVector SlotVelocity=GuidanceVelocity+FVector::CrossProduct(Omega,MotionOffset);
    const FVector SlotAcceleration=Target.AccelerationMps2+
        FVector::CrossProduct(FVector(0,0,Target.HeadingAccelerationRadians),MotionOffset)+
        FVector::CrossProduct(Omega,FVector::CrossProduct(Omega,MotionOffset));
    const FVector Along=SlotVelocity.GetSafeNormal2D();
    // Relative-speed feedback follows the first-order plant critical-damping gain, including in-band motion matching.
    const float VelocityGain=FMath::Max(0.f,2.f*FMath::Sqrt(Formation.SpeedResponseSeconds/Formation.RejoinResponseSeconds)-1.f);
    FVector DesiredVelocity=SlotVelocity+Error/Formation.RejoinResponseSeconds+
        Along*(FVector::DotProduct(SlotVelocity-O.VelocityMps,Along)*VelocityGain+
            FVector::DotProduct(SlotAcceleration,Along)*S.PlanningPeriodSeconds);
    // Extrapolate the smoothed target motion through one planning interval.
    // Vertical acceleration is filtered twice so rigid-body heave cannot dominate capture.
    DesiredVelocity.Z=SlotVelocity.Z+SlotAcceleration.Z*S.PlanningPeriodSeconds+Error.Z/S.FlightPathResponseSeconds+
        (SlotVelocity.Z-O.VelocityMps.Z);
    const FVector DesiredAirVelocity=DesiredVelocity-O.WindMps;
    const float MinimumCAS=S.StallSpeedCAS*S.StallMargin;
    const float Speed=FMath::Clamp(FormationCAS(O,DesiredAirVelocity.Size()),MinimumCAS,S.MaximumSpeedCAS);
    auto G=GuideTo(O,O.PositionM+DesiredVelocity*S.GuidanceResponseSeconds,Speed,S);
    const FVector AirCourse=DesiredAirVelocity.GetSafeNormal2D();
    const float FeedForwardAcceleration=FVector::DotProduct(SlotAcceleration,FVector(-AirCourse.Y,AirCourse.X,0));
    const float BankLimit=FeasibleBank(S,O);
    const float LateralAcceleration=O.Gravity*FMath::Tan(FMath::DegreesToRadians(G.BankDegrees))+FeedForwardAcceleration;
    G.BankDegrees=FMath::Clamp(FMath::RadiansToDegrees(FMath::Atan2(LateralAcceleration,O.Gravity)),-BankLimit,BankLimit);
    G.ClimbMps=FMath::Clamp(float(DesiredVelocity.Z),-S.MaximumClimbMps,S.MaximumClimbMps);
    G.TargetM=Target.PositionM+Offset;G.Flap=0;G.bFormationSpeedPrediction=G.bFormationPowerControl=true;
    G.FormationSpeedResponseSeconds=Formation.SpeedResponseSeconds;
    G.Airbrake=FMath::Clamp((O.CAS-Speed)*S.SpeedKp,0.f,1.f);
    Result.Guidance=G;Result.RangeM=Relative.Size();Result.SlotErrorM=Error.Size();
    Result.BearingDegrees=RegionBearing(Local,Formation);Result.HeightOffsetM=Local.Z;Result.RelativeVelocityMps=RelativeVelocity;
    Result.bWithinRange=Result.RangeM>=MinimumRangeM && Result.RangeM<=MaximumRangeM;
    Result.bWithinAngle=Local.Size2D()>UE_DOUBLE_SMALL_NUMBER && Result.BearingDegrees>=Formation.AngleRangeDegrees.X && Result.BearingDegrees<=Formation.AngleRangeDegrees.Y;
    Result.bWithinHeight=Local.Z>=Formation.HeightOffsetRangeM.X && Local.Z<=Formation.HeightOffsetRangeM.Y;
    Result.bPredictedWithin=Inside(Predicted);
    Result.ClosingSpeedMps=-FVector::DotProduct(O.VelocityMps-Target.VelocityMps,Relative.GetSafeNormal());
    const FVector SteadyOffset=ToWorld(FormationRegionOffset(Local,MinimumRangeM,MaximumRangeM,Formation,false));
    const FVector SteadyVelocity=Target.VelocityMps+FVector::CrossProduct(Omega,SteadyOffset);
    const float SlotCAS=FormationCAS(O,(SteadyVelocity-O.WindMps).Size());
    const FVector SteadyCourse=(SteadyVelocity-O.WindMps).GetSafeNormal2D();
    // Feasibility describes sustained motion, not transient angular acceleration/noise.
    const FVector SteadyTurnAcceleration=FVector::CrossProduct(Omega,Target.VelocityMps)+FVector::CrossProduct(Omega,FVector::CrossProduct(Omega,SteadyOffset));
    const float SteadyAcceleration=FVector::DotProduct(SteadyTurnAcceleration,FVector(-SteadyCourse.Y,SteadyCourse.X,0));
    const float RequiredBank=FMath::Abs(FMath::RadiansToDegrees(FMath::Atan2(SteadyAcceleration,O.Gravity)));
    auto Steady=O;Steady.CAS=SlotCAS;
    if(SlotCAS<MinimumCAS || SlotCAS>S.MaximumSpeedCAS)
        Result.Reason=FString::Printf(TEXT("Region CAS %.2fm/s outside [%.2f, %.2f]"),SlotCAS,MinimumCAS,S.MaximumSpeedCAS);
    else if(FMath::Abs(SteadyVelocity.Z)>S.MaximumClimbMps)
        Result.Reason=TEXT("Region vertical speed exceeds aircraft climb/descent envelope");
    else if(RequiredBank>FeasibleBank(S,Steady))
        Result.Reason=TEXT("Region turn exceeds aircraft bank/load envelope");
    Result.bMatchable=Result.Reason.IsEmpty();return Result;
}
}

bool UAircraftAIController::SampleFormationTarget(AActor* Target,FAircraftAIFormationMotion& Motion,FString& Reason) const
{
    if(!IsValid(Target) || Target->IsActorBeingDestroyed() || Target==GetOwner() || Target->GetWorld()!=GetWorld())
    {Reason=TEXT("Formation target is missing, destroyed, self, or in another world.");return false;}
    FTransform Pose=Target->GetActorTransform();
    Motion.VelocityMps=Target->GetVelocity()*0.01;
    const UPrimitiveComponent* Root=Cast<UPrimitiveComponent>(Target->GetRootComponent());
    // Aircraft Blueprints can have a non-simulating scene root above the flight mesh. Match
    // our own Observe() reference body rather than following that stale actor transform.
    TInlineComponentArray<UAircraftComponent*> Aircraft;Target->GetComponents(Aircraft);
    Aircraft.RemoveAll([](const auto* C){return !IsValid(C) || !C->IsRegistered();});
    if(Aircraft.Num()>1){Reason=TEXT("Formation target has ambiguous aircraft movement components.");return false;}
    if(Aircraft.Num()==1)
    {
        Root=Aircraft[0]->GetMesh();
        if(!IsValid(Root) || !Root->IsSimulatingPhysics(NAME_None))
        {Reason=TEXT("Formation target aircraft has no simulating flight mesh.");return false;}
    }
    if(IsValid(Root) && Root->IsSimulatingPhysics(NAME_None))
    {
        const auto* Body=Root->GetBodyInstance(NAME_None);
        if(!Body || !Body->IsValidBodyInstance())
        {Reason=TEXT("Formation target physics root is unavailable.");return false;}
        Pose=Body->GetUnrealWorldTransform();Motion.VelocityMps=Root->GetPhysicsLinearVelocity(NAME_None)*0.01;
    }
    Motion.PositionM=Pose.GetLocation()*0.01;
    if(Motion.PositionM.ContainsNaN() || Motion.VelocityMps.ContainsNaN() || Pose.GetRotation().ContainsNaN() ||
        !FMath::IsFinite(float(Motion.VelocityMps.Size())))
    {Reason=TEXT("Formation target position, velocity or orientation is non-finite.");return false;}
    Motion.Heading=Pose.GetRotation().GetForwardVector().GetSafeNormal2D();
    if(Motion.Heading.IsNearlyZero())
        Motion.Heading=bFormationSampleValid && ActiveMission.FormationTarget.Get()==Target?FormationHeading:FVector::ForwardVector;
    return true;
}

FAircraftAICommandResult UAircraftAIController::FlyInFormation(AActor* Target,float MinimumRangeM,float MaximumRangeM)
{
    FAircraftAIObservation O;auto Result=Prepare(O);if(!Result.bAccepted)return Result;
    if(O.bGround || O.bWheelSupport)return Reject(TEXT("Formation requires an airborne aircraft; take off first."));
    FString Reason;
    if(!AircraftAI::ValidateFormationSettings(FormationSettings,MinimumRangeM,MaximumRangeM,Reason))return Reject(Reason);
    if(!FMath::IsFinite(O.StaticPressurePa) || O.StaticPressurePa<=0 || !FMath::IsFinite(O.SoundSpeedMps) || O.SoundSpeedMps<=0)
        return Reject(TEXT("Formation requires valid atmospheric pressure and speed of sound."));
    FAircraftAIFormationMotion TargetMotion;
    if(!SampleFormationTarget(Target,TargetMotion,Reason))return Reject(Reason);
    Acquire(EAircraftAIPhase::Formation,O);
    CommitMission(EAircraftAIMissionKind::Formation,true,Target,MinimumRangeM,MaximumRangeM);
    FormationRecoverySides=FVector::ZeroVector;
    bFormationJoined=false;bFormationDerivativeReady=false;FormationAccelerationMps2=FVector::ZeroVector;FormationHeadingAcceleration=0;
    FormationPositionM=TargetMotion.PositionM;FormationVelocityMps=TargetMotion.VelocityMps;
    FormationTargetVerticalMps=TargetMotion.VelocityMps.Z;bFormationFollowerSampleValid=false;
    FormationHeading=TargetMotion.Heading;FormationHeadingRate=FormationUnmatchableSeconds=0;bFormationSampleValid=true;
    Status.FormationTarget=Target;
    FAircraftAIGuidance G;UpdateFormation(O,G);Status.TargetLocation=G.TargetM*100;Status.TargetSpeedCAS=G.SpeedCAS;
    return Result;
}

bool UAircraftAIController::RefreshFormationTarget(float Dt,FString& Reason)
{
    FAircraftAIFormationMotion Sample;
    if(!SampleFormationTarget(ActiveMission.FormationTarget.Get(),Sample,Reason))return false;
    if(!AircraftAI::ValidateFormationSettings(FormationSettings,ActiveMission.FormationMinimumRangeM,ActiveMission.FormationMaximumRangeM,Reason))return false;
    const bool Derivative=bFormationDerivativeReady && Dt<=Settings.MaximumControlDeltaSeconds && Status.Safety!=EAircraftAISafety::DegradedSensors && !Status.bUsingDefaultBehavior;
    const float Rate=Derivative?FMath::Atan2(float(FormationHeading.X*Sample.Heading.Y-FormationHeading.Y*Sample.Heading.X),
        float(FVector::DotProduct(FormationHeading,Sample.Heading)))/Dt:0.f;
    // The rotating region follows mean heading motion at the aircraft bank-response bandwidth.
    // High-frequency body yaw must not demand orbital acceleration at formation radius.
    const float AngularResponse=Settings.BankResponseSeconds+Settings.PlanningRateResponseSeconds;
    const float Response=FMath::IsFinite(AngularResponse) && AngularResponse>0?AngularResponse:Dt;
    const float Weight=1.f-FMath::Exp(-Dt/Response);
    const FVector Acceleration=Derivative?(Sample.VelocityMps-FormationVelocityMps)/Dt:FVector::ZeroVector;
    const float NewHeadingRate=Derivative?FMath::Lerp(FormationHeadingRate,Rate,Weight):0.f;
    const float AngularAcceleration=Derivative?(NewHeadingRate-FormationHeadingRate)/Dt:0.f;
    // Resolve mean flight-path acceleration rather than feeding high-frequency rigid-body motion into pilot demands.
    const float LinearResponse=FMath::IsFinite(Settings.FlightPathResponseSeconds) && Settings.FlightPathResponseSeconds>0?Settings.FlightPathResponseSeconds:Response;
    const float LinearWeight=1.f-FMath::Exp(-Dt/LinearResponse);
    const float PreviousVerticalMps=FormationTargetVerticalMps;
    FormationTargetVerticalMps=Derivative?FMath::Lerp(FormationTargetVerticalMps,float(Sample.VelocityMps.Z),LinearWeight):float(Sample.VelocityMps.Z);
    const float MeanVerticalAcceleration=Derivative?(FormationTargetVerticalMps-PreviousVerticalMps)/Dt:0.f;
    const float PreviousVerticalAcceleration=FormationAccelerationMps2.Z;
    if(!Derivative)bFormationFollowerSampleValid=false;
    FormationAccelerationMps2=Derivative?FMath::Lerp(FormationAccelerationMps2,Acceleration,LinearWeight):FVector::ZeroVector;
    FormationAccelerationMps2.Z=Derivative?FMath::Lerp(PreviousVerticalAcceleration,MeanVerticalAcceleration,LinearWeight):0.f;
    FormationHeadingAcceleration=Derivative?FMath::Lerp(FormationHeadingAcceleration,AngularAcceleration,Weight):0.f;
    FormationHeadingRate=NewHeadingRate;
    bFormationDerivativeReady=true;
    FormationPositionM=Sample.PositionM;FormationVelocityMps=Sample.VelocityMps;FormationHeading=Sample.Heading;bFormationSampleValid=true;
    return true;
}
void UAircraftAIController::ClearFormation()
{
    FormationPositionM=FormationVelocityMps=FormationAccelerationMps2=FVector::ZeroVector;
    FormationRecoverySides=FVector::ZeroVector;
    FormationTargetVerticalMps=FormationFollowerVerticalMps=0;bFormationFollowerSampleValid=false;
    FormationHeadingAcceleration=0;bFormationDerivativeReady=bFormationJoined=bFormationPowerActive=false;FormationPowerIntegral=0;
    FormationHeading=FVector::ForwardVector;FormationHeadingRate=FormationUnmatchableSeconds=0;
    bFormationSampleValid=false;bFormationMatchable=true;
    Status.FormationTarget.Reset();Status.FormationRangeM=Status.FormationSlotErrorM=Status.FormationClosingSpeedMps=Status.FormationUnmatchableSeconds=0;
    Status.bWithinFormationRange=Status.bWithinFormationAngle=Status.bWithinFormationHeight=Status.bInFormation=false;
    Status.FormationBearingDegrees=Status.FormationHeightOffsetM=0;Status.FormationRelativeVelocityMps=FVector::ZeroVector;Status.FormationMatchReason.Reset();
}
void UAircraftAIController::BreakFormation(const FString& Reason)
{
    CancelMission();bResumeWhenSensorsRecover=false;
    Status.MissionReason=Reason;
    EnterDefaultBehavior(Reason);
}
void UAircraftAIController::UpdateFormation(const FAircraftAIObservation& O,FAircraftAIGuidance& G,float Dt)
{
    if(!bFormationSampleValid)return;
    FAircraftAIFormationMotion Motion;Motion.PositionM=FormationPositionM;Motion.VelocityMps=FormationVelocityMps;
    Motion.Heading=FormationHeading;Motion.HeadingRateRadians=FormationHeadingRate;Motion.AccelerationMps2=FormationAccelerationMps2;Motion.HeadingAccelerationRadians=FormationHeadingAcceleration;
    if(!bFormationFollowerSampleValid || Dt<=0)FormationFollowerVerticalMps=O.VelocityMps.Z;
    else FormationFollowerVerticalMps=FMath::Lerp(FormationFollowerVerticalMps,float(O.VelocityMps.Z),1.f-FMath::Exp(-Dt/Settings.FlightPathResponseSeconds));
    bFormationFollowerSampleValid=true;
    auto GuidanceObservation=O;GuidanceObservation.VelocityMps.Z=FormationFollowerVerticalMps;Motion.MeanVerticalVelocityMps=FormationTargetVerticalMps;Motion.bUseMeanVerticalVelocity=true;
    const auto Solution=AircraftAI::FormationGuidance(GuidanceObservation,Motion,ActiveMission.FormationMinimumRangeM,ActiveMission.FormationMaximumRangeM,Settings,FormationSettings,bFormationJoined,&FormationRecoverySides);
    G=Solution.Guidance;bFormationMatchable=Solution.bMatchable;
    Status.FormationTarget=ActiveMission.FormationTarget;Status.FormationRangeM=Solution.RangeM;
    Status.FormationSlotErrorM=Solution.SlotErrorM;
    Status.FormationClosingSpeedMps=-FVector::DotProduct(O.VelocityMps-FormationVelocityMps,(O.PositionM-FormationPositionM).GetSafeNormal());
    Status.bWithinFormationRange=Solution.bWithinRange;Status.bWithinFormationAngle=Solution.bWithinAngle;Status.bWithinFormationHeight=Solution.bWithinHeight;
    Status.bInFormation=Solution.bWithinRange && Solution.bWithinAngle && Solution.bWithinHeight;
    Status.FormationBearingDegrees=Solution.BearingDegrees;Status.FormationHeightOffsetM=Solution.HeightOffsetM;Status.FormationRelativeVelocityMps=Solution.RelativeVelocityMps;
    bFormationJoined|=Status.bInFormation && Solution.bPredictedWithin;
    Status.FormationUnmatchableSeconds=FormationUnmatchableSeconds;Status.FormationMatchReason=Solution.Reason;
}
bool UAircraftAIController::UpdateFormationTimeout(const FAircraftAIObservation& O,float Dt,FAircraftAIGuidance& G)
{
    if(O.bGround || O.bWheelSupport)
    {BreakFormation(TEXT("Formation ended on observed ground contact."));return true;}
    if(Status.bMissionSuspended || Status.Safety!=EAircraftAISafety::None)return false;
    FormationUnmatchableSeconds=bFormationMatchable?0:FormationUnmatchableSeconds+Dt;
    Status.FormationUnmatchableSeconds=FormationUnmatchableSeconds;
    if(!bFormationMatchable && FormationUnmatchableSeconds>=FormationSettings.UnmatchableTimeoutSeconds)
    {BreakFormation(FString::Printf(TEXT("Formation matching timed out at %.2f/%.2fs: %s"),FormationUnmatchableSeconds,
        FormationSettings.UnmatchableTimeoutSeconds,*Status.FormationMatchReason));return true;}
    return false;
}
