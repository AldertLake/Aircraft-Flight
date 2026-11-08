// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAIGuidance.h"
#include "Controls/AircraftControlLawRuntime.h"
#include "UObject/UnrealType.h"
#include "Configuration/FlightConfiguration.h"
#include "CollisionQueryParams.h"

namespace AircraftAI
{
namespace
{
FAircraftBuiltInControlPolicy PilotPolicy(const FAircraftAIObservation& O)
{return O.NativePilot?O.NativePilot->Controls.NativePolicy:O.PilotPolicy;}
FAircraftControlPhysicsConfig ControlTuning(const FAircraftAIObservation& O)
{
    if(O.NativePilot)return O.NativePilot->Controls;
    FAircraftControlPhysicsConfig R;
    if(O.Controls)
    {
        R.bEnableAlphaProtection=O.Controls->bEnableAlphaProtection;
        R.AlphaMaximumRadians=O.Controls->AlphaMaximumRadians;
        R.PositiveGLimit=O.Controls->PositiveGLimit;
        R.NegativeGLimit=O.Controls->NegativeGLimit;
        R.MaxRollRate=O.Controls->MaxRollRate;
        R.MaxPitchRate=O.Controls->MaxPitchRate;
        R.MaxYawRate=O.Controls->MaxYawRate;
        R.ReferenceAuthoritySpeed=O.Controls->ReferenceAuthoritySpeed;
        R.MinControllableAirspeed=O.Controls->MinControllableAirspeed;
        R.bGLoadControlReduction=O.Controls->bGLoadControlReduction;
        R.GLoadAuthorityReductionOnset=O.Controls->GLoadAuthorityReductionOnset;
        R.GLoadAuthorityMinFraction=O.Controls->GLoadAuthorityMinFraction;
        R.CStarCrossoverSpeedMps=O.Controls->CStarCrossoverSpeedMps;
        R.CStarUSpeedGainPerMps=O.Controls->CStarUSpeedGainPerMps;
        R.TrimCalibratedAirspeedMps=O.Controls->TrimCalibratedAirspeedMps;
        R.TrimNormalLoadG=O.Controls->TrimNormalLoadG;
        R.PitchInputExponent=O.Controls->PitchInputExponent;
        R.RollInputExponent=O.Controls->RollInputExponent;
        R.YawInputExponent=O.Controls->YawInputExponent;
    }
    return R;
}
}

bool ValidateSettings(const FAircraftAISettings& S, FString& Reason)
{
    // Reject NaNs/infinities in every scalar, including future reflected settings.
    for (TFieldIterator<FFloatProperty> It(FAircraftAISettings::StaticStruct()); It; ++It)
        if (!FMath::IsFinite(It->GetPropertyValue_InContainer(&S)))
        { Reason = FString::Printf(TEXT("Non-finite AI setting: %s"), *It->GetName()); return false; }
    struct FRequiredSetting { const TCHAR* Path; double Value; };
    const FRequiredSetting Required[] = {
        {TEXT("Speeds.StallSpeedCAS"),S.StallSpeedCAS},
        {TEXT("Speeds.RotationSpeedCAS"),S.RotationSpeedCAS},
        {TEXT("Speeds.ClimbSpeedCAS"),S.ClimbSpeedCAS},
        {TEXT("Speeds.CruiseSpeedCAS"),S.CruiseSpeedCAS},
        {TEXT("Speeds.ApproachSpeedCAS"),S.ApproachSpeedCAS},
        {TEXT("Speeds.MaximumSpeedCAS"),S.MaximumSpeedCAS},
        {TEXT("Envelope.MaximumClimbMps"),S.MaximumClimbMps},
        {TEXT("Dimensions.BodyHalfExtentM.X"),S.BodyHalfExtentM.X},
        {TEXT("Dimensions.BodyHalfExtentM.Y"),S.BodyHalfExtentM.Y},
        {TEXT("Dimensions.BodyHalfExtentM.Z"),S.BodyHalfExtentM.Z},
        {TEXT("Dimensions.GroundDatumHeightM"),S.GroundDatumHeightM},
        {TEXT("Runway Performance.TakeoffAccelerationMps2"),S.TakeoffAccelerationMps2},
        {TEXT("Runway Performance.BrakingDecelerationMps2"),S.BrakingDecelerationMps2},
        {TEXT("Devices.RetractionSpeedCAS"),S.RetractionSpeedCAS},
        {TEXT("Devices.MaximumGearSpeedCAS"),S.MaximumGearSpeedCAS},
        {TEXT("Devices.MaximumFlapSpeedCAS"),S.MaximumFlapSpeedCAS}};
    TArray<FString> Missing;
    for (const auto& Field : Required) if (Field.Value <= 0)
        Missing.Add(FString::Printf(TEXT("%s=%g"),Field.Path,Field.Value));
    if (!Missing.IsEmpty())
    {
        Reason = FString::Printf(TEXT("Aircraft AI Controller > Settings: configure positive aircraft-specific values for %s. "
            "CAS is m/s; dimensions are m; acceleration/braking are m/s^2. See MD/Documentation/AI.md."),*FString::Join(Missing,TEXT(", ")));
        return false;
    }
    if(S.DirectNormalLoadKp<=0 || S.DirectNormalLoadKi<0)
    { Reason=TEXT("DirectNormalLoadKp must be positive and DirectNormalLoadKi nonnegative.");return false; }
    if (S.BodyHalfExtentM.ContainsNaN() || S.BodyCenterOffsetM.ContainsNaN() ||
        S.DirectRateKp.ContainsNaN() || S.DirectRateKi.ContainsNaN() || S.RateTrackingKi.ContainsNaN() || S.RateTrackingKi.GetMin()<0 ||
        S.BodyHalfExtentM.GetMin() <= 0 || S.DirectRateKp.GetMin() <= 0 || S.DirectRateKi.GetMin() < 0 ||
        S.GroundDatumHeightM + S.BodyCenterOffsetM.Z <= S.BodyHalfExtentM.Z)
    { Reason = TEXT("Invalid AI collision box, datum height, wingspan or Direct gains; body box must clear the runway on gear."); return false; }
    const float Positive[] = {S.BankResponseSeconds,S.GuidanceResponseSeconds,S.FlightPathResponseSeconds,S.AltitudeResponseSeconds,
        S.PlanningPeriodSeconds,S.PredictionSeconds,S.TelemetryTimeoutSeconds,S.StartupTelemetryTimeoutSeconds,S.MaximumControlDeltaSeconds,
        S.FinalLengthM,S.FlareHeightM,S.StabilizationHeightM,S.ClimbOutHeightM,S.RotationTimeSeconds,
        S.NavigationAcceptanceRadiusM,S.NavigationAltitudeToleranceM,S.PlanningRateResponseSeconds,S.WheelBrakeTransitionMps,S.StoppedSpeedMps,S.MaximumFinalSinkMps,S.TouchdownSinkMps,S.DiagnosticPeriodSeconds};
    for (float V : Positive) if (V <= 0) { Reason = TEXT("AI response times, planning and approach dimensions must be positive."); return false; }
    const float Nonnegative[] = {S.RunwayEndMarginM,S.GearExtensionSeconds,S.GearRetractionDelaySeconds,S.LandingGearExtensionHeightM,S.RetractionClearanceM,
        S.TouchdownDistanceM,S.TouchdownZoneLengthM,S.TouchdownSinkMps,S.MinimumTerrainClearanceM,S.CollisionMarginM,
        S.RunwaySurfaceToleranceM,S.ObstacleUncertaintyMps,S.MaximumObstacleSpeedMps,S.EscapeHoldSeconds,S.MaximumCrosswindMps,S.MaximumTailwindMps,
        S.GroundHazardConfirmationSeconds,S.SpeedKp,S.SpeedKi,S.SteeringHeadingKp,S.SteeringCrossTrackKp,S.SteeringYawDamping};
    for (float V : Nonnegative) if (V < 0) { Reason = TEXT("AI distances, tolerances and gains cannot be negative."); return false; }
    if (S.GuidanceResponseSeconds < 2*(S.BankResponseSeconds+S.PlanningRateResponseSeconds) ||
        S.StallMargin <= 1 || S.MaximumBankDegrees <= 0 || S.MaximumBankDegrees >= 80 ||
        S.MaximumPitchDegrees <= 0 || S.MaximumPitchDegrees >= 80 || S.RecoveryAoADegrees<0 ||
        S.RotationPitchDegrees<=0 || S.RotationPitchDegrees>S.MaximumPitchDegrees ||
        S.ApproachSpeedToleranceFraction<=0 || S.ApproachSpeedToleranceFraction>0.5f || S.FlareThrottle<0 || S.FlareThrottle>1 ||
        S.RotationSpeedCAS < S.StallSpeedCAS*S.StallMargin || S.ApproachSpeedCAS < S.StallSpeedCAS*S.StallMargin ||
        S.ClimbSpeedCAS < S.RotationSpeedCAS || S.CruiseSpeedCAS < S.ClimbSpeedCAS ||
        S.MaximumSpeedCAS <= S.CruiseSpeedCAS || S.MaximumSpeedCAS <= S.ApproachSpeedCAS ||
        S.RetractionSpeedCAS > S.ClimbSpeedCAS || S.MaximumGearSpeedCAS < S.ApproachSpeedCAS ||
        S.MaximumGearSpeedCAS < S.ClimbSpeedCAS || S.MaximumFlapSpeedCAS < S.ApproachSpeedCAS ||
        S.MaximumFlapSpeedCAS < S.RotationSpeedCAS || S.PredictionSteps < 8 || S.PredictionSteps > 64 ||
        S.MaximumRouteNodes < 8 || S.MaximumRouteNodes > 128 || S.MaximumMovingObstacles < 1 || S.MaximumMovingObstacles > 256 ||
        S.GlideSlopeDegrees <= 0 || S.GlideSlopeDegrees > 10 || S.AlignmentToleranceDegrees <= 0 || S.AlignmentToleranceDegrees > 30 ||
        S.StabilizationHeightM <= S.FlareHeightM || S.TouchdownSinkMps>S.MaximumFinalSinkMps || S.ClimbOutHeightM < S.RetractionClearanceM ||
        S.TakeoffFlap < 0 || S.TakeoffFlap > 1 || S.LandingFlap < 0 || S.LandingFlap > 1 ||
        S.CruiseThrottle < 0 || S.CruiseThrottle > 1)
    { Reason = TEXT("Inconsistent AI speed/envelope, device, approach or bounded planning settings."); return false; }
    if(S.LandingGearExtensionHeightM < S.StabilizationHeightM + S.MaximumFinalSinkMps*S.GearExtensionSeconds)
    { Reason=TEXT("LandingGearExtensionHeightM must reserve GearExtensionSeconds at MaximumFinalSinkMps above StabilizationHeightM.");return false; }
    if(int32(S.CollisionChannel)<0 || int32(S.CollisionChannel)>=ECC_MAX)
    { Reason=TEXT("AI Query Channel must be a valid collision channel.");return false; }
    for(const auto Channel:S.DynamicObstacleObjectChannels)
        if(!FCollisionObjectQueryParams::IsValidObjectQuery(Channel))
        { Reason=TEXT("DynamicObstacleObjectChannels must contain object channels, not trace channels.");return false; }
    Reason.Reset(); return true;
}
bool ReachedLocation(const FVector& Previous,const FVector& Current,const FVector& Goal,const FAircraftAISettings& S)
{
    if(Previous.ContainsNaN() || Current.ContainsNaN() || Goal.ContainsNaN())return false;
    const FVector P=Previous-Goal,D=Current-Previous;
    double Enter=0,Exit=1;
    // Intersect the horizontal circle with the vertical slab using the same segment time.
    const double A=D.X*D.X+D.Y*D.Y,B=P.X*D.X+P.Y*D.Y;
    const double C=P.X*P.X+P.Y*P.Y-FMath::Square(double(S.NavigationAcceptanceRadiusM));
    if(!FMath::IsFinite(A) || !FMath::IsFinite(B) || !FMath::IsFinite(C))return false;
    if(A>UE_DOUBLE_SMALL_NUMBER)
    {
        const double Discriminant=B*B-A*C;
        if(!FMath::IsFinite(Discriminant) || Discriminant<0)return false;
        const double Root=FMath::Sqrt(Discriminant);
        Enter=FMath::Max(Enter,(-B-Root)/A);Exit=FMath::Min(Exit,(-B+Root)/A);
    }
    else if(C>0)return false;
    if(FMath::Abs(D.Z)>UE_DOUBLE_SMALL_NUMBER)
    {
        const double T0=(-S.NavigationAltitudeToleranceM-P.Z)/D.Z,T1=(S.NavigationAltitudeToleranceM-P.Z)/D.Z;
        Enter=FMath::Max(Enter,FMath::Min(T0,T1));Exit=FMath::Min(Exit,FMath::Max(T0,T1));
    }
    else if(FMath::Abs(P.Z)>S.NavigationAltitudeToleranceM)return false;
    return Enter<=Exit;
}
FAircraftAIGearDecision GearCommand(const FAircraftAIObservation& O,const FAircraftAIGuidance& G,
    const FAircraftAISettings& S,bool bCurrentRetracted,bool bHeightValid,float Height,float AirborneSeconds)
{
    FAircraftAIGearDecision Result;Result.bRetracted=bCurrentRetracted;
    if(!O.bFresh || G.bPreserveDevices){Result.Reason=TEXT("Held: telemetry stale or control hitch");return Result;}
    if(!FMath::IsFinite(O.CAS) || O.CAS<0){Result.Reason=TEXT("Held: invalid airspeed");return Result;}
    const bool Down=G.bGearDown || O.bGround || O.bWheelSupport;
    if(Down && !bCurrentRetracted){Result.Reason=TEXT("Down: approach or ground command");return Result;}
    if(!Down && bCurrentRetracted){Result.Reason=TEXT("Up: retained until an extension command");return Result;}
    if(O.CAS>S.MaximumGearSpeedCAS){Result.Reason=TEXT("Held: above MaximumGearSpeedCAS");return Result;}
    if(Down){Result.bRetracted=false;Result.Reason=TEXT("Extending: approach or ground command");return Result;}
    if(!O.bGearUsable){Result.Reason=TEXT("Down: gear unavailable or damaged");return Result;}
    if(!FMath::IsFinite(AirborneSeconds) || AirborneSeconds<S.GearRetractionDelaySeconds)
    {Result.Reason=TEXT("Down: waiting for GearRetractionDelaySeconds");return Result;}
    if(!FMath::IsFinite(O.VelocityMps.Z) || O.VelocityMps.Z<0){Result.Reason=TEXT("Down: non-descending flight required");return Result;}
    if(O.CAS<S.RetractionSpeedCAS){Result.Reason=TEXT("Down: below RetractionSpeedCAS");return Result;}
    if(!bHeightValid || !FMath::IsFinite(Height)){Result.Reason=TEXT("Down: no valid surface height reference");return Result;}
    if(Height<S.RetractionClearanceM){Result.Reason=TEXT("Down: below RetractionClearanceM");return Result;}
    Result.bRetracted=true;Result.Reason=TEXT("Retracting: airborne, non-descending, height, delay and speed verified");return Result;
}
float WingspanM(const FAircraftAIObservation& O)
{ return O.Configuration?O.Configuration->Geometry.Wingspan_m:0.f; }
float MaximumAoADegrees(const FAircraftAIObservation& O)
{
    if(!O.Configuration || (!O.Controls && !O.NativePilot))return 0;
    const auto& A=O.Configuration->Aerodynamics;
    float Limit=A.StallAoA_Degrees;
    if(A.bEnableDynamicStall)Limit=FMath::Min(Limit,A.DynamicStallOnsetDegrees);
    const auto T=ControlTuning(O);
    if(!PilotPolicy(O).bArcadeRate && T.bEnableAlphaProtection)
        Limit=FMath::Min(Limit,FMath::RadiansToDegrees(T.AlphaMaximumRadians));
    return Limit;
}
float MaximumLoadG(const FAircraftAIObservation& O)
{
    if(!O.Configuration || (!O.Controls && !O.NativePilot))return 0;
    const float Structural=O.Configuration->Safety.MaxStructuralG_Positive;
    const auto P=PilotPolicy(O);
    return !P.bDirectSurface && !P.bArcadeRate?FMath::Min(Structural,ControlTuning(O).PositiveGLimit):Structural;
}
float MaximumRollRateDegrees(const FAircraftAIObservation& O)
{ return O.Controls || O.NativePilot?ControlTuning(O).MaxRollRate:0.f; }
bool ValidateAircraftConfiguration(const FAircraftAISettings& S,const FFlightConfiguration& C,FString& Reason,const FAircraftAIObservation* NativeObservation)
{
    FAircraftAIObservation O;if(NativeObservation)O=*NativeObservation;
    O.Configuration=&C;
    if(!O.NativePilot)
    {
        O.Controls=&C.Controls;
#if WITH_DEV_AUTOMATION_TESTS
        O.PilotPolicy=AircraftBuiltInPolicyFromLegacy(C.Controls.Law); // Isolated numerical fixtures only.
#endif
    }
    const float AoA=MaximumAoADegrees(O),Load=MaximumLoadG(O),Roll=MaximumRollRateDegrees(O),Span=WingspanM(O);
    if(!FMath::IsFinite(Span) || Span<=0 || Span<2*S.BodyHalfExtentM.Y)
    { Reason=TEXT("Flight configuration Geometry.Wingspan_m must be positive and cover the AI body-box width.");return false; }
    if(!FMath::IsFinite(AoA) || AoA<=S.RecoveryAoADegrees || AoA>=80 ||
        !FMath::IsFinite(Load) || Load<=1 || !FMath::IsFinite(Roll) || Roll<=0)
    { Reason=TEXT("Invalid flight-configuration AI limits: check stall/dynamic-stall/alpha limit, structural/FCS positive G and Controls.MaxRollRate.");return false; }
    Reason.Reset();return true;
}
bool ValidateRunway(const FAircraftAIRunway& R, FString& Reason)
{
    if (R.Name.IsNone() || R.Start.ContainsNaN() || R.End.ContainsNaN() || !FMath::IsFinite(R.WidthM) || R.WidthM <= 0 ||
        FVector::Dist2D(R.Start,R.End) < 100 || FMath::Abs(R.End.Z-R.Start.Z) > FVector::Dist2D(R.Start,R.End)*0.05)
    { Reason = TEXT("Runways require a unique name, finite endpoints, positive width and slope <= 5%."); return false; }
    return true;
}
float TurnRadius(float TAS, float Gravity, float BankDegrees)
{ return FMath::Square(TAS)/FMath::Max(Gravity*FMath::Tan(FMath::DegreesToRadians(FMath::Abs(BankDegrees))),0.001f); }
float FeasibleBank(const FAircraftAISettings& S, const FAircraftAIObservation& O)
{
    const float AvailableLoad = FMath::Min(MaximumLoadG(O), FMath::Square(O.CAS/FMath::Max(S.StallSpeedCAS*S.StallMargin,0.1f)));
    return FMath::Min(S.MaximumBankDegrees, FMath::RadiansToDegrees(FMath::Acos(1.f/FMath::Max(AvailableLoad,1.f))));
}
float StopDistance(float GroundSpeed, const FAircraftAISettings& S)
{ return FMath::Square(GroundSpeed)/(2*S.BrakingDecelerationMps2)+GroundSpeed*S.MaximumControlDeltaSeconds+S.RunwayEndMarginM; }
FAircraftAIDepartureDistances DepartureDistances(float GroundSpeed, float RotationTAS, float AlongWind, const FAircraftAISettings& S)
{
    // Continue to liftoff OR reject at rotation speed. These are alternative outcomes, not sequential legs.
    const float TargetGround = FMath::Max(GroundSpeed,RotationTAS+AlongWind);
    const float Acceleration = FMath::Max(0.f,FMath::Square(TargetGround)-FMath::Square(GroundSpeed))/(2*S.TakeoffAccelerationMps2);
    FAircraftAIDepartureDistances D;
    D.TakeoffM=Acceleration+TargetGround*S.RotationTimeSeconds+
        0.5f*S.TakeoffAccelerationMps2*FMath::Square(S.RotationTimeSeconds)+S.RunwayEndMarginM;
    D.AccelerateStopM=Acceleration+StopDistance(TargetGround,S);
    return D;
}
void RunwayCoordinates(const FVector& P, const FVector& T, const FVector& D, float& Along, float& Across)
{
    const FVector Horizontal = D.GetSafeNormal2D();
    Along = FVector::DotProduct(P-T,Horizontal);
    Across = FVector::DotProduct(P-T,FVector(-Horizontal.Y,Horizontal.X,0));
}
bool InsideAirspace(const FVector& P, const FAircraftAIAirspace& A, float MarginM)
{
    const FVector Local = FRotator(0,A.YawDegrees,0).UnrotateVector(P-A.Center*0.01);
    return FMath::Abs(Local.X) <= A.HalfSizeM.X-MarginM && FMath::Abs(Local.Y) <= A.HalfSizeM.Y-MarginM &&
        P.Z >= A.MinimumWorldAltitudeM+MarginM && P.Z <= A.MaximumWorldAltitudeM-MarginM;
}
bool ValidateAirspace(const FAircraftAIAirspace& A, const FAircraftAISettings& S,const FAircraftAIObservation& O,float CruiseTAS,FString& Reason)
{
    auto Cruise=O;Cruise.CAS=S.CruiseSpeedCAS;
    const float R=TurnRadius(CruiseTAS,O.Gravity,FeasibleBank(S,Cruise));
    const float Margin=WingspanM(O)+S.CollisionMarginM+CruiseTAS*S.GuidanceResponseSeconds;
    if (A.Center.ContainsNaN() || A.HalfSizeM.ContainsNaN() || !FMath::IsFinite(A.YawDegrees) ||
        !FMath::IsFinite(A.MinimumWorldAltitudeM) || !FMath::IsFinite(A.MaximumWorldAltitudeM) ||
        A.HalfSizeM.GetMin() < R+Margin || A.MaximumWorldAltitudeM-A.MinimumWorldAltitudeM < 2*S.CollisionMarginM+2*S.BodyHalfExtentM.Z)
    { Reason=TEXT("Patrol box must fit a full turn plus airframe/response margin and a positive altitude band."); return false; }
    return true;
}
FAircraftAIGuidance GuideTo(const FAircraftAIObservation& O, const FVector& Target, float Speed, const FAircraftAISettings& S)
{
    FAircraftAIGuidance G; G.TargetM=Target; G.SpeedCAS=Speed;
    const FVector Delta=Target-O.PositionM;
    const FVector Course=O.VelocityMps.GetSafeNormal2D();
    const FVector Forward=O.Orientation.GetForwardVector().GetSafeNormal2D();
    const FVector Actual=Course.IsNearlyZero()?Forward:Course;
    const FVector Desired=Delta.GetSafeNormal2D();
    const float Eta=FMath::Atan2(Actual.X*Desired.Y-Actual.Y*Desired.X,FVector::DotProduct(Actual,Desired));
    const float Lookahead=FMath::Max(FMath::Min(float(Delta.Size2D()),O.TAS*S.GuidanceResponseSeconds),
        FMath::Max(O.TAS*S.PlanningPeriodSeconds,1.f));
    const float Accel=2*FMath::Square(O.TAS)*FMath::Sin(Eta)/Lookahead;
    const float BankLimit=FeasibleBank(S,O);
    // At the exact antipode sin(eta)=0; commit to a deterministic right turn instead of flying away forever.
    const float Bank=FMath::Abs(Eta)>UE_PI*0.75f?BankLimit:FMath::RadiansToDegrees(FMath::Atan2(Accel,O.Gravity));
    G.BankDegrees=FMath::Clamp(Bank,-BankLimit,BankLimit);
    G.ClimbMps=FMath::Clamp(float(Delta.Z)/S.AltitudeResponseSeconds,-S.MaximumClimbMps,S.MaximumClimbMps);
    return G;
}
FAircraftAIGuidance PatrolGuidance(const FAircraftAIObservation& O,const FAircraftAIAirspace& A,const FAircraftAISettings& S)
{
    FVector Center=A.Center*0.01;Center.Z=(A.MinimumWorldAltitudeM+A.MaximumWorldAltitudeM)*0.5f;
    const float Radius=A.HalfSizeM.GetMin()-WingspanM(O)-S.CollisionMarginM-O.TAS*S.GuidanceResponseSeconds;
    const FVector Radial=(O.PositionM-Center).GetSafeNormal2D();
    const FVector Direction=Radial.IsNearlyZero()?O.Orientation.GetForwardVector().GetSafeNormal2D():Radial;
    const float Angle=FMath::Min(O.TAS*S.GuidanceResponseSeconds/FMath::Max(Radius,1.f),0.6f);
    FVector Target=Center+Direction.RotateAngleAxis(FMath::RadiansToDegrees(Angle),FVector::UpVector)*Radius;
    Target.Z=Center.Z;
    if(!InsideAirspace(O.PositionM,A) && FVector::Dist2D(O.PositionM,Center)>Radius*2)Target=Center;
    return GuideTo(O,Target,S.CruiseSpeedCAS,S);
}
bool CanCaptureFinal(const FAircraftAIObservation& O,const FVector& Threshold,const FVector& Direction,
    float Width,const FAircraftAISettings& S)
{
    float Along,Across;RunwayCoordinates(O.PositionM,Threshold,Direction,Along,Across);
    const float ToTouchdown=S.TouchdownDistanceM-Along;
    if(ToTouchdown<=0 || O.bGround)return false;
    const FVector Course=O.VelocityMps.GetSafeNormal2D();
    const float Track=FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(float(FVector::DotProduct(Course,Direction)),-1.f,1.f)));
    if(Track>S.AlignmentToleranceDegrees || FMath::Abs(O.BankDegrees)>S.AlignmentToleranceDegrees)return false;
    const float Slope=FMath::Tan(FMath::DegreesToRadians(S.GlideSlopeDegrees));
    const float Height=float(O.PositionM.Z-Threshold.Z)-S.GroundDatumHeightM;
    const float DesiredHeight=ToTouchdown*Slope;
    const float Speed=FMath::Max(O.GroundSpeed,1.f);
    const float AvailableTime=ToTouchdown/Speed;
    // Account for flight-path response before accepting an intercept from above the glide slope.
    const float DescentCapacity=S.MaximumFinalSinkMps*FMath::Max(0.f,AvailableTime-S.FlightPathResponseSeconds);
    if(Height>S.StabilizationHeightM && Height>DescentCapacity+S.FlareHeightM)return false;
    if(FMath::Abs(Height-DesiredHeight)>FMath::Max(S.StabilizationHeightM,S.MaximumClimbMps*AvailableTime))return false;
    // Reserve roll settling before the stabilization plane, then bound the lateral correction by
    // both track angle and available lateral acceleration. Modest offsets are corrected on final.
    const float StabilizeAlong=S.TouchdownDistanceM-S.StabilizationHeightM/Slope;
    const float CorrectionTime=FMath::Max(0.f,(StabilizeAlong-Along)/Speed-S.BankResponseSeconds-S.PlanningRateResponseSeconds);
    const float Accel=O.Gravity*FMath::Tan(FMath::DegreesToRadians(FeasibleBank(S,O)));
    const float LateralCapacity=FMath::Min(Speed*CorrectionTime*FMath::Tan(FMath::DegreesToRadians(S.AlignmentToleranceDegrees)),
        Accel*FMath::Square(CorrectionTime)*0.25f);
    const float Corridor=FMath::Max(0.f,Width*0.5f-S.BodyHalfExtentM.Y-S.CollisionMarginM);
    return FMath::Abs(Across)<=Corridor+LateralCapacity;
}
FVector RouteTarget(const FVector& Position,TArray<FVector>& Route,float Lookahead)
{
    if(Route.IsEmpty())return Position;
    if(Route.Num()==1)return Route[0];
    // Project onto a bounded forward window, retaining segment geometry. Proximity to an isolated
    // waypoint can otherwise trap a roll-limited aircraft in an orbit around a missed point.
    int32 BestSegment=0;float BestT=0,Travel=0;double BestDistance=DBL_MAX;
    for(int32 I=0;I+1<Route.Num() && Travel<=2*Lookahead;++I)
    {
        const FVector Delta=Route[I+1]-Route[I];const float Length=Delta.Size();
        const float T=Length>0.01f?FMath::Clamp(float(FVector::DotProduct(Position-Route[I],Delta))/FMath::Square(Length),0.f,1.f):0;
        const double Distance=FVector::DistSquared(Position,Route[I]+Delta*T);
        if(Distance<BestDistance){BestDistance=Distance;BestSegment=I;BestT=T;}
        Travel+=Length;
    }
    if(BestSegment>0)Route.RemoveAt(0,BestSegment);
    FVector Start=FMath::Lerp(Route[0],Route[1],BestT);float Remaining=Lookahead;
    for(int32 I=1;I<Route.Num();++I)
    {
        const float Length=FVector::Dist(Start,Route[I]);
        if(Length>=Remaining)return FMath::Lerp(Start,Route[I],Remaining/FMath::Max(Length,0.01f));
        Remaining-=Length;Start=Route[I];
    }
    return Route.Last();
}
bool ArrivalPaths(const FAircraftAIObservation& O,const FVector& Gate,const FVector& Direction,
    const FAircraftAISettings& S,TArray<FAircraftAIArrivalPath>& Paths,FString& Reason)
{
    Paths.Reset();Reason.Reset();
    auto Approach=O;Approach.CAS=FMath::Min(O.CAS,S.ApproachSpeedCAS);
    const float Bank=FeasibleBank(S,Approach);
    if(Bank<=0 || Direction.IsNearlyZero()) {Reason=TEXT("Arrival requires available turning load and a valid runway direction.");return false;}
    const float Speed=FMath::Max(O.TAS,S.ApproachSpeedCAS*O.TAS/FMath::Max(O.CAS,1.f))+float(O.WindMps.Size2D());
    const float Radius=TurnRadius(Speed,O.Gravity,Bank)+Speed*(S.BankResponseSeconds+S.PlanningRateResponseSeconds);
    const FVector Course=O.VelocityMps.GetSafeNormal2D();
    const FVector Forward=Course.IsNearlyZero()?O.Orientation.GetForwardVector().GetSafeNormal2D():Course;
    if(Forward.IsNearlyZero()){Reason=TEXT("Arrival requires an observable horizontal aircraft course.");return false;}
    const FVector Final=Direction.GetSafeNormal2D();
    const float Lead=Speed*(S.GuidanceResponseSeconds+S.BankResponseSeconds+S.PlanningRateResponseSeconds);
    const FVector Finish=Gate-Final*Lead;
    const auto Right=[](const FVector& V){return FVector(-V.Y,V.X,0);};
    const auto SweepAngle=[](const FVector& A,const FVector& B,float Sign)
    {
        const float Angle=Sign*FMath::Atan2(float(A.X*B.Y-A.Y*B.X),float(FVector::DotProduct(A,B)));
        return FMath::Fmod(Angle+2*UE_PI,2*UE_PI);
    };
    for(float Sign:{-1.f,1.f})
    {
        const FVector FirstCenter=O.PositionM+Right(Forward)*Sign*Radius;
        const FVector LastCenter=Finish+Right(Final)*Sign*Radius;
        FVector Between=LastCenter-FirstCenter;Between.Z=0;
        const float Straight=Between.Size2D();const FVector Tangent=Straight>1?Between/Straight:Forward;
        const FVector Radial=-Right(Tangent)*Sign;
        const float FirstAngle=SweepAngle(-Right(Forward)*Sign,Radial,Sign);
        const float LastAngle=SweepAngle(Radial,-Right(Final)*Sign,Sign);
        const float Length=(FirstAngle+LastAngle)*Radius+Straight+Lead;
        if(FMath::Abs(float(Gate.Z-O.PositionM.Z))>Length/Speed*S.MaximumClimbMps)continue;
        FAircraftAIArrivalPath Path;Path.LengthM=Length;Path.RadiusM=Radius;
        // Bounded sampling; curved-edge sweeps reserve the chord sagitta separately.
        const float Step=FMath::Max(Speed*0.5f,Length/FMath::Max(S.MaximumRouteNodes*4-8,24));
        float Distance=0;Path.Points.Add(O.PositionM);
        const auto Append=[&](FVector P,float Travel)
        {
            Distance+=Travel;P.Z=FMath::Lerp(O.PositionM.Z,Gate.Z,FMath::Clamp(Distance/Length,0.f,1.f));Path.Points.Add(P);
        };
        const auto Arc=[&](const FVector& Center,const FVector& Initial,float Angle)
        {
            const int32 Count=FMath::Max(1,FMath::CeilToInt(Angle*Radius/Step));
            for(int32 I=1;I<=Count;++I)
                Append(Center+Initial.RotateAngleAxis(FMath::RadiansToDegrees(Sign*Angle*I/Count),FVector::UpVector)*Radius,Angle*Radius/Count);
        };
        Arc(FirstCenter,-Right(Forward)*Sign,FirstAngle);
        const FVector TangentStart=FirstCenter+Radial*Radius;
        const int32 StraightCount=FMath::Max(1,FMath::CeilToInt(Straight/Step));
        for(int32 I=1;I<=StraightCount;++I)Append(TangentStart+Tangent*(Straight*I/StraightCount),Straight/StraightCount);
        Arc(LastCenter,Radial,LastAngle);
        const int32 LeadCount=FMath::Max(1,FMath::CeilToInt(Lead/Step));
        for(int32 I=1;I<=LeadCount;++I)Append(Finish+Final*(Lead*I/LeadCount),Lead/LeadCount);
        Path.Points.Last()=Gate;Paths.Add(MoveTemp(Path));
    }
    Paths.Sort([](const auto& A,const auto& B){return A.LengthM<B.LengthM;});
    if(Paths.IsEmpty())Reason=TEXT("Arrival altitude change exceeds authored climb/descent capability on both bounded tangent routes.");
    return !Paths.IsEmpty();
}
float IntegrateLimited(float I, float Error, float Gain, float Dt, float P, float Low, float High)
{
    const float Increment=Error*Gain*Dt;
    if ((P+I >= High && Increment > 0) || (P+I <= Low && Increment < 0)) return I;
    const float Span=High-Low;
    return FMath::Clamp(I+Increment,-Span,Span);
}
static float Unshape(float V,float Exponent)
{ return FMath::Sign(V)*FMath::Pow(FMath::Clamp(FMath::Abs(V),0.f,1.f),1.f/FMath::Max(Exponent,0.01f)); }
FAircraftAIControls Control(const FAircraftAIObservation& O, const FAircraftAIGuidance& G,
    const FAircraftAISettings& S, float Dt, FAircraftAIControlMemory& M)
{
    FAircraftAIControls Out;
    if ((!O.Controls && !O.NativePilot) || Dt<=0) return Out;
    const auto C=ControlTuning(O);
    const float Bank=FMath::DegreesToRadians(O.BankDegrees);
    const float CosBank=FMath::Max(FMath::Cos(Bank),0.2f);
    const float Gamma=FMath::Atan2(float(O.VelocityMps.Z),FMath::Max(float(O.VelocityMps.Size2D()),1.f));
    const float DesiredGamma=FMath::Clamp(FMath::Asin(FMath::Clamp(G.ClimbMps/FMath::Max(O.TAS,1.f),-0.7f,0.7f)),
        FMath::DegreesToRadians(-S.MaximumPitchDegrees-O.AoADegrees),FMath::DegreesToRadians(S.MaximumPitchDegrees-O.AoADegrees));
    const float AvailableLoad=FMath::Min(MaximumLoadG(O),FMath::Square(O.CAS/FMath::Max(S.StallSpeedCAS*S.StallMargin,1.f)));
    const float CommandCosBank=FMath::Max(FMath::Cos(FMath::DegreesToRadians(G.BankDegrees)),0.2f);
    const float CosGamma=FMath::Cos(Gamma);
    const bool DirectTrajectory=PilotPolicy(O).bDirectSurface && !G.bForcePitch && !O.bGround;
    const float GammaDot=FMath::Clamp((DesiredGamma-Gamma)/S.FlightPathResponseSeconds,
        -O.Gravity/FMath::Max(O.TAS,1.f),FMath::Max(0.f,AvailableLoad*(DirectTrajectory?CommandCosBank:CosBank)-
            (DirectTrajectory?CosGamma:1.f))*O.Gravity/FMath::Max(O.TAS,1.f));
    // Anticipate the lift required by the commanded bank, rather than waiting for bank to
    // remove vertical support. In a coordinated turn: V*gamma_dot=g*(n*cos(bank)-cos(gamma)).
    const float DesiredLoad=FMath::Clamp((CosGamma+O.TAS*GammaDot/O.Gravity)/CommandCosBank,0.f,AvailableLoad);
    // Convert that normal load to a BODY pitch rate using measured bank. Equal commanded/
    // measured banks recover the steady-turn relation; rollout unloads before bank disappears.
    float Q=DirectTrajectory?(DesiredLoad-CosBank*CosGamma)*O.Gravity/FMath::Max(O.TAS,1.f):
        GammaDot/CosBank+O.Gravity*FMath::Square(FMath::Sin(Bank))/(FMath::Max(O.TAS,1.f)*CosBank);
    if (G.bForcePitch || O.bGround)
    {
        const float Response=G.PitchResponseSeconds>0?G.PitchResponseSeconds:S.FlightPathResponseSeconds;
        Q=FMath::DegreesToRadians(G.PitchDegrees-O.PitchDegrees)/Response;
        // Attitude change includes alpha rate; it is not identical to flight-path curvature.
        // CStar demand is load-limited below; Direct/RateDemand retain attitude feedback and safety AoA arbitration.
    }
    const float P=FMath::DegreesToRadians(G.BankDegrees-O.BankDegrees)/S.BankResponseSeconds;
    const float R=O.Gravity*(DirectTrajectory?CosGamma:1.f)*FMath::Sin(Bank)/FMath::Max(O.TAS,1.f);
    FVector Desired(P,Q,R);
    Out.PitchRateDemandDegrees=FMath::RadiansToDegrees(Q);Out.NormalLoadDemand=DirectTrajectory?DesiredLoad:CosBank+O.TAS*Q/O.Gravity;
    FVector Shaped;
    if (PilotPolicy(O).bDirectSurface)
    {
        FVector Error=Desired-O.RatesFRD;
        // Body pitch rate includes changes in alpha and does not by itself close flight-path
        // curvature. Airborne Direct trajectory guidance instead controls measured normal load,
        // using explicit per-G gains rather than mixing rate and load-feedback units.
        const bool LoadPitch=!G.bForcePitch && !O.bGround;
        if(LoadPitch)Error.Y=DesiredLoad-O.NormalLoadG;
        // At higher CAS a given surface command produces more load. Keep the authored
        // climb-reference loop bandwidth instead of increasing feedback gain with airspeed squared.
        const float LoadGainScale=FMath::Square(S.ClimbSpeedCAS/FMath::Max(O.CAS,S.ClimbSpeedCAS));
        FVector Proportional=Error*S.DirectRateKp;
        if(LoadPitch)Proportional.Y=Error.Y*S.DirectNormalLoadKp*LoadGainScale;
        for (int32 Axis=0;Axis<3;++Axis)
            M.DirectIntegral[Axis]=IntegrateLimited(M.DirectIntegral[Axis],Error[Axis],
                LoadPitch && Axis==1?S.DirectNormalLoadKi*LoadGainScale:S.DirectRateKi[Axis],Dt,Proportional[Axis],-1,1);
        if(O.bGround && !G.bForcePitch)M.DirectIntegral.Y=0;
        Shaped=Proportional+M.DirectIntegral;
    }
    else if (PilotPolicy(O).bArcadeRate)
    {
        // Mirror only public authority authoring; no runtime physics internals are called.
        const float RefQ=0.5f*O.Density*FMath::Square(C.ReferenceAuthoritySpeed);
        const float QAir=O.DynamicPressure;
        const float SpeedFactor=FMath::Clamp(O.TAS/FMath::Max(C.MinControllableAirspeed,1.f),0.f,1.f);
        const auto Authority=[&](int32 Axis)
        {
            float Value=FMath::Clamp(QAir/FMath::Max(RefQ,1.f),0.f,2.5f);
            if(O.NativePilot)
            {
                const auto Handle=Axis==0?C.RollAuthorityCurve:(Axis==1?C.PitchAuthorityCurve:C.YawAuthorityCurve);
                if(Handle.IsValid())Value=EvaluateAircraftCurve(O.NativePilot->Source->Tables,Handle,O.TAS,0);
            }
            else if(O.Controls)
            {
                const auto& Curve=Axis==0?O.Controls->RollAuthorityCurve:(Axis==1?O.Controls->PitchAuthorityCurve:O.Controls->YawAuthorityCurve);
                const FRichCurve* Rich=Curve.GetRichCurveConst();if(Rich && Rich->GetNumKeys()>0)Value=Rich->Eval(O.TAS);
            }
            return FMath::Max(.01f,FMath::Max(0.f,Value)*SpeedFactor);
        };
        float PitchAuthority=Authority(1);
        if(C.bGLoadControlReduction)
        {
            const float Limit=O.NormalLoadG>=0?O.StructuralPositiveG:O.StructuralNegativeG;
            const float Fraction=FMath::Clamp((FMath::Abs(O.NormalLoadG)-C.GLoadAuthorityReductionOnset)/FMath::Max(Limit-C.GLoadAuthorityReductionOnset,0.1f),0.f,1.f);
            PitchAuthority*=FMath::Lerp(1.f,C.GLoadAuthorityMinFraction,Fraction);
        }
        const FVector Scale(FMath::Max(FMath::DegreesToRadians(C.MaxRollRate)*Authority(0),0.001f),
            FMath::Max(FMath::DegreesToRadians(C.MaxPitchRate)*PitchAuthority,0.001f),
            FMath::Max(FMath::DegreesToRadians(C.MaxYawRate)*Authority(2),0.001f));
        const FVector Proportional=Desired/Scale;
        const FVector Error=(Desired-O.RatesFRD)/Scale;
        for(int32 Axis=0;Axis<3;++Axis)
        {
            // Rotation must reconcile sustained ground loading within its authored attitude-response time.
            const float Gain=Axis==1 && O.bGround && G.bForcePitch && G.PitchResponseSeconds>0?
                FMath::Max(float(S.RateTrackingKi.Y),1.f/G.PitchResponseSeconds):float(S.RateTrackingKi[Axis]);
            M.RateIntegral[Axis]=IntegrateLimited(M.RateIntegral[Axis],Error[Axis],Gain,Dt,Proportional[Axis],-1,1);
        }
        if(O.bGround && !G.bForcePitch)M.RateIntegral.Y=0;
        Shaped=Proportional+M.RateIntegral;
    }
    else
    {
        Shaped.X=P/FMath::Max(FMath::DegreesToRadians(C.MaxRollRate),0.001f);
        const float TurnQ=O.Gravity*FMath::Square(FMath::Sin(Bank))/(FMath::Max(O.TAS,1.f)*CosBank);
        const float Trim=FMath::Min(C.TrimNormalLoadG/CosBank,C.PositiveGLimit);
        float Demand=1.f/CosBank+O.TAS*GammaDot/(O.Gravity*CosBank)+C.CStarCrossoverSpeedMps/O.Gravity*(Q-TurnQ);
        if(G.bForcePitch)Demand=O.NormalLoadG+C.CStarCrossoverSpeedMps/O.Gravity*(Q-TurnQ);
        if (PilotPolicy(O).bSpeedReference) Demand-=C.CStarUSpeedGainPerMps*(O.CAS-C.TrimCalibratedAirspeedMps);
        Demand=FMath::Clamp(Demand,FMath::Max(C.NegativeGLimit,-O.StructuralNegativeG),MaximumLoadG(O));
        Shaped.Y=(Demand-Trim)/FMath::Max(Demand>=Trim?C.PositiveGLimit-Trim:Trim-C.NegativeGLimit,0.01f);
        const float GroundWeight=O.bGround?1.f:FMath::Clamp(O.GroundBlend,0.f,1.f);
        if (GroundWeight>0)
        {
            // Native CStar ground mode uses pilot pitch directly and unloads its own integrator.
            // Close the measured-rate loop here so persistent gear/trim moment can build a sufficient request.
            const float Error=Q-O.RatesFRD.Y;
            const float Proportional=Error*S.DirectRateKp.Y;
            const float Gain=G.PitchResponseSeconds>0?FMath::Max(float(S.DirectRateKi.Y),float(S.DirectRateKp.Y)/G.PitchResponseSeconds):float(S.DirectRateKi.Y);
            M.DirectIntegral.Y=IntegrateLimited(M.DirectIntegral.Y,Error,Gain,Dt,Proportional,-1,1);
            if(!G.bForcePitch)M.DirectIntegral.Y=0;
            Shaped.Y=FMath::Lerp(float(Shaped.Y),Proportional+float(M.DirectIntegral.Y),GroundWeight);
        }
        else M.DirectIntegral.Y=0; // Ground compensation must not bias the airborne load controller.
        // Physical laws already supply coordinated yaw and beta feedback. Pilot requests only residual correction.
        Shaped.Z=0;
    }
    Out.Stick=FVector(Unshape(Shaped.X,C.RollInputExponent),Unshape(Shaped.Y,C.PitchInputExponent),Unshape(Shaped.Z,C.YawInputExponent));
    const float SpeedError=G.SpeedCAS-O.CAS;
    const float Proportional=S.CruiseThrottle+SpeedError*S.SpeedKp;
    if (G.ThrottleOverride>=0)
    {
        Out.Throttle=G.ThrottleOverride;
        M.bThrottleHandoffPending=G.bMatchThrottleOnRelease;
    }
    else if(G.bFormationPowerControl)
    {
        // One pilot power coordinate: [0,1] dry throttle, [1,2] dry maximum plus reheat.
        // The native engine owns lightoff, spool/nozzle response and actual augmentation.
        const float MaximumPower=O.bAfterburnerAvailable && G.Brake<=0 && !G.bParking?2.f:1.f;
        if(!M.bFormationPowerActive)M.FormationPowerIntegral=M.SpeedIntegral;
        const float Demand=Proportional+M.FormationPowerIntegral;
        // Do not integrate faster than the authored longitudinal plant can respond.
        const float IntegralGain=S.SpeedKp>0?FMath::Min(S.SpeedKi,S.SpeedKp/G.FormationSpeedResponseSeconds):S.SpeedKi;
        const float Increment=SpeedError*IntegralGain*Dt;
        if(!((Demand>=MaximumPower && Increment>0) || (Demand<=0 && Increment<0)))M.FormationPowerIntegral+=Increment;
        const float Power=FMath::Clamp(Proportional+M.FormationPowerIntegral,0.f,MaximumPower);
        Out.Throttle=FMath::Min(Power,1.f);Out.Afterburner=FMath::Max(0.f,Power-1.f);
        M.bThrottleHandoffPending=false;
    }
    else
    {
        if(M.bThrottleHandoffPending && G.bMatchThrottleOnRelease)
        {
            // Match planned departure power at the CURRENT target/error. Temporary sensor
            // fallback and landing overrides instead retain the existing automatic speed trim.
            M.SpeedIntegral=M.LastThrottle-Proportional;
        }
        else
        {
            // Conditional anti-windup. The bias may exceed one when canceling a large P term;
            // bounding that internal bias to actuator travel would break the matched handoff.
            const float Increment=SpeedError*S.SpeedKi*Dt;
            const float Demand=Proportional+M.SpeedIntegral;
            if(!((Demand>=1 && Increment>0) || (Demand<=0 && Increment<0)))
                M.SpeedIntegral+=Increment;
        }
        M.bThrottleHandoffPending=false;
        Out.Throttle=FMath::Clamp(Proportional+M.SpeedIntegral,0.f,1.f);
    }
    if(!G.bFormationPowerControl || G.ThrottleOverride>=0)
        Out.Afterburner=Out.Throttle>=1.f && G.Brake<=0 && !G.bParking?G.Afterburner:0.f;
    M.bFormationPowerActive=G.bFormationPowerControl && G.ThrottleOverride<0;
    M.LastThrottle=Out.Throttle;
    return Out;
}
float RunwaySurfaceZ(const FVector& P,const FAircraftAIRunwayPrediction& R)
{
    const FVector D=(R.EndM-R.ThresholdM).GetSafeNormal2D();
    const float Length=FVector::Dist2D(R.ThresholdM,R.EndM);
    return FMath::Lerp(float(R.ThresholdM.Z),float(R.EndM.Z),
        FMath::Clamp(float(FVector::DotProduct(P-R.ThresholdM,D))/FMath::Max(Length,1.f),0.f,1.f));
}
bool InsideRunway(const FVector& P,const FAircraftAIRunwayPrediction& R,float Inset)
{
    float Along,Across;const FVector D=(R.EndM-R.ThresholdM).GetSafeNormal2D();
    RunwayCoordinates(P,R.ThresholdM,D,Along,Across);
    return R.WidthM>2*Inset && Along>=0 && Along<=FVector::Dist2D(R.ThresholdM,R.EndM) &&
        FMath::Abs(Across)<=R.WidthM*0.5f-Inset;
}
int32 RunwayQueryVolumes(const FVector& A,const FVector& B,const FQuat& Rotation,const FVector& Half,
    const FAircraftAIRunwayPrediction& R,float Tolerance,FAircraftAIRunwayQueryVolume (&Volumes)[5])
{
    const FVector Forward=(R.EndM-R.ThresholdM).GetSafeNormal();
    const FVector Right=FVector::CrossProduct(FVector::UpVector,Forward).GetSafeNormal();
    const FQuat Frame=FRotationMatrix::MakeFromXY(Forward,Right).ToQuat();
    const FQuat Relative=Frame.Inverse()*Rotation;
    const FVector Extent=Relative.GetForwardVector().GetAbs()*Half.X+
        Relative.GetRightVector().GetAbs()*Half.Y+Relative.GetUpVector().GetAbs()*Half.Z;
    const FVector LocalA=Frame.UnrotateVector(A-R.ThresholdM),LocalB=Frame.UnrotateVector(B-R.ThresholdM);
    const FVector Low=LocalA.ComponentMin(LocalB)-Extent,High=LocalA.ComponentMax(LocalB)+Extent;
    const double Length=FVector::Dist(R.ThresholdM,R.EndM),Width=R.WidthM*0.5;
    int32 Count=0;
    const auto Add=[&](const FVector& Min,const FVector& Max,const TCHAR* Region)
    {
        if((Max-Min).GetMin()<=UE_DOUBLE_SMALL_NUMBER)return;
        auto& V=Volumes[Count++];V.CenterM=R.ThresholdM+Frame.RotateVector((Min+Max)*0.5);
        V.HalfExtentM=(Max-Min)*0.5;V.Orientation=Frame;V.Region=Region;
    };
    // Outside the physical runway footprint the ENTIRE vertical body remains collision-tested.
    Add(Low,FVector(High.X,FMath::Min(High.Y,-Width),High.Z),TEXT("left_of_runway"));
    Add(FVector(Low.X,FMath::Max(Low.Y,Width),Low.Z),High,TEXT("right_of_runway"));
    const double Y0=FMath::Max(Low.Y,-Width),Y1=FMath::Min(High.Y,Width);
    if(Y1>Y0)
    {
        Add(FVector(Low.X,Y0,Low.Z),FVector(FMath::Min(High.X,0.0),Y1,High.Z),TEXT("before_threshold"));
        Add(FVector(FMath::Max(Low.X,Length),Y0,Low.Z),FVector(High.X,Y1,High.Z),TEXT("beyond_runway_end"));
        // Inside the prism, the surface is intentional support. All geometry protruding above it
        // remains queried, including shapes in the very same component as the runway floor.
        Add(FVector(FMath::Max(Low.X,0.0),Y0,FMath::Max(Low.Z,double(Tolerance))),
            FVector(FMath::Min(High.X,Length),Y1,High.Z),TEXT("above_runway_surface"));
    }
    return Count;
}
float FlareEntryHeightM(float GroundSpeed,const FAircraftAISettings& S,float EntrySink)
{
    const float Sink=EntrySink>=0?EntrySink:FMath::Min(GroundSpeed*FMath::Tan(FMath::DegreesToRadians(S.GlideSlopeDegrees)),S.MaximumFinalSinkMps);
    // Height traversed while arresting sink over the authored response time at constant vertical acceleration.
    return FMath::Max(S.FlareHeightM,0.5f*(Sink+S.TouchdownSinkMps)*S.FlightPathResponseSeconds);
}
float LandingClimbMps(float GroundSpeed,float Height,float Along,const FAircraftAISettings& S,float EntrySink)
{
    const float Slope=FMath::Tan(FMath::DegreesToRadians(S.GlideSlopeDegrees));
    const float Sink=FMath::Max(S.TouchdownSinkMps,EntrySink>=0?EntrySink:FMath::Min(GroundSpeed*Slope,S.MaximumFinalSinkMps));
    const float Entry=FlareEntryHeightM(GroundSpeed,S,Sink);
    if(Height<=Entry)
    {
        // w^2 = w_touchdown^2 + 2*a*h. Feed the aircraft response forward: the requested
        // vertical speed includes tau*dw/dt, so a constant shallow sink does not float far beyond touchdown.
        const float Accel=(FMath::Square(Sink)-FMath::Square(S.TouchdownSinkMps))/(2*Entry);
        return FMath::Clamp(-FMath::Sqrt(FMath::Square(S.TouchdownSinkMps)+2*Accel*FMath::Max(Height,0.f))+
            S.FlightPathResponseSeconds*Accel,-S.MaximumFinalSinkMps,S.MaximumClimbMps);
    }
    const float DesiredHeight=FMath::Max(0.f,(S.TouchdownDistanceM-Along)*Slope);
    return FMath::Clamp(-GroundSpeed*Slope+(DesiredHeight-Height)/S.AltitudeResponseSeconds,
        -S.MaximumFinalSinkMps,S.MaximumClimbMps);
}
void Predict(const FAircraftAIObservation& O,const FAircraftAIGuidance& G,const FAircraftAISettings& S,
    TArray<FAircraftAITrajectoryPoint>& Points,const FAircraftAIRunwayPrediction* Landing,FAircraftAILandingPrediction* LandingResult)
{
    TArray<FAircraftAITrajectoryPoint> ConstantSpeedPoints,ImmediateSpeedPoints;
    if(G.bFormationSpeedPrediction)
    {
        auto Held=G;Held.bFormationSpeedPrediction=false;
        Predict(O,Held,S,ConstantSpeedPoints,Landing,nullptr);
        // A drag device may slow faster than the estimated engine/speed response. Include
        // the commanded-speed endpoint as well as coasting, without adding collision queries.
        auto Immediate=O;Immediate.TAS=FormationTAS(O,G.SpeedCAS);Immediate.CAS=G.SpeedCAS;
        Immediate.VelocityMps=(O.VelocityMps-O.WindMps).GetSafeNormal()*Immediate.TAS+O.WindMps;
        Predict(Immediate,Held,S,ImmediateSpeedPoints,Landing,nullptr);
    }
    Points.Reset(S.PredictionSteps+1);
    if(LandingResult)*LandingResult={};
    FVector Pos=O.PositionM;
    const FVector Forward=O.Orientation.GetForwardVector();
    const FVector AirVelocity=O.VelocityMps-O.WindMps;
    float Heading=AirVelocity.SizeSquared2D()>1?FMath::Atan2(float(AirVelocity.Y),float(AirVelocity.X)):FMath::Atan2(float(Forward.Y),float(Forward.X));
    float SpeedTAS=O.TAS;
    const float DemandTAS=G.bFormationSpeedPrediction?FormationTAS(O,G.SpeedCAS):O.TAS;
    float Bank=O.BankDegrees, Climb=float(O.VelocityMps.Z-O.WindMps.Z);
    float RollRate=FMath::RadiansToDegrees(float(O.RatesFRD.X));
    bool Ground=O.bGround;
    // A recovery changes the flare's entry condition. Rebase from predicted measured sink when
    // the correction ends, just as the real mission does; do not retain the pre-recovery profile.
    float TouchdownSpeed=O.bGround?O.GroundSpeed:0,GroundPitch=O.PitchDegrees,
        FlareSink=Landing && Landing->CorrectionSeconds>0?0.f:G.FlareEntrySinkMps;
    float Pitch=O.PitchDegrees,PitchRate=FMath::RadiansToDegrees(float(O.RatesFRD.Y));
    const float Dt=S.PredictionSeconds/S.PredictionSteps;
    FAircraftAITrajectoryPoint Initial;Initial.PositionM=Pos;Initial.Orientation=O.Orientation;Initial.bGround=Ground;Points.Add(Initial);
    const auto Contact=[&](const FVector& P,const FVector& Velocity,float ContactBank,float Time)
    {
        float Along,Across;const FVector D=(Landing->EndM-Landing->ThresholdM).GetSafeNormal2D();
        RunwayCoordinates(P,Landing->ThresholdM,D,Along,Across);
        const float Length=FVector::Dist2D(Landing->ThresholdM,Landing->EndM);
        const float Slope=float(Landing->EndM.Z-Landing->ThresholdM.Z)/FMath::Max(Length,1.f);
        const float Sink=-(Velocity.Z-Slope*FVector::DotProduct(Velocity,D));
        const float Speed=Velocity.Size2D();
        const float Heading=FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(float(FVector::DotProduct(Velocity.GetSafeNormal2D(),D)),-1.f,1.f)));
        FString Failure;
        if(P.Z<RunwaySurfaceZ(P,*Landing))Failure=TEXT("root_below_runway_surface");
        else if(!G.bGearDown || !O.bGearUsable || !Landing->bGearReady)Failure=TEXT("gear_not_ready");
        else if(!InsideRunway(P,*Landing,FMath::Max(S.BodyHalfExtentM.Y,WingspanM(O)*0.5f)))Failure=TEXT("outside_runway_footprint");
        else if(Along>S.TouchdownDistanceM+S.TouchdownZoneLengthM)Failure=TEXT("beyond_touchdown_zone");
        else if(Sink>S.MaximumFinalSinkMps)Failure=TEXT("excessive_surface_relative_sink");
        else if(FMath::Abs(ContactBank)>S.AlignmentToleranceDegrees)Failure=TEXT("excessive_bank");
        else if(Heading>S.AlignmentToleranceDegrees)Failure=TEXT("misaligned_ground_track");
        else if(Length-Along<StopDistance(Speed,S))Failure=TEXT("insufficient_rollout_distance");
        if(LandingResult)
        {
            LandingResult->bContact=true;LandingResult->bRejected=!Failure.IsEmpty();
            LandingResult->ContactSeconds=Time;LandingResult->ContactPositionM=P;
            LandingResult->Reason=FString::Printf(TEXT("%s time=%.3fs along=%.2fm cross=%.2fm root_z=%.3fm surface_z=%.3fm datum=%.3fm sink=%.2fm/s bank=%.2fdeg track_error=%.2fdeg gear_command=%d usable=%d ready=%d remaining=%.1fm stop=%.1fm"),
                Failure.IsEmpty()?TEXT("supported_rollout"):*Failure,Time,Along,Across,P.Z,RunwaySurfaceZ(P,*Landing),S.GroundDatumHeightM,
                Sink,ContactBank,Heading,G.bGearDown,O.bGearUsable,Landing->bGearReady,Length-Along,StopDistance(Speed,S));
        }
        return Failure.IsEmpty();
    };
    // A measured root can already be below the nominal resting gear height because of suspension,
    // pitch or datum calibration. This is a forecast contact, never a real phase/contact publication.
    if(Landing && !Ground && Pos.Z<=RunwaySurfaceZ(Pos,*Landing)+S.GroundDatumHeightM)
    {
        if(!Contact(Pos,O.VelocityMps,Bank,0))return;
        Ground=true;TouchdownSpeed=O.GroundSpeed;Points[0].bGround=true;
    }
    for (int32 I=1;I<=S.PredictionSteps;++I)
    {
        const FVector PreviousPosition=Pos;
        const float PreviousClimb=Climb;
        const float SpeedResponseTime=G.FormationSpeedResponseSeconds;
        const float SpeedResponse=1.f-FMath::Exp(-Dt/SpeedResponseTime);
        const float AverageTAS=G.bFormationSpeedPrediction?DemandTAS+(SpeedTAS-DemandTAS)*SpeedResponseTime*SpeedResponse/Dt:O.TAS;
        if(G.bFormationSpeedPrediction)SpeedTAS=FMath::Lerp(SpeedTAS,DemandTAS,SpeedResponse);
        const float PreviousHeading=Heading;
        const float PreviousRate=RollRate;
        const float PreviousBank=Bank;
        const float RateLimit=MaximumRollRateDegrees(O);
        float RequestedBank=G.BankDegrees;
        if(Landing && !Ground && (I-1)*Dt>=Landing->CorrectionSeconds)
        {
            auto Future=O;Future.PositionM=Pos;Future.BankDegrees=Bank;
            Future.VelocityMps=FVector(FMath::Cos(Heading)*O.TAS,FMath::Sin(Heading)*O.TAS,Climb)+O.WindMps;
            const FVector D=(Landing->EndM-Landing->ThresholdM).GetSafeNormal2D();
            float Along,Across;RunwayCoordinates(Pos,Landing->ThresholdM,D,Along,Across);
            FVector Target=Landing->ThresholdM+D*(Along+FMath::Max(O.TAS*S.GuidanceResponseSeconds,WingspanM(O)))+
                FVector(-D.Y,D.X,0)*Landing->TrackOffsetM;
            Target.Z=Pos.Z;
            RequestedBank=GuideTo(Future,Target,G.SpeedCAS,S).BankDegrees;
        }
        const float DesiredRate=FMath::Clamp((RequestedBank-Bank)/S.BankResponseSeconds,-RateLimit,RateLimit);
        RollRate=FMath::Lerp(RollRate,DesiredRate,1.f-FMath::Exp(-Dt/S.PlanningRateResponseSeconds));
        Bank+=(PreviousRate+RollRate)*0.5f*Dt;
        float RequestedClimb=G.ClimbMps;
        if(Landing && !Ground && (I-1)*Dt>=Landing->CorrectionSeconds)
        {
            float Along,Across;RunwayCoordinates(Pos,Landing->ThresholdM,(Landing->EndM-Landing->ThresholdM).GetSafeNormal2D(),Along,Across);
            const float Height=float(Pos.Z)-RunwaySurfaceZ(Pos,*Landing)-S.GroundDatumHeightM;
            const float Sink=FlareSink>0?FlareSink:FMath::Max(S.TouchdownSinkMps,-Climb-float(O.WindMps.Z));
            if(FlareSink<=0 && Height<=FlareEntryHeightM(O.GroundSpeed,S,Sink))FlareSink=Sink;
            RequestedClimb=LandingClimbMps(O.GroundSpeed,Height,Along,S,Sink);
        }
        const float AirClimbDemand=RequestedClimb-O.WindMps.Z;
        const float Response=1.f-FMath::Exp(-Dt/S.FlightPathResponseSeconds);
        Climb=FMath::Lerp(Climb,AirClimbDemand,Response);
        // Integrate the response over the segment, rather than using its endpoint velocity for the entire
        // interval. The latter loses flare descent distance and falsely predicts an overlong floating landing.
        const float VerticalDistance=AirClimbDemand*Dt+(PreviousClimb-AirClimbDemand)*S.FlightPathResponseSeconds*Response;
        const float AverageClimb=VerticalDistance/Dt;
        const float Horizontal=FMath::Sqrt(FMath::Max(1.f,FMath::Square(AverageTAS)-FMath::Square(AverageClimb)));
        Heading+=(Ground?float(O.RatesFRD.Z):O.Gravity*FMath::Tan(FMath::DegreesToRadians(FMath::Clamp(Bank,-80.f,80.f)))/FMath::Max(Horizontal,1.f))*Dt;
        const float MidHeading=(Heading+PreviousHeading)*0.5f;
        if(Ground)
        {
            const float Time=(I-0.5f)*Dt;
            float Distance;
            if(G.bStoppingEnvelope && O.bGround)
            {
                const auto TravelAt=[&](float T)
                {
                    const float Reaction=FMath::Min(T,S.MaximumControlDeltaSeconds);
                    const float Accel=G.ThrottleOverride>0?S.TakeoffAccelerationMps2:0.f;
                    const float V=O.GroundSpeed+Accel*Reaction;
                    const float BrakeTime=FMath::Min(FMath::Max(0.f,T-Reaction),V/S.BrakingDecelerationMps2);
                    return O.GroundSpeed*Reaction+0.5f*Accel*Reaction*Reaction+V*BrakeTime-0.5f*S.BrakingDecelerationMps2*BrakeTime*BrakeTime;
                };
                Distance=TravelAt(I*Dt)-TravelAt((I-1)*Dt);
            }
            else if(Landing)
            {
                const float Brake=1.f; // Predicted supporting gear uses the same full wheel-brake request as real rollout.
                const float NextSpeed=FMath::Max(0.f,TouchdownSpeed-S.BrakingDecelerationMps2*Brake*Dt);
                Distance=(TouchdownSpeed+NextSpeed)*0.5f*Dt;TouchdownSpeed=NextSpeed;
            }
            else
            {
                const float GroundSpeed=G.Brake>0?FMath::Max(0.f,O.GroundSpeed-S.BrakingDecelerationMps2*G.Brake*Time):
                    O.GroundSpeed+(G.ThrottleOverride>0?S.TakeoffAccelerationMps2*Time:0.f);
                Distance=GroundSpeed*Dt;
            }
            Pos+=FVector(FMath::Cos(MidHeading),FMath::Sin(MidHeading),0)*Distance;
            Pos.Z=Landing?RunwaySurfaceZ(Pos,*Landing)+S.GroundDatumHeightM:O.PositionM.Z;
        }
        else Pos+=FVector(FMath::Cos(MidHeading)*Horizontal+O.WindMps.X,FMath::Sin(MidHeading)*Horizontal+O.WindMps.Y,AverageClimb+O.WindMps.Z)*Dt;
        const float DesiredPitch=FMath::Clamp(G.bForcePitch?G.PitchDegrees:
            FMath::RadiansToDegrees(FMath::Atan2(Climb,Horizontal))+O.AoADegrees,-S.MaximumPitchDegrees,S.MaximumPitchDegrees);
        const float PitchResponse=G.bForcePitch && G.PitchResponseSeconds>0?G.PitchResponseSeconds:S.FlightPathResponseSeconds;
        const float PreviousPitchRate=PitchRate;
        PitchRate=FMath::Lerp(PitchRate,(DesiredPitch-Pitch)/PitchResponse,1.f-FMath::Exp(-Dt/S.PlanningRateResponseSeconds));
        Pitch+=(PreviousPitchRate+PitchRate)*0.5f*Dt;
        const float AirPitch=Pitch;
        if(Landing && !Ground && Pos.Z<=RunwaySurfaceZ(Pos,*Landing)+S.GroundDatumHeightM)
        {
            const float PreviousHeight=PreviousPosition.Z-RunwaySurfaceZ(PreviousPosition,*Landing)-S.GroundDatumHeightM;
            const float CurrentHeight=Pos.Z-RunwaySurfaceZ(Pos,*Landing)-S.GroundDatumHeightM;
            const float ContactFraction=FMath::Clamp(PreviousHeight/FMath::Max(PreviousHeight-CurrentHeight,UE_SMALL_NUMBER),0.f,1.f);
            const FVector ContactPosition=FMath::Lerp(PreviousPosition,Pos,ContactFraction);
            const FVector Velocity(FMath::Cos(MidHeading)*Horizontal+O.WindMps.X,
                FMath::Sin(MidHeading)*Horizontal+O.WindMps.Y,Climb+O.WindMps.Z);
            const float ContactTime=(I-1+ContactFraction)*Dt;
            const float ContactBank=FMath::Lerp(PreviousBank,Bank,ContactFraction);
            if(!Contact(ContactPosition,Velocity,ContactBank,ContactTime))
            {
                // Stop at the rejected contact. Do not extend a fictitious airborne path underground
                // and later mislabel the intended landing surface as an obstacle.
                FAircraftAITrajectoryPoint Last;Last.PositionM=ContactPosition;Last.Time=ContactTime;
                Last.Orientation=FQuat::Slerp(Points.Last().Orientation,FRotator(AirPitch,FMath::RadiansToDegrees(Heading),Bank).Quaternion(),ContactFraction);
                if(ContactTime>Points.Last().Time)Points.Add(Last);
                return;
            }
            Ground=true;GroundPitch=AirPitch;
            TouchdownSpeed=Velocity.Size2D();
            const float RemainingDt=(1-ContactFraction)*Dt;
            const float NextSpeed=FMath::Max(0.f,TouchdownSpeed-S.BrakingDecelerationMps2*RemainingDt);
            Pos=ContactPosition+Velocity.GetSafeNormal2D()*(TouchdownSpeed+NextSpeed)*0.5f*RemainingDt;
            Pos.Z=RunwaySurfaceZ(Pos,*Landing)+S.GroundDatumHeightM;TouchdownSpeed=NextSpeed;
        }
        if(Ground && Landing)GroundPitch=FMath::Lerp(GroundPitch,0.f,1.f-FMath::Exp(-Dt/S.FlightPathResponseSeconds));
        FAircraftAITrajectoryPoint Point;Point.PositionM=Pos;Point.Time=I*Dt;
        Point.bGround=Ground;
        if(ConstantSpeedPoints.IsValidIndex(I))
            Point.SpeedUncertaintyM=FVector::Dist(Pos,ConstantSpeedPoints[I].PositionM);
        if(ImmediateSpeedPoints.IsValidIndex(I))
            Point.SpeedUncertaintyM=FMath::Max(Point.SpeedUncertaintyM,float(FVector::Dist(Pos,ImmediateSpeedPoints[I].PositionM)));
        Point.Orientation=FRotator(Ground?GroundPitch:AirPitch,
            FMath::RadiansToDegrees(Heading),Bank).Quaternion();Points.Add(Point);
    }
}
float MovingSeparation(const FVector& A,const FVector& B,const FVector& C,const FVector& D)
{
    const FVector R=A-C, V=(B-A)-(D-C);
    const double T=FMath::Clamp(-FVector::DotProduct(R,V)/FMath::Max(V.SizeSquared(),1.e-12),0.0,1.0);
    return float((R+V*T).Size());
}
}
