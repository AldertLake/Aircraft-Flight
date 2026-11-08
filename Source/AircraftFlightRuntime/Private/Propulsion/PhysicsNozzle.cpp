// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Propulsion/PhysicsNozzle.h"
#include "Configuration/AircraftConfigSnapshot.h"
#include "Propulsion/AircraftEngineConfig.h"

namespace
{
constexpr uint8 Stopped=0,Starting=1,Dry=2,ReverseIdle=3,Priming=4,Lighting=5,Active=6;
void SetAfterburnerPhase(FAircraftEngineState& S,EAircraftAfterburnerState Phase)
{
    if(S.AfterburnerState!=Phase){S.AfterburnerState=Phase;++S.TransitionCounter;}
}
bool IsError(EAircraftNozzleInput I){return I==EAircraftNozzleInput::ThroatError||I==EAircraftNozzleInput::ExitError;}
float SpeedFraction(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineState& S,uint8 Shaft,bool bArcade)
{
    if(bArcade)return FMath::Lerp(E.Spools[Shaft].IdlePercent*.01f,1.f,S.AppliedPower);
    return S.SpoolRadiansPerSecond[Shaft]*60.f/(2.f*UE_PI*E.Spools[Shaft].RatedRPM);
}
struct FNozzleCoordinates
{
    float Values[11]={};
};
float Lookup(const FAircraftPhysicsConfig& C,const FAircraftNozzleLookupPhysics& L,const FNozzleCoordinates& X,float Fallback)
{
    return EvaluateTable_Internal(C.Tables,L.Table,FVector(X.Values[uint8(L.Inputs[0])],
        X.Values[uint8(L.Inputs[1])],X.Values[uint8(L.Inputs[2])]),Fallback);
}
float Schedule(const FAircraftPhysicsConfig& C,const FAircraftNozzleActuatorPhysics& A,uint8 Phase,const FNozzleCoordinates& X)
{
    const auto& L=A.Schedules[Phase];
    return FMath::Clamp(Lookup(C,L,X,L.Constant),A.MinimumPosition,A.MaximumPosition);
}
float Area(const FAircraftPhysicsConfig& C,const FAircraftNozzleActuatorPhysics& A,float Position)
{
    const float Fraction=(Position-A.MinimumPosition)/(A.MaximumPosition-A.MinimumPosition);
    return EvaluateCurve_Internal(C.Tables,A.PositionToArea,Position,FMath::Lerp(A.MinimumAreaM2,A.MaximumAreaM2,Fraction));
}
void UpdateGeometry(const FAircraftPhysicsConfig& C,const FAircraftEnginePhysicsConfig& E,FAircraftEngineState& S,FNozzleCoordinates& X)
{
    const auto& N=E.Nozzle;
    for(uint8 I=0;I<2;++I)S.NozzleAreasM2[I]=N.Geometry==EAircraftNozzleGeometry::Fixed?N.Actuators[I].MinimumAreaM2:
        Area(C,N.Actuators[I],S.NozzlePositions[I]);
    S.NozzleAreaM2=S.NozzleAreasM2[0];
    X.Values[uint8(EAircraftNozzleInput::ThroatPosition)]=S.NozzlePositions[0];
    X.Values[uint8(EAircraftNozzleInput::ExitPosition)]=S.NozzlePositions[1];
    X.Values[uint8(EAircraftNozzleInput::ThroatError)]=S.NozzlePositions[0]-S.NozzleTargets[0];
    X.Values[uint8(EAircraftNozzleInput::ExitError)]=S.NozzlePositions[1]-S.NozzleTargets[1];
    const float Indication=EvaluateCurve_Internal(C.Tables,N.IndicationCurve,S.NozzlePositions[0],S.NozzlePositions[0]*100.f);
    S.NozzleIndicationPercent=FMath::Clamp(Lookup(C,N.IndicationMap,X,Indication),0.f,100.f);
    S.NozzleThrustDelta=Lookup(C,N.ThrustDeltaMap,X,0.f);
    S.NozzleFuelDelta=Lookup(C,N.FuelDeltaMap,X,0.f);
}
float StagePower(const FAircraftAugmentationPhysics& A,float Demand)
{
    if(Demand<=0)return 0;
    if(A.Mode==EAircraftAugmentationMode::Continuous)return Demand;
    float Result=0;
    for(uint8 I=0;I<A.StageCount;++I)if(Demand>=A.DemandThresholds[I])Result=A.PowerFractions[I];
    return Result;
}
}

bool BakeEngineNozzle_GameThread(const FAircraftEngineSettings& E,FAircraftEnginePhysicsConfig& P,
    FAircraftCurveTablePoolPhysics& Pool,TArray<FText>& Errors)
{
    check(IsInGameThread());
    const int32 Initial=Errors.Num();
    auto Fail=[&](const TCHAR* M){Errors.Add(FText::FromString(M));};
    auto Finite=[&](float V){if(!FMath::IsFinite(V))Fail(TEXT("Nozzle/augmentation calibration contains a non-finite value."));};
    auto Curve=[&](const FRuntimeFloatCurve& A,FAircraftCurveHandle& B,EAircraftTableUnits Out,float Min,float Max)
    {
        FText Error;if(!BakeAircraftCurve_GameThread(A,Pool,B,Error,EAircraftTableUnits::Dimensionless,Out))Errors.Add(Error);
        if(B.IsValid())
        {
            const auto& D=Pool.Curves[B.Index];
            for(uint16 I=0;I<D.SampleCount;++I){const float V=Pool.Samples[D.SampleOffset+I];if(V<Min||V>Max)Fail(TEXT("Nozzle/augmentation curve exceeds its physical range."));}
        }
    };
    auto LookupBake=[&](const FAircraftNozzleMap& A,FAircraftNozzleLookupPhysics& B,bool bCorrection,bool bIndication,float Constant=0.f)
    {
        B.Constant=Constant;Finite(Constant);B.Inputs[0]=A.XInput;B.Inputs[1]=A.YInput;B.Inputs[2]=A.ZInput;
        const auto& T=A.Table;const uint8 D=T.Interpolation==EAircraftInterpolation::Linear?1:T.Interpolation==EAircraftInterpolation::Bilinear?2:3;
        bool bError=false;const EAircraftTableUnits Units[]={T.XUnits,T.YUnits,T.ZUnits};
        for(uint8 I=0;I<D;++I)
        {
            const auto Input=B.Inputs[I];
            if(uint8(Input)>uint8(EAircraftNozzleInput::ExitError)){Fail(TEXT("Invalid nozzle lookup input."));continue;}
            if(!T.Values.IsEmpty()&&Units[I]!=(Input==EAircraftNozzleInput::Altitude?EAircraftTableUnits::Metres:EAircraftTableUnits::Dimensionless))Fail(TEXT("Nozzle lookup coordinate units are invalid."));
            bError|=IsError(Input);
            if(!bCorrection&&!bIndication&&uint8(Input)>=uint8(EAircraftNozzleInput::ThroatPosition))Fail(TEXT("Travel schedules cannot depend on actual travel/error (algebraic feedback)."));
        }
        if(!T.Values.IsEmpty())
        {
            if(T.OutputUnits!=EAircraftTableUnits::Dimensionless||T.Extrapolation!=EAircraftExtrapolation::Constant)Fail(TEXT("Nozzle tables require dimensionless output and constant extrapolation."));
            if(bCorrection&&!bError)Fail(TEXT("An off-schedule correction requires a travel-error coordinate."));
            if(!bCorrection)for(float V:T.Values)if(V<0||V>(bIndication?100.f:1.f))Fail(TEXT("Nozzle target/indication table exceeds its physical range."));
        }
        FText Error;if(!BakeAircraftTable_GameThread(T,Pool,B.Table,Error))Errors.Add(Error);
        if(bCorrection&&B.Table.Index!=MAX_uint16)
        {
            const auto& BT=Pool.Tables[B.Table.Index];
            for(uint8 Axis=0;Axis<D;++Axis)if(IsError(B.Inputs[Axis]))
            {
                bool bZero=false;for(uint16 J=0;J<BT.AxisCounts[Axis];++J)bZero|=Pool.Samples[BT.AxisOffsets[Axis]+J]==0;
                if(!bZero)Fail(TEXT("Correction error axes must contain zero explicitly."));
            }
            for(uint32 Z=0;Z<(D==3?uint32(BT.AxisCounts[2]):1u);++Z)for(uint32 Y=0;Y<(D>=2?uint32(BT.AxisCounts[1]):1u);++Y)for(uint32 X=0;X<BT.AxisCounts[0];++X)
            {
                const uint32 Indices[]={X,Y,Z};bool bOnSchedule=true;
                for(uint8 Axis=0;Axis<D;++Axis)if(IsError(B.Inputs[Axis]))bOnSchedule&=Pool.Samples[BT.AxisOffsets[Axis]+Indices[Axis]]==0;
                const uint32 Index=X+BT.AxisCounts[0]*(Y+(D>=2?BT.AxisCounts[1]:1)*Z);
                if(bOnSchedule&&!FMath::IsNearlyZero(Pool.Samples[BT.SampleOffset+Index],1.e-6f))Fail(TEXT("Off-schedule correction must be zero on schedule."));
            }
        }
    };
    auto Shaft=[&](EAircraftEngineShaftReference R)
    {
        const uint8 I=R==EAircraftEngineShaftReference::Core?P.SpoolCount-1:uint8(R)-1;
        if(uint8(R)>uint8(EAircraftEngineShaftReference::N3)||I>=P.SpoolCount)Fail(TEXT("Nozzle references an inactive shaft."));
        return I;
    };
    auto& N=P.Nozzle;const auto& A=E.Nozzle;
    N.Geometry=A.Geometry;N.Supply=A.Supply;
    if(uint8(N.Geometry)>2||uint8(N.Supply)>1)Fail(TEXT("Invalid nozzle layout or supply mode."));
    N.ReferenceShaft=N.Geometry==EAircraftNozzleGeometry::Fixed?0:Shaft(A.ReferenceShaft);
    const FAircraftNozzleActuatorSettings* Actuators[]={&A.Throat,&A.Exit};
    for(uint8 I=0;I<2;++I)
    {
        const auto& AS=*Actuators[I];auto& B=N.Actuators[I];
        const bool bCoupledExit=N.Geometry==EAircraftNozzleGeometry::Coupled&&I==1;
        const FAircraftNozzleAreaSettings& Area=bCoupledExit?A.CoupledExit:static_cast<const FAircraftNozzleAreaSettings&>(AS);
        B.MinimumAreaM2=N.Geometry==EAircraftNozzleGeometry::Fixed?(I==0?A.FixedThroatAreaM2:A.FixedExitAreaM2):Area.MinimumAreaM2;
        B.MaximumAreaM2=N.Geometry==EAircraftNozzleGeometry::Fixed?B.MinimumAreaM2:Area.MaximumAreaM2;
        Finite(B.MinimumAreaM2);Finite(B.MaximumAreaM2);
        if(B.MinimumAreaM2<=0||B.MaximumAreaM2<=0)Fail(TEXT("Nozzle areas must be positive."));
        if(N.Geometry==EAircraftNozzleGeometry::Fixed)continue;
        if(bCoupledExit)
        {
            B.MinimumPosition=N.Actuators[0].MinimumPosition;B.MaximumPosition=N.Actuators[0].MaximumPosition;
            B.LightoffMinimumPosition=Area.LightoffMinimumPosition;Finite(B.LightoffMinimumPosition);
            if(B.LightoffMinimumPosition<B.MinimumPosition||B.LightoffMinimumPosition>B.MaximumPosition)Fail(TEXT("Coupled exit light-off gate is outside the throat actuator stops."));
            Curve(Area.PositionToArea,B.PositionToArea,EAircraftTableUnits::SquareMetres,UE_SMALL_NUMBER,MAX_flt);
            if(B.PositionToArea.IsValid())for(float Position:{B.MinimumPosition,B.MaximumPosition})
                if(EvaluateCurve_Internal(Pool,B.PositionToArea,Position,0.f)<=0)Fail(TEXT("Nozzle exit area extrapolation must remain positive at the travel stops."));
            continue;
        }
        B.MinimumPosition=AS.MinimumPosition;B.MaximumPosition=AS.MaximumPosition;
        B.OpeningRate=AS.OpeningRate;B.ClosingRate=AS.ClosingRate;B.SpringReturnRate=AS.SpringReturnRate;
        B.LightoffMinimumPosition=AS.LightoffMinimumPosition;
        for(float V:{B.MinimumPosition,B.MaximumPosition,B.OpeningRate,B.ClosingRate,B.SpringReturnRate,B.LightoffMinimumPosition})Finite(V);
        if(B.MinimumPosition<0||B.MaximumPosition>1||B.MaximumPosition<=B.MinimumPosition||B.OpeningRate<0||B.ClosingRate<0||B.SpringReturnRate<0||B.LightoffMinimumPosition<B.MinimumPosition||B.LightoffMinimumPosition>B.MaximumPosition)Fail(TEXT("Nozzle travel, rate or light-off gate is invalid."));
        Curve(AS.PositionToArea,B.PositionToArea,EAircraftTableUnits::SquareMetres,UE_SMALL_NUMBER,MAX_flt);
        if(B.PositionToArea.IsValid())for(float Position:{B.MinimumPosition,B.MaximumPosition})
            if(EvaluateCurve_Internal(Pool,B.PositionToArea,Position,0.f)<=0)Fail(TEXT("Nozzle area extrapolation must remain positive at the travel stops."));
        if(N.Geometry==EAircraftNozzleGeometry::Coupled&&I==1)continue;
        const auto& S=AS.Schedules;
        const FAircraftNozzleLookup* Schedules[]={&S.Stopped,&S.Starting,&S.Dry,&S.ReverseIdle,&S.Priming,&S.Lighting,&S.Active};
        for(uint8 Phase=0;Phase<7;++Phase)
        {
            LookupBake(*Schedules[Phase],B.Schedules[Phase],false,false,Schedules[Phase]->Constant);
            if(B.Schedules[Phase].Constant<B.MinimumPosition||B.Schedules[Phase].Constant>B.MaximumPosition)Fail(TEXT("Nozzle fallback target must lie within travel limits."));
        }
    }
    if(N.Geometry!=EAircraftNozzleGeometry::Fixed&&N.Supply==EAircraftNozzleSupply::ShaftDrivenHydraulic)
    {
        const auto& H=A.Hydraulics;N.PumpShaft=Shaft(H.PumpShaft);
        N.PumpDriveRatio=H.PumpDriveRatio;N.RatedPumpRPM=H.RatedPumpRPM;N.RatedPressurePsi=H.RatedPressurePsi;N.ReliefPressurePsi=H.ReliefPressurePsi;
        N.MinimumOperatingPressurePsi=H.MinimumOperatingPressurePsi;N.BuildSeconds=H.BuildSeconds;N.DecaySeconds=H.DecaySeconds;
        for(float V:{N.PumpDriveRatio,N.RatedPumpRPM,N.RatedPressurePsi,N.ReliefPressurePsi,N.MinimumOperatingPressurePsi,N.BuildSeconds,N.DecaySeconds})Finite(V);
        if(N.PumpDriveRatio<=0||N.RatedPumpRPM<=0||N.RatedPressurePsi<=0||N.ReliefPressurePsi<=0||N.MinimumOperatingPressurePsi<=0||N.MinimumOperatingPressurePsi>N.ReliefPressurePsi||N.BuildSeconds<0||N.DecaySeconds<0)Fail(TEXT("Nozzle hydraulic calibration is invalid."));
        Curve(H.PressureCurve,N.PressureCurve,EAircraftTableUnits::Dimensionless,0,MAX_flt);
    }
    if(N.Geometry!=EAircraftNozzleGeometry::Fixed)
    {
    Curve(A.IndicationCurve,N.IndicationCurve,EAircraftTableUnits::Dimensionless,0,100);
    LookupBake(A.IndicationMap,N.IndicationMap,false,true);
    LookupBake(A.ThrustDeltaMap,N.ThrustDeltaMap,true,false);LookupBake(A.FuelDeltaMap,N.FuelDeltaMap,true,false);
    }
    if(E.bHasAfterburner)
    {
        auto& B=P.Augmentation;const auto& AAug=E.Augmentation;B.Mode=AAug.Mode;
        if(uint8(B.Mode)>1)Fail(TEXT("Invalid augmentation mode."));
        if(B.Mode==EAircraftAugmentationMode::Staged)
        {
            if(AAug.Stages.IsEmpty()||AAug.Stages.Num()>16)Fail(TEXT("Staged augmentation requires 1..16 stages."));
            B.StageCount=uint8(FMath::Min(AAug.Stages.Num(),16));
            for(uint8 I=0;I<B.StageCount;++I)
            {
                const auto& Stage=AAug.Stages[I];Finite(Stage.DemandThreshold);Finite(Stage.PowerFraction);
                B.DemandThresholds[I]=Stage.DemandThreshold;B.PowerFractions[I]=Stage.PowerFraction;
                if(Stage.DemandThreshold<0||Stage.DemandThreshold>1||Stage.PowerFraction<=0||Stage.PowerFraction>1||
                    (I==0&&Stage.DemandThreshold!=0)||(I&&(Stage.DemandThreshold<=B.DemandThresholds[I-1]||Stage.PowerFraction<=B.PowerFractions[I-1])))Fail(TEXT("Augmentation stages must start at threshold zero and increase in threshold/power."));
            }
            if(B.StageCount&&B.PowerFractions[B.StageCount-1]!=1.f)Fail(TEXT("The final augmentation stage must reach full power."));
        }
        Curve(AAug.ThrustGainCurve,B.ThrustGainCurve,EAircraftTableUnits::Dimensionless,0,1);
        Curve(AAug.FuelGainCurve,B.FuelGainCurve,EAircraftTableUnits::Dimensionless,0,1);
        for(auto Handle:{B.ThrustGainCurve,B.FuelGainCurve})if(Handle.IsValid())
        {
            if(!FMath::IsNearlyZero(EvaluateCurve_Internal(Pool,Handle,0,-1),1.e-6f)||!FMath::IsNearlyEqual(EvaluateCurve_Internal(Pool,Handle,1,-1),1.f,1.e-6f))Fail(TEXT("Augmentation gain calibration must pass through (0,0) and (1,1)."));
        }
        if(B.FuelGainCurve.IsValid())
        {
            const auto& D=Pool.Curves[B.FuelGainCurve.Index];
            for(uint16 I=1;I<D.SampleCount;++I)if(Pool.Samples[D.SampleOffset+I]<Pool.Samples[D.SampleOffset+I-1])Fail(TEXT("Augmentation fuel gain must be monotone."));
        }
    }
    return Errors.Num()==Initial;
}

float AugmentationFuelIncrement_Internal(const FAircraftPhysicsConfig& C,const FAircraftEnginePhysicsConfig& E,float Power)
{
    return E.AfterburnerFuelFlowKgPerSecond*FMath::Clamp(EvaluateCurve_Internal(C.Tables,E.Augmentation.FuelGainCurve,Power,Power),0.f,1.f);
}
float AugmentationThrustGain_Internal(const FAircraftPhysicsConfig& C,const FAircraftEnginePhysicsConfig& E,float Power)
{
    return 1.f+(E.AfterburnerMultiplier-1.f)*FMath::Clamp(EvaluateCurve_Internal(C.Tables,E.Augmentation.ThrustGainCurve,Power,Power),0.f,1.f);
}
float LimitAugmentationFuel_Internal(const FAircraftPhysicsConfig& C,const FAircraftEnginePhysicsConfig& E,float Requested,float Available)
{
    if(Available<=0)return 0;
    if(AugmentationFuelIncrement_Internal(C,E,Requested)<=Available)return Requested;
    if(E.Augmentation.Mode==EAircraftAugmentationMode::Staged)
    {
        float Result=0;for(uint8 I=0;I<E.Augmentation.StageCount;++I)
        {
            const float P=E.Augmentation.PowerFractions[I];
            if(P<=Requested&&AugmentationFuelIncrement_Internal(C,E,P)<=Available)Result=P;
        }
        return Result;
    }
    // The absent-curve calibration is exactly linear. Solve it directly;
    // retain bounded inversion only for authored nonlinear fuel gain curves.
    if(!E.Augmentation.FuelGainCurve.IsValid())
        return FMath::Min(Requested,Available/E.AfterburnerFuelFlowKgPerSecond);
    float Low=0,High=Requested;for(uint8 I=0;I<24;++I)
    {
        const float Mid=(Low+High)*.5f;if(AugmentationFuelIncrement_Internal(C,E,Mid)<=Available)Low=Mid;else High=Mid;
    }
    return Low;
}

void PredictEngineNozzle_Internal(const FAircraftPhysicsConfig& C,const FAircraftEnginePhysicsConfig& E,
    const FAircraftAirData& Air,const FAircraftEngineCommand& Command,const FAircraftEngineState& Previous,
    float Dt,bool bCombustion,bool bStarting,const FAircraftPropulsionEnvironment& Environment,FAircraftEngineState& S)
{
    const auto& N=E.Nozzle;const bool bArcade=C.Execution.bSimpleSpool;
    S.AfterburnerState=Previous.AfterburnerState;S.AfterburnerTimer=Previous.AfterburnerTimer;
    // Reservation/allocation retries use the same prior state. Restore the
    // nozzle-owned baseline while retaining the scheduler's cowl transition.
    S.TransitionCounter=Previous.TransitionCounter+(S.ReverserState!=Previous.ReverserState?1u:0u);
    FNozzleCoordinates X;
    X.Values[uint8(EAircraftNozzleInput::ReferenceSpeed)]=bCombustion||bStarting||!bArcade?SpeedFraction(E,S,N.ReferenceShaft,bArcade):0;
    X.Values[uint8(EAircraftNozzleInput::CorrectedReferenceSpeed)]=X.Values[0]/FMath::Sqrt(FMath::Max(.1f,Air.TemperatureK*(1.f+.2f*FMath::Square(Air.Mach))/288.15f));
    X.Values[uint8(EAircraftNozzleInput::DryPower)]=S.AppliedPower;
    X.Values[uint8(EAircraftNozzleInput::Mach)]=Air.Mach;X.Values[uint8(EAircraftNozzleInput::Altitude)]=Air.GeometricAltitudeM;
    X.Values[uint8(EAircraftNozzleInput::GroundContact)]=Environment.bHasGroundContact?1.f:0.f;
    const float Pilot=Command.bPilotThrottlePresent?Command.PilotThrottle:Command.Throttle;
    const float Demand=Command.AugmentationFraction;
    const bool bEligible=E.bHasAfterburner&&Pilot>0&&Pilot>=E.AfterburnerMinimumThrottleFraction&&Command.Throttle>0&&
        S.ReverserDeployPercent==0&&bCombustion&&(bArcade||SpeedFraction(E,S,E.SpoolCount-1,false)*100.f>=E.AfterburnerCoreThresholdPercent);
    S.RequestedAugmentation=bEligible?StagePower(E.Augmentation,FMath::Clamp(Demand,0.f,1.f)):0.f;
    const float ScheduledPower=FMath::Min(S.RequestedAugmentation,Command.MaximumAugmentationPowerFraction);
    X.Values[uint8(EAircraftNozzleInput::Augmentation)]=ScheduledPower;
    S.bNozzleSupplyAvailable=true;
    if(N.Geometry!=EAircraftNozzleGeometry::Fixed&&N.Supply==EAircraftNozzleSupply::ShaftDrivenHydraulic)
    {
        const float PumpRPM=(bCombustion||bStarting||!bArcade?SpeedFraction(E,S,N.PumpShaft,bArcade):0)*E.Spools[N.PumpShaft].RatedRPM*N.PumpDriveRatio;
        const float Fraction=PumpRPM/N.RatedPumpRPM;
        const float Target=PumpRPM>0?FMath::Clamp(N.RatedPressurePsi*EvaluateCurve_Internal(C.Tables,N.PressureCurve,Fraction,Fraction),0.f,N.ReliefPressurePsi):0.f;
        const float Time=Target>Previous.NozzleHydraulicPressurePsi?N.BuildSeconds:N.DecaySeconds;
        S.NozzleHydraulicPressurePsi=bArcade||Time<=UE_SMALL_NUMBER?Target:Target+(Previous.NozzleHydraulicPressurePsi-Target)*FMath::Exp(-Dt/Time);
        S.bNozzleSupplyAvailable=S.NozzleHydraulicPressurePsi>=N.MinimumOperatingPressurePsi;
    }
    else S.NozzleHydraulicPressurePsi=0;
    if(!E.bHasAfterburner){SetAfterburnerPhase(S,EAircraftAfterburnerState::Unavailable);S.AfterburnerTimer=0;}
    else if(ScheduledPower<=0){SetAfterburnerPhase(S,EAircraftAfterburnerState::Off);S.AfterburnerTimer=0;}
    else if(S.AfterburnerState==EAircraftAfterburnerState::Off||S.AfterburnerState==EAircraftAfterburnerState::Failed||S.AfterburnerState==EAircraftAfterburnerState::Unavailable)
    {SetAfterburnerPhase(S,bArcade?EAircraftAfterburnerState::Lighting:EAircraftAfterburnerState::Priming);S.AfterburnerTimer=0;}
    else if(S.AfterburnerState==EAircraftAfterburnerState::Priming)
    {
        S.AfterburnerTimer+=Dt;if(S.AfterburnerTimer>=E.AfterburnerPrimeSeconds){SetAfterburnerPhase(S,EAircraftAfterburnerState::Lighting);S.AfterburnerTimer=0;}
    }
    else if(S.AfterburnerState==EAircraftAfterburnerState::Lighting)S.AfterburnerTimer+=Dt;
    uint8 Phase=!bCombustion?(bStarting?Starting:Stopped):Dry;
    if(bCombustion&&(Pilot<=0||S.ReverserDeployPercent>0))Phase=ReverseIdle;
    else if(S.AfterburnerState==EAircraftAfterburnerState::Priming)Phase=Priming;
    else if(S.AfterburnerState==EAircraftAfterburnerState::Lighting)Phase=Lighting;
    else if(S.AfterburnerState==EAircraftAfterburnerState::Active)Phase=Active;
    if(!S.bNozzleSupplyAvailable)Phase=Stopped;
    if(N.Geometry!=EAircraftNozzleGeometry::Fixed)
    {
        const uint8 Count=N.Geometry==EAircraftNozzleGeometry::Independent?2:1;
        for(uint8 I=0;I<Count;++I)
        {
            const auto& A=N.Actuators[I];const float Target=Schedule(C,A,Phase,X);
            S.NozzleTargets[I]=Target;
            const float Rate=S.bNozzleSupplyAvailable?(Target>Previous.NozzlePositions[I]?A.OpeningRate:A.ClosingRate):A.SpringReturnRate;
            S.NozzlePositions[I]=FMath::FInterpConstantTo(Previous.NozzlePositions[I],Target,Dt,Rate);
        }
        if(Count==1){S.NozzlePositions[1]=S.NozzlePositions[0];S.NozzleTargets[1]=S.NozzleTargets[0];}
    }
    S.bNozzleLightoffReady=N.Geometry==EAircraftNozzleGeometry::Fixed||
        (S.bNozzleSupplyAvailable&&S.NozzlePositions[0]>=N.Actuators[0].LightoffMinimumPosition&&
        S.NozzlePositions[1]>=N.Actuators[1].LightoffMinimumPosition);
    if(S.AfterburnerState==EAircraftAfterburnerState::Lighting&&S.bNozzleLightoffReady&&(bArcade||S.AfterburnerTimer>=E.AfterburnerLightSeconds))
    {
        SetAfterburnerPhase(S,EAircraftAfterburnerState::Active);S.AfterburnerTimer=0;
        // Light-off was admitted using actual travel reached during Lighting.
        // Publish the new phase's demand and evaluate its travel error now,
        // while keeping the single actuator integration for this substep.
        if(N.Geometry!=EAircraftNozzleGeometry::Fixed)
        {
            const uint8 Count=N.Geometry==EAircraftNozzleGeometry::Independent?2:1;
            for(uint8 I=0;I<Count;++I)S.NozzleTargets[I]=Schedule(C,N.Actuators[I],Active,X);
            if(Count==1)S.NozzleTargets[1]=S.NozzleTargets[0];
        }
    }
    S.AppliedAugmentation=S.AfterburnerState==EAircraftAfterburnerState::Active?ScheduledPower:0.f;
    UpdateGeometry(C,E,S,X);
}

void InitializeEngineNozzle_Internal(const FAircraftPhysicsConfig& C,const FAircraftEnginePhysicsConfig& E,bool bRunning,FAircraftEngineState& S)
{
    FNozzleCoordinates X;const auto& N=E.Nozzle;
    X.Values[0]=bRunning?SpeedFraction(E,S,N.ReferenceShaft,C.Execution.bSimpleSpool):0;
    X.Values[1]=X.Values[0];X.Values[uint8(EAircraftNozzleInput::DryPower)]=S.AppliedPower;
    S.bNozzleSupplyAvailable=N.Supply==EAircraftNozzleSupply::AlwaysAvailable||N.Geometry==EAircraftNozzleGeometry::Fixed;
    if(bRunning&&N.Geometry!=EAircraftNozzleGeometry::Fixed&&N.Supply==EAircraftNozzleSupply::ShaftDrivenHydraulic)
    {
        const float PumpRPM=SpeedFraction(E,S,N.PumpShaft,C.Execution.bSimpleSpool)*E.Spools[N.PumpShaft].RatedRPM*N.PumpDriveRatio;
        const float Fraction=PumpRPM/N.RatedPumpRPM;
        S.NozzleHydraulicPressurePsi=FMath::Clamp(N.RatedPressurePsi*EvaluateCurve_Internal(C.Tables,N.PressureCurve,Fraction,Fraction),0.f,N.ReliefPressurePsi);
        S.bNozzleSupplyAvailable=S.NozzleHydraulicPressurePsi>=N.MinimumOperatingPressurePsi;
    }
    for(uint8 I=0;I<2;++I)S.NozzlePositions[I]=S.NozzleTargets[I]=N.Geometry==EAircraftNozzleGeometry::Fixed?0:Schedule(C,N.Actuators[I],bRunning&&S.bNozzleSupplyAvailable?Dry:Stopped,X);
    if(N.Geometry==EAircraftNozzleGeometry::Coupled){S.NozzlePositions[1]=S.NozzlePositions[0];S.NozzleTargets[1]=S.NozzleTargets[0];}
    S.bNozzleLightoffReady=N.Geometry==EAircraftNozzleGeometry::Fixed||(S.bNozzleSupplyAvailable&&
        S.NozzlePositions[0]>=N.Actuators[0].LightoffMinimumPosition&&S.NozzlePositions[1]>=N.Actuators[1].LightoffMinimumPosition);
    UpdateGeometry(C,E,S,X);
}
