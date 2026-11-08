// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Propulsion/PhysicsPropulsion.h"

#include "Configuration/AircraftConfigSnapshot.h"
#include "Propulsion/PhysicsNozzle.h"

namespace
{
constexpr float TwoPi=2.f*UE_PI;
constexpr float SeaLevelPressurePa=101325.f;
constexpr float SeaLevelTemperatureK=288.15f;

enum EEngineStatusBits : uint32
{
    Running=uint32(EAircraftEngineStatus::Running), SpoolingUp=uint32(EAircraftEngineStatus::SpoolingUp),
    SpoolingDown=uint32(EAircraftEngineStatus::SpoolingDown), Reverse=uint32(EAircraftEngineStatus::Reverse),
    Flameout=uint32(EAircraftEngineStatus::Flameout), Starved=uint32(EAircraftEngineStatus::Starved),
    Feathered=uint32(EAircraftEngineStatus::Feathered), Starter=uint32(EAircraftEngineStatus::Starter),
    Overtemperature=uint32(EAircraftEngineStatus::Overtemperature), Seized=uint32(EAircraftEngineStatus::Seized),
    Detached=uint32(EAircraftEngineStatus::Detached), Arcade=uint32(EAircraftEngineStatus::Arcade)
};

float RatedOmega(float RPM) { return FMath::Max(1.f,RPM)*TwoPi/60.f; }
float Percent(float Omega,float RPM) { return 100.f*Omega/RatedOmega(RPM); }
float Approach(float Current,float Target,float Time,float Dt)
{
    if(Time<=UE_SMALL_NUMBER) return Target;
    return Target+(Current-Target)*FMath::Exp(-Dt/Time);
}
float DamageSeverity(const FAircraftPhysicsConfig& Config,const FAircraftDamageState& Damage,
    uint8 EngineIndex,EAircraftEngineDamageMode& OutMode,float& OutThreshold,bool& bDetached)
{
    float Severity=0; OutMode=EAircraftEngineDamageMode::DegradeThrust; OutThreshold=1; bDetached=false;
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        const auto& Target=Config.Damage.Targets[I];
        if(Target.TargetType!=EAircraftDamageTargetType::Engine || Target.DomainIndex!=EngineIndex) continue;
        Severity=FMath::Max(Severity,Damage.Targets[I].AppliedDamage);
        OutMode=Target.EngineMode; OutThreshold=Target.FailureThreshold; bDetached|=Damage.Targets[I].bSevered;
    }
    return FMath::Clamp(Severity,0.f,1.f);
}

float InletRecovery(float Mach,float InstallationRecovery)
{
    float Supersonic=1.f;
    if(Mach>1.f) Supersonic=1.f-0.075f*FMath::Pow(FMath::Min(Mach,5.f)-1.f,1.35f);
    return FMath::Clamp(InstallationRecovery*Supersonic,0.f,1.f);
}
float GrossAirMassFlow(const FAircraftEnginePhysicsConfig& E,float N1Percent,
    const FAircraftAirData& AirData,float Recovery)
{
    const float Theta=FMath::Max(.1f,AirData.TemperatureK/SeaLevelTemperatureK);
    const float Delta=FMath::Max(.01f,AirData.PressurePa/SeaLevelPressurePa);
    return E.CoreAirMassFlowKgPerSecond*FMath::Clamp(N1Percent*.01f,0.f,1.2f)*Delta/FMath::Sqrt(Theta)*Recovery;
}
float EstimateGrossNetThrust(const FAircraftEnginePhysicsConfig& E,float N1Percent,
    const FAircraftAirData& AirData,float Recovery,const FVector& Axis)
{
    const float MassFlow=GrossAirMassFlow(E,N1Percent,AirData,Recovery);
    return FMath::Max(0.f,MassFlow*(E.ExhaustVelocityMps-FMath::Max(0.f,FVector::DotProduct(AirData.RelativeVelocityFRD,Axis)))+E.PressureThrustN);
}

FVector VectorThrustAxis(const FAircraftEngineSlotPhysics& Slot,const FAircraftEngineCommand& Command)
{
    const float Pitch=FMath::Clamp(Command.ThrustVectorPitch,-1.f,1.f)*Slot.MaximumVectorPitchRadians;
    const float Yaw=FMath::Clamp(Command.ThrustVectorYaw,-1.f,1.f)*Slot.MaximumVectorYawRadians;
    FVector Axis=FQuat(Slot.GimbalPitchAxisFRD,-Pitch).RotateVector(Slot.ThrustAxisFRD);
    Axis=FQuat(Slot.GimbalYawAxisFRD,-Yaw).RotateVector(Axis);
    return Axis.GetSafeNormal(UE_SMALL_NUMBER,FVector::ForwardVector);
}

void AddMountedLoad(const FAircraftPhysicsConfig& Config,const FAircraftBodyState& Body,
    const FAircraftEngineSlotPhysics& Slot,const FVector& Force,const FVector& Intrinsic,
    FAircraftForceMoment& Loads,float& ForceArmYaw)
{
    Loads.ForceBodyN+=Force;
    if(!Config.Fidelity.bIgnoreAsymmetricThrustTorque)
    {
        const FVector Arm=Slot.MountPositionDatumFRDM-Body.COMDatumFRDM;
        const FVector Moment=FVector::CrossProduct(Arm,Force);
        Loads.MomentBodyNm+=Moment+Intrinsic;
        ForceArmYaw+=float(Moment.Z);
    }
}
void AddInletLoad(const FAircraftPhysicsConfig& Config,const FAircraftBodyState& Body,
    const FAircraftEngineSlotPhysics& Slot,const FVector& Force,FAircraftForceMoment& Loads,float& ForceArmYaw)
{
    Loads.ForceBodyN+=Force;
    if(!Config.Fidelity.bIgnoreAsymmetricThrustTorque)
    {
        const FVector Moment=FVector::CrossProduct(Slot.InletPositionDatumFRDM-Body.COMDatumFRDM,Force);
        Loads.MomentBodyNm+=Moment;ForceArmYaw+=float(Moment.Z);
    }
}

void AddDetachedDrag(const FAircraftPhysicsConfig& Config,const FAircraftBodyState& Body,
    const FAircraftAirData& AirData,const FAircraftEngineSlotPhysics& Slot,
    FAircraftForceMoment& Loads,float& ForceArmYaw)
{
    if(Slot.Engine.ExposedMountDragAreaM2<=0 || AirData.TAS<=UE_SMALL_NUMBER) return;
    const FVector DragDirection=-AirData.RelativeVelocityFRD.GetSafeNormal();
    AddMountedLoad(Config,Body,Slot,DragDirection*AirData.DynamicPressure*Slot.Engine.ExposedMountDragAreaM2,
        FVector::ZeroVector,Loads,ForceArmYaw);
}

float EstimateJetThrust(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& Engine,
    float N1Percent,const FAircraftAirData& AirData,float Inlet)
{
    // Rotor speed correction uses inlet total temperature. Pressure recovery
    // separately reduces available net thrust in the reduced-order deck.
    const float TotalTemperatureRatio=AirData.TemperatureK*(1.f+.2f*FMath::Square(AirData.Mach))/SeaLevelTemperatureK;
    const float CorrectedN1=N1Percent/FMath::Sqrt(FMath::Max(.1f,TotalTemperatureRatio));
    if(Engine.NetThrustMap.Index!=MAX_uint16)
        return FMath::Max(0.f,EvaluateTable_Internal(Config.Tables,Engine.NetThrustMap,
            FVector(CorrectedN1,AirData.Mach,AirData.GeometricAltitudeM),0.f))*FMath::Clamp(Inlet,0.f,1.f);
    const float N=FMath::Clamp(CorrectedN1*.01f,0.f,1.2f);
    const float Sigma=FMath::Max(0.01f,AirData.Density/1.225f);
    const float MachFactor=EvaluateCurve_Internal(Config.Tables,Engine.ThrustVsMachCurve,AirData.Mach,1.f);
    // This is an explicitly net reduced-order deck with a fitted density/Mach lapse.
    return FMath::Max(0.f,Engine.MaxThrust*FMath::Pow(N,2.2f)*FMath::Pow(Sigma,0.7f)*MachFactor*FMath::Clamp(Inlet,0.f,1.f));
}

float EstimatedFuelDemand(const FAircraftEnginePhysicsConfig& Engine,float Thrust,float ShaftPower)
{
    const bool bShaft=Engine.Archetype==EAircraftEngineArchetype::PistonProp || Engine.Archetype==EAircraftEngineArchetype::Turboprop;
    const float Main=bShaft?Engine.BSFCKgPerJoule*FMath::Max(0.f,ShaftPower):Engine.TSFCKgPerNewtonSecond*FMath::Max(0.f,Thrust);
    return FMath::Max(Engine.IdleFuelFlowKgPerSecond,Main);
}

bool IsJet(const FAircraftEnginePhysicsConfig& E)
{
    return E.Archetype==EAircraftEngineArchetype::Turbofan || E.Archetype==EAircraftEngineArchetype::Turbojet;
}
bool IsPiston(const FAircraftEnginePhysicsConfig& E) { return E.Archetype==EAircraftEngineArchetype::PistonProp; }
uint8 CoreIndex(const FAircraftEnginePhysicsConfig& E) { return E.SpoolCount-1; }
float RPM(float Omega) { return Omega*60.f/TwoPi; }
float CorePercent(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineState& S)
{
    return IsPiston(E)?0.f:Percent(S.SpoolRadiansPerSecond[CoreIndex(E)],E.Spools[CoreIndex(E)].RatedRPM);
}
float PowerFromSpeed(float SpeedPercent,float IdlePercent)
{
    return FMath::Clamp((SpeedPercent-IdlePercent)/(100.f-IdlePercent),0.f,1.f);
}
int8 PropellerSense(const FAircraftEnginePhysicsConfig& E)
{
    return (IsPiston(E)?E.CrankshaftRotorSense:E.Spools[0].RotorSense)*E.GearboxRotationSense;
}
float RotorMomentum(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineState& S)
{
    float H=0;
    for(uint8 I=0;I<E.SpoolCount;++I)H+=E.Spools[I].RotorSense*E.Spools[I].RotorInertiaKgM2*S.SpoolRadiansPerSecond[I];
    if(!IsJet(E))H+=PropellerSense(E)*E.PropellerInertiaKgM2*S.PropellerRadiansPerSecond;
    if(IsPiston(E))H+=E.CrankshaftRotorSense*E.CrankshaftInertiaKgM2*S.CrankshaftRadiansPerSecond;
    return H;
}
bool HasRotorActivity(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineState& S)
{
    for(uint8 I=0;I<E.SpoolCount;++I)if(S.SpoolRadiansPerSecond[I]>UE_SMALL_NUMBER)return true;
    return !IsJet(E) && (S.PropellerRadiansPerSecond>UE_SMALL_NUMBER || (IsPiston(E) && S.CrankshaftRadiansPerSecond>UE_SMALL_NUMBER));
}
void Transition(FAircraftEngineState& S,EAircraftEngineOperatingState NewState)
{
    if(S.OperatingState!=NewState){S.OperatingState=NewState;++S.TransitionCounter;}
}

struct FEnginePowerSchedule { float Power=0; bool bReverseRequested=false; };
FEnginePowerSchedule ScheduleEnginePower(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineCommand& C,
    const FAircraftPropulsionEnvironment& Environment,bool bArcade,float Dt,FAircraftEngineState& S)
{
    FEnginePowerSchedule R;
    R.bReverseRequested=C.Throttle<0 && E.bReverseAvailable && (!E.bReverseRequiresGroundContact || Environment.bHasGroundContact);
    if(!IsJet(E))
    {
        R.bReverseRequested&=!C.bFeather;
        S.ReversePropellerDemand=R.bReverseRequested?-C.Throttle:0.f;
        S.ReverserDeployPercent=0;S.ReverserState=EAircraftReverserState::Unavailable;
        R.Power=R.bReverseRequested?S.ReversePropellerDemand*E.MaximumReversePowerFraction:FMath::Max(0.f,C.Throttle);
        return R;
    }
    bool bIdle=bArcade?S.AppliedPower<=E.ArcadeReverseIdlePowerMargin:true;
    if(!bArcade)
        for(uint8 I=0;I<E.SpoolCount;++I)
            bIdle&=Percent(S.SpoolRadiansPerSecond[I],E.Spools[I].RatedRPM)<=E.Spools[I].IdlePercent+E.ReverseIdleMarginPercent;
    const float Target=R.bReverseRequested?1.f:0.f;
    if(bIdle && S.ReverserDeployPercent!=Target)
    {
        const float Time=R.bReverseRequested?E.ReverserDeploySeconds:E.ReverserStowSeconds;
        S.ReverserDeployPercent=Time>0?FMath::FInterpConstantTo(S.ReverserDeployPercent,Target,Dt,1.f/Time):Target;
    }
    const auto NewState=!E.bReverseAvailable?EAircraftReverserState::Unavailable:
        (S.ReverserDeployPercent==0?EAircraftReverserState::Stowed:
        (S.ReverserDeployPercent==1?EAircraftReverserState::Deployed:EAircraftReverserState::InTransit));
    if(S.ReverserState!=NewState){S.ReverserState=NewState;++S.TransitionCounter;}
    if(R.bReverseRequested && S.ReverserDeployPercent==1)R.Power=-C.Throttle*E.MaximumReversePowerFraction;
    else if(!R.bReverseRequested && S.ReverserDeployPercent==0)R.Power=FMath::Max(0.f,C.Throttle);
    return R;
}
float JetForceMultiplier(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineState& S)
{
    return FMath::Lerp(1.f,-E.JetReverseEffectiveness,S.ReverserDeployPercent);
}
float StarterScale(const FAircraftEnginePhysicsConfig& E,float CoreSpeedPercent)
{
    const auto& Core=E.Spools[CoreIndex(E)];
    return CoreSpeedPercent<=E.LightoffCorePercent?1.f:
        FMath::Clamp((Core.StarterDisengagePercent-CoreSpeedPercent)/(Core.StarterDisengagePercent-E.LightoffCorePercent),0.f,1.f);
}
bool CombustionSpeedReady(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineState& S)
{
    return IsPiston(E)?RPM(S.CrankshaftRadiansPerSecond)>=E.CrankingLightoffRPM:CorePercent(E,S)>=E.LightoffCorePercent;
}
bool StarterRequested(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineCommand& C,const FAircraftEngineState& S,bool bSeized)
{
    if(!C.bStarter || C.bCutoff || bSeized)return false;
    return IsPiston(E)?RPM(S.CrankshaftRadiansPerSecond)<E.IdleCrankshaftRPM:
        CorePercent(E,S)<E.Spools[CoreIndex(E)].StarterDisengagePercent;
}
float SpoolTorqueGain(const FAircraftPhysicsConfig& Config,const FAircraftEngineSpoolPhysics& Spool,
    float SpeedPercent,float Power,float Recovery)
{
    return FMath::Max(0.f,EvaluateCurve_Internal(Config.Tables,Spool.TorqueCurve,SpeedPercent,1.f)*
        EvaluateTable_Internal(Config.Tables,Spool.TorqueMap,FVector(SpeedPercent,Power,Recovery),1.f));
}
float SpoolResponseSeconds(const FAircraftEngineSpoolPhysics& Spool,float Previous,float Target,bool bCombustion)
{
    if(Target>=Previous)return Spool.AccelerationSeconds;
    return bCombustion?Spool.DecelerationSeconds:Spool.CoastdownSeconds;
}
float IntegrateGasSpool(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& E,uint8 Index,
    float Previous,float Power,const FAircraftAirData& Air,float Recovery,float Dt,bool bCombust,bool bStarting,bool bSeized)
{
    const auto& Spool=E.Spools[Index];
    if(bSeized)return FMath::Max(0.f,Previous-E.SeizureBrakingTorqueNm/Spool.RotorInertiaKgM2*Dt);
    const float SpeedPercent=Percent(Previous,Spool.RatedRPM);
    const float TargetPercent=bCombust?FMath::Lerp(Spool.IdlePercent,100.f,Power):
        FMath::Min(Air.TAS*Spool.WindmillPercentPerMps,Spool.MaximumWindmillPercent);
    const float Target=RatedOmega(Spool.RatedRPM)*TargetPercent*.01f;
    const float Time=SpoolResponseSeconds(Spool,Previous,Target,bCombust);
    const float Rate=SpoolTorqueGain(Config,Spool,SpeedPercent,Power,Recovery)/Time;
    const float Starter=bStarting && Index==CoreIndex(E)?Spool.StarterTorqueNm*StarterScale(E,SpeedPercent):0.f;
    return (Previous+Dt*(Rate*Target+Starter/Spool.RotorInertiaKgM2))/(1.f+Dt*Rate);
}

float FallbackPitchCoefficient(float Pitch,float ForwardPitch,float ForwardValue,float ZeroPitch,float ReversePitch,float ReverseValue)
{
    if(Pitch>=ZeroPitch)return FMath::GetMappedRangeValueClamped(FVector2D(ZeroPitch,ForwardPitch),FVector2D(0,ForwardValue),Pitch);
    return FMath::GetMappedRangeValueClamped(FVector2D(ReversePitch,ZeroPitch),FVector2D(ReverseValue,0),Pitch);
}
float PositivePitchCoefficient(const FAircraftEnginePhysicsConfig& E,float Angle,float Low,float High,float Feather)
{
    if(Angle<=E.PropellerMinPitchRadians)return Low;
    if(Angle<=E.PropellerMaxPitchRadians)return FMath::GetMappedRangeValueClamped(
        FVector2D(E.PropellerMinPitchRadians,E.PropellerMaxPitchRadians),FVector2D(Low,High),Angle);
    return FMath::GetMappedRangeValueClamped(FVector2D(E.PropellerMaxPitchRadians,E.FeatherPitchRadians),FVector2D(High,Feather),Angle);
}
float StaticPitchThrustCoefficient(const FAircraftEnginePhysicsConfig& E,float Pitch)
{
    return Pitch<=E.PropellerMinPitchRadians?FallbackPitchCoefficient(Pitch,E.PropellerMinPitchRadians,E.StaticPropellerCT,
        E.ZeroThrustPitchRadians,E.ReversePitchRadians,E.StaticReversePropellerCT):
        PositivePitchCoefficient(E,Pitch,E.StaticPropellerCT,E.HighPitchPropellerCT,E.FeatheredPropellerCT);
}
struct FPropellerCoefficients { float CT=0,CQ=0,EquivalentAirRPS=0; };
FPropellerCoefficients PropellerCoefficients(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& E,
    const FAircraftAirData& Air,const FVector& Axis,float Omega,float Pitch)
{
    const float RPS=FMath::Abs(Omega)/TwoPi;
    const float AxialSpeed=FVector::DotProduct(Air.RelativeVelocityFRD,Axis);
    const float Radius=E.PropellerDiameterM*.5f*E.PropellerReferenceRadiusFraction;
    const float Inflow=FMath::Atan2(AxialSpeed,FMath::Abs(Omega)*Radius);
    FPropellerCoefficients R;
    const float EffectivePitch=Pitch-Inflow;
    const float Lift=StaticPitchThrustCoefficient(E,EffectivePitch);
    const float DragCQ=Pitch<=E.PropellerMinPitchRadians?FMath::GetMappedRangeValueClamped(
        FVector2D(E.ReversePitchRadians,E.PropellerMinPitchRadians),FVector2D(E.StaticReversePropellerCQ,E.StaticPropellerCQ),Pitch):
        PositivePitchCoefficient(E,Pitch,E.StaticPropellerCQ,E.HighPitchPropellerCQ,E.FeatheredPropellerCQ);
    const float Drag=DragCQ*E.PropellerDiameterM/Radius;
    R.CT=Lift*FMath::Cos(Inflow)-Drag*FMath::Sin(Inflow);
    R.CQ=Radius/E.PropellerDiameterM*(Lift*FMath::Sin(Inflow)+Drag*FMath::Cos(Inflow));
    R.EquivalentAirRPS=AxialSpeed/(TwoPi*Radius);
    const float Advance=RPS>UE_SMALL_NUMBER?AxialSpeed/(RPS*E.PropellerDiameterM):0.f;
    auto MapPitch=[&](FAircraftTableHandle Handle)
    {
        return Handle.Index<Config.Tables.TableCount && Config.Tables.Tables[Handle.Index].AxisUnits[1]==EAircraftTableUnits::Degrees?
            FMath::RadiansToDegrees(Pitch):Pitch;
    };
    if(E.PropellerCTMap.Index!=MAX_uint16)R.CT=EvaluateTable_Internal(Config.Tables,E.PropellerCTMap,
        FVector(Advance,MapPitch(E.PropellerCTMap),RPM(Omega)),0.f);
    if(E.PropellerCQMap.Index!=MAX_uint16)R.CQ=EvaluateTable_Internal(Config.Tables,E.PropellerCQMap,
        FVector(Advance,MapPitch(E.PropellerCQMap),RPM(Omega)),0.f);
    return R;
}
float UpdatePropellerPitch(const FAircraftEnginePhysicsConfig& E,const FAircraftEngineCommand& C,float Dt,FAircraftEngineState& S)
{
    float Pitch=E.PropellerMinPitchRadians;
    if(C.bFeather)Pitch=E.FeatherPitchRadians;
    else if(S.ReversePropellerDemand>0)
        Pitch=FMath::Lerp(E.ZeroThrustPitchRadians,E.ReversePitchRadians,S.ReversePropellerDemand);
    else if(E.PropellerControl==EAircraftPropellerControl::ConstantSpeed || E.bConstantSpeedPropeller)
    {
        const float Error=C.PropellerRPM*E.RatedPropellerRPM-RPM(S.PropellerRadiansPerSecond);
        const float Proposed=FMath::Clamp(S.GovernorIntegral+Error*Dt,-E.GovernorIntegralLimitRPMSeconds,E.GovernorIntegralLimitRPMSeconds);
        const float ProposedPitch=E.PropellerMinPitchRadians-E.GovernorGain*Error-E.GovernorIntegralGain*Proposed;
        if((ProposedPitch>E.PropellerMinPitchRadians && ProposedPitch<E.PropellerMaxPitchRadians) ||
            (ProposedPitch<=E.PropellerMinPitchRadians && Error<0) || (ProposedPitch>=E.PropellerMaxPitchRadians && Error>0))
            S.GovernorIntegral=Proposed;
        Pitch=FMath::Clamp(E.PropellerMinPitchRadians-E.GovernorGain*Error-E.GovernorIntegralGain*S.GovernorIntegral,
            E.PropellerMinPitchRadians,E.PropellerMaxPitchRadians);
    }
    else if(E.PropellerControl!=EAircraftPropellerControl::FixedPitch)
        Pitch=FMath::Lerp(E.PropellerMinPitchRadians,E.PropellerMaxPitchRadians,(C.PropellerPitch+1.f)*.5f);
    S.PropellerPitchRadians=FMath::FInterpConstantTo(S.PropellerPitchRadians,Pitch,Dt,E.PropellerPitchSlewRadiansPerSecond);
    return S.PropellerPitchRadians;
}

// Backward torque balance on the propeller coordinate. Drive-shaft inertias and
// torques are reflected through G; power-limited turbine torque is solved inside
// the same monotone balance instead of introducing a low-RPM numerical clamp.
float SolveDrivetrain(float Previous,float Inertia,float Friction,float QuadraticDrag,float ConstantTorque,
    float TurbinePower,float MaximumPropTorque,float Dt)
{
    const float A=Dt*QuadraticDrag,B=Inertia+Dt*Friction;
    auto ConstantSolution=[&](float Torque)
    {
        const float RHS=FMath::Max(0.f,Inertia*Previous+Dt*(ConstantTorque+Torque));
        return A==0?RHS/B:2.f*RHS/(B+FMath::Sqrt(B*B+4.f*A*RHS));
    };
    if(TurbinePower<=0)return ConstantSolution(0);
    const float Upper=ConstantSolution(MaximumPropTorque);
    if(Upper*MaximumPropTorque<=TurbinePower)return Upper;
    float Low=0,High=Upper;
    // A fixed bounded root solve; no curve evaluation or heap work in iterations.
    for(int32 I=0;I<20;++I)
    {
        const float Mid=(Low+High)*.5f;
        const float Drive=FMath::Min(MaximumPropTorque,TurbinePower/FMath::Max(Mid,UE_SMALL_NUMBER));
        const float Residual=Inertia*(Mid-Previous)+Dt*(Friction*Mid+QuadraticDrag*Mid*Mid-ConstantTorque-Drive);
        if(Residual>0)High=Mid;else Low=Mid;
    }
    return (Low+High)*.5f;
}
struct FAircraftEngineStepPrediction
{
    FAircraftEngineState Next;
    float BaseThrust=0,ShaftPower=0,PropellerThrust=0,PropellerTorque=0;
    bool bStarting=false;
};
void PredictShaftDrivetrain(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& E,
    const FAircraftAirData& Air,const FVector& Axis,const FAircraftEngineCommand& C,const FAircraftEngineState& Previous,
    float Power,float Dt,bool bCanCombust,bool bSeized,float Capability,FAircraftEngineStepPrediction& R)
{
    auto& S=R.Next;
    UpdatePropellerPitch(E,C,Dt,S);
    const auto Coeff=PropellerCoefficients(Config,E,Air,Axis,Previous.PropellerRadiansPerSecond,S.PropellerPitchRadians);
    const float G=E.GearRatio,OldDrive=Previous.PropellerRadiansPerSecond*G;
    float DriveTorque=0,AvailablePower=0,Starter=0,GasFriction=0,GasWindTorque=0;
    float Inertia=E.PropellerInertiaKgM2+(IsPiston(E)?E.CrankshaftInertiaKgM2:E.Spools[0].RotorInertiaKgM2)*G*G;
    if(IsPiston(E))
    {
        const float PressureRatio=EvaluateTable_Internal(Config.Tables,E.CompressorPressureRatioMap,
            FVector(Percent(OldDrive,E.RatedPropellerRPM*G),Air.PressurePa,0.f),E.CompressorPressureRatio);
        // Compressor supply and the engine's boost regulator are separate physical limits.
        // Ratio=1 (the default) retains the naturally aspirated pressure lapse.
        const float AvailableMAP=FMath::Min(Air.PressurePa*PressureRatio,E.MaximumManifoldPressurePa);
        const float Pumping=FMath::Clamp(RPM(OldDrive)/E.IdleCrankshaftRPM,0.f,1.f);
        const float PumpingMAP=FMath::Lerp(E.ClosedThrottleMAPFraction*AvailableMAP,AvailableMAP,Power);
        S.MAP_Pa=Approach(Previous.MAP_Pa,FMath::Lerp(AvailableMAP,PumpingMAP,Pumping),E.ManifoldPressureTimeSeconds,Dt);
        const float Gain=FMath::Max(0.f,EvaluateTable_Internal(Config.Tables,E.PistonTorqueMap,
            FVector(Percent(OldDrive,E.RatedPropellerRPM*G),S.MAP_Pa,C.Mixture),1.f));
        DriveTorque=bCanCombust?E.MaximumShaftPowerW/RatedOmega(E.RatedPropellerRPM*G)*
            S.MAP_Pa/E.MaximumManifoldPressurePa*C.Mixture*Gain*Capability:0.f;
        Starter=R.bStarting?E.CrankshaftStarterTorqueNm:0.f;
    }
    else
    {
        const float CorePower=E.SpoolCount==1?Power:
            PowerFromSpeed(CorePercent(E,S),E.Spools[CoreIndex(E)].IdlePercent);
        const float Gain=SpoolTorqueGain(Config,E.Spools[0],Percent(OldDrive,E.Spools[0].RatedRPM),Power,S.InletRecovery);
        const float GasPower=bCanCombust?E.MaximumShaftPowerW*FMath::Lerp(E.IdleShaftPowerFraction,1.f,CorePower)*Capability*Gain:0.f;
        if(E.bFreeTurbine)AvailablePower=GasPower;
        else
        {
            // Fixed-shaft N1 is part of the gas generator: use its authored
            // speed/torque calibration at rated speed, rather than the free
            // power turbine's independent power-to-load torque conversion.
            DriveTorque=FMath::Min(E.MaximumShaftTorqueNm,GasPower/RatedOmega(E.Spools[0].RatedRPM));
            if(!bCanCombust)
            {
                const auto& N1=E.Spools[0];
                const float Target=RatedOmega(N1.RatedRPM)*FMath::Min(Air.TAS*N1.WindmillPercentPerMps,N1.MaximumWindmillPercent)*.01f;
                const float Time=SpoolResponseSeconds(N1,OldDrive,Target,false);
                GasFriction=N1.RotorInertiaKgM2*Gain/Time;
                GasWindTorque=GasFriction*Target;
            }
        }
        if(E.SpoolCount==1 && R.bStarting)Starter=E.Spools[0].StarterTorqueNm*StarterScale(E,CorePercent(E,Previous));
    }
    const float Diameter=E.PropellerDiameterM;
    const float DiameterSquared=Diameter*Diameter,DiameterFourth=DiameterSquared*DiameterSquared;
    const float TorqueFactor=Air.Density*DiameterFourth*Diameter;
    const float Quadratic=FMath::Max(0.f,Coeff.CQ)*TorqueFactor/(TwoPi*TwoPi);
    const float AirTerm=E.PropellerCQMap.Index==MAX_uint16?FMath::Square(Coeff.EquivalentAirRPS):0.f;
    const float WindTorque=Coeff.CQ<0?-Coeff.CQ*TorqueFactor*(FMath::Square(Previous.PropellerRadiansPerSecond/TwoPi)+AirTerm):0.f;
    const float ConstantTorque=(DriveTorque+Starter+GasWindTorque-(bSeized?E.SeizureBrakingTorqueNm:0.f))*G+
        WindTorque-FMath::Max(0.f,Coeff.CQ)*TorqueFactor*AirTerm;
    S.PropellerRadiansPerSecond=SolveDrivetrain(Previous.PropellerRadiansPerSecond,Inertia,
        (E.ShaftFrictionNmPerRadPerSecond+GasFriction)*G*G,Quadratic,ConstantTorque,AvailablePower,E.MaximumShaftTorqueNm*G,Dt);
    const float NewDrive=S.PropellerRadiansPerSecond*G;
    if(IsPiston(E))S.CrankshaftRadiansPerSecond=NewDrive;else S.SpoolRadiansPerSecond[0]=NewDrive;
    if(!IsPiston(E) && E.bFreeTurbine)DriveTorque=AvailablePower>0?FMath::Min(E.MaximumShaftTorqueNm,AvailablePower/FMath::Max(NewDrive,UE_SMALL_NUMBER)):0.f;
    S.ShaftTorqueNm=DriveTorque;R.ShaftPower=DriveTorque*NewDrive;S.ShaftPowerW=R.ShaftPower;
    const float SpeedSquared=FMath::Square(S.PropellerRadiansPerSecond/TwoPi);
    const float ThrustAirTerm=E.PropellerCTMap.Index==MAX_uint16?FMath::Square(Coeff.EquivalentAirRPS):0.f;
    R.PropellerThrust=Coeff.CT*Air.Density*(SpeedSquared+ThrustAirTerm)*DiameterFourth;
    R.PropellerTorque=Coeff.CQ*TorqueFactor*(SpeedSquared+AirTerm);
    if(!bCanCombust)
    {
        const float FeatherFraction=FMath::GetMappedRangeValueClamped(FVector2D(E.PropellerMinPitchRadians,E.FeatherPitchRadians),
            FVector2D(1.f,E.FeatheredWindmillDragFraction),S.PropellerPitchRadians);
        R.PropellerThrust=-Air.DynamicPressure*E.WindmillDragAreaM2*(bSeized?E.StoppedRotorDragCoefficient:
            E.WindmillDragCoefficient*FeatherFraction);
    }
    S.AppliedPower=bCanCombust && E.MaximumShaftPowerW>0?FMath::Clamp(R.ShaftPower/E.MaximumShaftPowerW,0.f,1.f):0.f;
    S.AppliedThrottle=S.PropellerPitchRadians<E.ZeroThrustPitchRadians?-S.AppliedPower:S.AppliedPower;
    if(C.bFeather)S.StatusFlags|=Feathered;
}
FAircraftEngineStepPrediction PredictEngineStep(const FAircraftPhysicsConfig& Config,const FAircraftEngineSlotPhysics& Slot,
    const FAircraftAirData& Air,const FAircraftEngineCommand& C,const FAircraftEngineState& Previous,float Dt,
    bool bCanCombust,bool bSeized,float Capability,const FAircraftPropulsionEnvironment& Environment)
{
    FAircraftEngineStepPrediction R;R.Next=Previous;
    auto& S=R.Next;const auto& E=Slot.Engine;
    S.StatusFlags=0;S.InletRecovery=InletRecovery(Air.Mach,E.InletPressureRecovery);
    const auto Schedule=ScheduleEnginePower(E,C,Environment,Config.Execution.bSimpleSpool,Dt,S);
    const FVector Axis=VectorThrustAxis(Slot,C);
    if(Config.Execution.bSimpleSpool)
    {
        S.AppliedPower=FMath::FInterpConstantTo(Previous.AppliedPower,bCanCombust?Schedule.Power:0.f,Dt,E.ThrottleSpoolRate);
        R.BaseThrust=IsJet(E)?EstimateJetThrust(Config,E,S.AppliedPower*100.f,Air,S.InletRecovery)*Capability:
            E.MaxThrust*S.AppliedPower*Capability;
        R.ShaftPower=E.MaximumShaftPowerW*S.AppliedPower*Capability;
        if(!IsJet(E))UpdatePropellerPitch(E,C,Dt,S);
        S.AppliedThrottle=(IsJet(E)?JetForceMultiplier(E,S)<0:S.PropellerPitchRadians<E.ZeroThrustPitchRadians)?-S.AppliedPower:S.AppliedPower;
        if(IsJet(E))PredictEngineNozzle_Internal(Config,E,Air,C,Previous,Dt,bCanCombust,false,Environment,S);
        return R;
    }
    R.bStarting=StarterRequested(E,C,Previous,bSeized);
    for(uint8 I=0;I<E.SpoolCount;++I)
    {
        if(!IsJet(E) && I==0)continue; // the propeller coordinate owns this shaft
        S.SpoolRadiansPerSecond[I]=IntegrateGasSpool(Config,E,I,Previous.SpoolRadiansPerSecond[I],Schedule.Power,
            Air,S.InletRecovery,Dt,bCanCombust,R.bStarting,bSeized);
    }
    if(IsJet(E))
    {
        const float N1=Percent(S.SpoolRadiansPerSecond[0],E.Spools[0].RatedRPM);
        S.AppliedPower=bCanCombust?PowerFromSpeed(N1,E.Spools[0].IdlePercent):0.f;
        R.BaseThrust=(E.ThrustDefinition==EAircraftThrustDefinition::GrossMomentum?
            EstimateGrossNetThrust(E,N1,Air,S.InletRecovery,Axis):EstimateJetThrust(Config,E,N1,Air,S.InletRecovery))*Capability;
        S.AppliedThrottle=JetForceMultiplier(E,S)<0?-S.AppliedPower:S.AppliedPower;
    }
    else
    {
        PredictShaftDrivetrain(Config,E,Air,Axis,C,Previous,Schedule.Power,Dt,bCanCombust,bSeized,Capability,R);
    }
    const float NewSpeed=IsPiston(E)?S.CrankshaftRadiansPerSecond:S.SpoolRadiansPerSecond[0];
    const float OldSpeed=IsPiston(E)?Previous.CrankshaftRadiansPerSecond:Previous.SpoolRadiansPerSecond[0];
    S.StatusFlags|=NewSpeed>OldSpeed?SpoolingUp:(NewSpeed<OldSpeed?SpoolingDown:0);
    if(IsJet(E))PredictEngineNozzle_Internal(Config,E,Air,C,Previous,Dt,bCanCombust,R.bStarting,Environment,S);
    if(R.bStarting)S.StatusFlags|=Starter;
    return R;
}

float OilPressureTarget(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& E,
    float AccessoryRPM,float IdleAccessoryRPM,float RatedAccessoryRPM)
{
    if(AccessoryRPM<=0)return 0.f; // a stopped accessory pump supplies no pressure
    float Pressure=AccessoryRPM<=IdleAccessoryRPM?E.IdleOilPressurePsi*AccessoryRPM/IdleAccessoryRPM:
        FMath::Lerp(E.IdleOilPressurePsi,E.RatedOilPressurePsi,(AccessoryRPM-IdleAccessoryRPM)/(RatedAccessoryRPM-IdleAccessoryRPM));
    if(E.OilPressureCurve.Index!=MAX_uint16)
        Pressure=E.RatedOilPressurePsi*EvaluateCurve_Internal(Config.Tables,E.OilPressureCurve,AccessoryRPM/RatedAccessoryRPM,0.f);
    return FMath::Clamp(Pressure,0.f,E.OilReliefPressurePsi);
}
FAircraftEngineCommand AllocateJetAugmentation(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& E,
    const FAircraftAirData& Air,const FAircraftEngineCommand& C,const FAircraftEngineState& PreviousEngine,
    float Dt,bool bCanCombust,bool bStarting,float AvailableFuel,float BaseDryDemand,
    const FAircraftPropulsionEnvironment& Environment,FAircraftEngineState& S)
{
    float FuelScalar=FMath::Max(0.f,1.f+S.NozzleFuelDelta);
    float DryDemand=BaseDryDemand*FuelScalar;
    const float FullDemand=DryDemand+AugmentationFuelIncrement_Internal(Config,E,S.RequestedAugmentation)*FuelScalar;
    // The pure powered prediction already owns the correct travel/timer state.
    // Re-evaluate it only when fuel limits requested augmentation; a dry-only
    // engine and fully funded demand need no second nozzle/pump integration.
    if(Config.Fidelity.bInfiniteFuel || S.RequestedAugmentation<=0 || FullDemand<=AvailableFuel+1.e-6f)return C;
    auto AllocatedCommand=C;
    if(E.Augmentation.Mode==EAircraftAugmentationMode::Staged)
    {
        // Residual fuel maps need not be monotone with actuator error.
        // Evaluate every eligible stage from the same prior state instead
        // of skipping stages using the full-demand residual as a scalar.
        const float Requested=S.RequestedAugmentation;
        const auto NominalState=S;
        AllocatedCommand.MaximumAugmentationPowerFraction=0.f;
        PredictEngineNozzle_Internal(Config,E,Air,AllocatedCommand,PreviousEngine,Dt,bCanCombust,bStarting,Environment,S);
        for(int32 Stage=E.Augmentation.StageCount-1;Stage>=0;--Stage)
        {
            const float Power=E.Augmentation.PowerFractions[Stage];
            if(Power>Requested)continue;
            auto Candidate=NominalState;auto CandidateCommand=C;
            CandidateCommand.MaximumAugmentationPowerFraction=Power;
            PredictEngineNozzle_Internal(Config,E,Air,CandidateCommand,PreviousEngine,Dt,bCanCombust,bStarting,Environment,Candidate);
            const float Scalar=FMath::Max(0.f,1.f+Candidate.NozzleFuelDelta);
            const float Demand=(BaseDryDemand+AugmentationFuelIncrement_Internal(Config,E,Power))*Scalar;
            if(Demand<=AvailableFuel+1.e-6f)
            {
                S=Candidate;AllocatedCommand=CandidateCommand;break;
            }
        }
    }
    else
    {
        AllocatedCommand.MaximumAugmentationPowerFraction=
            LimitAugmentationFuel_Internal(Config,E,S.RequestedAugmentation,FuelScalar>0?FMath::Max(0.f,AvailableFuel-DryDemand)/FuelScalar:MAX_flt);
        for(uint8 Pass=0;Pass<24;++Pass)
        {
            PredictEngineNozzle_Internal(Config,E,Air,AllocatedCommand,PreviousEngine,Dt,bCanCombust,bStarting,Environment,S);
            FuelScalar=FMath::Max(0.f,1.f+S.NozzleFuelDelta);DryDemand=BaseDryDemand*FuelScalar;
            if(S.AppliedAugmentation<=0||
                DryDemand+AugmentationFuelIncrement_Internal(Config,E,S.AppliedAugmentation)*FuelScalar<=AvailableFuel+1.e-6f)break;
            const float Limit=LimitAugmentationFuel_Internal(Config,E,S.AppliedAugmentation,
                FuelScalar>0?FMath::Max(0.f,AvailableFuel-DryDemand)/FuelScalar:MAX_flt);
            AllocatedCommand.MaximumAugmentationPowerFraction=Pass==22?0.f:FMath::Min(Limit,AllocatedCommand.MaximumAugmentationPowerFraction);
        }
    }
    return AllocatedCommand;
}

struct FEngineAccessoryOperatingPoint { float RPM=0,PressurePsi=0; };
FEngineAccessoryOperatingPoint EngineAccessoryOperatingPoint(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& E,
    const FAircraftEngineState& S,bool bCombust)
{
    const bool bArcade=Config.Execution.bSimpleSpool;
    const float IdleRPM=IsPiston(E)?E.IdleCrankshaftRPM:E.Spools[CoreIndex(E)].RatedRPM*E.Spools[CoreIndex(E)].IdlePercent*.01f;
    const float RatedRPM=IsPiston(E)?E.RatedPropellerRPM*E.GearRatio:E.Spools[CoreIndex(E)].RatedRPM;
    const float DriveRPM=bArcade?(bCombust?FMath::Lerp(IdleRPM,RatedRPM,S.AppliedPower):0.f):
        (IsPiston(E)?RPM(S.CrankshaftRadiansPerSecond):RPM(S.SpoolRadiansPerSecond[CoreIndex(E)]));
    const float AccessoryRPM=DriveRPM*E.AccessoryDriveRatio;
    const float Pressure=bArcade?(bCombust?FMath::Min(FMath::Lerp(E.IdleOilPressurePsi,E.RatedOilPressurePsi,S.AppliedPower),E.OilReliefPressurePsi):0.f):
        OilPressureTarget(Config,E,AccessoryRPM,IdleRPM*E.AccessoryDriveRatio,RatedRPM*E.AccessoryDriveRatio);
    return {AccessoryRPM,Pressure};
}
void StepEngineAuxiliaries(const FAircraftPhysicsConfig& Config,const FAircraftEnginePhysicsConfig& E,
    const FAircraftAirData& Air,float Dt,bool bCombust,FAircraftEngineState& S)
{
    const bool bArcade=Config.Execution.bSimpleSpool;
    const auto Accessory=EngineAccessoryOperatingPoint(Config,E,S,bCombust);
    S.AccessoryRPM=Accessory.RPM;
    const float Pressure=Accessory.PressurePsi;
    S.OilPressurePsi=bArcade?Pressure:Approach(S.OilPressurePsi,Pressure,E.OilPressureResponseSeconds,Dt);
    if(bCombust && !S.bCombusting)S.StartupElapsedSeconds=0.f;
    const float Envelope=bCombust && E.StartupThermalDecaySeconds>0?
        FMath::Clamp(1.f-S.StartupElapsedSeconds/E.StartupThermalDecaySeconds,0.f,1.f):0.f;
    const float Ambient=Air.TemperatureK-273.15f;
    const float SteadyEGT=bCombust?FMath::Lerp(FMath::Max(Ambient,E.IdleEGTCelsius),E.MaxEGTCelsius,S.AppliedPower):Ambient;
    const float EGTTarget=SteadyEGT+FMath::Max(0.f,E.StartupEGTPeakCelsius-SteadyEGT)*Envelope;
    S.EGT_C=bArcade?EGTTarget:Approach(S.EGT_C,EGTTarget,E.ThermalTimeSeconds,Dt);
    if(!IsPiston(E))
    {
        const float SteadyTIT=bCombust?FMath::Lerp(FMath::Max(Ambient,E.IdleTITCelsius),E.MaxTITCelsius,S.AppliedPower):Ambient;
        const float TITTarget=SteadyTIT+FMath::Max(0.f,E.StartupTITPeakCelsius-SteadyTIT)*Envelope;
        S.TIT_C=bArcade?TITTarget:Approach(S.TIT_C,TITTarget,E.ThermalTimeSeconds,Dt);
        if(S.TIT_C>E.MaxTITCelsius)S.StatusFlags|=Overtemperature;
    }
    else S.TIT_C=Ambient;
    if(S.EGT_C>E.MaxEGTCelsius)S.StatusFlags|=Overtemperature;
    S.StartupElapsedSeconds=bCombust?FMath::Min(S.StartupElapsedSeconds+Dt,E.StartupThermalDecaySeconds):0.f;
    S.bCombusting=bCombust;
}
}

void InitializeEngineControlInputs_Internal(const FAircraftPhysicsConfig& Config, FAircraftInput& Input, uint8 FirstSlot)
{
    Input.EnginesNumber = Config.EngineCount;
    for (uint8 I = FirstSlot; I < Config.EngineCount; ++I)
    {
        auto& Engine = Input.EngineCommandInput[I];
        Engine = {};
        const auto Start = Config.Engines[I].StartCondition;
        Engine.bCutoff = Start == EAircraftEngineStartCondition::Cold;
        Engine.bIgnition = !Engine.bCutoff;
        Engine.Throttle = Start == EAircraftEngineStartCondition::Airborne ? .5f : 0.f;
    }
}

void ResolveEngineCommands_Internal(const FAircraftPhysicsConfig& Config, const FEngineCommandInput (&Inputs)[AircraftInputLimits::MaxEngines], FAircraftEngineCommands& Out)
{
    Out = {}; Out.Count = Config.EngineCount;
    for (uint8 I = 0; I < Config.EngineCount; ++I)
    {
        const auto Input = Inputs[I].Sanitized();
        auto& C = Out.Engines[I];
        C.Throttle = Input.Throttle;
        C.Mixture = Input.Mixture;
        C.PropellerRPM = Input.PropellerRPM;
        C.PropellerPitch = Input.PropellerPitch;
        C.ThrustVectorPitch = Input.ThrustVectorPitch;
        C.ThrustVectorYaw = Input.ThrustVectorYaw;
        C.bStarter = Input.bStarter;
        C.bIgnition = Input.bIgnition;
        C.bCutoff = Input.bCutoff;
        C.AugmentationFraction = Input.AugmentationFraction;
        C.bFeather = Input.bFeather;
        C.PilotThrottle = C.Throttle; C.bPilotThrottlePresent = true;
    }
}

void ApplyEngineAutothrottle_Internal(float Minimum,const FAircraftPhysicsState& State,FAircraftEngineCommands& Commands)
{
    if(Minimum<=0)return;
    for(uint8 I=0;I<Commands.Count;++I)
    {
        auto& C=Commands.Engines[I];
        if(!C.bPilotThrottlePresent){C.PilotThrottle=C.Throttle;C.bPilotThrottlePresent=true;}
        if(C.Throttle>=0 && State.Engines[I].ReverserDeployPercent==0 && C.bIgnition && !C.bCutoff &&
            State.Engines[I].OperatingState!=EAircraftEngineOperatingState::Failed)
            C.Throttle=FMath::Max(C.Throttle,Minimum);
    }
}

void InitializePropulsion_Internal(const FAircraftPhysicsConfig& Config,FAircraftPhysicsState& State)
{
    for(uint8 I=0;I<Config.EngineCount;++I)
    {
        State.Engines[I]={};const auto& Slot=Config.Engines[I];const auto& E=Slot.Engine;auto& S=State.Engines[I];
        S.PropellerPitchRadians=E.PropellerMinPitchRadians;
        S.AfterburnerState=IsJet(E)&&E.bHasAfterburner?EAircraftAfterburnerState::Off:EAircraftAfterburnerState::Unavailable;
        S.ReverserState=IsJet(E)&&E.bReverseAvailable?EAircraftReverserState::Stowed:EAircraftReverserState::Unavailable;
        if(IsPiston(E))S.MAP_Pa=SeaLevelPressurePa;
        if(Slot.StartCondition!=EAircraftEngineStartCondition::Cold)
        {
            const float Power=Slot.StartCondition==EAircraftEngineStartCondition::Airborne?.5f:0.f;
            if(!Config.Execution.bSimpleSpool)
            {
                for(uint8 J=0;J<E.SpoolCount;++J)
                    S.SpoolRadiansPerSecond[J]=RatedOmega(E.Spools[J].RatedRPM)*FMath::Lerp(E.Spools[J].IdlePercent,100.f,Power)*.01f;
                if(!IsJet(E))
                {
                    S.PropellerRadiansPerSecond=IsPiston(E)?FMath::Lerp(RatedOmega(E.IdleCrankshaftRPM)/E.GearRatio,
                        RatedOmega(E.RatedPropellerRPM),Power):S.SpoolRadiansPerSecond[0]/E.GearRatio;
                    if(IsPiston(E))S.CrankshaftRadiansPerSecond=S.PropellerRadiansPerSecond*E.GearRatio;
                }
            }
            S.AppliedPower=S.AppliedThrottle=Power;S.OperatingState=EAircraftEngineOperatingState::Running;
            S.bCombusting=true;S.StartupElapsedSeconds=E.StartupThermalDecaySeconds;
            S.EGT_C=FMath::Lerp(E.IdleEGTCelsius,E.MaxEGTCelsius,Power);
            if(!IsPiston(E))S.TIT_C=FMath::Lerp(E.IdleTITCelsius,E.MaxTITCelsius,Power);
        }
        // RunningIdle/Airborne describe an already-running engine, so seed the
        // steady accessory state without simulating a cold pressure build.
        const auto Accessory=EngineAccessoryOperatingPoint(Config,E,S,S.bCombusting);
        S.AccessoryRPM=Accessory.RPM;S.OilPressurePsi=Accessory.PressurePsi;
        if(IsJet(E))InitializeEngineNozzle_Internal(Config,E,Slot.StartCondition!=EAircraftEngineStartCondition::Cold,S);
        S.LastRotorAngularMomentum=RotorMomentum(E,S);S.bRotorMomentumPrimed=true;
    }
}

void PreparePropulsionFuelDemand_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    const FAircraftAirData& Air,const FAircraftEngineCommands& Commands,const FAircraftDamageState& Damage,
    const FAircraftPhysicsState& State,FAircraftFuelDemand& Out,const FAircraftPropulsionEnvironment& Environment)
{
    Out={};Out.Count=Config.EngineCount;
    for(uint8 I=0;I<Config.EngineCount;++I)
    {
        const auto& Slot=Config.Engines[I];const auto& E=Slot.Engine;const auto& C=Commands.Engines[I];const auto& S=State.Engines[I];
        EAircraftEngineDamageMode Mode;float Threshold;bool bDetached;
        const float Severity=DamageSeverity(Config,Damage,I,Mode,Threshold,bDetached);
        if(bDetached || C.bCutoff || !C.bIgnition || (IsPiston(E)&&C.Mixture<=0))continue;
        if(Severity>=Threshold && Mode!=EAircraftEngineDamageMode::DegradeThrust)continue;
        const float Capability=Mode==EAircraftEngineDamageMode::DegradeThrust?1.f-Severity:1.f-FMath::Min(.8f,Severity*.5f);
        if(!Config.Execution.bSimpleSpool && !CombustionSpeedReady(E,S) && !C.bStarter)continue;
        const auto Prediction=PredictEngineStep(Config,Slot,Air,C,S,float(Step.DtSeconds),
            Config.Execution.bSimpleSpool||CombustionSpeedReady(E,S),false,Capability,Environment);
        const float Dry=EstimatedFuelDemand(E,Prediction.BaseThrust,Prediction.ShaftPower);
        const float Augment=IsJet(E)?AugmentationFuelIncrement_Internal(Config,E,Prediction.Next.RequestedAugmentation):0;
        Out.RequestedKgPerSecond[I]=(Dry+Augment)*FMath::Max(0.f,1.f+Prediction.Next.NozzleFuelDelta);
        Out.TotalRequestedKgPerSecond+=Out.RequestedKgPerSecond[I];
    }
}

void StepPropulsion_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,const FAircraftBodyState& Body,
    const FAircraftAirData& Air,const FAircraftEngineCommands& Commands,const FAircraftFuelAllocation& Fuel,
    const FAircraftDamageState& Damage,FAircraftPhysicsState& State,FAircraftForceMoment& Loads,
    FAircraftPropwashField& Propwash,const FAircraftPropulsionEnvironment& Environment,FAircraftPropulsionDiagnostics* Diagnostics)
{
    if(Diagnostics)*Diagnostics={};
    Loads={};Propwash={};State.LastPropulsionYawMomentNm=0;const float Dt=float(Step.DtSeconds);
    for(uint8 I=0;I<Config.EngineCount;++I)
    {
        const auto& Slot=Config.Engines[I];const auto& E=Slot.Engine;const auto& C=Commands.Engines[I];auto& S=State.Engines[I];
        EAircraftEngineDamageMode Mode;float Threshold;bool bDetached;
        const float Severity=DamageSeverity(Config,Damage,I,Mode,Threshold,bDetached);
        if(bDetached)
        {
            const uint32 Transitions=S.TransitionCounter;const auto PreviousOperatingState=S.OperatingState;
            S={};S.TransitionCounter=Transitions;S.OperatingState=PreviousOperatingState;
            S.bRotorMomentumPrimed=true;S.EGT_C=S.TIT_C=Air.TemperatureK-273.15f;
            S.AfterburnerState=IsJet(E)&&E.bHasAfterburner?EAircraftAfterburnerState::Failed:EAircraftAfterburnerState::Unavailable;
            Transition(S,EAircraftEngineOperatingState::Failed);S.StatusFlags=Detached;
            const FVector BeforeMoment=Loads.MomentBodyNm;
            AddDetachedDrag(Config,Body,Air,Slot,Loads,State.LastPropulsionYawMomentNm);
            if(Diagnostics)Diagnostics->ForceArmNm+=Loads.MomentBodyNm-BeforeMoment;
            continue;
        }
        const bool bFailure=Severity>=Threshold && Mode!=EAircraftEngineDamageMode::DegradeThrust;
        const bool bSeized=bFailure && Mode==EAircraftEngineDamageMode::Seize;
        const bool bFlameout=bFailure && Mode==EAircraftEngineDamageMode::Flameout;
        const float Capability=Mode==EAircraftEngineDamageMode::DegradeThrust?1.f-Severity:1.f-FMath::Min(.8f,Severity*.5f);
        const float AvailableFuel=float(Fuel.DeliveredKgPerSecond[I]);
        const bool bFuelSupportsIdle=Config.Fidelity.bInfiniteFuel || AvailableFuel+1.e-6f>=E.IdleFuelFlowKgPerSecond;
        const bool bCanCombust=C.bIgnition && !C.bCutoff && !bSeized && !bFlameout && bFuelSupportsIdle &&
            (!IsPiston(E)||C.Mixture>0) && (Config.Execution.bSimpleSpool||CombustionSpeedReady(E,S));
        // Reserve and commit use the same powered prediction. Fuel authority is
        // applied to the drive inside a second pure prediction when allocation is partial.
        const auto PreviousEngine=S;
        const auto Powered=PredictEngineStep(Config,Slot,Air,C,S,Dt,bCanCombust,bSeized,Capability,Environment);
        float FuelScalar=FMath::Max(0.f,1.f+Powered.Next.NozzleFuelDelta);
        float DryDemand=EstimatedFuelDemand(E,Powered.BaseThrust,Powered.ShaftPower)*FuelScalar;
        float FuelAuthority=Config.Fidelity.bInfiniteFuel?1.f:FMath::Clamp(AvailableFuel/FMath::Max(DryDemand,UE_SMALL_NUMBER),0.f,1.f);
        const auto Prediction=!Config.Execution.bSimpleSpool && !IsJet(E) && bCanCombust && FuelAuthority<1?
            PredictEngineStep(Config,Slot,Air,C,S,Dt,bCanCombust,bSeized,Capability*FuelAuthority,Environment):Powered;
        S=Prediction.Next;S.RequestedFuelFlowKgPerSecond=S.FuelFlowKgPerSecond=S.AfterburnerFuelFlowKgPerSecond=0;
        if(IsJet(E))
        {
            const float BaseDryDemand=EstimatedFuelDemand(E,Powered.BaseThrust,Powered.ShaftPower);
            const auto AllocatedCommand=AllocateJetAugmentation(Config,E,Air,C,PreviousEngine,Dt,bCanCombust,
                Prediction.bStarting,AvailableFuel,BaseDryDemand,Environment,S);
            FuelScalar=FMath::Max(0.f,1.f+S.NozzleFuelDelta);DryDemand=BaseDryDemand*FuelScalar;
            FuelAuthority=Config.Fidelity.bInfiniteFuel?1.f:FMath::Clamp(AvailableFuel/FMath::Max(DryDemand,UE_SMALL_NUMBER),0.f,1.f);
            if(Config.Execution.bSimpleSpool)
            {
                S.AppliedPower*=bCanCombust?FuelAuthority:0.f;S.AppliedThrottle*=bCanCombust?FuelAuthority:0.f;
                // Derive geometry/supply from the admitted dry-power estimate.
                // Reuse the same prior travel/timer state, never a second tick.
                if(FuelAuthority<1.f)
                {
                    PredictEngineNozzle_Internal(Config,E,Air,AllocatedCommand,PreviousEngine,Dt,bCanCombust,Prediction.bStarting,Environment,S);
                    FuelScalar=FMath::Max(0.f,1.f+S.NozzleFuelDelta);DryDemand=BaseDryDemand*FuelScalar;
                }
            }
        }
        const float RequestedIncrement=IsJet(E)?AugmentationFuelIncrement_Internal(Config,E,S.RequestedAugmentation)*FuelScalar:0;
        const float Increment=IsJet(E)?AugmentationFuelIncrement_Internal(Config,E,S.AppliedAugmentation)*FuelScalar:0;
        const float ThrustScalar=FMath::Max(0.f,1.f+S.NozzleThrustDelta);
        const float AugmentationGain=IsJet(E)?AugmentationThrustGain_Internal(Config,E,S.AppliedAugmentation):1.f;
        const FVector Axis=Config.Execution.bSimpleSpool&&Config.Fidelity.bAlignArcadeThrustWithBodyForward?
            FVector::ForwardVector:VectorThrustAxis(Slot,C);
        if(Config.Execution.bSimpleSpool)
        {
            S.StatusFlags|=Arcade;
            float Net=Prediction.BaseThrust*AugmentationGain*ThrustScalar;
            S.RequestedFuelFlowKgPerSecond=C.bIgnition&&!C.bCutoff&&!bFailure&&(!IsPiston(E)||C.Mixture>0)?
                DryDemand+RequestedIncrement:0.f;
            S.FuelFlowKgPerSecond=bCanCombust?(Config.Fidelity.bInfiniteFuel?DryDemand+Increment:
                FMath::Min(DryDemand+Increment,AvailableFuel)):0.f;
            const float Authority=Config.Fidelity.bInfiniteFuel?1.f:FMath::Min(1.f,AvailableFuel/FMath::Max(DryDemand+Increment,UE_SMALL_NUMBER));
            S.AfterburnerFuelFlowKgPerSecond=Increment*Authority;
            if(IsJet(E))Net*=JetForceMultiplier(E,S);
            else
            {
                Net*=E.StaticPropellerCT>0?StaticPitchThrustCoefficient(E,S.PropellerPitchRadians)/E.StaticPropellerCT:0.f;
                if(C.bFeather)S.StatusFlags|=Feathered;
            }
            Net*=bCanCombust?Authority:0.f;S.NetThrustN=S.GrossThrustN=Net;S.RamDragN=0;
            if(!IsJet(E)){S.AppliedPower*=bCanCombust?Authority:0.f;S.AppliedThrottle*=bCanCombust?Authority:0.f;}
            if(!IsJet(E))S.AfterburnerState=EAircraftAfterburnerState::Unavailable;
            Transition(S,bCanCombust?EAircraftEngineOperatingState::Running:
                (bSeized?EAircraftEngineOperatingState::Failed:(bFlameout||Fuel.Starved[I]?EAircraftEngineOperatingState::Flameout:EAircraftEngineOperatingState::Off)));
            StepEngineAuxiliaries(Config,E,Air,Dt,bCanCombust,S);
            if(bCanCombust)S.StatusFlags|=Running;if(Fuel.Starved[I])S.StatusFlags|=Starved;
            if(IsJet(E)?S.ReverserDeployPercent>0:S.PropellerPitchRadians<E.ZeroThrustPitchRadians)S.StatusFlags|=Reverse;
            if(bSeized)S.StatusFlags|=Seized;if(bFlameout)S.StatusFlags|=Flameout;
            AddMountedLoad(Config,Body,Slot,Axis*Net,FVector::ZeroVector,Loads,State.LastPropulsionYawMomentNm);
            if(Diagnostics && !Config.Fidelity.bIgnoreAsymmetricThrustTorque)
                Diagnostics->ForceArmNm+=FVector::CrossProduct(Slot.MountPositionDatumFRDM-Body.COMDatumFRDM,Axis*Net);
            S.LastRotorAngularMomentum=RotorMomentum(E,S);S.bRotorMomentumPrimed=true;
            continue; // no physical rotor/shaft/gyro or auxiliary ODE integration
        }
        float BaseThrust=Prediction.BaseThrust*(bCanCombust?FuelAuthority:0.f);
        FVector MountedForce,InletForce=FVector::ZeroVector;
        S.RamDragN=0;
        if(IsJet(E)&&E.ThrustDefinition==EAircraftThrustDefinition::GrossMomentum)
        {
            const float Flow=bCanCombust?GrossAirMassFlow(E,Percent(S.SpoolRadiansPerSecond[0],E.Spools[0].RatedRPM),Air,S.InletRecovery)*FuelAuthority*Capability:0.f;
            const float DryFuel=bCanCombust?(Config.Fidelity.bInfiniteFuel?DryDemand:FMath::Min(DryDemand,AvailableFuel)):0.f;
            S.GrossThrustN=bCanCombust?(Flow+DryFuel)*E.ExhaustVelocityMps+E.PressureThrustN*FuelAuthority*Capability:0.f;
            S.GrossThrustN*=AugmentationGain*ThrustScalar;
            MountedForce=Axis*(S.GrossThrustN*JetForceMultiplier(E,S));
            InletForce=-Air.RelativeVelocityFRD*Flow;
            S.RamDragN=FMath::Max(0.f,-FVector::DotProduct(InletForce,Axis));
        }
        else
        {
            float Net=IsJet(E)?BaseThrust:Prediction.PropellerThrust;
            if(IsJet(E))Net*=AugmentationGain*ThrustScalar;
            S.GrossThrustN=Net;
            if(IsJet(E))Net*=JetForceMultiplier(E,S);
            MountedForce=Axis*Net;
            if(!IsJet(E)&&!bCanCombust)MountedForce=Air.RelativeVelocityFRD.GetSafeNormal()*Net;
        }
        if(IsJet(E)&&!bCanCombust)
        {
            const auto Drag=-Air.RelativeVelocityFRD.GetSafeNormal()*Air.DynamicPressure*E.WindmillDragAreaM2*
                (bSeized?E.StoppedRotorDragCoefficient:E.WindmillDragCoefficient);
            InletForce+=Drag;S.RamDragN+=FMath::Max(0.f,-FVector::DotProduct(Drag,Axis));
        }
        S.NetThrustN=FVector::DotProduct(MountedForce+InletForce,Axis);
        // Requested flow retains unmet demand during starvation, but a cutoff or
        // failed combustion command requests nothing. Priming/lighting reserve
        // the augmentor increment conservatively without consuming it unlit.
        const bool bFuelRequested=C.bIgnition&&!C.bCutoff&&!bFailure&&(!IsPiston(E)||C.Mixture>0)&&
            (CombustionSpeedReady(E,S)||C.bStarter);
        S.RequestedFuelFlowKgPerSecond=bFuelRequested?DryDemand+RequestedIncrement:0.f;
        const float MeteredDemand=DryDemand+Increment;
        S.FuelFlowKgPerSecond=bCanCombust?(Config.Fidelity.bInfiniteFuel?MeteredDemand:FMath::Min(MeteredDemand,AvailableFuel)):0.f;
        S.AfterburnerFuelFlowKgPerSecond=FMath::Min(Increment,FMath::Max(0.f,S.FuelFlowKgPerSecond-DryDemand));
        if(bSeized)Transition(S,EAircraftEngineOperatingState::Failed);
        else if(bFlameout||(!bCanCombust&&Fuel.Starved[I]&&C.bIgnition&&!C.bCutoff))Transition(S,EAircraftEngineOperatingState::Flameout);
        else if(bCanCombust)Transition(S,EAircraftEngineOperatingState::Running);
        else if(Prediction.bStarting)Transition(S,EAircraftEngineOperatingState::Starting);
        else if(HasRotorActivity(E,S))Transition(S,EAircraftEngineOperatingState::Windmilling);
        else Transition(S,EAircraftEngineOperatingState::Off);
        if(bCanCombust)S.StatusFlags|=Running;if(Fuel.Starved[I])S.StatusFlags|=Starved;
        if(S.OperatingState==EAircraftEngineOperatingState::Flameout)S.StatusFlags|=Flameout;if(bSeized)S.StatusFlags|=Seized;
        if(IsJet(E)?S.ReverserDeployPercent>0:S.PropellerPitchRadians<E.ZeroThrustPitchRadians)S.StatusFlags|=Reverse;
        StepEngineAuxiliaries(Config,E,Air,Dt,bCanCombust,S);
        FVector Intrinsic=FVector::ZeroVector;
        const float H=RotorMomentum(E,S);
        if(Diagnostics)Diagnostics->SignedMomentum[I]=H;
        if(!Config.Fidelity.bIgnoreAsymmetricThrustTorque)
        {
            const FVector Gyro=-FVector::CrossProduct(Body.AngularVelocityFRD,Slot.RotorAxisFRD*H);
            const FVector Momentum=S.bRotorMomentumPrimed?
                -Slot.RotorAxisFRD*((H-S.LastRotorAngularMomentum)/FMath::Max(Dt,UE_SMALL_NUMBER)):FVector::ZeroVector;
            const FVector Reaction=IsJet(E)?FVector::ZeroVector:
                -Slot.RotorAxisFRD*(Prediction.PropellerTorque*PropellerSense(E));
            Intrinsic+=Gyro;Intrinsic+=Momentum;Intrinsic+=Reaction;
            if(Diagnostics){Diagnostics->GyroNm+=Gyro;Diagnostics->MomentumChangeNm+=Momentum;Diagnostics->PropellerReactionNm+=Reaction;}
        }
        S.LastRotorAngularMomentum=H;S.bRotorMomentumPrimed=true;
        AddMountedLoad(Config,Body,Slot,MountedForce,Intrinsic,Loads,State.LastPropulsionYawMomentNm);
        if(!InletForce.IsNearlyZero())AddInletLoad(Config,Body,Slot,InletForce,Loads,State.LastPropulsionYawMomentNm);
        if(Diagnostics && !Config.Fidelity.bIgnoreAsymmetricThrustTorque)
        {
            Diagnostics->ForceArmNm+=FVector::CrossProduct(Slot.MountPositionDatumFRDM-Body.COMDatumFRDM,MountedForce);
            if(!InletForce.IsNearlyZero())Diagnostics->ForceArmNm+=FVector::CrossProduct(Slot.InletPositionDatumFRDM-Body.COMDatumFRDM,InletForce);
        }
        if(!IsJet(E)&&S.NetThrustN>0)
        {
            if(Slot.PropwashStationMask && !E.PropwashMixingCurve.IsValid())S.StatusFlags|=uint32(EAircraftEngineStatus::UncalibratedPropwashMixing);
            const float DiskArea=UE_PI*FMath::Square(E.PropellerDiameterM*.5f);
            const float Speed=FMath::Max(0.f,FVector::DotProduct(Air.RelativeVelocityFRD,Axis));
            const float DiskLoading=S.NetThrustN/FMath::Max(UE_SMALL_NUMBER,2.f*Air.Density*DiskArea);
            const float Induced=DiskLoading/(.5f*Speed+FMath::Sqrt(.25f*Speed*Speed+DiskLoading));
            for(uint8 J=0;J<Config.Geometry.StationsCount;++J)
                if(Slot.PropwashStationMask&(uint16(1)<<J))
                {
                    const double X=-FVector::DotProduct(Config.Geometry.Stations[J].PositionDatumFRDM-Slot.MountPositionDatumFRDM,Axis);
                    const double Radius=E.PropellerDiameterM*.5;
                    const double Gain=1.0+X/FMath::Sqrt(X*X+Radius*Radius);
                    const float Mixing=EvaluateCurve_Internal(Config.Tables,E.PropwashMixingCurve,float(FMath::Max(0.0,X)/E.PropellerDiameterM),1.f);
                    Propwash.VelocityAtStationFRDMps[J]+=Axis*(Induced*Gain*Mixing);
                }
        }
    }
}

void WriteEngineTelemetry_Internal(const FAircraftPhysicsConfig& Config,const FAircraftPhysicsState& State,FAircraftSystemsPhysicsOutput& Packet)
{
    Packet.EngineCount=Config.EngineCount;
    for(uint8 I=0;I<Config.EngineCount;++I)
    {
        const auto& Slot=Config.Engines[I];const auto& E=Slot.Engine;const auto& S=State.Engines[I];auto& O=Packet.Engines[I];O={};
        O.EngineType=E.Archetype;O.OperatingState=S.OperatingState;O.AfterburnerState=S.AfterburnerState;
        O.ValidFields=int32(EAircraftEngineTelemetryField::Thrust)|int32(EAircraftEngineTelemetryField::AppliedThrottle)|
            int32(EAircraftEngineTelemetryField::FuelFlow)|int32(EAircraftEngineTelemetryField::FuelDemand);
        O.NetThrustN=S.NetThrustN;O.AppliedThrottle=S.AppliedThrottle;O.FuelFlowKgPerSecond=S.FuelFlowKgPerSecond;
        O.RequestedFuelFlowKgPerSecond=S.RequestedFuelFlowKgPerSecond;O.AfterburnerFuelFlowKgPerSecond=S.AfterburnerFuelFlowKgPerSecond;
        O.StatusFlags=int32(S.StatusFlags);O.StateTransitionCounter=int32(S.TransitionCounter);
        if(S.StatusFlags&Detached)continue;
        const bool bArcade=Config.Execution.bSimpleSpool;
        O.ValidFields|=int32(EAircraftEngineTelemetryField::EGT)|int32(EAircraftEngineTelemetryField::Accessory)|int32(EAircraftEngineTelemetryField::OilPressure);
        O.ExhaustGasTemperatureC=S.EGT_C;O.AccessoryRPM=S.AccessoryRPM;O.OilPressurePsi=S.OilPressurePsi;
        if(!IsPiston(E))
        {
            O.ValidFields|=int32(EAircraftEngineTelemetryField::TIT);O.TurbineInletTemperatureC=S.TIT_C;
            float* Speeds[]={&O.N1Percent,&O.N2Percent,&O.N3Percent};
            const EAircraftEngineTelemetryField Bits[]={EAircraftEngineTelemetryField::N1,EAircraftEngineTelemetryField::N2,EAircraftEngineTelemetryField::N3};
            for(uint8 J=0;J<E.SpoolCount;++J)
            {
                O.ValidFields|=int32(Bits[J]);
                *Speeds[J]=bArcade?(S.bCombusting?FMath::Lerp(E.Spools[J].IdlePercent,100.f,S.AppliedPower):0.f):
                    Percent(S.SpoolRadiansPerSecond[J],E.Spools[J].RatedRPM);
            }
        }
        if(IsJet(E))
        {
            O.ValidFields|=int32(EAircraftEngineTelemetryField::Inlet);O.InletPressureRecovery=S.InletRecovery;
            O.ValidFields|=int32(EAircraftEngineTelemetryField::Nozzle);
            O.NozzleAreaM2=O.NozzleThroatAreaM2=S.NozzleAreasM2[0];O.NozzleExitAreaM2=S.NozzleAreasM2[1];
            const auto& N=E.Nozzle;const auto& A=N.Actuators[0];
            O.NozzleAreaPercent=A.MaximumAreaM2>A.MinimumAreaM2?FMath::Clamp(100.f*(S.NozzleAreaM2-A.MinimumAreaM2)/(A.MaximumAreaM2-A.MinimumAreaM2),0.f,100.f):0;
            O.bNozzleSupplyAvailable=S.bNozzleSupplyAvailable;O.bNozzleLightoffReady=S.bNozzleLightoffReady;
            if(N.Geometry!=EAircraftNozzleGeometry::Fixed)
            {
                O.ValidFields|=int32(EAircraftEngineTelemetryField::NozzleTravel)|int32(EAircraftEngineTelemetryField::NozzleIndication);
                O.NozzleThroatPosition=S.NozzlePositions[0];O.NozzleExitPosition=S.NozzlePositions[1];
                O.NozzleThroatTargetPosition=S.NozzleTargets[0];O.NozzleExitTargetPosition=S.NozzleTargets[1];
                O.NozzleIndicationPercent=S.NozzleIndicationPercent;
                if(N.Supply==EAircraftNozzleSupply::ShaftDrivenHydraulic){O.ValidFields|=int32(EAircraftEngineTelemetryField::NozzleHydraulics);O.NozzleHydraulicPressurePsi=S.NozzleHydraulicPressurePsi;}
            }
            if(E.bHasAfterburner){O.ValidFields|=int32(EAircraftEngineTelemetryField::Augmentation);
                O.RequestedAugmentationFraction=S.RequestedAugmentation;O.AppliedAugmentationFraction=S.AppliedAugmentation;}
            if(N.ThrustDeltaMap.Table.Index!=MAX_uint16||N.FuelDeltaMap.Table.Index!=MAX_uint16)
            {O.ValidFields|=int32(EAircraftEngineTelemetryField::NozzleCorrections);O.NozzleThrustDelta=S.NozzleThrustDelta;O.NozzleFuelDelta=S.NozzleFuelDelta;}
            if(E.bReverseAvailable){O.ValidFields|=int32(EAircraftEngineTelemetryField::Reverser);
                O.ReverserDeployPercent=S.ReverserDeployPercent;O.ReverserState=S.ReverserState;}
        }
        else
        {
            O.ValidFields|=int32(EAircraftEngineTelemetryField::Propeller);
            O.PropellerRPM=bArcade?(S.bCombusting?FMath::Lerp(IsPiston(E)?E.IdleCrankshaftRPM/E.GearRatio:
                E.Spools[0].RatedRPM*E.Spools[0].IdlePercent*.01f/E.GearRatio,E.RatedPropellerRPM,S.AppliedPower):0.f):RPM(S.PropellerRadiansPerSecond);
            O.PropellerBladePitchDegrees=FMath::RadiansToDegrees(S.PropellerPitchRadians);
            if(!bArcade){O.ValidFields|=int32(EAircraftEngineTelemetryField::Shaft);O.ShaftPowerW=S.ShaftPowerW;O.ShaftTorqueNm=S.ShaftTorqueNm;}
            if(IsPiston(E))
            {
                O.ValidFields|=int32(EAircraftEngineTelemetryField::Crankshaft);O.CrankshaftRPM=bArcade?O.PropellerRPM*E.GearRatio:RPM(S.CrankshaftRadiansPerSecond);
                if(!bArcade){O.ValidFields|=int32(EAircraftEngineTelemetryField::MAP);O.ManifoldAbsolutePressurePa=S.MAP_Pa;}
            }
        }
    }
}
