// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftBuiltInControlLaw.h"
#include "Misc/Crc.h"

namespace
{
template<EAircraftControlLaw Law>
struct TBuiltInLaw
{
    using FConfig=FAircraftBuiltInLawConfig;
    using FState=FAircraftBuiltInLawState;
    static EAircraftControlLawResult Initialize(const FConfig& C,FState& S,const FAircraftControlLawServices& Services)
    {
        if(C.Controls.NativePolicy.bDirectSurface!=(Law==EAircraftControlLaw::Direct) ||
            C.Controls.NativePolicy.bArcadeRate!=(Law==EAircraftControlLaw::SimpleRateDemand) ||
            C.Controls.NativePolicy.bSpeedReference!=(Law==EAircraftControlLaw::CStarU) || !Services.Tables || C.Controls.ActuatorsCount>AircraftLimits::MaxActuators ||
            (Law!=EAircraftControlLaw::SimpleRateDemand && C.Controls.ActuatorsCount==0))
            return EAircraftControlLawResult::InvalidConfiguration;
        S={};S.Controller.bControlInitialized=true;
#if WITH_DEV_AUTOMATION_TESTS
        S.Controller.ActiveControlLaw=Law;
#endif
        return EAircraftControlLawResult::Success;
    }
    static EAircraftControlLawResult Run(const FConfig& C,FState& S,const FAircraftControlLawInput& I,
        FAircraftControlLawOutput& O,const FAircraftControlLawServices& Services,bool bActivation)
    {
        const uint32 Required=AircraftControlLawSensors::AirData|AircraftControlLawSensors::Body|
            (Law==EAircraftControlLaw::SimpleRateDemand?AircraftControlLawSensors::Mass:AircraftControlLawSensors::Surfaces);
        if(!Services.Tables || (I.ValidSensors&Required)!=Required || I.SurfaceCount!=C.Controls.ActuatorsCount || I.EngineCount>AircraftControlLawLimits::MaxEngines ||
            !FMath::IsFinite(I.PreviousAutomaticTrimPitchRadians) ||
            !FMath::IsFinite(I.DeltaSeconds) || I.DeltaSeconds<=0 || I.PilotAxes.ContainsNaN() ||
            I.PilotTrimPosition.ContainsNaN() || I.AngularVelocityFRDRadPerSecond.ContainsNaN() ||
            I.BodyToWorldUE.ContainsNaN() || !I.BodyToWorldUE.IsNormalized() ||
            I.InertiaDiagonalFRDKgM2.ContainsNaN() || I.InertiaOffDiagonalFRDKgM2.ContainsNaN() ||
            !FMath::IsFinite(I.PreviousNormalLoadG) || !FMath::IsFinite(I.PreviousPropulsionYawMomentNm) ||
            !FMath::IsFinite(I.TAS) || !FMath::IsFinite(I.CAS) || !FMath::IsFinite(I.DynamicPressurePa) ||
            !FMath::IsFinite(I.DensityKgPerM3) || !FMath::IsFinite(I.AlphaRadians) ||
            !FMath::IsFinite(I.BetaRadians) || !FMath::IsFinite(I.Mach) ||
            !FMath::IsFinite(I.GroundYawDamperScale) || !FMath::IsFinite(I.GroundSupportRatio) ||
            (Law==EAircraftControlLaw::SimpleRateDemand && I.bHasAppliedSurfaceDamage))
            return EAircraftControlLawResult::InvalidInput;
        FAircraftBuiltInControlObservations Obs;
        Obs.BodyToWorldUE=I.BodyToWorldUE;Obs.WingAreaM2=C.WingAreaM2;Obs.WingspanM=C.WingspanM;
        Obs.PositiveStructuralG=C.PositiveStructuralG;Obs.NegativeStructuralG=C.NegativeStructuralG;
        Obs.InertiaDiagonalKgM2=I.InertiaDiagonalFRDKgM2;
        // Core inertia adapter expects UE-body off-diagonals; input is explicitly FRD.
        Obs.InertiaOffDiagonalKgM2=FVector(I.InertiaOffDiagonalFRDKgM2.X,-I.InertiaOffDiagonalFRDKgM2.Y,-I.InertiaOffDiagonalFRDKgM2.Z);
        Obs.bHasAppliedSurfaceDamage=I.bHasAppliedSurfaceDamage;
        auto& Sensors=Obs.Sensors;Sensors.AngularVelocityFRD=I.AngularVelocityFRDRadPerSecond;
        Sensors.PreviousNormalLoadG=float(I.PreviousNormalLoadG);Sensors.PreviousPropulsionYawMomentNm=float(I.PreviousPropulsionYawMomentNm);
        Sensors.bHasGroundContact=I.bHasGroundContact;Sensors.GroundSupportRatio=float(I.GroundSupportRatio);
        Sensors.GroundYawDamperScale=float(I.GroundYawDamperScale);
        auto& Air=Sensors.AirData;Air.TAS=float(I.TAS);Air.CAS=float(I.CAS);Air.EAS=float(I.EAS);
        Air.DynamicPressure=float(I.DynamicPressurePa);Air.Density=float(I.DensityKgPerM3);
        Air.AlphaRadians=float(I.AlphaRadians);Air.BetaRadians=float(I.BetaRadians);Air.Mach=float(I.Mach);
        for(uint8 J=0;J<I.SurfaceCount;++J)
        {
            if(!FMath::IsFinite(I.Surfaces[J].AngleRadians))return EAircraftControlLawResult::InvalidInput;
            Obs.AnglesRadians[J]=float(I.Surfaces[J].AngleRadians);
            if(!I.Surfaces[J].bAvailable)Obs.UnavailableSurfaceMask|=uint32(1)<<J;
        }
        S.Controller.AchievedVirtualControl=I.AchievedVirtualControl;
        S.Controller.ActuatorAuthorityLoss=I.ActuatorAuthorityLoss;
        for(int32 J=0;J<3;++J)S.Trim.Axis(J).Position=float(I.PilotTrimPosition[J]);
        FFlightControlInput Pilot;Pilot.RollInput=float(I.PilotAxes.X);Pilot.PitchInput=float(I.PilotAxes.Y);Pilot.YawInput=float(I.PilotAxes.Z);
        FAircraftStepContext Step;Step.DtSeconds=I.DeltaSeconds;Step.SimulationTimeSeconds=I.SimulationTimeSeconds;
        Step.Step=I.SimulationStep;Step.Revision=I.ConfigurationRevision;
        StepBuiltInControlCore_Internal(Step,C.Controls,*Services.Tables,Pilot,Obs,S.Trim,S.Controller,S.Result,&S.Diagnostics,bActivation);
        if(S.Controller.ControlStatus&uint32(EAircraftControlStatus::AllocationFault))return EAircraftControlLawResult::Failed;
        O={};
        if constexpr(Law==EAircraftControlLaw::SimpleRateDemand)
        {
            // The moment remains in private S.Result. Public custom output has no force/torque field.
            if(S.Result.ArcadeLoads.MomentBodyNm.ContainsNaN())return EAircraftControlLawResult::Failed;
            O.VirtualDemand=S.Controller.ControllerCommand;
        }
        else
        {
            O.Mode=EAircraftControlLawCommandMode::SurfaceTargets;O.SurfaceCount=I.SurfaceCount;
            for(uint8 J=0;J<I.SurfaceCount;++J)O.SurfaceTargetsRadians[J]=S.Controller.DesiredRadians[J];
        }
        if(S.Result.AutothrottleMinimum>0)
            for(uint8 J=0;J<I.EngineCount;++J)
            {
                O.ThrottleMask|=uint8(1)<<J;
                O.Throttle[J]=FMath::Max(I.Engines[J].PilotThrottle,double(S.Result.AutothrottleMinimum));
            }
        O.Telemetry.ProviderStatus=S.Controller.ControlStatus;
        return EAircraftControlLawResult::Success;
    }
    static EAircraftControlLawResult Activate(const FConfig& C,FState& S,const FAircraftControlLawInput& I,
        const FAircraftControlLawHandoff& H,FAircraftControlLawOutput& O,const FAircraftControlLawServices& Services)
    {
        if(C.Controls.ActuatorsCount>AircraftLimits::MaxActuators || I.SurfaceCount!=C.Controls.ActuatorsCount)
            return EAircraftControlLawResult::InvalidInput;
        S.Controller.AllocatedVirtualControl=S.Controller.AllocationTrackingReference=I.AchievedVirtualControl;
        S.Controller.AutoTrimPitchRadians=float(I.PreviousAutomaticTrimPitchRadians);
        for(uint8 J=0;J<C.Controls.ActuatorsCount;++J)S.Controller.DesiredRadians[J]=float(I.Surfaces[J].AngleRadians);
        S.Controller.bPendingControlHandoff=H.bHasPreviousCommand &&
            (Law==EAircraftControlLaw::CStar || Law==EAircraftControlLaw::CStarU);
        return Run(C,S,I,O,Services,true);
    }
    static EAircraftControlLawResult Evaluate(const FConfig& C,FState& S,const FAircraftControlLawInput& I,
        FAircraftControlLawOutput& O,const FAircraftControlLawServices& Services)
    {return Run(C,S,I,O,Services,false);}
};
template<EAircraftControlLaw Law>
const TAircraftControlLawEvaluator<TBuiltInLaw<Law>> Evaluator;
template<EAircraftControlLaw Law>
FAircraftControlLawNativeBinding NativeBinding()
{
    return {&Evaluator<Law>,Evaluator<Law>.Describe(FGuid(0xc590d104,0x37484c30,0xb58b3021,uint32(Law)+1),2,2)};
}
}
FAircraftControlLawBinding GetAircraftBuiltInLawBinding_GameThread(EAircraftControlLaw Law)
{
    check(IsInGameThread());
    switch(Law)
    {
    case EAircraftControlLaw::Direct:return {NativeBinding<EAircraftControlLaw::Direct>().Evaluator,NativeBinding<EAircraftControlLaw::Direct>().Descriptor};
    case EAircraftControlLaw::CStar:return {NativeBinding<EAircraftControlLaw::CStar>().Evaluator,NativeBinding<EAircraftControlLaw::CStar>().Descriptor};
    case EAircraftControlLaw::CStarU:return {NativeBinding<EAircraftControlLaw::CStarU>().Evaluator,NativeBinding<EAircraftControlLaw::CStarU>().Descriptor};
    case EAircraftControlLaw::SimpleRateDemand:return {NativeBinding<EAircraftControlLaw::SimpleRateDemand>().Evaluator,NativeBinding<EAircraftControlLaw::SimpleRateDemand>().Descriptor};
    default:return {};
    }
}
bool BakeAircraftBuiltInLaw_GameThread(const FAircraftPhysicsConfig& A,EAircraftControlLaw Law,
    FAircraftControlLawBakedEntry& E,FAircraftControlLawBinding& B)
{
    check(IsInGameThread());
    if(A.EngineCount>AircraftLimits::MaxEngines)return false;
    B=GetAircraftBuiltInLawBinding_GameThread(Law);if(!B.Evaluator)return false;
    E={};E.Descriptor=B.Descriptor;
    FAircraftBuiltInLawConfig C{};C.Controls=A.Controls;C.Controls.NativePolicy=AircraftBuiltInPolicyFromLegacy(Law);
    C.WingAreaM2=A.Geometry.WingArea;C.WingspanM=A.Geometry.Wingspan_m;
    C.PositiveStructuralG=A.Safety.MaxStructuralG_Positive;C.NegativeStructuralG=A.Safety.MaxStructuralG_Negative;
    FMemory::Memcpy(E.Configuration.Bytes,&C,sizeof(C));
    E.Permissions.Mode=Law==EAircraftControlLaw::SimpleRateDemand?EAircraftControlLawCommandMode::VirtualAxes:EAircraftControlLawCommandMode::SurfaceTargets;
    E.Permissions.ThrottleMask=C.Controls.bEnableAutothrottle?uint8((1u<<A.EngineCount)-1):0;
    E.ContentFingerprint=FCrc::MemCrc32(E.Configuration.Bytes,sizeof(C));
    // Provider observes at solver cadence; core retains its original slower command scheduler.
    E.PeriodSeconds=0;
    return true;
}
bool ReadAircraftBuiltInLawState_Internal(const FAircraftControlLawNativeBinding& B,
    const uint8* Bytes,uint32 Size,FAircraftBuiltInLawState& Out)
{
    const FAircraftControlLawNativeBinding Known[]={NativeBinding<EAircraftControlLaw::Direct>(),NativeBinding<EAircraftControlLaw::CStar>(),
        NativeBinding<EAircraftControlLaw::CStarU>(),NativeBinding<EAircraftControlLaw::SimpleRateDemand>()};
    for(const auto& K:Known)
        if(K.Evaluator==B.Evaluator && AircraftControlLawDescriptorsMatch(K.Descriptor,B.Descriptor))return FAircraftControlLawConfigView{Bytes,Size}.Read(Out);
    return false;
}

bool ReadAircraftBuiltInLawConfig_Internal(const FAircraftControlLawBinding& B,
    const FAircraftControlLawBakedEntry& E,FAircraftBuiltInLawConfig& Out)
{
    check(IsInGameThread());
    const FAircraftControlLawNativeBinding Known[]={NativeBinding<EAircraftControlLaw::Direct>(),NativeBinding<EAircraftControlLaw::CStar>(),
        NativeBinding<EAircraftControlLaw::CStarU>(),NativeBinding<EAircraftControlLaw::SimpleRateDemand>()};
    for(const auto& K:Known)
        if(K.Evaluator==B.Evaluator && AircraftControlLawDescriptorsMatch(K.Descriptor,B.Descriptor) &&
            AircraftControlLawDescriptorsMatch(K.Descriptor,E.Descriptor))
            return FAircraftControlLawConfigView{E.Configuration.Bytes,E.Descriptor.ConfigurationBytes}.Read(Out);
    return false;
}
