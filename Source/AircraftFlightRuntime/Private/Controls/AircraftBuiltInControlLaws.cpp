// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftBuiltInControlLaws.h"
#include "Controls/AircraftBuiltInControlLaw.h"

UAircraftBuiltInControlLaw::UAircraftBuiltInControlLaw() { PeriodSeconds=.01; }

FAircraftControlLawBinding UAircraftBuiltInControlLaw::GetEvaluatorBinding_GameThread() const
{
    check(IsInGameThread());
    return GetAircraftBuiltInLawBinding_GameThread(GetNativeVariant_GameThread());
}
void UAircraftBuiltInControlLaw::ImportLegacySettings_GameThread(const FAircraftControlSettings& Legacy)
{
    check(IsInGameThread());
    PeriodSeconds=Legacy.PeriodSeconds;
    Settings.AutoTrimMinimumRadians=Legacy.AutoTrimMinimumRadians;
    Settings.AutoTrimMaximumRadians=Legacy.AutoTrimMaximumRadians;
    Settings.GainSchedule=Legacy.GainSchedule;
    Settings.TrimRadians=Legacy.TrimRadians;
    Settings.GroundTrimRadians=Legacy.GroundTrimRadians;
    Settings.bEnableAlphaProtection=Legacy.bEnableAlphaProtection;
    Settings.bEnableAlphaFloor=Legacy.bEnableAlphaFloor;
    Settings.bEnableAutothrottle=Legacy.bEnableAutothrottle;
    Settings.bEnableThrustAsymmetryCompensation=Legacy.bEnableThrustAsymmetryCompensation;
    Settings.bResetIntegratorsOnGround=Legacy.bResetIntegratorsOnGround;
    Settings.bEnableAutoTrim=Legacy.bEnableAutoTrim;
    Settings.MaxPitchRate=Legacy.MaxPitchRate;
    Settings.MaxRollRate=Legacy.MaxRollRate;
    Settings.MaxYawRate=Legacy.MaxYawRate;
    Settings.ReferenceAuthoritySpeed=Legacy.ReferenceAuthoritySpeed;
    Settings.ControlResponseGain=Legacy.ControlResponseGain;
    Settings.PitchAuthorityCurve=Legacy.PitchAuthorityCurve;
    Settings.RollAuthorityCurve=Legacy.RollAuthorityCurve;
    Settings.YawAuthorityCurve=Legacy.YawAuthorityCurve;
    Settings.PitchInputExponent=Legacy.PitchInputExponent;
    Settings.RollInputExponent=Legacy.RollInputExponent;
    Settings.YawInputExponent=Legacy.YawInputExponent;
    Settings.PitchMomentScale=Legacy.PitchMomentScale;
    Settings.RollMomentScale=Legacy.RollMomentScale;
    Settings.YawMomentScale=Legacy.YawMomentScale;
    Settings.YawRollCouplingFactor=Legacy.YawRollCouplingFactor;
    Settings.AutoLevelRollStrength=Legacy.AutoLevelRollStrength;
    Settings.AutoLevelPitchStrength=Legacy.AutoLevelPitchStrength;
    Settings.CoordinatedTurnAssist=Legacy.CoordinatedTurnAssist;
    Settings.bGLoadControlReduction=Legacy.bGLoadControlReduction;
    Settings.GLoadAuthorityReductionOnset=Legacy.GLoadAuthorityReductionOnset;
    Settings.GLoadAuthorityMinFraction=Legacy.GLoadAuthorityMinFraction;
    Settings.MinControllableAirspeed=Legacy.MinControllableAirspeed;
    Settings.ControllerKp=Legacy.ControllerKp;
    Settings.ControllerKi=Legacy.ControllerKi;
    Settings.ControllerKd=Legacy.ControllerKd;
    Settings.TrackingAntiWindupGain=Legacy.TrackingAntiWindupGain;
    Settings.CStarCrossoverSpeedMps=Legacy.CStarCrossoverSpeedMps;
    Settings.CStarUSpeedGainPerMps=Legacy.CStarUSpeedGainPerMps;
    Settings.TrimCalibratedAirspeedMps=Legacy.TrimCalibratedAirspeedMps;
    Settings.TrimNormalLoadG=Legacy.TrimNormalLoadG;
    Settings.PositiveGLimit=Legacy.PositiveGLimit;
    Settings.NegativeGLimit=Legacy.NegativeGLimit;
    Settings.AlphaProtectionRadians=Legacy.AlphaProtectionRadians;
    Settings.AlphaMaximumRadians=Legacy.AlphaMaximumRadians;
    Settings.AlphaProtectionHysteresisRadians=Legacy.AlphaProtectionHysteresisRadians;
    Settings.AlphaFloorThrottle=Legacy.AlphaFloorThrottle;
    Settings.ThrustAsymmetryCompensationGain=Legacy.ThrustAsymmetryCompensationGain;
    Settings.AutoTrimRateRadiansPerSecond=Legacy.AutoTrimRateRadiansPerSecond;
    Settings.GroundContactReleaseSeconds=Legacy.GroundContactReleaseSeconds;
    Settings.GroundTransitionSeconds=Legacy.GroundTransitionSeconds;
    const FAircraftTrimAxisSettings* Old[]={&Legacy.PilotTrim.Roll,&Legacy.PilotTrim.Pitch,&Legacy.PilotTrim.Rudder};
    FAircraftLawTrimAxis* New[]={&RollTrim,&PitchTrim,&RudderTrim};
    for(int32 I=0;I<3;++I)
    {
        New[I]->bEnabled=(Old[I]->EnabledLaws&(1<<uint8(GetNativeVariant_GameThread())))!=0;
        New[I]->SurfaceMinimumRadians=Old[I]->SurfaceMinimumRadians;New[I]->SurfaceMaximumRadians=Old[I]->SurfaceMaximumRadians;
        New[I]->ReferenceMinimum=Old[I]->ReferenceMinimum;New[I]->ReferenceMaximum=Old[I]->ReferenceMaximum;
        New[I]->ArcadeMinimumRateRadiansPerSecond=Old[I]->ArcadeMinimumRateRadiansPerSecond;
        New[I]->ArcadeMaximumRateRadiansPerSecond=Old[I]->ArcadeMaximumRateRadiansPerSecond;
    }
    MinimumTrimCASMps=Legacy.PilotTrim.MinimumCASMps;MaximumTrimCASMps=Legacy.PilotTrim.MaximumCASMps;
}
bool UAircraftBuiltInControlLaw::BakeParameters_GameThread(const FAircraftControlLawBakeContext& Context,
    FAircraftControlLawPayload& Payload,FAircraftControlLawPermissions& Permissions,FText& Error) const
{
    check(IsInGameThread());
    auto Fail=[&](const TCHAR* Message){Error=FText::FromString(Message);return false;};
    const auto Mode=GetNativeVariant_GameThread();
    if(Context.SurfaceCount>AircraftControlLawLimits::MaxSurfaces || Context.EngineCount>AircraftControlLawLimits::MaxEngines ||
        !Context.Allocation || Context.Allocation->ActuatorsCount!=Context.SurfaceCount ||
        (Mode!=EAircraftControlLaw::SimpleRateDemand && Context.SurfaceCount==0))
        return Fail(TEXT("Built-in law requires a matching baked aircraft allocation layout."));
    if(!ValidateAircraftControlAllocation(*Context.Allocation) && Context.SurfaceCount>0)
        return Fail(TEXT("Invalid aircraft allocation layout."));
    if(!FMath::IsFinite(PeriodSeconds) || PeriodSeconds<=0 || PeriodSeconds>MAX_flt)
        return Fail(TEXT("Built-in command period must be positive and fit a native float."));
    FAircraftBuiltInLawConfig B = FAircraftBuiltInLawConfig();
    auto& C=B.Controls;
    static_cast<FAircraftControlAllocationConfig&>(C)=*Context.Allocation;
    C.NativePolicy=AircraftBuiltInPolicyFromLegacy(Mode);C.PeriodSeconds=float(PeriodSeconds);
    B.WingAreaM2=Context.WingAreaM2;B.WingspanM=Context.WingspanM;
    B.PositiveStructuralG=Context.PositiveStructuralG;B.NegativeStructuralG=Context.NegativeStructuralG;
    if(!FMath::IsFinite(Settings.AutoTrimMinimumRadians))return Fail(TEXT("AutoTrimMinimumRadians must be finite."));
    C.AutoTrimMinimumRadians=Settings.AutoTrimMinimumRadians;
    if(!FMath::IsFinite(Settings.AutoTrimMaximumRadians))return Fail(TEXT("AutoTrimMaximumRadians must be finite."));
    C.AutoTrimMaximumRadians=Settings.AutoTrimMaximumRadians;
    if(Settings.TrimRadians.ContainsNaN())return Fail(TEXT("TrimRadians must be finite."));
    C.TrimRadians=Settings.TrimRadians;
    if(Settings.GroundTrimRadians.ContainsNaN())return Fail(TEXT("GroundTrimRadians must be finite."));
    C.GroundTrimRadians=Settings.GroundTrimRadians;
    C.bEnableAlphaProtection=Settings.bEnableAlphaProtection;
    C.bEnableAlphaFloor=Settings.bEnableAlphaFloor;
    C.bEnableAutothrottle=Settings.bEnableAutothrottle;
    C.bEnableThrustAsymmetryCompensation=Settings.bEnableThrustAsymmetryCompensation;
    C.bResetIntegratorsOnGround=Settings.bResetIntegratorsOnGround;
    C.bEnableAutoTrim=Settings.bEnableAutoTrim;
    if(!FMath::IsFinite(Settings.MaxPitchRate))return Fail(TEXT("MaxPitchRate must be finite."));
    C.MaxPitchRate=Settings.MaxPitchRate;
    if(!FMath::IsFinite(Settings.MaxRollRate))return Fail(TEXT("MaxRollRate must be finite."));
    C.MaxRollRate=Settings.MaxRollRate;
    if(!FMath::IsFinite(Settings.MaxYawRate))return Fail(TEXT("MaxYawRate must be finite."));
    C.MaxYawRate=Settings.MaxYawRate;
    if(!FMath::IsFinite(Settings.ReferenceAuthoritySpeed))return Fail(TEXT("ReferenceAuthoritySpeed must be finite."));
    C.ReferenceAuthoritySpeed=Settings.ReferenceAuthoritySpeed;
    if(!FMath::IsFinite(Settings.ControlResponseGain))return Fail(TEXT("ControlResponseGain must be finite."));
    C.ControlResponseGain=Settings.ControlResponseGain;
    if(!FMath::IsFinite(Settings.PitchInputExponent))return Fail(TEXT("PitchInputExponent must be finite."));
    C.PitchInputExponent=Settings.PitchInputExponent;
    if(!FMath::IsFinite(Settings.RollInputExponent))return Fail(TEXT("RollInputExponent must be finite."));
    C.RollInputExponent=Settings.RollInputExponent;
    if(!FMath::IsFinite(Settings.YawInputExponent))return Fail(TEXT("YawInputExponent must be finite."));
    C.YawInputExponent=Settings.YawInputExponent;
    if(!FMath::IsFinite(Settings.PitchMomentScale))return Fail(TEXT("PitchMomentScale must be finite."));
    C.PitchMomentScale=Settings.PitchMomentScale;
    if(!FMath::IsFinite(Settings.RollMomentScale))return Fail(TEXT("RollMomentScale must be finite."));
    C.RollMomentScale=Settings.RollMomentScale;
    if(!FMath::IsFinite(Settings.YawMomentScale))return Fail(TEXT("YawMomentScale must be finite."));
    C.YawMomentScale=Settings.YawMomentScale;
    if(!FMath::IsFinite(Settings.YawRollCouplingFactor))return Fail(TEXT("YawRollCouplingFactor must be finite."));
    C.YawRollCouplingFactor=Settings.YawRollCouplingFactor;
    if(!FMath::IsFinite(Settings.AutoLevelRollStrength))return Fail(TEXT("AutoLevelRollStrength must be finite."));
    C.AutoLevelRollStrength=Settings.AutoLevelRollStrength;
    if(!FMath::IsFinite(Settings.AutoLevelPitchStrength))return Fail(TEXT("AutoLevelPitchStrength must be finite."));
    C.AutoLevelPitchStrength=Settings.AutoLevelPitchStrength;
    if(!FMath::IsFinite(Settings.CoordinatedTurnAssist))return Fail(TEXT("CoordinatedTurnAssist must be finite."));
    C.CoordinatedTurnAssist=Settings.CoordinatedTurnAssist;
    C.bGLoadControlReduction=Settings.bGLoadControlReduction;
    if(!FMath::IsFinite(Settings.GLoadAuthorityReductionOnset))return Fail(TEXT("GLoadAuthorityReductionOnset must be finite."));
    C.GLoadAuthorityReductionOnset=Settings.GLoadAuthorityReductionOnset;
    if(!FMath::IsFinite(Settings.GLoadAuthorityMinFraction))return Fail(TEXT("GLoadAuthorityMinFraction must be finite."));
    C.GLoadAuthorityMinFraction=Settings.GLoadAuthorityMinFraction;
    if(!FMath::IsFinite(Settings.MinControllableAirspeed))return Fail(TEXT("MinControllableAirspeed must be finite."));
    C.MinControllableAirspeed=Settings.MinControllableAirspeed;
    if(Settings.ControllerKp.ContainsNaN())return Fail(TEXT("ControllerKp must be finite."));
    C.ControllerKp=Settings.ControllerKp;
    if(Settings.ControllerKi.ContainsNaN())return Fail(TEXT("ControllerKi must be finite."));
    C.ControllerKi=Settings.ControllerKi;
    if(Settings.ControllerKd.ContainsNaN())return Fail(TEXT("ControllerKd must be finite."));
    C.ControllerKd=Settings.ControllerKd;
    if(Settings.TrackingAntiWindupGain.ContainsNaN())return Fail(TEXT("TrackingAntiWindupGain must be finite."));
    C.TrackingAntiWindupGain=Settings.TrackingAntiWindupGain;
    if(!FMath::IsFinite(Settings.CStarCrossoverSpeedMps))return Fail(TEXT("CStarCrossoverSpeedMps must be finite."));
    C.CStarCrossoverSpeedMps=Settings.CStarCrossoverSpeedMps;
    if(!FMath::IsFinite(Settings.CStarUSpeedGainPerMps))return Fail(TEXT("CStarUSpeedGainPerMps must be finite."));
    C.CStarUSpeedGainPerMps=Settings.CStarUSpeedGainPerMps;
    if(!FMath::IsFinite(Settings.TrimCalibratedAirspeedMps))return Fail(TEXT("TrimCalibratedAirspeedMps must be finite."));
    C.TrimCalibratedAirspeedMps=Settings.TrimCalibratedAirspeedMps;
    if(!FMath::IsFinite(Settings.TrimNormalLoadG))return Fail(TEXT("TrimNormalLoadG must be finite."));
    C.TrimNormalLoadG=Settings.TrimNormalLoadG;
    if(!FMath::IsFinite(Settings.PositiveGLimit))return Fail(TEXT("PositiveGLimit must be finite."));
    C.PositiveGLimit=Settings.PositiveGLimit;
    if(!FMath::IsFinite(Settings.NegativeGLimit))return Fail(TEXT("NegativeGLimit must be finite."));
    C.NegativeGLimit=Settings.NegativeGLimit;
    if(!FMath::IsFinite(Settings.AlphaProtectionRadians))return Fail(TEXT("AlphaProtectionRadians must be finite."));
    C.AlphaProtectionRadians=Settings.AlphaProtectionRadians;
    if(!FMath::IsFinite(Settings.AlphaMaximumRadians))return Fail(TEXT("AlphaMaximumRadians must be finite."));
    C.AlphaMaximumRadians=Settings.AlphaMaximumRadians;
    if(!FMath::IsFinite(Settings.AlphaProtectionHysteresisRadians))return Fail(TEXT("AlphaProtectionHysteresisRadians must be finite."));
    C.AlphaProtectionHysteresisRadians=Settings.AlphaProtectionHysteresisRadians;
    if(!FMath::IsFinite(Settings.AlphaFloorThrottle))return Fail(TEXT("AlphaFloorThrottle must be finite."));
    C.AlphaFloorThrottle=Settings.AlphaFloorThrottle;
    if(!FMath::IsFinite(Settings.ThrustAsymmetryCompensationGain))return Fail(TEXT("ThrustAsymmetryCompensationGain must be finite."));
    C.ThrustAsymmetryCompensationGain=Settings.ThrustAsymmetryCompensationGain;
    if(!FMath::IsFinite(Settings.AutoTrimRateRadiansPerSecond))return Fail(TEXT("AutoTrimRateRadiansPerSecond must be finite."));
    C.AutoTrimRateRadiansPerSecond=Settings.AutoTrimRateRadiansPerSecond;
    if(!FMath::IsFinite(Settings.GroundContactReleaseSeconds))return Fail(TEXT("GroundContactReleaseSeconds must be finite."));
    C.GroundContactReleaseSeconds=Settings.GroundContactReleaseSeconds;
    if(!FMath::IsFinite(Settings.GroundTransitionSeconds))return Fail(TEXT("GroundTransitionSeconds must be finite."));
    C.GroundTransitionSeconds=Settings.GroundTransitionSeconds;
    if(C.PitchInputExponent<=0 || C.RollInputExponent<=0 || C.YawInputExponent<=0 ||
        C.ReferenceAuthoritySpeed<=0 || C.PositiveGLimit<=C.NegativeGLimit ||
        C.CStarCrossoverSpeedMps<0 || C.AlphaMaximumRadians<=C.AlphaProtectionRadians ||
        C.AlphaProtectionHysteresisRadians<0 || C.AllocationDamping<0 ||
        uint8(C.AllocationMode)>uint8(EAircraftControlAllocationMode::DampedLeastSquares) ||
        C.AlphaFloorThrottle<0 || C.AlphaFloorThrottle>1 || C.GroundContactReleaseSeconds<0 ||
        C.GroundTransitionSeconds<.001f || C.AutoTrimMinimumRadians>=C.AutoTrimMaximumRadians ||
        C.AutoTrimMinimumRadians>0 || C.AutoTrimMaximumRadians<0 || C.AutoTrimRateRadiansPerSecond<0)
        return Fail(TEXT("Invalid control authority, protection, scheduling, allocation or trim limits."));
    const FAircraftLawTrimAxis* Authoring[]={&RollTrim,&PitchTrim,&RudderTrim};
    for(int32 I=0;I<3;++I)
    {
        const auto& T=*Authoring[I];auto& D=C.PilotTrim.Axis(I);
        const float Values[]={T.SurfaceMinimumRadians,T.SurfaceMaximumRadians,T.ReferenceMinimum,T.ReferenceMaximum,
            T.ArcadeMinimumRateRadiansPerSecond,T.ArcadeMaximumRateRadiansPerSecond};
        for(float V:Values)if(!FMath::IsFinite(V))return Fail(TEXT("Trim interpretation must be finite."));
        if(T.SurfaceMinimumRadians>0 || T.SurfaceMaximumRadians<0 || T.ReferenceMinimum>0 || T.ReferenceMaximum<0 ||
            T.ArcadeMinimumRateRadiansPerSecond>0 || T.ArcadeMaximumRateRadiansPerSecond<0)
            return Fail(TEXT("Trim interpretation endpoints must straddle zero."));
        // Interpretation belongs to this provider, independently of trim motor travel.
        D.bEnabled=T.bEnabled;
        D.SurfaceMinimumRadians=T.SurfaceMinimumRadians;D.SurfaceMaximumRadians=T.SurfaceMaximumRadians;
        D.ReferenceMinimum=T.ReferenceMinimum;D.ReferenceMaximum=T.ReferenceMaximum;
        D.ArcadeMinimumRateRadiansPerSecond=T.ArcadeMinimumRateRadiansPerSecond;
        D.ArcadeMaximumRateRadiansPerSecond=T.ArcadeMaximumRateRadiansPerSecond;
    }
    C.PilotTrim.MinimumCASMps=MinimumTrimCASMps;C.PilotTrim.MaximumCASMps=MaximumTrimCASMps;
    if(!FMath::IsFinite(MinimumTrimCASMps) || !FMath::IsFinite(MaximumTrimCASMps) ||
        (Mode==EAircraftControlLaw::CStarU && PitchTrim.bEnabled &&
        !(MinimumTrimCASMps>0 && MinimumTrimCASMps<C.TrimCalibratedAirspeedMps && MaximumTrimCASMps>C.TrimCalibratedAirspeedMps)))
        return Fail(TEXT("CStarU trim CAS endpoints must bracket the reference CAS."));
    if(!Context.BakeTable(Settings.GainSchedule,C.GainSchedule,Error) ||
        !Context.BakeCurve(Settings.PitchAuthorityCurve,C.PitchAuthorityCurve,Error,EAircraftTableUnits::MetresPerSecond) ||
        !Context.BakeCurve(Settings.RollAuthorityCurve,C.RollAuthorityCurve,Error,EAircraftTableUnits::MetresPerSecond) ||
        !Context.BakeCurve(Settings.YawAuthorityCurve,C.YawAuthorityCurve,Error,EAircraftTableUnits::MetresPerSecond))return false;
    Permissions={};
    Permissions.Mode=Mode==EAircraftControlLaw::SimpleRateDemand?EAircraftControlLawCommandMode::VirtualAxes:EAircraftControlLawCommandMode::SurfaceTargets;
    Permissions.ThrottleMask=C.bEnableAutothrottle?uint8((1u<<Context.EngineCount)-1):0;
    FMemory::Memcpy(Payload.Bytes,&B,sizeof(B));
    return true;
}
