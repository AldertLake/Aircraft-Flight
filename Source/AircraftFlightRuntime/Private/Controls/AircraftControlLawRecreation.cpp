// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftControlLawRecreation.h"

namespace
{
bool FiniteEngine(const FAircraftEngineState& E)
{
    const float Numbers[]={E.AppliedThrottle,E.AppliedPower,E.PropellerRadiansPerSecond,E.CrankshaftRadiansPerSecond,
        E.AccessoryRPM,E.OilPressurePsi,E.NetThrustN,E.GrossThrustN,E.RamDragN,E.RequestedFuelFlowKgPerSecond,E.FuelFlowKgPerSecond,
        E.AfterburnerFuelFlowKgPerSecond,E.NozzleHydraulicPressurePsi,E.NozzleIndicationPercent,E.RequestedAugmentation,E.AppliedAugmentation,
        E.NozzleThrustDelta,E.NozzleFuelDelta,E.AfterburnerTimer,E.NozzleAreaM2,E.EGT_C,E.TIT_C,E.MAP_Pa,E.StartupElapsedSeconds,
        E.ReverserDeployPercent,E.ReversePropellerDemand,E.PropellerPitchRadians,E.ShaftPowerW,E.ShaftTorqueNm,E.GovernorIntegral,
        E.LastRotorAngularMomentum,E.InletRecovery};
    for(float N:Numbers)if(!FMath::IsFinite(N))return false;
    for(float N:E.SpoolRadiansPerSecond)if(!FMath::IsFinite(N))return false;
    for(int32 I=0;I<2;++I)if(!FMath::IsFinite(E.NozzlePositions[I])||!FMath::IsFinite(E.NozzleTargets[I])||!FMath::IsFinite(E.NozzleAreasM2[I]))return false;
    return uint8(E.OperatingState)<=uint8(EAircraftEngineOperatingState::Failed) &&
        uint8(E.AfterburnerState)<=uint8(EAircraftAfterburnerState::Failed) && uint8(E.ReverserState)<=uint8(EAircraftReverserState::Deployed);
}
}

bool ValidateAircraftControlLawPhysicalCheckpoint(const FAircraftControlLawPhysicalCheckpoint& S,const FAircraftPhysicsConfig& C)
{
    if(!S.bValid || !FMath::IsFinite(S.SimulationTimeSeconds) || S.SimulationTimeSeconds<0 || S.SimulationStep==MAX_uint64 || S.TopologyHash!=C.TopologyHash || S.TrimLayoutHash!=C.Controls.TrimLayoutHash ||
        S.SurfaceCount!=C.Controls.ActuatorsCount || S.EngineCount!=C.EngineCount || S.AeroDeviceCount!=C.Aerodynamics.DevicesCount ||
        S.SurfaceCount>AircraftLimits::MaxActuators || S.EngineCount>AircraftLimits::MaxEngines || S.AeroDeviceCount>AircraftLimits::MaxAeroDevices ||
        !FMath::IsFinite(S.FlapFraction)||S.FlapFraction<0||S.FlapFraction>1 || !FMath::IsFinite(S.AirbrakeFraction)||S.AirbrakeFraction<0||S.AirbrakeFraction>1 ||
        S.AchievedVirtualControl.ContainsNaN()||S.AllocatedVirtualControl.ContainsNaN()||S.AllocationTrackingReference.ContainsNaN()||
        S.ActuatorAuthorityLoss.ContainsNaN()||S.AppliedTrim.FixedRadians.ContainsNaN() || !FMath::IsFinite(S.AppliedTrim.AutoPitchRadians) ||
        !FMath::IsFinite(S.AutoPitchRadians) ||
        !FMath::IsFinite(S.PreviousNormalLoadG)||!FMath::IsFinite(S.PreviousPropulsionYawMomentNm))return false;
    for(uint8 I=0;I<S.SurfaceCount;++I)
    {
        const auto& A=S.Actuators[I];const auto& H=C.Controls.Actuators[I];
        if(!FMath::IsFinite(A.AngleRadians)||A.AngleRadians<H.MinRadians||A.AngleRadians>H.MaxRadians ||
            !FMath::IsFinite(A.DesiredRadians)||!FMath::IsFinite(A.HingeMomentNm)||!FMath::IsFinite(A.RemainingAuthority)||A.RemainingAuthority<0||A.RemainingAuthority>1)return false;
    }
    for(uint8 I=0;I<S.EngineCount;++I)if(!FiniteEngine(S.Engines[I]))return false;
    for(const auto& V:S.LastPropwash.VelocityAtStationFRDMps)if(V.ContainsNaN())return false;
    for(uint8 I=0;I<S.AeroDeviceCount;++I)
        if(!FMath::IsFinite(S.AeroDeviceFractions[I])||S.AeroDeviceFractions[I]<0||S.AeroDeviceFractions[I]>1||
            !FMath::IsFinite(S.AeroDeviceCommands[I])||S.AeroDeviceCommands[I]<0||S.AeroDeviceCommands[I]>1)return false;
    return true;
}

void RestoreAircraftControlLawPhysicalCheckpoint(const FAircraftControlLawPhysicalCheckpoint& S,FAircraftPhysicsState& D)
{
    for(uint8 I=0;I<S.SurfaceCount;++I)D.Actuators[I]=S.Actuators[I];
    for(uint8 I=0;I<S.EngineCount;++I)D.Engines[I]=S.Engines[I];
    D.LastPropwash=S.LastPropwash;D.FlapFraction=S.FlapFraction;D.AirbrakeFraction=S.AirbrakeFraction;
    for(uint8 I=0;I<S.AeroDeviceCount;++I){D.AeroDeviceFractions[I]=S.AeroDeviceFractions[I];D.AeroDeviceCommands[I]=S.AeroDeviceCommands[I];}
    D.AchievedVirtualControl=S.AchievedVirtualControl;D.AllocatedVirtualControl=S.AllocatedVirtualControl;
    D.AllocationTrackingReference=S.AllocationTrackingReference;D.ActuatorAuthorityLoss=S.ActuatorAuthorityLoss;
    D.AppliedControlTrim=S.AppliedTrim;D.AutoTrimPitchRadians=S.AutoPitchRadians;
    D.LastNormalLoadG=S.PreviousNormalLoadG;D.LastPropulsionYawMomentNm=S.PreviousPropulsionYawMomentNm;
}
