// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Propulsion/AircraftEngineConfig.h"
#include "Configuration/AircraftReferenceDefaults.h"
#include "Serialization/CustomVersion.h"

void AircraftReferenceDefaults::ConstructF110(FAircraftEngineSettings& Settings)
{
    check(IsInGameThread() || IsInAsyncLoadingThread());
    Settings=FAircraftEngineSettings{};
    // Public F110-GE-129 sea-level-static reference points used as a reduced-order
    // calibration target: 76.3 kN military and approximately 129 kN augmented.
    // RPM references, full-power temperatures and TSFC use Hocko et al.
    // (2023), DOI 10.35116/aa.2023.0015; they are literature calibration, not
    // OEM deck data. Core idle/start and oil bounds follow GR1F16CJ1 (GE 129).
    // Rotor inertias, response times, idle TIT, startup peaks and nozzle areas
    // remain engineering assumptions. F-16 cockpit FTIT reads EGT, not this TIT.
    Settings.Archetype=EAircraftEngineArchetype::Turbofan;
    Settings.ThrustDefinition=EAircraftThrustDefinition::NetReducedOrder;
    Settings.InletPressureRecovery=0.985f;
    Settings.MaxThrust=76300.f/Settings.InletPressureRecovery;
    Settings.AfterburnerMultiplier=129000.f/76300.f;
    Settings.bHasAfterburner=true;
    Settings.N1.RatedRPM=8250.f;
    Settings.N2.RatedRPM=14600.f;
    Settings.N1.RotorInertiaKgM2=18.f;
    Settings.N2.RotorInertiaKgM2=8.f;
    Settings.N1.IdlePercent=28.f;
    Settings.N2.IdlePercent=65.f;
    Settings.N2.StarterDisengagePercent=55.f;
    Settings.N2.MaximumWindmillPercent=25.f;
    Settings.LightoffCorePercent=20.f;
    Settings.N1.AccelerationSeconds=3.2f;
    Settings.N2.AccelerationSeconds=1.8f;
    Settings.N1.DecelerationSeconds=Settings.N2.DecelerationSeconds=6.f;
    Settings.N1.CoastdownSeconds=Settings.N2.CoastdownSeconds=6.f;
    Settings.IdleFuelFlowKgPerSecond=0.13f;
    Settings.TSFCKgPerNewtonSecond=0.067f/3600.f;
    Settings.AfterburnerFuelFlowKgPerSecond=129000.f*(0.186f/3600.f)-76300.f*Settings.TSFCKgPerNewtonSecond;
    Settings.NozzleMinAreaM2=0.42f;
    Settings.NozzleMaxAreaM2=0.82f;
    Settings.NozzleSlewM2PerSecond=0.35f;
    Settings.Nozzle.Geometry=EAircraftNozzleGeometry::Coupled;
    auto& Nozzle=Settings.Nozzle.Throat;
    Nozzle.MinimumAreaM2=.42f;Nozzle.MaximumAreaM2=.82f;
    Nozzle.OpeningRate=Nozzle.ClosingRate=Nozzle.SpringReturnRate=.35f/(.82f-.42f);
    // Engine-owned calibration seed, not an OEM operating deck. The GE 129
    // manual distinguishes minimum/maximum AB indication and hydraulic linked
    // flaps; intermediate travel and pump constants below remain estimates.
    Nozzle.LightoffMinimumPosition=.1f;
    auto& Schedules=Nozzle.Schedules;
    Schedules.Stopped.Constant=1.f;Schedules.Starting.Constant=.7f;
    Schedules.Dry.Constant=Schedules.ReverseIdle.Constant=.7f;
    Schedules.Priming.Constant=Schedules.Lighting.Constant=.1f;
    Schedules.Active.Constant=.6f;
    auto& Dry=Schedules.Dry;
    Dry.XInput=EAircraftNozzleInput::DryPower;Dry.YInput=EAircraftNozzleInput::GroundContact;
    Dry.Table.Interpolation=EAircraftInterpolation::Bilinear;
    Dry.Table.X={0,.25f,.5f,1};Dry.Table.Y={0,1};
    Dry.Table.Values={.1f,.05f,.025f,0,.7f,.35f,.1f,0};
    Schedules.ReverseIdle=Dry;
    auto& Active=Schedules.Active;Active.XInput=EAircraftNozzleInput::Augmentation;
    Active.Table.Interpolation=EAircraftInterpolation::Linear;
    Active.Table.X={0,.1f,.5f,1};Active.Table.Values={.1f,.12f,.35f,.6f};
    Settings.Nozzle.Exit=Nozzle;Settings.Nozzle.CoupledExit=Nozzle;
    Settings.Nozzle.Supply=EAircraftNozzleSupply::ShaftDrivenHydraulic;
    auto& Hydraulic=Settings.Nozzle.Hydraulics;
    Hydraulic.RatedPumpRPM=Settings.N2.RatedRPM;
    Hydraulic.RatedPressurePsi=Hydraulic.ReliefPressurePsi=3000.f;
    Hydraulic.MinimumOperatingPressurePsi=500.f;
    Hydraulic.BuildSeconds=.25f;Hydraulic.DecaySeconds=.5f;
    Settings.IdleEGTCelsius=430.f;
    Settings.MaxEGTCelsius=950.f;
    Settings.IdleTITCelsius=720.f;
    Settings.MaxTITCelsius=1396.f;
    Settings.IdleOilPressurePsi=30.f;
    Settings.RatedOilPressurePsi=60.f;
    Settings.OilReliefPressurePsi=65.f;

    //  Thrust vs Mach: F-16 F110 turbofan
    //  Slight thrust rise through transonic (ram effect), then falls supersonically.
    {
        FRichCurve* C = Settings.ThrustVsMachCurve.GetRichCurve();
        C->AddKey(0.0f, 1.00f);
        C->AddKey(0.5f, 0.97f);
        C->AddKey(0.9f, 1.02f);   // slight transonic boost
        C->AddKey(1.0f, 1.05f);
        C->AddKey(1.2f, 0.95f);
        C->AddKey(1.5f, 0.88f);
        C->AddKey(2.0f, 0.72f);
    }

}

void InitializeF110GE129Defaults_GameThread(FAircraftEngineSettings& Settings)
{
    check(IsInGameThread());AircraftReferenceDefaults::ConstructF110(Settings);
}

UAircraftEngineConfig::UAircraftEngineConfig() = default;

namespace
{
const FGuid EngineSchemaGuid(0x5F235FA4,0x991949BD,0x8CC7AC14,0x45334208);
FCustomVersionRegistration EngineSchemaRegistration(EngineSchemaGuid,3,TEXT("AircraftEngineShaftSchema"));
}

void UAircraftEngineConfig::Serialize(FArchive& Ar)
{
    Ar.UsingCustomVersion(EngineSchemaGuid);
    Super::Serialize(Ar);
    if(Ar.IsLoading())LoadedEngineSchemaVersion=Ar.CustomVer(EngineSchemaGuid);
}

void UAircraftEngineConfig::PostLoad()
{
    Super::PostLoad();
    if(LoadedEngineSchemaVersion<1)MigrateLegacySettings_GameThread();
    if(LoadedEngineSchemaVersion<2)MigrateLegacyNozzle_GameThread();
    if(LoadedEngineSchemaVersion<3)MigrateSpoolDeceleration_GameThread();
}

void UAircraftEngineConfig::MigrateLegacySettings_GameThread()
{
    check(IsInGameThread());
    auto& E=Settings;
    E.SpoolCount=EAircraftEngineSpoolCount::Two;
    E.N1.RatedRPM=E.RatedN1RPM;E.N2.RatedRPM=E.RatedN2RPM;
    E.N1.IdlePercent=E.IdleN1Percent;E.N2.IdlePercent=E.IdleN2Percent;
    E.N1.RotorInertiaKgM2=E.RotorInertiaN1KgM2;E.N2.RotorInertiaKgM2=E.RotorInertiaN2KgM2;
    E.N1.AccelerationSeconds=E.N1AccelerationSeconds;E.N2.AccelerationSeconds=E.N2AccelerationSeconds;
    E.N1.CoastdownSeconds=E.N2.CoastdownSeconds=E.CoastdownSeconds;
    E.N1.StarterTorqueNm=E.StarterTorqueN1Nm;E.N2.StarterTorqueNm=E.StarterTorqueN2Nm;
    E.N1.TorqueCurve=E.N1TorqueCurve;E.N2.TorqueCurve=E.N2TorqueCurve;
    E.N1.TorqueMap=E.N1TorqueMap;E.N2.TorqueMap=E.N2TorqueMap;
    E.LightoffCorePercent=E.LightoffN2Percent;
    E.AfterburnerCoreThresholdPercent=E.AfterburnerN2ThresholdPercent;
    E.N2.MaximumWindmillPercent=25.f;
    E.N2.StarterDisengagePercent=FMath::Max(E.LightoffCorePercent+5.f,25.f);
    // Legacy GearRatio never reached the solver. Supply a compatible ratio only
    // for its untouched direct-drive default; preserve explicitly authored ratios.
    if(E.Archetype==EAircraftEngineArchetype::Turboprop && E.GearRatio==1.f && E.RatedPropellerRPM>0)
        E.GearRatio=E.N1.RatedRPM/E.RatedPropellerRPM;
    LoadedEngineSchemaVersion=1;
}

void UAircraftEngineConfig::MigrateLegacyNozzle_GameThread()
{
    check(IsInGameThread());
    auto& N=Settings.Nozzle;
    N=FAircraftEngineNozzleSettings{};
    N.Geometry=Settings.NozzleMaxAreaM2>Settings.NozzleMinAreaM2?EAircraftNozzleGeometry::Coupled:EAircraftNozzleGeometry::Fixed;
    auto& A=N.Throat;
    A.MinimumAreaM2=Settings.NozzleMinAreaM2;A.MaximumAreaM2=Settings.NozzleMaxAreaM2;
    const float Span=A.MaximumAreaM2-A.MinimumAreaM2;
    A.OpeningRate=A.ClosingRate=A.SpringReturnRate=Span>0?Settings.NozzleSlewM2PerSecond/Span:0;
    A.LightoffMinimumPosition=N.Geometry==EAircraftNozzleGeometry::Fixed?0.f:1.f;
    N.Exit=A;N.CoupledExit=A;N.FixedThroatAreaM2=N.FixedExitAreaM2=Settings.NozzleMinAreaM2;
    LoadedEngineSchemaVersion=2;
}

void UAircraftEngineConfig::MigrateSpoolDeceleration_GameThread()
{
    check(IsInGameThread());
    // Preserve every existing asset's running response without changing its
    // independent shutdown calibration. Only deliberate authoring accelerates it.
    Settings.N1.DecelerationSeconds=Settings.N1.CoastdownSeconds;
    Settings.N2.DecelerationSeconds=Settings.N2.CoastdownSeconds;
    Settings.N3.DecelerationSeconds=Settings.N3.CoastdownSeconds;
    LoadedEngineSchemaVersion=3;
}
