// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Configuration/FlightConfiguration.h"
#include "Configuration/AircraftReferenceDefaults.h"
#include "Controls/AircraftBuiltInControlLaws.h"
#include "Configuration/AircraftFlightCustomVersion.h"
#include "Serialization/CustomVersion.h"

const FGuid FAircraftFlightCustomVersion::GUID(0xAA6C2A5D,0x57A04D66,0xBD56171E,0x63E9F208);
static FCustomVersionRegistration GAircraftFlightVersion(FAircraftFlightCustomVersion::GUID,
    FAircraftFlightCustomVersion::LatestVersion,TEXT("AircraftFlightVersion"));


void AircraftReferenceDefaults::ConstructF16(FFlightConfiguration& Configuration,UAircraftEngineConfig* EngineAsset)
{
    check(IsInGameThread() || IsInAsyncLoadingThread());
    // Reference hardware defaults previously left the asset-level law roster alone.
    // Preserve that behavior now that provider authoring belongs to this struct.
    auto ControlLaws = MoveTemp(Configuration.ControlLaws);
    const FName DefaultControlLaw = Configuration.DefaultControlLaw;
    const FName FallbackControlLaw = Configuration.FallbackControlLaw;
    Configuration=FFlightConfiguration{};
    Configuration.ControlLaws = MoveTemp(ControlLaws);
    Configuration.DefaultControlLaw = DefaultControlLaw;
    Configuration.FallbackControlLaw = FallbackControlLaw;
    Configuration.Fidelity.FlightModel=Configuration.Atmosphere.FlightModel=
        Configuration.Aerodynamics.FlightModel=Configuration.Controls.FlightModel=EFlightModel::Custom;
    auto& Fidelity=Configuration.Fidelity;
    Fidelity.bEnableAtmosphericWind=true;
    Fidelity.bEnableMultiStationAero=true;
    Fidelity.bUseSimpleArcadeSpool=false;
    Fidelity.bIgnoreAsymmetricThrustTorque=false;
    Fidelity.bAlignArcadeThrustWithBodyForward=false;
    Fidelity.bInfiniteFuel=false;

    auto& Geometry=Configuration.Geometry;
    Geometry.WingArea=27.87f;
    Geometry.MeanAerodynamicChord_m=3.45f;
    Geometry.Wingspan_m=9.45f;
    Geometry.TaperRatio=0.227f;
    Geometry.SweepRadians=FMath::DegreesToRadians(40.f);
    // Datum is near the dry mass center; placing the root leading edge at zero
    // put the generated wing quarter-chord 2.4 m aft of COM and exhausted the
    // stabilator before nominal low-speed trim. This is a provisional trim seed.
    Geometry.RootLeadingEdgeM=FVector(2.15f,0.f,0.f);
    // Provisional station geometry; the lever arms are essential for physical
    // tail/rudder control and must be replaced with measured Block 50 data.
    Geometry.HorizontalTailAreaM2=5.5f;
    Geometry.HorizontalTailPositionM=FVector(-5.5f,0.f,0.f);
    Geometry.VerticalTailAreaM2=5.f;
    Geometry.VerticalTailPositionM=FVector(-5.f,0.f,0.8f);

    auto& Mass=Configuration.MassBalance;
    Mass.DryMassKg=8936.f;
    Mass.MomentOfInertia_Roll=9400.f;
    Mass.MomentOfInertia_Pitch=65000.f;
    Mass.MomentOfInertia_Yaw=74000.f;
    Mass.Mode=EAircraftMassMode::Dynamic;
    struct FTankSeed{int32 Id;float Mass;FVector Position;FVector Inertia;};
    const FTankSeed TankSeeds[]={
        {0,250.f,FVector(0.5f,0.f,0.f),FVector(18.f,40.f,45.f)},
        {1,900.f,FVector(0.7f,0.f,0.f),FVector(75.f,260.f,280.f)},
        {2,925.f,FVector(-1.5f,0.f,0.f),FVector(80.f,270.f,290.f)},
        {3,550.f,FVector(0.f,-2.f,0.f),FVector(55.f,160.f,195.f)},
        {4,550.f,FVector(0.f,2.f,0.f),FVector(55.f,160.f,195.f)}};
    for(const FTankSeed& Seed:TankSeeds)
    {
        FAircraftFuelTankConfig Tank;Tank.TankName=FName(*FString::Printf(TEXT("Tank %d"),Seed.Id));Tank.CapacityKg=Seed.Mass;Tank.InitialFuelKg=Seed.Mass;
        Tank.CentroidM=Tank.EmptyCentroidM=Seed.Position;Tank.LocalInertiaKgM2=Seed.Inertia;
        Tank.MaxFlowKgPerSecond=5.f;Tank.Priority=Seed.Id==0?0:1;Mass.Tanks.Add(Tank);
    }

    FAircraftEngineSlot Slot;Slot.EngineAsset=EngineAsset;Slot.StartCondition=EAircraftEngineStartCondition::RunningIdle;
    Slot.FuelTanks={0,1,2,3,4};
    Configuration.Engines.Add(Slot);

    auto& Controls=Configuration.Controls;
    // The F-16 requires feedback for neutral 1 g and bounded pitch response.
    Controls.Law=EAircraftControlLaw::CStar;
    Controls.PeriodSeconds=0.01f;
    Controls.bEnableAlphaProtection=true;
    Controls.bEnableAlphaFloor=false;
    Controls.bEnableAutothrottle=false;
    Controls.PositiveGLimit=9.f;Controls.NegativeGLimit=-3.f;
    Controls.AlphaProtectionRadians=FMath::DegreesToRadians(22.f);
    Controls.AlphaMaximumRadians=FMath::DegreesToRadians(25.2f);
    // Engineering response tuning for the eight-degree station separation equilibrium.
    // Retains alpha/G protection and mechanical authority; no rigid-body damping is added.
    Controls.ControllerKp.Y=1.2f;
    Controls.CStarCrossoverSpeedMps=120.f;
    Controls.TrimCalibratedAirspeedMps=120.f;
    // At the provisional full-fuel 120 m/s static trim candidate, a neutral
    // pilot demand needs about -6 degrees of horizontal-tail incidence.
    Controls.TrimRadians=FVector(0.f,FMath::DegreesToRadians(6.f),0.f);
    Controls.GroundTrimRadians=FVector::ZeroVector;
    Controls.AllocationMode=EAircraftControlAllocationMode::DampedLeastSquares;
    auto AddActuator=[&](int32 Id,int32 Station,const FVector& Allocation,float MinDeg,float MaxDeg,float IncidenceScale)
    {
        FAircraftActuatorConfig& A=Controls.Actuators.AddDefaulted_GetRef();
        A.SurfaceId=Id;A.StationIndex=Station;A.Allocation=Allocation;
        A.MinRadians=FMath::DegreesToRadians(MinDeg);A.MaxRadians=FMath::DegreesToRadians(MaxDeg);
        A.LagSeconds=0.055f;A.RateUpRadiansPerSecond=A.RateDownRadiansPerSecond=FMath::DegreesToRadians(60.f);
        A.HingeChDelta=-0.65f;A.HingeAreaM2=1.4f;A.HingeChordM=0.55f;A.TorqueLimitNm=18000.f;
        A.StationIncidenceScale=IncidenceScale;A.PassiveReturnRateRadiansPerSecond=FMath::DegreesToRadians(30.f);
    };
    AddActuator(0,0,FVector(1.f,0.35f,0.f),-21.5f,21.5f,1.f);
    AddActuator(1,1,FVector(-1.f,0.35f,0.f),-21.5f,21.5f,1.f);
    AddActuator(2,2,FVector(0.f,-1.f,0.f),-25.f,25.f,1.f);
    AddActuator(3,3,FVector(0.f,0.f,1.f),-30.f,30.f,1.f);

    // ── F-16 default curve keys ───────────────────────────────────────────────
    //  These give a smooth, physically plausible F-16 experience out of the box.
    //  Override in your subclass constructor (after Super()) to customise.
    //
    //  Lift curve: CL vs AoA (degrees)
    //    F-16 delta wing has good lift up to ~20° before stalling.
    {
        FRichCurve* C = Configuration.Aerodynamics.LiftCurve_AoA.GetRichCurve();
        C->AddKey(-15.f, -0.90f);
        C->AddKey(-10.f, -0.60f);
        C->AddKey(-5.f, -0.25f);
        C->AddKey(0.f, 0.05f);
        C->AddKey(5.f, 0.50f);
        C->AddKey(10.f, 1.00f);
        C->AddKey(15.f, 1.40f);
        C->AddKey(20.f, 1.65f);
        C->AddKey(25.f, 1.50f);   // stall onset
        C->AddKey(30.f, 1.10f);
        C->AddKey(35.f, 0.60f);   // deep stall
        C->AddKey(45.f, 0.40f);
    }

    //  Authority curves: ramp 0→1 from 0→100 m/s, then boosts slightly at high speed.
    //  MinControllableAirspeed = 20 m/s (default) — authority fades to 0 below that.
    //  Curve provides fine control at taxi speed and crisper feel at high speed.
    {
        auto AddAuthorityKeys = [](FRichCurve* C)
            {
                C->AddKey(0.f, 0.00f);
                C->AddKey(30.f, 0.30f);
                C->AddKey(65.f, 0.80f);   // near MinControllableAirspeed
                C->AddKey(100.f, 1.00f);   // reference speed
                C->AddKey(200.f, 1.20f);   // over-speed boost
                C->AddKey(400.f, 1.40f);   // high-speed precision
                C->AddKey(686.f, 1.50f);   // VNE
            };
        AddAuthorityKeys(Configuration.Controls.PitchAuthorityCurve.GetRichCurve());
        AddAuthorityKeys(Configuration.Controls.RollAuthorityCurve.GetRichCurve());
        AddAuthorityKeys(Configuration.Controls.YawAuthorityCurve.GetRichCurve());
    }

    // Custom mode preserves the individually authored reference values.
    Configuration.ApplyFlightModelPreset();
}

void InitializeF16CBlock50Defaults_GameThread(FFlightConfiguration& Configuration,UAircraftEngineConfig* EngineAsset)
{
    check(IsInGameThread());AircraftReferenceDefaults::ConstructF16(Configuration,EngineAsset);
}

UFixedWingFlightConfig::UFixedWingFlightConfig()
{
    UAircraftEngineConfig* ReferenceEngine=CreateDefaultSubobject<UAircraftEngineConfig>(TEXT("F110ReferenceEngine"));
    AircraftReferenceDefaults::ConstructF110(ReferenceEngine->Settings);
    AircraftReferenceDefaults::ConstructF16(FlightConfiguration,ReferenceEngine);


}

void UFixedWingFlightConfig::Serialize(FArchive& Ar)
{
    if (Ar.IsLoading())
    {
        const int32 Version = Ar.CustomVer(FAircraftFlightCustomVersion::GUID);
        bLoadedTopLevelControlLaws = Version >= FAircraftFlightCustomVersion::NativeControlLaws &&
            Version < FAircraftFlightCustomVersion::NestedControlLawAuthoring;
        bLoadedLegacyGusts=Ar.CustomVer(FAircraftFlightCustomVersion::GUID)<FAircraftFlightCustomVersion::TimedGusts;
        bLoadedLegacyControlLaws=Ar.CustomVer(FAircraftFlightCustomVersion::GUID)<FAircraftFlightCustomVersion::NativeControlLaws;
        bLoadedLegacyPilotTrim=Ar.CustomVer(FAircraftFlightCustomVersion::GUID)<FAircraftFlightCustomVersion::IndependentPilotTrimTravel;
    }
    Ar.UsingCustomVersion(FAircraftFlightCustomVersion::GUID);
    Super::Serialize(Ar);
}

TArray<FString> UFixedWingFlightConfig::GetControlLawNameOptions() const
{
    TArray<FString> Options;
    Options.Add(FName(NAME_None).ToString());
    TSet<FName> Seen;
    Seen.Add(NAME_None);
    for (const FAircraftControlLawEntry& Entry : FlightConfiguration.ControlLaws)
    {
        // Compare FNames, so case-only duplicates also collapse to one choice.
        // Source objects may still be unassigned while an entry is being authored.
        if (!Seen.Contains(Entry.Name))
        {
            Seen.Add(Entry.Name);
            Options.Add(Entry.Name.ToString());
        }
    }
    return Options;
}

void UFixedWingFlightConfig::PostLoad()
{
    Super::PostLoad();
    if (bLoadedTopLevelControlLaws)
    {
        FlightConfiguration.ControlLaws = MoveTemp(ControlLaws_DEPRECATED);
        FlightConfiguration.DefaultControlLaw = DefaultControlLaw_DEPRECATED;
        FlightConfiguration.FallbackControlLaw = FallbackControlLaw_DEPRECATED;
        bLoadedTopLevelControlLaws = false;
    }
    // Do not retain a second roster or author roots after migration.
    ControlLaws_DEPRECATED.Reset();
    DefaultControlLaw_DEPRECATED = FallbackControlLaw_DEPRECATED = NAME_None;
    if (bLoadedLegacyGusts)
    {
        // Metres cannot be converted to seconds without an authored convection speed.
        // Invalidate only old gust entries in memory. Never resave or dirty an asset here.
        for (auto& Gust : FlightConfiguration.Atmosphere.Gusts) Gust.DurationSeconds=0.f;
        bLoadedLegacyGusts=false;
    }
    FlightConfiguration.Atmosphere.FlightModel = FlightConfiguration.Fidelity.FlightModel;
    FlightConfiguration.Aerodynamics.FlightModel = FlightConfiguration.Fidelity.FlightModel;
    FlightConfiguration.Controls.FlightModel = FlightConfiguration.Fidelity.FlightModel;
    // Upgrade the shipped pre-Stage-6 asset in memory. User-authored assets are never rewritten
    // by name or by a broad schema guess.
    if(GetPathName()==TEXT("/AircraftFlight/Airframes/DA_F16C_Block50.DA_F16C_Block50")&&
        FlightConfiguration.Controls.Law==EAircraftControlLaw::SimpleRateDemand&&
        FlightConfiguration.Controls.Actuators.IsEmpty())
    {
        UAircraftEngineConfig* Engine=FlightConfiguration.Engines.IsValidIndex(0)?
            FlightConfiguration.Engines[0].EngineAsset.Get():nullptr;
        InitializeF16CBlock50Defaults_GameThread(FlightConfiguration,Engine);
    }
    if(bLoadedLegacyControlLaws)
    {
        MigrateLegacyControlLaws_GameThread();
        bLoadedLegacyControlLaws=false;
    }
    if(bLoadedLegacyPilotTrim)
    {MigrateLegacyPilotTrimTravel_GameThread();bLoadedLegacyPilotTrim=false;}

}

#if WITH_EDITOR
void UFixedWingFlightConfig::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
    Super::PostEditChangeProperty(PropertyChangedEvent);

    if (PropertyChangedEvent.GetPropertyName() == GET_MEMBER_NAME_CHECKED(FAircraftFidelitySettings, FlightModel))
    {
        FlightConfiguration.ApplyFlightModelPreset();
    }
}
#endif

bool UFixedWingFlightConfig::MigrateLegacyControlLaws_GameThread()
{
    check(IsInGameThread());
    if(!FlightConfiguration.ControlLaws.IsEmpty())return true;
    const auto& Legacy=FlightConfiguration.Controls;
    if(uint8(Legacy.Law)>uint8(EAircraftControlLaw::SimpleRateDemand))return false;
    TArray<FAircraftControlLawEntry> Candidate;
    const bool Physical=!Legacy.Actuators.IsEmpty();
    const bool SurfaceDamage=FlightConfiguration.Damage.bSupportSurfacesDamage &&
        FlightConfiguration.Damage.Targets.ContainsByPredicate([](const FAircraftDamageTargetConfig& T)
        {return T.TargetType==EAircraftDamageTargetType::ControlSurface;});
    const FName Names[]={TEXT("Direct"),TEXT("CStar"),TEXT("CStarU"),TEXT("SimpleRateDemand")};
    for(uint8 I=0;I<4;++I)
    {
        if((I<3&&!Physical)||(I==3&&SurfaceDamage))continue;
        UAircraftBuiltInControlLaw* Law=nullptr;
        switch(EAircraftControlLaw(I))
        {
        case EAircraftControlLaw::Direct:Law=NewObject<UAircraftDirectControlLaw>(this);break;
        case EAircraftControlLaw::CStar:Law=NewObject<UAircraftCStarControlLaw>(this);break;
        case EAircraftControlLaw::CStarU:Law=NewObject<UAircraftCStarUControlLaw>(this);break;
        case EAircraftControlLaw::SimpleRateDemand:Law=NewObject<UAircraftSimpleRateDemandControlLaw>(this);break;
        }
        Law->ImportLegacySettings_GameThread(Legacy);
        auto& E=Candidate.AddDefaulted_GetRef();E.Name=Names[I];E.ControlLaw=Law;
    }
    const FName Selected=Names[uint8(Legacy.Law)];
    if(!Candidate.ContainsByPredicate([&](const FAircraftControlLawEntry& E){return E.Name==Selected;}))return false;
    FlightConfiguration.ControlLaws=MoveTemp(Candidate);FlightConfiguration.DefaultControlLaw=Selected;
    FlightConfiguration.FallbackControlLaw=Physical?Names[0]:Names[3];
    MigrateLegacyPilotTrimTravel_GameThread();
    return true;
}

void UFixedWingFlightConfig::MigrateLegacyPilotTrimTravel_GameThread()
{
    check(IsInGameThread());
    for(int32 I=0;I<3;++I)
    {
        auto& Axis=FlightConfiguration.Controls.PilotTrim.Axis(I);
        Axis.bEnabled=Axis.bEnabled || Axis.EnabledLaws!=0;
        Axis.EnabledLaws=0;
    }
}
