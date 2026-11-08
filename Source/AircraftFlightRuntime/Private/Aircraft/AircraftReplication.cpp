// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Animation/AircraftGearAnimation.h"
#include "Aircraft/AircraftComponent.h"
#include "Simulation/AircraftPhysicsTypes.h"
#include "Net/UnrealNetwork.h"

namespace
{
void SerializeUnitFloat(FArchive& Ar,float& Value,float Minimum,float Maximum)
{
    uint16 Packed=0;
    if(Ar.IsSaving())
    {
        const float Safe=FMath::IsFinite(Value)?FMath::Clamp(Value,Minimum,Maximum):Minimum;
        Packed=uint16(FMath::RoundToInt((Safe-Minimum)/(Maximum-Minimum)*65535.f));
    }
    Ar.SerializeBits(&Packed,16);
    if(Ar.IsLoading())Value=Minimum+(Maximum-Minimum)*(float(Packed)/65535.f);
}

void SerializeWideFloat(FArchive& Ar,float& Value,float Minimum,float Maximum)
{
    uint32 Packed=0;
    constexpr uint32 MaximumCode=(1u<<24)-1u;
    if(Ar.IsSaving())
    {
        const double Safe=FMath::IsFinite(Value)?FMath::Clamp(double(Value),double(Minimum),double(Maximum)):double(Minimum);
        Packed=uint32(FMath::RoundToInt64((Safe-double(Minimum))/(double(Maximum)-double(Minimum))*MaximumCode));
    }
    Ar.SerializeBits(&Packed,24);
    if(Ar.IsLoading())Value=float(double(Minimum)+(double(Maximum)-double(Minimum))*double(Packed)/MaximumCode);
}

void SerializeBool(FArchive& Ar,bool& Value)
{
    uint8 Bit=Value?1u:0u;Ar.SerializeBits(&Bit,1);if(Ar.IsLoading())Value=Bit!=0;
}

void SerializeVector(FArchive& Ar,FVector& Value,float Minimum,float Maximum)
{
    float X=float(Value.X),Y=float(Value.Y),Z=float(Value.Z);
    SerializeUnitFloat(Ar,X,Minimum,Maximum);SerializeUnitFloat(Ar,Y,Minimum,Maximum);SerializeUnitFloat(Ar,Z,Minimum,Maximum);
    if(Ar.IsLoading())Value=FVector(X,Y,Z);
}

template<typename T> void SerializeEnumBits(FArchive& Ar,T& Value,uint8 Bits)
{
    uint8 Raw=uint8(Value);Ar.SerializeBits(&Raw,Bits);if(Ar.IsLoading())Value=T(Raw);
}
}

bool FAircraftSystemsOutput::NetSerialize(FArchive& Ar,UPackageMap* Map,bool& bOutSuccess)
{
    // This is deliberately cockpit/visual state, not a reflected-struct dump.
    // Every variable record count is bounded and every analog value is 16-bit.
    bOutSuccess=true;
    Ar<<SimulationEpoch<<SimulationStep<<AppliedConfigurationRevision<<SimulationTimeSeconds;
    // This serializer carries retained current flight and engine/surface values
    // even if the most recent local callback packet was diagnostic-only. Never
    // advertise a local-only diagnostic field to a network consumer.
    int32 NetworkFieldMask=(PublishedFieldMask&int32(AircraftTelemetryFields::Configuration|AircraftTelemetryFields::Event))|
        int32(AircraftTelemetryFields::Flight|AircraftTelemetryFields::EngineSurface);
    Ar<<NetworkFieldMask;
    if(Ar.IsLoading())PublishedFieldMask=NetworkFieldMask;
    SerializeEnumBits(Ar,NumericalFault,3);
    auto& O=OverspeedOutput;SerializeEnumBits(Ar,O.AirspeedBasis,2);
    Ar<<O.SelectedAirspeedMps<<O.LimitRatio<<O.BuffetAmplitude;
    SerializeBool(Ar,O.bOverspeed);SerializeBool(Ar,O.bDamageThresholdExceeded);
    auto& F=FlightAeroOutput;
    SerializeBool(Ar,F.bHasGroundContact);SerializeBool(Ar,F.bAtmosphereOutOfRange);SerializeBool(Ar,F.bIsStalled);
    SerializeUnitFloat(Ar,F.BodyYawRateDegreesPerSecond,-720.f,720.f);SerializeUnitFloat(Ar,F.GroundYawDamperScale,0.f,1.f);
    SerializeUnitFloat(Ar,F.TrueAirspeedMps,0.f,1500.f);
    SerializeUnitFloat(Ar,F.EquivalentAirspeedMps,0.f,1500.f);SerializeUnitFloat(Ar,F.CalibratedAirspeedMps,0.f,1500.f);
    SerializeUnitFloat(Ar,F.GroundSpeedMps,0.f,1500.f);SerializeUnitFloat(Ar,F.CurrentMach,0.f,10.f);
    SerializeUnitFloat(Ar,F.DynPressure,0.f,2000000.f);SerializeUnitFloat(Ar,F.AirDensity,0.f,2.f);
    SerializeUnitFloat(Ar,F.StaticPressurePa,0.f,120000.f);SerializeUnitFloat(Ar,F.StaticTemperatureK,100.f,400.f);
    SerializeUnitFloat(Ar,F.SpeedOfSoundMps,200.f,500.f);SerializeUnitFloat(Ar,F.AoA_Degrees,-180.f,180.f);
    SerializeUnitFloat(Ar,F.SideslipAngle_Degrees,-180.f,180.f);SerializeUnitFloat(Ar,F.Altitude_m,-2000.f,60000.f);
    Ar<<F.WindVelocityWorldMps; // Preserve finite weather vectors without an arbitrary wind-speed ceiling.
    SerializeWideFloat(Ar,F.HeightAboveSurfaceM,0.f,60000.f);
    SerializeWideFloat(Ar,F.SurfaceHeightLowerBoundM,0.f,60000.f);
    SerializeEnumBits(Ar,F.SurfaceReference,2);
    if(Ar.IsLoading())SurfaceQueryDiagnostics={};
    SerializeUnitFloat(Ar,F.GeopotentialAltitudeM,-2000.f,60000.f);SerializeUnitFloat(Ar,F.GForce_Axial,-32.f,32.f);
    SerializeUnitFloat(Ar,F.GForce_Lateral,-32.f,32.f);SerializeUnitFloat(Ar,F.GForce_Longitudinal,-32.f,32.f);
    SerializeUnitFloat(Ar,F.GForce_Total,0.f,64.f);SerializeUnitFloat(Ar,F.StallIntensity,0.f,1.f);

    if(!ControlLawStatus.NetSerialize(Ar,Map,bOutSuccess))return false;
    auto& C=ControlSystemOutput;
    C.Trim.Serialize(Ar);
    uint8 Arcade=C.bUsesArcadeLoads?1:0;Ar.SerializeBits(&Arcade,1);if(Ar.IsLoading())C.bUsesArcadeLoads=Arcade!=0;SerializeVector(Ar,C.VirtualDemand,-16.f,16.f);
    SerializeVector(Ar,C.AchievedVirtualControl,-16.f,16.f);SerializeVector(Ar,C.TrackingIntegrator,-32.f,32.f);
    SerializeUnitFloat(Ar,C.MeasuredNormalLoadG,-32.f,32.f);SerializeUnitFloat(Ar,C.MeasuredCStar,-64.f,64.f);
    SerializeUnitFloat(Ar,C.DemandedCStar,-64.f,64.f);SerializeUnitFloat(Ar,C.CommandAgeSeconds,0.f,10.f);
    SerializeUnitFloat(Ar,C.GroundControlBlend,0.f,1.f);
    Ar<<C.StatusFlags<<C.FCSTickCount<<C.LawTransitionCounter;

    uint32 EngineCount=FMath::Min(EngineOutputs.Num(),8);Ar.SerializeBits(&EngineCount,4);
    if(Ar.IsLoading() && EngineCount>8){Ar.SetError();bOutSuccess=false;return false;}
    if(Ar.IsLoading())EngineOutputs.SetNum(EngineCount);
    for(uint32 I=0;I<EngineCount;++I)
    {
        auto& E=EngineOutputs[I];Ar<<E.ValidFields;SerializeEnumBits(Ar,E.EngineType,3);
        SerializeEnumBits(Ar,E.OperatingState,3);SerializeEnumBits(Ar,E.AfterburnerState,3);
        // The decoded validity mask determines a bounded archetype-specific payload.
        // Clear omitted values when reusing a GT record after topology changes.
        auto SerializeEngineFloat=[&](EAircraftEngineTelemetryField Field,float& Value,float Min,float Max)
        {
            if(E.ValidFields&int32(Field))SerializeUnitFloat(Ar,Value,Min,Max);
            else if(Ar.IsLoading())Value=0.f;
        };
        SerializeEngineFloat(EAircraftEngineTelemetryField::N1,E.N1Percent,0.f,200.f);SerializeEngineFloat(EAircraftEngineTelemetryField::N2,E.N2Percent,0.f,200.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::N3,E.N3Percent,0.f,200.f);SerializeEngineFloat(EAircraftEngineTelemetryField::Crankshaft,E.CrankshaftRPM,0.f,50000.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Accessory,E.AccessoryRPM,0.f,100000.f);SerializeEngineFloat(EAircraftEngineTelemetryField::OilPressure,E.OilPressurePsi,0.f,2000.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Reverser,E.ReverserDeployPercent,0.f,1.f);if(E.ValidFields&int32(EAircraftEngineTelemetryField::Reverser))SerializeEnumBits(Ar,E.ReverserState,2);
        else if(Ar.IsLoading())E.ReverserState=EAircraftReverserState::Unavailable;
        SerializeEngineFloat(EAircraftEngineTelemetryField::Thrust,E.NetThrustN,-250000.f,500000.f);SerializeEngineFloat(EAircraftEngineTelemetryField::FuelFlow,E.FuelFlowKgPerSecond,0.f,100.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::EGT,E.ExhaustGasTemperatureC,0.f,3000.f);SerializeEngineFloat(EAircraftEngineTelemetryField::TIT,E.TurbineInletTemperatureC,0.f,3000.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Nozzle,E.NozzleAreaM2,0.f,20.f);SerializeEngineFloat(EAircraftEngineTelemetryField::Nozzle,E.NozzleAreaPercent,0.f,100.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleTravel,E.NozzleThroatPosition,0.f,1.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleTravel,E.NozzleExitPosition,0.f,1.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleTravel,E.NozzleThroatTargetPosition,0.f,1.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleTravel,E.NozzleExitTargetPosition,0.f,1.f);
        if(Ar.IsLoading())E.NozzleThroatAreaM2=E.NozzleAreaM2;
        SerializeEngineFloat(EAircraftEngineTelemetryField::Nozzle,E.NozzleExitAreaM2,0.f,20.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleIndication,E.NozzleIndicationPercent,0.f,100.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleHydraulics,E.NozzleHydraulicPressurePsi,0.f,10000.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Augmentation,E.RequestedAugmentationFraction,0.f,1.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Augmentation,E.AppliedAugmentationFraction,0.f,1.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleCorrections,E.NozzleThrustDelta,-10.f,10.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::NozzleCorrections,E.NozzleFuelDelta,-10.f,10.f);
        if(E.ValidFields&int32(EAircraftEngineTelemetryField::Nozzle)){SerializeBool(Ar,E.bNozzleSupplyAvailable);SerializeBool(Ar,E.bNozzleLightoffReady);}
        else if(Ar.IsLoading()){E.bNozzleSupplyAvailable=E.bNozzleLightoffReady=false;}
        SerializeEngineFloat(EAircraftEngineTelemetryField::MAP,E.ManifoldAbsolutePressurePa,0.f,500000.f);SerializeEngineFloat(EAircraftEngineTelemetryField::Propeller,E.PropellerRPM,-50000.f,50000.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Propeller,E.PropellerBladePitchDegrees,-180.f,180.f);SerializeEngineFloat(EAircraftEngineTelemetryField::Shaft,E.ShaftPowerW,-20000000.f,20000000.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Shaft,E.ShaftTorqueNm,-1000000.f,1000000.f);SerializeEngineFloat(EAircraftEngineTelemetryField::AppliedThrottle,E.AppliedThrottle,-1.f,1.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::FuelDemand,E.AfterburnerFuelFlowKgPerSecond,0.f,100.f);SerializeEngineFloat(EAircraftEngineTelemetryField::FuelDemand,E.RequestedFuelFlowKgPerSecond,0.f,100.f);
        SerializeEngineFloat(EAircraftEngineTelemetryField::Inlet,E.InletPressureRecovery,0.f,1.5f);Ar<<E.StatusFlags<<E.StateTransitionCounter;
    }

    uint32 SurfaceCount=FMath::Min(SurfaceOutputs.Num(),24);Ar.SerializeBits(&SurfaceCount,5);
    if(Ar.IsLoading())SurfaceOutputs.SetNum(SurfaceCount);
    for(uint32 I=0;I<SurfaceCount;++I)
    {
        auto& S=SurfaceOutputs[I];Ar<<S.SurfaceId<<S.ValidFields;
        SerializeUnitFloat(Ar,S.DesiredAngleRadians,-UE_PI,UE_PI);SerializeUnitFloat(Ar,S.AchievedAngleRadians,-UE_PI,UE_PI);
        SerializeUnitFloat(Ar,S.AerodynamicHingeMomentNm,-1000000.f,1000000.f);SerializeUnitFloat(Ar,S.RemainingAuthority,0.f,1.f);
        Ar<<S.StatusFlags;
    }

    uint32 DeviceCount=FMath::Min(AeroDeviceOutputs.Num(),16);Ar.SerializeBits(&DeviceCount,5);
    if(DeviceCount>16){Ar.SetError();bOutSuccess=false;return false;}
    if(Ar.IsLoading())AeroDeviceOutputs.SetNum(DeviceCount);
    for(uint32 I=0;I<DeviceCount;++I)
    {
        auto& Device=AeroDeviceOutputs[I];Ar<<Device.DeviceId;
        SerializeUnitFloat(Ar,Device.CommandFraction,0.f,1.f);
        SerializeUnitFloat(Ar,Device.AchievedFraction,0.f,1.f);
    }
    auto& M=MassBalanceOutput;
    Ar<<M.ValidFields;SerializeWideFloat(Ar,M.TotalMassKg,0.f,1000000.f);SerializeWideFloat(Ar,M.SimulatedMassKg,0.f,1000000.f);
    SerializeWideFloat(Ar,M.FuelMassKg,0.f,500000.f);SerializeVector(Ar,M.CenterOfMassDatum_m,-100.f,100.f);
    float Ixx=float(M.PrincipalInertia_kgm2.X),Iyy=float(M.PrincipalInertia_kgm2.Y),Izz=float(M.PrincipalInertia_kgm2.Z);
    SerializeWideFloat(Ar,Ixx,0.f,100000000.f);SerializeWideFloat(Ar,Iyy,0.f,100000000.f);
    SerializeWideFloat(Ar,Izz,0.f,100000000.f);
    if(Ar.IsLoading())M.PrincipalInertia_kgm2=FVector(Ixx,Iyy,Izz);
    // Retain the actual particle COM and gravity alongside the installed mass/inertia.
    // These fixed-size SI/local fields use float precision without adding range clamps.
    float COMX=float(M.CenterOfMassLocal_cm.X),COMY=float(M.CenterOfMassLocal_cm.Y),COMZ=float(M.CenterOfMassLocal_cm.Z);
    Ar<<COMX<<COMY<<COMZ<<M.EffectiveGravity_mps2<<M.TotalGravityLoad_N;
    if(Ar.IsLoading())M.CenterOfMassLocal_cm=FVector(COMX,COMY,COMZ);
    SerializeBool(Ar,M.bMassApplicationFault);

    auto& D=DamageOutput;SerializeBool(Ar,D.bValid);Ar<<D.SeveredAeroStationMask<<D.LostControlSurfaceMask<<D.DetachedEngineMask<<D.LostFuelTankMask<<D.LostLandingGearMask;
    Ar<<D.SimulationEpoch<<D.ConfigurationRevision<<D.AcknowledgedSequence<<D.LossTransitionSequence;
    uint32 DamageCount=FMath::Min(D.AppliedSeverity.Num(),76);Ar.SerializeBits(&DamageCount,7);
    if(Ar.IsLoading()){D.AppliedSeverity.SetNum(DamageCount);D.AppliedStatus.SetNum(DamageCount);}
    for(uint32 I=0;I<DamageCount;++I)
    {
        uint8 Severity=Ar.IsSaving()?uint8(FMath::RoundToInt(FMath::Clamp(D.AppliedSeverity[I],0.f,1.f)*255.f)):0;
        Ar.SerializeBits(&Severity,8);if(Ar.IsLoading())D.AppliedSeverity[I]=float(Severity)/255.f;
        uint8 Status=Ar.IsSaving()&&D.AppliedStatus.IsValidIndex(I)?D.AppliedStatus[I]:0;Ar.SerializeBits(&Status,2);
        if(Ar.IsLoading())D.AppliedStatus[I]=Status;
    }

    // Preserve the established wheel animation array without replicating stable bone/config data.
    uint32 WheelCount=FMath::Min(GearWheelsOutput.Num(),16);Ar.SerializeBits(&WheelCount,5);
    if(Ar.IsLoading())GearWheelsOutput.SetNum(WheelCount);
    for(uint32 I=0;I<WheelCount;++I)
    {
        auto& W=GearWheelsOutput[I];W.WheelIndex=int32(I);SerializeBool(Ar,W.bIsValid);SerializeBool(Ar,W.bInContact);
        SerializeBool(Ar,W.bIsLocked);SerializeBool(Ar,W.bIsSlipping);SerializeBool(Ar,W.bIsSkidding);SerializeBool(Ar,W.bAntiSkidActive);
        SerializeUnitFloat(Ar,W.SpinAngleDegrees,-180.f,180.f);SerializeUnitFloat(Ar,W.SteeringAngleDegrees,-180.f,180.f);
        FVector Location=W.LocationOffset;SerializeVector(Ar,Location,-500.f,500.f);
        SerializeUnitFloat(Ar,W.WheelRPM,-50000.f,50000.f);SerializeUnitFloat(Ar,W.SuspensionCompression,0.f,1.f);
        if(Ar.IsLoading())W.LocationOffset=Location;
    }
    return true;
}

void UAircraftComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(UAircraftComponent, RequestedControlLaw);
    DOREPLIFETIME(UAircraftComponent, ControlLawRejectedOperations);
    DOREPLIFETIME(UAircraftComponent, RawAircraftInput);
    DOREPLIFETIME(UAircraftComponent, TrimTransportRejectedOperations);
    DOREPLIFETIME(UAircraftComponent, ResultAircraftInput);
    DOREPLIFETIME(UAircraftComponent, AnimationRates);
    DOREPLIFETIME(UAircraftComponent, AircraftSystemsOutput);
}

void UAircraftComponent::OnRep_AircraftSystemsOutput()
{
    // Bone identity is stable local setup data, deliberately absent from the
    // bounded network payload. Rebind after deserialization, including late
    // join and a changed wheel count.
    for(int32 Index=0;Index<AircraftSystemsOutput.GearWheelsOutput.Num();++Index)
    {
        FGearWheelOutput& Wheel=AircraftSystemsOutput.GearWheelsOutput[Index];
        Wheel.WheelIndex=Index;
        Wheel.BoneName=GearWheelSetups.IsValidIndex(Index)?GearWheelSetups[Index].BoneName:NAME_None;
        Wheel.SpindleAxis=GearWheelSetups.IsValidIndex(Index)?NormalizeAircraftSpindleAxis(GearWheelSetups[Index].SpindleAxis):FVector::RightVector;
        if(Wheel.BoneName.IsNone())Wheel.bIsValid=false;
    }
}

void UAircraftComponent::PreReplication(IRepChangedPropertyTracker& ChangedPropertyTracker)
{
    Super::PreReplication(ChangedPropertyTracker);
    const UWorld* World=GetWorld();const double Now=World?World->GetTimeSeconds():0.0;
    const double Period=FlightConfiguration?FMath::Max(0.01f,FlightConfiguration->FlightConfiguration.Fidelity.NetworkPeriodSeconds):0.05;
    const bool bLossChanged=AircraftSystemsOutput.DamageOutput.LossTransitionSequence!=LastNetworkLossTransitionSequence;
    const auto& Law=AircraftSystemsOutput.ControlLawStatus;
    const bool bLawChanged=Law.TransitionSequence!=LastNetworkLawTransitionSequence || Law.RequestSequence!=LastNetworkLawRequestSequence ||
        Law.Fault!=LastNetworkLawFault || Law.LastRejection!=LastNetworkLawRejection;
    const bool bPublish=LastNetworkPublicationWorldSeconds<0.0 || Now-LastNetworkPublicationWorldSeconds+SMALL_NUMBER>=Period || bLossChanged || bLawChanged;
    DOREPLIFETIME_ACTIVE_OVERRIDE(UAircraftComponent,AircraftSystemsOutput,bPublish);
    DOREPLIFETIME_ACTIVE_OVERRIDE(UAircraftComponent,ResultAircraftInput,bPublish);
    if(bPublish)
    {
        LastNetworkPublicationWorldSeconds=Now;
        LastNetworkLossTransitionSequence=AircraftSystemsOutput.DamageOutput.LossTransitionSequence;
        LastNetworkLawTransitionSequence=Law.TransitionSequence;LastNetworkLawRequestSequence=Law.RequestSequence;
        LastNetworkLawFault=Law.Fault;LastNetworkLawRejection=Law.LastRejection;
    }
}
