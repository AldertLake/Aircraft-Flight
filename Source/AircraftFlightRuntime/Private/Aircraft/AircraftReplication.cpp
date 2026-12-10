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

void SerializePackedUInt64(FArchive& Ar,uint64& Value)
{
    if(Ar.IsSaving())
    {
        uint64 Remaining=Value;
        do
        {
            uint8 Byte=uint8(Remaining&0x7Fu);
            Remaining>>=7;
            if(Remaining!=0)Byte|=0x80u;
            Ar<<Byte;
        }
        while(Remaining!=0);
    }
    else
    {
        uint64 Decoded=0;
        uint32 Shift=0;
        for(uint32 Iter=0;Iter<10;++Iter)
        {
            uint8 Byte=0;Ar<<Byte;
            if(Ar.IsError())return;
            Decoded|=uint64(Byte&0x7Fu)<<Shift;
            if((Byte&0x80u)==0){Value=Decoded;return;}
            Shift+=7;
        }
        Ar.SetError();
    }
}

void SerializePackedInt64(FArchive& Ar,int64& Value)
{
    uint64 ZigZag=Ar.IsSaving()?((uint64(Value)<<1)^uint64(Value>>63)):0u;
    SerializePackedUInt64(Ar,ZigZag);
    if(Ar.IsLoading())Value=int64((ZigZag>>1)^uint64(-int64(ZigZag&1u)));
}

void SerializePackedInt32(FArchive& Ar,int32& Value)
{
    uint32 ZigZag=Ar.IsSaving()?((uint32(Value)<<1)^uint32(Value>>31)):0u;
    Ar.SerializeIntPacked(ZigZag);
    if(Ar.IsLoading())Value=int32((ZigZag>>1)^uint32(-int32(ZigZag&1u)));
}
}

bool FAircraftSystemsOutput::NetSerialize(FArchive& Ar,UPackageMap* Map,bool& bOutSuccess)
{
    // This is deliberately cockpit/visual state, not a reflected-struct dump.
    // Every variable record count is bounded and empty sections emit zero payload.
    bOutSuccess=true;
    SerializePackedInt64(Ar,SimulationEpoch);
    SerializePackedInt64(Ar,SimulationStep);
    SerializePackedInt64(Ar,AppliedConfigurationRevision);
    Ar<<SimulationTimeSeconds;
    // This serializer carries retained current flight and engine/surface values
    // even if the most recent local callback packet was diagnostic-only. Never
    // advertise a local-only diagnostic field to a network consumer.
    int32 NetworkFieldMask=(PublishedFieldMask&int32(AircraftTelemetryFields::Configuration|AircraftTelemetryFields::Event))|
        int32(AircraftTelemetryFields::Flight|AircraftTelemetryFields::EngineSurface);
    SerializePackedInt32(Ar,NetworkFieldMask);
    if(Ar.IsLoading())PublishedFieldMask=NetworkFieldMask;

    uint8 SectionMask=0;
    if(Ar.IsSaving())
    {
        if(Safety.NumericalFault!=EAircraftNumericalFault::None || Safety.AirspeedBasis!=EAircraftVNEAirspeedBasis::TAS ||
            Safety.SelectedAirspeedMps!=0.f || Safety.LimitRatio!=0.f || Safety.BuffetAmplitude!=0.f ||
            Safety.bOverspeed || Safety.bDamageThresholdExceeded) SectionMask|=(1u<<0);
        if(ControlLaw.Identity.bPrepared || ControlLaw.TransitionSequence!=0 || ControlLaw.RequestSequence!=0 ||
            ControlLaw.CommandAgeSeconds!=0.0 || !ControlLaw.Diagnostics.IsEmpty() ||
            ControlLaw.Identity.Fault!=EAircraftControlLawFault::None ||
            ControlLaw.Identity.LastRejection!=EAircraftControlLawFault::None ||
            !ControlLaw.Identity.DefaultEntry.IsNone() || !ControlLaw.Identity.RequestedEntry.IsNone() ||
            !ControlLaw.Identity.ActiveEntry.IsNone() || !ControlLaw.Identity.FallbackEntry.IsNone() ||
            !ControlLaw.Identity.FailedEntry.IsNone() || ControlLaw.Identity.ProviderId.IsValid() ||
            ControlLaw.Identity.FailedProviderId.IsValid()) SectionMask|=(1u<<1);
        if(!Engines.IsEmpty()) SectionMask|=(1u<<2);
        if(!Controls.Surfaces.IsEmpty()) SectionMask|=(1u<<3);
        if(!AeroDevices.IsEmpty()) SectionMask|=(1u<<4);
        if(Damage.bValid || !Damage.AppliedSeverity.IsEmpty() || Damage.SeveredAeroStationMask!=0 ||
            Damage.LostControlSurfaceMask!=0 || Damage.DetachedEngineMask!=0 || Damage.LostFuelTankMask!=0 ||
            Damage.LostLandingGearMask!=0 || Damage.LossTransitionSequence!=0 || Damage.AcknowledgedSequence!=0) SectionMask|=(1u<<5);
        if(!Gear.Wheels.IsEmpty() || Gear.bAnyWheelOnGround || Gear.WheelContactMask!=0 ||
            Gear.AppliedSteeringCommand!=0.f || Gear.AppliedLeftBrakePressure!=0.f ||
            Gear.AppliedRightBrakePressure!=0.f || Gear.bParkingBrakeCommand) SectionMask|=(1u<<6);
        if(!MassBalance.TankFuelKg.IsEmpty()) SectionMask|=(1u<<7);
    }
    Ar.SerializeBits(&SectionMask,8);

    if(!ResultInput.NetSerialize(Ar,Map,bOutSuccess))return false;

    if(SectionMask&(1u<<0))
    {
        SerializeEnumBits(Ar,Safety.NumericalFault,3);
        SerializeEnumBits(Ar,Safety.AirspeedBasis,2);
        Ar<<Safety.SelectedAirspeedMps<<Safety.LimitRatio<<Safety.BuffetAmplitude;
        SerializeBool(Ar,Safety.bOverspeed);SerializeBool(Ar,Safety.bDamageThresholdExceeded);
    }
    else if(Ar.IsLoading()) Safety={};

    auto& Air=AirData;
    auto& A=Aero;
    SerializeBool(Ar,A.bHasGroundContact);SerializeBool(Ar,Air.bAtmosphereOutOfRange);SerializeBool(Ar,A.bIsStalled);
    SerializeUnitFloat(Ar,A.BodyYawRateDegPerSec,-720.f,720.f);SerializeUnitFloat(Ar,A.GroundYawDamperScale,0.f,1.f);
    SerializeUnitFloat(Ar,Air.TrueAirspeedMps,0.f,1500.f);
    SerializeUnitFloat(Ar,Air.EquivalentAirspeedMps,0.f,1500.f);SerializeUnitFloat(Ar,Air.CalibratedAirspeedMps,0.f,1500.f);
    SerializeUnitFloat(Ar,Air.GroundSpeedMps,0.f,1500.f);SerializeUnitFloat(Ar,Air.Mach,0.f,10.f);
    SerializeUnitFloat(Ar,Air.DynamicPressurePa,0.f,2000000.f);SerializeUnitFloat(Ar,Air.AirDensityKgM3,0.f,2.f);
    SerializeUnitFloat(Ar,Air.StaticPressurePa,0.f,120000.f);SerializeUnitFloat(Ar,Air.StaticTemperatureK,100.f,400.f);
    SerializeUnitFloat(Ar,Air.SpeedOfSoundMps,200.f,500.f);SerializeUnitFloat(Ar,A.AoADegrees,-180.f,180.f);
    SerializeUnitFloat(Ar,A.SideslipDegrees,-180.f,180.f);SerializeUnitFloat(Ar,Air.AltitudeM,-2000.f,60000.f);
    Ar<<Air.WindVelocityWorldMps; // Preserve finite weather vectors without an arbitrary wind-speed ceiling.
    SerializeWideFloat(Ar,Air.HeightAboveSurfaceM,0.f,60000.f);
    SerializeWideFloat(Ar,Air.SurfaceHeightLowerBoundM,0.f,60000.f);
    SerializeEnumBits(Ar,Air.SurfaceReference,2);
    SerializeUnitFloat(Ar,Air.GeopotentialAltitudeM,-2000.f,60000.f);SerializeUnitFloat(Ar,A.GForceAxial,-32.f,32.f);
    SerializeUnitFloat(Ar,A.GForceLateral,-32.f,32.f);SerializeUnitFloat(Ar,A.GForceLongitudinal,-32.f,32.f);
    SerializeUnitFloat(Ar,A.GForceTotal,0.f,64.f);SerializeUnitFloat(Ar,A.StallIntensity,0.f,1.f);

    if(SectionMask&(1u<<1))
    {
        if(!ControlLaw.NetSerialize(Ar,Map,bOutSuccess))return false;
    }
    else if(Ar.IsLoading()) ControlLaw={};

    auto& C=Controls;
    bool bHasTrim=Ar.IsSaving()?!C.Trim.IsDefault():false;
    SerializeBool(Ar,bHasTrim);
    if(bHasTrim) C.Trim.Serialize(Ar);
    else if(Ar.IsLoading()) C.Trim={};
    uint8 Arcade=C.bUsesArcadeLoads?1:0;Ar.SerializeBits(&Arcade,1);if(Ar.IsLoading())C.bUsesArcadeLoads=Arcade!=0;SerializeVector(Ar,C.VirtualDemand,-16.f,16.f);
    SerializeVector(Ar,C.AchievedVirtualControl,-16.f,16.f);SerializeVector(Ar,C.TrackingIntegrator,-32.f,32.f);
    SerializeUnitFloat(Ar,C.MeasuredNormalLoadG,-32.f,32.f);SerializeUnitFloat(Ar,C.MeasuredCStar,-64.f,64.f);
    SerializeUnitFloat(Ar,C.DemandedCStar,-64.f,64.f);SerializeUnitFloat(Ar,C.CommandAgeSeconds,0.f,10.f);
    SerializeUnitFloat(Ar,C.GroundControlBlend,0.f,1.f);
    SerializePackedInt32(Ar,C.StatusFlags);SerializePackedInt32(Ar,C.FCSTickCount);SerializePackedInt32(Ar,C.LawTransitionCounter);

    if(SectionMask&(1u<<2))
    {
        uint32 EngineCount=FMath::Min(Engines.Num(),8);Ar.SerializeBits(&EngineCount,4);
        if(Ar.IsLoading() && EngineCount>8){Ar.SetError();bOutSuccess=false;return false;}
        if(Ar.IsLoading())Engines.SetNum(EngineCount);
        for(uint32 I=0;I<EngineCount;++I)
        {
            auto& E=Engines[I];SerializePackedInt32(Ar,E.ValidFields);SerializeEnumBits(Ar,E.EngineType,3);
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
            SerializeEngineFloat(EAircraftEngineTelemetryField::Inlet,E.InletPressureRecovery,0.f,1.5f);SerializePackedInt32(Ar,E.StatusFlags);SerializePackedInt32(Ar,E.StateTransitionCounter);
        }
    }
    else if(Ar.IsLoading()) Engines.Reset();

    if(SectionMask&(1u<<3))
    {
        uint32 SurfaceCount=FMath::Min(C.Surfaces.Num(),24);Ar.SerializeBits(&SurfaceCount,5);
        if(Ar.IsLoading() && SurfaceCount>24){Ar.SetError();bOutSuccess=false;return false;}
        if(Ar.IsLoading())C.Surfaces.SetNum(SurfaceCount);
        for(uint32 I=0;I<SurfaceCount;++I)
        {
            auto& S=C.Surfaces[I];SerializePackedInt32(Ar,S.SurfaceId);SerializePackedInt32(Ar,S.ValidFields);
            SerializeUnitFloat(Ar,S.DesiredAngleRadians,-UE_PI,UE_PI);SerializeUnitFloat(Ar,S.AchievedAngleRadians,-UE_PI,UE_PI);
            SerializeUnitFloat(Ar,S.AerodynamicHingeMomentNm,-1000000.f,1000000.f);SerializeUnitFloat(Ar,S.RemainingAuthority,0.f,1.f);
            SerializePackedInt32(Ar,S.StatusFlags);
        }
    }
    else if(Ar.IsLoading()) C.Surfaces.Reset();

    if(SectionMask&(1u<<4))
    {
        uint32 DeviceCount=FMath::Min(AeroDevices.Num(),16);Ar.SerializeBits(&DeviceCount,5);
        if(DeviceCount>16){Ar.SetError();bOutSuccess=false;return false;}
        if(Ar.IsLoading())AeroDevices.SetNum(DeviceCount);
        for(uint32 I=0;I<DeviceCount;++I)
        {
            auto& Device=AeroDevices[I];Ar<<Device.DeviceId;
            SerializeUnitFloat(Ar,Device.CommandFraction,0.f,1.f);
            SerializeUnitFloat(Ar,Device.AchievedFraction,0.f,1.f);
        }
    }
    else if(Ar.IsLoading()) AeroDevices.Reset();

    auto& M=MassBalance;
    Ar<<M.ValidFields;SerializeWideFloat(Ar,M.TotalMassKg,0.f,1000000.f);SerializeWideFloat(Ar,M.SimulatedMassKg,0.f,1000000.f);
    SerializeWideFloat(Ar,M.FuelMassKg,0.f,500000.f);
    if(SectionMask&(1u<<7))
    {
        uint32 TankCount=FMath::Min(M.TankFuelKg.Num(),16);Ar.SerializeBits(&TankCount,5);
        if(Ar.IsLoading() && TankCount>16){Ar.SetError();bOutSuccess=false;return false;}
        if(Ar.IsLoading())M.TankFuelKg.SetNum(TankCount);
        for(uint32 I=0;I<TankCount;++I)SerializeWideFloat(Ar,M.TankFuelKg[I],0.f,500000.f);
    }
    else if(Ar.IsLoading()) M.TankFuelKg.Reset();
    SerializeVector(Ar,M.CenterOfMassDatum_m,-100.f,100.f);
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

    if(SectionMask&(1u<<5))
    {
        auto& D=Damage;SerializeBool(Ar,D.bValid);
        SerializePackedInt32(Ar,D.SeveredAeroStationMask);SerializePackedInt32(Ar,D.LostControlSurfaceMask);
        SerializePackedInt32(Ar,D.DetachedEngineMask);SerializePackedInt32(Ar,D.LostFuelTankMask);SerializePackedInt32(Ar,D.LostLandingGearMask);
        SerializePackedInt64(Ar,D.SimulationEpoch);SerializePackedInt64(Ar,D.ConfigurationRevision);
        SerializePackedInt64(Ar,D.AcknowledgedSequence);SerializePackedInt64(Ar,D.LossTransitionSequence);
        uint32 DamageCount=FMath::Min(D.AppliedSeverity.Num(),76);Ar.SerializeBits(&DamageCount,7);
        if(Ar.IsLoading() && DamageCount>76){Ar.SetError();bOutSuccess=false;return false;}
        if(Ar.IsLoading()){D.AppliedSeverity.SetNum(DamageCount);D.AppliedStatus.SetNum(DamageCount);}
        for(uint32 I=0;I<DamageCount;++I)
        {
            uint8 Severity=Ar.IsSaving()?uint8(FMath::RoundToInt(FMath::Clamp(D.AppliedSeverity[I],0.f,1.f)*255.f)):0;
            Ar.SerializeBits(&Severity,8);if(Ar.IsLoading())D.AppliedSeverity[I]=float(Severity)/255.f;
            uint8 Status=Ar.IsSaving()&&D.AppliedStatus.IsValidIndex(I)?D.AppliedStatus[I]:0;Ar.SerializeBits(&Status,2);
            if(Ar.IsLoading())D.AppliedStatus[I]=Status;
        }
    }
    else if(Ar.IsLoading()) Damage={};

    if(SectionMask&(1u<<6))
    {
        SerializeBool(Ar,Gear.bAnyWheelOnGround);SerializeBool(Ar,Gear.bParkingBrakeCommand);
        uint32 NumOnGround=FMath::Clamp(Gear.NumWheelsOnGround,0,16);Ar.SerializeBits(&NumOnGround,5);
        if(Ar.IsLoading())Gear.NumWheelsOnGround=int32(NumOnGround);
        uint16 ContactMask=uint16(Gear.WheelContactMask&0xFFFF);Ar.SerializeBits(&ContactMask,16);
        if(Ar.IsLoading())Gear.WheelContactMask=int32(ContactMask);
        SerializeUnitFloat(Ar,Gear.GroundSupportRatio,0.f,1.f);
        SerializeUnitFloat(Ar,Gear.AppliedSteeringCommand,-1.f,1.f);
        SerializeUnitFloat(Ar,Gear.AppliedLeftBrakePressure,0.f,1.f);
        SerializeUnitFloat(Ar,Gear.AppliedRightBrakePressure,0.f,1.f);
        Ar<<Gear.EffectiveGravityMagnitude;
        // Preserve the established wheel animation array without replicating stable bone/config data.
        uint32 WheelCount=FMath::Min(Gear.Wheels.Num(),16);Ar.SerializeBits(&WheelCount,5);
        if(Ar.IsLoading() && WheelCount>16){Ar.SetError();bOutSuccess=false;return false;}
        if(Ar.IsLoading())Gear.Wheels.SetNum(WheelCount);
        for(uint32 I=0;I<WheelCount;++I)
        {
            auto& W=Gear.Wheels[I];W.WheelIndex=int32(I);SerializeBool(Ar,W.bIsValid);SerializeBool(Ar,W.bInContact);
            SerializeBool(Ar,W.bIsLocked);SerializeBool(Ar,W.bIsSlipping);SerializeBool(Ar,W.bIsSkidding);SerializeBool(Ar,W.bAntiSkidActive);
            SerializeUnitFloat(Ar,W.SpinAngleDegrees,-180.f,180.f);SerializeUnitFloat(Ar,W.SteeringAngleDegrees,-180.f,180.f);
            FVector Location=W.LocationOffset;SerializeVector(Ar,Location,-500.f,500.f);
            SerializeUnitFloat(Ar,W.WheelRPM,-50000.f,50000.f);SerializeUnitFloat(Ar,W.SuspensionCompression,0.f,1.f);
            SerializeUnitFloat(Ar,W.SuspensionOffsetCm,-500.f,500.f);SerializeUnitFloat(Ar,W.AppliedBrakePressure,0.f,1.f);
            if(Ar.IsLoading())W.LocationOffset=Location;
        }
    }
    else if(Ar.IsLoading()) Gear.Reset();
    return true;
}

void UAircraftComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(UAircraftComponent, RequestedControlLaw);
    DOREPLIFETIME(UAircraftComponent, ControlLawRejectedOperations);
    DOREPLIFETIME(UAircraftComponent, RawAircraftInput);
    DOREPLIFETIME(UAircraftComponent, TrimTransportRejectedOperations);
    DOREPLIFETIME(UAircraftComponent, AnimationRates);
    DOREPLIFETIME(UAircraftComponent, AircraftSystemsOutput);
}

void UAircraftComponent::OnRep_AircraftSystemsOutput()
{
    // Bone identity is stable local setup data, deliberately absent from the
    // bounded network payload. Rebind after deserialization, including late
    // join and a changed wheel count.
    for(int32 Index=0;Index<AircraftSystemsOutput.Gear.Wheels.Num();++Index)
    {
        FAircraftWheelOutput& Wheel=AircraftSystemsOutput.Gear.Wheels[Index];
        Wheel.WheelIndex=Index;
        Wheel.BoneName=GearWheelSetups.IsValidIndex(Index)?GearWheelSetups[Index].BoneName:NAME_None;
        Wheel.SpindleAxis=GearWheelSetups.IsValidIndex(Index)?NormalizeAircraftSpindleAxis(GearWheelSetups[Index].SpindleAxis):FVector::RightVector;
        Wheel.WheelRadiusCm=GearWheelSetups.IsValidIndex(Index)&&FMath::IsFinite(GearWheelSetups[Index].WheelConfig.WheelRadius)?
            FMath::Max(0.0f,GearWheelSetups[Index].WheelConfig.WheelRadius):0.0f;
        if(Wheel.BoneName.IsNone())Wheel.bIsValid=false;
    }
}

void UAircraftComponent::PreReplication(IRepChangedPropertyTracker& ChangedPropertyTracker)
{
    Super::PreReplication(ChangedPropertyTracker);
    const UWorld* World=GetWorld();const double Now=World?World->GetTimeSeconds():0.0;
    const double Period=FlightConfiguration?FMath::Max(0.01f,FlightConfiguration->FlightConfiguration.Fidelity.NetworkPeriodSeconds):0.05;
    const bool bLossChanged=AircraftSystemsOutput.Damage.LossTransitionSequence!=LastNetworkLossTransitionSequence;
    const auto& Law=AircraftSystemsOutput.ControlLaw;
    const bool bLawChanged=Law.TransitionSequence!=LastNetworkLawTransitionSequence || Law.RequestSequence!=LastNetworkLawRequestSequence ||
        Law.Identity.Fault!=LastNetworkLawFault || Law.Identity.LastRejection!=LastNetworkLawRejection;
    const bool bPublish=LastNetworkPublicationWorldSeconds<0.0 || Now-LastNetworkPublicationWorldSeconds+SMALL_NUMBER>=Period || bLossChanged || bLawChanged;
    DOREPLIFETIME_ACTIVE_OVERRIDE(UAircraftComponent,AircraftSystemsOutput,bPublish);
    if(bPublish)
    {
        LastNetworkPublicationWorldSeconds=Now;
        LastNetworkLossTransitionSequence=AircraftSystemsOutput.Damage.LossTransitionSequence;
        LastNetworkLawTransitionSequence=Law.TransitionSequence;LastNetworkLawRequestSequence=Law.RequestSequence;
        LastNetworkLawFault=Law.Identity.Fault;LastNetworkLawRejection=Law.Identity.LastRejection;
    }
}
