// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aerodynamics/PhysicsAeroDevices.h"
#include "Controls/PhysicsControls.h"
#include "Atmosphere/PhysicsAtmosphere.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "Configuration/AircraftConfigSnapshot.h"

float StepAeroDevices_Internal(const FAircraftStepContext& Step,const FAircraftPhysicsConfig& Config,
    float AirbrakeCommand,float RollCommand,FAircraftPhysicsState& State,FAircraftSurfaceState& Surfaces)
{
    const auto& Aero=Config.Aerodynamics;
    Surfaces.AeroDeviceCount=Aero.DevicesCount;
    double WeightedPosition=0,TotalArea=0;
    for(uint8 I=0;I<Aero.DevicesCount;++I)
    {
        const auto& Device=Aero.Devices[I];
        if(!Device.bEnabled)continue;
        const float Target=AirbrakeCommand*Device.AirbrakeCommandGain+RollCommand*Device.RollCommandGain;
        State.AeroDeviceCommands[I]=FMath::IsFinite(Target)?FMath::Clamp(Target,0.f,1.f):0.f;
        Surfaces.AeroDeviceFractions[I]=StepNormalizedActuator_Internal(Step.DtSeconds,State.AeroDeviceCommands[I],
            Device.ExtensionTimeSeconds,Device.RetractionTimeSeconds,State.AeroDeviceFractions[I]);
        // The single-channel output is an achieved area-weighted indication.
        // Individual panels remain authoritative in their separate output records.
        if(Device.AirbrakeCommandGain>0)
        {
            WeightedPosition+=State.AeroDeviceFractions[I]*Device.ReferenceAreaM2;
            TotalArea+=Device.ReferenceAreaM2;
        }
    }
    State.AirbrakeFraction=TotalArea>0?WeightedPosition/TotalArea:0;
    Surfaces.AirbrakeFraction=float(State.AirbrakeFraction);
    return Surfaces.AirbrakeFraction;
}

namespace
{
float DeviceTableValue(const FAircraftCurveTablePoolPhysics& Pool,FAircraftTableHandle Handle,
    float Stroke,float AlphaRadians,float Mach,float Fallback)
{
    if(Handle.Index==MAX_uint16)return Fallback;
    const auto& Table=Pool.Tables[Handle.Index];
    const float Alpha=Table.AxisUnits[1]==EAircraftTableUnits::Degrees?FMath::RadiansToDegrees(AlphaRadians):AlphaRadians;
    return EvaluateTable_Internal(Pool,Handle,FVector(Stroke,Alpha,Mach),Fallback);
}

float StationSurvivingFraction(const FAircraftPhysicsConfig& Config,int32 StationIndex,const FAircraftDamageState& Damage)
{
    if(!Config.Geometry.Stations[StationIndex].bEnabled)return 0;
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        const auto& Target=Config.Damage.Targets[I];
        if(Target.TargetType==EAircraftDamageTargetType::AeroStation && Target.DomainIndex==StationIndex)
            return Damage.Targets[I].bSevered?0.f:1.f-FMath::Clamp(Damage.Targets[I].AppliedDamage,0.f,1.f);
    }
    return 1;
}
}

void EvaluateAeroDeviceEffects_Internal(const FAircraftPhysicsConfig& Config,const FAircraftBodyState& Body,
    const FAircraftAtmosphereField& Atmosphere,const FAircraftAirData& AirData,
    const FAircraftSurfaceState& Surfaces,const FAircraftPropwashField& Propwash,
    const FAircraftDamageState& Damage,FAircraftAeroDeviceEffects& Out)
{
    Out={};
    for(float& Retention:Out.StationLiftRetention)Retention=1;
    for(uint8 I=0;I<Config.Aerodynamics.DevicesCount && I<Surfaces.AeroDeviceCount;++I)
    {
        const auto& Device=Config.Aerodynamics.Devices[I];
        if(!Device.bEnabled)continue;
        const bool bStation=Device.StationIndex>=0;
        const float Surviving=bStation?StationSurvivingFraction(Config,Device.StationIndex,Damage):1.f;
        if(Surviving<=0)continue;
        const FVector Arm=Device.PositionDatumFRDM-Body.COMDatumFRDM;
        const FVector PositionWorld=Body.DatumWorldM+Body.Orientation.RotateVector(
            AircraftPhysicsMath::PolarUEToFRD_Internal(Device.PositionDatumFRDM));
        const FVector AtmosphericDelta=AircraftPhysicsMath::PolarUEToFRD_Internal(Body.Orientation.UnrotateVector(
            SampleAtmosphericVelocityDifference_Internal(Atmosphere,PositionWorld,Body.COMWorldM)));
        FVector Relative=AirData.RelativeVelocityFRD+FVector::CrossProduct(Body.AngularVelocityFRD,Arm)-AtmosphericDelta;
        if(bStation)Relative+=Propwash.VelocityAtStationFRDMps[Device.StationIndex];
        const float Speed=float(Relative.Size());
        const float Alpha=Speed>UE_SMALL_NUMBER?FMath::Atan2(-FVector::DotProduct(Relative,Device.LiftNormalFRD),
            FVector::DotProduct(Relative,Device.ChordFRD)):0.f;
        const float Mach=AirData.SoundSpeed>UE_SMALL_NUMBER?Speed/AirData.SoundSpeed:AirData.Mach;
        const float Stroke=Surfaces.AeroDeviceFractions[I];
        const float CD=DeviceTableValue(Config.Tables,Device.DragTable,Stroke,Alpha,Mach,Device.DragCoefficient*Stroke);
        const float Cm=DeviceTableValue(Config.Tables,Device.MomentTable,Stroke,Alpha,Mach,Device.MomentCoefficient*Stroke);
        const float Loss=DeviceTableValue(Config.Tables,Device.LiftLossTable,Stroke,Alpha,Mach,Device.LiftLossFraction*Stroke);
        if(bStation)Out.StationLiftRetention[Device.StationIndex]*=1.f-Loss;
        const float QS=0.5f*AirData.Density*Speed*Speed*Device.ReferenceAreaM2*Surviving*Config.Aerodynamics.GlobalAeroScale;
        const FVector Force=Speed>UE_SMALL_NUMBER?-Relative*(QS*CD/Speed):FVector::ZeroVector;
        Out.Loads.ForceBodyN+=Force;
        Out.Loads.MomentBodyNm+=FVector::CrossProduct(Arm,Force)+Device.SpanFRD*(QS*Device.ReferenceChordM*Cm);
    }
}

void WriteAeroDeviceTelemetry_Internal(const FAircraftPhysicsConfig& Config,const FAircraftPhysicsState& State,
    FAircraftSystemsPhysicsOutput& Packet)
{
    Packet.AeroDeviceCount=Config.Aerodynamics.DevicesCount;
    for(uint8 I=0;I<Packet.AeroDeviceCount;++I)
    {
        auto& Out=Packet.AeroDevices[I];Out.DeviceId=Config.Aerodynamics.Devices[I].DeviceId;
        Out.CommandFraction=State.AeroDeviceCommands[I];Out.AchievedFraction=float(State.AeroDeviceFractions[I]);
    }
}
