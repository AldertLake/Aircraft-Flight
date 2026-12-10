// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Propulsion/AircraftPropulsionIOTypes.h"
#include "Animation/AnimationConfiguration.h"

/** Plain telemetry selector shared by GT proxy preparation and contract tests. */
inline bool TryGetAircraftEngineAnimationValue(const FAircraftEngineOutput& Engine,
    EAircraftEngineAnimationSource Source,float& Value)
{
    EAircraftEngineTelemetryField Required=EAircraftEngineTelemetryField::N1;
    Value=Engine.N1Percent;
    switch(Source)
    {
    case EAircraftEngineAnimationSource::N2Percent:Required=EAircraftEngineTelemetryField::N2;Value=Engine.N2Percent;break;
    case EAircraftEngineAnimationSource::N3Percent:Required=EAircraftEngineTelemetryField::N3;Value=Engine.N3Percent;break;
    case EAircraftEngineAnimationSource::AppliedThrottle:Required=EAircraftEngineTelemetryField::AppliedThrottle;Value=Engine.AppliedThrottle;break;
    case EAircraftEngineAnimationSource::NozzleThroatPosition:Required=EAircraftEngineTelemetryField::NozzleTravel;Value=Engine.NozzleThroatPosition;break;
    case EAircraftEngineAnimationSource::NozzleExitPosition:Required=EAircraftEngineTelemetryField::NozzleTravel;Value=Engine.NozzleExitPosition;break;
    case EAircraftEngineAnimationSource::NozzleIndicationPercent:Required=EAircraftEngineTelemetryField::NozzleIndication;Value=Engine.NozzleIndicationPercent;break;
    case EAircraftEngineAnimationSource::AppliedAugmentationFraction:Required=EAircraftEngineTelemetryField::Augmentation;Value=Engine.AppliedAugmentationFraction;break;
    case EAircraftEngineAnimationSource::NozzleAreaPercent:Required=EAircraftEngineTelemetryField::Nozzle;Value=Engine.NozzleAreaPercent;break;
    case EAircraftEngineAnimationSource::PropellerPitchDegrees:Required=EAircraftEngineTelemetryField::Propeller;Value=Engine.PropellerBladePitchDegrees;break;
    case EAircraftEngineAnimationSource::CrankshaftRPM:Required=EAircraftEngineTelemetryField::Crankshaft;Value=Engine.CrankshaftRPM;break;
    case EAircraftEngineAnimationSource::AccessoryRPM:Required=EAircraftEngineTelemetryField::Accessory;Value=Engine.AccessoryRPM;break;
    case EAircraftEngineAnimationSource::OilPressurePsi:Required=EAircraftEngineTelemetryField::OilPressure;Value=Engine.OilPressurePsi;break;
    case EAircraftEngineAnimationSource::ReverserDeployPercent:Required=EAircraftEngineTelemetryField::Reverser;Value=Engine.ReverserDeployPercent;break;
    case EAircraftEngineAnimationSource::Running:
        Value=(Engine.StatusFlags & int32(EAircraftEngineStatus::Running))!=0 ? 1.f : 0.f;
        return true;
    case EAircraftEngineAnimationSource::N1Percent:break;
    default:return false;
    }
    return (Engine.ValidFields&int32(Required))!=0&&FMath::IsFinite(Value);
}
