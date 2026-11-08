// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"
#include "Controls/AircraftControlLawTypes.h"

/** Value-only physical flight-control continuity. Created/captured on synchronized GT,
 * copied before registration and installed on PT once. No fuel/trim/mass/gear ownership. */
struct FAircraftControlLawPhysicalCheckpoint
{
    bool bValid=false;
    uint32 TopologyHash=0,TrimLayoutHash=0;
    uint64 SimulationStep=0;double SimulationTimeSeconds=0;
    uint8 SurfaceCount=0,EngineCount=0,AeroDeviceCount=0;
    FAircraftActuatorState Actuators[AircraftLimits::MaxActuators];
    FAircraftEngineState Engines[AircraftLimits::MaxEngines];
    FAircraftPropwashField LastPropwash;
    double FlapFraction=0,AirbrakeFraction=0,AeroDeviceFractions[AircraftLimits::MaxAeroDevices]{};
    float AeroDeviceCommands[AircraftLimits::MaxAeroDevices]{};
    FVector AchievedVirtualControl=FVector::ZeroVector,AllocatedVirtualControl=FVector::ZeroVector;
    FVector AllocationTrackingReference=FVector::ZeroVector,ActuatorAuthorityLoss=FVector::ZeroVector;
    FAircraftResolvedControlTrim AppliedTrim;
    float AutoPitchRadians=0,PreviousNormalLoadG=0,PreviousPropulsionYawMomentNm=0;
};
static_assert(std::is_trivially_copyable_v<FAircraftControlLawPhysicalCheckpoint>);
static_assert(sizeof(FAircraftControlLawPhysicalCheckpoint)<=16*1024);

bool ValidateAircraftControlLawPhysicalCheckpoint(const FAircraftControlLawPhysicalCheckpoint& Saved,
    const FAircraftPhysicsConfig& Config);
void RestoreAircraftControlLawPhysicalCheckpoint(const FAircraftControlLawPhysicalCheckpoint& Saved,
    FAircraftPhysicsState& State);
