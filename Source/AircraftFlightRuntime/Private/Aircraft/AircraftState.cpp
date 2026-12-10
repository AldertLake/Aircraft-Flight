// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aircraft/AircraftComponent.h"
#include "Configuration/AircraftConfigSnapshot.h"
#include "Engine/Engine.h"

namespace
{
FORCEINLINE bool IsDamageMaskBitSet(const FAircraftDamageOutput& Damage, int32 Mask, int32 DomainIndex)
{
    return Damage.bValid && DomainIndex >= 0 && DomainIndex < 32 && (uint32(Mask) & (1u << DomainIndex)) != 0;
}
}

// DEBUG FUNCTIONS ------ //

void UAircraftComponent::PrintError(FString ErrorText)
{
#if WITH_EDITOR
    if (GEngine && bEnableDebugMode)
    {
        const FString FormattedError = FString::Printf(TEXT("Error: %s"), *ErrorText);
        GEngine->AddOnScreenDebugMessage(-1, 3.f, FColor::Red, FormattedError);
    }
#endif
}

// INDEXED, LOOKUP & BITMASK GETTERS ------ //

bool UAircraftComponent::GetEngineInput(int32 EngineIndex, FAircraftEngineInput& OutEngineInput) const
{
    OutEngineInput = FAircraftEngineInput{};
    if (EngineIndex < 0 || EngineIndex >= AircraftInputLimits::MaxEngines)
    {
        return false;
    }
    OutEngineInput = RawAircraftInput.Engines[EngineIndex];
    return true;
}

bool UAircraftComponent::GetResultEngineInput(int32 EngineIndex, FAircraftEngineInput& OutEngineInput) const
{
    OutEngineInput = FAircraftEngineInput{};
    if (EngineIndex < 0 || EngineIndex >= AircraftInputLimits::MaxEngines)
    {
        return false;
    }
    OutEngineInput = AircraftSystemsOutput.ResultInput.Engines[EngineIndex];
    return true;
}

bool UAircraftComponent::GetEngineOutput(int32 EngineIndex, FAircraftEngineOutput& OutEngine) const
{
    OutEngine = FAircraftEngineOutput{};
    if (!AircraftSystemsOutput.Engines.IsValidIndex(EngineIndex))
    {
        return false;
    }
    OutEngine = AircraftSystemsOutput.Engines[EngineIndex];
    return true;
}

bool UAircraftComponent::GetControlSurfaceOutput(int32 SurfaceIndex, FAircraftSurfaceOutput& OutSurface) const
{
    OutSurface = FAircraftSurfaceOutput{};
    if (!AircraftSystemsOutput.Controls.Surfaces.IsValidIndex(SurfaceIndex))
    {
        return false;
    }
    OutSurface = AircraftSystemsOutput.Controls.Surfaces[SurfaceIndex];
    return true;
}

bool UAircraftComponent::FindControlSurfaceOutputById(int32 SurfaceId, FAircraftSurfaceOutput& OutSurface) const
{
    OutSurface = FAircraftSurfaceOutput{};
    for (const FAircraftSurfaceOutput& Surface : AircraftSystemsOutput.Controls.Surfaces)
    {
        if (Surface.SurfaceId == SurfaceId)
        {
            OutSurface = Surface;
            return true;
        }
    }
    return false;
}

bool UAircraftComponent::GetAeroDeviceOutput(int32 DeviceIndex, FAircraftAeroDeviceOutput& OutDevice) const
{
    OutDevice = FAircraftAeroDeviceOutput{};
    if (!AircraftSystemsOutput.AeroDevices.IsValidIndex(DeviceIndex))
    {
        return false;
    }
    OutDevice = AircraftSystemsOutput.AeroDevices[DeviceIndex];
    return true;
}

bool UAircraftComponent::FindAeroDeviceOutputById(int32 DeviceId, FAircraftAeroDeviceOutput& OutDevice) const
{
    OutDevice = FAircraftAeroDeviceOutput{};
    for (const FAircraftAeroDeviceOutput& Device : AircraftSystemsOutput.AeroDevices)
    {
        if (Device.DeviceId == DeviceId)
        {
            OutDevice = Device;
            return true;
        }
    }
    return false;
}

bool UAircraftComponent::GetGearWheelOutput(int32 WheelIndex, FAircraftWheelOutput& OutWheel) const
{
    OutWheel = FAircraftWheelOutput{};
    if (!AircraftSystemsOutput.Gear.Wheels.IsValidIndex(WheelIndex))
    {
        return false;
    }
    OutWheel = AircraftSystemsOutput.Gear.Wheels[WheelIndex];
    return true;
}

bool UAircraftComponent::GetFuelTankMass(int32 TankIndex, float& OutFuelMassKg) const
{
    OutFuelMassKg = 0.0f;
    if (!AircraftSystemsOutput.MassBalance.TankFuelKg.IsValidIndex(TankIndex))
    {
        return false;
    }
    OutFuelMassKg = AircraftSystemsOutput.MassBalance.TankFuelKg[TankIndex];
    return true;
}

int32 UAircraftComponent::GetConfiguredFuelTankCount() const
{
    if (CachedPhysicsConfiguration)
    {
        return int32(CachedPhysicsConfiguration->MassBalance.TanksCount);
    }
    if (FlightConfiguration)
    {
        return FMath::Min<int32>(FlightConfiguration->FlightConfiguration.MassBalance.Tanks.Num(), int32(AircraftLimits::MaxTanks));
    }
    return AircraftSystemsOutput.MassBalance.TankFuelKg.Num();
}

int32 UAircraftComponent::ResolveFuelTransferRouteIndex_GameThread(int32 SourceTankIndex, int32 DestTankIndex) const
{
    if (SourceTankIndex < 0 || SourceTankIndex >= int32(AircraftLimits::MaxTanks) ||
        DestTankIndex < 0 || DestTankIndex >= int32(AircraftLimits::MaxTanks) ||
        SourceTankIndex == DestTankIndex)
    {
        return INDEX_NONE;
    }
    if (CachedPhysicsConfiguration)
    {
        for (uint8 I = 0; I < CachedPhysicsConfiguration->MassBalance.TransfersCount; ++I)
        {
            const auto& Route = CachedPhysicsConfiguration->MassBalance.Transfers[I];
            if (Route.SourceTankIndex == SourceTankIndex && Route.DestinationTankIndex == DestTankIndex)
            {
                return int32(I);
            }
        }
        return INDEX_NONE;
    }
    if (FlightConfiguration)
    {
        const auto& Transfers = FlightConfiguration->FlightConfiguration.MassBalance.Transfers;
        const int32 Limit = FMath::Min<int32>(Transfers.Num(), 32);
        for (int32 I = 0; I < Limit; ++I)
        {
            if (Transfers[I].SourceTankIndex == SourceTankIndex && Transfers[I].DestinationTankIndex == DestTankIndex)
            {
                return I;
            }
        }
    }
    return INDEX_NONE;
}

bool UAircraftComponent::IsTankFeedValveOpen_Internal(const FAircraftFuelInput& Fuel, int32 TankIndex) const
{
    if (TankIndex < 0 || TankIndex >= int32(AircraftLimits::MaxTanks))
    {
        return false;
    }
    const int32 ConfiguredCount = GetConfiguredFuelTankCount();
    if (ConfiguredCount > 0 && TankIndex >= ConfiguredCount)
    {
        return false;
    }
    return (Fuel.TankFeedOpenMask & (1u << TankIndex)) != 0;
}

bool UAircraftComponent::IsTankFeedValveOpen(int32 TankIndex) const
{
    return IsTankFeedValveOpen_Internal(RawAircraftInput.Fuel, TankIndex);
}

bool UAircraftComponent::IsResultTankFeedValveOpen(int32 TankIndex) const
{
    return IsTankFeedValveOpen_Internal(AircraftSystemsOutput.ResultInput.Fuel, TankIndex);
}

bool UAircraftComponent::IsFuelTransferActive(int32 SourceTankIndex, int32 DestTankIndex) const
{
    const int32 RouteIndex = ResolveFuelTransferRouteIndex_GameThread(SourceTankIndex, DestTankIndex);
    return RouteIndex >= 0 && RouteIndex < 32 && (RawAircraftInput.Fuel.FuelTransferEnabledMask & (1u << RouteIndex)) != 0;
}

bool UAircraftComponent::IsResultFuelTransferActive(int32 SourceTankIndex, int32 DestTankIndex) const
{
    const int32 RouteIndex = ResolveFuelTransferRouteIndex_GameThread(SourceTankIndex, DestTankIndex);
    return RouteIndex >= 0 && RouteIndex < 32 && (AircraftSystemsOutput.ResultInput.Fuel.FuelTransferEnabledMask & (1u << RouteIndex)) != 0;
}

bool UAircraftComponent::IsAeroStationSevered(int32 StationIndex) const
{
    return IsDamageMaskBitSet(AircraftSystemsOutput.Damage, AircraftSystemsOutput.Damage.SeveredAeroStationMask, StationIndex);
}

bool UAircraftComponent::IsControlSurfaceLost(int32 SurfaceIndex) const
{
    return IsDamageMaskBitSet(AircraftSystemsOutput.Damage, AircraftSystemsOutput.Damage.LostControlSurfaceMask, SurfaceIndex);
}

bool UAircraftComponent::IsEngineDetached(int32 EngineIndex) const
{
    return IsDamageMaskBitSet(AircraftSystemsOutput.Damage, AircraftSystemsOutput.Damage.DetachedEngineMask, EngineIndex);
}

bool UAircraftComponent::IsFuelTankLost(int32 TankIndex) const
{
    return IsDamageMaskBitSet(AircraftSystemsOutput.Damage, AircraftSystemsOutput.Damage.LostFuelTankMask, TankIndex);
}

bool UAircraftComponent::IsLandingGearLost(int32 WheelIndex) const
{
    return IsDamageMaskBitSet(AircraftSystemsOutput.Damage, AircraftSystemsOutput.Damage.LostLandingGearMask, WheelIndex);
}
