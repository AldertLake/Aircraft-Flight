// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Controls/AircraftControlIOTypes.h"
#include "Propulsion/AircraftPropulsionIOTypes.h"
#include "LandingGear/AircraftGearIOTypes.h"
#include "MassBalance/AircraftMassBalanceIOTypes.h"
#include "AircraftInputTypes.generated.h"

namespace AircraftEngineSelection
{
    /** Setter-only selector: expand over installed engines on the authoritative game thread. INDEX_NONE stays invalid. */
    inline constexpr int32 AllEngines = -2;
}

namespace AircraftInputLimits
{
    inline constexpr uint8 MaxEngines = 8;
}

/** Complete value-owned aircraft pilot input snapshot shared by GT and PT. */
USTRUCT(BlueprintType)
struct FAircraftInput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadWrite, Category = "Aircraft Input")
    FAircraftFlightInput Flight;

    /** Fixed native slots in authored engine order; no dynamic PT storage. */
    UPROPERTY()
    FAircraftEngineInput Engines[AircraftInputLimits::MaxEngines];

    UPROPERTY(BlueprintReadWrite, Category = "Aircraft Input")
    FAircraftGearInput Gear;

    UPROPERTY(BlueprintReadWrite, Category = "Aircraft Input")
    FAircraftFuelInput Fuel;

    bool NetSerialize(FArchive& Ar, UPackageMap* Map, bool& bOutSuccess)
    {
        bOutSuccess = false;

        // Bit-exact lossless sparse encoding: only non-default analog fields and trim
        // records consume wire bytes, keeping idle/jet inputs compact without quantization.
        uint16 ScalarMask = 0;
        if (Ar.IsSaving())
        {
            if (Flight.Pitch != 0.f) ScalarMask |= 1u << 0;
            if (Flight.Roll != 0.f) ScalarMask |= 1u << 1;
            if (Flight.Yaw != 0.f) ScalarMask |= 1u << 2;
            if (Flight.Flaps != 0.f) ScalarMask |= 1u << 3;
            if (Flight.AirBrake != 0.f) ScalarMask |= 1u << 4;
            if (!Flight.Trim.IsDefault()) ScalarMask |= 1u << 5;
            if (Gear.Steering != 0.f) ScalarMask |= 1u << 6;
            if (Gear.LeftBrake != 0.f) ScalarMask |= 1u << 7;
            if (Gear.RightBrake != 0.f) ScalarMask |= 1u << 8;
            if (Fuel.TankFeedOpenMask != 0xFFFFu) ScalarMask |= 1u << 9;
            if (Fuel.FuelTransferEnabledMask != 0u) ScalarMask |= 1u << 10;
            if (Gear.bParkingBrake) ScalarMask |= 1u << 11;
            if (Gear.bGearRetracted) ScalarMask |= 1u << 12;
            if (Fuel.bCrossfeedOpen) ScalarMask |= 1u << 13;
            if (Fuel.bFuelDumping) ScalarMask |= 1u << 14;
        }
        Ar.SerializeBits(&ScalarMask, 15);

        auto SerializeFloatOrDefault = [&](uint16 Bit, float& Value, float DefaultValue)
        {
            if ((ScalarMask & Bit) != 0) Ar << Value;
            else if (Ar.IsLoading()) Value = DefaultValue;
        };
        SerializeFloatOrDefault(1u << 0, Flight.Pitch, 0.f);
        SerializeFloatOrDefault(1u << 1, Flight.Roll, 0.f);
        SerializeFloatOrDefault(1u << 2, Flight.Yaw, 0.f);
        SerializeFloatOrDefault(1u << 3, Flight.Flaps, 0.f);
        SerializeFloatOrDefault(1u << 4, Flight.AirBrake, 0.f);
#if WITH_DEV_AUTOMATION_TESTS
        if (Ar.IsLoading())
        {
            Flight.RequestedControlLaw = EAircraftControlLaw::SimpleRateDemand;
            Flight.bControlLawRequestPresent = false;
        }
#endif
        if ((ScalarMask & (1u << 5)) != 0) Flight.Trim.Serialize(Ar);
        else if (Ar.IsLoading()) Flight.Trim = FAircraftTrimInput{};

        SerializeFloatOrDefault(1u << 6, Gear.Steering, 0.f);
        SerializeFloatOrDefault(1u << 7, Gear.LeftBrake, 0.f);
        SerializeFloatOrDefault(1u << 8, Gear.RightBrake, 0.f);

        if ((ScalarMask & (1u << 9)) != 0) Ar << Fuel.TankFeedOpenMask;
        else if (Ar.IsLoading()) Fuel.TankFeedOpenMask = 0xFFFFu;

        if ((ScalarMask & (1u << 10)) != 0) Ar << Fuel.FuelTransferEnabledMask;
        else if (Ar.IsLoading()) Fuel.FuelTransferEnabledMask = 0u;

        if (Ar.IsLoading())
        {
            Gear.bParkingBrake = (ScalarMask & (1u << 11)) != 0;
            Gear.bGearRetracted = (ScalarMask & (1u << 12)) != 0;
            Fuel.bCrossfeedOpen = (ScalarMask & (1u << 13)) != 0;
            Fuel.bFuelDumping = (ScalarMask & (1u << 14)) != 0;
        }

        uint8 NonDefaultEngineMask = 0;
        if (Ar.IsSaving())
        {
            for (uint8 I = 0; I < AircraftInputLimits::MaxEngines; ++I)
            {
                if (!Engines[I].IsDefault())
                {
                    NonDefaultEngineMask |= uint8(1u << I);
                }
            }
        }
        Ar.SerializeBits(&NonDefaultEngineMask, 8);

        for (uint8 I = 0; I < AircraftInputLimits::MaxEngines; ++I)
        {
            auto& E = Engines[I];
            if ((NonDefaultEngineMask & (1u << I)) != 0)
            {
                uint16 EngineMask = 0;
                if (Ar.IsSaving())
                {
                    if (E.Throttle != 0.f) EngineMask |= 1u << 0;
                    if (E.Mixture != 1.f) EngineMask |= 1u << 1;
                    if (E.PropellerRPM != 1.f) EngineMask |= 1u << 2;
                    if (E.PropellerPitch != 0.f) EngineMask |= 1u << 3;
                    if (E.ThrustVectorPitch != 0.f) EngineMask |= 1u << 4;
                    if (E.ThrustVectorYaw != 0.f) EngineMask |= 1u << 5;
                    if (E.AugmentationFraction != 0.f) EngineMask |= 1u << 6;
                    if (E.bStarter) EngineMask |= 1u << 7;
                    if (E.bIgnition) EngineMask |= 1u << 8;
                    if (E.bCutoff) EngineMask |= 1u << 9;
                    if (E.bFeather) EngineMask |= 1u << 10;
                }
                Ar.SerializeBits(&EngineMask, 11);

                auto SerializeEngineFloat = [&](uint16 Bit, float& Value, float DefaultValue)
                {
                    if ((EngineMask & Bit) != 0) Ar << Value;
                    else if (Ar.IsLoading()) Value = DefaultValue;
                };
                SerializeEngineFloat(1u << 0, E.Throttle, 0.f);
                SerializeEngineFloat(1u << 1, E.Mixture, 1.f);
                SerializeEngineFloat(1u << 2, E.PropellerRPM, 1.f);
                SerializeEngineFloat(1u << 3, E.PropellerPitch, 0.f);
                SerializeEngineFloat(1u << 4, E.ThrustVectorPitch, 0.f);
                SerializeEngineFloat(1u << 5, E.ThrustVectorYaw, 0.f);
                SerializeEngineFloat(1u << 6, E.AugmentationFraction, 0.f);

                if (Ar.IsLoading())
                {
                    E.bStarter = (EngineMask & (1u << 7)) != 0;
                    E.bIgnition = (EngineMask & (1u << 8)) != 0;
                    E.bCutoff = (EngineMask & (1u << 9)) != 0;
                    E.bFeather = (EngineMask & (1u << 10)) != 0;
                }
            }
            else if (Ar.IsLoading())
            {
                E = FAircraftEngineInput{};
            }
        }

        bOutSuccess = !Ar.IsError();
        return bOutSuccess;
    }
};

template<>
struct TStructOpsTypeTraits<FAircraftInput> : TStructOpsTypeTraitsBase2<FAircraftInput>
{
    enum { WithNetSerializer = true };
};
