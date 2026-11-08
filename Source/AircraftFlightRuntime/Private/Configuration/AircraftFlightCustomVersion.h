// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"

struct FAircraftFlightCustomVersion
{
    static const FGuid GUID;
    enum Type : int32 { BeforeCustomVersion=0, TimedGusts=1, NativeControlLaws=2, IndependentPilotTrimTravel=3, NestedControlLawAuthoring=4, LatestVersion=NestedControlLawAuthoring };
};
