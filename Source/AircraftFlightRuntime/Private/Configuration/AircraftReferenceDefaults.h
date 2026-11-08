// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
struct FAircraftEngineSettings;
struct FFlightConfiguration;
class UAircraftEngineConfig;
/** Construction-only helpers. Mutate exclusively the new object's owned authoring
 * values; no shared defaults or engine/world queries. GT or Unreal async loader only.
 * Authoring allocations/curve edits are permitted here and never called by Chaos. */
namespace AircraftReferenceDefaults
{
    void ConstructF110(FAircraftEngineSettings& Settings);
    void ConstructF16(FFlightConfiguration& Configuration,UAircraftEngineConfig* EngineAsset);
}
