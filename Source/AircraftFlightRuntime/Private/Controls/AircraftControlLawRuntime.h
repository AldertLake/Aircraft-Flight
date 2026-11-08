// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Controls/AircraftControlLaw.h"
#include "Controls/AircraftControlLawHost.h"
#include "Controls/AircraftControlLawRecreation.h"
#include "Controls/AircraftControlLawLifetime.h"
#include "UObject/StrongObjectPtr.h"

class UFixedWingFlightConfig;
class UWorld;
/** GT-only historical presentation. Contains no author roots or dispatch pointers. */
struct FAircraftControlLawRevisionMetadata
{
    FAircraftControlLawBankSnapshot Bank;
    // Exact-revision GT observation/adaptation services, never author UObject references.
    FAircraftCurveTablePoolPhysics Tables;
    TArray<FAircraftControlLawEntryMetadata> Metadata;
    int32 SurfaceIds[AircraftControlLawLimits::MaxSurfaces]{};
};
/** Current immutable publication plus author/binding retention through retirement. */
struct FAircraftPreparedControlLaws : public FAircraftControlLawRevisionMetadata
{
    FAircraftControlLawBindings Bindings;

};
/** Named intent resolved against the current baked schema on GT. */
struct FAircraftControlLawCommandState
{
    uint64 Sequence=0,LayoutFingerprint=0;
    FAircraftControlLawSetpointBank Setpoints;
};
/** GT recreation owner. At most active/failed source revisions are retained for identity.
 * Controller bytes remain native and value-only; metadata/author references stay on GT. */
struct FAircraftControlLawRecreationState
{
    FAircraftControlLawCheckpoint Controller;
    FAircraftControlLawPhysicalCheckpoint Physical;
    uint32 BindingTopology=0;
    TWeakObjectPtr<UWorld> World;
    TArray<TSharedPtr<FAircraftControlLawRevisionMetadata>> Sources;
};
/** GT-owned native host, retained until solver/callback retirement completes.
 * Never inspect Host on GT while physics work can be running. */
struct FAircraftControlLawRuntime
{
    TUniquePtr<FAircraftControlLawHost> Host;
    FAircraftControlLawBindings RegisteredBindings;
    FAircraftControlLawRetirementToken Retirement;
    // Only the immutable registered binding roster owns native evaluator lifetimes.
    // Caches/history never root transient author objects back through their component/world.
    TStrongObjectPtr<UFixedWingFlightConfig> Source;
    TArray<TStrongObjectPtr<UAircraftControlLaw>> Authors;
    uint32 BindingTopology=0;
    TWeakObjectPtr<UWorld> World;
    TArray<TSharedPtr<FAircraftControlLawRevisionMetadata>> Sources;
};
inline bool AircraftControlLawBindingsCompatible(const FAircraftPreparedControlLaws& A,const FAircraftPreparedControlLaws& B)
{
    if(A.Bank.LayoutFingerprint!=B.Bank.LayoutFingerprint || A.Bindings.Count!=B.Bindings.Count)return false;
    for(uint8 I=0;I<A.Bindings.Count;++I)
    {
        const auto& X=A.Bank.Entries[I].Permissions;const auto& Y=B.Bank.Entries[I].Permissions;
        if(A.Bindings.Entries[I].Evaluator!=B.Bindings.Entries[I].Evaluator ||
            !AircraftControlLawDescriptorsMatch(A.Bindings.Entries[I].Descriptor,B.Bindings.Entries[I].Descriptor) ||
            X.Mode!=Y.Mode || X.ThrottleMask!=Y.ThrottleMask || X.ThrustVectorMask!=Y.ThrustVectorMask ||
            X.bFlaps!=Y.bFlaps || X.bAirbrake!=Y.bAirbrake ||
            X.ScalarCount!=Y.ScalarCount || X.SwitchCount!=Y.SwitchCount || X.TelemetryCount!=Y.TelemetryCount)return false;
    }
    return true;
}
