// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"

class USkeletalMeshComponent;

enum class EAircraftDamageTransactionResult : uint8
{
    None, Prepared, Applied, Duplicate, Stale, WrongEpoch, WrongRevision,
    InvalidPacket, Unsupported, ConsumerRejected
};

struct FAircraftDamageReceipt
{
    uint64 Epoch=0, Revision=0, Sequence=0;
    EAircraftDamageTransactionResult Result=EAircraftDamageTransactionResult::None;
};

// Preparation never mutates applied state. A domain/mass consumer must validate and
// commit the entire candidate before producing an Applied receipt.
FAircraftDamageReceipt PrepareAircraftDamage_Internal(const FAircraftDamagePhysicsConfig& Config,
    const FAircraftDamageState& Applied, const FAircraftDamageCommands& Commands,
    uint64 PacketEpoch, uint64 Epoch, uint64 Revision, FAircraftDamageState& Candidate);

// Actor-owned GT ledger, bounded regardless of number of hit reports or missed frames.
struct FAircraftDamageLedger
{
    uint64 Epoch=0, Revision=0, Sequence=0;
    uint64 AcknowledgedSequence=0;
    uint32 Topology=0;
    uint8 Count=0;
    EAircraftDamageTargetType Types[AircraftLimits::MaxDamageTargets]{};
    int32 Ids[AircraftLimits::MaxDamageTargets]{};
    float Requested[AircraftLimits::MaxDamageTargets]{}, Applied[AircraftLimits::MaxDamageTargets]{};
    uint64 OverspeedSequence=0;
    double OverspeedConsumed[AircraftLimits::MaxDamageTargets]{},OverspeedResidual[AircraftLimits::MaxDamageTargets]{};
    bool ReceiveOverspeed(const FAircraftOverspeedDamageRequest& Request);
    bool HasDamage() const;
    bool Bind(const FAircraftDamageSettings& Settings, uint32 NewTopology, uint64 NewEpoch, uint64 NewRevision);
    bool Increment(const bool* Targets, float Amount);
    bool IncrementAtBone(const FAircraftDamageSettings& Settings, FName Bone, float Amount);
    void Publish(FAircraftDamageCommands& Out) const;
    bool Receive(const FAircraftDamageReceipt& Receipt, const FAircraftDamageState& State);
};

bool ValidateAircraftDamageBindings_GameThread(const FAircraftDamageSettings& Settings,
    const USkeletalMeshComponent* Mesh, const TArray<FAircraftWheelSetup>& Wheels, FText& Error);
uint32 AircraftDamageBindingTopology_GameThread(const USkeletalMeshComponent* Mesh,
    const TArray<FAircraftWheelSetup>& Wheels, uint32 ConfigurationTopology);
