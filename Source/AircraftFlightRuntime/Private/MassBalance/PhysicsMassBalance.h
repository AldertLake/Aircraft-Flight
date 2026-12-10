// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Simulation/AircraftPhysicsTypes.h"
#include "Chaos/ParticleHandle.h"

/** Finite, numerically resolved SPD check in normalized units; never alters the tensor. */
bool IsAircraftInertiaTensorSPD_Internal(const FVector& Diagonal, const FVector& OffDiagonal);

bool BuildDryCorePartition_Internal(FAircraftMassBalancePhysicsConfig& Mass,
    const FAircraftDamagePhysicsConfig& Damage, FString& OutError);

/** Initial held switch snapshot from authored routes; feed valves default open. */
FAircraftFuelInput MakeInitialFuelCommandInput_Internal(const FAircraftMassBalancePhysicsConfig& Config);

void InitializeMassBalance_Internal(const FAircraftMassBalancePhysicsConfig& Config,
    FAircraftPhysicsState& State);

void AllocateFuel_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftFuelInput& Input,
    const FAircraftFuelDemand& Demand, const FAircraftDamageState& Damage,
    FAircraftFuelState& State, FAircraftFuelAllocation& OutAllocation);

void CommitFuel_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftFuelInput& Input,
    const FAircraftFuelAllocation& Allocation, const float* ActualFuelFlowKgPerSecond,
    const FAircraftDamageState& Damage, FAircraftFuelState& State,FAircraftFuelSearchDiagnostics* Diagnostics=nullptr);

void SynchronizeFuelDamage_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Damage, FAircraftFuelState& State);

bool ComputeMassProperties_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Damage, const FAircraftFuelState& Fuel,
    FAircraftMassProperties& OutMass);

bool ApplyMassProperties_Internal(Chaos::FPBDRigidParticleHandle& Particle,
    const FAircraftPhysicsConfig& Config, const FAircraftMassProperties& NewMass,
    FAircraftMassApplicationState& State, bool bImmediate, float DeltaTimeSeconds);

double TotalFuelMass_Internal(const FAircraftMassBalancePhysicsConfig& Config,
    const FAircraftFuelState& State);

// Validated, ordered exactly-once inventory transactions. Null particle is for pure-domain tests.
bool ApplyFuelCommands_Internal(const FAircraftPhysicsConfig& Config,const FAircraftDamageState& Damage,
    const FAircraftFuelCommands& Commands,uint64 PacketEpoch,uint64 Epoch,
    FAircraftFuelState& Fuel,FAircraftMassApplicationState& Mass,Chaos::FPBDRigidParticleHandle* Particle);
