// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Controls/AircraftControlLawEvaluator.h"
#include "Controls/AircraftControlLawAudit.h"

struct FAircraftBuiltInLawState;

/** Bounded native execution host. Allocate once on GT, then exclusively owned by PT.
 * All dispatch bindings are frozen before registration. No host operation allocates.
 * Callers commit the aircraft snapshot only after TryInstallBank succeeds. */
class FAircraftControlLawHost
{
public:
    bool Prepare(const FAircraftControlLawBankSnapshot& Bank, const FAircraftControlLawBindings& Bindings,
        const FAircraftCurveTablePoolPhysics* Tables = nullptr);
    bool TryInstallBank(const FAircraftControlLawBankSnapshot& Candidate, const FAircraftControlLawInput& Input,
        const FAircraftCurveTablePoolPhysics* CandidateTables = nullptr,
        bool bConsumeNextStep=false,const FAircraftControlLawRequest* Request=nullptr,
        const FAircraftControlLawSetpointBank* CandidateSetpoints=nullptr);
    bool SetSetpoints(const FAircraftControlLawSetpointBank& Overrides);
    void CaptureCheckpoint(FAircraftControlLawCheckpoint& Out) const;
    bool RestoreCheckpoint(const FAircraftControlLawCheckpoint& Checkpoint);
    /** Fresh state with the last valid command and current physical feedback as handoff. */
    bool PrepareRecreationHandoff(const FAircraftControlLawCheckpoint& Previous,uint8 PreviousSlot,
        uint8 RequestedSlot=AircraftControlLawLimits::InvalidSlot,uint8 LastRequestedSlot=AircraftControlLawLimits::InvalidSlot);
    bool Step(const FAircraftControlLawInput& Input, const FAircraftControlLawRequest& Request);
    /** Private plugin bridge only; custom evaluator bytes are never exposed. */
    bool TryGetBuiltInState(FAircraftBuiltInLawState& Out) const;
    const FAircraftControlLawOutput& GetCommand() const { return Command; }
    const FAircraftControlLawExecutionStatus& GetStatus() const { return Status; }
    const FAircraftControlLawBankSnapshot& GetBank() const { return Bank; }
#if WITH_DEV_AUTOMATION_TESTS
    const FAircraftControlLawAudit& GetAudit()const{return Audit;}
#endif
private:
#if WITH_DEV_AUTOMATION_TESTS
    FAircraftControlLawAudit Audit;
#endif
    bool ValidateBank(const FAircraftControlLawBankSnapshot& Candidate, const FAircraftControlLawNativeBindings& CandidateBindings) const;
    bool Activate(const FAircraftControlLawBankSnapshot& Candidate, uint8 Slot,
        const FAircraftControlLawInput& Input, EAircraftControlLawActivation Reason, EAircraftControlLawFault& Fault,
        const FAircraftCurveTablePoolPhysics& CandidateTables,
        const FAircraftControlLawSetpointBank* CandidateSetpoints=nullptr);
    bool FallBack(const FAircraftControlLawInput& Input, EAircraftControlLawFault Fault, uint8 FailedSlot);
    FAircraftControlLawSetpoints ResolveSetpoints(const FAircraftControlLawBankSnapshot& Candidate, uint8 Slot,
        const FAircraftControlLawSetpointBank* CandidateSetpoints=nullptr) const;
    bool ValidateSetpoints(const FAircraftControlLawBankSnapshot& Candidate,const FAircraftControlLawSetpointBank& Overrides) const;
    FAircraftControlLawBankSnapshot Bank;
    FAircraftControlLawNativeBindings Bindings;
    FAircraftCurveTablePoolPhysics Tables;
    alignas(AircraftControlLawLimits::StorageAlignment) uint8 State[AircraftControlLawLimits::MaxStateBytes]{};
    alignas(AircraftControlLawLimits::StorageAlignment) uint8 Scratch[AircraftControlLawLimits::MaxStateBytes]{};
    FAircraftControlLawOutput Command;
    FAircraftControlLawExecutionStatus Status;
    FAircraftControlLawSetpointBank Setpoints;
    FAircraftControlLawHandoff RecreationHandoff;bool bHasRecreationHandoff=false;
    double ElapsedSeconds = 0;
    bool bPrepared = false;
    bool bActivationConsumesNextStep=false;
};
