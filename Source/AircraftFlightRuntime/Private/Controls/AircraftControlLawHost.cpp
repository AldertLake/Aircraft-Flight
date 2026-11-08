// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftControlLawHost.h"
#include "Controls/AircraftBuiltInControlLaw.h"

namespace
{
uint32 MaskForCount(uint8 Count) { return Count >= 32 ? MAX_uint32 : ((uint32(1) << Count) - 1); }
bool PermissionsMatch(const FAircraftControlLawPermissions& A, const FAircraftControlLawPermissions& B)
{
    return A.Mode == B.Mode && A.ThrottleMask == B.ThrottleMask && A.ThrustVectorMask == B.ThrustVectorMask &&
        A.bFlaps == B.bFlaps && A.bAirbrake == B.bAirbrake && A.ScalarCount == B.ScalarCount &&
        A.SwitchCount == B.SwitchCount && A.TelemetryCount == B.TelemetryCount;
}
}

bool FAircraftControlLawHost::ValidateBank(const FAircraftControlLawBankSnapshot& C,
    const FAircraftControlLawNativeBindings& B) const
{
    if (C.Revision == 0 || C.Count == 0 || C.Count > AircraftControlLawLimits::MaxEntries || B.Count != C.Count ||
        C.DefaultSlot >= C.Count || C.FallbackSlot >= C.Count || C.SurfaceCount > AircraftControlLawLimits::MaxSurfaces ||
        C.EngineCount > AircraftControlLawLimits::MaxEngines) return false;
    for (uint8 I = 0; I < C.Count; ++I)
    {
        const auto& E = C.Entries[I]; const auto& P = E.Permissions;
        if (!B.Entries[I].Evaluator || !ValidateAircraftControlLawDescriptor(E.Descriptor) ||
            !AircraftControlLawDescriptorsMatch(E.Descriptor, B.Entries[I].Descriptor) ||
            !FMath::IsFinite(E.PeriodSeconds) || E.PeriodSeconds < 0 ||
            uint8(P.Mode) > uint8(EAircraftControlLawCommandMode::SurfaceTargets) ||
            P.ScalarCount > 32 || P.SwitchCount > 32 || P.TelemetryCount > 32 ||
            ((P.ThrottleMask | P.ThrustVectorMask) & ~MaskForCount(C.EngineCount)) ||
            (E.Defaults.Switches & ~MaskForCount(P.SwitchCount))) return false;
        for (uint8 J = 0; J < P.ScalarCount; ++J) if (!FMath::IsFinite(E.Defaults.Scalars[J])) return false;
    }
    return true;
}

bool FAircraftControlLawHost::Prepare(const FAircraftControlLawBankSnapshot& C, const FAircraftControlLawBindings& B,
    const FAircraftCurveTablePoolPhysics* SourceTables)
{
    // GT-only one-shot bootstrap: copy borrowed dispatch, never shared ownership to PT.
    check(IsInGameThread());
    if (bPrepared || B.Count > AircraftControlLawLimits::MaxEntries) return false;
    FAircraftControlLawNativeBindings Native; Native.Count = B.Count;
    for (uint8 I = 0; I < B.Count; ++I)
    {
        if (B.Entries[I].Lifetime && B.Entries[I].Lifetime.Get() != B.Entries[I].Evaluator) return false;
        Native.Entries[I] = B.Entries[I].Native();
    }
    if (!ValidateBank(C, Native) || (SourceTables && !ValidateAircraftCurveTablePool(*SourceTables))) return false;
    if (SourceTables) Tables = *SourceTables;
    Bank = C; Bindings = Native; bPrepared = true;
    return true;
}

bool FAircraftControlLawHost::Activate(const FAircraftControlLawBankSnapshot& C, uint8 Slot,
    const FAircraftControlLawInput& Input, EAircraftControlLawActivation Reason, EAircraftControlLawFault& Fault,
    const FAircraftCurveTablePoolPhysics& CandidateTables,const FAircraftControlLawSetpointBank* CandidateSetpoints)
{
    Fault = EAircraftControlLawFault::None;
    if (Slot >= C.Count) { Fault = EAircraftControlLawFault::InvalidRequest; return false; }
    const auto& E = C.Entries[Slot];
    const auto* Evaluator = Bindings.Entries[Slot].Evaluator;
    FMemory::Memzero(Scratch, E.Descriptor.StateBytes);
    FAircraftControlLawConfigView Config{E.Configuration.Bytes, E.Descriptor.ConfigurationBytes, {&CandidateTables}};
    FAircraftControlLawStateView CandidateState{Scratch, E.Descriptor.StateBytes};
    EAircraftControlLawResult InitializeResult;
#if WITH_DEV_AUTOMATION_TESTS
    const uint64 InitializeAllocations=Audit.Initialize.AllocationCalls, InitializeFrees=Audit.Initialize.FreeCalls;
#endif
    {
#if WITH_DEV_AUTOMATION_TESTS
        FAircraftControlLawAuditScope Scope(Audit.Initialize);
#endif
        InitializeResult=Evaluator->Initialize(Config,CandidateState);
    }
#if WITH_DEV_AUTOMATION_TESTS
    if(IsAircraftControlLawAllocationAuditInstalled() && (Audit.Initialize.AllocationCalls!=InitializeAllocations || Audit.Initialize.FreeCalls!=InitializeFrees))
    {Fault=EAircraftControlLawFault::AllocationViolation;return false;}
#endif
    if (InitializeResult != EAircraftControlLawResult::Success)
    { Fault = EAircraftControlLawFault::InitializationFailed; return false; }
    FAircraftControlLawHandoff Handoff;
    const bool bRecreation=!Status.bHasValidCommand && bHasRecreationHandoff;
    if(bRecreation)Handoff=RecreationHandoff;
    else {Handoff.PreviousSlot=Status.ActiveSlot;Handoff.bHasPreviousCommand=Status.bHasValidCommand;Handoff.PreviousCommand=Command;}
    Handoff.Reason=bRecreation && Reason!=EAircraftControlLawActivation::Fallback?EAircraftControlLawActivation::Recreation:Reason;
    FAircraftControlLawOutput CandidateCommand;
    CandidateCommand.Mode = E.Permissions.Mode;
    FAircraftControlLawInput ActivationInput = Input;
    ActivationInput.ConfigurationRevision = C.Revision;
    ActivationInput.Setpoints = ResolveSetpoints(C, Slot,CandidateSetpoints);
    EAircraftControlLawResult ActivationResult;
#if WITH_DEV_AUTOMATION_TESTS
    const uint64 ActivateAllocations=Audit.Activate.AllocationCalls, ActivateFrees=Audit.Activate.FreeCalls;
#endif
    {
#if WITH_DEV_AUTOMATION_TESTS
        FAircraftControlLawAuditScope Scope(Audit.Activate);
#endif
        ActivationResult=Evaluator->Activate(Config,CandidateState,ActivationInput,Handoff,CandidateCommand);
    }
#if WITH_DEV_AUTOMATION_TESTS
    if(IsAircraftControlLawAllocationAuditInstalled() && (Audit.Activate.AllocationCalls!=ActivateAllocations || Audit.Activate.FreeCalls!=ActivateFrees))
    {Fault=EAircraftControlLawFault::AllocationViolation;return false;}
#endif
    if (ActivationResult != EAircraftControlLawResult::Success)
    { Fault = EAircraftControlLawFault::ActivationFailed; return false; }
    if (!ValidateAircraftControlLawOutput(CandidateCommand, E.Permissions, C.SurfaceCount, C.EngineCount))
    { Fault = EAircraftControlLawFault::InvalidOutput; return false; }
    FMemory::Memcpy(State, Scratch, E.Descriptor.StateBytes);
    Command = CandidateCommand;
    Status.ActiveSlot = Slot; Status.AppliedRevision = C.Revision;
    Status.LastActivation = Handoff.Reason; Status.bHasValidCommand = true;bHasRecreationHandoff=false;
    Status.CommandAgeSeconds = 0; Status.bScheduleLimited = false;
    ++Status.TransitionSequence; ++Status.EvaluationCount; ElapsedSeconds = 0;
    return true;
}

bool FAircraftControlLawHost::TryInstallBank(const FAircraftControlLawBankSnapshot& C, const FAircraftControlLawInput& Input,
    const FAircraftCurveTablePoolPhysics* SourceTables,bool bConsumeNextStep,const FAircraftControlLawRequest* Request,
    const FAircraftControlLawSetpointBank* CandidateSetpoints)
{
    const auto& CandidateTables = SourceTables ? *SourceTables : Tables;
    if (!bPrepared || !ValidateAircraftCurveTablePool(CandidateTables) || C.Revision <= Bank.Revision || !ValidateBank(C, Bindings) ||
        C.LayoutFingerprint != Bank.LayoutFingerprint || C.SurfaceCount != Bank.SurfaceCount || C.EngineCount != Bank.EngineCount)
    { Status.LastRejection = EAircraftControlLawFault::IncompatibleConfiguration; return false; }
    for (uint8 I = 0; I < C.Count; ++I)
    {
        if (!PermissionsMatch(C.Entries[I].Permissions, Bank.Entries[I].Permissions))
        { Status.LastRejection = EAircraftControlLawFault::IncompatibleConfiguration; return false; }
    }
    if(CandidateSetpoints && !ValidateSetpoints(C,*CandidateSetpoints))
    {Status.LastRejection=EAircraftControlLawFault::InvalidRequest;return false;}
    // A latched fallback stays selected through edits; a parameter update is not pilot recovery.
    uint8 Slot = Status.bFaultLatched ? Status.ActiveSlot :
        (Status.RequestedSlot == AircraftControlLawLimits::InvalidSlot ? C.DefaultSlot : Status.RequestedSlot);
    if(Request && Request->Sequence>Status.LastRequestSequence &&
        Request->Slot!=AircraftControlLawLimits::InvalidSlot && Request->Slot>=C.Count)
    {Status.LastRejection=EAircraftControlLawFault::InvalidRequest;return false;}
    const bool bNewRequest=Request && Request->Sequence>Status.LastRequestSequence &&
        (Request->Slot==AircraftControlLawLimits::InvalidSlot || Request->Slot<C.Count);
    if(bNewRequest)Slot=Request->Slot==AircraftControlLawLimits::InvalidSlot?C.DefaultSlot:Request->Slot;
    if (Status.bHasValidCommand)
    {
        EAircraftControlLawFault Fault;
        if (!Activate(C, Slot, Input, EAircraftControlLawActivation::ConfigurationChanged, Fault, CandidateTables,CandidateSetpoints))
        { Status.LastRejection = Fault; return false; }
    }
    bActivationConsumesNextStep=bConsumeNextStep && Status.bHasValidCommand;
    if(bNewRequest)
    {
        Status.LastRequestSequence=Request->Sequence;Status.RequestedSlot=Request->Slot;Status.LastRequestedSlot=Request->Slot;
        Status.bFaultLatched=false;Status.Fault=EAircraftControlLawFault::None;
        Status.FailedSlot=AircraftControlLawLimits::InvalidSlot;Status.FailedRevision=0;
    }
    if(CandidateSetpoints)Setpoints=*CandidateSetpoints;
    if (SourceTables) Tables = CandidateTables;
    Bank = C; Status.LastRejection = EAircraftControlLawFault::None;
    return true;
}

bool FAircraftControlLawHost::FallBack(const FAircraftControlLawInput& Input, EAircraftControlLawFault Fault, uint8 FailedSlot)
{
    Status.Fault = Fault; Status.FailedSlot = FailedSlot; Status.FailedRevision=Bank.Revision; Status.bFaultLatched = true;
    EAircraftControlLawFault FallbackFault;
    // A failed running fallback is terminal: never recursively reactivate it.
    if ((Status.bHasValidCommand && Status.ActiveSlot == Bank.FallbackSlot) ||
        !Activate(Bank, Bank.FallbackSlot, Input, EAircraftControlLawActivation::Fallback, FallbackFault, Tables))
    {
        Status.Fault = EAircraftControlLawFault::FallbackFailed;
        Status.bHasValidCommand = false;
        return false;
    }
    return true;
}

bool FAircraftControlLawHost::Step(const FAircraftControlLawInput& Input, const FAircraftControlLawRequest& Request)
{
    if (!bPrepared) return false;
    if (!FMath::IsFinite(Input.DeltaSeconds) || Input.DeltaSeconds <= 0 || !FMath::IsFinite(Input.SimulationTimeSeconds) ||
        Input.SurfaceCount != Bank.SurfaceCount || Input.EngineCount != Bank.EngineCount)
    { Status.LastRejection = EAircraftControlLawFault::InvalidTime; return false; }
    if (!Status.bHasValidCommand && Status.bFaultLatched && !bHasRecreationHandoff) return false;
    if(bActivationConsumesNextStep){bActivationConsumesNextStep=false;return true;}
    Status.bScheduleLimited = false;
    if (Request.Sequence > Status.LastRequestSequence)
    {
        Status.LastRequestSequence = Request.Sequence;Status.LastRequestedSlot=Request.Slot;
        const uint8 Requested = Request.Slot == AircraftControlLawLimits::InvalidSlot ? Bank.DefaultSlot : Request.Slot;
        if (Requested >= Bank.Count) Status.LastRejection = EAircraftControlLawFault::InvalidRequest;
        else if (Requested == Status.ActiveSlot && !Status.bFaultLatched)
        { Status.RequestedSlot = Request.Slot; Status.LastRejection = EAircraftControlLawFault::None; }
        else
        {
            EAircraftControlLawFault Fault;
            if (Activate(Bank, Requested, Input, EAircraftControlLawActivation::Requested, Fault, Tables))
            {
                Status.RequestedSlot = Request.Slot; Status.Fault = Status.LastRejection = EAircraftControlLawFault::None;
                Status.FailedSlot = AircraftControlLawLimits::InvalidSlot; Status.FailedRevision=0; Status.bFaultLatched = false;
                return true;
            }
            Status.LastRejection = Fault;
            // Rejected transitions retain the old law; initial activation must still produce a command.
            if (!Status.bHasValidCommand) return FallBack(Input, Fault, Requested);
        }
    }
    if (!Status.bHasValidCommand)
    {
        EAircraftControlLawFault Fault;
        const uint8 Slot=Status.bFaultLatched?Bank.FallbackSlot:
            (Status.RequestedSlot==AircraftControlLawLimits::InvalidSlot?Bank.DefaultSlot:Status.RequestedSlot);
        if (Activate(Bank, Slot, Input, EAircraftControlLawActivation::Initial, Fault, Tables)) return true;
        if(Status.bFaultLatched && Slot==Bank.FallbackSlot)
        {Status.Fault=EAircraftControlLawFault::FallbackFailed;bHasRecreationHandoff=false;return false;}
        return FallBack(Input, Fault, Slot);
    }
    const auto& E = Bank.Entries[Status.ActiveSlot];
    ElapsedSeconds += Input.DeltaSeconds;
    Status.CommandAgeSeconds += Input.DeltaSeconds;
    const double Period = E.PeriodSeconds == 0 ? Input.DeltaSeconds :
        FMath::Max(E.PeriodSeconds, Input.DeltaSeconds / AircraftControlLawLimits::MaxTicksPerStep);
    Status.bScheduleLimited = E.PeriodSeconds > 0 && Period > E.PeriodSeconds;
    // Count from the complete interval. Repeated subtraction can round the final
    // interval below Period and incorrectly skip the sixteenth scheduled sample.
    const uint32 DueTicks = uint32(FMath::Min(FMath::FloorToDouble(ElapsedSeconds / Period),
        double(AircraftControlLawLimits::MaxTicksPerStep)));
    for (uint32 Tick = 0; Tick < DueTicks; ++Tick)
    {
        FAircraftControlLawInput Sample = Input;
        Sample.DeltaSeconds = Period;
        Sample.ConfigurationRevision = Bank.Revision;
        Sample.Setpoints = ResolveSetpoints(Bank, Status.ActiveSlot);
        FAircraftControlLawOutput Candidate;
        Candidate.Mode = E.Permissions.Mode;
        FMemory::Memcpy(Scratch, State, E.Descriptor.StateBytes);
        EAircraftControlLawResult Result;
#if WITH_DEV_AUTOMATION_TESTS
        const uint64 EvaluateAllocations=Audit.Evaluate.AllocationCalls,EvaluateFrees=Audit.Evaluate.FreeCalls;
#endif
        {
#if WITH_DEV_AUTOMATION_TESTS
            FAircraftControlLawAuditScope Scope(Audit.Evaluate);
#endif
            Result=Bindings.Entries[Status.ActiveSlot].Evaluator->Evaluate(
                {E.Configuration.Bytes,E.Descriptor.ConfigurationBytes,{&Tables}},{Scratch,E.Descriptor.StateBytes},Sample,Candidate);
        }
#if WITH_DEV_AUTOMATION_TESTS
        if(IsAircraftControlLawAllocationAuditInstalled() && (Audit.Evaluate.AllocationCalls!=EvaluateAllocations || Audit.Evaluate.FreeCalls!=EvaluateFrees))
            return FallBack(Input,EAircraftControlLawFault::AllocationViolation,Status.ActiveSlot);
#endif
        if (Result != EAircraftControlLawResult::Success)
            return FallBack(Input, EAircraftControlLawFault::EvaluationFailed, Status.ActiveSlot);
        if (!ValidateAircraftControlLawOutput(Candidate, E.Permissions, Bank.SurfaceCount, Bank.EngineCount))
            return FallBack(Input, EAircraftControlLawFault::InvalidOutput, Status.ActiveSlot);
        FMemory::Memcpy(State, Scratch, E.Descriptor.StateBytes); Command = Candidate;
        Status.CommandAgeSeconds = 0; ++Status.EvaluationCount;
    }
    // Product roundoff may leave a negative zero-size remainder; never a time debt.
    ElapsedSeconds = FMath::Max(0.0, ElapsedSeconds - DueTicks * Period);
    return true;
}

bool FAircraftControlLawHost::ValidateSetpoints(const FAircraftControlLawBankSnapshot& Candidate,const FAircraftControlLawSetpointBank& Overrides) const
{
    for (uint8 I = 0; I < AircraftControlLawLimits::MaxEntries; ++I)
    {
        const auto& O = Overrides.Entries[I];
        const uint8 Scalars = I < Candidate.Count ? Candidate.Entries[I].Permissions.ScalarCount : 0;
        const uint8 Switches = I < Candidate.Count ? Candidate.Entries[I].Permissions.SwitchCount : 0;
        if ((O.ScalarMask & ~MaskForCount(Scalars)) || (O.SwitchMask & ~MaskForCount(Switches))) return false;
        for (uint8 J = 0; J < Scalars; ++J)
            if ((O.ScalarMask & (1u << J)) && !FMath::IsFinite(O.Values.Scalars[J])) return false;
    }
    return true;
}

bool FAircraftControlLawHost::SetSetpoints(const FAircraftControlLawSetpointBank& Overrides)
{
    if(!bPrepared || !ValidateSetpoints(Bank,Overrides))return false;
    Setpoints=Overrides;return true;
}

FAircraftControlLawSetpoints FAircraftControlLawHost::ResolveSetpoints(const FAircraftControlLawBankSnapshot& C, uint8 Slot,
    const FAircraftControlLawSetpointBank* CandidateSetpoints) const
{
    auto Result = C.Entries[Slot].Defaults;
    const auto& O = (CandidateSetpoints?*CandidateSetpoints:Setpoints).Entries[Slot];
    for (uint8 I = 0; I < C.Entries[Slot].Permissions.ScalarCount; ++I)
        if (O.ScalarMask & (1u << I)) Result.Scalars[I] = O.Values.Scalars[I];
    Result.Switches = (Result.Switches & ~O.SwitchMask) | (O.Values.Switches & O.SwitchMask);
    return Result;
}

void FAircraftControlLawHost::CaptureCheckpoint(FAircraftControlLawCheckpoint& Out) const
{
    Out = {};
    if (!bPrepared || !Status.bHasValidCommand || Status.ActiveSlot >= Bank.Count) return;
    Out.LayoutFingerprint = Bank.LayoutFingerprint; Out.Entry = Bank.Entries[Status.ActiveSlot];
    Out.Tables = Tables;
    Out.Status = Status; Out.Command = Command; Out.ElapsedSeconds = ElapsedSeconds;
    FMemory::Memcpy(Out.State, State, Out.Entry.Descriptor.StateBytes);
    Out.bValid = true;
}

bool FAircraftControlLawHost::RestoreCheckpoint(const FAircraftControlLawCheckpoint& C)
{
    if (!bPrepared || Status.bHasValidCommand || !C.bValid || !C.Status.bHasValidCommand ||
        C.Status.ActiveSlot >= Bank.Count || C.LayoutFingerprint != Bank.LayoutFingerprint ||
        !AircraftCurveTablePoolsMatch(Tables, C.Tables) ||
        (C.Status.RequestedSlot != AircraftControlLawLimits::InvalidSlot && C.Status.RequestedSlot >= Bank.Count) ||
        !FMath::IsFinite(C.ElapsedSeconds) || C.ElapsedSeconds < 0 ||
        !FMath::IsFinite(C.Status.CommandAgeSeconds) || C.Status.CommandAgeSeconds < 0) return false;
    const auto& E = Bank.Entries[C.Status.ActiveSlot];
    if (!AircraftControlLawDescriptorsMatch(E.Descriptor, C.Entry.Descriptor) ||
        !PermissionsMatch(E.Permissions, C.Entry.Permissions) || E.PeriodSeconds != C.Entry.PeriodSeconds ||
        E.ContentFingerprint != C.Entry.ContentFingerprint || E.Defaults.Switches != C.Entry.Defaults.Switches ||
        FMemory::Memcmp(E.Defaults.Scalars, C.Entry.Defaults.Scalars, sizeof(E.Defaults.Scalars)) != 0 ||
        FMemory::Memcmp(E.Configuration.Bytes, C.Entry.Configuration.Bytes, E.Descriptor.ConfigurationBytes) != 0 ||
        !ValidateAircraftControlLawOutput(C.Command, E.Permissions, Bank.SurfaceCount, Bank.EngineCount)) return false;
    FMemory::Memcpy(State, C.State, E.Descriptor.StateBytes);
    Command = C.Command; Status = C.Status; ElapsedSeconds = C.ElapsedSeconds;
    Status.AppliedRevision = Bank.Revision; Status.LastActivation = EAircraftControlLawActivation::Recreation;
    return true;
}

bool FAircraftControlLawHost::PrepareRecreationHandoff(const FAircraftControlLawCheckpoint& Previous,uint8 PreviousSlot,
    uint8 RequestedSlot,uint8 LastRequestedSlot)
{
    if(!bPrepared || Status.bHasValidCommand || !Previous.bValid || !Previous.Status.bHasValidCommand ||
        (PreviousSlot!=AircraftControlLawLimits::InvalidSlot && PreviousSlot>=Bank.Count) ||
        (RequestedSlot!=AircraftControlLawLimits::InvalidSlot && RequestedSlot>=Bank.Count) ||
        (LastRequestedSlot!=AircraftControlLawLimits::InvalidSlot && LastRequestedSlot>=Bank.Count) ||
        !ValidateAircraftControlLawOutput(Previous.Command,Previous.Entry.Permissions,Bank.SurfaceCount,Bank.EngineCount))return false;
    RecreationHandoff={};RecreationHandoff.PreviousSlot=PreviousSlot;
    RecreationHandoff.bHasPreviousCommand=true;RecreationHandoff.PreviousCommand=Previous.Command;
    // Host acknowledgement/fault history is separate from provider state bytes. A held
    // pre-recreation request must never be reinterpreted as explicit fault recovery.
    Status.LastRequestSequence=Previous.Status.LastRequestSequence;Status.RequestedSlot=RequestedSlot;Status.LastRequestedSlot=LastRequestedSlot;
    Status.TransitionSequence=Previous.Status.TransitionSequence;Status.EvaluationCount=Previous.Status.EvaluationCount;
    Status.bFaultLatched=Previous.Status.bFaultLatched;Status.Fault=Previous.Status.Fault;
    Status.FailedSlot=Previous.Status.FailedSlot;Status.FailedRevision=Previous.Status.FailedRevision;
    Status.LastRejection=Previous.Status.LastRejection;
    bHasRecreationHandoff=true;return true;
}

bool FAircraftControlLawHost::TryGetBuiltInState(FAircraftBuiltInLawState& Out) const
{
    if(!bPrepared || !Status.bHasValidCommand || Status.ActiveSlot>=Bank.Count)return false;
    const auto& Binding=Bindings.Entries[Status.ActiveSlot];
    return ReadAircraftBuiltInLawState_Internal(Binding,State,Binding.Descriptor.StateBytes,Out);
}
