// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aircraft/AircraftComponent.h"
#include "Controls/AircraftBuiltInControlLaw.h"
#include "Controls/AircraftBuiltInControlLaws.h"
#include "Controls/AircraftControlLawRuntime.h"
#include "UObject/CoreNet.h"

void UAircraftComponent::RejectControlLawOperation_GameThread()
{
    if((!GetOwner() || GetOwner()->HasAuthority()) && ControlLawRejectedOperations<MAX_int32)
        ++ControlLawRejectedOperations;
}

bool UAircraftComponent::EnsureControlLawConfiguration_GameThread()
{
    check(IsInGameThread());
    if(CachedControlLaws && ControlLawCommands)return true;
    FText Error;return RebuildPhysicsConfiguration_GameThread(Error);
}

int32 UAircraftComponent::ResolveControlLawEntry_GameThread(FName Name) const
{
    if(!CachedControlLaws)return INDEX_NONE;
    if(Name.IsNone())return CachedControlLaws->Bank.DefaultSlot;
    return CachedControlLaws->Metadata.IndexOfByPredicate([Name](const auto& Entry){return Entry.Name==Name;});
}

void UAircraftComponent::RebindControlLawIntent_GameThread(const FAircraftPreparedControlLaws& Candidate)
{
    if(!ControlLawCommands)ControlLawCommands=MakeShared<FAircraftControlLawCommandState>();
    if(CachedControlLaws && ControlLawCommands->LayoutFingerprint!=Candidate.Bank.LayoutFingerprint)
    {
        FAircraftControlLawSetpointBank Remapped;
        for(int32 I=0;I<Candidate.Metadata.Num();++I)
        {
            const auto& New=Candidate.Metadata[I];
            const int32 OldIndex=CachedControlLaws->Metadata.IndexOfByPredicate([&](const auto& E){return E.Name==New.Name;});
            if(OldIndex==INDEX_NONE)continue;
            const auto& Old=CachedControlLaws->Metadata[OldIndex];
            const auto& Previous=ControlLawCommands->Setpoints.Entries[OldIndex];auto& Dest=Remapped.Entries[I];
            for(int32 J=0;J<New.Scalars.Num();++J)
            {
                const int32 K=Old.Scalars.IndexOfByPredicate([&](const auto& C){return C.Name==New.Scalars[J].Name && C.Units==New.Scalars[J].Units;});
                if(K!=INDEX_NONE && (Previous.ScalarMask&(1u<<K)))
                {Dest.ScalarMask|=1u<<J;Dest.Values.Scalars[J]=Previous.Values.Scalars[K];}
            }
            for(int32 J=0;J<New.Switches.Num();++J)
            {
                const int32 K=Old.Switches.IndexOfByPredicate([&](const auto& C){return C.Name==New.Switches[J].Name;});
                if(K!=INDEX_NONE && (Previous.SwitchMask&(1u<<K)))
                {Dest.SwitchMask|=1u<<J;if(Previous.Values.Switches&(1u<<K))Dest.Values.Switches|=1u<<J;}
            }
        }
        ControlLawCommands->Setpoints=Remapped;
    }
    if(!RequestedControlLaw.IsNone() && !Candidate.Metadata.ContainsByPredicate([&](const auto& E){return E.Name==RequestedControlLaw;}))
        RequestedControlLaw=NAME_None;
    ControlLawCommands->LayoutFingerprint=Candidate.Bank.LayoutFingerprint;
}

bool UAircraftComponent::SetControlLaw(FName EntryName)
{
    check(IsInGameThread());
    if(EntryName.IsNone()){RejectControlLawOperation_GameThread();return false;}
    if(GetOwner() && !GetOwner()->HasAuthority())
    {
        if(!GetOwner()->HasLocalNetOwner() || LocalControlLawRequestSequence==MAX_int64)return false;
        RequestedControlLaw=EntryName;Server_SetControlLaw(EntryName,++LocalControlLawRequestSequence);return true;
    }
    if(!EnsureControlLawConfiguration_GameThread() || ResolveControlLawEntry_GameThread(EntryName)==INDEX_NONE ||
        ControlLawCommands->Sequence==MAX_uint64)
    {RejectControlLawOperation_GameThread();return false;}
    RequestedControlLaw=EntryName;++ControlLawCommands->Sequence;return true;
}
void UAircraftComponent::Server_SetControlLaw_Implementation(FName EntryName,int64 ClientSequence)
{
    if(ClientSequence<0)RejectControlLawOperation_GameThread();else SetControlLaw(EntryName);
    Client_ConfirmControlLawIntent(RequestedControlLaw,ClientSequence);
}
void UAircraftComponent::Client_ConfirmControlLawIntent_Implementation(FName AcceptedEntry,int64 ClientSequence)
{
    // Reliable ordering plus an echo token prevents an older acknowledgement from
    // overwriting a newer optimistic local selection. The server owns accepted intent.
    if(ClientSequence==LocalControlLawRequestSequence)RequestedControlLaw=AcceptedEntry;
}

bool UAircraftComponent::ClearControlLawOverride()
{
    check(IsInGameThread());
    if(GetOwner() && !GetOwner()->HasAuthority())
    {
        if(!GetOwner()->HasLocalNetOwner() || LocalControlLawRequestSequence==MAX_int64)return false;
        RequestedControlLaw=NAME_None;Server_ClearControlLawOverride(++LocalControlLawRequestSequence);return true;
    }
    if(!EnsureControlLawConfiguration_GameThread() || ControlLawCommands->Sequence==MAX_uint64)
    {RejectControlLawOperation_GameThread();return false;}
    RequestedControlLaw=NAME_None;++ControlLawCommands->Sequence;return true;
}
void UAircraftComponent::Server_ClearControlLawOverride_Implementation(int64 ClientSequence)
{
    if(ClientSequence<0)RejectControlLawOperation_GameThread();else ClearControlLawOverride();
    Client_ConfirmControlLawIntent(RequestedControlLaw,ClientSequence);
}

bool UAircraftComponent::SetControlLawScalar(FName Channel,double Value)
{
    check(IsInGameThread());
    if(Channel.IsNone() || !FMath::IsFinite(Value)){RejectControlLawOperation_GameThread();return false;}
    if(GetOwner() && !GetOwner()->HasAuthority())
    {
        if(!GetOwner()->HasLocalNetOwner())return false;
        const FName Entry=RequestedControlLaw.IsNone()?AircraftSystemsOutput.ControlLaw.Identity.DefaultEntry:RequestedControlLaw;
        if(Entry.IsNone())return false;
        Server_SetControlLawScalar(Entry,Channel,Value);return true;
    }
    return SetControlLawScalarForEntry_GameThread(RequestedControlLaw,Channel,Value);
}
bool UAircraftComponent::SetControlLawScalarForEntry_GameThread(FName Entry,FName Channel,double Value)
{
    if(!Channel.IsNone() && FMath::IsFinite(Value) && EnsureControlLawConfiguration_GameThread())
    {
        const int32 Slot=ResolveControlLawEntry_GameThread(Entry);
        if(CachedControlLaws->Metadata.IsValidIndex(Slot))
        {
            const int32 Index=CachedControlLaws->Metadata[Slot].Scalars.IndexOfByPredicate([&](const auto& C){return C.Name==Channel;});
            if(Index!=INDEX_NONE)
            {auto& O=ControlLawCommands->Setpoints.Entries[Slot];O.ScalarMask|=1u<<Index;O.Values.Scalars[Index]=Value;return true;}
        }
    }
    RejectControlLawOperation_GameThread();return false;
}
void UAircraftComponent::Server_SetControlLawScalar_Implementation(FName Entry,FName Channel,double Value)
{
    if(Entry.IsNone()){RejectControlLawOperation_GameThread();return;}
    SetControlLawScalarForEntry_GameThread(Entry,Channel,Value);
}

bool UAircraftComponent::SetControlLawSwitch(FName Channel,bool Value)
{
    check(IsInGameThread());
    if(Channel.IsNone()){RejectControlLawOperation_GameThread();return false;}
    if(GetOwner() && !GetOwner()->HasAuthority())
    {
        if(!GetOwner()->HasLocalNetOwner())return false;
        const FName Entry=RequestedControlLaw.IsNone()?AircraftSystemsOutput.ControlLaw.Identity.DefaultEntry:RequestedControlLaw;
        if(Entry.IsNone())return false;
        Server_SetControlLawSwitch(Entry,Channel,Value);return true;
    }
    return SetControlLawSwitchForEntry_GameThread(RequestedControlLaw,Channel,Value);
}
bool UAircraftComponent::SetControlLawSwitchForEntry_GameThread(FName Entry,FName Channel,bool Value)
{
    if(!Channel.IsNone() && EnsureControlLawConfiguration_GameThread())
    {
        const int32 Slot=ResolveControlLawEntry_GameThread(Entry);
        if(CachedControlLaws->Metadata.IsValidIndex(Slot))
        {
            const int32 Index=CachedControlLaws->Metadata[Slot].Switches.IndexOfByPredicate([&](const auto& C){return C.Name==Channel;});
            if(Index!=INDEX_NONE)
            {
                auto& O=ControlLawCommands->Setpoints.Entries[Slot];O.SwitchMask|=1u<<Index;
                if(Value)O.Values.Switches|=1u<<Index;else O.Values.Switches&=~(1u<<Index);return true;
            }
        }
    }
    RejectControlLawOperation_GameThread();return false;
}
void UAircraftComponent::Server_SetControlLawSwitch_Implementation(FName Entry,FName Channel,bool Value)
{
    if(Entry.IsNone()){RejectControlLawOperation_GameThread();return;}
    SetControlLawSwitchForEntry_GameThread(Entry,Channel,Value);
}

bool UAircraftComponent::RebuildControlLawConfiguration(FText& OutError)
{
    check(IsInGameThread());
    if(GetOwner() && !GetOwner()->HasAuthority())
    {OutError=FText::FromString(TEXT("Control-law configuration rebuild requires authority."));return false;}
    return RebuildPhysicsConfiguration_GameThread(OutError);
}

bool UAircraftComponent::GetPublishedBuiltInControlLawObservation(
    FAircraftBuiltInLawObservation& OutObservation, FString* OutUnavailableReason) const
{
    check(IsInGameThread());
    const FAircraftControlLawStatus& LawStatus = AircraftSystemsOutput.ControlLaw;
    TSharedPtr<const FAircraftControlLawRevisionMetadata> SourceOwner;
    if (CachedControlLaws && CachedControlLaws->Bank.Revision == uint64(LawStatus.Identity.Revision))
    {
        SourceOwner = CachedControlLaws;
    }
    if (!SourceOwner && ControlLawRuntime)
    {
        for (const TSharedPtr<FAircraftControlLawRevisionMetadata>& R : ControlLawRuntime->Sources)
        {
            if (R && R->Bank.Revision == uint64(LawStatus.Identity.Revision))
            {
                SourceOwner = R;
                break;
            }
        }
    }
    const FAircraftControlLawRevisionMetadata* Source = SourceOwner.Get();
    if (!LawStatus.Identity.bPrepared || !Source || !CachedControlLaws ||
        Source->Bank.LayoutFingerprint != CachedControlLaws->Bank.LayoutFingerprint)
    {
        if (OutUnavailableReason)
        {
            *OutUnavailableReason = TEXT("Waiting for an exact prepared native control-law observation.");
        }
        return false;
    }
    const int32 Slot = Source->Metadata.IndexOfByPredicate(
        [&](const FAircraftControlLawEntryMetadata& E) { return E.Name == LawStatus.Identity.ActiveEntry; });
    if (Slot < 0 || Slot >= Source->Bank.Count || Slot >= CachedControlLaws->Bindings.Count)
    {
        if (OutUnavailableReason)
        {
            *OutUnavailableReason = TEXT("Native active control-law identity is unavailable.");
        }
        return false;
    }
    const FAircraftControlLawBakedEntry& Entry = Source->Bank.Entries[Slot];
    if (OutObservation.Revision == Source->Bank.Revision &&
        OutObservation.EntryName == LawStatus.Identity.ActiveEntry &&
        OutObservation.ProviderId == Entry.Descriptor.ProviderId &&
        OutObservation.Tables.Get() == &Source->Tables)
    {
        return true;
    }
    FAircraftBuiltInLawConfig Native;
    if (!ReadAircraftBuiltInLawConfig_Internal(CachedControlLaws->Bindings.Entries[Slot], Entry, Native))
    {
        if (OutUnavailableReason)
        {
            *OutUnavailableReason = TEXT("The selected custom law has no built-in AI stick adapter; use its native autopilot/setpoint interface or select a supported law.");
        }
        return false;
    }
    const FAircraftControlPhysicsConfig& C = Native.Controls;
    OutObservation.Revision = Source->Bank.Revision;
    OutObservation.EntryName = LawStatus.Identity.ActiveEntry;
    OutObservation.ProviderId = Entry.Descriptor.ProviderId;
    OutObservation.Tuning.Policy = C.NativePolicy;
    OutObservation.Tuning.bEnableAlphaProtection = C.bEnableAlphaProtection;
    OutObservation.Tuning.bGLoadControlReduction = C.bGLoadControlReduction;
    OutObservation.Tuning.AlphaMaximumRadians = C.AlphaMaximumRadians;
    OutObservation.Tuning.PositiveGLimit = C.PositiveGLimit;
    OutObservation.Tuning.NegativeGLimit = C.NegativeGLimit;
    OutObservation.Tuning.MaxPitchRate = C.MaxPitchRate;
    OutObservation.Tuning.MaxRollRate = C.MaxRollRate;
    OutObservation.Tuning.MaxYawRate = C.MaxYawRate;
    OutObservation.Tuning.ReferenceAuthoritySpeed = C.ReferenceAuthoritySpeed;
    OutObservation.Tuning.MinControllableAirspeed = C.MinControllableAirspeed;
    OutObservation.Tuning.GLoadAuthorityReductionOnset = C.GLoadAuthorityReductionOnset;
    OutObservation.Tuning.GLoadAuthorityMinFraction = C.GLoadAuthorityMinFraction;
    OutObservation.Tuning.CStarCrossoverSpeedMps = C.CStarCrossoverSpeedMps;
    OutObservation.Tuning.CStarUSpeedGainPerMps = C.CStarUSpeedGainPerMps;
    OutObservation.Tuning.TrimCalibratedAirspeedMps = C.TrimCalibratedAirspeedMps;
    OutObservation.Tuning.TrimNormalLoadG = C.TrimNormalLoadG;
    OutObservation.Tuning.PitchInputExponent = C.PitchInputExponent;
    OutObservation.Tuning.RollInputExponent = C.RollInputExponent;
    OutObservation.Tuning.YawInputExponent = C.YawInputExponent;
    OutObservation.Tuning.GroundContactReleaseSeconds = C.GroundContactReleaseSeconds;
    OutObservation.Tuning.PitchAuthorityCurve = C.PitchAuthorityCurve;
    OutObservation.Tuning.RollAuthorityCurve = C.RollAuthorityCurve;
    OutObservation.Tuning.YawAuthorityCurve = C.YawAuthorityCurve;
    OutObservation.Tables = TSharedPtr<const FAircraftCurveTablePoolPhysics>(SourceOwner, &SourceOwner->Tables);
    return true;
}

bool UAircraftComponent::GetPreparedControlLawIdentity(
    int64& OutRevision, FName& OutDefaultEntry, FGuid& OutDefaultProviderId) const
{
    check(IsInGameThread());
    if (!CachedControlLaws)
    {
        return false;
    }
    const FAircraftControlLawBankSnapshot& Bank = CachedControlLaws->Bank;
    if (!CachedControlLaws->Metadata.IsValidIndex(Bank.DefaultSlot) || Bank.DefaultSlot >= Bank.Count)
    {
        return false;
    }
    OutRevision = int64(Bank.Revision);
    OutDefaultEntry = CachedControlLaws->Metadata[Bank.DefaultSlot].Name;
    OutDefaultProviderId = Bank.Entries[Bank.DefaultSlot].Descriptor.ProviderId;
    return true;
}

void UAircraftComponent::ApplyControlLawPublication_GameThread(const FAircraftControlLawPublication& P,const FAircraftInput& Accepted)
{
    auto& Dest=AircraftSystemsOutput.ControlLaw;
    if(!P.bPresent){Dest={};return;}
    const FAircraftControlLawRevisionMetadata* Source=nullptr;
    if(ControlLawRuntime)for(const auto& Item:ControlLawRuntime->Sources)
        if(Item->Bank.Revision==P.Revision && Item->Bank.LayoutFingerprint==P.LayoutFingerprint){Source=Item.Get();break;}
    if(!Source && CachedControlLaws && CachedControlLaws->Bank.Revision==P.Revision &&
        CachedControlLaws->Bank.LayoutFingerprint==P.LayoutFingerprint)Source=CachedControlLaws.Get();
    if(!Source || P.SurfaceCount>Source->Bank.SurfaceCount || P.EngineCount>Source->Bank.EngineCount){Dest={};return;}
    Dest={};const auto& S=P.Status;const auto& O=P.Command;
    auto& Id=Dest.Identity;
    auto Name=[&](uint8 Slot){return Source->Metadata.IsValidIndex(Slot)?Source->Metadata[Slot].Name:NAME_None;};
    Id.bPrepared=true;Dest.bHasValidCommand=S.bHasValidCommand;Dest.bFaultLatched=S.bFaultLatched;
    Dest.bScheduleLimited=S.bScheduleLimited;Dest.bOverrideRequested=S.LastRequestedSlot!=AircraftControlLawLimits::InvalidSlot;
    Id.DefaultEntry=Name(P.DefaultSlot);Id.FallbackEntry=Name(P.FallbackSlot);
    Id.RequestedEntry=Name(Dest.bOverrideRequested?S.LastRequestedSlot:P.DefaultSlot);Id.ActiveEntry=Name(S.ActiveSlot);
    if(S.ActiveSlot<Source->Bank.Count)Id.ProviderId=Source->Bank.Entries[S.ActiveSlot].Descriptor.ProviderId;
    Id.Revision=int64(P.Revision);Id.FailedRevision=int64(S.FailedRevision);
    const FAircraftControlLawRevisionMetadata* FailedSource=Source;
    if(S.FailedRevision!=P.Revision && ControlLawRuntime)for(const auto& Item:ControlLawRuntime->Sources)
        if(Item->Bank.Revision==S.FailedRevision){FailedSource=Item.Get();break;}
    if(S.FailedSlot<FailedSource->Bank.Count && S.FailedRevision==FailedSource->Bank.Revision)
    {Id.FailedEntry=FailedSource->Metadata[S.FailedSlot].Name;Id.FailedProviderId=FailedSource->Bank.Entries[S.FailedSlot].Descriptor.ProviderId;}
    Dest.RequestSequence=int64(S.LastRequestSequence);Dest.TransitionSequence=int64(S.TransitionSequence);
    Dest.EvaluationCount=int64(S.EvaluationCount);Id.LastActivation=S.LastActivation;Id.Fault=S.Fault;
    Id.LastRejection=S.LastRejection;Dest.CommandAgeSeconds=S.CommandAgeSeconds;
    Id.CommandMode=O.Mode;Dest.VirtualDemand=O.VirtualDemand;Dest.ProviderStatus=int32(O.Telemetry.ProviderStatus);
    Dest.bOwnFlaps=O.bOwnFlaps;Dest.bOwnAirbrake=O.bOwnAirbrake;
    Dest.RequestedFlaps=O.bOwnFlaps?O.Flaps:Accepted.Flight.Flaps;
    Dest.RequestedAirbrake=O.bOwnAirbrake?O.Airbrake:Accepted.Flight.AirBrake;
    Dest.AchievedFlaps=P.AchievedFlaps;Dest.AchievedAirbrake=P.AchievedAirbrake;
    Dest.Surfaces.SetNum(P.SurfaceCount);Dest.Engines.SetNum(P.EngineCount);
    for(uint8 I=0;I<P.SurfaceCount;++I)
    {
        auto& Surface=Dest.Surfaces[I];Surface.SurfaceId=Source->SurfaceIds[I];
        Surface.RequestedRadians=P.RequestedSurfaceRadians[I];Surface.AchievedRadians=P.AchievedSurfaceRadians[I];
    }
    for(uint8 I=0;I<P.EngineCount;++I)
    {
        auto& E=Dest.Engines[I];E.bOwnThrottle=(O.ThrottleMask&(1u<<I))!=0;E.bOwnVector=(O.ThrustVectorMask&(1u<<I))!=0;
        E.RequestedThrottle=E.bOwnThrottle?O.Throttle[I]:Accepted.Engines[I].Throttle;
        E.AppliedThrottle=P.AppliedThrottle[I];
        E.RequestedVectorPitch=E.bOwnVector?O.VectorPitch[I]:Accepted.Engines[I].ThrustVectorPitch;
        E.RequestedVectorYaw=E.bOwnVector?O.VectorYaw[I]:Accepted.Engines[I].ThrustVectorYaw;
    }
    if(Source->Metadata.IsValidIndex(S.ActiveSlot))
    {
        const auto& Channels=Source->Metadata[S.ActiveSlot].Diagnostics;Dest.Diagnostics.SetNum(Channels.Num());
        for(int32 I=0;I<Channels.Num();++I)
        {
            auto& D=Dest.Diagnostics[I];D.Name=Channels[I].Name;D.Units=FName(*Channels[I].Units);
            D.bValid=(O.Telemetry.ValidChannels&(1u<<I))!=0;D.Value=D.bValid?O.Telemetry.Values[I]:0;
        }
    }
}

bool FAircraftControlLawStatus::NetSerialize(FArchive& Ar,UPackageMap* Map,bool& bOutSuccess)
{
    bOutSuccess=true;
    auto Bool=[&](bool& V){uint8 B=V?1:0;Ar.SerializeBits(&B,1);if(Ar.IsLoading())V=B!=0;};
    auto Name=[&](FName& N){bOutSuccess&=Map?Map->SerializeName(Ar,N):UPackageMap::StaticSerializeName(Ar,N);};
    auto Enum=[&](auto& E,uint8 Maximum){uint8 V=uint8(E);Ar<<V;if(V>Maximum)Ar.SetError();if(Ar.IsLoading())E=std::decay_t<decltype(E)>(V);};
    auto Number=[&](double& N){Ar<<N;if(!FMath::IsFinite(N))Ar.SetError();};
    auto Count=[&](int32 Num,uint32 Maximum){uint32 N=Ar.IsSaving()?uint32(Num):0;Ar.SerializeBits(&N,6);if(N>Maximum)Ar.SetError();return int32(N);};
    auto& Id=Identity;
    Bool(Id.bPrepared);
    if(!Id.bPrepared){if(Ar.IsLoading())*this={};bOutSuccess=!Ar.IsError();return bOutSuccess;}
    Bool(bHasValidCommand);Bool(bOverrideRequested);Bool(bFaultLatched);Bool(bScheduleLimited);
    Name(Id.DefaultEntry);Name(Id.RequestedEntry);Name(Id.ActiveEntry);Name(Id.FallbackEntry);Name(Id.FailedEntry);
    Ar<<Id.ProviderId<<Id.FailedProviderId<<Id.Revision<<Id.FailedRevision<<RequestSequence<<TransitionSequence<<EvaluationCount;
    Enum(Id.LastActivation,uint8(EAircraftControlLawActivation::Recreation));
    Enum(Id.Fault,uint8(EAircraftControlLawFault::AllocationViolation));
    Enum(Id.LastRejection,uint8(EAircraftControlLawFault::AllocationViolation));
    Enum(Id.CommandMode,uint8(EAircraftControlLawCommandMode::SurfaceTargets));
    Number(CommandAgeSeconds);Ar<<ProviderStatus<<VirtualDemand;
    Bool(bOwnFlaps);Bool(bOwnAirbrake);Number(RequestedFlaps);Number(AchievedFlaps);Number(RequestedAirbrake);Number(AchievedAirbrake);
    if(Ar.IsSaving() && (Surfaces.Num()>24 || Engines.Num()>8 || Diagnostics.Num()>32))Ar.SetError();
    const int32 SurfaceCount=Count(Surfaces.Num(),24);if(Ar.IsError()){bOutSuccess=false;return false;}
    if(Ar.IsLoading())Surfaces.SetNum(SurfaceCount);
    for(auto& S:Surfaces){Ar<<S.SurfaceId;Number(S.RequestedRadians);Number(S.AchievedRadians);}
    const int32 EngineCount=Count(Engines.Num(),8);if(Ar.IsError()){bOutSuccess=false;return false;}
    if(Ar.IsLoading())Engines.SetNum(EngineCount);
    for(auto& E:Engines){Bool(E.bOwnThrottle);Bool(E.bOwnVector);Number(E.RequestedThrottle);Number(E.AppliedThrottle);Number(E.RequestedVectorPitch);Number(E.RequestedVectorYaw);}
    const int32 DiagnosticCount=Count(Diagnostics.Num(),32);if(Ar.IsError()){bOutSuccess=false;return false;}
    if(Ar.IsLoading())Diagnostics.SetNum(DiagnosticCount);
    for(auto& D:Diagnostics){Name(D.Name);Name(D.Units);Bool(D.bValid);Number(D.Value);}
    if(Id.Revision<0 || Id.FailedRevision<0 || RequestSequence<0 || TransitionSequence<0 || EvaluationCount<0 ||
        CommandAgeSeconds<0 || VirtualDemand.ContainsNaN())Ar.SetError();
    bOutSuccess=bOutSuccess && !Ar.IsError();return bOutSuccess;
}
