// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftControlLaw.h"
#include "Misc/Crc.h"

namespace
{
uint32 ChannelMask(uint8 Count)
{
    return Count >= 32 ? MAX_uint32 : ((uint32(1) << Count) - 1);
}
bool Unit(double Value) { return FMath::IsFinite(Value) && Value >= -1 && Value <= 1; }
bool Fraction(double Value) { return FMath::IsFinite(Value) && Value >= 0 && Value <= 1; }
bool FiniteVector(const FVector& V) { return FMath::IsFinite(V.X) && FMath::IsFinite(V.Y) && FMath::IsFinite(V.Z); }
bool ValidAlignment(uint32 A)
{
    return A && A <= AircraftControlLawLimits::StorageAlignment && (A & (A - 1)) == 0;
}
// Stable UTF-8 FNV-1a, independent of FName's process-local indices and platform TCHAR width.
void HashText(uint64& Hash, const FString& Value)
{
    FTCHARToUTF8 UTF8(*Value);
    for (int32 I = 0; I < UTF8.Length(); ++I) { Hash ^= uint8(UTF8.Get()[I]); Hash *= 1099511628211ull; }
    Hash ^= 0xff; Hash *= 1099511628211ull;
}
}

bool ValidateAircraftControlLawDescriptor(const FAircraftControlLawDescriptor& D)
{
    return D.ProviderId.IsValid() && D.ABI == AircraftControlLawLimits::ABIVersion &&
        D.ConfigurationSchema > 0 && D.StateSchema > 0 &&
        D.ConfigurationBytes <= AircraftControlLawLimits::MaxConfigBytes &&
        D.StateBytes <= AircraftControlLawLimits::MaxStateBytes &&
        ValidAlignment(D.ConfigurationAlignment) && ValidAlignment(D.StateAlignment);
}

bool AircraftControlLawDescriptorsMatch(const FAircraftControlLawDescriptor& A, const FAircraftControlLawDescriptor& B)
{
    return A.ProviderId == B.ProviderId && A.ABI == B.ABI && A.ConfigurationSchema == B.ConfigurationSchema &&
        A.StateSchema == B.StateSchema && A.ConfigurationBytes == B.ConfigurationBytes && A.StateBytes == B.StateBytes &&
        A.ConfigurationAlignment == B.ConfigurationAlignment && A.StateAlignment == B.StateAlignment;
}

bool ValidateAircraftControlLawOutput(const FAircraftControlLawOutput& O, const FAircraftControlLawPermissions& P,
    uint8 SurfaceCount, uint8 EngineCount)
{
    if (SurfaceCount > AircraftControlLawLimits::MaxSurfaces || EngineCount > AircraftControlLawLimits::MaxEngines ||
        P.TelemetryCount > AircraftControlLawLimits::MaxChannels || O.Mode != P.Mode ||
        !FiniteVector(O.SurfaceTrimRadians) || !FMath::IsFinite(O.AutoTrimPitchRadians) ||
        FMath::Abs(O.AutoTrimPitchRadians)>double(MAX_flt) ||
        FMath::Abs(O.SurfaceTrimRadians.X)>double(MAX_flt) || FMath::Abs(O.SurfaceTrimRadians.Y)>double(MAX_flt) ||
        FMath::Abs(O.SurfaceTrimRadians.Z)>double(MAX_flt)) return false;
    if (O.Mode == EAircraftControlLawCommandMode::VirtualAxes)
    {
        if (!Unit(O.VirtualDemand.X) || !Unit(O.VirtualDemand.Y) || !Unit(O.VirtualDemand.Z) || O.SurfaceCount != 0) return false;
    }
    else if (O.Mode == EAircraftControlLawCommandMode::SurfaceTargets)
    {
        if (O.SurfaceCount != SurfaceCount || !O.SurfaceTrimRadians.IsZero() || O.AutoTrimPitchRadians != 0) return false;
        for (uint8 I = 0; I < O.SurfaceCount; ++I) if (!FMath::IsFinite(O.SurfaceTargetsRadians[I]) || FMath::Abs(O.SurfaceTargetsRadians[I])>double(MAX_flt)) return false;
    }
    else return false;
    const uint32 Engines = ChannelMask(EngineCount);
    if ((O.ThrottleMask & ~uint32(P.ThrottleMask)) || (O.ThrustVectorMask & ~uint32(P.ThrustVectorMask)) ||
        ((O.ThrottleMask | O.ThrustVectorMask) & ~Engines)) return false;
    for (uint8 I = 0; I < EngineCount; ++I)
    {
        if ((O.ThrottleMask & (1u << I)) && !Unit(O.Throttle[I])) return false;
        if ((O.ThrustVectorMask & (1u << I)) && (!Unit(O.VectorPitch[I]) || !Unit(O.VectorYaw[I]))) return false;
    }
    if ((O.bOwnFlaps && (!P.bFlaps || !Fraction(O.Flaps))) ||
        (O.bOwnAirbrake && (!P.bAirbrake || !Fraction(O.Airbrake)))) return false;
    if (O.Telemetry.ValidChannels & ~ChannelMask(P.TelemetryCount)) return false;
    for (uint8 I = 0; I < P.TelemetryCount; ++I)
        if ((O.Telemetry.ValidChannels & (1u << I)) && !FMath::IsFinite(O.Telemetry.Values[I])) return false;
    return true;
}

bool FAircraftControlLawBakeContext::BakeCurve(const FRuntimeFloatCurve& Curve,
    FAircraftCurveHandle& Handle, FText& Error, EAircraftTableUnits InputUnits,
    EAircraftTableUnits OutputUnits, float Tolerance) const
{
    check(IsInGameThread());
    if (!Tables) { Error = FText::FromString(TEXT("Control-law bake requires a curve/table pool.")); return false; }
    return BakeAircraftCurve_GameThread(Curve, *Tables, Handle, Error, InputUnits, OutputUnits, Tolerance);
}

bool FAircraftControlLawBakeContext::BakeTable(const FAircraftRegularTable& Table,
    FAircraftTableHandle& Handle, FText& Error) const
{
    check(IsInGameThread());
    if (!Tables) { Error = FText::FromString(TEXT("Control-law bake requires a curve/table pool.")); return false; }
    return BakeAircraftTable_GameThread(Table, *Tables, Handle, Error);
}

bool BakeAircraftControlLawBank_GameThread(const TArray<FAircraftControlLawEntry>& Entries,
    FName DefaultEntry, FName FallbackEntry, const FAircraftControlLawBakeContext& Context, uint64 Revision,
    FAircraftControlLawBankSnapshot& OutBank, FAircraftControlLawBindings& OutBindings,
    TArray<FAircraftControlLawEntryMetadata>& OutMetadata, TArray<FText>& Errors)
{
    check(IsInGameThread());
    auto Fail = [&](const FString& Message) { Errors.Add(FText::FromString(Message)); return false; };
    if (Revision == 0 || Entries.Num() < 1 || Entries.Num() > int32(AircraftControlLawLimits::MaxEntries))
        return Fail(TEXT("Control laws require a nonzero revision and one to eight roster entries."));
    if (Context.SurfaceCount > AircraftControlLawLimits::MaxSurfaces || Context.EngineCount > AircraftControlLawLimits::MaxEngines)
        return Fail(TEXT("Control law aircraft bindings exceed surface/engine capacity."));
    for (uint8 I = 0; I < Context.SurfaceCount; ++I) for (uint8 J = 0; J < I; ++J)
        if (Context.SurfaceIds[I] == Context.SurfaceIds[J]) return Fail(TEXT("Control law surface IDs must be unique."));
    TUniquePtr<FAircraftCurveTablePoolPhysics> CandidateTables;
    FAircraftControlLawBakeContext CandidateContext = Context;
    if (Context.Tables)
    {
        if (!ValidateAircraftCurveTablePool(*Context.Tables)) return Fail(TEXT("Invalid source curve/table pool."));
        CandidateTables = MakeUnique<FAircraftCurveTablePoolPhysics>(*Context.Tables);
        CandidateContext.Tables = CandidateTables.Get();
    }
    auto Candidate = MakeUnique<FAircraftControlLawBankSnapshot>();
    FAircraftControlLawBindings Bindings;
    TArray<FAircraftControlLawEntryMetadata> Metadata;
    Candidate->Revision = Revision; Candidate->Count = Bindings.Count = uint8(Entries.Num());
    Candidate->SurfaceCount = Context.SurfaceCount; Candidate->EngineCount = Context.EngineCount;
    Candidate->DefaultSlot = Candidate->FallbackSlot = AircraftControlLawLimits::InvalidSlot;
    uint64 LayoutHash = 14695981039346656037ull;
    for (int32 I = 0; I < Entries.Num(); ++I)
    {
        const auto& Entry = Entries[I];
        const UAircraftControlLaw* Law = Entry.Resolve();
        if (Entry.Name.IsNone() || !Law || (Entry.ControlLaw && Entry.Profile))
            return Fail(FString::Printf(TEXT("Control law entry %d needs a name and exactly one valid ControlLaw/Profile source."), I));
        for (int32 J = 0; J < I; ++J) if (Entries[J].Name == Entry.Name)
            return Fail(FString::Printf(TEXT("Duplicate control law entry: %s."), *Entry.Name.ToString()));
        if (Entry.Name == DefaultEntry) Candidate->DefaultSlot = uint8(I);
        if (Entry.Name == FallbackEntry) Candidate->FallbackSlot = uint8(I);
        if (!FMath::IsFinite(Law->PeriodSeconds) || Law->PeriodSeconds < 0)
            return Fail(FString::Printf(TEXT("Control law %s has an invalid period."), *Entry.Name.ToString()));
        if (Law->ScalarChannels.Num() > 32 || Law->SwitchChannels.Num() > 32 || Law->DiagnosticChannels.Num() > 32)
            return Fail(FString::Printf(TEXT("Control law %s exceeds the 32-channel capacity."), *Entry.Name.ToString()));
        auto& B = Candidate->Entries[I];
        Bindings.Entries[I] = Law->GetEvaluatorBinding_GameThread();
        B.Descriptor = Bindings.Entries[I].Descriptor;
        if (!Bindings.Entries[I].Evaluator || (Bindings.Entries[I].Lifetime && Bindings.Entries[I].Lifetime.Get()!=Bindings.Entries[I].Evaluator) ||
            !ValidateAircraftControlLawDescriptor(B.Descriptor))
            return Fail(FString::Printf(TEXT("Control law %s has invalid native identity, ABI, size, or alignment."), *Entry.Name.ToString()));
        FText BakeError;
        if (!Law->BakeParameters_GameThread(CandidateContext, B.Configuration, B.Permissions, BakeError))
            return Fail(FString::Printf(TEXT("Control law %s: %s"), *Entry.Name.ToString(), *BakeError.ToString()));
        // Provider writes cannot silently declare channels absent from reflected authoring.
        B.Permissions.ScalarCount = uint8(Law->ScalarChannels.Num());
        B.Permissions.SwitchCount = uint8(Law->SwitchChannels.Num());
        B.Permissions.TelemetryCount = uint8(Law->DiagnosticChannels.Num());
        B.PeriodSeconds = Law->GetExecutionPeriod_GameThread();
        if (!FMath::IsFinite(B.PeriodSeconds) || B.PeriodSeconds < 0)
            return Fail(FString::Printf(TEXT("Control law %s has an invalid native execution period."), *Entry.Name.ToString()));
        if (uint8(B.Permissions.Mode) > uint8(EAircraftControlLawCommandMode::SurfaceTargets) ||
            ((B.Permissions.ThrottleMask | B.Permissions.ThrustVectorMask) & ~ChannelMask(Context.EngineCount)))
            return Fail(FString::Printf(TEXT("Control law %s requests unsupported command permissions."), *Entry.Name.ToString()));
        auto& M = Metadata.AddDefaulted_GetRef();
        M.Name = Entry.Name; M.Scalars = Law->ScalarChannels; M.Switches = Law->SwitchChannels; M.Diagnostics = Law->DiagnosticChannels;
        HashText(LayoutHash, Entry.Name.ToString().ToLower());
        HashText(LayoutHash, B.Descriptor.ProviderId.ToString());
        TSet<FName> InputNames, DiagnosticNames;
        for (int32 J = 0; J < M.Scalars.Num(); ++J)
        {
            const auto& C = M.Scalars[J];
            if (C.Name.IsNone() || InputNames.Contains(C.Name) || !FMath::IsFinite(C.DefaultValue))
                return Fail(FString::Printf(TEXT("Control law %s has an invalid/duplicate scalar channel."), *Entry.Name.ToString()));
            InputNames.Add(C.Name); B.Defaults.Scalars[J] = C.DefaultValue;
            HashText(LayoutHash, TEXT("scalar")); HashText(LayoutHash, C.Name.ToString().ToLower()); HashText(LayoutHash, C.Units);
        }
        for (int32 J = 0; J < M.Switches.Num(); ++J)
        {
            const auto& C = M.Switches[J];
            if (C.Name.IsNone() || InputNames.Contains(C.Name))
                return Fail(FString::Printf(TEXT("Control law %s has an invalid/duplicate switch channel."), *Entry.Name.ToString()));
            InputNames.Add(C.Name); if (C.bDefaultValue) B.Defaults.Switches |= 1u << J;
            HashText(LayoutHash, TEXT("switch")); HashText(LayoutHash, C.Name.ToString().ToLower());
        }
        for (const auto& C : M.Diagnostics)
        {
            if (C.Name.IsNone() || DiagnosticNames.Contains(C.Name))
                return Fail(FString::Printf(TEXT("Control law %s has an invalid/duplicate diagnostic channel."), *Entry.Name.ToString()));
            DiagnosticNames.Add(C.Name);
            HashText(LayoutHash, TEXT("diagnostic")); HashText(LayoutHash, C.Name.ToString().ToLower()); HashText(LayoutHash, C.Units);
        }
        // Used only for exact in-process checkpoint/config matching, never as a network identity.
        B.ContentFingerprint = FCrc::MemCrc32(B.Configuration.Bytes, B.Descriptor.ConfigurationBytes);
        B.ContentFingerprint = (B.ContentFingerprint << 32) | FCrc::MemCrc32(&B.PeriodSeconds, sizeof(B.PeriodSeconds));
    }
    if (Candidate->DefaultSlot == AircraftControlLawLimits::InvalidSlot || Candidate->FallbackSlot == AircraftControlLawLimits::InvalidSlot)
        return Fail(TEXT("Default and fallback control laws must both name prepared roster entries."));
    for (uint8 I = 0; I < Context.SurfaceCount; ++I) HashText(LayoutHash, FString::FromInt(Context.SurfaceIds[I]));
    HashText(LayoutHash, FString::FromInt(Context.EngineCount));
    Candidate->LayoutFingerprint = LayoutHash;
    if (CandidateTables)
    {
        if (!ValidateAircraftCurveTablePool(*CandidateTables)) return Fail(TEXT("Provider produced an invalid curve/table pool."));
        *Context.Tables = *CandidateTables;
    }
    OutBank = *Candidate; OutBindings = Bindings; OutMetadata = MoveTemp(Metadata);
    return true;
}
