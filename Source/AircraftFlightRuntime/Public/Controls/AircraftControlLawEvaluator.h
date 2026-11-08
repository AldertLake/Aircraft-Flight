// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Controls/AircraftControlLawTypes.h"

/** Borrowed services for this call only. The host owns the immutable bounded pool. */
struct FAircraftControlLawServices
{
    const FAircraftCurveTablePoolPhysics* Tables = nullptr;
    float Curve(FAircraftCurveHandle Handle, float X, float Fallback) const
    { return Tables ? EvaluateAircraftCurve(*Tables, Handle, X, Fallback) : Fallback; }
    float Table(FAircraftTableHandle Handle, const FVector& Coordinates, float Fallback) const
    { return Tables ? EvaluateAircraftTable(*Tables, Handle, Coordinates, Fallback) : Fallback; }
};

/** Borrowed native bytes. Neither view may be retained beyond the evaluator call. */
struct FAircraftControlLawConfigView
{
    const uint8* Data = nullptr;
    uint32 Size = 0;
    FAircraftControlLawServices Services;
    template<class T> bool Read(T& Value) const
    {
        static_assert(std::is_trivially_copyable_v<T>);
        if (!Data || Size != sizeof(T)) return false;
        FMemory::Memcpy(&Value, Data, sizeof(T));
        return true;
    }
};

struct FAircraftControlLawStateView
{
    uint8* Data = nullptr;
    uint32 Size = 0;
    template<class T> bool Read(T& Value) const
    {
        return FAircraftControlLawConfigView{Data, Size}.Read(Value);
    }
    template<class T> bool Write(const T& Value) const
    {
        static_assert(std::is_trivially_copyable_v<T>);
        if (!Data || Size != sizeof(T)) return false;
        FMemory::Memcpy(Data, &Value, sizeof(T));
        return true;
    }
};

/** Immutable native dispatch, with all mutable state supplied explicitly.
 * All methods run on PT: no allocations, UObject access, locks, IO, lazy initialization,
 * retained input pointers, or unbounded work. Provider code must outlive all callbacks.
 * Native C++ is trusted code: this contract is not a memory-safety sandbox. */
class AIRCRAFTFLIGHTRUNTIME_API IAircraftControlLawEvaluator
{
public:
    virtual ~IAircraftControlLawEvaluator() = default;
    virtual EAircraftControlLawResult Initialize(const FAircraftControlLawConfigView& Config,
        FAircraftControlLawStateView State) const = 0;
    virtual EAircraftControlLawResult Activate(const FAircraftControlLawConfigView& Config,
        FAircraftControlLawStateView State, const FAircraftControlLawInput& Input,
        const FAircraftControlLawHandoff& Handoff, FAircraftControlLawOutput& Output) const = 0;
    virtual EAircraftControlLawResult Evaluate(const FAircraftControlLawConfigView& Config,
        FAircraftControlLawStateView State, const FAircraftControlLawInput& Input,
        FAircraftControlLawOutput& Output) const = 0;
};

/** Typed implementation supplies FConfig/FState and static Initialize/Activate/Evaluate, each with a final const FAircraftControlLawServices& argument.
 * Copies only sizeof(FConfig/FState), not the maximum storage budgets. memcpy avoids
 * typed-object lifetime and aliasing assumptions in pooled byte storage. */
template<class TImplementation>
class TAircraftControlLawEvaluator final : public IAircraftControlLawEvaluator
{
    using FConfig = typename TImplementation::FConfig;
    using FState = typename TImplementation::FState;
    static_assert(std::is_trivially_copyable_v<FConfig> && std::is_trivially_copyable_v<FState>);
    static_assert(sizeof(FConfig) <= AircraftControlLawLimits::MaxConfigBytes);
    static_assert(sizeof(FState) <= AircraftControlLawLimits::MaxStateBytes);
    static_assert(alignof(FConfig) <= AircraftControlLawLimits::StorageAlignment);
    static_assert(alignof(FState) <= AircraftControlLawLimits::StorageAlignment);
public:
    static FAircraftControlLawDescriptor Describe(FGuid ProviderId, uint32 ConfigSchema = 1, uint32 StateSchema = 1)
    {
        FAircraftControlLawDescriptor D;
        D.ProviderId = ProviderId; D.ConfigurationSchema = ConfigSchema; D.StateSchema = StateSchema;
        D.ConfigurationBytes = sizeof(FConfig); D.StateBytes = sizeof(FState);
        D.ConfigurationAlignment = alignof(FConfig); D.StateAlignment = alignof(FState);
        return D;
    }
    EAircraftControlLawResult Initialize(const FAircraftControlLawConfigView& View,
        FAircraftControlLawStateView State) const override
    {
        FConfig C{}; FState S{};
        if (!View.Read(C) || State.Size != sizeof(S) || !State.Data) return EAircraftControlLawResult::InvalidConfiguration;
        const auto Result = TImplementation::Initialize(C, S, View.Services);
        if (Result == EAircraftControlLawResult::Success) State.Write(S);
        return Result;
    }
    EAircraftControlLawResult Activate(const FAircraftControlLawConfigView& View,
        FAircraftControlLawStateView State, const FAircraftControlLawInput& Input,
        const FAircraftControlLawHandoff& Handoff, FAircraftControlLawOutput& Output) const override
    {
        FConfig C{}; FState S{};
        if (!View.Read(C) || !State.Read(S)) return EAircraftControlLawResult::InvalidConfiguration;
        const auto Result = TImplementation::Activate(C, S, Input, Handoff, Output, View.Services);
        if (Result == EAircraftControlLawResult::Success) State.Write(S);
        return Result;
    }
    EAircraftControlLawResult Evaluate(const FAircraftControlLawConfigView& View,
        FAircraftControlLawStateView State, const FAircraftControlLawInput& Input,
        FAircraftControlLawOutput& Output) const override
    {
        FConfig C{}; FState S{};
        if (!View.Read(C) || !State.Read(S)) return EAircraftControlLawResult::InvalidConfiguration;
        const auto Result = TImplementation::Evaluate(C, S, Input, Output, View.Services);
        if (Result == EAircraftControlLawResult::Success) State.Write(S);
        return Result;
    }
};

/** Borrowed PT dispatch. Ownership and reference counting never enter the callback. */
struct FAircraftControlLawNativeBinding
{
    const IAircraftControlLawEvaluator* Evaluator = nullptr;
    FAircraftControlLawDescriptor Descriptor;
};
struct FAircraftControlLawNativeBindings
{
    uint8 Count = 0;
    FAircraftControlLawNativeBinding Entries[AircraftControlLawLimits::MaxEntries];
};
static_assert(std::is_trivially_copyable_v<FAircraftControlLawNativeBindings>);

/** GT-only registration ownership. Static evaluators leave Lifetime empty. Dynamically
 * owned dispatch supplies the same Evaluator through Lifetime; the registered runtime
 * retains that exact owner until synchronized retirement, even after author rebaking.
 * This retains object storage, not a provider DLL: code reload remains unsupported. */
struct FAircraftControlLawBinding
{
    const IAircraftControlLawEvaluator* Evaluator = nullptr;
    FAircraftControlLawDescriptor Descriptor;
    TSharedPtr<const IAircraftControlLawEvaluator> Lifetime;
    FAircraftControlLawNativeBinding Native() const { return {Evaluator, Descriptor}; }
};

struct FAircraftControlLawBindings
{
    uint8 Count = 0;
    FAircraftControlLawBinding Entries[AircraftControlLawLimits::MaxEntries];
};

AIRCRAFTFLIGHTRUNTIME_API bool ValidateAircraftControlLawDescriptor(const FAircraftControlLawDescriptor& Descriptor);
AIRCRAFTFLIGHTRUNTIME_API bool AircraftControlLawDescriptorsMatch(
    const FAircraftControlLawDescriptor& A, const FAircraftControlLawDescriptor& B);
AIRCRAFTFLIGHTRUNTIME_API bool ValidateAircraftControlLawOutput(const FAircraftControlLawOutput& Output,
    const FAircraftControlLawPermissions& Permissions, uint8 SurfaceCount, uint8 EngineCount);
