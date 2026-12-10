// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Common/AircraftDataTypes.h"
#include "Common/AircraftInputTypes.h"
#include "Configuration/FlightConfiguration.h"
#include "UObject/ObjectMacros.h"
#include "Animation/AnimationConfiguration.h"
#include "LandingGear/AircraftGearSystem.h"
#include "Diagnostics/AircraftDiagnosticTypes.h"
#include "Diagnostics/AircraftTelemetry.h"
#include "Controls/AircraftControlLawStatus.h"



#include "AircraftComponent.generated.h"

struct FAircraftPreparedControlLaws;
struct FAircraftControlLawRuntime;
struct FAircraftControlLawCommandState;
struct FAircraftControlLawRecreationState;
struct FAircraftBuiltInLawObservation;
class UAircraftAnimationInstance;
class UCanvas;
class FDebugDisplayInfo;
struct FPropertyChangedEvent;
class FAircraftPhysicsAsync;
struct FAircraftRootBodyPolicy;
struct FAircraftPhysicsConfig;
struct FAircraftDamageLedger;
struct FAircraftFuelLedger;
struct FAircraftTrimLedger;
enum class EAircraftFuelOperation : uint8;
struct FAircraftGearConstraintStorage;
struct FAircraftGearPhysicsPacket;

UCLASS()
class AIRCRAFTFLIGHTRUNTIME_API UAircraftComponent : public UActorComponent
{
    GENERATED_BODY()

public:

    /** Authority-owned weather offset, added to authored mean wind before spatial shear. Invalid values are rejected. */
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft|Atmosphere")
    bool SetEnvironmentWindOffsetWorldMps(FVector WindOffsetWorldMps);

    UAircraftComponent();
    UAircraftComponent(FVTableHelper& Helper);
    virtual ~UAircraftComponent() override;

    /** Authority-only incremental normalized damage. Powertrain, fuel, station, and gear consumers are physical;
     * control-surface damage remains gated until the actuator/control-law stage. */
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft Damage")
    EAircraftDamageReportResult ReportDamageAtBone(FName HitBoneName, float DamageAmount);

    /** Explicit authoritative reset. Recreates the callback under a new epoch and restores visual state. */
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft Damage")
    bool ResetAircraftDamage();
    /** Recreate flight simulation after a latched numerical fault, retaining fuel and damage. */
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft Safety")
    bool RecoverFlightSimulation();

    /** Run and calculate physics directly inside the physics thread for highest accuracy and performance. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Enable Async Physics Thread", EditCondition = "false", DisplayPriority = "0"))
	bool bEnablePhysicsThread = true; //It's always true & irelevant & unused, but I keep it here for future use.

    /** Main aircraft flight configuration asset. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Configuration Asset", meta = (DisplayName = "Flight Configuration Asset", DisplayPriority = "1"))
    TObjectPtr<UFixedWingFlightConfig> FlightConfiguration;

    UPROPERTY(Replicated, Transient)
    FAircraftAnimRate AnimationRates;

    /** Raw aircraft intent latched by authoritative setters and dispatched to physics.
     *  Blueprints read this state via GetRawInput() and domain input getters. */
    UPROPERTY(Replicated)
    FAircraftInput RawAircraftInput;

    /** Authoritative aircraft systems telemetry, accepted ResultInput, and gear output. Replicated to clients.
     *  Blueprints read this state via GetSystemsOutput() and domain output getters. */
    UPROPERTY(ReplicatedUsing = OnRep_AircraftSystemsOutput)
    FAircraftSystemsOutput AircraftSystemsOutput;

    /** Non-replicated local diagnostic records (aero stations, surface queries, wheel trace geometry).
     *  Blueprints read this state via GetLocalDiagnostics(). */
    UPROPERTY(Transient)
    FAircraftLocalDiagnostics LocalDiagnostics;




    /** Physics-thread filtering for steering and left/right hydraulic brake commands. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Vehicle Ground Mechanics", meta = (DisplayName = "Aircraft Gear Control", DisplayPriority = "6"))
    FGearControlSettings GearControlSettings;


    // ── LANDING GEAR SYSTEM ──────────────────────────────────────────────

    /** Master enable for the landing gear wheel simulation system.
     *  When false, JetFlight applies no wheel traces, suspension, friction, steering, or braking forces. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear System", meta = (DisplayName = "Enable Gear System", DisplayPriority = "5"))
    bool bEnableGearSystem = false;

    /** Wheel setup array — maps wheel config to skeleton bones. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear System", meta = (EditCondition = "bEnableGearSystem", DisplayName = "Wheel Configuration Setup"))
    TArray<FAircraftWheelSetup> GearWheelSetups;

    /** Explicit anti-roll links resolved from wheel bone names during gear initialization. Invalid links are skipped with diagnostics; unpaired wheels remain fully supported. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear System", meta = (EditCondition = "bEnableGearSystem", DisplayName = "Anti-Roll Pairs"))
    TArray<FAircraftAntiRollPair> GearAntiRollPairs;

    /** Collision response for wheel suspension traces. */
    UPROPERTY(EditDefaultsOnly, Category = "Landing Gear System", meta = (EditCondition = "bEnableGearSystem", DisplayName = "Wheel Trace Responses"))
    FCollisionResponseContainer GearTraceCollisionResponses;



    /** Enable built-in jet animation logic for this aircraft. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Animation Integration", meta = (DisplayName = "Enable Aircraft Animation", EditCondition = "bSendAnimationRatesToInstance", DisplayPriority = "8"))
    bool bEnableAircraftAnimation = false;

    /** Animation configuration asset used by the jet animation system. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Animation Integration", meta = (DisplayName = "Animation Configuration", EditCondition = "bSendAnimationRatesToInstance && bEnableAircraftAnimation", DisplayPriority = "9"))
    TObjectPtr<UAircraftAnimConfig> AnimationConfiguration = nullptr;







protected:

    virtual void OnRegister() override;
    virtual bool ShouldCreatePhysicsState() const override;
    bool CanCreateGearSystem() const;
    virtual void TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
    virtual void PreReplication(IRepChangedPropertyTracker& ChangedPropertyTracker) override;

private:
    UPROPERTY(Transient) FVector EnvironmentWindOffsetWorldMps=FVector::ZeroVector;

    // Opaque GT-owned constraint storage; callback owns only its simulation state.
    TUniquePtr<FAircraftGearConstraintStorage> GearConstraints;
    TUniquePtr<FAircraftRootBodyPolicy> RootBodyPolicy;
#if WITH_DEV_AUTOMATION_TESTS
    friend class FAircraftSleepPolicyLifecycleTest;
    bool bRejectCallbackRegistrationForTest=false;
#endif

    friend class FAircraftGearAnimationOutputTest;
#if WITH_DEV_AUTOMATION_TESTS
    friend class FAircraftGearAnimationMetadataTest;
#endif
    friend class FAircraftDiagnosticModelTest;
    friend class FAircraftLifecycleSolverTest;
    friend class FAircraftInputSpawnTest;
    friend class FAircraftEngineBroadcastTest;
    friend class FAircraftEngineBroadcastStartupTest;
    friend class FAircraftAirbrakeAnimationTest;
    friend class FAircraftAirbrakeCallbackTest;
    friend class FAircraftAugmentationDetentTest;
    friend class FAircraftDeviceCallbackLoadsTest;
    friend class FAircraftFlapAnimationTest;
    friend class FAircraftFlapCallbackTest;
    friend class FAircraftFuelRecreationTest;
    friend class FAircraftGroundControlInputTest;
    friend class FAircraftInputAPITest;
    friend class FAircraftSolverWorkloadTest;
    friend class FAircraftFuelAPITest;
    friend class FAircraftLifecycleMeshTest;
    friend class FAircraftAuthorityOwnershipTest;
    friend class FAircraftSurfaceDamageReportTest;
    friend class FAircraftTelemetryNetworkTest;
    friend class FAircraftUnassignedDefaultTest;
    friend class FAircraftExplicitConfigurationTest;
    friend class FAircraftNamedLawComponentTest;
    friend class FAircraftBuiltInCheckpointComponentTest;
    friend class FAircraftNativeLawLifetimeTest;
    friend class FAircraftNamedLawNetworkTest;

    virtual void OnCreatePhysicsState() override;
    virtual void OnDestroyPhysicsState() override;

    void SendDataToPhysicsThread();
    void ReceiveDataFromPhysicsThread();
    void InitializeGearWheelsOutput();
    void ClearGearWheelsOutput();
    void ApplyGearPhysicsPacket_GameThread(const FAircraftGearPhysicsPacket& Packet);
    UFUNCTION() void OnRep_AircraftSystemsOutput();

    // Cached mesh pointer to avoid repeated casting every frame.
    mutable TWeakObjectPtr<USkeletalMeshComponent> CachedMesh = nullptr;

    // Refference to the active physics thread required for simulation.
    FAircraftPhysicsAsync* AircraftPhysicsAsync = nullptr;
    TSharedPtr<FAircraftPhysicsConfig> CachedPhysicsConfiguration;
    TSharedPtr<FAircraftPreparedControlLaws> CachedControlLaws;
    TSharedPtr<FAircraftControlLawRuntime> ControlLawRuntime;
    int64 LocalControlLawRequestSequence=0;
    TSharedPtr<FAircraftControlLawCommandState> ControlLawCommands;
    TSharedPtr<FAircraftControlLawRecreationState> ControlLawRecreation;
    bool EnsureControlLawConfiguration_GameThread();
    int32 ResolveControlLawEntry_GameThread(FName EntryName) const;
    bool SetControlLawScalarForEntry_GameThread(FName EntryName,FName Channel,double Value);
    bool SetControlLawSwitchForEntry_GameThread(FName EntryName,FName Channel,bool Value);
    void ApplyControlLawPublication_GameThread(const FAircraftControlLawPublication& Publication,const FAircraftInput& AcceptedInput);
    void RebindControlLawIntent_GameThread(const FAircraftPreparedControlLaws& Candidate);
    void RejectControlLawOperation_GameThread();
    void InitializeNewEngineControls_GameThread(const FAircraftPhysicsConfig& Config);
    uint8 InitializedEngineControlCount = 0;
    uint8 InstalledEngineCount = 0;
    bool EnginePowerStateCommanded[AircraftInputLimits::MaxEngines]{};
    bool EngineThrottleCommanded[AircraftInputLimits::MaxEngines]{};
    TSharedPtr<FAircraftDamageLedger> DamageLedger;
    TSharedPtr<FAircraftFuelLedger> FuelLedger;
    TSharedPtr<FAircraftTrimLedger> TrimLedger;
    FAircraftTrimInput LastSubmittedTrim;
    FAircraftTrimInput PendingTrimAnalog;
    bool PendingTrimAnalogAxes[3]{};
    int32 LastObservedTrimRejection=0;
    void FlushTrimAnalog_GameThread();
    bool SubmitTrimCommand(EAircraftTrimAxis Axis,EAircraftTrimOperation Operation,float Value);
    UFUNCTION(Server, Reliable) void Server_SubmitTrimCommand(EAircraftTrimAxis Axis,EAircraftTrimOperation Operation,float Value);
    void CaptureFuelCheckpoint_GameThread();
    bool QueueFuelOperation_GameThread(EAircraftFuelOperation Operation,int32 Index,float Value);
    bool IsConfiguredFuelTank_GameThread(int32 Index) const;
    int32 ResolveFuelTransferRouteIndex_GameThread(int32 SourceTankIndex, int32 DestTankIndex) const;
    bool IsTankFeedValveOpen_Internal(const FAircraftFuelInput& Fuel, int32 TankIndex) const;
    uint64 ConfigurationRevision=0, AcknowledgedConfigurationRevision=0, SimulationEpoch=0, InputSequence=0, LastOutputStep=0;
    double LastOutputReceiveWorldSeconds=0;
    double LastNetworkPublicationWorldSeconds=-1.0;
    int64 LastNetworkLossTransitionSequence=-1;
    int64 LastNetworkLawTransitionSequence=-1,LastNetworkLawRequestSequence=-1;
    EAircraftControlLawFault LastNetworkLawFault=EAircraftControlLawFault::None;
    EAircraftControlLawFault LastNetworkLawRejection=EAircraftControlLawFault::None;
    int64 LastClientObservedOutputStep=-1;

    // Refference to aircraft animation instance
    UPROPERTY() TObjectPtr<UAircraftAnimationInstance> AircraftAnimInstance = nullptr;

    // Normalized once from the authored setup; reused by every fresh output snapshot.
    TArray<FVector> GearAnimationSuspensionAxes;

    /** Authority-owned signal supplied by a custom support/gear implementation. */
    bool bExternalGroundContact = false;

#if !UE_BUILD_SHIPPING
    /** Accumulated game-thread time since the last periodic diagnostic snapshot. */
    float DiagnosticSnapshotElapsedSeconds = 0.0f;

    void UpdateDiagnosticSnapshotLogging(float DeltaTime);
#endif

public:
#if !UE_BUILD_SHIPPING
    /** Builds a shared non-rendering diagnostic telemetry snapshot model. */
    FAircraftDiagnosticModel BuildDiagnosticModel() const;

    /** Builds formatted diagnostic snapshot string for logging or debug dump. */
    FString BuildDiagnosticSnapshot() const;
#endif
    /** Supplies ground support from a custom raycast/gear system when JetFlight gear is disabled. Authority only. */
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category = "Jet Flight Plugin|State")
    void SetExternalGroundContact(bool bInGroundContact);

    /** Sets the target mesh component directly. */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Mesh")
    void SetMesh(USkeletalMeshComponent* InMesh)
    {
        CachedMesh = InMesh;
        if (InMesh)
        {
            InMesh->bLocalSpaceKinematics = true;
        }
    }

protected:
    /** Sets the active flight configuration asset and syncs the resolved config to the physics thread. */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|State")
    void SetFlightConfiguration(UFixedWingFlightConfig* NewConfiguration);

    bool RebuildPhysicsConfiguration_GameThread(FText& OutError);

public:
    // ── INPUT GETTERS ────────────────────────────────────────────────────

    /** Complete raw pilot/system control snapshot before physics processing. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    const FAircraftInput& GetRawInput() const { return RawAircraftInput; }

    /** Raw flight commands before physics processing. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    const FAircraftFlightInput& GetFlightInput() const { return RawAircraftInput.Flight; }

    /** Raw held trim intent before physics processing. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    const FAircraftTrimInput& GetTrimInput() const { return RawAircraftInput.Flight.Trim; }

    /** Zero-allocation bounds-checked read of one raw engine slot [0..7]; invalid indices return false and clear OutEngineInput. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    bool GetEngineInput(int32 EngineIndex, FAircraftEngineInput& OutEngineInput) const;

    /** Copies all eight raw engine input slots, including pending commands before configuration.
     *  GetInstalledEngineCount() identifies installed engines. Allocates the returned array; prefer GetEngineInput(Index) for per-tick Blueprint graphs. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    TArray<FAircraftEngineInput> GetEngineInputs() const
    {
        TArray<FAircraftEngineInput> Commands;
        Commands.Append(RawAircraftInput.Engines, UE_ARRAY_COUNT(RawAircraftInput.Engines));
        return Commands;
    }

    /** Raw held fuel switch state before physics processing. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    const FAircraftFuelInput& GetFuelInput() const { return RawAircraftInput.Fuel; }

    /** Returns true if the raw tank boost-pump / supply valve bit is open for TankIndex. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    bool IsTankFeedValveOpen(int32 TankIndex) const;

    /** Returns true if the authored directed fuel transfer route SourceTankIndex -> DestTankIndex is enabled in raw input. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    bool IsFuelTransferActive(int32 SourceTankIndex, int32 DestTankIndex) const;

    /** Raw steering, brakes, parking brake and gear retraction before physics processing. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Input")
    const FAircraftGearInput& GetGearInput() const { return RawAircraftInput.Gear; }

    // ── OUTPUT GETTERS ───────────────────────────────────────────────────

    /** Complete consolidated aircraft systems output snapshot. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftSystemsOutput& GetSystemsOutput() const { return AircraftSystemsOutput; }

    /** Latest accepted physics-reported control snapshot, atomically paired with AircraftSystemsOutput. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftInput& GetResultInput() const { return AircraftSystemsOutput.ResultInput; }

    /** Zero-allocation bounds-checked read of one accepted physics engine input slot [0..7]; invalid indices return false and clear OutEngineInput. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    bool GetResultEngineInput(int32 EngineIndex, FAircraftEngineInput& OutEngineInput) const;

    /** Atmospheric state, airspeeds, Mach, altitude, AGL and wind telemetry. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftAirDataOutput& GetAirDataOutput() const { return AircraftSystemsOutput.AirData; }

    /** Aerodynamic AoA/sideslip, G-loads, stall warning and ground-contact telemetry. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftAeroOutput& GetAeroOutput() const { return AircraftSystemsOutput.Aero; }

    /** Flight safety status combining numerical fault and overspeed/buffet telemetry. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftSafetyOutput& GetSafetyOutput() const { return AircraftSystemsOutput.Safety; }

    /** Flight control system, trim and achieved control-surface telemetry. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftControlsOutput& GetControlsOutput() const { return AircraftSystemsOutput.Controls; }

    /** Authoritative mass, fuel inventory, COM, inertia tensor and gravity telemetry. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftMassBalanceOutput& GetMassBalanceOutput() const { return AircraftSystemsOutput.MassBalance; }

    /** Applied physical damage and structural-loss telemetry. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftDamageOutput& GetDamageOutput() const { return AircraftSystemsOutput.Damage; }

    /** Consolidated landing gear output (aggregate state and prepared wheels). */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output")
    const FAircraftGearOutput& GetGearOutput() const { return AircraftSystemsOutput.Gear; }

    /** Published active/requested control-law identity, transitions and fault status. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Control Law")
    const FAircraftControlLawStatus& GetControlLawStatus() const { return AircraftSystemsOutput.ControlLaw; }

    /** Currently active control-law entry name published by physics. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Control Law")
    FName GetActiveControlLaw() const { return AircraftSystemsOutput.ControlLaw.Identity.ActiveEntry; }

    /** Authoritative applied trim output across pitch, roll and rudder axes. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Controls")
    const FAircraftTrimOutput& GetTrimOutput() const { return AircraftSystemsOutput.Controls.Trim; }

    /** Physical control-surface actuator telemetry in authored surface order. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Controls")
    const TArray<FAircraftSurfaceOutput>& GetControlSurfaceOutputs() const { return AircraftSystemsOutput.Controls.Surfaces; }

    /** Reads one published control surface by array index; invalid indices return false and clear OutSurface. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Controls")
    bool GetControlSurfaceOutput(int32 SurfaceIndex, FAircraftSurfaceOutput& OutSurface) const;

    /** Finds one published control surface by authored SurfaceId; missing IDs return false and clear OutSurface. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Controls")
    bool FindControlSurfaceOutputById(int32 SurfaceId, FAircraftSurfaceOutput& OutSurface) const;

    /** Auxiliary aerodynamic device (spoiler/speedbrake/slat) telemetry in authored order. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Controls")
    const TArray<FAircraftAeroDeviceOutput>& GetAeroDeviceOutputs() const { return AircraftSystemsOutput.AeroDevices; }

    /** Reads one published aerodynamic device by array index; invalid indices return false and clear OutDevice. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Controls")
    bool GetAeroDeviceOutput(int32 DeviceIndex, FAircraftAeroDeviceOutput& OutDevice) const;

    /** Finds one published aerodynamic device by authored DeviceId; missing IDs return false and clear OutDevice. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Controls")
    bool FindAeroDeviceOutputById(int32 DeviceId, FAircraftAeroDeviceOutput& OutDevice) const;

    /** Engine telemetry in authored Engines array order; detached entries retain their index. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Propulsion")
    const TArray<FAircraftEngineOutput>& GetEngineOutputs() const { return AircraftSystemsOutput.Engines; }

    /** Reads one published engine by array index; invalid indices return false and clear OutEngine. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Propulsion")
    bool GetEngineOutput(int32 EngineIndex, FAircraftEngineOutput& OutEngine) const;

    /** Reads one tank's published fuel mass in kilograms by authored tank index; invalid indices return false and zero OutFuelMassKg. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Fuel")
    bool GetFuelTankMass(int32 TankIndex, float& OutFuelMassKg) const;

    /** Returns true if the accepted physics tank boost-pump / supply valve bit is open for TankIndex. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Fuel")
    bool IsResultTankFeedValveOpen(int32 TankIndex) const;

    /** Returns true if the authored directed fuel transfer route SourceTankIndex -> DestTankIndex is active in accepted physics input. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Fuel")
    bool IsResultFuelTransferActive(int32 SourceTankIndex, int32 DestTankIndex) const;

    /** Every prepared landing-gear wheel output in setup/index order. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Gear")
    const TArray<FAircraftWheelOutput>& GetGearWheelsOutput() const { return AircraftSystemsOutput.Gear.Wheels; }

    /** Reads one prepared landing-gear wheel by setup/index order; invalid indices return false and clear OutWheel. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Gear")
    bool GetGearWheelOutput(int32 WheelIndex, FAircraftWheelOutput& OutWheel) const;

    /** Returns true if accepted physical damage reports aerodynamic station StationIndex as severed. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Damage")
    bool IsAeroStationSevered(int32 StationIndex) const;

    /** Returns true if accepted physical damage reports control surface SurfaceIndex as lost. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Damage")
    bool IsControlSurfaceLost(int32 SurfaceIndex) const;

    /** Returns true if accepted physical damage reports engine EngineIndex as detached. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Damage")
    bool IsEngineDetached(int32 EngineIndex) const;

    /** Returns true if accepted physical damage reports fuel tank TankIndex as lost. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Damage")
    bool IsFuelTankLost(int32 TankIndex) const;

    /** Returns true if accepted physical damage reports landing gear WheelIndex as lost. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Output|Damage")
    bool IsLandingGearLost(int32 WheelIndex) const;

    // ── STATE & CONFIGURATION GETTERS ────────────────────────────────────

    /** Returns true once at least one valid physics simulation output snapshot has been accepted. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    bool HasValidOutput() const { return AircraftSystemsOutput.SimulationEpoch > 0 && AircraftSystemsOutput.SimulationStep > 0; }

    /** Returns authoritative ground-contact state (from wheel contact, or chassis/custom fallback when gear is disabled). */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    bool IsOnGround() const { return AircraftSystemsOutput.Aero.bHasGroundContact; }

    /** Returns true if the flight simulation has latched a numerical fault requiring recovery. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    bool HasNumericalFault() const { return AircraftSystemsOutput.Safety.NumericalFault != EAircraftNumericalFault::None; }

    /** Validated installed engine count from configuration (or replicated engine output count on proxies). */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    int32 GetInstalledEngineCount() const
    {
        return InstalledEngineCount > 0 ? int32(InstalledEngineCount) : AircraftSystemsOutput.Engines.Num();
    }

    /** Configured fuel tank count from baked/authored configuration (or replicated tank telemetry count on proxies). */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    int32 GetConfiguredFuelTankCount() const;

    /** Configured active landing-gear wheel count (0 when the gear system is disabled). */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    int32 GetConfiguredWheelCount() const { return bEnableGearSystem ? GearWheelSetups.Num() : 0; }

    /** Returns true if the landing gear system is enabled and has wheel setups. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    bool IsGearSystemEnabled() const { return bEnableGearSystem && GearWheelSetups.Num() > 0; }

    /** Returns the active aircraft flight configuration asset. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State")
    UFixedWingFlightConfig* GetFlightConfiguration() const { return FlightConfiguration; }

    /** Returns the configured wheel setups (C++ configuration access). */
    const TArray<FAircraftWheelSetup>& GetGearWheelSetups() const { return GearWheelSetups; }

    /** Returns the authority-owned world wind offset added before spatial shear, in m/s. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|State", meta = (DisplayName = "Get Environment Wind Offset (m/s)"))
    FVector GetEnvironmentWindOffsetWorldMps() const { return EnvironmentWindOffsetWorldMps; }

    /** Resolves and returns the simulated aircraft skeletal mesh component. */
    UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Aircraft|State")
    USkeletalMeshComponent* GetMesh() const;
    virtual USkeletalMeshComponent* GetMesh_Implementation() const;

    // ── DIAGNOSTICS & ANIMATION GETTERS ──────────────────────────────────

    /** Non-replicated local diagnostics (aero stations, surface query counters, gear trace geometry). */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Diagnostics")
    const FAircraftLocalDiagnostics& GetLocalDiagnostics() const { return LocalDiagnostics; }

    /** Returns true if built-in aircraft animation integration is enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation")
    bool IsAircraftAnimationEnabled() const { return bEnableAircraftAnimation; }

    /** Returns the assigned aircraft animation configuration data asset. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation")
    UAircraftAnimConfig* GetAircraftAnimationConfiguration() const { return AnimationConfiguration; }

    /** Returns the cached aircraft animation instance bound to the skeletal mesh. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation")
    UAircraftAnimationInstance* GetAircraftAnimationInstance() const { return AircraftAnimInstance; }

    /** Returns the current animation rates snapshot used by the animation instance without copying. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Animation")
    const FAircraftAnimRate& GetAircraftAnimationRates() const { return AnimationRates; }

public:

    /**
     * Applies to Turbofan, Turbojet, Turboprop and PistonProp engines.
     * Signed power lever [-1,1]: zero is idle; negative values request reverse only on configured reverse-capable hardware, subject to interlocks.
     * Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetThrottleInput(float Throttle, int32 Index);

    /**
     * Applies to Turbofan and Turbojet engines with bHasAfterburner enabled; Turboprop and PistonProp engines ignore this demand.
     * Continuous reheat demand [0,1], subject to throttle, core-speed, fuel, nozzle and reverse interlocks.
     * Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetEngineAfterburner(float Afterburner, int32 Index);

    /**
     * Applies to Turbofan, Turbojet, Turboprop and PistonProp engines.
     * Independently commands the starter, ignition and fuel cutoff; physical startup and starter-disengagement interlocks still apply.
     * Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetEnginePowerState(bool bStarter, bool bIgnition, bool bCutoff, int32 Index);

    /**
     * Applies to any engine type (Turbofan, Turbojet, Turboprop or PistonProp) with nonzero mounted vector limits.
     * Mount-local pitch/yaw requests [-1,1] scale by MaximumVectorPitchRadians/MaximumVectorYawRadians; zero limits give no deflection.
     * Arcade body-forward thrust alignment bypasses vectoring. Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetThrustVector(float Pitch, float Yaw, int32 Index);

    /**
     * Applies only to PistonProp engines; Turbofan, Turbojet and Turboprop engines ignore mixture.
     * Mixture lever [0,1]; zero cuts combustion.
     * Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetEngineMixture(float Mixture, int32 Index);

    /**
     * Applies to Turboprop and PistonProp engines; Turbofan and Turbojet engines ignore propeller commands.
     * Sets RPM [0,1] of rated RPM, manual pitch [-1,1] across forward stops, and feather together.
     * The configured governor/manual/fixed-pitch mode selects the applicable lever; feather takes priority over reverse and normal pitch control.
     * Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetPropellerControl(int32 Index, float TargetRPM, float ManualPitch, bool bFeather = false);

    /**
     * Applies to Turboprop and PistonProp engines with a constant-speed governor (ConstantSpeed or bConstantSpeedPropeller).
     * Governor demand [0,1] of rated RPM; manual/fixed-pitch propellers without a governor and jet engines ignore it.
     * Leaves manual pitch and feather unchanged. Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetPropellerRPM(float TargetRPM, int32 Index);

    /**
     * Applies to Turboprop and PistonProp engines in ManualVariable mode with the constant-speed governor disabled.
     * Manual pitch [-1,1] maps across authored forward stops; constant-speed/fixed-pitch propellers and jet engines ignore it.
     * Leaves RPM and feather unchanged. Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetPropellerPitch(float ManualPitch, int32 Index);

    /**
     * Applies to Turboprop and PistonProp engines using their authored feather pitch and pitch slew; Turbofan and Turbojet engines ignore it.
     * Feather takes priority over reverse and normal governor/manual pitch control; leaves RPM and manual pitch requests unchanged.
     * Index selects one engine slot, or -2 for all installed engines; -1 is invalid. Broadcast requires a validated configuration.
     */
    UFUNCTION(BlueprintCallable, Category="Flight Control|Engines")
    void SetPropellerFeather(bool bFeather, int32 Index);

    /** Enables or disables one authored fuel-transfer edge (0..31). */
    /** Sets attached-tank fuel mass in kg, clamped to capacity. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void SetFuelTankMass(int32 Index,float Mass);
    /** Sets every attached tank to a capacity fraction, clamped to [0,1]. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void RefuelAllTanks(float Level=1.0f);
    /** Removes this slot's fuel and attachment; hardware and mesh changes are separate. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void JettisonFuelTank(int32 Index);
    /** Attaches an absent tank empty. Does not repair damage or empty an attached tank. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void AttachFuelTank(int32 Index);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void SetTankFeedValve(int32 TankIndex,bool bOpen);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void SetCrossfeedValve(bool bOpen);
    /** Controls one authored directed route; never creates plumbing. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void SetFuelTransfer(int32 SourceTankIndex,int32 DestTankIndex,bool bActive);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Fuel") void SetFuelDump(bool bDumping);

    /** Sets pitch axis [-1.0 to 1.0]. +1 pulls the nose up. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Pitch Input"))
    void SetPitchInput(float Pitch);

    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool SetTrimPosition(EAircraftTrimAxis Axis,float Position);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool SetTrimRate(EAircraftTrimAxis Axis,float Rate);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool AdjustTrim(EAircraftTrimAxis Axis,float Delta);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool StepTrim(EAircraftTrimAxis Axis,float Direction);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool ResetTrim(EAircraftTrimAxis Axis);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") void StopAllTrimInputs();
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool SetPitchTrimInput(float Position) { return SetTrimPosition(EAircraftTrimAxis::Pitch,Position); }
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool SetRollTrimInput(float Position) { return SetTrimPosition(EAircraftTrimAxis::Roll,Position); }
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") bool SetRudderTrimInput(float Position) { return SetTrimPosition(EAircraftTrimAxis::Rudder,Position); }
    /** Client return means submitted; authoritative queue rejection is reported separately. */
    UPROPERTY(Replicated, BlueprintReadOnly, Category="Aircraft|Trim") int32 TrimTransportRejectedOperations=0;


    /** Sets roll axis [-1.0 to 1.0]. +1 drops the right wing down. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Roll Input"))
    void SetRollInput(float Roll);

    /** Sets yaw axis [-1.0 to 1.0]. +1 yaws the nose to the right. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Yaw Input"))
    void SetYawInput(float Yaw);

    /** Requests a prepared named entry. Client true means submitted; PT activation may reject it. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Control Law") bool SetControlLaw(FName EntryName);
    /** Clears the override and explicitly requests the current default, including fault recovery. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Control Law") bool ClearControlLawOverride();
    /** Targets the requested entry, or the default when no override is requested. Held per entry. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Control Law") bool SetControlLawScalar(FName Channel,double Value);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Control Law") bool SetControlLawSwitch(FName Channel,bool Value);
    /** Authority-only rebake of the assigned aircraft and law configuration. */
    UFUNCTION(BlueprintCallable, Category="Aircraft|Control Law") bool RebuildControlLawConfiguration(FText& OutError);
    /** Reads the physics-accepted built-in control-law tuning and authority curve tables on GT.
     * Returns false if telemetry/revision is unavailable or the active entry is a custom non-built-in provider. */
    bool GetPublishedBuiltInControlLawObservation(
        FAircraftBuiltInLawObservation& OutObservation, FString* OutUnavailableReason = nullptr) const;
    /** Reads the currently prepared default control-law identity on GT without exposing evaluator pointers or payloads. */
    bool GetPreparedControlLawIdentity(int64& OutRevision, FName& OutDefaultEntry, FGuid& OutDefaultProviderId) const;
    /** Named pilot intent; None means the default entry. Does not claim activation succeeded. */
    UPROPERTY(Replicated, BlueprintReadOnly, Category="Aircraft|Control Law") FName RequestedControlLaw;
    /** Authority validation failures. Activation failures are in GetControlLawStatus. */
    UPROPERTY(Replicated, BlueprintReadOnly, Category="Aircraft|Control Law") int32 ControlLawRejectedOperations=0;

    /** Sets toe-brake request [0.0 to 1.0] for the selected side (Left, Right, or Both). */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Wheel Brake Input"))
    void SetWheelBrakeInput(float Brake, EGearBrakeSide Side = EGearBrakeSide::Both);

    /** Sets the latched parking brake. Parking requests full pressure on both brake circuits. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Parking Brake Input"))
    void SetParkingBrakeInput(bool bEnabled);

    /** Sets flap deployment [0.0 to 1.0]. 0 is retracted, 1 is fully extended. */
    UFUNCTION(BlueprintCallable, Category = "Surfaces Control", meta = (DisplayName = "Set Flap Input"))
    void SetFlapInput(float Flap);

    /** Sets speed/air brake [0.0 to 1.0]. 0 is stowed, 1 is fully deployed. */
    UFUNCTION(BlueprintCallable, Category = "Surfaces Control", meta = (DisplayName = "Set Air Brake Input"))
    void SetAirBrakeInput(float AirBrake);

    /** Controls landing gear. True = UP (retracted), False = DOWN (deployed). */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Gear Retraction"))
    void SetGearRetraction(bool bRetracted);

    /** Sets ground steering [-1.0 to 1.0]. +1 steers right. Separate from rudder. */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Steering Input"))
    void SetSteeringInput(float Steering);

protected:

    // INPUT SERVER RPCs (INPUT IS FULLY REPLICATED)
    UFUNCTION(Server, Unreliable) void Server_SetThrottleInput(float Throttle, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetEngineAfterburner(float Afterburner, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetEnginePowerState(bool bStarter, bool bIgnition, bool bCutoff, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetThrustVector(float Pitch, float Yaw, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetEngineMixture(float Mixture, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetPropellerControl(int32 Index, float TargetRPM, float ManualPitch, bool bFeather);
    UFUNCTION(Server, Reliable) void Server_SetPropellerRPM(float TargetRPM, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetPropellerPitch(float ManualPitch, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetPropellerFeather(bool bFeather, int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetFuelTankMass(int32 Index,float Mass);
    UFUNCTION(Server, Reliable) void Server_RefuelAllTanks(float Level);
    UFUNCTION(Server, Reliable) void Server_JettisonFuelTank(int32 Index);
    UFUNCTION(Server, Reliable) void Server_AttachFuelTank(int32 Index);
    UFUNCTION(Server, Reliable) void Server_SetTankFeedValve(int32 TankIndex,bool bOpen);
    UFUNCTION(Server, Reliable) void Server_SetCrossfeedValve(bool bOpen);
    UFUNCTION(Server, Reliable) void Server_SetFuelTransfer(int32 SourceTankIndex,int32 DestTankIndex,bool bActive);
    UFUNCTION(Server, Reliable) void Server_SetFuelDump(bool bDumping);
    UFUNCTION(Server, Unreliable) void Server_SetPitchInput(float Pitch);
    UFUNCTION(Server, Unreliable) void Server_SetRollInput(float Roll);
    UFUNCTION(Server, Unreliable) void Server_SetYawInput(float Yaw);
    UFUNCTION(Server, Reliable) void Server_SetControlLaw(FName EntryName,int64 ClientSequence=0);
    UFUNCTION(Server, Reliable) void Server_ClearControlLawOverride(int64 ClientSequence=0);
    UFUNCTION(Client, Reliable) void Client_ConfirmControlLawIntent(FName AcceptedEntry,int64 ClientSequence);
    UFUNCTION(Server, Reliable) void Server_SetControlLawScalar(FName EntryName,FName Channel,double Value);
    UFUNCTION(Server, Reliable) void Server_SetControlLawSwitch(FName EntryName,FName Channel,bool Value);
    UFUNCTION(Server, Unreliable) void Server_SetWheelBrakeInput(float Brake, EGearBrakeSide Side);
    UFUNCTION(Server, Reliable) void Server_SetParkingBrakeInput(bool bEnabled);
    UFUNCTION(Server, Reliable) void Server_SetFlapInput(float Flap);
    UFUNCTION(Server, Reliable) void Server_SetAirBrakeInput(float AirBrake);
    UFUNCTION(Server, Reliable) void Server_SetGearRetraction(bool bRetracted);
    UFUNCTION(Server, Unreliable) void Server_SetSteeringInput(float Steering);


public:
    /** Handles aircraft rates interpolation logic. */
    void HandleAircraftAnimationRates(float DeltaSeconds);

    /** Compatibility alias. */
    FORCEINLINE void HandleAicraftAnimationRates(float DeltaSeconds) { HandleAircraftAnimationRates(DeltaSeconds); }

    /** Prints an error message to the console. */
    void PrintError(FString ErrorText);

    /** Delegate handle for tracking skeletal mesh physics state recreations (e.g. in editor Simulate mode). */
    FDelegateHandle MeshOnPhysicsStateChangeHandle;



    /** Callback invoked when the target mesh recreates its physics state. */
    void OnMeshPhysicsCreated();

    public:



    /** Enables non-shipping HUD diagnostics, detailed telemetry requests, 3D gear traces, and optional logging. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug", meta = (DisplayName = "Enable Debug Mode"))
    bool bEnableDebugMode = true;

    /** Shows the flight dynamics, pilot inputs, systems, and status window. UI only; does not filter logs. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug|Windows",
        meta = (DisplayName = "Show Flight System Debug", EditCondition = "bEnableDebugMode"))
    bool bShowFlightSystemDebug = true;

    /** Shows the gear overview and per-wheel window. UI only; does not filter logs or 3D traces. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug|Windows",
        meta = (DisplayName = "Show Gear System Debug", EditCondition = "bEnableDebugMode"))
    bool bShowGearSystemDebug = true;

    /** Shows the simulated mesh world motion and rigid-body mass window. UI only; does not filter logs. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug|Windows",
        meta = (DisplayName = "Show Simulated Body Debug", EditCondition = "bEnableDebugMode"))
    bool bShowSimulatedBodyDebug = true;

    /** Shows applied controls, mass, damage, surfaces, and stations. UI only; does not filter logs. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug|Windows",
        meta = (DisplayName = "Show Applied State Debug", EditCondition = "bEnableDebugMode"))
    bool bShowAppliedStateDebug = true;

    /** Shows per-engine shaft, fuel, thermal, oil, propeller, reverser and status telemetry. UI only; does not filter logs. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug|Windows",
        meta = (DisplayName = "Show Engine Debug", EditCondition = "bEnableDebugMode"))
    bool bShowEngineDebug = true;

    /** Writes every diagnostic section to the Output Log, regardless of window visibility. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug|Logging",
        meta = (DisplayName = "Log Diagnostic Snapshots", EditCondition = "bEnableDebugMode"))
    bool bLogDiagnosticSnapshots = false;

    /** Time between diagnostic snapshots. Logging is evaluated on the game thread, never per physics substep. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Debug|Logging",
        meta = (DisplayName = "Diagnostic Snapshot Interval", Units = "s", ClampMin = "0.1", UIMin = "0.1",
            EditCondition = "bEnableDebugMode && bLogDiagnosticSnapshots"))
    float DiagnosticSnapshotInterval = 1.0f;

    /** Draws 3D visual debug lines, contact points, and wheel shapes when bEnableDebugMode is true. */
    void DrawGearDebugTraces();

#if !UE_BUILD_SHIPPING
    virtual void DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos);
#endif

};
