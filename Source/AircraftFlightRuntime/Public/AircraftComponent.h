// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Discord:  https://discord.gg/QpPPfh6WVn
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "AircraftDataTypes.h"
#include "FlightConfiguration.h"
#include "UObject/ObjectMacros.h"
#include "AnimationConfiguration.h"
#include "AircraftGearSystem.h"
#include "AircraftDiagnosticTypes.h"

#include "Chaos/SimCallbackObject.h"
#include "Chaos/PBDRigidParticles.h"
#include "Chaos/PhysicsObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"


#include "AircraftComponent.generated.h"

class UAircraftAnimationInstance;
class UCanvas;
class FDebugDisplayInfo;
struct FPropertyChangedEvent;


/** Complete consolidated aircraft systems output structure. Replicated to clients. */
USTRUCT(BlueprintType)
struct FAircraftSystemsOutput
{
    GENERATED_BODY()

    void Reset()
    {
        FlightAeroOutput = FFlightAeroOutput{};
        FlightControlOutput = FFlightControlInput{};
        PhysicsOutput = FAircraftPhysicsOutput{};
        GearWheelsOutput.Reset();
    }

    /** Flight aerodynamic and atmospheric telemetry output from the simulation. */
    UPROPERTY(BlueprintReadOnly, Category = "Flight Aero Output", meta = (DisplayName = "Flight Aero Output"))
    FFlightAeroOutput FlightAeroOutput;

    /** Sanitized and processed control input snapshot applied by the physics thread. */
    UPROPERTY(BlueprintReadOnly, Category = "Flight Control Output", meta = (DisplayName = "Flight Control Output"))
    FFlightControlInput FlightControlOutput;

    /** Authoritative Chaos rigid-body physics state. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Physics Output", meta = (DisplayName = "Physics Output"))
    FAircraftPhysicsOutput PhysicsOutput;

    /** Prepared wheel transforms and scalar telemetry for built-in or custom Animation Blueprints. */
    UPROPERTY(BlueprintReadOnly, Category = "Gear Wheels Output", meta = (DisplayName = "Gear Wheels Output"))
    TArray<FGearWheelOutput> GearWheelsOutput;
};

/* Data sent to the physics thread from game thread */
struct FAircraftAsyncInput : public Chaos::FSimCallbackInput {

    void Reset()
    {
        FlightControl_Internal = FFlightControlInput{};
        GearFBWCommand = FGearFBWCommand{};
        bGearSystemEnabled = false;
        GearControlSettings_Internal = FGearControlSettings{};
        bExternalGroundContact = false;
    }

    FFlightControlInput FlightControl_Internal;
    FFlightConfiguration FlightConfiguration_Internal; // NEVER ADD IN RESET

    // Gear system input — only used when bGearSystemEnabled = true
    FGearFBWCommand GearFBWCommand;
    bool bGearSystemEnabled = false;
    FGearControlSettings GearControlSettings_Internal;
    bool bExternalGroundContact = false;
};

/* Data sent from the physics thread to the game thread */
struct FAircraftAsyncOutput : public Chaos::FSimCallbackOutput {

    void Reset()
    {
        AircraftSystemsOutput_Internal.Reset();
        GearResultOutput_Internal.Reset();
    }

    FAircraftSystemsOutput AircraftSystemsOutput_Internal;

    // Gear system output — only populated when bGearSystemEnabled = true
    FGearResultOutput GearResultOutput_Internal;
};

/* Physics thread class that apply & calculate flight forces using game thread data. */
class FAircraftPhysicsAsync : public Chaos::TSimCallbackObject<FAircraftAsyncInput, FAircraftAsyncOutput,
(Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)> {
public:

    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr; // filled in game thread in PostInitializeComponents Btw

    virtual void OnPostInitialize_Internal() override;

    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override;

    /** Main physics tick — applies all aerodynamic forces and torques. */
    virtual void OnPreSimulate_Internal() override;

    /** Syncs Chaos body properties that depend on the active flight configuration. Physics thread only. */
    static void SyncRigidParticleFlightConfiguration(Chaos::FPBDRigidParticleHandle* Particle, const FFlightConfiguration& Configuration);

    /** Accessor for the particle handle — safe to call from external threads (External suffix). */
    Chaos::FPBDRigidParticleHandle* GetRigidParticle_External() const { return RigidParticle; }

    /** Gear system simulation — owned by this callback, created on game thread. */
    TUniquePtr<FAircraftGearSimulation> GearSimulation;

    /** World pointer for physics traces — set on game thread in OnCreatePhysicsState. */
    TWeakObjectPtr<UWorld> World;

private:

    /** Handle to the Chaos rigid particle being simulated. Acquired in OnPostInitialize_Internal(). */
    Chaos::FPBDRigidParticleHandle* RigidParticle = nullptr;

    /** Spooled throttle, lags toward ThrottleInput at ThrottleSpoolRate [1/s]. */
    float CurrentThrottle = 0.f;

    /** Smoothed stall intensity [0, 1]. Drives FFlightOutput::StallIntensity. */
    float CurrentStallIntensity = 0.f;

    /**
     * Continuous phase accumulators [0, 2π) for stall buffet oscillation.
     * Incremented each substep by 2π × freq × Dt, wrapped at 2π.
     * Wrapping at 2π is always an exact oscillation period — no discontinuity.
     */
    float BuffetRollPhase = 0.f;
    float BuffetPitchPhase = 0.f;

    /** Scale applied only to the flight controller's yaw-rate feedback term. */
    float GroundYawDamperScale = 1.f;

    /** Persistent unshaped command and applied pressures owned by the authoritative callback. */
    float CurrentSteeringCommand = 0.f;
    float AppliedSteeringCommand = 0.f;
    float AppliedLeftBrakePressure = 0.f;
    float AppliedRightBrakePressure = 0.f;

    /** Keeps fallback chassis contact stable across a brief collision-manifold gap. */
    float FallbackGroundContactGraceRemaining = 0.f;

    bool HasSupportingChaosContact() const;

    float ComputeAirDensity(float AltM, float RhoSeaLevel) const;
    float ShapeInput(float Input, float Exponent) const;
    float ComputeStallFactor(float AoADeg, float OnsetDeg,
                             float FullDeg, float RetainFraction) const;
    float ComputeAxisAuthority(const FRuntimeFloatCurve& Curve, float Airspeed,
                               float DynPressure, float RefDynPressure,
                               float SpeedFactor) const;
};


UCLASS()
class AIRCRAFTFLIGHTRUNTIME_API UAircraftComponent : public UActorComponent
{
    GENERATED_BODY()

public:

    UAircraftComponent();

    /** Run and calculate physics directly inside the physics thread for highest accuracy and performance. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Enable Async Physics Thread", EditCondition = "false", DisplayPriority = "0"))
	bool bEnablePhysicsThread = true; //It's always true & irelevant & unused, but I keep it here for future use.

    /** Main aircraft flight configuration asset. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Configuration Asset", meta = (DisplayName = "Flight Configuration Asset", DisplayPriority = "1"))
    TObjectPtr<UFixedWingFlightConfig> FlightConfiguration;

    /** Rigid-body mass, inertia scaling, and center of mass configuration. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Physics Properties"))
    FAircraftPhysicsProperties PhysicsProperties;

    UPROPERTY(Replicated, Transient)
    FAircraftAnimRate AnimationRates;

    /** Authoritative aircraft systems telemetry, applied inputs, and gear wheel output. Replicated to clients. */
    UPROPERTY(Replicated, BlueprintReadOnly, Category = "Flight Output", meta = (DisplayName = "Aircraft Systems Output"))
    FAircraftSystemsOutput AircraftSystemsOutput;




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
    virtual void AsyncPhysicsTickComponent(float DeltaTime, float SimTime) override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

private:

    friend class FAircraftGearAnimationOutputTest;
    friend class FAircraftDiagnosticModelTest;

    virtual void OnCreatePhysicsState() override;
    virtual void OnDestroyPhysicsState() override;

    void SendDataToPhysicsThread();
    void ReceiveDataFromPhysicsThread();
    void InitializeGearWheelsOutput();
    TArray<FGearWheelOutput> CalculateGearWheelsOutput();
    void ClearGearWheelsOutput();

    // Cached mesh pointer to avoid repeated casting every frame.
    mutable TWeakObjectPtr<USkeletalMeshComponent> CachedMesh = nullptr;

    // Refference to the active physics thread required for simulation.
    FAircraftPhysicsAsync* AircraftPhysicsAsync = nullptr;

    // Refference to aircraft animation instance
    UPROPERTY() TObjectPtr<UAircraftAnimationInstance> AircraftAnimInstance = nullptr;

    // Gear system output — received from physics thread
    FGearResultOutput GearInternalOutput;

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
    /** Returns true if the gear system is enabled and has wheel setups. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Gear System")
    bool IsGearSystemEnabled() const { return bEnableGearSystem && GearWheelSetups.Num() > 0; }

    /** Returns the current gear system output (from physics thread). */
    const FGearResultOutput& GetGearOutput() const { return GearInternalOutput; }

    /** Returns the configured wheel setups. */
    const TArray<FAircraftWheelSetup>& GetGearWheelSetups() const { return GearWheelSetups; }

    /** Supplies ground support from a custom raycast/gear system when JetFlight gear is disabled. Authority only. */
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category = "Jet Flight Plugin|State")
    void SetExternalGroundContact(bool bInGroundContact);







public:
    UFUNCTION(BlueprintNativeEvent, BlueprintCallable, Category = "Jet Flight Plugin|Mesh")
    USkeletalMeshComponent* GetMesh() const;
    virtual USkeletalMeshComponent* GetMesh_Implementation() const;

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


    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Physics")
    void SetPhysicsProperties(const FAircraftPhysicsProperties& NewProperties);

    /** Sets the active flight configuration asset and syncs the resolved config to the physics thread. */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|State")
    void SetFlightConfiguration(UFixedWingFlightConfig* NewConfiguration, bool bPhysicsThread = true);


    /** Returns the aircraft flight configuration asset. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    UFixedWingFlightConfig* GetFlightConfiguration() const { return FlightConfiguration; }

    /* Player main inputs structure fully replicated & filled by input functions. */
    UPROPERTY(Replicated, BlueprintReadOnly, Category = "Flight Control")
    FFlightControlInput FlightControlInput;

public:
    /** Returns the current raw flight control input. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Input", meta = (DisplayName = "Get Raw Flight Control Input"))
    FFlightControlInput GetRawFlightControlInput() const { return FlightControlInput; }

    /** Returns the flight aerodynamic telemetry output structure. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output", meta = (DisplayName = "Get Flight Aerodynamic Output"))
    const FFlightAeroOutput& GetFlightAeroOutput() const { return AircraftSystemsOutput.FlightAeroOutput; }

    /** Returns the applied control input snapshot computed by the physics simulation. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output")
    const FFlightControlInput& GetFlightControlOutput() const { return AircraftSystemsOutput.FlightControlOutput; }

    /** Returns the authoritative rigid-body physics output from the Chaos solver particle. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output", meta = (DisplayName = "Get Aircraft Physics Output"))
    const FAircraftPhysicsOutput& GetPhysicsOutput() const { return AircraftSystemsOutput.PhysicsOutput; }

public:

    /** Sets engine throttle [0.0 to 1.0]. No effect if the engine is OFF. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Throttle Input"))
    void SetThrottleInput(float Throttle);

    /** Sets pitch axis [-1.0 to 1.0]. +1 pulls the nose up. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Pitch Input"))
    void SetPitchInput(float Pitch);

    /** Sets roll axis [-1.0 to 1.0]. +1 drops the right wing down. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Roll Input"))
    void SetRollInput(float Roll);

    /** Sets yaw axis [-1.0 to 1.0]. +1 yaws the nose to the right. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Yaw Input"))
    void SetYawInput(float Yaw);

    /** Sets toe-brake request [0.0 to 1.0] for the selected side (Left, Right, or Both). */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Wheel Brake Input"))
    void SetWheelBrakeInput(float Brake, EGearBrakeSide Side = EGearBrakeSide::Both);

    /** Sets independent left and right toe-brake requests [0.0 to 1.0]. Dedicated dual-axis setter for differential brake pedals. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Differential Wheel Brake Inputs"))
    void SetDifferentialWheelBrakeInputs(float LeftBrake, float RightBrake);

    /** Sets the latched parking brake. Parking requests full pressure on both brake circuits. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Parking Brake Input"))
    void SetParkingBrakeInput(bool bEnabled);

    /** Sets flap deployment [0.0 to 1.0]. 0 is retracted, 1 is fully extended. */
    UFUNCTION(BlueprintCallable, Category = "Surfaces Control", meta = (DisplayName = "Set Flap Input"))
    void SetFlapInput(float Flap);

    /** Sets speed/air brake [0.0 to 1.0]. 0 is stowed, 1 is fully deployed. */
    UFUNCTION(BlueprintCallable, Category = "Surfaces Control", meta = (DisplayName = "Set Air Brake Input"))
    void SetAirBrakeInput(float AirBrake);

    /** Toggles main engine power. True = Enabled (thrust active), False = Disabled. */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Engine Toggle Input"))
    void SetEngineToggleInput(bool bEnabled);

    /** Controls landing gear. True = UP (retracted), False = DOWN (deployed). */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Gear Retraction Input"))
    void SetGearRetractionInput(bool bRetracted);

    /** Toggles afterburner thrust multiplier. True = Lit, False = Dry thrust. */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Afterburner Input"))
    void SetAfterburnerInput(bool bActivate);

    /** Sets ground steering [-1.0 to 1.0]. +1 steers right. Separate from rudder. */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Steering Input"))
    void SetSteeringInput(float Steering);

protected:

    // INPUT SERVER RPCs (INPUT IS FULLY REPLICATED)
    UFUNCTION(Server, Unreliable) void Server_SetThrottleInput(float Throttle);
    UFUNCTION(Server, Unreliable) void Server_SetPitchInput(float Pitch);
    UFUNCTION(Server, Unreliable) void Server_SetRollInput(float Roll);
    UFUNCTION(Server, Unreliable) void Server_SetYawInput(float Yaw);
    UFUNCTION(Server, Unreliable) void Server_SetWheelBrakeInputs(float LeftBrake, float RightBrake);
    UFUNCTION(Server, Reliable) void Server_SetParkingBrakeInput(bool bEnabled);
    UFUNCTION(Server, Unreliable) void Server_SetFlapInput(float Flap);
    UFUNCTION(Server, Unreliable) void Server_SetAirBrakeInput(float AirBrake);
    UFUNCTION(Server, Reliable) void Server_SetEngineToggleInput(bool bEnabled);
    UFUNCTION(Server, Reliable) void Server_SetGearRetractionInput(bool bRetracted);
    UFUNCTION(Server, Reliable) void Server_SetAfterburnerInput(bool bActivate);
    UFUNCTION(Server, Unreliable) void Server_SetSteeringInput(float Steering);


public:
    // JET LIBRARY - AIRCRAFT ANIMATION

    /** Returns the aircraft animation instance. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    UAircraftAnimationInstance* GetAircraftAnimationInstance() const { return AircraftAnimInstance; }

    /* Return the current animation rates used in the anime instance.*/
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    FAircraftAnimRate GetAircraftAnimationRates() const { return AnimationRates; }

    /** Returns every configured wheel result in setup/index order. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Gear Animation",
        meta = (DisplayName = "Get Gear Wheels Output"))
    const TArray<FGearWheelOutput>& GetGearWheelsOutput() const
    {
        return AircraftSystemsOutput.GearWheelsOutput;
    }


    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    UAircraftAnimConfig* GetAircraftAnimationConfiguration() const { return AnimationConfiguration; }

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool IsAircraftAnimationEnabled() const { return bEnableAircraftAnimation; }






    /** Handles aircraft rates interpolation logic. */
    void HandleAircraftAnimationRates(float DeltaSeconds);

    /** Compatibility alias. */
    FORCEINLINE void HandleAicraftAnimationRates(float DeltaSeconds) { HandleAircraftAnimationRates(DeltaSeconds); }

    /** Prints an error message to the console. */
    void PrintError(FString ErrorText);

    /** Delegate handle for tracking skeletal mesh physics state recreations (e.g. in editor Simulate mode). */
    FDelegateHandle MeshOnPhysicsStateChangeHandle;

    // External ownership of suspension constraints; callback owns only its simulation state.
    TArray<FPhysicsConstraintHandle> GearConstraintHandles;

    /** Callback invoked when the target mesh recreates its physics state. */
    void OnMeshPhysicsCreated();

    public:



    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear System|Debug", meta = (DisplayName = "Enable Debug Mode"))
    bool bEnableDebugMode = true;

    /** Writes the same flight, gear, and rigid-body telemetry used by the debug HUD to the Output Log. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear System|Debug",
        meta = (DisplayName = "Log Diagnostic Snapshots", EditCondition = "bEnableDebugMode"))
    bool bLogDiagnosticSnapshots = false;

    /** Time between diagnostic snapshots. Logging is evaluated on the game thread, never per physics substep. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear System|Debug",
        meta = (DisplayName = "Diagnostic Snapshot Interval", Units = "s", ClampMin = "0.1", UIMin = "0.1",
            EditCondition = "bEnableDebugMode && bLogDiagnosticSnapshots"))
    float DiagnosticSnapshotInterval = 1.0f;

    /** Draws 3D visual debug lines, contact points, and wheel shapes when bEnableDebugMode is true. */
    void DrawGearDebugTraces();

#if !UE_BUILD_SHIPPING
    virtual void DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos);
#endif

};

























UCLASS(abstract, config = Game, BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API AAircraftPawn : public APawn
{
    GENERATED_BODY()

private:

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft", meta = (AllowPrivateAccess = "true")) TObjectPtr<USkeletalMeshComponent> AircraftMesh;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft", meta = (AllowPrivateAccess = "true")) TObjectPtr<UAircraftComponent> FlightMovementComponent;
protected:

    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

public:

    AAircraftPawn();

    UFUNCTION(BlueprintPure, Category = "Aircraft") USkeletalMeshComponent* GetMesh() const { return AircraftMesh; }
    UFUNCTION(BlueprintPure, Category = "Aircraft") UAircraftComponent* GetFlightComponent() const { return FlightMovementComponent; }

    virtual void DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos) override;
};
