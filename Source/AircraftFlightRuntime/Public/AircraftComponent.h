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


#include "Chaos/SimCallbackObject.h"
#include "Chaos/PBDRigidParticles.h"
#include "Chaos/PhysicsObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"


#include "AircraftComponent.generated.h"

class UAircraftAnimationInstance;
class UCanvas;
class FDebugDisplayInfo;
struct FPropertyChangedEvent;


/* Data sent to the physics thread from game thread */
struct FJetAsyncInput : public Chaos::FSimCallbackInput {

    void Reset()
    {
        PlayerInput = FJetPlayerInput{};
        DynamicData = FJetDynamics{};
    }

    FJetPlayerInput PlayerInput;
    FJetDynamics DynamicData;
    FJetFlightConfiguration Configuration; // NEVER ADD IN RESET

    // Gear system input — only used when bGearSystemEnabled = true
    FGearAsyncInput GearInput;
    bool bGearSystemEnabled = false;
};

/* Data sent from the physics thread to the game thread */
struct FJetAsyncOutput : public Chaos::FSimCallbackOutput {

    void Reset()
    {
        FlightDataOutput = FFlightOutput{};
    }

    FFlightOutput FlightDataOutput;

    // Gear system output — only populated when bGearSystemEnabled
    FGearSystemOutput GearOutput;
};

/* Physics thread class that apply & calculate flight forces using game thread data. */
class FPhysicsJetAsync : public Chaos::TSimCallbackObject<FJetAsyncInput, FJetAsyncOutput,
(Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)> {
public:

    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr; // filled in game thread in PostInitializeComponents Btw

    virtual void OnPostInitialize_Internal() override;

    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override;

    /** Main physics tick — applies all aerodynamic forces and torques. */
    virtual void OnPreSimulate_Internal() override;

    /** Syncs Chaos body properties that depend on the active flight configuration. Physics thread only. */
    static void SyncRigidParticleFlightConfiguration(Chaos::FPBDRigidParticleHandle* Particle, const FJetFlightConfiguration& Configuration);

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

    /**/
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "NIGGA", meta = (DisplayName = "PhysicsProperties"))
    FAircraftPhysicsProperties PhysicsProperties;





    
    /** If true, automatically applies brakes when the engine is off. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Vehicle Ground Mechanics", meta = (DisplayName = "Brake When Engine Off", DisplayPriority = "6"))
    bool bBrakeOnEngineOff = true;


    // ── LANDING GEAR SYSTEM ──────────────────────────────────────────────

    /** Master enable for the landing gear wheel simulation system.
     *  When false, no wheel traces, suspension, friction, or steering is computed.
     *  The existing simple brake force in PhysicsThread.cpp is used instead. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear System", meta = (DisplayName = "Enable Gear System", DisplayPriority = "5"))
    bool bEnableGearSystem = false;

    /** Wheel setup array — maps wheel config to skeleton bones. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear System", meta = (EditCondition = "bEnableGearSystem", DisplayName = "Wheel Setups"))
    TArray<FAircraftWheelSetup> GearWheelSetups;

    /** Collision response for wheel suspension traces. */
    UPROPERTY(EditDefaultsOnly, Category = "Landing Gear System", meta = (EditCondition = "bEnableGearSystem", DisplayName = "Wheel Trace Responses"))
    FCollisionResponseContainer GearTraceCollisionResponses;
    




    /** Send animation rates to the animation instance (eg. engine rotation, Roll, Yaw, Pitch Rates, etc) */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Animation Integration", meta = (DisplayName = "Send Animation Rates To Instance", DisplayPriority = "7"))
    bool bSendAnimationRatesToInstance = true;

    /** Enable built-in jet animation logic for this aircraft. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Animation Integration", meta = (DisplayName = "Enable Jet Animation Logic", EditCondition = "bSendAnimationRatesToInstance", DisplayPriority = "8"))
    bool bEnableJetAnimationConfiguration = false;

    /** Animation configuration asset used by the jet animation system. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Animation Integration", meta = (DisplayName = "Animation Configuration Asset", EditCondition = "bSendAnimationRatesToInstance && bEnableJetAnimationConfiguration", DisplayPriority = "9"))
    TObjectPtr<UJetAnimConfig> AnimationConfiguration = nullptr;

    /** Enable this if the aircraft uses a turbofan or propeller engine. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Animation Integration", meta = (DisplayName = "Has Turbofan/Propeller Engine", EditCondition = "bSendAnimationRatesToInstance && bEnableJetAnimationConfiguration", DisplayPriority = "10"))
    bool bHasTurbofanEngine = false;

    /** Minimum turbofan rotation rate when throttle is zero but engine is running. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Animation Integration", meta = (DisplayName = "Turbofan Idle Rate", EditCondition = "bSendAnimationRatesToInstance && bEnableJetAnimationConfiguration && bHasTurbofanEngine", ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0", DisplayPriority = "11"))
    float TurbofanIdleRate = 0.2f;






protected:

    virtual void OnRegister() override;
    virtual bool ShouldCreatePhysicsState() const override;
    virtual void TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
    virtual void AsyncPhysicsTickComponent(float DeltaTime, float SimTime) override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

private:

    virtual void OnCreatePhysicsState() override;
    virtual void OnDestroyPhysicsState() override;

    void SendDataToPhysicsThread();
    void ReceiveDataFromPhysicsThread();

    // Cached mesh pointer to avoid repeated casting every frame.
    mutable TWeakObjectPtr<USkeletalMeshComponent> CachedMesh = nullptr;

    // Refference to the active physics thread required for simulation.
    FPhysicsJetAsync* PhysicsJetAsync = nullptr;

    // Refference to aircraft animation instance
    UPROPERTY() TObjectPtr<UAircraftAnimationInstance> JetAnimationInstance = nullptr;

    // Gear system output — received from physics thread
    FGearSystemOutput GearOutput;

public:
    /** Returns true if the gear system is enabled and has wheel setups. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Gear System")
    bool IsGearSystemEnabled() const { return bEnableGearSystem && GearWheelSetups.Num() > 0; }

    /** Returns the current gear system output (from physics thread). */
    const FGearSystemOutput& GetGearOutput() const { return GearOutput; }

    /** Returns the configured wheel setups. */
    const TArray<FAircraftWheelSetup>& GetGearWheelSetups() const { return GearWheelSetups; }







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
    FJetPlayerInput PlayerInput;

    /** Dynamic sensed data sent to physics thread each tick. */
    UPROPERTY() FJetDynamics DynamicData;

    /** Telemetry data received from physics thread simulation output. */
    UPROPERTY() FFlightOutput FlightDataOutput;

public:
    /** Returns the current player input. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Input")
    FJetPlayerInput GetPlayerInput() const { return PlayerInput; }

    /** Returns the full flight telemetry output structure. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output")
    const FFlightOutput& GetFlightOutput() const { return FlightDataOutput; }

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

    /** Sets wheel brake [0.0 to 1.0]. Only applies when grounded with gear down. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Wheel Brake Input"))
    void SetBrakeInput(float Brake);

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

    /** Sets independent nosewheel tiller [-1.0 to 1.0]. +1 steers right. Separate from rudder. */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Tiller Input"))
    void SetTillerInput(float Tiller);

protected:

    // INPUT SERVER RPCs (INPUT IS FULLY REPLICATED)
    UFUNCTION(Server, Unreliable) void Server_SetThrottleInput(float Throttle);
    UFUNCTION(Server, Unreliable) void Server_SetPitchInput(float Pitch);
    UFUNCTION(Server, Unreliable) void Server_SetRollInput(float Roll);
    UFUNCTION(Server, Unreliable) void Server_SetYawInput(float Yaw);
    UFUNCTION(Server, Unreliable) void Server_SetBrakeInput(float Brake);
    UFUNCTION(Server, Unreliable) void Server_SetFlapInput(float Flap);
    UFUNCTION(Server, Unreliable) void Server_SetAirBrakeInput(float AirBrake);
    UFUNCTION(Server, Reliable) void Server_SetEngineToggleInput(bool bEnabled);
    UFUNCTION(Server, Reliable) void Server_SetGearRetractionInput(bool bRetracted);
    UFUNCTION(Server, Reliable) void Server_SetAfterburnerInput(bool bActivate);
    UFUNCTION(Server, Unreliable) void Server_SetTillerInput(float Tiller);


public:
    // JET LIBRARY - AIRCRAFT ANIMATION

    /** Returns the aircraft animation instance. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    UAircraftAnimationInstance* GetJetAnimationInstance() const { return JetAnimationInstance; }

    /* Return the current animation rates used in the anime instance.*/
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    FJetAnimRates GetJetCurrentAnimationRates() const { return FJetAnimRates{}; }

    /* Return the target rates requested by pawn, used primarly by the anim instance */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    FJetAnimRates GetJetLocalAnimationRates() const { return FJetAnimRates{}; }

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    UJetAnimConfig* GetJetAnimationConfiguration() const { return AnimationConfiguration; }

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool IsJetFlying() const { return !DynamicData.bOnGround; }

    /** Returns true if any landing gear wheel is currently in contact with the ground. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|State")
    bool AreWheelsOnGround() const { return DynamicData.bOnGround; }


    /** Handles jet rates interpolation logic. */
    void HandleJetAnimation(float DeltaSeconds);

    /** Prints an error message to the console. */
    void PrintError(FString ErrorText); 

    /** Delegate handle for tracking skeletal mesh physics state recreations (e.g. in editor Simulate mode). */
    FDelegateHandle MeshOnPhysicsStateChangeHandle;

    /** Callback invoked when the target mesh recreates its physics state. */
    void OnMeshPhysicsCreated();

    public:

#if !UE_BUILD_SHIPPING
    virtual void DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos);
#endif

    // dont forget to launch debug cvar if true !
    bool bEnableDebugMode = true;

};

 























UCLASS(abstract, config = Game, BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API AAircraftPawn : public APawn
{
    GENERATED_BODY()

private:

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft", meta = (AllowPrivateAccess = "true")) TObjectPtr<USkeletalMeshComponent> AircraftMesh;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft", meta = (AllowPrivateAccess = "true")) TObjectPtr<UAircraftComponent> FlightMovementComponent;
protected:

    UPROPERTY(Replicated, Transient)
    FJetAnimRates AnimationRates;

    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

public:

    AAircraftPawn();

    UFUNCTION(BlueprintPure, Category = "Aircraft") USkeletalMeshComponent* GetMesh() const { return AircraftMesh; }
    UFUNCTION(BlueprintPure, Category = "Aircraft") UAircraftComponent* GetFlightComponent() const { return FlightMovementComponent; }
    virtual void DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos) override;
};