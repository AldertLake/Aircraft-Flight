#pragma once

#include "CoreMinimal.h"
#include "WheeledVehiclePawn.h"
#include "JetDataTypes.h"
#include "JetAnimConfig.h"
#include "Chaos/SimCallbackObject.h"
#include "JetMovementCore.generated.h"


// PHYSICS THREAD BS (HERE THE CALCULATION & FORCES APPLICATION HAPPENS).

/* Data sent to the physics thread from game thread */
struct FJetAsyncInput : public Chaos::FSimCallbackInput
{


    /** Pilot axes and switches. Written every AsyncPhysicsTick. */
    FJetPlayerInput PlayerInput;

    /** World-sensed runtime state. Written every AsyncPhysicsTick. */
    FJetDynamics DynamicData;

    /**
     * Aircraft configuration.
     * Written once in PostInitializeComponents().
     * Updated manually via AJetMovementCore::UpdateFlightConfiguration().
     * NOT reset in Reset() — persists across Chaos buffer swaps.
     */
    FJetFlightConfiguration Configuration;


    /**
 * Reset is called by Chaos before returning the producer buffer to the game thread.
 * We intentionally do NOT reset Configuration here — see class comment above.
 */
    void Reset()
    {
        PlayerInput = FJetPlayerInput{};
        DynamicData = FJetDynamics{};
        // Configuration is preserved — sent once, valid until UpdateFlightConfiguration().
    }


};

/* Data sent from the physics thread to the game thread */
struct FJetAsyncOutput : public Chaos::FSimCallbackOutput
{

    FFlightOutput FlightDataOutput;

    void Reset()
    {
        FlightDataOutput = FFlightOutput{};
    }

};

/* Physics thread class that apply & calculate flight forces using game thread data. */
class FPhysicsJetAsync : public Chaos::TSimCallbackObject<FJetAsyncInput, FJetAsyncOutput,
    (Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)>
{
public:

    /* Physics thread main overrided functions */
    virtual void OnPreSimulate_Internal() override;
    virtual void OnPostInitialize_Internal() override;
    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override;


    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr; // filled in game thread in PostInitializeComponents Btw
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

    // =========================================================================
    //  Private helpers — all const, read parameters only
    // =========================================================================

    float ComputeAirDensity(float AltM, float RhoSeaLevel) const;
    float ShapeInput(float Input, float Exponent) const;
    float ComputeStallFactor(float AoADeg, float OnsetDeg,
        float FullDeg, float RetainFraction) const;
    float ComputeAxisAuthority(const FRuntimeFloatCurve& Curve, float Airspeed,
        float DynPressure, float RefDynPressure,
        float SpeedFactor) const;





};

 

class UJetAnimationInstance;
class UChaosWheeledVehicleMovementComponent;
class UChaosVehicleWheel;
class UJetAnimConfig;


UCLASS(Abstract, BlueprintType)
class JETFLIGHT_API AJetMovementCore : public AWheeledVehiclePawn
{
    GENERATED_BODY()

public:
    



    AJetMovementCore();

    FPhysicsJetAsync* PhysicsJetAsync = nullptr;

    TObjectPtr<UChaosWheeledVehicleMovementComponent> ChaosWheeledVehicleComponent;

    TArray<TSubclassOf<UChaosVehicleWheel>> DefaultWheelClasses;

    USkeletalMeshComponent* JetMesh = nullptr;
    TWeakObjectPtr<UJetAnimationInstance> JetAnimationInstance;

    virtual void Tick(float DeltaTime) override;
    virtual void BeginPlay() override;
    virtual void PostInitializeComponents() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void AsyncPhysicsTickActor(float DeltaTime, float SimTime) override;

    void SendDataToPhysicsThread();
    void ReceiveDataFromPhysicsThread();
    void EnableFlightWheels(bool bEnable);






    // =========================================================================
    //  Public data — set these each frame from your input bindings / sensors
    // =========================================================================

    /**
     * Aircraft identity configuration.
     * Set in the editor Details panel or in your subclass constructor.
     * After changing FlightModel call UpdateFlightConfiguration() so the
     * physics thread receives the new values.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Config")
    FJetFlightConfiguration FlightConfiguration;

    /**
     * Pilot inputs. Set each tick from your input bindings.
     * Automatically forwarded to the physics thread by AsyncPhysicsTickActor.
     *
     * CRITICAL: bEngineToggleInput defaults to FALSE (engine off).
     * Set it to TRUE before expecting any thrust or movement.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Input")
    FJetPlayerInput PlayerInput;

    /**
     * World-sensed dynamic state.
     * Set each tick from wheel sweeps / collision callbacks.
     * Automatically forwarded to the physics thread by AsyncPhysicsTickActor.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight | Input")
    FJetDynamics DynamicData;

    /**
     * Latest telemetry from the physics simulation.
     * Updated every AsyncPhysicsTickActor call. Safe to read from any game-thread code.
     */
    UPROPERTY(BlueprintReadOnly, Category = "Flight | Output")
    FFlightOutput FlightDataOutput;

    // =========================================================================
    //  Blueprint API
    // =========================================================================

    /**
     * Apply preset values for the current FlightModel and send the updated
     * configuration to the physics thread.
     *
     * Call this whenever you change FlightConfiguration.FlightModel or any
     * other configuration value at runtime (e.g., switching aircraft).
     *
     * This replaces the old ApplyFlightModelPreset() UFUNCTION pattern.
     * Internally it calls ApplyFlightModelPreset() then sends the config.
     */
    UFUNCTION(BlueprintCallable, Category = "Flight | Config")
    void UpdateFlightConfiguration();



















protected:

    /** Sets engine throttle [0.0 to 1.0]. No effect if the engine is OFF. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Throttle Input"))
    void SetThrottleInput(float Value);

    /** Sets pitch axis [-1.0 to 1.0]. +1 pulls the nose up. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Pitch Input"))
    void SetPitchInput(float Value);

    /** Sets roll axis [-1.0 to 1.0]. +1 drops the right wing down. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Roll Input"))
    void SetRollInput(float Value);

    /** Sets yaw axis [-1.0 to 1.0]. +1 yaws the nose to the right. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Yaw Input"))
    void SetYawInput(float Value);

    /** Sets wheel brake [0.0 to 1.0]. Only applies when grounded with gear down. */
    UFUNCTION(BlueprintCallable, Category = "Flight Control", meta = (DisplayName = "Set Wheel Brake Input"))
    void SetBrakeInput(float Value);

    /** Sets flap deployment [0.0 to 1.0]. 0 is retracted, 1 is fully extended. */
    UFUNCTION(BlueprintCallable, Category = "Surfaces Control", meta = (DisplayName = "Set Flap Input"))
    void SetFlapInput(float Value);

    /** Sets speed/air brake [0.0 to 1.0]. 0 is stowed, 1 is fully deployed. */
    UFUNCTION(BlueprintCallable, Category = "Surfaces Control", meta = (DisplayName = "Set Air Brake Input"))
    void SetAirBrakeInput(float Value);

    /** Toggles main engine power. True = ON (thrust active), False = OFF. */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Engine Toggle Input"))
    void SetEngineToggleInput(bool bIsOn);

    /** Controls landing gear. True = UP (retracted), False = DOWN (deployed). */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Gear Retraction Input"))
    void SetGearRetractionInput(bool bIsRetracted);

    /** Toggles afterburner thrust multiplier. True = Lit, False = Dry thrust. */
    UFUNCTION(BlueprintCallable, Category = "Systems Control", meta = (DisplayName = "Set Afterburner Input"))
    void SetAfterburnerInput(bool bIsActive);

protected:

    // INPUT SERVER RPCs (INPUT IS FULLY REPLICATED BTW)

    UFUNCTION(Server, Unreliable) void Server_SetThrottleInput(float Value);
    UFUNCTION(Server, Unreliable) void Server_SetPitchInput(float Value);
    UFUNCTION(Server, Unreliable) void Server_SetRollInput(float Value);
    UFUNCTION(Server, Unreliable) void Server_SetYawInput(float Value);
    UFUNCTION(Server, Unreliable) void Server_SetBrakeInput(float Value);
    UFUNCTION(Server, Unreliable) void Server_SetFlapInput(float Value);
    UFUNCTION(Server, Unreliable) void Server_SetAirBrakeInput(float Value);
    UFUNCTION(Server, Reliable) void Server_SetEngineToggleInput(bool bIsOn);
    UFUNCTION(Server, Reliable) void Server_SetGearRetractionInput(bool bIsRetracted);
    UFUNCTION(Server, Reliable) void Server_SetAfterburnerInput(bool bIsActive);
















    //--------------------------------------------------------------------------
    //                              THROTTLE PROPERTIES
    //--------------------------------------------------------------------------

    /** Automatically apply brakes when engine is off. */
    UPROPERTY(BlueprintReadOnly, EditDefaultsOnly, Category = "Mesh|Throttle Properties", meta = (DisplayName = "Use Brakes When Engine Off"))
    bool bBrakeOnEngineOff = true;


    //--------------------------------------------------------------------------
    //                              TORQUE PROPERTIES
    //--------------------------------------------------------------------------

    //--------------------------------------------------------------------------
    //                           Lift Properties
    //--------------------------------------------------------------------------





    //--------------------------------------------------------------------------
    //                           Flaps Properties
    //--------------------------------------------------------------------------


    //--------------------------------------------------------------------------
    //                           Drag Properties
    //--------------------------------------------------------------------------



    //--------------------------------------------------------------------------
    //                           Flight Output Properties
    //--------------------------------------------------------------------------

    //--------------------------------------------------------------------------
    //                           Animation Properties
    //--------------------------------------------------------------------------

    /** Enable built-in jet animation logic for this aircraft. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Enable Jet Animation Logic"))
    bool bEnableJetAnimationLogic = false;

    /** Animation configuration asset used by the jet animation system. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (EditCondition = "bEnableJetAnimationLogic"))
    TObjectPtr<UJetAnimConfig> AnimationConfiguration;

    /** Current animation rates used by the animation instance. */
    UPROPERTY(Replicated, BlueprintReadWrite, Category = "Animation", Transient)
    FJetAnimRates AnimationRates;

    /** Enable this if the aircraft uses a turbofan or propeller engine. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (EditCondition = "bEnableJetAnimationLogic"))
    bool bHasTurbofanEngine;

    /** Minimum turbofan rotation rate when throttle is zero but engine is running. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (EditCondition = "bEnableJetAnimationLogic && bHasTurbofanEngine", ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float TurbofanIdleRate = 0.2f;
    


    //--------------------------------------------------------------------------
    //                           Debug Properties
    //--------------------------------------------------------------------------

    /** Enable debug prints and on-screen messages. */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization|Jet Flight Debugging")
    bool bEnableDebugMode = false;

    /** Debug message color for on-screen output. */
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Optimization|Jet Flight Debugging", meta = (EditCondition = "bEnableDebugMode"))
    FLinearColor DebugColor;

    /** Show debug informations related to flight physics & forces calculations. */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization|Jet Flight Debugging", meta = (EditCondition = "bEnableDebugMode"))
    bool bShowAerodynamicsState = false;

    /** Show debug informations related to input registration. */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization|Jet Flight Debugging", meta = (EditCondition = "bEnableDebugMode"))
    bool bShowInputState = false;

    /** Will tick print a sphere on jet center of mass (may jiter at hight speeds). */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization|Jet Flight Debugging", meta = (EditCondition = "bEnableDebugMode"))
    bool bShowCenterOfMass = false;

    /** Display the location, rotation & physics simulation state. */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization|Jet Flight Debugging", meta = (EditCondition = "bEnableDebugMode"))
    bool bShowPhysicsState = false;

    /** Display the Repliaction state in server (real simulation) & correction state. */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization|Jet Flight Debugging", meta = (EditCondition = "bEnableDebugMode"))
    bool bShowReplicationState = false;

    /** I use this function to print, it will not print if EnableDebugMode is not true ! */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Debug")
    void PrintError(FString ErrorText); 

    
    void DrawJetDebugUI();


    bool bShowGForceState = true;

    bool bShowSystemsState = true;






















public:   // -- FLIGHT JET LIBRARY -- RETRIVE FLIGHT INFORMATIONS -- //



    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    FVector GetJetVelocity() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetBrakeInput() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool IsJetFlying() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetCurrentSpeed() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetForwardSpeed() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    UJetAnimationInstance* GetJetAnimationInstance() const;

    /* Return the current animation rates used in the anime instance.*/
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    FJetAnimRates GetJetCurrentAnimationRates() const;

    /* Return the target rates requested by pawn, used primarly by the anim instance */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    FJetAnimRates GetJetLocalAnimationRates() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    UJetAnimConfig* GetJetAnimationConfiguration() const;


    //--------------------------------------------------------------------------
    //                           Networking mode
    //--------------------------------------------------------------------------

    /** If false, jet runs fully local physics (no custom replication logic used). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking")
    bool bFlightJetReplication = true;

    /** Networking simulation mode. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Replicated, Category = "Networking")
    EJetNetSimMode FlightJetRepMode = EJetNetSimMode::ServerAuthoritative;

    /** How many times per second the owning client sends state to server (ClientAuthoritative only). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking", meta = (ClampMin = "1.0", ClampMax = "120.0", UIMin = "5.0", UIMax = "60.0"))
    float ClientStateSendRateHz = 30.0f;



    UPROPERTY(Replicated) FJetRepState ReplicationState;


    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bSyncLinearVelocity = true; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bSyncAngularVelocity = true; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bSyncPawnLocation = true; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bSyncPawnRotation = true; //




    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bPositionReconciliation = false; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") float LocationErrorThreshold = 100.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") float RotationErrorThreshold = 5.f;


     
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bInterpolatePawnRotation = true; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bInterpolatePawnLocation = true; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bInterpolateLinearVelocity = true; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") bool bInterpolateAngularVelocity = true; //


    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") float LinearVelocityInterpSpeed = 3.f; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") float AngularVelocityInterpSpeed = 3.f; //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") float LocationInterpSpeed = 5.f;  //
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking") float RotationInterpSpeed = 5.f;  //


    void ApplySimulatedJetState(float DeltaTime, FJetRepState State); //

    FJetRepState GetSimulatedJetState() const;
    bool IsLocationErrorExceeded();
    bool IsRotationErrorExceeded();
































};
