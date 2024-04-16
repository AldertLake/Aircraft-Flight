// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Discord:  https://discord.gg/QpPPfh6WVn
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "JetDataTypes.h"
#include "JetFlightConfig.h"
#include "UObject/ObjectMacros.h"
#include "GameFramework/Pawn.h"
#include "JetAnimConfig.h"

#if WITH_CHAOS_VEHICLE
//#include "WheeledVehiclePawn.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#endif
#include "Chaos/SimCallbackObject.h"


#include "Chaos/PBDRigidParticles.h"
#include "Chaos/PhysicsObject.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"



#include "JetAircraftPawn.generated.h"




// PHYSICS THREAD BS (HERE THE CALCULATION & FORCES APPLICATION HAPPENS).

/* Data sent to the physics thread from game thread */
struct FJetAsyncInput : public Chaos::FSimCallbackInput {


    /**
     * Reset is called by Chaos before returning the producer buffer to the game thread.
     * We intentionally do NOT reset Configuration here — see class comment above.
     */
    void Reset()
    {
        PlayerInput  = FJetPlayerInput{};
        DynamicData  = FJetDynamics{};
        // Configuration is preserved — sent once, valid until UpdateFlightConfiguration().
    }
 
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


};

/* Data sent from the physics thread to the game thread */
struct FJetAsyncOutput : public Chaos::FSimCallbackOutput {

    void Reset()
    {
        FlightDataOutput = FFlightOutput{};
    }
 
    FFlightOutput FlightDataOutput;

};

// =============================================================================
//  FPhysicsJetAsync
//
//  Chaos async physics callback — runs entirely on the physics thread.
//
//  ┌─────────────────────────────────────────────────────────────────────────┐
//  │  REQUIRED COMPONENT SETUP  (call in BeginPlay)                          │
//  │                                                                         │
//  │  JetMesh->SetEnableGravity(false);   // plugin owns gravity             │
//  │  JetMesh->SetLinearDamping(0.f);     // plugin owns drag                │
//  │  JetMesh->SetAngularDamping(0.f);    // plugin owns angular damping     │
//  └─────────────────────────────────────────────────────────────────────────┘
//
//  LIFECYCLE:
//    PostInitializeComponents →
//        CreateAndRegisterSimCallbackObject_External  (creates callback)
//        PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None)
//        GetProducerInputData_External() → write Configuration once
//    BeginPlay →
//        Component setup above (gravity/drag/damping)
//    OnPostInitialize_Internal (first physics substep, physics thread) →
//        Acquire RigidParticle from PhysicsObject
//        SetSleepType(NeverSleep), disable Chaos gravity/drag, sync inertia
//    AsyncPhysicsTickActor (game thread, each substep) →
//        SendDataToPhysicsThread()   — PlayerInput + DynamicData only
//        ReceiveDataFromPhysicsThread()
// =============================================================================


/* Physics thread class that apply & calculate flight forces using game thread data. */
class FPhysicsJetAsync : public Chaos::TSimCallbackObject<FJetAsyncInput, FJetAsyncOutput,
(Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)> {
public:


    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr; // filled in game thread in PostInitializeComponents Btw


    // =========================================================================
    //  Chaos callback overrides
    // =========================================================================

    /**
     * Called on the physics thread once after registration (before first substep).
     * Acquires the rigid particle handle and configures Chaos to not interfere
     * with our custom physics:
     *   - SetSleepType(NeverSleep) — forces are never silently discarded.
     *   - SetGravityEnabled(false) — we own gravity via GravForce_UE.
     *   - SetLinearEtherDrag(0)    — we own drag via DragForce_UE.
     *   - SetAngularEtherDrag(0)   — we own angular damping via DampTorque_Local.
     *   - SetI / SetInvI           — syncs Chaos inertia to our config values.
     *   - SetMaxLinearSpeedSq      — allows supersonic flight (4× VNE).
     */
    virtual void OnPostInitialize_Internal() override;

    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override;

    /** Main physics tick — applies all aerodynamic forces and torques. */
    virtual void OnPreSimulate_Internal() override;

    /** Accessor for the particle handle — safe to call from external threads (External suffix). */
    Chaos::FPBDRigidParticleHandle* GetRigidParticle_External() const { return RigidParticle; }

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
    float BuffetRollPhase  = 0.f;
    float BuffetPitchPhase = 0.f;


 
    float ComputeAirDensity(float AltM, float RhoSeaLevel) const;
    float ShapeInput(float Input, float Exponent) const;
    float ComputeStallFactor(float AoADeg, float OnsetDeg,
                             float FullDeg, float RetainFraction) const;
    float ComputeAxisAuthority(const FRuntimeFloatCurve& Curve, float Airspeed,
                               float DynPressure, float RefDynPressure,
                               float SpeedFactor) const;

};


UCLASS(HideCategories = ("Setup", "MechanicalSetup", "Vehicle", "Velocity", "AerofoilSetup", "ThrusterSetup", "ArcadeControl", "VehicleInput", "NavMovement", "MovementComponent", "VehicleSetup"))
class JETFLIGHT_API UJetAircraftConfigComponent : public UChaosWheeledVehicleMovementComponent
{
    GENERATED_BODY()

public:

    /** Run and calculate physics directly inside the physics thread for highest accuracy and performance. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Enable Async Physics Thread", EditCondition = "false", DisplayPriority = "0"))
    bool bEnablePhysicsThread = true;

    /** Main aircraft flight configuration asset. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Configuration Asset", meta = (DisplayName = "Flight Configuration Asset", DisplayPriority = "1"))
    TObjectPtr<UJetFlightConfig> FlightConfiguration;

    /** Overall mass of the aircraft in kg. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Aircraft Mass (kg)", DisplayPriority = "2"))
    float AircraftMass = 1500.0f;

    /** If true, overrides the automatically calculated center of mass with the CenterOfMass vector. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Override Center of Mass", InlineEditConditionToggle, DisplayPriority = "3"))
    bool bOverrideCOM = false;

    /** Custom center of mass location relative to the root component. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Center of Mass Offset", EditCondition = "bOverrideCOM", DisplayPriority = "4"))
    FVector CenterOfMass = FVector::ZeroVector;

    /** Scales the calculated inertia tensor of the aircraft. Values > 1 make rotation more sluggish. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Inertia Tensor Scale", DisplayPriority = "5"))
    FVector InertiaScale = FVector(1.0f, 1.0f, 1.0f);

    /** If true, automatically applies brakes when the engine is off. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Vehicle Ground Mechanics", meta = (DisplayName = "Brake When Engine Off", DisplayPriority = "6"))
    bool bBrakeOnEngineOff = true;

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

};

 
class UJetAnimationInstance;
//class UJetAnimConfig;
//class UJetAircraftConfigComponent;
//class UChaosVehicleWheel;

/* Aicraft pawn class, override this class to creat your new beatiful aircraft. */
UCLASS(abstract, config = Game, BlueprintType)
class JETFLIGHT_API AJetAircraftPawn : public APawn
{
    GENERATED_BODY()


private:

    // JET AIRCRAFT PHYSICS THREAD //

    /* Has defaults (constructor) */
    AJetAircraftPawn();

    /* Refference to the active physics thread required for simulation. */
    FPhysicsJetAsync* PhysicsJetAsync = nullptr;



    // JET AIRCRAFT PAWN COMPONENTS //

    /** Main Aircraft Skeletal Mesh Component */
    UPROPERTY(Category = "Components", VisibleDefaultsOnly, BlueprintReadOnly, meta = (AllowPrivateAccess = "true"))
    TObjectPtr<USkeletalMeshComponent> Mesh;

    UPROPERTY(Category = "Components", VisibleDefaultsOnly, meta = (AllowPrivateAccess = "true"))
    TObjectPtr<UJetAircraftConfigComponent> JetAircraftConfigComponent;

    /** Refference to aircraft animation instance */
    UPROPERTY() TObjectPtr<UJetAnimationInstance> JetAnimationInstance;




    // JET AIRCRAFT DATA VARIABLES //

    /* Filled by flight config asset & include the flight config used by physics thread. */
    UPROPERTY() FJetFlightConfiguration CachedFlightConfiguration;

    /* Player main inputs structure fully replicated & filled by input functions. */
    UPROPERTY(Replicated) FJetPlayerInput PlayerInput;

    /* Dynaic non static data sent to physics thread in a tick for crutial physics calcualtion. */
    UPROPERTY() FJetDynamics DynamicData;

    /* Telemetry data used for debugging & avionics sent after every simulation step. */
    UPROPERTY() FFlightOutput FlightDataOutput;

    /** Current animation rates used by the animation instance. */
    UPROPERTY(Replicated, Transient) FJetAnimRates AnimationRates;

    /** Original wheel classes cached from the movement component for gear retraction swapping. */
    TArray<TSubclassOf<UChaosVehicleWheel>> BaseWheelClasses;

protected:

    // JET AIRCRAFT DEFAULT PROPERTIES //











public:

    // JET LIBRARY - AIRCRAFT COMPONENTS

    /** Returns the active vehicle movement component. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Chaos Wheeled Vehicle")
    UJetAircraftConfigComponent* GetVehicleMovementComponent() const;

    /** Returns the main aircraft skeletal mesh. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Mesh")
    USkeletalMeshComponent* GetJetMesh() const;


    // JET LIBRARY - AIRCRAFT ANIMATION

    /** Returns the aircraft animation instance. */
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


    // JET LIBRARY - AIRCRAFT PHYSICS (FLIGHT & TAXI)

    /** Returns the aircraft flight configuration asset. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    UJetFlightConfig* GetFlightConfiguration() const;

    /** Sets the active flight configuration asset and updates cached data. */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|State")
    void SetFlightConfiguration(UJetFlightConfig* Configuration, bool bPhysicsThread = true);

    /** Recreate the physics state while preserving current momentum. Heavy Logic: Do NOT call in Tick ! */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|State")
    void RecreateJetPhysics();







    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool IsJetFlying() const;

    /*
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    FVector GetJetVelocity() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetCurrentSpeed() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetForwardSpeed() const;
    */
















    virtual void Tick(float DeltaTime) override;
    virtual void BeginPlay() override;
    virtual void PostInitializeComponents() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void AsyncPhysicsTickActor(float DeltaTime, float SimTime) override;

    void SendDataToPhysicsThread();
    void ReceiveDataFromPhysicsThread();
    void EnableFlightWheels(bool bEnable);













protected:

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

protected:

    // INPUT SERVER RPCs (INPUT IS FULLY REPLICATED BTW)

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









    







    //--------------------------------------------------------------------------
    //                              THROTTLE PROPERTIES
    //--------------------------------------------------------------------------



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
public:

    /** Returns the current spooled throttle [0.0 to 1.0]. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetCurrentThrottle() const { return FlightDataOutput.CurrentThrottle; }

    /** Returns the true airspeed in meters per second (m/s). */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetAirspeed() const { return FlightDataOutput.Airspeed_ms; }

    /** Returns the current speed as a Mach number. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetCurrentMach() const { return FlightDataOutput.CurrentMach; }

    /** Returns the dynamic pressure experienced by the aircraft. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetDynamicPressure() const { return FlightDataOutput.DynPressure; }

    /** Returns the local air density based on altitude. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetAirDensity() const { return FlightDataOutput.AirDensity; }

    /** Returns the angle of attack in degrees. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetAngleOfAttack() const { return FlightDataOutput.AoA_Degrees; }

    /** Returns the sideslip angle in degrees. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetSideslipAngle() const { return FlightDataOutput.SideslipAngle_Degrees; }

    /** Returns the true altitude above sea level in meters (m). */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Speed")
    float GetAltitude() const { return FlightDataOutput.Altitude_m; }

    /** Returns the axial G-force (spine orientation). */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|G-Force")
    float GetAxialGForce() const { return FlightDataOutput.GForce_Axial; }

    /** Returns the lateral G-force (right wing orientation). */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|G-Force")
    float GetLateralGForce() const { return FlightDataOutput.GForce_Lateral; }

    /** Returns the longitudinal G-force (nose orientation). */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|G-Force")
    float GetLongitudinalGForce() const { return FlightDataOutput.GForce_Longitudinal; }

    /** Returns the total magnitude of all G-forces. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|G-Force")
    float GetTotalGForce() const { return FlightDataOutput.GForce_Total; }

    /** Returns the current flap deployment value [0, 1]. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Surfaces")
    float GetCurrentFlap() const { return FlightDataOutput.CurrentFlap; }

    /** Returns true if the aircraft is currently stalled. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Stall")
    bool IsStalled() const { return FlightDataOutput.bIsStalled; }

    /** Returns the current stall intensity [0, 1]. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Stall")
    float GetStallIntensity() const { return FlightDataOutput.StallIntensity; }

    /** Returns true if the engine is currently running. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Engine")
    bool IsEngineOn() const { return FlightDataOutput.bEngineOn; }

    /** Returns true if the afterburner is currently engaged. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Engine")
    bool IsAfterburnerOn() const { return FlightDataOutput.bAfterburnerOn; }

    /** Returns true if the velocity never exceed speed (VNE) is being surpassed. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Limits")
    bool IsExceedingVNE() const { return FlightDataOutput.bExceedingVNE; }

    /** Returns true if the maximum positive G-force limit is being surpassed. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Limits")
    bool IsExceedingPositiveGLimit() const { return FlightDataOutput.bExceedingPositiveGLimit; }

    /** Returns true if the maximum negative G-force limit is being surpassed. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Output|Limits")
    bool IsExceedingNegativeGLimit() const { return FlightDataOutput.bExceedingNegativeGLimit; }









    /** Returns the current player input. */
    UFUNCTION(BlueprintCallable, BlueprintPure, Category = "Jet Flight Plugin|Flight Input")
    FJetPlayerInput GetPlayerInput() const { return PlayerInput; }







protected:

    //--------------------------------------------------------------------------
    //                           Animation Properties
    //--------------------------------------------------------------------------

    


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