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
    /* Thrust & Airbrake */
    bool ShouldRunPhysics; // false means no force will be applied (jet turned off)
    FJetPhysicsInput PlayerInput; //include all inputs (throttle, brake, roll, yaw, pitch)
    float ThrustPower;
    float AirBrakeIntensity;

    /* Lift & Drag Configuration */
    FRichCurve LiftCurve;
    float LiftMultiplier;
    float MinDragCoefficient;
    float MaxDragCoefficient;
    float InducedDragMultiplier;
    float DragInterpolationSpeed;
    float MaxLiftAcceleration;
    float SideSlipIntensity;

    /* Torque Main Settings & Configuration */
    float YawIntensity;
    float RollIntensity;
    float PitchIntensity;
    float MaxPitchRate;
    float MaxRollRate;
    float MaxYawRate;
    float RateResponse;
    float MaxAngularAccel;
    ETorqueControlMethod TorqueControlMethod = ETorqueControlMethod::SimpleTorque;
    float DampingFactor;

    /* Torque Rotation Scale When Turning */
    bool bEnableLiftBasedTorque;
    float LiftMinEffectiveness;
    float LiftStallAngle;
    float LiftCurveExponent;
    float TorqueDeadZone;

    /* Debug Data Configuration */
    float StallAOA;

    void Reset()
    {
        ShouldRunPhysics = false;
        PlayerInput = FJetPhysicsInput{ 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
        ThrustPower = 0.0f;
        AirBrakeIntensity = 0.0f;
        LiftCurve.Reset();
        LiftMultiplier = 0.0f;
        MinDragCoefficient = 0.0f;
        MaxDragCoefficient = 0.0f;
        InducedDragMultiplier = 0.0f;
        DragInterpolationSpeed = 0.0f;
        MaxLiftAcceleration = 0.0f;
        SideSlipIntensity = 0.0f;
        YawIntensity = 0.0f;
        RollIntensity = 0.0f;
        PitchIntensity = 0.0f;
        MaxPitchRate = 0.0f;
        MaxRollRate = 0.0f;
        MaxYawRate = 0.0f;
        RateResponse = 0.0f;
        MaxAngularAccel = 0.0f;
        TorqueControlMethod = ETorqueControlMethod::SimpleTorque;
        DampingFactor = 0.0f;
        bEnableLiftBasedTorque = false;
        LiftMinEffectiveness = 0.0f;
        LiftStallAngle = 0.0f;
        LiftCurveExponent = 0.0f;
        TorqueDeadZone = 0.0f;
        StallAOA = 0.0f;
        PlayerInput = FJetPhysicsInput{ 0.0f, 0.0f, 0.0f, 0.0f, 0.0f };
    }
};

/* Data sent from the physics thread to the game thread */
struct FJetAsyncOutput : public Chaos::FSimCallbackOutput
{
    /* Packed all data in one struct to save bandwich in rep. */
    FFlightOutput FlightOutput;

    void Reset() {
        FlightOutput.AppliedLift = 0.0f;
        FlightOutput.AOA = 0.0f;
        FlightOutput.TurnRateDeg = 0.0f;
        FlightOutput.SlipAngleDeg = 0.0f;
        FlightOutput.StallAlpha = 0.0f;
        FlightOutput.bIsStalling = false;
        FlightOutput.AppliedGForce = 0.0f;
    }
};

/* Physics thread class that apply & calculate flight forces using game thread data. */
class FPhysicsJetAsync : public Chaos::TSimCallbackObject<FJetAsyncInput, FJetAsyncOutput,
    (Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)>
{
public:

    /* Refferences for caching for better performance */
    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr;
    Chaos::FConstPhysicsObjectHandle CachedHandle = nullptr;
    Chaos::FPBDRigidParticleHandle* RigidParticle = nullptr;

    /* Variables For Smoth Physics Recreation (Used By Wheels Retract) */
    float SmoothedDragCoeff = 0.0f;
    float SmoothedGForce = 1.0f;
    FVector PreviousVelocity = FVector::ZeroVector;

    /* Physics thread main overrided functions */
    virtual void OnPreSimulate_Internal() override;
    virtual void OnPostInitialize_Internal() override;
    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override;

    /* Flight physics math helpers */
    float CalculateThrust_Internal(float ThrustPower, float Mass);
    float CalculateAOA_Internal(FVector Velocity, FVector ForwardVector, FVector UpVector);
    float CalculateLift_Internal(float MaxLiftForce, float Speed, float LiftMultiplier, const FRichCurve& LiftCurve, float AOA);
    FVector CalculateTorques_Internal(const FJetAsyncInput* Input);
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




protected:

    /* Set Player Throttle Input, Range From -1.0 To 1.0
       Note : This will not set the actual throttle that the engine generate bur rather will add a step*/
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetThrottleInput(float Input);
    /*Turn on or off the jet engine.*/
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetJetEngineState(bool bEnabled);
    /* Used to retract or extand landing wheels if jet support landing wheels retraction. */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetLandingWheelsState(bool bRetracted);
    /* Set Air Brake Input For Jet, Air brake add drag to slow down the jet on sky. (Range From 0.0 to 1.0) */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetAirBrakeInput(float Input);
    /* Set Taxi brake for jet wheels. (Range From 0.0 to 1.0) */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetBrakeInput(float Input);
    /* Set Pitch Input To Rotate The Jet (Range From -1.0 to 1.0). */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetPitchInput(float Input);
    /* Set Yaw Input To Rotate The Jet (Range From -1.0 to 1.0). */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetYawInput(float Input);
    /* Set Roll Input To Rotate The Jet (Range From -1.0 to 1.0). */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetRollInput(float Input);
    /* Set Jet Current Flaps Mode. */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetFlapsMode(EFlapMode Mode);
    /* Set Custom Flaps Mode, Require Flap Mode To Be Custom Or Set bApplyMode To True To Automaticaly Toggle Custom Flap Mode. */
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetCustomFlapsLevel(float Level, bool bApplyMode);


    /* Send Input To Server (Server Authority) */
    UFUNCTION(Server, Reliable) void Server_SetThrottleInput(float Input);
    UFUNCTION(Server, Reliable) void Server_SetLandingWheelsState(bool bRetracted);
    UFUNCTION(Server, Reliable) void Server_SetAirBrakeInput(float Input);
    UFUNCTION(Server, Unreliable) void Server_SetPitchInput(float Input);
    UFUNCTION(Server, Unreliable) void Server_SetRollInput(float Input);
    UFUNCTION(Server, Unreliable) void Server_SetYawInput(float Input);
    UFUNCTION(Server, Reliable) void Server_SetFlapsMode(EFlapMode Mode);
    UFUNCTION(Server, Reliable) void Server_SetCustomFlapsLevel(float Level, bool bApplyMode);
    UFUNCTION(Server, Reliable) void Server_SetJetEngineState(bool bEnabled);

    /* Notifier Functions For Replicated State & Input Variables Used For BP Notifiers */
    UFUNCTION() void OnRep_AreWheelsRetracted();
    UFUNCTION() void OnRep_AirBrakeInput();
    UFUNCTION() void OnRep_PitchInput();
    UFUNCTION() void OnRep_RollInput();
    UFUNCTION() void OnRep_YawInput();
    UFUNCTION() void OnRep_FlapsState();
    UFUNCTION() void OnRep_IsEngineOn();
    UFUNCTION() void OnRep_TargetThrottle();

    /* Input & State Related Variables */
    UPROPERTY(ReplicatedUsing = OnRep_AirBrakeInput) float AirBrakeInput = 0.f;
    UPROPERTY(ReplicatedUsing = OnRep_AreWheelsRetracted) bool bAreWheelsRetracted = false;
    UPROPERTY(ReplicatedUsing = OnRep_YawInput) float YawInput = 0.f;
    UPROPERTY(ReplicatedUsing = OnRep_RollInput) float RollInput = 0.f;
    UPROPERTY(ReplicatedUsing = OnRep_PitchInput) float PitchInput = 0.f;
    UPROPERTY(ReplicatedUsing = OnRep_IsEngineOn) bool bIsEngineOn = false;
    UPROPERTY(ReplicatedUsing = OnRep_TargetThrottle) float TargetThrottle = 0.f;

    //Flap mode is not here since it's BP Default Editable.


    /* EVENTS HELPERS USED IN BLUEPRINT - Executed on ALL machines(Server + Owning Client + Remote Clients) */
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnThrottleInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnPitchInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnRollInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnYawInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnAirBrakeInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnBrakeInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnEngineStateChanged(bool bEnabled);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnWheelsStatueChanged(bool bRetracted);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnFlapsModeChanged(EFlapMode Mode, float Custom);

    /* Apply factors on torque rotations based on altitude, throttle, speed or mixed factors with priority */
    UFUNCTION(BlueprintNativeEvent, Category = "Jet Input Functions") float ApplyRotationFactor(float Input) const;

    FJetPhysicsInput PlayerInput;



    float Throttle = 0.0f; /* Current Throttle The Jet Reached */

    UPROPERTY(Replicated) float ThrottleInput; /* Raw Throttle Input */










    //--------------------------------------------------------------------------
    //                              THROTTLE PROPERTIES
    //--------------------------------------------------------------------------

    /** Engine thrust power, higher value mean faster jet & expansive simulation. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    float ThrustPower = 800.0f;

    /** Automatically apply brakes when engine is off. */
    UPROPERTY(BlueprintReadOnly, EditDefaultsOnly, Category = "Mesh|Throttle Properties", meta = (DisplayName = "Use Brakes When Engine Off"))
    bool bBrakeOnEngineOff = true;

    /** Throttle acceleration curve (maps 0-1 input to output). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    UCurveFloat* AccelerationCurve;

    /** Use the same curve for acceleration and deceleration. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, DisplayName = "Use Same Curve For Both", Category = "Mesh|Throttle Properties")
    bool bUseOneThrottleCurve;

    /** Throttle deceleration curve (maps 0-1 input to output). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties", meta = (EditCondition = "!bUseOneThrottleCurve"))
    UCurveFloat* DecelerationCurve;

    /** Enable smooth throttle changes instead of instant response. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    bool bInterpolateThrottle = false;

    /** Speed of throttle interpolation (used when enabled). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties", meta = (EditCondition = "bInterpolateThrottle", EditConditionHides, ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ThrottleInterpolationSpeed = 2.0f;



    //--------------------------------------------------------------------------
    //                              TORQUE PROPERTIES
    //--------------------------------------------------------------------------

    /** Select torque mode: simple (direct input) or advanced (rate-based). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    ETorqueControlMethod TorqueControlMethod = ETorqueControlMethod::SimpleTorque;

    /** Base pitch authority (scaled by input). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float PitchStrength = 3.0f;

    /** Base roll authority (scaled by input). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float RollStrength = 2.0f;

    /** Base yaw authority (scaled by input). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float YawStrength = 0.3f;

    /** Damps angular velocity to reduce oscillation. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float DampingFactor = 0.5f;

    /** Enable lift-based turn penalty. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties|Lift Based Torque")
    bool bEnableLiftBasedTorque = true;

    /** Min turn effectiveness at 90° roll (0..1). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties|Lift Based Torque", meta = (EditCondition = "bEnableLiftBasedTorque"))
    float LiftMinEffectiveness = 0.15f;

    /** Roll angle (deg) where penalty begins. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties|Lift Based Torque", meta = (EditCondition = "bEnableLiftBasedTorque"))
    float LiftStallAngle = 60.0f;

    /** Exponent for non-linear falloff (>1 = sharper drop). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties|Lift Based Torque", meta = (EditCondition = "bEnableLiftBasedTorque"))
    float LiftCurveExponent = 1.5f;

    /** Max pitch rate (deg/s) at full input. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxPitchRate = 120.0f;

    /** Max roll rate (deg/s) at full input. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxRollRate = 180.0f;

    /** Max yaw rate (deg/s) at full input. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxYawRate = 90.0f;

    /** How quickly controller reaches desired angular rate. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float RateResponse = 6.0f;

    /** Clamp on angular acceleration (deg/s^2). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxAngularAccel = 720.0f;

    /** Minimum input magnitude required before advanced torque engages. */
    UPROPERTY(EditDefaultsOnly, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float TorqueDeadZone = 0.05f;

    /** Enable rotation scaling. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Torque Properties|Rotation Factor")
    bool bRotationFactorEnabled = false;

    /** Axes affected by the rotation factor. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    FRotationDirectionsList AffectedRotations;

    /** Rotation factor mode (throttle / speed / altitude blends). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    ERotInterpMethode RotationFactor = ERotInterpMethode::Throttle;

    /** Throttle range (used when throttle is part of the mode). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Throttle  || RotationFactor == ERotInterpMethode::AltitudeThrottle  || RotationFactor == ERotInterpMethode::SpeedThrottle) && bRotationFactorEnabled", EditConditionHides))
    FThrottleRange ThrottleRange;

    /** Speed range (used when speed is part of the mode). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Speed  || RotationFactor == ERotInterpMethode::SpeedAltitude  || RotationFactor == ERotInterpMethode::SpeedThrottle) && bRotationFactorEnabled", EditConditionHides))
    FSpeedRange JetSpeedRange;

    /** Altitude range (used when altitude is part of the mode). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Altitude || RotationFactor == ERotInterpMethode::AltitudeThrottle || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides))
    FAltitudeRange JetAltitudeRange;

    /** Blend weight between speed and throttle (0..1). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::SpeedThrottle || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float SpeedPriority = 0.5f;

    /** Blend weight between altitude and throttle (0..1). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "RotationFactor == ERotInterpMethode::AltitudeThrottle && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float AltitudePriority = 0.5f;



    //--------------------------------------------------------------------------
    //                           Lift Properties
    //--------------------------------------------------------------------------

    /** Maximum lift acceleration (cm/s^2). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Lift Properties")
    float MaxLiftAcceleration = 3000.0f;

    /** Lift curve (lift vs angle of attack). */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Mesh|Lift Properties")
    UCurveFloat* LiftCurve;



    //--------------------------------------------------------------------------
    //                           Flaps Properties
    //--------------------------------------------------------------------------

    /** Default flaps mode, */
    UPROPERTY(ReplicatedUsing = OnRep_FlapsState, BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    FFlapState FlapsState;

    /** Lift/drag settings per flap mode (hidden in Custom mode). */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Mesh|Flaps Properties", meta = (EditCondition = "FlapsState.Mode != EFlapMode::FlapCustom", EditConditionHides))
    FFlapsEffects FlapsEffectsOnJet;

    /** Custom flap settings (hidden unless Custom mode). */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Mesh|Flaps Properties", meta = (EditCondition = "FlapsState.Mode == EFlapMode::FlapCustom", EditConditionHides))
    FCustomFlapSettings CustomFlapsEffect;



    //--------------------------------------------------------------------------
    //                           Drag Properties
    //--------------------------------------------------------------------------

    /** Extra drag from lift-induced G (multiplier), will cause energy bleed in turn (Recommanded Off). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Drag Properties")
    float InducedDragMultiplier = 0.0f;

    /** How fast drag responds to changes (units/sec). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Drag Properties")
    float DragInterpolationSpeed = 1.0f;

    /** Additional drag applied by airbrake input. */
    UPROPERTY(EditDefaultsOnly, Category = "Mesh|Drag Properties")
    float AirBrakeIntensity = 50.0f;

    /** How strongly the jet drifts/slides in turns. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Drag Properties")
    float SideSlipIntensity = 0.0f;



    //--------------------------------------------------------------------------
    //                           Flight Output Properties
    //--------------------------------------------------------------------------

    /** Stall angle (deg) where lift penalty starts. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flight Output", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float StallAOA = 20.0f;

    /** Sea level reference for altitude calculations. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flight Output")
    float SeaLevel = 0.0f;

    /* For acces in blueprint, use the getter functions for each data value. */
    UPROPERTY(Replicated)
    FFlightOutput FlightOutput;
    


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

    























public:   // -- FLIGHT JET LIBRARY -- RETRIVE FLIGHT INFORMATIONS -- //

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetCurrentThrottle() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    FVector GetJetVelocity() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetTargetThrottle() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetPitchInput() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetRollInput() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetYawInput() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetAirBrakeInput() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetBrakeInput() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool GetJetEngineState() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool AreWheelsRetracted() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetFlapsLevel() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    EFlapMode GetFlapsMode() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetAngleOfAttack() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetAppliedLift() const;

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
    float GetJetAltitudeAboveSea() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetTurnRate() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetSlipAngle() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool IsJetStalling() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetStallAlpha() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetAppliedGForce() const;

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
    EJetNetSimMode NetSimMode = EJetNetSimMode::ServerAuthoritative;

    /** How many times per second the owning client sends state to server (ClientAuthoritative only). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking", meta = (ClampMin = "1.0", ClampMax = "120.0", UIMin = "5.0", UIMax = "60.0"))
    float ClientStateSendRateHz = 30.0f;

    /** If true, only correct location/rotation when error exceeds thresholds; velocities always sync. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Error Margin")
    bool bUseErrorMargin = true;

    /** Location error threshold (cm) before we correct to replicated location. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Error Margin", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float MaxLocationError = 250.0f;

    /** Rotation error threshold (degrees) before we correct to replicated rotation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Error Margin", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float MaxRotationError = 15.0f;

    /** Called on the server when the error margin is exceeded (location or rotation). */
    UFUNCTION(BlueprintImplementableEvent, Category = "Networking|Error Margin")
    void OnErrorMarginExceeded(float CurrentError);

    /** Legacy smoothing speed (used as fallback when per-channel speeds are 0). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Interpolation", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float ReplicationInterpSpeed = 7.f;

    /** Interpolation speed for location corrections (0 = snap). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Interpolation", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float LocationInterpSpeed = 0.0f;

    /** Interpolation speed for rotation corrections (0 = snap). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Interpolation", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float RotationInterpSpeed = 0.0f;

    /** Interpolation speed for linear velocity sync (0 = snap). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Interpolation", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float LinearVelocityInterpSpeed = 0.0f;

    /** Interpolation speed for angular velocity sync (radians/sec) (0 = snap). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Networking|Interpolation", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float AngularVelocityInterpSpeed = 0.0f;

protected:
    /** RPC: owning client streams its current physics state to the server (ClientAuthoritative only). */
    UFUNCTION(Server, Unreliable)
    void Server_ReceiveClientState(const FJetRepState& ClientState);

    void SendClientStateToServer(float DeltaTime);

private:
    float ClientStateSendAccumulator = 0.0f;

    void DrawJetDebugUI();

    void MoveSimulatedClient(float DeltaTime);
    void CaptureServerState();

    float ComputeLocationError(const FVector& CurrentLocation, const FVector& ReplicatedLocation) const;
    float ComputeRotationErrorDeg(const FRotator& CurrentRotation, const FRotator& ReplicatedRotation) const;
    void ApplyReplicatedPhysicsState(const FJetRepState& State, float DeltaTime, bool bApplyLocationRotation);

    UPROPERTY(Replicated)
    FJetRepState ReplicationState;

};
