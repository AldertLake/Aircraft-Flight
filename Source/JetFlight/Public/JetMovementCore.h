#pragma once

#include "CoreMinimal.h"
#include "WheeledVehiclePawn.h"
#include "JetDataTypes.h"
#include "Chaos/SimCallbackObject.h"
#include "JetMovementCore.generated.h"

UENUM(BlueprintType)
enum class ETorqueControlMethod : uint8
{
    SimpleTorque UMETA(DisplayName = "Simple Torque"),
    AdvancedTorque UMETA(DisplayName = "Advanced Torque"),
};

struct FJetAsyncInput : public Chaos::FSimCallbackInput
{

    /*
    // Player Inputs
    float ThrottleInput;
    float AirBrakeInput;
    float YawInput;
    float RollInput;
    float PitchInput;
    */
    float DampingFactor;

    FJetPhysicsInput PlayerInput;

    // Configs
    float ThrustPower;
    float AirBrakeIntensity;
    float DragInterpolationSpeed;
    float MaxLiftAcceleration;
    float YawIntensity;
    float RollIntensity;
    float PitchIntensity;
    float SideSlipIntensity; // Controls Arcade Grip
    float MaxPitchRate;
    float MaxRollRate;
    float MaxYawRate;
    float RateResponse;
    float MaxAngularAccel;
    ETorqueControlMethod TorqueControlMethod = ETorqueControlMethod::SimpleTorque;
    bool ShouldRunPhysics;

    FRichCurve LiftCurve;
    float LiftMultiplier;
    float MinDragCoefficient;
    float MaxDragCoefficient;
    float InducedDragMultiplier;
    float StallAOA;

    void Reset()
    {
        /*
        ThrottleInput = 0.0f;
        AirBrakeInput = 0.0f;
        YawInput = 0.0f;
        RollInput = 0.0f;
        PitchInput = 0.0f;
        */
        DampingFactor = 0.0f;

        ThrustPower = 0.0f;
        AirBrakeIntensity = 0.0f;
        DragInterpolationSpeed = 0.0f;
        MaxLiftAcceleration = 0.0f;
        YawIntensity = 0.0f;
        RollIntensity = 0.0f;
        PitchIntensity = 0.0f;
        SideSlipIntensity = 0.0f;
        MaxPitchRate = 0.0f;
        MaxRollRate = 0.0f;
        MaxYawRate = 0.0f;
        RateResponse = 0.0f;
        MaxAngularAccel = 0.0f;
        TorqueControlMethod = ETorqueControlMethod::SimpleTorque;
        ShouldRunPhysics = false;

        LiftCurve.Reset();
        LiftMultiplier = 0.0f;
        MinDragCoefficient = 0.0f;
        MaxDragCoefficient = 0.0f;
        InducedDragMultiplier = 0.0f;
        StallAOA = 0.0f;
    }
};

struct FJetAsyncOutput : public Chaos::FSimCallbackOutput
{
    float AOA;
    float AppliedLift;
    float AppliedGForce;
    float TurnRateDeg;
    float SlipAngleDeg;
    float StallAlpha;
    bool bIsStalling;

    void Reset() {
        AOA = 0;
        AppliedLift = 0;
        AppliedGForce = 0;
        TurnRateDeg = 0;
        SlipAngleDeg = 0;
        StallAlpha = 0;
        bIsStalling = false;
    }
};


class FPhysicsJetAsync : public Chaos::TSimCallbackObject<FJetAsyncInput, FJetAsyncOutput,
    (Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)>
{
public:

    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr;
    Chaos::FConstPhysicsObjectHandle CachedHandle = nullptr;
    Chaos::FPBDRigidParticleHandle* RigidParticle = nullptr;

    // Simulation State
    float SmoothedDragCoeff = 0.0f;
    float SmoothedGForce = 1.0f;
    FVector PreviousVelocity = FVector::ZeroVector;

    // Internal Functions
    virtual void OnPreSimulate_Internal() override;
    virtual void OnPostInitialize_Internal() override;
    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override;

    // Physics Math Helpers
    float CalculateThrust_Internal(float ThrustPower, float Mass);
    float CalculateAOA_Internal(FVector Velocity, FVector ForwardVector, FVector UpVector);
    float CalculateLift_Internal(float MaxLiftForce, float Speed, float LiftMultiplier, const FRichCurve& LiftCurve, float AOA);
    FVector CalculateTorques_Internal(const FJetAsyncInput* Input);
};

class UJetAnimationInstance;
class UChaosWheeledVehicleMovementComponent;
class UChaosVehicleWheel;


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

    // ... (Inputs) ...
protected:
    /*
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetThrottleInput(float input);
    */


    /*
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetJetEngineState(bool bEnabled);
    */


    // 2. Replace the two separate variables with one replicated struct
    UPROPERTY(ReplicatedUsing = OnRep_FlapsState, BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    FFlapState FlapsState;

    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input")
    void SetFlapsMode(EFlapMode Mode);

    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input")
    void SetCustomFlapsLevel(float Level, bool bApplyMode);


    UFUNCTION()
    void OnRep_FlapsState();

    // 3. SERVER RPCs
    UFUNCTION(Server, Reliable, WithValidation)
    void Server_SetFlapsMode(EFlapMode Mode);

    UFUNCTION(Server, Reliable, WithValidation)
    void Server_SetCustomFlapsLevel(float Level, bool bApplyMode);



    /*
    
     Current flap mode (retracted, extended, or custom value). 
    UPROPERTY(ReplicatedUsing = OnRep_FlapsState, BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    EFlapMode FlapsMode = EFlapMode::FlapRetracted;
     Custom flap blend (0-1) when FlapMode == FlapCustom. 
    UPROPERTY(ReplicatedUsing = OnRep_FlapsState, EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flaps Properties", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float FlapsLevel = 0.0f;

    */





    // LOCAL INPUT
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetLandingWheelsState(bool bRetracted);
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input") void SetBrakeInput(float Input);
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input")void SetPitchInput(float Input);
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input")void SetYawInput(float Input);
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input")void SetRollInput(float Input);


    // SEND INPUT TO THE SERVER (AUTORITY)
    UFUNCTION(Server, Reliable) void Server_SetLandingWheelsState(bool bRetracted);
    UFUNCTION(Server, Unreliable) void Server_SetBrakeInput(float Input);
    UFUNCTION(Server, Unreliable) void Server_SetPitchInput(float Input);
    UFUNCTION(Server, Unreliable) void Server_SetRollInput(float Input);
    UFUNCTION(Server, Unreliable) void Server_SetYawInput(float Input);


    // ON REP INPUT
    UFUNCTION() void OnRep_AreWheelsRetracted();
    UFUNCTION() void OnRep_BrakeInput();
    UFUNCTION() void OnRep_PitchInput();
    UFUNCTION() void OnRep_RollInput();
    UFUNCTION() void OnRep_YawInput();


    // INPUT VARIABLES
    UPROPERTY(ReplicatedUsing = OnRep_BrakeInput) float BrakeInput = 0.0f;
    UPROPERTY(ReplicatedUsing = OnRep_AreWheelsRetracted) bool bAreWheelsRetracted;
    UPROPERTY(ReplicatedUsing = OnRep_YawInput) float YawInput = 0.0f;
    UPROPERTY(ReplicatedUsing = OnRep_RollInput) float RollInput = 0.0f;
    UPROPERTY(ReplicatedUsing = OnRep_PitchInput) float PitchInput = 0.0f;




    // EVENTS HELPERS USED IN BLUEPRINT - Executed on ALL machines (Server + Owning Client + Remote Clients)
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnThrottleInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnPitchInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnRollInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnYawInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnBrakeInputReceived(float Input);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnEngineStateChanged(bool bEnabled);
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnWheelsStatueChanged(bool bRetracted);

    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions") void OnFlapsModeChanged(EFlapMode Mode, float Custom);





    // 3. REP NOTIFIER (Runs on all clients automatically, manual on server)
    UFUNCTION()
    void OnRep_IsEngineOn();

    // 4. SERVER RPC
    UFUNCTION(Server, Reliable, WithValidation)
    void Server_SetJetEngineState(bool bEnabled);

    UPROPERTY(ReplicatedUsing = OnRep_IsEngineOn, BlueprintReadOnly, Category = "Jet Flight Plugin|State")
    bool bIsEngineOn = false;

    // 1. PUBLIC API (Called by Player Input)
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input")
    void SetJetEngineState(bool bEnabled);






    FJetPhysicsInput PlayerInput;

    float Throttle = 0.0f;

    UPROPERTY(Replicated) float ThrottleInput; /* Raw Throttle Input */

    // 1. PUBLIC API
    UFUNCTION(BlueprintCallable, Category = "Jet Flight Plugin|Input")
    void SetThrottleInput(float Input);

    // 2. REPLICATED VARIABLE (The "Lever")
    UPROPERTY(ReplicatedUsing = OnRep_TargetThrottle, BlueprintReadOnly, Category = "Jet Flight Plugin|State")
    float TargetThrottle;

    // 3. REP NOTIFIER
    UFUNCTION()
    void OnRep_TargetThrottle();

    // 4. SERVER RPC (Reliable is okay here if clicks aren't too spammy, otherwise Unreliable)
    UFUNCTION(Server, Reliable, WithValidation)
    void Server_SetThrottleInput(float Input);


    UFUNCTION(BlueprintNativeEvent, Category = "Jet Input Functions") float ApplyRotationFactor(float Input) const;














private:
    /*
    float Throttle = 0.0f;

    UPROPERTY(Replicated)
    float TargetThrottle = 0.0f;
    */

public:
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
    float GetJetBrakeInput() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool GetJetEngineState() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool AreWheelsRetracted() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetFlapsLevel() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    EFlapMode GetFlapsMode() const;


protected:
    /** Additional drag applied based on lift-induced G load. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    float InducedDragMultiplier = 1.0f;

    /** How fast drag responds to changes in throttle/airbrake input (units/sec). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    float DragInterpolationSpeed = 1.0f;

    // ----------------------------------- THRUST PROPERTIES ----------------------------------- //
protected:
    /** Engine thrust power multiplier. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    float ThrustPower = 1500.0f;

    /** Additional drag applied by airbrake input. */
    UPROPERTY(EditDefaultsOnly, Category = "Mesh|Throttle Properties")
    float AirBrakeIntensity = 2.0f;

    /** Throttle acceleration curve (0-1 input to output). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    UCurveFloat* AccelerationCurve;

    /** Use AccelerationCurve for both acceleration and deceleration. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, DisplayName = "Use Same Curve For Both", Category = "Mesh|Throttle Properties")
    bool bUseOneThrottleCurve;

    /** Throttle deceleration curve (0-1 input to output). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties", meta = (EditCondition = "!bUseOneThrottleCurve"))
    UCurveFloat* DecelerationCurve;

    /** Enable throttle interpolation instead of instant changes. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    bool bInterpolateThrottle = false;

    /** Speed of throttle interpolation when enabled. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties", meta = (EditCondition = "bInterpolateThrottle", EditConditionHides, ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ThrottleInterpolationSpeed = 2.0f;

    // --------------------------- TORQUE SECTION --------------------------- //
    /** Base pitch authority (scaled by input and rotation factors). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float PitchStrength = 3.0f;

    /** Base roll authority (scaled by input and rotation factors). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float RollStrength = 2.0f;

    /** Base yaw authority (scaled by input and rotation factors). */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float YawStrength = 0.3f;

    /** Damps angular velocity to prevent overshoot and oscillation. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float DampingFactor = 0.5f;

    /** Select between simple torque and rate-based torque control. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    ETorqueControlMethod TorqueControlMethod = ETorqueControlMethod::SimpleTorque;

    /** Maximum pitch rate in deg/sec at full input. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxPitchRate = 120.0f;

    /** Maximum roll rate in deg/sec at full input. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxRollRate = 180.0f;

    /** Maximum yaw rate in deg/sec at full input. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxYawRate = 90.0f;

    /** How quickly the controller reaches the desired angular rate. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float RateResponse = 6.0f;

    /** Clamp on angular acceleration (deg/sec^2) for arcade stability. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties", meta = (EditCondition = "TorqueControlMethod == ETorqueControlMethod::AdvancedTorque", EditConditionHides, ClampMin = "0.0", UIMin = "0.0"))
    float MaxAngularAccel = 720.0f;

    /** Enable rotation scaling based on speed/altitude/throttle. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Torque Properties|Rotation Factor")
    bool bRotationFactorEnabled = false;

    /** Which axes are affected by rotation factor. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    FRotationDirectionsList AffectedRotations;

    /** Choose the rotation factor mode (throttle/speed/altitude blends). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    ERotInterpMethode RotationFactor = ERotInterpMethode::Throttle;

    /** Throttle range used by rotation factor. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Throttle  || RotationFactor == ERotInterpMethode::AltitudeThrottle  || RotationFactor == ERotInterpMethode::SpeedThrottle) && bRotationFactorEnabled", EditConditionHides))
    FThrottleRange ThrottleRange;

    /** Speed range used by rotation factor. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Speed  || RotationFactor == ERotInterpMethode::SpeedAltitude  || RotationFactor == ERotInterpMethode::SpeedThrottle) && bRotationFactorEnabled", EditConditionHides))
    FSpeedRange JetSpeedRange;

    /** Altitude range used by rotation factor. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Altitude || RotationFactor == ERotInterpMethode::AltitudeThrottle || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides))
    FAltitudeRange JetAltitudeRange;

    /** Blend weight when mixing speed-based and throttle-based rotation factors. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::SpeedThrottle || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float SpeedPriority = 0.5f;

    /** Blend weight when mixing altitude-based and throttle-based rotation factors. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "RotationFactor == ERotInterpMethode::AltitudeThrottle && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float AltitudePriority = 0.5f;

    // ------------------------------ LIFT & DRAG ------------------------------ //
    /** Maximum lift acceleration applied by the lift model (cm/s^2). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    float MaxLiftAcceleration = 3000.0f;

    /** Angle of attack (deg) where stall begins in arcade mode. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float StallAOA = 20.0f;

    /** Sea level reference for altitude calculations. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    float SeaLevel = 0.0f;


    /** Lift/drag settings for each flap mode. */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Mesh|Flaps Properties")
    FFlapsEffects FlapsEffectsOnJet;

    /** Controls how tightly the jet grips the air in turns. 0 = Arcade/Rail (no drift), higher = more drift/slide. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Physics")
    float SideSlipIntensity = 10.0f;

public:
    virtual void Tick(float DeltaTime) override;
    virtual void BeginPlay() override;
    virtual void PostInitializeComponents() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

    void SendDataToPhysicsThread();
    void ReceiveDataFromPhysicsThread();

private:
    float AppliedLift = 0;
    bool bIsFlightWheelsEnabled = false;
    float AOA = 0.0f;
    float TurnRateDeg = 0.0f;
    float SlipAngleDeg = 0.0f;
    float StallAlpha = 0.0f;
    bool bIsStalling = false;
    float AppliedGForce = 0.0f;

    bool bBrakeOnEngineOff = true;

public:
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetAngleOfAttack() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetAppliedLift() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool IsJetFlying() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool AreFlightWheelsEnabled() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetCurrentSpeed() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetForwardSpeed() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    UJetAnimationInstance* GetJetAnimationInstance() const;

    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    FJetAnimData GetJetCurrentAnimationData() const;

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
    FJetAnimData GetJetLocalAnimationData() const;

protected:
    void EnableFlightWheels(bool bEnable);

    // ------------------------- DEBUG ------------------------- //
protected:
    /** Enable debug prints and on-screen messages. */
    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization")
    bool EnableDebugMode = false;

    /** Debug message color for on-screen output. */
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Optimization")
    FLinearColor DebugColor;

    /** I use this function to print, it will not print if EnableDebugMode is not true*/
    UFUNCTION(BlueprintCallable, Category = "Optimization")
    void PrintError(FString ErrorText);

    // ------------------------------ JET ANIMATION ------------------------------ //
protected:
    /** Minimum fan animation rate when idle. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Animation", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float TurbofanIdleRate = 0.2f;

    /** Interpolation speed for animation state blending. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Animation", meta = (ClampMin = "0.0", ClampMax = "10.0", UIMin = "0.0", UIMax = "10.0"))
    float AnimationInterpolationSpeed = 2.0f;

    /** Replicated animation data updated by the physics thread. */
    UPROPERTY(Replicated, BlueprintReadWrite, Category = "Animation", Transient)
    FJetAnimData JetAnimData;


};