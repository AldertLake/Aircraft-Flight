#pragma once

#include "CoreMinimal.h"
#include "WheeledVehiclePawn.h"
#include "JetDataTypes.h"
#include "Chaos/SimCallbackObject.h"
#include "JetMovementCore.generated.h"

struct FJetAsyncInput : public Chaos::FSimCallbackInput
{
    float ThrottleInput;
    float AirBrakeInput;
    float YawInput;
    float RollInput;
    float PitchInput;
    float DampingFactor;

    float ThrustPower;
    float AirBrakeIntensity;
    float DragInterpolationSpeed;
    float MaxLiftAcceleration;
    float YawIntensity;
    float RollIntensity;
    float PitchIntensity;
    float SideSlipIntensity; // ADDED: Controls lateral grip
    bool ShouldRunPhysics;
    FRichCurve LiftCurve;
    float LiftMultiplier;
    float MinDragCoefficient;
    float MaxDragCoefficient;
    float InducedDragMultiplier;

    void Reset()
    {
        ThrottleInput = 0.0f;
        AirBrakeInput = 0.0f;
        YawInput = 0.0f;
        RollInput = 0.0f;
        PitchInput = 0.0f;
        DampingFactor = 0.0f;

        ThrustPower = 0.0f;
        AirBrakeIntensity = 0.0f;
        DragInterpolationSpeed = 0.0f;
        MaxLiftAcceleration = 0.0f;
        YawIntensity = 0.0f;
        RollIntensity = 0.0f;
        PitchIntensity = 0.0f;
        SideSlipIntensity = 0.0f; // ADDED
        ShouldRunPhysics = false;
        LiftCurve.Reset();
        LiftMultiplier = 0.0f;
        MinDragCoefficient = 0.0f;
        MaxDragCoefficient = 0.0f;
        InducedDragMultiplier = 0.0f;
    }
};

struct FJetAsyncOutput : public Chaos::FSimCallbackOutput
{
    //VALUES USED FOR DEBUG & AVIONICS
    float AOA;
    float AppliedLift;
    float AppliedGForce;

    void Reset() {
        AOA = 0;
        AppliedLift = 0;
        AppliedGForce = 0;
    }
};

/** Physics thread class that handle flight & apply forces & torques. */
//class FPhysicsJetAsync : public Chaos::TSimCallbackObject<FJetAsyncInput, FJetAsyncOutput, Chaos::ESimCallbackOptions::Presimulate>
class FPhysicsJetAsync : public Chaos::TSimCallbackObject<FJetAsyncInput, FJetAsyncOutput,
    (Chaos::ESimCallbackOptions::Presimulate | Chaos::ESimCallbackOptions::PhysicsObjectUnregister)>
{
public:

    Chaos::FConstPhysicsObjectHandle PhysicsObject = nullptr;
    Chaos::FConstPhysicsObjectHandle CachedHandle = nullptr;

    //Cache the rigid particle to avoid lookups
    Chaos::FPBDRigidParticleHandle* RigidParticle = nullptr;
    float SmoothedDragCoeff = 0.0f;
    FVector PreviousVelocity = FVector::ZeroVector;

    // PHYSICS TICK LOGIC - FLIGHT CORE ON THE PHYSICS THREAD
    virtual void OnPreSimulate_Internal() override;
    virtual void OnPostInitialize_Internal() override;
    virtual void OnPhysicsObjectUnregistered_Internal(Chaos::FConstPhysicsObjectHandle InPhysicsObject) override; //GET NOTIFIED WHEN UNREGISTRED

    //FUNCTIONS USED FOR FLIGHT
    float CalculateThrust_Internal(float ThrustPower, float Mass);
    float CalculateAOA_Internal(FVector Velocity, FVector ForwardVector, FVector UpVector);
    float CalculateLift_Internal(float MaxLiftForce, float Speed, float LiftMultiplier, const FRichCurve& LiftCurve, float AOA);
    FVector CalculateTorques_Internal(FQuat R, Chaos::FVec3 I, Chaos::FVec3 CurrentAngularVel, float Pitch, float Roll, float Yaw, float DF, float PitchInt, float RollInt, float YawInt);
};

class UJetAnimationInstance;
class UChaosWheeledVehicleMovementComponent;
class UChaosVehicleWheel;
//struct FJetAnimData;

/** The Jet Core class that handle everthing starting from animations & reaching physics forces & torques. */
UCLASS()
class JETFLIGHT_API AJetMovementCore : public AWheeledVehiclePawn
{
    GENERATED_BODY()

public:

    AJetMovementCore();

    /** Physics thread running all forces & torques */
    FPhysicsJetAsync* PhysicsJetAsync = nullptr;

    /** Used to cache wheels & apply a fake calss when wheels retracted */
    TObjectPtr<UChaosWheeledVehicleMovementComponent> ChaosRef;
    TArray<TSubclassOf<UChaosVehicleWheel>> DefaultWheelClasses;

    /** Refference to the skeletal mesh of the jet */
    USkeletalMeshComponent* JetMesh = GetMesh();

    /** Refference to the jet animation instance */
    TWeakObjectPtr<UJetAnimationInstance> JetAnimationInstance;

    // ------------------------ INPUT SECTION - REGISTER INPUT ------------------------ //

protected: //FUNCTION USED TO REGISTER INPUT

    /** Set input for throttle (range 0 to 1) */
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetThrottleInput(float input);

    /** Rotation factor will reduce rotation intensity depending on a factor (Logic Implemented in BP) */
    UFUNCTION(BlueprintNativeEvent, Category = "Jet Input Functions")
    float ApplyRotationFactor(float Input) const;

    /** Set input for Pitch Rotator (range -1 to 1) */
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetPitchInput(float Input);

    /** Set input for Roll Rotator (range -1 to 1) */
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetRollInput(float Input);

    /** Set input for Yaw Rotator (range -1 to 1) */
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetYawInput(float Input);

    /** Set input for WheelBrake & AirBrake (range 0 to 1) */
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetBrakeInput(float Input);

    /** Turn jet engine on or off */
    UFUNCTION(BlueprintCallable, Server, Reliable, Category = "Jet Flight Plugin|Input")
    void SetJetEngineState(bool bEnabled);

    // ------------------------ INPUT SECTION - BLUEPRINT NOTIFIERS ------------------------ //

    /*Event fire in blueprint once player set throttle input (Run On Server & Require Engine On To Run). */
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions", DisplayName = "On Throttle Input Received")
    void OnThrottleInputReceived(float Input);
    /*Event fire in blueprint once player set Pitch input (Run On Server & Require Engine On To Run). */
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions", DisplayName = "On Pitch Input Received")
    void OnPitchInputReceived(float Input);
    /*Event fire in blueprint once player set Roll input (Run On Server & Require Engine On To Run). */
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions", DisplayName = "On Roll Input Received")
    void OnRollInputReceived(float Input);
    /*Event fire in blueprint once player set Yaw input (Run On Server & Require Engine On To Run). */
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions", DisplayName = "On Yaw Input Received")
    void OnYawInputReceived(float Input);
    /*Event fire in blueprint once player set Brake input (Run On Server & Require Engine On To Run). */
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions", DisplayName = "On Brake Input Received")
    void OnBrakeInputReceived(float Input);
    /*Event fire in blueprint once player power on or off the jet (Run On Server). */
    UFUNCTION(BlueprintImplementableEvent, Category = "Jet Input Functions", DisplayName = "On Engine State Changed")
    void OnEngineStateChanged(bool bEnabled);


private: //VARIABLES THAT STORE INPUT

    float Throttle = 0.0f;

    UPROPERTY(Replicated)
    float TargetThrottle = 0.0f;

    UPROPERTY(Replicated)
    float YawInput = 0.0f;

    UPROPERTY(Replicated)
    float RollInput = 0.0f;

    UPROPERTY(Replicated)
    float PitchInput = 0.0f;

    UPROPERTY(Replicated)  ////// NEEEEEEEED IMPLEMENTATION USING COUNTER  FORCE + BOTH AIRBRAKE & TAXI BRAKE
        float BrakeInput = 0.0f;

public: //FUNCTION TO GET CURRENT INPUT IN BP

    /*Return the current throtte used by jet & */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetCurrentThrottle() const;

    /*Retunr the jet direction & speed (speed is the length of the vector). */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    FVector GetJetVelocity() const;

    /** Return target throttle that user want to reach when interpolation is enabled */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetTargetThrottle() const;

    /** Return the input value of Pitch rotator (range -1 to 1) */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetPitchInput() const;

    /** Return the input value of Roll rotator (range -1 to 1) */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetRollInput() const;

    /** Return the input value of Yaw rotator (range -1 to 1) */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetYawInput() const;

    /** Return the brake & airbrake input (range 0 to 1) */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Input")
    float GetJetBrakeInput() const;

    /** Return if the jet engine is turned on or off */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool GetJetEngineState() const;





    /// E N D



protected:

    //--------- FLAPS SETTINGS ---------\\
    


    //--------- CAMERA SETTINGS ---------\\
        
    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    float AppliedGForce = 0.0f;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    float InducedDragMultiplier = 1.0f;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    float DragInterpolationSpeed = 1.0f;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    bool bSkipCameraRoll = false;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    ECameraMode CameraMode = ECameraMode::ThirdPerson;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    bool bSupportFirstPerson = true;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    bool bSupportThirdPerson = true;





















































    // ----------------------------------- THRUST PROPERTIES ----------------------------------- //

protected:

    /*The Power generated by your jet thrust — higher values give higher speed but reduce stability and make rotation harder.
    Extreme values can destabilize the physics (may cause jitter or collision issues). Example: 1500 -> ~16700 UU/s (~601 km/s) under default drag/lift. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    float ThrustPower = 1500.0f;

    /** Multiplier for the airbrake drag intensity. Higher values mean stronger braking force. */
    UPROPERTY(EditDefaultsOnly, Category = "Mesh|Throttle Properties")
    float AirBrakeIntensity = 2.0f;

    /** Acceleration curve used to map throttle input to acceleration over time. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    UCurveFloat* AccelerationCurve;

    /** If true, use the same curve for both acceleration and deceleration. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, DisplayName = "Use Same Curve For Both", Category = "Mesh|Throttle Properties")
    bool bUseOneThrottleCurve;

    /** Deceleration curve used when not sharing the same curve. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties", meta = (EditCondition = "!bUseOneThrottleCurve"))
    UCurveFloat* DecelerationCurve;

    /** If true, throttle value is smoothed/interpolated rather than instant. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties")
    bool bInterpolateThrottle = false;

    /** Speed of throttle interpolation when bInterpolateThrottle is true. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Throttle Properties", meta = (EditCondition = "bInterpolateThrottle", EditConditionHides, ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ThrottleInterpolationSpeed = 2.0f;

    // --------------------------- TORQUE SECTION - MAIN TORQUE SETTINGS --------------------------- //

    /** Pitch torque intensity applied to the mesh. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float PitchStrength = 3.0f;

    /** Roll torque intensity applied to the mesh. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float RollStrength = 2.0f;

    /** Yaw torque intensity applied to the mesh. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float YawStrength = 0.3f;

    /** Angular damping factor applied to rotational torque. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "Mesh|Torque Properties")
    float DampingFactor = 0.5f;

    // ------------------------------ TORQUE SECTION - ROTATION FACTOR ------------------------------ //

    /** Enables rotation factor scaling to modulate jet rotation intensity using speed, throttle, and/or altitude. */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Torque Properties|Rotation Factor")
    bool bRotationFactorEnabled = false;

    /** Specifies which rotation axes are affected by the rotation factor (recommended: all axes). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    FRotationDirectionsList AffectedRotations;

    /** Defines the method used to drive rotation intensity (Speed, Throttle, Altitude, or combined modes). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    ERotInterpMethode RotationFactor = ERotInterpMethode::Throttle;

    /** Throttle range used to remap jet speed to rotation intensity when a throttle-based method is selected. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Throttle  || RotationFactor == ERotInterpMethode::AltitudeThrottle  || RotationFactor == ERotInterpMethode::SpeedThrottle) && bRotationFactorEnabled", EditConditionHides))
    FThrottleRange ThrottleRange;

    /** Speed range used to remap jet speed to rotation intensity when a speed-based method is selected (In meter meaning speed divided by 100). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Speed  || RotationFactor == ERotInterpMethode::SpeedAltitude  || RotationFactor == ERotInterpMethode::SpeedThrottle) && bRotationFactorEnabled", EditConditionHides))
    FSpeedRange JetSpeedRange;

    /** Altitude range used to remap altitude to rotation intensity when an altitude-based method is selected (Z origin in meter meaning divided by 100). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Altitude || RotationFactor == ERotInterpMethode::AltitudeThrottle || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides))
    FAltitudeRange JetAltitudeRange;

    /** Weight given to the speed factor when combining multiple rotation factors (0.0 ignores speed, 1.0 gives full priority). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::SpeedThrottle || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float SpeedPriority = 0.5f;

    /** Weight given to the altitude factor when combining multiple rotation factors (0.0 ignores altitude, 1.0 gives full priority). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Torque Properties|Rotation Factor", meta = (EditCondition = "RotationFactor == ERotInterpMethode::AltitudeThrottle && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float AltitudePriority = 0.5f;

    // ------------------------------ LIFT & DRAG PROPERTIES ------------------------------ //

    /**/
    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    float MaxLiftAcceleration = 3000.0f;

    /** Reference sea level (Z = 0) used to calculate jet altitude and flight behavior (Rotation factor). */
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    float SeaLevel = 0.0f;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flaps Properties")
    EFlapMode FlapMode = EFlapMode::FlapRetracted;

    UPROPERTY(Replicated, EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flaps Properties", meta = (EditCondition = "FlapMode==EFlapMode::FlapCustom", ClampMin = "0.25", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float CustomFlap = 0.0f;

    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Mesh|Flaps Properties")
    FFlapsEffects FlapsEffectsOnJet;

    /** Controls how tightly the jet grips the air in turns. 0 = Drift/Physics, 10+ = Arcade/Rail. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Physics")
    float SideSlipIntensity = 10.0f;

public:

    virtual void Tick(float DeltaTime) override;
    virtual void BeginPlay() override;
    virtual void PostInitializeComponents() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

private:

    /* Variables used for const functions to return debug informations */
    float AppliedLift = 0;
    bool bIsFlightWheelsEnabled = false;
    float AOA = 0.0f;

    UPROPERTY(Replicated)
    bool bIsEngineOn = false;

    //UPROPERTY(Replicated)
    //bool bIsFlying = false;

public:

    /** Returns the current jet angle of attack in degrees. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetAngleOfAttack() const;

    /** Returns the lift force currently applied to the jet. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetAppliedLift() const;

    /** Returns true if the jet is currently considered airborne and flying. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool IsJetFlying() const;

    /** Returns true if the flight wheels (landing gear logic) are currently enabled. */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    bool AreFlightWheelsEnabled() const;

    /** Returns the current jet speed in cm/s (UU/s, divide by 100 to get m/s). */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetCurrentSpeed() const;

    /** Returns the forward speed component of the jet in cm/s (UU/s). */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetForwardSpeed() const;

    /* Return a refference to the jet animation instance - should be child of UJetAnimationInstance ! */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    UJetAnimationInstance* GetJetAnimationInstance() const;

    /* Return the animation data inside the anime instance class (used for interpolation as current state). */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|Animation")
    FJetAnimData GetJetCurrentAnimationData() const;

    /* Return altitude above sea level(you must configure the sea level variable). */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    float GetJetAltitudeAboveSea() const;

    /* Return the animation data present inside the jet pawn not the one in the anime instance (used in interpolation as target state). */
    UFUNCTION(BlueprintPure, Category = "Jet Flight Plugin|State")
    FJetAnimData GetJetLocalAnimationData() const;

protected:

    UFUNCTION(BlueprintCallable, Category = "Jet|Movement")
    void EnableFlightWheels(bool bEnable);


    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Jet|State")
    bool bAreWheelsRetracted;


    // ------------------------- DEBUG SECTION (U DONT REALLY NEED IT) ------------------------- //

protected:

    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization")
    bool EnableDebugMode = false;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Optimization")
    FLinearColor DebugColor;

    UFUNCTION(BlueprintCallable, Category = "Debug Tools")
    void PrintError(FString ErrorText);

    // ------------------------------ JET ANIMATION (INTERPOLATION) ------------------------------ //

protected:

    //The rate the turbofan engine will turn at when the jet is on idle mode (idle mean throttle = 0)
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Animation", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float TurbofanIdleRate = 0.2f;

    //The global interpolation Speed for all jet animations using he JetAnimationInstance, Lower = Slower animation.
    //NOTE : 0 Mean no interpolation (bones move without animation).
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Animation", meta = (ClampMin = "0.0", ClampMax = "10.0", UIMin = "0.0", UIMax = "10.0"))
    float AnimationInterpolationSpeed = 2.0f;

    /** Animations main structure - used by anime instance to animate jet */
    UPROPERTY(Replicated, BlueprintReadWrite, Category = "Animation", Transient)
    FJetAnimData JetAnimData;

    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Destruction")
    FTransform CachedPosition;
};