#pragma once

#include "CoreMinimal.h"
#include "WheeledVehiclePawn.h"
#include "JetMovementCore.generated.h"

UENUM(BlueprintType)
enum class ERotInterpMethode : uint8
{
    Speed     UMETA(DisplayName = "Speed"),
    Altitude UMETA(DisplayName = "Altitude"),
    Thrust UMETA(DisplayName = "Thrust"),
    SpeedThrust UMETA(DisplayName = "Speed & Thrust"),
    AltitudeThrust UMETA(DisplayName = "Altitude & Thrust"),
    SpeedAltitude UMETA(DisplayName = "Speed & Altitude")
};

USTRUCT(BlueprintType)
struct FRotationDirectionsList {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    bool AffectRoll = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    bool AffectPitch = true;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    bool AffectYaw = true;
};

USTRUCT(BlueprintType)
struct FSpeedRange {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MinSpeed = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MaxSpeed = 150.0f;
};

USTRUCT(BlueprintType)
struct FAltitudeRange {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag", DisplayName = "Z Axis Starting Value")
    float ZAxisStartingValue = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MinAltitude = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MaxAltitude =0.0f;
};

UENUM(BlueprintType)
enum class EPhysRepMode : uint8
{
    Server     UMETA(DisplayName = "Server Only (Recommanded)"),
    Local UMETA(DisplayName = "Local Clients")
};

UENUM(BlueprintType)
enum class ECameraMode : uint8
{
    FirstPerson     UMETA(DisplayName = "First Person"),
    ThirdPerson UMETA(DisplayName = "Third Person")
};

UENUM(BlueprintType)
enum class EFlapMode : uint8
{
    //Maximuim Speed & Drag With Lowest Lift (Used For Combat/Cruise/Flight).
    FlapRetracted     UMETA(DisplayName = "Retracted (Flat)"),
    //Incased Lift & Hight Drag But Lower Stall Speed (Best For TakeOff & Landing).
    FlapExtended UMETA(DisplayName = "Extended (Down)"),
    //Custom Flap Value That Range From 0 To 1 (Not Recommanded & need custom implementation).
    FlapCustom   UMETA(DisplayName = "Custom Flap")
};

USTRUCT(BlueprintType)
struct FJetAnimData
{
    GENERATED_BODY()

    // --- Primary Flight Surfaces ---

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float Throttle = 0.0f; // for turbojets engines.

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float Turbofan = 0.0f; //for normal jets (rotators).

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float RudderAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float CanardWingLAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float CanardWingRAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float StabilizerLAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float StabilizerRAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float AileronLAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float AileronRAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float Airbrake = 0.0f;

    // --- Mechanisms / Body ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float WingsFoldAngle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float CanopyOpen = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float Refill = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float HookAngle = 0.0f;

    // --- Landing Gear ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float FrontWheelRetract = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float FlapRotation = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float RearWheelLRetract = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float RearWheelRRetract = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float FrontWheelSpeed = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float BackWheelSpeed = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Jet Animation")
    float WheelSteering = 0.0f;
};

USTRUCT(BlueprintType)
struct FDragSettings {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MinDragCoefficient = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MaxDragCoefficient = 0.0f;
};

USTRUCT(BlueprintType)
struct FLiftSettings {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Lift")
    float LiftMultiplier = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Lift")
    UCurveFloat* LiftCurve;
};


USTRUCT(BlueprintType)
struct FFlapSetting {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    FDragSettings DragProperties;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Lift")
    FLiftSettings LiftProperties;
};



USTRUCT(BlueprintType)
struct FFlapsEffects {

    GENERATED_BODY()

    //The default flaps state.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flaps Multiplier")
    FFlapSetting RetractedFlaps;

    //The flaps are extanded.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flaps Multiplier")
    FFlapSetting ExtandedFlaps;

    //Multiplier for custom flaps settings - highly unrecommanded ! (leave 0)
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flaps Multiplier")
    FFlapSetting Custom;
};









class UJetAnimationInstance;
class UChaosWheeledVehicleMovementComponent;
class UChaosVehicleWheel;

UCLASS()
class JETFLIGHT_API AJetMovementCore : public AWheeledVehiclePawn
{
    GENERATED_BODY()


public:

    AJetMovementCore();

    UPROPERTY(Replicated, BlueprintReadWrite, Category = "Jet Animation", Transient)
    FJetAnimData JetAnimData;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Jet State")
    bool bIsFlying = false;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Jet State")
    bool bIsEngineOn = false;



protected:

    //--------- FLAPS SETTINGS ---------\\

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Flight Controls|Flaps Properties")
    EFlapMode FlapMode = EFlapMode::FlapRetracted;

    UPROPERTY(Replicated, EditAnywhere, BlueprintReadWrite, Category = "Flight Controls|Flaps Properties", meta = (EditCondition = "FlapMode==EFlapMode::FlapCustom", ClampMin = "0.25", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float CustomFlap = 0.0f;


    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Flight Controls")
    FFlapsEffects FlapsEffectsOnJet;


    //--------- CAMERA SETTINGS ---------\\

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    ECameraMode CameraMode = ECameraMode::ThirdPerson;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    bool bSupportFirstPerson = true;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Camera Properties")
    bool bSupportThirdPerson = true;

    //rotation bs
    UPROPERTY(EditAnywhere, Category = "Torque")
    float PitchTorque = 3.0f;

    UPROPERTY(EditAnywhere, Category = "Torque")
    float RollTorque = 2.0f;

    UPROPERTY(EditAnywhere, Category = "Torque")
    float YawTorque = 0.3f;

    UPROPERTY(EditAnywhere, Category = "Torque")
    float RotationDamping = 0.1f; //0.02 defaul but agile




















































    //---------  JET COMPONENETS ---------\\

protected:

    TObjectPtr<UChaosWheeledVehicleMovementComponent> ChaosRef;
    TArray<TSubclassOf<UChaosVehicleWheel>> DefaultWheelClasses;
    USkeletalMeshComponent* JetMesh = GetMesh();

    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Componenets")
    TWeakObjectPtr<UJetAnimationInstance> JetAnimationInstance;

    float hello;



    //--------- FLIGHT CONTROL ---------\\

protected:

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Flight Controls")
    FName JetBodyBone;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Flight Controls")
    float Throttle = 0.0f;

    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Flight Controls")
    float ThrustPower = 800.0f;

    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Flight Controls")
    float AirBrake = 0.0f;

    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Flight Controls")
    float AOA = 0.0f;
    

    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Flight Controls")
    UCurveFloat* ThrottleCurve;



    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Flight Controls")
    float MaxLiftAcceleration = 3000.0f;

public:

    virtual void Tick(float DeltaTime) override;
    virtual void BeginPlay() override;
    virtual void PostInitializeComponents() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

private:

    float CalculateThrustForce(float Acceleration);
    void ApplyThrustForce(float ThrottleInput);
    float GetAngleOfAttack();
    float CalculateLiftForce(UCurveFloat* Curve);
    void ApplyLiftForce();
    void ApplyDragForce();
    void ApplyJetPhysics();

    //Set In Runtime
    float MaxLiftForce = 5.0f;

    //In cm/s - divide 100 to get m/s nigga
    UPROPERTY(Replicated)
    float Speed = 0.0f;

    //For debuging
    UPROPERTY(Replicated)
    float AppliedLift = 0;

    bool bIsFlightWheelsEnabled;

    



    //--------- DEBUG BULLSHIT ---------\\

protected:

    //Verify if the jet is currenly flying or not (touching land or not).
//Require Simulate Physics To Work.
//Will always return false if jet is not powered On !


    UPROPERTY(BlueprintReadOnly, EditAnywhere, Category = "Optimization")
    bool EnableDebugMode = false;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Optimization")
    FLinearColor DebugColor;


    UFUNCTION(BlueprintPure, Category = "Jet State")
    bool IsJetFlying() const;

    UFUNCTION(BlueprintPure, Category = "Jet State")
    bool AreFlightWheelsEnabled() const;

    //Return Jet Speed In cm/s
    UFUNCTION(BlueprintPure, Category = "IDK", DisplayName = "Get Jet Current Speed")
    float GetJetCurrentSpeed() const;

    //Return forward speed in cm/s
    UFUNCTION(BlueprintPure, Category = "IDK", DisplayName = "Get Jet Forward Speed")
    float GetJetForwardSpeed() const;

    UFUNCTION(BlueprintPure, Category = "IDK")
    float GetAppliedLift() const;

    UFUNCTION(BlueprintCallable, Category = "Debug Tools")
    void PrintError(FString ErrorText);

    //to do later this shit...
protected:

    UFUNCTION(BlueprintCallable, Category = "Jet|Movement")
    void EnableFlightWheels(bool bEnable);


    UPROPERTY(Replicated, BlueprintReadWrite, EditAnywhere, Category = "Jet|State")
    bool bAreWheelsRetracted;













    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "NIGGER", meta = (ClampMin = "0.0", ClampMax = "10.0", UIMin = "0.0", UIMax = "10.0"))
    float ThrottleInterpolationSpeed = 2.0f;









    //-------------------------- JET ANIMATIONS (Interpolation) --------------------------\\

    //The rate the turbofan engine will turn at when the jet is on idle mode (idle mean throttle = 0)
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Animation", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float TurbofanIdleRate = 0.2f;

    //The global interpolation Speed for all jet animations using he JetAnimationInstance, Lower = Slower animation.
    //NOTE : 0 Mean no interpolation (bones move without animation).
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Animation", meta = (ClampMin = "0.0", ClampMax = "10.0", UIMin = "0.0", UIMax = "10.0"))
    float AnimationInterpolationSpeed = 2.0f;


    //-------------------------- ROTATION FACTOR --------------------------\\

    //Rotation factor is used to control the roation intensity of your jet, you have a specific rotation intensity selected but it make no sense
    //for the jet to always rotate at this rate, this is why you can make a factor like speed, throttle & altitude to control this intensity.
    //meaning your selected rotation rate is considered the "maximuim" rate, minimuim is 0 (jet will not rotate).
    UPROPERTY(BlueprintReadWrite, EditAnywhere, Category = "Mesh|Flight Controls|Rotation Factor")
    bool bRotationFactorEnabled = true;

    //The rotations affected by the rotationf actor.
    //Recommanded to select all rotations.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Controls|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    FRotationDirectionsList AffectedRotations;
    
    //The methode on wich the jet rotation intensity will depend.
    //Speed require you to set maximuim & minuim speed.
    //Throttle mean the more throttle is added, the more the jet rotation intensity is hight (0.0 = No Rotation).
    //Altitude is calculated Using The Distance From Z Axis.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Controls|Rotation Factor", meta = (EditCondition = "bRotationFactorEnabled"))
    ERotInterpMethode RotationFactor = ERotInterpMethode::Thrust;

    //Speed range that will be used to change the rotation intensity.
    //At min the jet will use the nul rotation intensity on selected Axis but at max it will use full rotation intensity.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Controls|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Speed  || RotationFactor == ERotInterpMethode::SpeedAltitude  || RotationFactor == ERotInterpMethode::SpeedThrust) && bRotationFactorEnabled", EditConditionHides))
    FSpeedRange JetSpeedRange;

    //The altitude range will be used to change rotation intensity.
    //At min altitude the jet will not rotate & at max altitude the jet will rotate at full intensity.
    //Note that the Starting Z axis value is the origin from where the logic will start counting altitudein centimeters.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Controls|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::Altitude || RotationFactor == ERotInterpMethode::AltitudeThrust || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides))
    FAltitudeRange JetAltitudeRange;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Controls|Rotation Factor", meta = (EditCondition = "(RotationFactor == ERotInterpMethode::SpeedThrust || RotationFactor == ERotInterpMethode::SpeedAltitude) && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "10.0", UIMin = "0.0", UIMax = "10.0"))
    float SpeedWeight = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Mesh|Flight Controls|Rotation Factor", meta = (EditCondition = "RotationFactor == ERotInterpMethode::AltitudeThrust && bRotationFactorEnabled", EditConditionHides, ClampMin = "0.0", ClampMax = "10.0", UIMin = "0.0", UIMax = "10.0"))
    float AltitudeWeight = 0.5f;


    //-------------------------- REPLICATION (EXPERIMENTAL) --------------------------\\

protected:

    //Should Simulation be executed on the server only or in both server & client.
    //Server Is Best Option but may introduce lag or jiter in clients screen.
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Replication", meta = (EditCondition = "bReplicates"))
    EPhysRepMode SimulatePhysicsIn = EPhysRepMode::Server;

    //Physics calculation & force are applied by server like you selected but the pawn will sill simulate basic physics required
    //for tasks like verifying if pawn is flying or not.
    //Highly Recommanded !
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Replication", meta = (EditCondition = "SimulatePhysicsIn == EPhysRepMode::Server && bReplicates", EditConditionHides))
    bool bKeepSimulationEnabled = false;
};


/*
GUIDE OF CATEGORIES LOOOL

Mesh|Flight Controls|Rotation Factor
Mesh|Flight Physics|










*/