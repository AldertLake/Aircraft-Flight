#pragma once

#include "CoreMinimal.h"
#include "JetDataTypes.generated.h"

UENUM(BlueprintType)
enum class ERotInterpMethode : uint8
{
    Speed     UMETA(DisplayName = "Speed"),
    Altitude UMETA(DisplayName = "Altitude"),
    Throttle UMETA(DisplayName = "Throttle"),
    SpeedThrottle UMETA(DisplayName = "Speed & Throttle"),
    AltitudeThrottle UMETA(DisplayName = "Altitude & Throttle"),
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
struct FThrottleRange {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float MinThrottle = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag", meta = (ClampMin = "0.0", ClampMax = "1.0", UIMin = "0.0", UIMax = "1.0"))
    float MaxThrottle = 1.0f;
};

USTRUCT(BlueprintType)
struct FAltitudeRange {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MinAltitude = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    float MaxAltitude =0.0f;
};

UENUM(BlueprintType)
enum class EPhysRepMode : uint8
{
    //Simulate physics only on the server (clients get result at the end).
    Server     UMETA(DisplayName = "Server Only (Recommanded)"),
    //Simulate physics on both clients & server.
    Local UMETA(DisplayName = "Local Client")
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
//For structs & enums used in both C++ and Blueprints

// STRUCT TO STORE TORQUE INFORMATIONS
struct FTorqueSettings {
    FQuat R;
    FVector I;
    FVector CurrentAngularVel;
    float Pitch;
    float Roll;
    float Yaw;
    float DF;
    float PitchInt;
    float RollInt;
    float YawInt;;
    float MaxPitchRate;
    float MaxRollRate;
    float MaxYawRate;
    float RateResponse;
    float MaxAngularAccel;
    ETorqueControlMethod TorqueControlMethod;
};


/*

    FQuat R,
    Chaos::FVec3 I,
    Chaos::FVec3 CurrentAngularVel,
    float Pitch,
    float Roll,
    float Yaw,
    float DF,
    float PitchInt,
    float RollInt,
    float YawInt,
    float MaxPitchRate,
    float MaxRollRate,
    float MaxYawRate,
    float RateResponse,
    float MaxAngularAccel,
    ETorqueControlMethod TorqueControlMethod
    */