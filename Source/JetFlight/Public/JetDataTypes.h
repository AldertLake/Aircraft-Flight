#pragma once

#include "CoreMinimal.h"
#include "JetDataTypes.generated.h"



UENUM(BlueprintType)
enum class ETorqueControlMethod : uint8
{
    SimpleTorque UMETA(DisplayName = "Simple Torque"),
    AdvancedTorque UMETA(DisplayName = "Advanced Torque"),
};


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
enum class EFlapMode : uint8
{
    //Maximuim Speed & Drag With Lowest Lift (Used For Combat/Cruise/Flight).
    FlapRetracted     UMETA(DisplayName = "Retracted (Flat)"),
    //Incased Lift & High Drag But Lower Stall Speed (Best For TakeOff & Landing).
    FlapExtended UMETA(DisplayName = "Extended (Down)"),
    //Custom Flap Value That Range From 0 To 1 (Not Recommanded & need custom implementation).
    FlapCustom   UMETA(DisplayName = "Custom Flap")
};

USTRUCT(BlueprintType)
struct FJetAnimRates
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Master Controle")
    float EngineRate = 0.0f;

    // --- Flight Control Rates (0.0 to 1.0) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float PitchRate = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float RollRate = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float YawRate = 0.5f;

    // --- Secondary Control Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Secondary Controls")
    float FlapsRate = 0.0f;   

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Secondary Controls")
    float AirbrakeRate = 0.0f;  

    // --- Propulsion Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Propulsion")
    float ThrottleRate = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Propulsion")
    float TurbofanRate = 0.0f; 

    // --- Landing Gear Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float WheelsRetractRate = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float BrakeRate = 0.0f;  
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
struct FFlapSetting {

    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Drag")
    FDragSettings DragProperties;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aerodynamics|Lift")
    float LiftMultiplier = 0.0f;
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
};



USTRUCT(BlueprintType)
struct FCustomFlapSettings
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, DisplayName = "Minimum Level")
    FFlapSetting MinLevel;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, DisplayName = "Maximum Level")
    FFlapSetting MaxLevel;
};


USTRUCT(BlueprintType)
struct FFlapState
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, DisplayName = "Flaps Mode")
    EFlapMode Mode = EFlapMode::FlapRetracted;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, DisplayName = "Custom Level", meta = (ClampMin = "0.0", ClampMax = "1.0", EditCondition = "Mode == EFlapMode::FlapCustom"))
    float Level = 0.0f;
};


struct FJetPhysicsInput {

    float ThrottleInput;
    float PitchInput;
    float RollInput;
    float YawInput;
    float AirBrakeInput;
    float BrakeInput;
};

USTRUCT(BlueprintType)
struct FJetRepState
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly)
    FVector Location = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly)
    FRotator Rotation = FRotator::ZeroRotator;

    UPROPERTY(BlueprintReadOnly)
    FVector LinearVelocity = FVector::ZeroVector;

    UPROPERTY(BlueprintReadOnly)
    FVector AngularVelocity = FVector::ZeroVector;
};

struct FJetErrorState
{
    float LocationError;
    float RotationError;
    float LinearVelocityError;
    float AngularVelocityError;
};


USTRUCT(BlueprintType)
struct FFlightOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly) float AppliedLift = 0.0f;
    UPROPERTY(BlueprintReadOnly) float AOA = 0.0f;
    UPROPERTY(BlueprintReadOnly) float TurnRateDeg = 0.0f;
    UPROPERTY(BlueprintReadOnly) float SlipAngleDeg = 0.0f;
    UPROPERTY(BlueprintReadOnly) float StallAlpha = 0.0f;
    UPROPERTY(BlueprintReadOnly) bool bIsStalling = false;
    UPROPERTY(BlueprintReadOnly) float AppliedGForce = 0.0f;
};




// --- ENUMS ---
UENUM(BlueprintType)
enum class EJetNetSimMode : uint8
{
    /** NIGGA */
    ReplicationDisabled UMETA(DisplayName = "Fully Disabled"),

    /** Server simulates physics, clients follow replicated state (authoritative). */
    ServerAuthoritative UMETA(DisplayName = "Server Authoritative"),

    /** Owning client simulates physics and streams state to server for relay (trust-based). */
    ClientAuthoritative UMETA(DisplayName = "Client Authoritative")
};

UENUM(BlueprintType)
enum class EJetBindingType : uint8
{
    BoneRotation    UMETA(DisplayName = "Bone Rotation"),
    BoneScale       UMETA(DisplayName = "Bone Scale"),
    BoneLocation    UMETA(DisplayName = "Bone Location") // NEW
};

UENUM(BlueprintType)
enum class ETurbofanAxis : uint8
{
    RollAxis	UMETA(DisplayName = "X Axis (Roll)"),
    PitchAxis	UMETA(DisplayName = "Y Axis (Pitch)"),
    YawAxis		UMETA(DisplayName = "Z Axis (Yaw)")
};

USTRUCT(BlueprintType)
struct FJetTurbofanConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Identity")
    FName BoneName;

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    ETurbofanAxis SpinAxis = ETurbofanAxis::RollAxis;

    /* Max speed in Rotations Per Minute (RPM) at full throttle */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    float MaxRPM = 2500.0f;

    /* If true, blends with other nodes/surfaces (vital for tilt-rotors or vectoring nozzles) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};

// --- MAIN STRUCT (CLEANED) ---

USTRUCT(BlueprintType)
struct FJetSurfaceConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    FName BoneName;

    // --- SELECTOR ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    EJetBindingType TargetType = EJetBindingType::BoneRotation;

    // --- ROTATION SETTINGS (Interpolates Rotators) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneRotation", EditConditionHides))
    FRotator MinRotation = FRotator::ZeroRotator;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneRotation", EditConditionHides))
    FRotator MaxRotation = FRotator::ZeroRotator;

    // --- SCALE SETTINGS (Interpolates Vectors) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneScale", EditConditionHides))
    FVector MinScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneScale", EditConditionHides))
    FVector MaxScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneLocation", EditConditionHides))
    FVector MinLocation = FVector::ZeroVector;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EJetBindingType::BoneLocation", EditConditionHides))
    FVector MaxLocation = FVector::ZeroVector;

    // --- LOGIC CONTROL ---
    // If True: Adds this rotation to any existing rotation on the bone (Perfect for Elevons).
    // If False: Overwrites any previous rotation (Last one wins).
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};


UENUM(BlueprintType)
enum class EJetAnimResponseMode : uint8
{
    Smooth    UMETA(DisplayName = "Smooth Response"),
    Instant   UMETA(DisplayName = "Instant Response")
};


USTRUCT(BlueprintType)
struct FJetAnimResponseConfig
{
    GENERATED_BODY()

    // Which interpolation style to use for this surface group.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Mode"))
    EJetAnimResponseMode ResponseMode = EJetAnimResponseMode::Smooth;

    // How fast the surface responds. Higher = faster interpolation.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Speed", ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ResponseSpeed = 1.0f;
};

