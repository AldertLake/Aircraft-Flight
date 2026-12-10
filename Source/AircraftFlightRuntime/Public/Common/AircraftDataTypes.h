// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "AircraftDataTypes.generated.h"


// =============================================================================
//  PID CONTROLLER
// =============================================================================

USTRUCT(BlueprintType)
struct FFlightPIDController
{
    GENERATED_BODY()

    /** Proportional gain */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float Kp = 1.0f;

    /** Integral gain */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float Ki = 0.0f;

    /** Derivative gain */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float Kd = 0.0f;

    /** Minimum allowed control output */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float MinOutput = -1.0f;

    /** Maximum allowed control output */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float MaxOutput = 1.0f;

    /** Anti-windup limit for accumulated integral error */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float IntegralClamp = 1.0f;

    /** Accumulated error for integral calculation */
    UPROPERTY(Transient)
    float IntegralAccumulator = 0.0f;

    /** Previous error for derivative calculation */
    UPROPERTY(Transient)
    float PreviousError = 0.0f;

    /** Tracks if previous error has been initialized */
    UPROPERTY(Transient)
    bool bHasPreviousError = false;

    FFlightPIDController() = default;

    FFlightPIDController(float InKp, float InKi, float InKd, float InMinOut = -1.0f, float InMaxOut = 1.0f, float InIntClamp = 1.0f)
        : Kp(InKp), Ki(InKi), Kd(InKd), MinOutput(InMinOut), MaxOutput(InMaxOut), IntegralClamp(InIntClamp)
    {
    }

    void Reset()
    {
        IntegralAccumulator = 0.0f;
        PreviousError = 0.0f;
        bHasPreviousError = false;
    }

    float Update(float Error, float DeltaTime)
    {
        if (DeltaTime <= 0.0f)
        {
            return FMath::Clamp(Error * Kp, MinOutput, MaxOutput);
        }

        // 1. Proportional term
        const float P = Kp * Error;

        // 2. Derivative term (rate of change of error)
        float D = 0.0f;
        if (bHasPreviousError)
        {
            const float ErrorRate = (Error - PreviousError) / DeltaTime;
            D = Kd * ErrorRate;
        }
        else
        {
            bHasPreviousError = true;
        }
        PreviousError = Error;

        // 3. Integral term with conditional anti-windup clamping
        const float TentativeOutput = P + (Ki * IntegralAccumulator) + D;
        const bool bSaturatedHigh = (TentativeOutput >= MaxOutput && Error > 0.0f);
        const bool bSaturatedLow = (TentativeOutput <= MinOutput && Error < 0.0f);

        if (!bSaturatedHigh && !bSaturatedLow)
        {
            IntegralAccumulator += Error * DeltaTime;
            if (IntegralClamp > 0.0f)
            {
                IntegralAccumulator = FMath::Clamp(IntegralAccumulator, -IntegralClamp, IntegralClamp);
            }
        }
        const float I = Ki * IntegralAccumulator;

        // 4. Clamped output
        return FMath::Clamp(P + I + D, MinOutput, MaxOutput);
    }

    /**
     * Specialized PID update for angular errors (radians).
     * Uses shortest angular delta between frames to eliminate derivative kick across the +/- PI boundary.
     */
    float UpdateAngle(float AngleError, float DeltaTime)
    {
        const float NormalizedAngleError = FMath::FindDeltaAngleRadians(0.0f, AngleError);

        if (DeltaTime <= 0.0f)
        {
            return FMath::Clamp(NormalizedAngleError * Kp, MinOutput, MaxOutput);
        }

        // 1. Proportional term
        const float P = Kp * NormalizedAngleError;

        // 2. Derivative term using shortest angular difference across +/- PI wrap
        float D = 0.0f;
        if (bHasPreviousError)
        {
            const float AngularDelta = FMath::FindDeltaAngleRadians(PreviousError, NormalizedAngleError);
            const float AngleRate = AngularDelta / DeltaTime;
            D = Kd * AngleRate;
        }
        else
        {
            bHasPreviousError = true;
        }
        PreviousError = NormalizedAngleError;

        // 3. Integral term with conditional anti-windup clamping
        const float TentativeOutput = P + (Ki * IntegralAccumulator) + D;
        const bool bSaturatedHigh = (TentativeOutput >= MaxOutput && NormalizedAngleError > 0.0f);
        const bool bSaturatedLow = (TentativeOutput <= MinOutput && NormalizedAngleError < 0.0f);

        if (!bSaturatedHigh && !bSaturatedLow)
        {
            IntegralAccumulator += NormalizedAngleError * DeltaTime;
            if (IntegralClamp > 0.0f)
            {
                IntegralAccumulator = FMath::Clamp(IntegralAccumulator, -IntegralClamp, IntegralClamp);
            }
        }
        const float I = Ki * IntegralAccumulator;

        // 4. Clamped output
        return FMath::Clamp(P + I + D, MinOutput, MaxOutput);
    }

    float UpdateWithDerivative(float Error, float Derivative, float DeltaTime)
    {
        if (DeltaTime <= 0.0f)
        {
            return FMath::Clamp(Error * Kp, MinOutput, MaxOutput);
        }

        const float P = Kp * Error;
        const float D = Kd * Derivative;

        const float TentativeOutput = P + (Ki * IntegralAccumulator) + D;
        const bool bSaturatedHigh = (TentativeOutput >= MaxOutput && Error > 0.0f);
        const bool bSaturatedLow = (TentativeOutput <= MinOutput && Error < 0.0f);

        if (!bSaturatedHigh && !bSaturatedLow)
        {
            IntegralAccumulator += Error * DeltaTime;
            if (IntegralClamp > 0.0f)
            {
                IntegralAccumulator = FMath::Clamp(IntegralAccumulator, -IntegralClamp, IntegralClamp);
            }
        }
        const float I = Ki * IntegralAccumulator;

        PreviousError = Error;
        bHasPreviousError = true;

        return FMath::Clamp(P + I + D, MinOutput, MaxOutput);
    }
};


USTRUCT(BlueprintType)
struct FAircraftPhysicsProperties
{
    GENERATED_BODY()

    /** Overall mass of the aircraft in kg. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Aircraft Mass (kg)"))
    float AircraftMass = 1500.0f;

    /** If true, overrides the automatically calculated center of mass with the CenterOfMass vector. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Override Center of Mass", InlineEditConditionToggle))
    bool bOverrideCOM = false;

    /** Custom center of mass location relative to the root component. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Center of Mass Offset", EditCondition = "bOverrideCOM"))
    FVector CenterOfMass = FVector::ZeroVector;

    /** Scales the calculated inertia tensor of the aircraft. Values > 1 make rotation more sluggish. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Inertia Tensor Scale"))
    FVector InertiaScale = FVector(1.0f, 1.0f, 1.0f);
};

USTRUCT(BlueprintType)
struct FAircraftAnimRate
{
    GENERATED_BODY()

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

    // --- Landing Gear Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float WheelsRetractRate = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float BrakeRate = 0.0f;  

};


UENUM(BlueprintType)
enum class EAircraftBindingType : uint8
{   
    BoneRotation    UMETA(DisplayName = "Bone Rotation"),
    BoneScale       UMETA(DisplayName = "Bone Scale"),
    BoneLocation    UMETA(DisplayName = "Bone Location") 
};

UENUM(BlueprintType)
enum class ETurbofanAxis : uint8
{
    RollAxis	UMETA(DisplayName = "X Axis (Roll)"),
    PitchAxis	UMETA(DisplayName = "Y Axis (Pitch)"),
    YawAxis		UMETA(DisplayName = "Z Axis (Yaw)")
};

USTRUCT(BlueprintType)
struct FAircraftFanConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Identity")
    FName BoneName;

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    ETurbofanAxis SpinAxis = ETurbofanAxis::RollAxis;

    /* Fan RPM at 100% N1. Propeller bindings use measured propeller RPM directly. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    float MaxRPM = 2500.0f;

    /* If true, blends with other nodes/surfaces (vital for tilt-rotors or vectoring nozzles) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};

// --- MAIN STRUCT (CLEANED) ---

USTRUCT(BlueprintType)
struct FAircraftSurfaceConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    FName BoneName;

    // --- SELECTOR ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    EAircraftBindingType TargetType = EAircraftBindingType::BoneRotation;

    // --- ROTATION SETTINGS (Interpolates Rotators) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneRotation", EditConditionHides))
    FRotator MinRotation = FRotator::ZeroRotator;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneRotation", EditConditionHides))
    FRotator MaxRotation = FRotator::ZeroRotator;

    // --- SCALE SETTINGS (Interpolates Vectors) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneScale", EditConditionHides))
    FVector MinScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneScale", EditConditionHides))
    FVector MaxScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneLocation", EditConditionHides))
    FVector MinLocation = FVector::ZeroVector;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneLocation", EditConditionHides))
    FVector MaxLocation = FVector::ZeroVector;

    // --- LOGIC CONTROL ---
    // If True: Adds this rotation to any existing rotation on the bone (Perfect for Elevons).
    // If False: Overwrites any previous rotation (Last one wins).
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};


UENUM(BlueprintType)
enum class EAircraftAnimResponseMode : uint8
{
    Smooth        UMETA(DisplayName = "Smooth Response"),
    FastResponse  UMETA(DisplayName = "Fast Response"),
    Instant       UMETA(DisplayName = "Instant Response")
};


USTRUCT(BlueprintType)
struct FAircraftAnimResponseConfig
{
    GENERATED_BODY()

    // Which interpolation style to use for this surface group.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Mode"))
    EAircraftAnimResponseMode ResponseMode = EAircraftAnimResponseMode::Smooth;

    // How fast the surface responds. Higher = faster interpolation.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Speed", EditCondition = "ResponseMode != EAircraftAnimResponseMode::Instant", ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ResponseSpeed = 1.0f;
};


