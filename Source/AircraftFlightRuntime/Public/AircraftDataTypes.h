#pragma once

#include "CoreMinimal.h"
#include "Curves/CurveFloat.h"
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

/** Authoritative rigid-body physics output snapshot directly from the Chaos solver particle. */
USTRUCT(BlueprintType)
struct FAircraftPhysicsOutput
{
    GENERATED_BODY()

    /** Authoritative mass of the Chaos rigid particle currently simulated by the physics solver, in kg. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft Physics Output", meta = (DisplayName = "Particle Mass (kg)"))
    float ParticleMassKg = 0.0f;

    /** Authoritative center of mass of the Chaos rigid particle in local chassis space. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft Physics Output", meta = (DisplayName = "Particle Center of Mass"))
    FVector ParticleCenterOfMass = FVector::ZeroVector;

    /** Authoritative diagonal inertia tensor (Ixx, Iyy, Izz) of the Chaos rigid particle, in kg*m^2. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft Physics Output", meta = (DisplayName = "Particle Moment of Inertia"))
    FVector ParticleMomentOfInertia = FVector::ZeroVector;

    /** Effective gravity acceleration magnitude currently applied to the aircraft, in m/s^2. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft Physics Output", meta = (DisplayName = "Effective Gravity (m/s^2)"))
    float EffectiveGravityMagnitude = 9.80665f;

    /** Total downward gravity load acting on the aircraft (Mass * Gravity), in Newtons. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft Physics Output", meta = (DisplayName = "Total Gravity Load (N)"))
    float TotalGravityLoadN = 0.0f;
};

// =============================================================================
//  FLIGHT CONFIG
//
//  All aircraft-specific data. Stored in SI units throughout.
//  The physics tick converts to Chaos (cm) units internally — never pre-convert.
//
//  AERODYNAMIC REFERENCE LENGTHS:
//    Pitching moment   → Mean Aerodynamic Chord  (MeanAerodynamicChord_m)
//    Rolling  moment   → Wingspan                (Wingspan_m)
//    Yawing   moment   → Wingspan                (Wingspan_m)
//
//  THREAD SAFETY:
//    UCurveFloat* fields are GAME THREAD ONLY.
//    Call BakeCurves() once on the game thread before first tick.
//    Physics tick reads only from BakedCurves (plain float arrays).
//
//  REQUIRED COMPONENT SETUP (BeginPlay / OnComponentCreated):
//    MeshComp->SetEnableGravity(false);      // We own gravity
//    MeshComp->SetLinearDamping(0.0f);       // We own drag
//    MeshComp->SetAngularDamping(0.0f);      // We own angular damping
//    BodyInstance->CustomSleepThresholdMultiplier = 0.0f;  // Never sleep
// =============================================================================



// =============================================================================
//  FFlightControlInput
//
//  Everything the pilot actively controls each frame.
//  Drive these from your InputAction bindings in the pawn subclass.
//
//  Sign convention (standard aviation):
//    Pitch: +1 = nose up    (pull stick back)
//    Roll:  +1 = right wing down  (stick right)
//    Yaw:   +1 = nose right       (right rudder)
//
//  HOW TO GET THE JET MOVING (minimum required each tick):
//    PlayerInput.bEngineToggleInput = true;   // turn engine ON
//    PlayerInput.ThrottleInput      = 1.f;    // full throttle
//    — wait ~1.7 s for spool (ThrottleSpoolRate = 0.6/s default) —
//    — jet accelerates; at ~75 m/s pull back: PitchInput = -0.7 —
//    — jet rotates nose-up and lifts off —
// =============================================================================

/** Physics-thread filtering applied to raw pilot ground-control commands. */
USTRUCT(BlueprintType)
struct FGearControlSettings
{
    GENERATED_BODY()

    /** Maximum normalized steering-command increase per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float SteeringRiseRate = 2.5f;

    /** Maximum normalized steering-command decrease per second, including returning through center. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float SteeringFallRate = 5.0f;

    /** Signed response exponent applied after steering rate limiting. 1 is linear; 2 matches Chaos Vehicles steering. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.01", UIMin = "0.01"))
    float SteeringResponseExponent = 2.0f;

    /** Maximum hydraulic wheel-brake pressure increase per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float WheelBrakeApplicationRate = 6.0f;

    /** Maximum hydraulic wheel-brake pressure decrease per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float WheelBrakeReleaseRate = 10.0f;
};

/** Raw pilot wheel-brake and nosewheel steering commands. */
USTRUCT(BlueprintType)
struct FAicraftGearInput
{
    GENERATED_BODY()

    /** Ground steering request [-1, 1]. Positive = steer right. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float SteeringInput = 0.f;

    /** Raw left toe-brake request [0, 1]. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float LeftWheelBrakeInput = 0.f;

    /** Raw right toe-brake request [0, 1]. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float RightWheelBrakeInput = 0.f;

    /** Latched parking-brake switch state. It requests full pressure on both brake sides. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    bool bParkingBrakeEngaged = false;
};

USTRUCT(BlueprintType)
struct FFlightControlInput
{
    GENERATED_BODY()

    // Engine master switch, Without it no flight force is applied.
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bEngineToggleInput = false;

    // Enable Or Disabled Afterburner.
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bAfterburnerInput = false;

    // Engine throttle [0, 1].
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float ThrottleInput = 0.f;

    // Pitch axis [-1, 1]. +1 = nose up.
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float PitchInput = 0.f;

    // Roll axis [-1, 1]. +1 = right wing down. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float RollInput = 0.f;

    // Yaw axis [-1, 1]. +1 = nose right. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float YawInput = 0.f;

     // Flap deployment [0, 1]. 0 = retracted, 1 = fully extended.
     // Increases CL and CD, creates nose-down pitch moment, lowers stall AoA.
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float FlapInput = 0.f;

    // Speed brake in the Air. 
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float AirBrakeInput = 0.f;

    // Gear retraction lever.
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bGearRetractionInput = false;

    // Wheel braking and nosewheel steering commands. */
    UPROPERTY(BlueprintReadWrite, Category = "Landing Gear")
    FAicraftGearInput GearInput;

};

// =============================================================================
//  FFlightOutput
//
//  Everything the physics simulation computes for the game thread.
//  Written each substep by FAircraftPhysicsAsync, read via ReceiveDataFromPhysicsThread().
//  Use for: HUD, avionics, audio, VFX, damage, mission logic, AI.
// =============================================================================
 
USTRUCT(BlueprintType)
struct FFlightAeroOutput
{
    GENERATED_BODY()

    /** True from JetFlight wheel contact, or supporting chassis/custom contact when its gear is disabled. */
    UPROPERTY(BlueprintReadOnly, Category = "State", meta = (DisplayName = "Has Ground Contact"))
    bool bHasGroundContact = false;

    /** Aircraft body yaw rate in degrees per second. */
    UPROPERTY(BlueprintReadOnly, Category = "Ground Control", meta = (DisplayName = "Body Yaw Rate (deg/s)"))
    float BodyYawRateDegreesPerSecond = 0.f;

    /** Current multiplier on the flight controller's yaw-rate damping term. */
    UPROPERTY(BlueprintReadOnly, Category = "Ground Control", meta = (DisplayName = "Ground Yaw Damper Scale"))
    float GroundYawDamperScale = 1.f;

    // ── Speed & atmosphere ────────────────────────────────────────────────────

    /** Spooled throttle [0, 1]. Lags toward ThrottleInput at ThrottleSpoolRate. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Current Throttle"))
    float CurrentThrottle = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Airspeed (m/s)"))
    float Airspeed_ms = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Mach"))
    float CurrentMach = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Dynamic Pressure"))
    float DynPressure = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Air Density"))
    float AirDensity = 0.f;

    /** Angle of attack (°). +ve = nose above velocity vector. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Angle of Attack (deg)"))
    float AoA_Degrees = 0.f;

    /** Sideslip angle β (°). +ve = nose-right slip. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Sideslip Angle (deg)"))
    float SideslipAngle_Degrees = 0.f;

    /** Altitude above WorldSeaLevelZ_cm (m). Negative = below sea level. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Altitude (m)"))
    float Altitude_m = 0.f;

    // ── G-force ───────────────────────────────────────────────────────────────

    /** Axial g (body +Z, spine). +1g level, +9g hard pull, -1g inverted. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Axial G"))
    float GForce_Axial = 1.f;

    /** Lateral g (body +Y, right wing). Non-zero in uncoordinated turns. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Lateral G"))
    float GForce_Lateral = 0.f;

    /** Longitudinal g (body +X, nose). +ve = accelerating, -ve = braking. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Longitudinal G"))
    float GForce_Longitudinal = 0.f;

    /** Vector magnitude of all three g components. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Total G"))
    float GForce_Total = 1.f;

    // ── Stall ─────────────────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Stall", meta = (DisplayName = "Is Stalled"))
    bool bIsStalled = false;

    /** Smoothed [0, 1]. Drive: buffet audio, cockpit shake, stall warning VFX. */
    UPROPERTY(BlueprintReadOnly, Category = "Stall", meta = (DisplayName = "Stall Intensity"))
    float StallIntensity = 0.f;

};
 




USTRUCT(BlueprintType)
struct FAircraftAnimRate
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
    float RotaryFanRate = -1.0f; 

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

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Fan Setup", meta = (DisplayName = "Min RPM (Idle)"))
    float MinRPM = 300.0f;

    /* Max speed in Rotations Per Minute (RPM) at full throttle */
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


