// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

//
//  AircraftGearSystem.h
//
//  Public landing gear authoring, gameplay telemetry, and animation results.
//  Solver declarations and transient physics state live in Private/.
//
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Curves/CurveFloat.h"
#include "AircraftGearSystem.generated.h"

// =============================================================================
//  ENUMS
// =============================================================================

UENUM(BlueprintType)
enum class EGearSweepShape : uint8
{
    /** Uses a thin line to find the ground. Faster, but more likely to miss edges, gaps, and uneven runway details. */
    Raycast     UMETA(DisplayName = "Raycast"),
    /** Sweeps the wheel radius through the ground. More stable over seams and edges; recommended for aircraft. */
    Spherecast  UMETA(DisplayName = "Spherecast"),
};

UENUM(BlueprintType)
enum class EGearSweepType : uint8
{
    /** Uses the ground object's simple collision. This is faster and is the normal choice for runways and terrain. */
    SimpleSweep     UMETA(DisplayName = "Simple"),
    /** Uses the visible triangle mesh for contact. Choose this only when the ground has no suitable simple collision. */
    ComplexSweep    UMETA(DisplayName = "Complex"),
};

/** Selects which aircraft toe-brake circuit commands a brake-enabled wheel. */
UENUM(BlueprintType)
enum class EGearBrakeSide : uint8
{
    Both = 0    UMETA(DisplayName = "All Channels / Both"),
    Left = 1    UMETA(DisplayName = "Left Channel"),
    Right = 2   UMETA(DisplayName = "Right Channel"),
};

FORCEINLINE float ResolveGearBrakePressure(EGearBrakeSide Side, float LeftPressure, float RightPressure)
{
    const float Left = FMath::Clamp(FMath::IsFinite(LeftPressure) ? LeftPressure : 0.0f, 0.0f, 1.0f);
    const float Right = FMath::Clamp(FMath::IsFinite(RightPressure) ? RightPressure : 0.0f, 0.0f, 1.0f);
    switch (Side)
    {
    case EGearBrakeSide::Left:
        return Left;
    case EGearBrakeSide::Right:
        return Right;
    case EGearBrakeSide::Both:
    default:
        return FMath::Max(Left, Right);
    }
}

/** Method used to simulate suspension physics. */
UENUM(BlueprintType)
enum class EAircraftSuspensionMode : uint8
{
    /** Native Chaos suspension constraint. Most stable and recommended for all aircraft. */
    NativeChaosConstraint UMETA(DisplayName = "Native Chaos Constraint (Recommended)"),

    /** Force-only suspension. Less stable on heavy impacts, used for diagnostic or fallback comparison. */
    DirectForce           UMETA(DisplayName = "Direct Force (Fallback)")
};

// =============================================================================
//  WHEEL CONFIGURATION
//  Flattened from UChaosVehicleWheel into a plain USTRUCT — no UObject needed.
// =============================================================================

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftWheelConfig
{
    GENERATED_BODY()

    // ── Dimensions ──────────────────────────────────────────────────────
    /** Physical wheel radius in cm. A larger radius makes the aircraft stand higher when the wheel position is unchanged, but produces less braking force from the same Brake Torque. Match the visible wheel size. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel", meta = (ClampMin = "1.0", UIMin = "1.0"))
    float WheelRadius = 32.0f;

    // ── Friction ────────────────────────────────────────────────────────
    /** Linear lateral cornering stiffness: this value * 100 N/rad, before unsteered main-wheel taxi scrub compliance and stopping/grip bounds. Used only when LateralSlipGraph is empty. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float CorneringStiffness = 1000.0f;

    /** Multiplies the tire's total braking and turning grip. Increase it for shorter stops and stronger turns; decrease it when the wheels feel unnaturally glued to the runway. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float FrictionForceMultiplier = 2.0f;

    /** Fraction of tire grip retained after the wheel exceeds available grip. 1 keeps full grip while skidding; lower values make a locked or sliding wheel lose more braking and steering control. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float SideSlipModifier = 0.8f;

    /** Wheel-slip percentage required before bIsSlipping becomes true. This changes telemetry and effects only; it does not change braking force or when anti-skid activates. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0"))
    float SlipThreshold = 20.0f;

    /** Side-slip angle in degrees required before bIsSkidding becomes true at contact-plane speeds >=10 cm/s relative to the support. This changes telemetry and effects only; tire resistance remains continuous below that speed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0"))
    float SkidThreshold = 20.0f;

    /** Optional 1D lateral-force magnitude curve. X is acute slip angle in degrees [0,90]; Y is multiplied by 100 to produce Newtons (negative values yield zero). Replaces linear cornering stiffness and its main-wheel scrub scaling; stopping and combined-grip bounds still apply. This is not a Pacejka or brush tire model. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction")
    FRuntimeFloatCurve LateralSlipGraph;

    // ── Steering ────────────────────────────────────────────────────────
    /** Maximum wheel steering angle in degrees before speed scaling. Higher values allow tighter low-speed turns, but very large angles create more tire scrub and forward resistance. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering", meta = (ClampMin = "0.0", ClampMax = "90.0", UIMin = "0.0", UIMax = "90.0"))
    float MaxSteeringAngleDegrees = 50.0f;

    /** Enables ground steering for this wheel. Normally enable this only on the nose or tail wheel that should rotate with steering input. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering")
    bool bAffectedBySteering = false;

    /** Controls how much steering remains as speed increases. X is forward speed in cm/s and Y is the allowed fraction from 0 to 1; raise Y for more steering at that speed. An empty curve uses the safe default profile. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering")
    FRuntimeFloatCurve SteeringSpeedCurve;

    /** How quickly the wheel reaches the requested steering angle, in degrees per second. Higher values respond faster; 0 moves instantly with no actuator delay. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering", meta = (ClampMin = "0.0"))
    float SteeringRateDegreesPerSecond = 120.0f;

    // ── Braking ─────────────────────────────────────────────────────────
    /** Maximum braking strength for this wheel in Nm. Increase it when a heavy aircraft takes too long to stop; decrease it if the wheel locks too easily with anti-skid disabled. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float MaxBrakeTorque = 1500.0f;

    /** Allows this wheel to receive toe and parking-brake pressure. Disable it for free-rolling wheels that should never apply brakes. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking")
    bool bAffectedByBrake = true;

    /** Toe-brake circuit used by this wheel. Both uses the greater left/right pressure and is the compatibility default. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking", meta = (EditCondition = "bAffectedByBrake"))
    EGearBrakeSide BrakeSide = EGearBrakeSide::Both;

    /** Aircraft anti-skid protection. It releases this wheel's brake force before combined braking and cornering demand exceeds available tire grip. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking", meta = (EditCondition = "bAffectedByBrake"))
    bool bAntiSkidEnabled = false;

    /** Ground speed in knots below which anti-skid cuts out so the wheel can lock for the final stop and parking. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking", meta = (EditCondition = "bAffectedByBrake && bAntiSkidEnabled", ClampMin = "0.0", UIMin = "0.0"))
    float AntiSkidMinimumSpeedKnots = 10.0f;

    // ── Suspension ──────────────────────────────────────────────────────
    /** Aircraft-local direction in which the wheel extends toward the ground. The normal value is (0,0,-1); changing it tilts both suspension travel and its ground query. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    FVector SuspensionAxis = FVector(0.0f, 0.0f, -1.0f);

    /** Offsets the virtual suspension force point and chassis anti-roll mount in aircraft-local cm. It does not move the wheel or trace. Dynamic support reactions use the same virtual force point, conserving total moment. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    FVector SuspensionForceOffset = FVector::ZeroVector;

    /** Maximum upward wheel travel during landing, in cm. Higher values give the suspension more room before it reaches its hard limit; lower values make it bottom out sooner. This does not make the spring itself stiffer. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float SuspensionMaxRaise = 10.0f;

    /** Maximum downward wheel travel, in cm. Higher values let the wheel reach farther below the aircraft and can make the aircraft settle higher because more spring compression is available at the authored wheel position. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float SuspensionMaxDrop = 10.0f;

    /** Controls how much the suspension compresses under aircraft weight, in N/cm. Higher values mean less idle suspension compression and better support for heavy aircraft. Increase it when the aircraft sits too low or bottoms out; decrease it when the aircraft sits too high or landing impacts feel too sharp. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float SpringRate = 500.0f;
    /** Controls how quickly suspension bouncing settles after landing. Increase it when the aircraft keeps oscillating; decrease it if wheel motion feels harsh, sluggish, or starts chattering. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float SuspensionDampingRatio = 0.5f;

    /** Controls how much tire grip follows moment-to-moment suspension load. 0 keeps grip near the calculated resting load; 1 makes grip fully follow compression and unloading. This does not change vertical spring support. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float WheelLoadRatio = 0.5f;

    /** Extra distance in cm added above the compressed wheel when searching for ground. Increase it if fast landings or terrain seams briefly lose contact; it does not add suspension travel. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float RaycastSafetyMargin = 25.0f;

    /** Chooses how the suspension is simulated. Native Chaos constraint provides physical stability without sinking or jitter; Direct Force applies explicit forces for diagnosis. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    EAircraftSuspensionMode SuspensionMode = EAircraftSuspensionMode::NativeChaosConstraint;

    /** Chooses how the wheel searches for the ground. Spherecast is more reliable over runway seams and edges; Raycast is faster and more precise on simple flat surfaces. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    EGearSweepShape SweepShape = EGearSweepShape::Spherecast;

    /** Chooses which ground collision geometry the wheel uses. Simple is faster and recommended; use Complex only when the runway has no suitable simple collision. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    EGearSweepType SweepType = EGearSweepType::SimpleSweep;

    /** Smooths the reported wheel position used by animation; it does not stabilize suspension physics. Higher values hide small visual jitter but add delay and can make the wheel appear to sink during fast compression. 0 is immediate. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", ClampMax = "10.0"))
    float SuspensionSmoothing = 0.0f;
};

// =============================================================================
//  WHEEL SETUP — maps a config to a skeleton bone
// =============================================================================

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftWheelSetup
{
    GENERATED_BODY()

    /** Physics and handling settings used by this wheel slot. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel Setup")
    FAircraftWheelConfig WheelConfig;

    /** Skeletal-mesh bone used as this wheel's authored rest position and animation target. It must exist and must not resolve to the main chassis physics body. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel Setup")
    FName BoneName;

    /** Slot-specific local position adjustment added after the bone rest position. Use it when multiple slots share similar settings but need different alignment. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel Setup")
    FVector PositionOffset = FVector::ZeroVector;

    /** Visual wheel spindle in wheel-bone local space, before spin. Normalized on GT; zero/non-finite axes warn at initialization and use +Y. This does not change tire or steering physics. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel Setup|Animation")
    FVector SpindleAxis = FVector::RightVector;
};

/** Explicitly couples two configured wheel bones with an anti-roll bar. Both names must resolve to distinct wheel setups. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAntiRollPair
{
    GENERATED_BODY()

    /** Human-readable label included in validation diagnostics. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Roll")
    FName PairName = NAME_None;

    /** Bone name of the first wheel in this anti-roll pair. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Roll")
    FName FirstWheelBone = NAME_None;

    /** Bone name of the second wheel in this anti-roll pair. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Roll")
    FName SecondWheelBone = NAME_None;

    /** Strength of this pair's anti-roll coupling. Values are sanitized to the range [0, 1] before physics use. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Anti-Roll", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float RollbarScaling = 0.15f;
};

// =============================================================================
//  WHEEL RESULT OUTPUT — crosses thread boundary (PT → GT)
// =============================================================================

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FWheelResultOutput
{
    GENERATED_BODY()

    UPROPERTY() bool bInContact = false;
    UPROPERTY() float SteeringAngle = 0.0f;        // degrees
    UPROPERTY() float SteeringTargetAngle = 0.0f;  // degrees
    UPROPERTY() float SteeringSpeedScale = 0.0f;   // [0, 1]
    UPROPERTY() float RotationAngleDegrees = 0.0f;  // direct local spindle axis-angle degrees; forward roll is positive
    UPROPERTY() float AngularVelocityRadPerSecond = 0.0f; // physical wheel angular velocity in rad/s
    UPROPERTY() float SuspensionOffset = 0.0f;      // cm
    UPROPERTY() float WheelRadius = 0.0f;           // cm
    UPROPERTY() float SpringForce = 0.0f;
    UPROPERTY() float WheelLoadForce = 0.0f;        // N — load used to limit tire forces
    UPROPERTY() float SlipAngle = 0.0f;
    UPROPERTY() bool bIsSlipping = false;
    UPROPERTY() float SlipMagnitude = 0.0f;
    UPROPERTY() bool bIsSkidding = false;
    UPROPERTY() float SkidMagnitude = 0.0f;
    UPROPERTY() FVector SkidNormal = FVector::ZeroVector;
    UPROPERTY() float AppliedBrakeTorqueNm = 0.0f;
    UPROPERTY() float AppliedBrakePressure = 0.0f;
    UPROPERTY() bool bAntiSkidActive = false;
    /** Local diagnostics; omitted from network wheel presentation. */
    UPROPERTY() bool bBrakeFallbackActive = false;
    UPROPERTY() bool bBrakeSolveFailed = false;
    UPROPERTY() bool bIsLocked = false;
    UPROPERTY() FVector ContactPoint = FVector::ZeroVector;
    UPROPERTY() FVector HitLocation = FVector::ZeroVector;
    UPROPERTY() FVector TraceStart = FVector::ZeroVector;
    UPROPERTY() FVector TraceEnd = FVector::ZeroVector;
    UPROPERTY() FVector HitNormal = FVector::ZeroVector;
};

// =============================================================================
//  PUBLIC GEAR WHEEL OUTPUT — prepared once on the game thread
// =============================================================================

/** Blueprint-ready wheel kinematics. Spin is a bone-local axis-angle; steering
 *  is aircraft component +Z yaw. Compose steering * incoming bone * spin, then
 *  add the component-space LocationOffset. These are not Euler bone offsets. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FGearWheelOutput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    int32 WheelIndex = INDEX_NONE;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    FName BoneName = NAME_None;

    /** True after a complete physics result has been received for this wheel. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    bool bIsValid = false;

    /** Signed angle about SpindleAxis using quaternion axis-angle semantics. Forward roll is positive with the default +Y spindle. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    float SpinAngleDegrees = 0.0f;

    /** Physical wheel steering angle about aircraft component +Z; positive steers right. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    float SteeringAngleDegrees = 0.0f;

    /** Normalized spindle in the incoming wheel bone's local space. Stable local setup metadata, not network payload. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    FVector SpindleAxis = FVector::RightVector;

    /** Ready suspension translation along the configured suspension axis. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation")
    FVector LocationOffset = FVector::ZeroVector;

    /** Signed revolutions per minute about SpindleAxis. SpinAngleDegrees advances by RPM * 6 * seconds; forward roll is positive. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation", meta = (DisplayName = "Wheel RPM"))
    float WheelRPM = 0.0f;

    /** 0 is full droop and 1 is full compression, using the smoothed visual offset. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float SuspensionCompression = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Animation", meta = (DisplayName = "Suspension Offset (cm)"))
    float SuspensionOffsetCm = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Wheel Radius (cm)"))
    float WheelRadiusCm = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Spring Force (N)"))
    float SpringForceN = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Applied Brake Torque (Nm)"))
    float AppliedBrakeTorqueNm = 0.0f;

    /** Continuous acute contact slip, including tiny motion; this raw angle drives tire resistance. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Slip Angle (Degrees)"))
    float SlipAngleDegrees = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Slip Magnitude (Percent)"))
    float SlipMagnitudePercent = 0.0f;

    /** Contact slip angle for effects when support-relative planar speed is >=10 cm/s; otherwise zero. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel Telemetry", meta = (DisplayName = "Skid Magnitude (Degrees)"))
    float SkidMagnitudeDegrees = 0.0f;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bInContact = false;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bIsLocked = false;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bIsSlipping = false;

    /** Qualified contact skid warning: meaningful planar motion and angle above SkidThreshold. */
    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bIsSkidding = false;

    UPROPERTY(BlueprintReadOnly, Category = "Wheel State")
    bool bAntiSkidActive = false;

    /** Clears changing values while preserving stable setup metadata. */
    void ResetDynamicState()
    {
        bIsValid = false;
        SpinAngleDegrees = SteeringAngleDegrees = 0.0f;
        LocationOffset = FVector::ZeroVector;
        WheelRPM = 0.0f;
        SuspensionCompression = 0.0f;
        SuspensionOffsetCm = 0.0f;
        SpringForceN = 0.0f;
        AppliedBrakeTorqueNm = 0.0f;
        SlipAngleDegrees = 0.0f;
        SlipMagnitudePercent = 0.0f;
        SkidMagnitudeDegrees = 0.0f;
        bInContact = false;
        bIsLocked = false;
        bIsSlipping = false;
        bIsSkidding = false;
        bAntiSkidActive = false;
    }
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FGearResultOutput
{
    GENERATED_BODY()

    UPROPERTY() TArray<FWheelResultOutput> Wheels;
    UPROPERTY() bool bAnyWheelOnGround = false;
    /** Expected static load share carried by wheels with clean supporting contact. */
    UPROPERTY() float GroundSupportRatio = 0.0f;
    /** True when reference sprung loads balance mass and horizontal COM moments. False exposes an equal-load fallback; local diagnostic only. */
    UPROPERTY() bool bSprungLoadEquilibriumValid = false;
    UPROPERTY() int32 NumWheelsOnGround = 0;
    UPROPERTY() float AppliedSteeringCommand = 0.0f;
    UPROPERTY() float AppliedLeftBrakePressure = 0.0f;
    UPROPERTY() float AppliedRightBrakePressure = 0.0f;
    UPROPERTY() bool bParkingBrakeCommand = false;

    /** Effective gravity magnitude used for landing-gear resting loads, in m/s^2. */
    UPROPERTY() float EffectiveGravityMagnitude = 9.80665f;

    void Reset()
    {
        // Keep GT capacity between received frames; invalid gear cannot leak
        // contact or telemetry from the preceding output. PT uses a fixed packet.
        Wheels.Reset();
        bAnyWheelOnGround = false;
        GroundSupportRatio = 0.0f;
        bSprungLoadEquilibriumValid = false;
        NumWheelsOnGround = 0;
        AppliedSteeringCommand = 0.0f;
        AppliedLeftBrakePressure = 0.0f;
        AppliedRightBrakePressure = 0.0f;
        bParkingBrakeCommand = false;
        EffectiveGravityMagnitude = 9.80665f;
    }
};
