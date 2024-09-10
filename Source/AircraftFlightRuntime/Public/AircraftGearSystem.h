// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------
//
//  AircraftGearSystem.h
//
//  Self-contained landing gear wheel simulation adapted from
//  Epic's Chaos Wheeled Vehicle plugin. Provides suspension traces,
//  spring-damper forces, tire friction, nosewheel steering, and braking.
//
//  Runs entirely on the physics thread inside FPhysicsJetAsync.
//  Enabled / disabled via bEnableGearSystem on UAircraftComponent.
//
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Chaos/PBDRigidParticles.h"
#include "Chaos/PBDSuspensionConstraints.h"
#include "PhysicsProxy/SuspensionConstraintProxy.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "Engine/HitResult.h"
#include "AircraftGearSystem.generated.h"

class USkeletalMeshComponent;
class UWorld;

// =============================================================================
//  ENUMS
// =============================================================================

UENUM(BlueprintType)
enum class EGearSweepShape : uint8
{
    /** Line trace — fastest */
    Raycast     UMETA(DisplayName = "Raycast"),
    /** Sphere sweep using wheel radius */
    Spherecast  UMETA(DisplayName = "Spherecast"),
};

UENUM(BlueprintType)
enum class EGearSweepType : uint8
{
    SimpleSweep     UMETA(DisplayName = "Simple"),
    ComplexSweep    UMETA(DisplayName = "Complex"),
};

UENUM(BlueprintType)
enum class EGearAxleType : uint8
{
    Undefined = 0   UMETA(DisplayName = "None / Undefined"),
    NoseGear        UMETA(DisplayName = "Nose Gear"),
    MainGear        UMETA(DisplayName = "Main Gear"),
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
    /** Wheel radius (cm) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel", meta = (ClampMin = "1.0", UIMin = "1.0"))
    float WheelRadius = 34.0f;

    /** Wheel width (cm) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel", meta = (ClampMin = "1.0", UIMin = "1.0"))
    float WheelWidth = 20.0f;

    /** Wheel mass (kg) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel", meta = (ClampMin = "0.5", UIMin = "0.5"))
    float WheelMass = 20.0f;

    /** Additional offset from bone rest position */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel")
    FVector Offset = FVector::ZeroVector;

    /** Gear position / axle classification (Nose Gear vs Main Gear, pairs wheels for anti-roll stabilization) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel")
    EGearAxleType AxleType = EGearAxleType::Undefined;

    // ── Friction ────────────────────────────────────────────────────────
    /** Tyre cornering stiffness */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction")
    float CorneringStiffness = 1000.0f;

    /** Friction force multiplier applied to available grip */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction")
    float FrictionForceMultiplier = 2.0f;

    /** Lateral skid grip loss modifier [0-1], lower = less grip during skid */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float SideSlipModifier = 0.8f;

    /** Longitudinal slip threshold for ABS activation */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0"))
    float SlipThreshold = 20.0f;

    /** Lateral skid threshold */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction", meta = (ClampMin = "0.0"))
    float SkidThreshold = 20.0f;

    /** Lateral slip graph (X = slip angle, Y = cornering force scale) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Friction")
    FRuntimeFloatCurve LateralSlipGraph;

    // ── Steering ────────────────────────────────────────────────────────
    /** Maximum steering angle (degrees) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering")
    float MaxSteerAngle = 0.0f;

    /** Whether this wheel responds to steering input */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering")
    bool bAffectedBySteering = false;

    /** Steering angle scale vs forward speed (cm/s). Matches Epic SpeedVsSteeringCurve. If empty, default speed attenuation is used. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering")
    FRuntimeFloatCurve SteeringSpeedCurve;

    /** Rate at which steering angle transitions (degrees per second). <= 0 for instantaneous. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Steering", meta = (ClampMin = "0.0"))
    float SteeringRate = 120.0f;

    // ── Braking ─────────────────────────────────────────────────────────
    /** Maximum brake torque (Nm) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking")
    float MaxBrakeTorque = 1500.0f;

    /** Whether brake input affects this wheel */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking")
    bool bAffectedByBrake = true;

    /** ABS enabled on this wheel */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Braking")
    bool bABSEnabled = false;

    // ── Suspension ──────────────────────────────────────────────────────
    /** Local body direction for suspension (typically (0,0,-1)) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    FVector SuspensionAxis = FVector(0.0f, 0.0f, -1.0f);

    /** Vertical offset from where suspension forces are applied */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    FVector SuspensionForceOffset = FVector::ZeroVector;

    /** How far the wheel can move above the resting position (cm) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    float SuspensionMaxRaise = 10.0f;

    /** How far the wheel can drop below the resting position (cm) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    float SuspensionMaxDrop = 10.0f;

    /** Spring rate (N/m) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    float SpringRate = 250.0f;

    /** Spring preload (N/m) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    float SpringPreload = 50.0f;

    /** Suspension damping ratio [0-1], higher = faster settling */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float SuspensionDampingRatio = 0.5f;

    /** Wheel load ratio — blend between even load and dynamic load [0-1] */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float WheelLoadRatio = 0.5f;

    /** Anti-roll bar scaling [0-1] */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float RollbarScaling = 0.0f;

    /** Safety margin (cm) above max raise for suspension trace origin */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    float RaycastSafetyMargin = 10.0f;

    /** If true, skips Chaos native constraint and applies direct spring forces */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    bool bDisableConstraintSuspension = false;

    /** Trace shape type */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    EGearSweepShape SweepShape = EGearSweepShape::Raycast;

    /** Trace complexity */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension")
    EGearSweepType SweepType = EGearSweepType::SimpleSweep;

    /** Suspension smoothing [0-10], larger values filter terrain micro-jitter (matches Chaos) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Suspension", meta = (ClampMin = "0.0", ClampMax = "10.0"))
    float SuspensionSmoothing = 2.0f;
};

// =============================================================================
//  WHEEL SETUP — maps a config to a skeleton bone
// =============================================================================

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftWheelSetup
{
    GENERATED_BODY()

    /** Wheel configuration for this slot */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel Setup")
    FAircraftWheelConfig WheelConfig;

    /** Bone name on the skeletal mesh for this wheel */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel Setup")
    FName BoneName;

    /** Additional positional offset */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Wheel Setup")
    FVector AdditionalOffset = FVector::ZeroVector;
};

// =============================================================================
//  RUNTIME STATE — per-wheel physics-thread transient data
// =============================================================================

struct FGearWheelRuntimeState
{
    // Simulation state
    double AngularPosition = 0.0;       // radians — continuous integrated from angular velocity (double precision prevents modulo jumps)
    float AngularVelocity = 0.0f;       // rad/s
    float SteeringAngle = 0.0f;         // degrees
    float SuspensionOffset = 0.0f;      // cm — how far wheel has moved from rest
    float SmoothedSuspensionOffset = 0.0f; // cm — low-pass filtered offset for visual animation (matches Chaos)
    float WheelLoadForce = 0.0f;        // N — normal force from suspension
    float SurfaceFriction = 1.0f;       // from PhysMaterial

    // Contact
    bool bInContact = false;
    FVector WorldLocation = FVector::ZeroVector;
    FVector LocalLocation = FVector::ZeroVector;
    FVector WorldVelocity = FVector::ZeroVector;
    FVector LocalVelocity = FVector::ZeroVector;

    // Friction output
    bool bIsSlipping = false;
    float SlipMagnitude = 0.0f;
    bool bIsSkidding = false;
    float SkidMagnitude = 0.0f;
    float SlipAngle = 0.0f;
    bool bABSActivated = false;
    bool bIsLocked = false;

    // Animation & Telemetry
    float RotationAngle = 0.0f;         // degrees — integrated wheel spin for anim
    float SpringForce = 0.0f;
    float BrakeTorque = 0.0f;
    float NormalizedSuspensionLength = 1.0f;

    // Trace
    FHitResult TraceResult;
};

// =============================================================================
//  GEAR WHEEL OUTPUT — crosses thread boundary (PT → GT)
// =============================================================================

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FGearWheelOutput
{
    GENERATED_BODY()

    UPROPERTY() bool bInContact = false;
    UPROPERTY() float SteeringAngle = 0.0f;        // degrees
    UPROPERTY() float RotationAngle = 0.0f;         // degrees — for anim
    UPROPERTY() float AngularVelocity = 0.0f;       // deg/s — for anim
    UPROPERTY() float SuspensionOffset = 0.0f;      // cm
    UPROPERTY() float WheelRadius = 0.0f;           // cm
    UPROPERTY() float SpringForce = 0.0f;
    UPROPERTY() float NormalizedSuspensionLength = 1.0f;
    UPROPERTY() float SlipAngle = 0.0f;
    UPROPERTY() bool bIsSlipping = false;
    UPROPERTY() float SlipMagnitude = 0.0f;
    UPROPERTY() bool bIsSkidding = false;
    UPROPERTY() float SkidMagnitude = 0.0f;
    UPROPERTY() FVector SkidNormal = FVector::ZeroVector;
    UPROPERTY() float BrakeTorque = 0.0f;
    UPROPERTY() bool bABSActivated = false;
    UPROPERTY() bool bIsLocked = false;
    UPROPERTY() FVector ContactPoint = FVector::ZeroVector;
    UPROPERTY() FVector HitLocation = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FGearSystemOutput
{
    GENERATED_BODY()

    UPROPERTY() TArray<FGearWheelOutput> Wheels;
    UPROPERTY() bool bAnyWheelOnGround = false;
    UPROPERTY() int32 NumWheelsOnGround = 0;
};

// =============================================================================
//  GEAR ASYNC INPUT — game thread → physics thread
// =============================================================================

USTRUCT()
struct FGearAsyncInput
{
    GENERATED_BODY()

    float BrakeInput = 0.0f;
    float TillerInput = 0.0f;    // nosewheel steering [-1, 1]
    bool bGearDown = true;       // false = retracted (no simulation)
};

// =============================================================================
//  SUSPENSION SIM STATE — per-wheel spring/damper state
// =============================================================================

struct FGearSuspensionState
{
    FVector LocalRestPosition = FVector::ZeroVector;  // in chassis root body space
    float SpringDisplacement = 0.0f;
    float LastDisplacement = 0.0f;
    float LastSpeed = 0.0f;
    float SprungMass = 0.0f;
    float RestingForce = 0.0f;
    float NaturalFrequency = 0.0f;
    float DampingCoefficient = 0.0f;
    float EffectiveStiffness_N_cm = 0.0f;
    float EffectiveStiffness_N_m = 0.0f;
    float MaxLength = 0.0f;         // SuspensionMaxRaise + SuspensionMaxDrop
    float TraceLength = 0.0f;       // MaxLength + WheelRadius
};

// =============================================================================
//  AXLE — groups wheels on the same axle for anti-roll
// =============================================================================

struct FGearAxle
{
    TArray<int32> WheelIndices;
    float RollbarScaling = 0.0f;
};

// =============================================================================
//  FAircraftGearSimulation
//
//  The main simulation object. Created on game thread, runs on physics thread.
//  One instance per aircraft, owned by FPhysicsJetAsync.
// =============================================================================

class AIRCRAFTFLIGHTRUNTIME_API FAircraftGearSimulation
{
public:

    FAircraftGearSimulation() = default;
    ~FAircraftGearSimulation() = default;

    // NON-COPYABLE
    FAircraftGearSimulation(const FAircraftGearSimulation&) = delete;
    FAircraftGearSimulation& operator=(const FAircraftGearSimulation&) = delete;

    // ── Game Thread Initialization ──────────────────────────────────────

    /** Initialize wheel configs and resolve bone rest positions.
     *  Called from UAircraftComponent::OnCreatePhysicsState(). */
    void Initialize(const TArray<FAircraftWheelSetup>& InSetups, USkeletalMeshComponent* Mesh,
                    const FCollisionResponseContainer* InTraceResponses = nullptr);

    /** Disable physics on wheel bones, tear PhysicsAsset constraints,
     *  and create Chaos FSuspensionConstraint objects.
     *  Called from UAircraftComponent::OnCreatePhysicsState(). */
    void FixupSkeletalMesh(USkeletalMeshComponent* Mesh);

    /** Update suspension constraint handles after FixupSkeletalMesh(). */
    void SetConstraintHandles(const TArray<FPhysicsConstraintHandle>& InHandles);

    // ── Physics Thread Simulation ───────────────────────────────────────

    /** Main simulation tick — call from FPhysicsJetAsync::OnPreSimulate_Internal().
     *  Performs traces, suspension, steering, friction, and applies forces. */
    void Simulate(float DeltaTime, const FGearAsyncInput& Input,
                  Chaos::FPBDRigidParticleHandle* Handle, UWorld* World);

    /** Fill output data for game thread consumption. */
    void FillOutput(FGearSystemOutput& Output) const;

    // ── Accessors ───────────────────────────────────────────────────────

    int32 GetNumWheels() const { return WheelSetups.Num(); }
    bool IsAnyWheelOnGround() const;
    const TArray<FAircraftWheelSetup>& GetSetups() const { return WheelSetups; }
    const TArray<FGearWheelRuntimeState>& GetWheelStates() const { return WheelStates; }

private:

    // ── Internal Simulation Steps ───────────────────────────────────────

    void CaptureWheelState(Chaos::FPBDRigidParticleHandle* Handle);
    void PerformSuspensionTraces(UWorld* World, Chaos::FPBDRigidParticleHandle* Handle);
    void ApplySuspensionForces(float DeltaTime, Chaos::FPBDRigidParticleHandle* Handle);
    void ProcessSteering(float DeltaTime, const FGearAsyncInput& Input);
    void ApplyWheelFrictionForces(float DeltaTime, const FGearAsyncInput& Input, Chaos::FPBDRigidParticleHandle* Handle);

    // ── Helpers ─────────────────────────────────────────────────────────

    /** Resolves bone rest position in chassis-root-body space.
     *  Adapted from UChaosVehicleMovementComponent::LocateBoneOffset. */
    static bool LocateBoneOffset(USkeletalMeshComponent* Mesh, FName BoneName, FVector& OutOffset);

    /** Compute sprung masses across wheels based on their positions and Center of Mass.
     *  Uses Chaos::FSuspensionUtility::ComputeSprungMasses. */
    static void ComputeSprungMasses(const TArray<FVector>& WheelPositions, const FVector& LocalCOM,
                                     float TotalMass, TArray<float>& OutSprungMasses);

    /** Apply force at world position to rigid body (generates torque about COM). */
    void AddForceAtPosition(Chaos::FPBDRigidParticleHandle* Handle,
                            const FVector& Force, const FVector& Position) const;

    // ── Data ────────────────────────────────────────────────────────────

    TArray<FAircraftWheelSetup> WheelSetups;
    TArray<FGearWheelRuntimeState> WheelStates;
    TArray<FGearSuspensionState> SuspensionStates;
    TArray<FGearAxle> Axles;
    TArray<FPhysicsConstraintHandle> ConstraintHandles;

    // Cached vehicle state for the current frame
    FTransform VehicleWorldTransform = FTransform::Identity;
    FVector VehicleUpAxis = FVector::UpVector;
    FVector VehicleRightAxis = FVector::RightVector;
    FVector VehicleForwardAxis = FVector::ForwardVector;
    float VehicleForwardSpeed = 0.0f;

    // Trace params cached on init
    FCollisionQueryParams TraceParams;
    FCollisionResponseParams TraceResponseParams;

    bool bInitialized = false;
};
