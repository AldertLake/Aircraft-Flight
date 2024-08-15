#pragma once

#include "CoreMinimal.h"
#include "Curves/CurveFloat.h"
#include "AircraftDataTypes.generated.h"

// -----------------------------------------------------------------------------
// Aircraft physics settings
// A compact struct to hold common aircraft physics tuning values so they can
// be reused across components and data assets.
// -----------------------------------------------------------------------------
USTRUCT(BlueprintType)
struct FAircraftPhysicsSettings
{
    GENERATED_BODY()

    /** Overall mass of the aircraft in kg. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Aircraft Mass (kg)", DisplayPriority = "2"))
    float AircraftMass = 1500.0f;

    /** If true, overrides the automatically calculated center of mass with the CenterOfMass vector. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Override Center of Mass", InlineEditConditionToggle, DisplayPriority = "3"))
    bool bOverrideCOM = false;

    /** Custom center of mass location relative to the root component. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Center of Mass Offset", EditCondition = "bOverrideCOM", DisplayPriority = "4"))
    FVector CenterOfMass = FVector::ZeroVector;

    /** Scales the calculated inertia tensor of the aircraft. Values > 1 make rotation more sluggish. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Aircraft Physics Settings", meta = (DisplayName = "Inertia Tensor Scale", DisplayPriority = "5"))
    FVector InertiaScale = FVector(1.0f, 1.0f, 1.0f);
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



USTRUCT(BlueprintType)
struct FJetDynamics
{
    GENERATED_BODY()
 
    /**
     * True when the aircraft's main wheels are in contact with the ground.
     *
     * Set this each tick from a wheel sweep / collision event in your pawn.
     * The physics tick uses it to:
     *   - Enable wheel braking forces (BrakeInput > 0 only works on ground).
     *   - Gate drag from gear-down on runway (ground effect context).
     *
     * Example — detect ground contact with a line trace from each wheel:
     *   FHitResult Hit;
     *   DynamicData.bOnGround = GetWorld()->LineTraceSingleByChannel(
     *       Hit, WheelPos, WheelPos - FVector(0,0,50), ECC_WorldStatic);
     */
    UPROPERTY(BlueprintReadWrite, Category = "Jet Dynamics")
    bool bOnGround = false;

    // move altitude here & make it updateable using function.
};


// =============================================================================
//  FJetPlayerInput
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

USTRUCT(BlueprintType)
struct FJetPlayerInput
{
    GENERATED_BODY()

    // ── Flight axes ───────────────────────────────────────────────────────────

    /** Engine throttle [0, 1]. No effect when bEngineToggleInput = false. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float ThrottleInput = 0.f;

    /** Pitch axis [-1, 1]. +1 = nose up. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float PitchInput = 0.f;

    /** Roll axis [-1, 1]. +1 = right wing down. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float RollInput = 0.f;

    /** Yaw axis [-1, 1]. +1 = nose right. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float YawInput = 0.f;

    /** Wheel brake [0, 1]. Applied when on ground with gear down. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float BrakeInput = 0.f;

    // ── Surface controls ──────────────────────────────────────────────────────

    /**
     * Flap deployment [0, 1]. 0 = retracted, 1 = fully extended.
     * Increases CL and CD, creates nose-down pitch moment, lowers stall AoA.
     * Configure magnitudes per aircraft in FJetFlightConfiguration.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float FlapInput = 0.f;

    /** Speed brake / airbrake [0, 1]. 0 = stowed, 1 = fully deployed. */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float AirBrakeInput = 0.f;

    /**
     * Engine master switch.
     *   true  = engine ON  — thrust produced at ThrottleInput × MaxThrust.
     *   false = engine OFF — turbine/propeller stopped, thrust = 0.
     *   Aerodynamic surfaces (pitch/roll/yaw) still work with engine off.
     *   Use for: power-off glide, engine failure simulation.
     *
     *   DEFAULT IS FALSE — remember to set this to true before expecting thrust.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bEngineToggleInput = false;

    /**
     * Gear retraction lever.
     *   false = gear DOWN — adds GearDownDragCD, enables wheel braking.
     *   true  = gear UP   — gear retracted, no gear drag.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bGearRetractionInput = false;

    /**
     * Afterburner enable.
     *   true  = afterburner lit   — thrust × AfterburnerMultiplier.
     *   false = dry thrust only.
     * Only has effect when FJetFlightConfiguration::bHasAfterburner = true.
     */
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    bool bAfterburnerInput = false;

};

// =============================================================================
//  FFlightOutput
//
//  Everything the physics simulation computes for the game thread.
//  Written each substep by FPhysicsJetAsync, read via ReceiveDataFromPhysicsThread().
//  Use for: HUD, avionics, audio, VFX, damage, mission logic, AI.
// =============================================================================
 
USTRUCT(BlueprintType)
struct FFlightOutput
{
    GENERATED_BODY()

    // ── Speed & atmosphere ────────────────────────────────────────────────────

    /** Spooled throttle [0, 1]. Lags toward ThrottleInput at ThrottleSpoolRate. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float CurrentThrottle = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float Airspeed_ms = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float CurrentMach = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float DynPressure = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float AirDensity = 0.f;

    /** Angle of attack (°). +ve = nose above velocity vector. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float AoA_Degrees = 0.f;

    /** Sideslip angle β (°). +ve = nose-right slip. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float SideslipAngle_Degrees = 0.f;

    /** Altitude above WorldSeaLevelZ_cm (m). Negative = below sea level. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed")
    float Altitude_m = 0.f;

    // ── G-force ───────────────────────────────────────────────────────────────

    /** Axial g (body +Z, spine). +1g level, +9g hard pull, -1g inverted. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Axial = 1.f;

    /** Lateral g (body +Y, right wing). Non-zero in uncoordinated turns. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Lateral = 0.f;

    /** Longitudinal g (body +X, nose). +ve = accelerating, -ve = braking. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Longitudinal = 0.f;

    /** Vector magnitude of all three g components. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force")
    float GForce_Total = 1.f;

    // ── Surfaces ──────────────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Surfaces")
    float CurrentFlap = 0.f;

    // ── Stall ─────────────────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Stall")
    bool bIsStalled = false;

    /** Smoothed [0, 1]. Drive: buffet audio, cockpit shake, stall warning VFX. */
    UPROPERTY(BlueprintReadOnly, Category = "Stall")
    float StallIntensity = 0.f;

    // ── Engine ────────────────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Engine")
    bool bEngineOn = false;

    UPROPERTY(BlueprintReadOnly, Category = "Engine")
    bool bAfterburnerOn = false;

    // ── Structural limits ─────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Limits")
    bool bExceedingVNE = false;

    UPROPERTY(BlueprintReadOnly, Category = "Limits")
    bool bExceedingPositiveGLimit = false;

    UPROPERTY(BlueprintReadOnly, Category = "Limits")
    bool bExceedingNegativeGLimit = false;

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


UENUM(BlueprintType)
enum class EJetBindingType : uint8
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
    Smooth        UMETA(DisplayName = "Smooth Response"),
    FastResponse  UMETA(DisplayName = "Fast Response"),
    Instant       UMETA(DisplayName = "Instant Response")
};


USTRUCT(BlueprintType)
struct FJetAnimResponseConfig
{
    GENERATED_BODY()

    // Which interpolation style to use for this surface group.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Mode"))
    EJetAnimResponseMode ResponseMode = EJetAnimResponseMode::Smooth;

    // How fast the surface responds. Higher = faster interpolation.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Speed", EditCondition = "ResponseMode != EJetAnimResponseMode::Instant", ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ResponseSpeed = 1.0f;
};

