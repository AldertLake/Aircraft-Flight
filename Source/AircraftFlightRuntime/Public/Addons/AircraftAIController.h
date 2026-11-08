// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "AircraftAIController.generated.h"

class UAircraftComponent;
class UFixedWingFlightConfig;
struct FAircraftAIObservation;
struct FAircraftAIPilotModel;
struct FAircraftAIFormationMotion;
struct FAircraftAIGuidance;

UENUM(BlueprintType)
enum class EAircraftAIPhase : uint8
{
    Idle, TakeoffRoll, Rotate, ClimbOut, Navigate, Hold, Patrol, Arrival, Final,
    Flare, Rollout, Stopped, GoAround, RejectedTakeoff, Fault, AwaitingTelemetry,
    GroundStop, DefaultPatrol, AwaitingValidAircraft, Formation
};
UENUM(BlueprintType)
enum class EAircraftAISafety : uint8 { None, Avoidance, EnvelopeRecovery, DegradedSensors, NoVerifiedPath };

UENUM(BlueprintType)
enum class EAIMissionState : uint8 { Requested, Started, Updated, Canceled, Completed };

enum class EAircraftAIMissionKind : uint8 { None, Landing, Takeoff, Patrol, FlyLocation, Formation };

/** Native, value-owned sensing sample. Metres internally; never modifies aircraft physics. */
struct FAircraftAITrajectoryPoint
{
    FVector PositionM = FVector::ZeroVector;
    FQuat Orientation = FQuat::Identity;
    float Time = 0;
    float SpeedUncertaintyM = 0; // Formation envelope also covers the unchanged-speed forecast.
    bool bGround = false;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAIRunway
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway") FName Name;
    /** World coordinates in Unreal centimetres. Start is the default landing threshold. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway") FVector Start = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway") FVector End = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway", meta=(Units="m")) float WidthM = 0.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway") bool bBidirectional = false;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAIAirspace
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Airspace") FVector Center = FVector::ZeroVector;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Airspace", meta=(Units="deg")) float YawDegrees = 0.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Airspace", meta=(Units="m")) FVector2D HalfSizeM = FVector2D::ZeroVector;
    /** Absolute world Z in metres, independent of Center.Z and MSL. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Airspace", meta=(Units="m")) float MinimumWorldAltitudeM = 0.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Airspace", meta=(Units="m")) float MaximumWorldAltitudeM = 0.f;
};

/** Default behavior has independent patrol authoring and never replaces a retained mission. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAIDefaultPatrolSettings
{
    GENERATED_BODY()
    /** Anchor the patrol's XY center at first fallback entry. Otherwise use Airspace.Center. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Default Patrol") bool bCenterOnEntry = true;
    /** Center the altitude band on entry height, raised to establish the authored terrain clearance when measured. Otherwise use absolute Airspace altitude limits. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Default Patrol") bool bUseEntryAltitude = true;
    /** Patrol geometry; horizontal half sizes are metres, Center is world cm and altitude limits are absolute world metres. Uses Settings.CruiseSpeedCAS. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Default Patrol") FAircraftAIAirspace Airspace;
    /** Seconds between automatic attempts to revalidate/replan a retained task. A failed attempt never cancels it. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Default Patrol", meta=(Units="s", ClampMin="0.01")) float MissionRetryPeriodSeconds = 0.5f;
};

/** AI-only envelope. The component constructor supplies editable starting values in every world type.
 * Author speeds for the operating mass/configuration. These values never change flight physics. */
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAIFormationSettings
{
    GENERATED_BODY()
    /** Signed horizontal bearing from target nose: 0 ahead, +90 right, -90 left, +/-180 behind. X minimum, Y maximum. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Formation", meta=(Units="deg", ClampMin="-180", ClampMax="180")) FVector2D AngleRangeDegrees = FVector2D(30,90);
    /** World-vertical offset from target in metres: positive above. X minimum, Y maximum; equal endpoints are allowed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Formation", meta=(Units="m")) FVector2D HeightOffsetRangeM = FVector2D(-10,10);
    /** Outer region-position response time. Must allow the aircraft to change speed before crossing the formation region; separate from course lookahead. Tune from native flight response. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Formation", meta=(Units="s", ClampMin="0.01")) float RejoinResponseSeconds = 30.f;
    /** Estimated longitudinal airspeed response to throttle. Used for closure anticipation and the AI forecast, never to accelerate the body. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Formation", meta=(Units="s", ClampMin="0.01")) float SpeedResponseSeconds = 20.f;
    /** Valid unsuspended seconds of infeasible steady region speed/climb/turn before cancellation. Distance alone is not infeasibility. Zero cancels immediately; safety and telemetry holds do not consume time. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Formation", meta=(Units="s", ClampMin="0")) float UnmatchableTimeoutSeconds = 10.f;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAISettings
{
    GENERATED_BODY()
    /** Aircraft-authored stall reference in calibrated m/s at the intended mass and device configuration. The AI applies StallMargin; this does not alter flight physics. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Speeds", meta=(Units="m/s")) float StallSpeedCAS = 0.f;
    /** Calibrated m/s at which the takeoff mission requests rotation. Used with density, wind, acceleration and braking to validate remaining runway. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Speeds", meta=(Units="m/s")) float RotationSpeedCAS = 0.f;
    /** Target calibrated m/s for climb-out and go-around. Must be at least RotationSpeedCAS. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Speeds", meta=(Units="m/s")) float ClimbSpeedCAS = 0.f;
    /** Default navigation/patrol calibrated m/s. Must be at least ClimbSpeedCAS. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Speeds", meta=(Units="m/s")) float CruiseSpeedCAS = 0.f;
    /** Stabilized landing target in calibrated m/s. Must exceed the stall reference times StallMargin. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Speeds", meta=(Units="m/s")) float ApproachSpeedCAS = 0.f;
    /** AI operating maximum in calibrated m/s. Exceeding it requests overspeed recovery; it does not change the physical aircraft limit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Speeds", meta=(Units="m/s")) float MaximumSpeedCAS = 0.f;
    /** Multiplier on authored stall CAS for minimum operating speed and available turn load. Must exceed one. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Envelope") float StallMargin = 1.2f;
    /** AI guidance bank limit in degrees, additionally restricted by speed and configuration-derived load limits. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Envelope", meta=(Units="deg")) float MaximumBankDegrees = 35.f;
    /** Maximum absolute pitch requested by AI guidance/recovery in degrees. This is a pilot-command limit, not a physics clamp. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Envelope", meta=(Units="deg")) float MaximumPitchDegrees = 25.f;
    /** AoA target above measured flight path during low-energy recovery, in degrees. Must stay below the configuration-derived stall/alpha limit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Envelope", meta=(Units="deg")) float RecoveryAoADegrees = 5.f;
    /** Conservative achievable vertical speed in m/s for this aircraft/loading. Bounds guidance and route reachability; does not create extra lift. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Envelope", meta=(Units="m/s")) float MaximumClimbMps = 0.f;
    /** Authored roll-rate response time constant in seconds for trajectory prediction. Tune from measured aircraft response. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Envelope", meta=(Units="s")) float PlanningRateResponseSeconds = 0.3f;
    /** Half length/width/height of the obstacle-sensing box, in simulated-root-local metres. Include wings and fuselage, exclude intended tire contact. Not taken from visual mesh bounds. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Dimensions", meta=(Units="m")) FVector BodyHalfExtentM = FVector::ZeroVector;
    /** Center of the sensing body box relative to the simulated physics root, in root-local metres. Set from actual aircraft geometry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Dimensions", meta=(Units="m")) FVector BodyCenterOffsetM = FVector::ZeroVector;
    /** Simulated root height above runway surface on supporting gear, in metres. Used to position runway body sweeps and validate surface elevation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Dimensions", meta=(Units="m")) float GroundDatumHeightM = 0.f;
    /** Conservative measured takeoff ground acceleration in m/s squared. Used for departure distance and ground trajectory prediction; never changes engine thrust. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance") float TakeoffAccelerationMps2 = 0.f;
    /** Conservative measured wheel-braking deceleration in m/s squared. Used for stopping reserve, rejection and rollout; never changes tire/brake physics. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance") float BrakingDecelerationMps2 = 0.f;
    /** Reserved runway length in metres beyond takeoff travel or calculated stopping distance. The longer alternative determines departure acceptance. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance", meta=(Units="m")) float RunwayEndMarginM = 50.f;
    /** Rotation travel budget in seconds, including continued acceleration. Also sets 95-percent pitch-attitude capture time and required airborne confirmation before climb-out. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance", meta=(Units="s")) float RotationTimeSeconds = 3.f;
    /** Pitch requested during takeoff rotation in degrees, bounded by MaximumPitchDegrees. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance", meta=(Units="deg")) float RotationPitchDegrees = 10.f;
    /** Maximum heading error for departure and ground-track error for stabilized final, in degrees. AI does not perform a runway turnaround. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance", meta=(Units="deg")) float AlignmentToleranceDegrees = 8.f;
    /** Maximum permitted runway-direction tailwind component in m/s. Positive wind along departure/landing direction is tailwind. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance", meta=(Units="m/s")) float MaximumTailwindMps = 3.f;
    /** Maximum absolute crosswind component across the selected runway direction, in m/s. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance", meta=(Units="m/s")) float MaximumCrosswindMps = 8.f;
    /** Brake immediately on an unverified ground path and retain the takeoff task. Require this continuous clear interval plus revalidated departure performance before releasing the hold; hazard duration never cancels the task. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Runway Performance", meta=(Units="s", ClampMin="0")) float GroundHazardConfirmationSeconds = 0.5f;
    /** Request full reheat for takeoff, climb-out and go-around through the all-engine API. Unsupported engines ignore augmentation; disable for a dry-power departure. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices") bool bUseAfterburnerOnDeparture = true;
    /** Normalized flap request [0,1] for takeoff and early climb, dispatched through the public device API. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices") float TakeoffFlap = 0.f;
    /** Normalized flap request [0,1] for approach, flare and rollout. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices") float LandingFlap = 0.f;
    /** Required seconds of commanded gear-down before stabilized landing. Public telemetry does not currently expose a separate mechanical-lock signal. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices", meta=(Units="s")) float GearExtensionSeconds = 5.f;
    /** Minimum confirmed airborne time before retraction. Independent of landing deployment time; zero allows retraction as soon as non-descending flight, height and speed gates pass. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices", meta=(Units="s", ClampMin="0")) float GearRetractionDelaySeconds = 0.f;
    /** Extend on arrival/final at this height above the runway supporting-gear datum. Must reserve GearExtensionSeconds at MaximumFinalSinkMps before StabilizationHeightM. Once down, retain it throughout the approach. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices", meta=(Units="m", ClampMin="0")) float LandingGearExtensionHeightM = 600.f;
    /** Minimum height above the supporting-gear datum before retraction. Uses the known departure/landing surface, or conservative measured terrain clearance for a fresh airborne acquisition. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices", meta=(Units="m")) float RetractionClearanceM = 30.f;
    /** Minimum calibrated m/s for gear retraction and departure flap cleanup. Gear requires non-descending flight; departure flap cleanup additionally requires positive climb. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices", meta=(Units="m/s")) float RetractionSpeedCAS = 0.f;
    /** Maximum calibrated m/s at which the AI changes gear position. Does not alter physical gear limits. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices", meta=(Units="m/s")) float MaximumGearSpeedCAS = 0.f;
    /** Maximum calibrated m/s at which the AI changes flap position. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Devices", meta=(Units="m/s")) float MaximumFlapSpeedCAS = 0.f;
    /** Final approach flight-path slope in degrees. Used to place the approach gate and descent target. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="deg")) float GlideSlopeDegrees = 3.f;
    /** Distance in metres before runway threshold where the final approach gate is placed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m")) float FinalLengthM = 3000.f;
    /** Planned touchdown distance in metres beyond the selected runway threshold. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m")) float TouchdownDistanceM = 250.f;
    /** Additional acceptable touchdown-zone length in metres after TouchdownDistanceM. An overrun of this zone triggers go-around before ground contact. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m")) float TouchdownZoneLengthM = 300.f;
    /** Allowed fraction above ApproachSpeedCAS for stabilized final, e.g. 0.15 permits 15 percent above target. The lower bound uses StallSpeedCAS times StallMargin. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach") float ApproachSpeedToleranceFraction = 0.15f;
    /** Normalized throttle [0,1] at flare entry, reduced toward idle as height decreases. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach") float FlareThrottle = 0.1f;
    /** Minimum root height above supporting-gear datum for flare. The gate expands when (approach sink - TouchdownSinkMps) * FlightPathResponseSeconds needs more height to arrest descent. Validate actual aircraft response and touchdown zone. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m")) float FlareHeightM = 8.f;
    /** Desired downward vertical speed in m/s near touchdown. Positive authoring value represents descent magnitude. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m/s")) float TouchdownSinkMps = 0.6f;
    /** Maximum permitted final descent magnitude in m/s; excess sink below stabilization height triggers go-around. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m/s")) float MaximumFinalSinkMps = 6.f;
    /** Height above runway datum in metres below which unstable final conditions require go-around. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m")) float StabilizationHeightM = 60.f;
    /** Target altitude increase in metres for departure completion and go-around recovery. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m")) float ClimbOutHeightM = 150.f;
    /** Ground speed in m/s over which aerodynamic braking blends toward wheel brakes during rollout. Required stopping distance can demand wheel braking sooner. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m/s")) float WheelBrakeTransitionMps = 30.f;
    /** Maximum ground speed in m/s considered stopped. Parking brake requires ground contact and a sustained stop. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m/s")) float StoppedSpeedMps = 0.3f;
    /** Horizontal distance from the committed fly-to destination required for completion. Independent of turn radius; completion then retains an airborne hold. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Navigation", meta=(Units="m", ClampMin="0.01")) float NavigationAcceptanceRadiusM = 100.f;
    /** Maximum absolute height error at fly-to arrival. Uses world Z, independent of terrain clearance. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Navigation", meta=(Units="m", ClampMin="0.01")) float NavigationAltitudeToleranceM = 20.f;
    /** Outer-loop bank response time in seconds, also used for route/patrol lookahead and prediction. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float BankResponseSeconds = 2.f;
    /** Course-guidance lookahead in seconds. Must be at least twice BankResponseSeconds plus PlanningRateResponseSeconds; patrol reserves the corresponding response distance. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control", meta=(Units="s")) float GuidanceResponseSeconds = 8.f;
    /** Vertical-speed/flight-path response time constant in seconds for altitude guidance and trajectory prediction. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float FlightPathResponseSeconds = 4.f;
    /** Time in seconds used to convert navigation/final-approach altitude error into requested vertical speed. Tune slower than the measured flight-path response to avoid oscillatory height corrections. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float AltitudeResponseSeconds = 12.f;
    /** Throttle proportional gain per calibrated m/s of speed error. Acts through the public throttle setter. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float SpeedKp = 0.04f;
    /** Throttle integral gain per calibrated m/s of speed error per second. Conditional integration prevents further windup at saturation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float SpeedKi = 0.008f;
    /** Normalized baseline throttle [0,1] for speed control and conservative airborne fallback. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float CruiseThrottle = 0.6f;
    /** Direct body-rate proportional gains. Pitch applies during ground/attitude control and CStar ground rotation; airborne Direct trajectory guidance uses DirectNormalLoadKp/Ki. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") FVector DirectRateKp = FVector(1.5, 2.0, 1.5);
    /** Direct-law integral gains for roll/pitch/yaw rate error. CStar ground rotation uses at least pitch Kp / attitude-response time to reconcile gear loading within the rotation budget. Supplies persistent trim with anti-windup. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") FVector DirectRateKi = FVector(0.2, 0.35, 0.2);
    /** Airborne Direct pitch proportional gain per G at climb CAS. Above climb, P/I scale inversely with CAS squared to account for aerodynamic authority. Tune to measured aircraft response. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float DirectNormalLoadKp = 1.f;
    /** Airborne Direct climb-reference trajectory pitch integral gain in normalized pilot input per G-second. Defaults give a four-second PI integral time; retains learned normalized trim with anti-windup. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float DirectNormalLoadKi = 0.25f;
    /** SimpleRateDemand roll/pitch/yaw integral gains on normalized measured-rate tracking error. Ground rotation uses at least 1 / attitude-response time for pitch. Compensates steady tracking bias through pilot input only. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") FVector RateTrackingKi = FVector(0.5, 0.5, 0.3);
    /** Ground steering gain on runway heading error in radians. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float SteeringHeadingKp = 2.f;
    /** Ground steering gain on runway lateral error in metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float SteeringCrossTrackKp = 0.1f;
    /** Ground steering feedback gain on measured yaw rate in rad/s. Does not apply damping forces. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Control") float SteeringYawDamping = 0.4f;
    /** Trace/sweep QUERY channel used by body, runway and terrain checks, and to test obstacle collision responses. Components must Block this channel to be sensed. WorldStatic here does NOT filter object types or change your aircraft collision profile. Use Visibility or a project-authored AI trace channel configured on the intended surfaces/obstacles. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(DisplayName="AI Query Channel")) TEnumAsByte<ECollisionChannel> CollisionChannel = ECC_Visibility;
    /** Seconds between airborne trajectory/safety replans. Ground checks run each control tick; expensive route search uses its separate node budget. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="s")) float PlanningPeriodSeconds = 0.1f;
    /** Maximum trajectory horizon in seconds. Ground checks shorten it to the current stopping-time horizon plus control latency. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="s")) float PredictionSeconds = 12.f;
    /** Number of segments per predicted trajectory, from 8 to 64. Higher values improve geometric sampling at greater query cost. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing") int32 PredictionSteps = 24;
    /** Maximum reachable states in bounded route search, from 8 to 128. Exhaustion reports an unverified route even if a route may exist outside the budget. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing") int32 MaximumRouteNodes = 48;
    /** Maximum path-relevant moving collision components per candidate trajectory, from 1 to 256. Stationary geometry uses body sweeps and consumes no moving-object budget. Overflow keeps the trajectory unverified. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing") int32 MaximumMovingObstacles = 64;
    /** Maximum accepted age of authoritative flight telemetry in seconds. Stale telemetry suspends the mission and prohibits new flight commitments. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="s")) float TelemetryTimeoutSeconds = 0.5f;
    /** Seconds before a delayed startup takeoff reports a readiness timeout. The task remains retained for automatic retry; default behavior requires usable aircraft observations. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="s")) float StartupTelemetryTimeoutSeconds = 5.f;
    /** Maximum frame interval in seconds for normal control. Longer frames enter degraded recovery. Also reserves latency in ground stopping prediction. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="s")) float MaximumControlDeltaSeconds = 0.1f;
    /** Desired airborne body clearance above sensed terrain in metres. Initial climb/recovery can progressively establish this clearance; deliberate runway contact uses the runway corridor rules. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="m")) float MinimumTerrainClearanceM = 60.f;
    /** Dynamic obstacle object channels, independent of AI Query Channel responses. Moving blockers on other object channels are also predicted. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing") TArray<TEnumAsByte<ECollisionChannel>> DynamicObstacleObjectChannels = {ECC_WorldDynamic, ECC_Pawn, ECC_PhysicsBody};
    /** Endpoint/surface collision accuracy in metres. Separates intended runway support from geometry protruding above its plane; not a root-height tolerance. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="m", ClampMin="0")) float RunwaySurfaceToleranceM = 0.15f;
    /** Landing track offset from runway center, positive right looking in the selected direction. Takeoff retains the aircraft's initial lateral position. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Approach", meta=(Units="m")) float LandingLateralOffsetM = 0.f;
    /** Obstacle clearance margin in metres around the body-sensing box. Deliberate runway operations add it laterally, preserving intended wheel contact; obstacles remain sensed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="m")) float CollisionMarginM = 2.f;
    /** Per-second positional uncertainty growth in m/s for measured moving objects. Expands relative-motion body sweeps; stationary runway/ground geometry does not receive this growth. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="m/s")) float ObstacleUncertaintyMps = 0.f;
    /** Fastest expected traffic speed in m/s, used to size the broad sensing search. Not an object-type filter or enforced speed cap; faster objects outside the search may be missed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="m/s")) float MaximumObstacleSpeedMps = 350.f;
    /** Seconds to retain a still-verified escape trajectory, reducing left/right oscillation. Every retained escape is revalidated. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Sensing", meta=(Units="s")) float EscapeHoldSeconds = 2.f;
    /** Live, single-frame viewport overlay: current body (white), velocity (blue), guidance (yellow), requested prediction (green/red), selected recovery (cyan), runway and landing gates. Text includes prediction age, runway-relative height and the exact blocker. Disabling clears this component's screen text. Adds no collision queries. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Diagnostics") bool bDrawDebug = false;
    /** Write periodic LogAircraftAI control/sensing snapshots. Actionable rejection and failure warnings are emitted even when this is disabled. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Diagnostics") bool bLogDiagnostics = false;
    /** Seconds between periodic diagnostic snapshots when bLogDiagnostics is enabled. Does not control sensing frequency or warning suppression. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Diagnostics", meta=(Units="s")) float DiagnosticPeriodSeconds = 1.f;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAICommandResult
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bAccepted = false;
    /** Accepted for startup waiting only; takeoff checks and control acquisition have not happened yet. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bPending = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString Reason;
};
USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAIHazard
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bValid = false;
    /** RunwayBody, RunwaySurface, ApproachBody, RouteBody, PredictedBody, MovingObstacle, TerrainClearance, LandingContact or RunwayRootClearance. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString Check;
    /** Editor Outliner label when available; runtime actor name otherwise. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString ActorLabel;
    /** Full runtime object paths; retained as text so diagnostics do not keep obstacles alive. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString ActorPath;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString ComponentPath;
    /** World centimetres. For missing surface, this is the expected surface sample. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FVector WorldLocation = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float DistanceM = 0.f;
    /** -1 when this was a geometry check rather than a timed trajectory prediction. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float PredictionSeconds = -1.f;
    /** Negative initial penetration depth in metres for moving-object sweeps; zero for first contact/trace checks. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float SeparationM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bInitialOverlap = false;
    /** Exact future sweep geometry in world centimetres, including safety margins, when available. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bHasPredictedBody = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FVector PredictedBodyCenter = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FVector PredictedBodyHalfExtent = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FRotator PredictedBodyRotation = FRotator::ZeroRotator;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float SegmentStartSeconds = -1.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float SegmentEndSeconds = -1.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bRunwayContactMargin = false;
    /** Exact support authorization/query region, retained with a rejected landing or collision. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString RunwaySupportDecision;
};

USTRUCT(BlueprintType)
struct AIRCRAFTFLIGHTRUNTIME_API FAircraftAIStatus
{
    GENERATED_BODY()
    /** Stable across updates/go-arounds; a replacement mission receives a new ID. Zero means none. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") int64 MissionId = 0;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bLandingCorrection = false;
    /** A retained task is temporarily held by safety or default behavior; MissionId and target stay committed. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bMissionSuspended = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bUsingDefaultBehavior = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString SuspensionReason;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") EAircraftAIPhase Phase = EAircraftAIPhase::Idle;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") EAircraftAISafety Safety = EAircraftAISafety::None;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FName RunwayName;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bReverseRunway = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bOutsidePatrolBox = false;
    /** Weak reference: Formation never keeps its target alive. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation") TWeakObjectPtr<AActor> FormationTarget;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation", meta=(Units="m")) float FormationRangeM = 0.f;
    /** Active predictive region-correction distance; zero when an interior hold needs no position correction. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation", meta=(Units="m")) float FormationSlotErrorM = 0.f;
    /** Positive means the follower is closing on the target. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation", meta=(Units="m/s")) float FormationClosingSpeedMps = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation") bool bWithinFormationRange = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation", meta=(Units="deg")) float FormationBearingDegrees = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation", meta=(Units="m")) float FormationHeightOffsetM = 0.f;
    /** Guidance motion estimate: follower minus translating/rotating region velocity in world m/s. Vertical heave is filtered. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation") FVector FormationRelativeVelocityMps = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation") bool bWithinFormationAngle = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation") bool bWithinFormationHeight = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation") bool bInFormation = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation", meta=(Units="s")) float FormationUnmatchableSeconds = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI|Formation") FString FormationMatchReason;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FVector TargetLocation = FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float TargetBankDegrees = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float TargetClimbMps = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float TargetSpeedCAS = 0.f;
    /** True when the dispatched command requests a pitch attitude (rotation or recovery). */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bPitchAttitudeTarget = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float TargetPitchDegrees = 0.f;
    /** Reference body pitch rate before native FCS/actuator response. Airborne Direct guidance instead closes TargetNormalLoadG. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float TargetPitchRateDegreesPerSecond = 0.f;
    /** Trajectory normal-load request; airborne Direct guidance closes measured load instead of body pitch rate. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float TargetNormalLoadG = 1.f;
    /** Dispatched augmentation request; native engine capability and interlocks still apply. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float AfterburnerDemand = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bGearRetractionHeightValid = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float GearRetractionHeightM = 0.f;
    /** Device policy outcome, including speed, height, climb, contact and delay interlocks. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString GearDecision;
    /** Braking while revalidating a transient ground hazard; mission has not yet been rejected. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bGroundSafetyHold = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float GroundHazardSeconds = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float GroundClearSeconds = 0.f;
    /** Mission request before safety arbitration; TargetClimbMps is the dispatched request. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float RequestedClimbMps = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bRunwayGuidance = false;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float RunwaySurfaceWorldAltitudeM = 0.f;
    /** Simulated root Z minus runway surface Z minus GroundDatumHeightM; zero means expected supporting-gear height. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float HeightAboveRunwayM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float DesiredHeightAboveRunwayM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float AlongRunwayM = 0.f;
    /** Active track offset, positive right relative to runway direction; CrossTrackM remains relative to runway center. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float RunwayTrackOffsetM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float CrossTrackM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float FlareEntryHeightM = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float PredictedClearSeconds = 0.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString RunwaySupportDecision;
    /** Forecast only. Actual Rollout still requires observed gear contact. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString LandingForecastReason;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") float PredictedTouchdownSeconds = -1.f;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") bool bPredictedSupportedTouchdown = false;
    /** Blocking broad-phase components with numerically zero measured velocity; still tested by body sweeps. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") int32 StationarySensingComponents = 0;
    /** Blocking components with measured motion found within the sensing range. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") int32 MovingSensingCandidates = 0;
    /** Movers whose conservative bounds can intersect the requested trajectory; capped at budget + 1 on overflow. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") int32 RelevantMovingObstacles = 0;
    /** Most recent rejected-takeoff or go-around decision, retained through subsequent safety evaluations. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString MissionReason;
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FString Reason;
    /** First hazard on the requested trajectory, even when an escape is available. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FAircraftAIHazard Hazard;
    /** Retained runway/go-around decision blocker. A subsequent clear braking/recovery path must not erase the cause. */
    UPROPERTY(BlueprintReadOnly, Category="Aircraft AI") FAircraftAIHazard MissionHazard;
};
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FAircraftAIEvent, FAircraftAIStatus, Status);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_FourParams(FAircraftAIRunwayMissionEvent, EAIMissionState, MissionState, int64, MissionId, EAircraftAIPhase, Phase, FName, RunwayName);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_FourParams(FAircraftAIPatrolMissionEvent, EAIMissionState, MissionState, int64, MissionId, EAircraftAIPhase, Phase, FAircraftAIAirspace, Airspace);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_FiveParams(FAircraftAIFlyLocationMissionEvent, EAIMissionState, MissionState, int64, MissionId, EAircraftAIPhase, Phase, FVector, WorldLocation, float, TargetAirspeed);

DECLARE_DYNAMIC_MULTICAST_DELEGATE_SixParams(FAircraftAIFormationMissionEvent, EAIMissionState, MissionState, int64, MissionId, EAircraftAIPhase, Phase, AActor*, TargetActor, float, MinimumRangeM, float, MaximumRangeM);

/** Deferred value snapshot: callbacks never observe a partially committed mission command. */
struct FAircraftAIMissionNotification
{
    EAircraftAIMissionKind Kind = EAircraftAIMissionKind::None;
    EAIMissionState State = EAIMissionState::Requested;
    int64 Id = 0;
    EAircraftAIPhase Phase = EAircraftAIPhase::Idle;
    FName Runway;
    FAircraftAIAirspace Airspace;
    FVector Location = FVector::ZeroVector;
    float Speed = 0;
    TWeakObjectPtr<AActor> FormationTarget;
    float FormationMinimumRangeM = 0, FormationMaximumRangeM = 0;
};

/** Optional game-thread pilot. No flight-system source depends on this component. */
UCLASS(ClassGroup=(Aircraft), meta=(BlueprintSpawnableComponent))
class AIRCRAFTFLIGHTRUNTIME_API UAircraftAIController : public UActorComponent
{
    GENERATED_BODY()
public:
    UAircraftAIController();
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft AI") FAircraftAISettings Settings;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft AI|Formation") FAircraftAIFormationSettings FormationSettings;
    /** Before the first valid task, stop on ground or patrol airborne. Explicit ReleaseAIControl disarms automatic ownership until another command is accepted. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft AI|Default Behavior") bool bStartWithDefaultBehavior = true;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft AI|Default Behavior") FAircraftAIDefaultPatrolSettings DefaultPatrolSettings;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft AI") TArray<FAircraftAIRunway> Runways;
    UPROPERTY(BlueprintReadOnly, Transient, Category="Aircraft AI") FAircraftAIStatus Status;
    /** Rejections remain inspectable even while idle, without replacing an active mission's status. */
    UPROPERTY(BlueprintReadOnly, Transient, Category="Aircraft AI|Diagnostics") FString LastCommandRejection;
    UPROPERTY(BlueprintReadOnly, Transient, Category="Aircraft AI|Diagnostics") FAircraftAIHazard LastCommandHazard;
    /** Current overlay text, readable in Blueprint/Details when drawing or periodic diagnostics are enabled. No control decisions depend on it. */
    UPROPERTY(BlueprintReadOnly, Transient, Category="Aircraft AI|Diagnostics") FString DebugText;
    /** Events are delivered at the end of the next component tick, with committed target snapshots. */
    UPROPERTY(BlueprintAssignable, Category="Aircraft AI", meta=(DisplayName="On Landing Mission")) FAircraftAIRunwayMissionEvent OnLandingMission;
    UPROPERTY(BlueprintAssignable, Category="Aircraft AI", meta=(DisplayName="On Take-Off Mission")) FAircraftAIRunwayMissionEvent OnTakeOffMission;
    UPROPERTY(BlueprintAssignable, Category="Aircraft AI", meta=(DisplayName="On Patrol Mission")) FAircraftAIPatrolMissionEvent OnPatrolMission;
    UPROPERTY(BlueprintAssignable, Category="Aircraft AI", meta=(DisplayName="On Fly Location Mission")) FAircraftAIFlyLocationMissionEvent OnFlyLocationMission;
    UPROPERTY(BlueprintAssignable, Category="Aircraft AI", meta=(DisplayName="On Formation Mission")) FAircraftAIFormationMissionEvent OnFormationMission;
    UPROPERTY(BlueprintAssignable, Category="Aircraft AI") FAircraftAIEvent OnMissionFailed;
    UPROPERTY(BlueprintAssignable, Category="Aircraft AI") FAircraftAIEvent OnSafetyChanged;
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI") FAircraftAICommandResult TakeOff(FName RunwayName);
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI", meta=(DisplayName="Fly to a Location")) FAircraftAICommandResult FlyToLocation(FVector WorldLocation, float TargetAirspeed);
    /** Continuous airborne task. Ranges are 3D root separation in metres; captures entry side/angle at their midpoint. */
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI") FAircraftAICommandResult FlyInFormation(AActor* TargetActor, float MinimumRangeM, float MaximumRangeM);
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI") FAircraftAICommandResult PatrolAirspace(FAircraftAIAirspace Airspace);
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI") FAircraftAICommandResult LandAtRunway(FName RunwayName);
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI") FAircraftAICommandResult LandAtClosestRunway();
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI") FAircraftAICommandResult GoAround();
    UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category="Aircraft AI") void ReleaseAIControl();
    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
protected:
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
private:
    friend struct FAircraftAITestAccess;
    UPROPERTY(Transient) TWeakObjectPtr<UAircraftComponent> Movement;
    UPROPERTY(Transient) TWeakObjectPtr<UFixedWingFlightConfig> CachedFlightConfiguration;
    FVector FormationPositionM = FVector::ZeroVector, FormationVelocityMps = FVector::ZeroVector;
    FVector FormationHeading = FVector::ForwardVector;
    float FormationHeadingRate = 0.f, FormationUnmatchableSeconds = 0.f;
    FVector FormationRecoverySides = FVector::ZeroVector; // Signed active radial/azimuth/height recovery, cleared on interior capture.
    float FormationTargetVerticalMps = 0.f, FormationFollowerVerticalMps = 0.f;
    bool bFormationFollowerSampleValid = false;
    FVector FormationAccelerationMps2 = FVector::ZeroVector;
    float FormationHeadingAcceleration = 0.f;
    bool bFormationSampleValid = false, bFormationMatchable = true, bFormationDerivativeReady = false, bFormationJoined = false;
    bool SampleFormationTarget(AActor* Target, FAircraftAIFormationMotion& Motion, FString& Reason) const;
    bool RefreshFormationTarget(float Dt, FString& Reason);
    void ClearFormation();
    void BreakFormation(const FString& Reason);
    void UpdateFormation(const FAircraftAIObservation& O, FAircraftAIGuidance& G, float Dt = 0.f);
    bool UpdateFormationTimeout(const FAircraftAIObservation& O, float Dt, FAircraftAIGuidance& G);
    FName PendingTakeoffRunway;
    bool bPendingTakeoffValidated = false;
    double PendingTakeoffStartWorldSeconds = 0;
    mutable bool bHasReceivedFreshFlightTelemetry = false;
    FAircraftAIRunway ActiveRunway;
    FAircraftAIAirspace ActiveAirspace;
    float ActiveRunwayOffsetM = 0.f;
    FVector RunwayThreshold = FVector::ZeroVector, RunwayDirection = FVector::ForwardVector;
    FVector HoldCenter = FVector::ZeroVector, WindMps = FVector::ZeroVector;
    FVector DirectIntegral = FVector::ZeroVector;
    FVector RateIntegral = FVector::ZeroVector;
    bool bGroundPitchMemory = false;
    TArray<FVector> Route;
    TArray<FAircraftAITrajectoryPoint> RequestedPrediction, SelectedPrediction;
    double PredictionWorldSeconds = -1;
    bool bRequestedPredictionClear = false, bSelectedPredictionClear = false;
    bool bScreenDebugVisible = false;
    FString PredictionPurpose;
    float FormationPowerIntegral = 0.f;
    bool bFormationPowerActive = false;
    float LastThrottle = 0.f;
    bool bThrottleHandoffPending = false;
    bool bPositivePitchSaturated = false, bFlightPathRecovery = false;
    float SpeedIntegral = 0.f, PhaseSeconds = 0.f, AirborneSeconds = 0.f;
    float PlanningElapsed = 0.f, EscapeSeconds = 0.f, EscapeBank = 0.f, EscapeClimb = 0.f;
    float GearDownSeconds = 0.f, StoppedSeconds = 0.f;
    FVector PreviousNavigationPositionM = FVector::ZeroVector;
    bool bHasNavigationSample = false, bHasDepartureDatum = false;
    float FlareInitialSinkMps = 0.f;
    FString DepartureCorridorReason;
    FAircraftAIHazard DepartureCorridorHazard;
    float DepartureWorldAltitudeM = 0.f, CruiseWorldAltitudeM = 0.f;
    float DiagnosticElapsed = 0.f;
    int64 LastEpoch = 0, LastRevision = 0;
    mutable int64 ObservedPacketEpoch = 0, ObservedPacketStep = 0;
    mutable double LastFlightSeenWorldSeconds = -1000.0;
    double LastWarningSeconds = -1000.0;
    FString LastWarningReason;
    FString RouteFailureReason;
    FAircraftAIHazard RouteFailureHazard;
    bool bOwnsControl = false, bCompletionSent = false, bFailureSent = false, bWindValid = false;
    bool bResumeLanding = false;
    bool bDefaultBehaviorActive = false, bDefaultBehaviorArmed = true, bDefaultPatrolAnchored = false;
    bool bResumeWhenSensorsRecover = false;
    EAircraftAIPhase ResumeMissionPhase = EAircraftAIPhase::Idle;
    FVector DefaultPatrolAnchorM = FVector::ZeroVector;
    float DefaultPatrolAltitudeM = 0.f, MissionRetryElapsed = 0.f;
    bool bPublishedMissionSuspended = false;
    FName LastControlLawEntry;
    FGuid LastProviderId;
    mutable TSharedPtr<FAircraftAIPilotModel> CachedNativePilotModel;
    uint32 MissionSerial = 0;
    FAircraftAIMissionNotification ActiveMission;
    TArray<FAircraftAIMissionNotification> MissionNotifications;
    int64 NextMissionId = 0;
    bool bMissionStarted = false, bMissionCompleted = false, bPublishingMissionEvents = false, bEndingPlay = false;
    EAircraftAIPhase PublishedMissionPhase = EAircraftAIPhase::Idle;
    EAircraftAISafety PublishedMissionSafety = EAircraftAISafety::None;
    bool bPublishedLandingCorrection = false;
    float LandingCorrectionSeconds = 0, LandingCorrectionBank = 0, LandingCorrectionClimb = 0;
    void CommitMission(EAircraftAIMissionKind Kind, bool bStarted, AActor* FormationTarget = nullptr, float MinimumRangeM = 0.f, float MaximumRangeM = 0.f);
    void CancelMission();
    void QueueMissionEvent(EAIMissionState State);
    void PublishMissionUpdate();
    void FlushMissionEvents();
#if WITH_DEV_AUTOMATION_TESTS
    TFunction<void(const FAircraftAIMissionNotification&)> MissionEventObserver;
#endif
    bool ResolveMovement(FString& Reason);
    bool HasFreshFlightTelemetry() const;
    bool Observe(FAircraftAIObservation& Out, FString& Reason) const;
    void EnterDefaultBehavior(const FString& Reason, EAircraftAIPhase Phase = EAircraftAIPhase::AwaitingValidAircraft);
    bool DefaultGuidance(const FAircraftAIObservation& O, float Dt, FAircraftAIGuidance& G, FString& Reason);
    bool ResumeMission(const FAircraftAIObservation& O, FString& Reason);
    bool ValidateMission(const FAircraftAIObservation& O, FString& Reason) const;
    void StopForInvalidAircraft();
    FAircraftAICommandResult Prepare(FAircraftAIObservation& Out, bool bAllowStartupWait = false);
    FAircraftAICommandResult Reject(const FString& Reason, const FAircraftAIHazard* Hazard = nullptr);
    void Warn(const FString& Reason);
    void Acquire(EAircraftAIPhase Phase, const FAircraftAIObservation& O);
    void SetPhase(EAircraftAIPhase Phase);
    void Fail(const FString& Reason);
    void Complete();
    bool ValidateRunways(FString& Reason) const;
    bool SelectRunway(const FAircraftAIRunway& R, bool bTakeoff, const FAircraftAIObservation& O,
        bool& bReverse, FString& Reason, FAircraftAIHazard* Hazard = nullptr) const;
    void ActivateRunway(const FAircraftAIRunway& R, bool bReverse, float LateralOffsetM = 0.f);
    bool IsRunwayCorridorClear(const FAircraftAIRunway& R, bool bReverse, bool bApproach, float MinimumAlongM = 0.f,
        FString* Reason = nullptr, FAircraftAIHazard* Hazard = nullptr, float LateralOffsetM = 0.f) const;
    bool BuildRoute(const FAircraftAIObservation& O, const FVector& Goal);
    bool FindArrivalRoute(const FAircraftAIObservation& O,const FVector& Gate,const FVector& Direction,
        TArray<FVector>& Points,FString& Reason,FAircraftAIHazard& Hazard) const;
    bool BuildArrivalRoute(const FAircraftAIObservation& O,const FVector& Gate,const FVector& Direction);
    void UpdateMission(const FAircraftAIObservation& O, float Dt, FAircraftAIGuidance& G);
    void UpdateSafety(const FAircraftAIObservation& O, float Dt, FAircraftAIGuidance& G);
    void Dispatch(const FAircraftAIObservation& O, float Dt, const FAircraftAIGuidance& G);
    void UpdateDevices(const FAircraftAIObservation& O, const FAircraftAIGuidance& G);
    bool RetractionHeight(const FAircraftAIObservation& O, float& HeightM) const;
    void Neutralize();
    void DrawLiveDebug(const FAircraftAIObservation* Observation = nullptr);
    void ClearPredictionDebug();
    void ClearDebugText();
};
