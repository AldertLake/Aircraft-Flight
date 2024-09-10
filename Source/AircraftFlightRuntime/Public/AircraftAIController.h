// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Discord:  https://discord.gg/QpPPfh6WVn
// ---------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "AircraftAIController.generated.h"

class UAircraftComponent;
class USkeletalMeshComponent;
class AActor;

DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnRequestFlareSignature);
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnFireGunSignature);
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnStartFireGunSignature);
DECLARE_DYNAMIC_MULTICAST_DELEGATE(FOnStopFireGunSignature);
DECLARE_DYNAMIC_MULTICAST_DELEGATE_OneParam(FOnLaunchHeatSeekerSignature, AActor*, TargetActor);

/**
 * Top-level operational states for the Combat AI.
 */
UENUM(BlueprintType)
enum class EAircraftAIState : uint8
{
	Takeoff     UMETA(DisplayName = "Takeoff"),
	ClimbOut    UMETA(DisplayName = "Climb Out"),
	Engage      UMETA(DisplayName = "Engage Target"),
	EvadeGround UMETA(DisplayName = "Evade Ground")
};

/**
 * Basic Fighter Maneuvers (BFM) tactical maneuvers during combat engagement.
 */
UENUM(BlueprintType)
enum class EBFMManeuver : uint8
{
	Pursuit           UMETA(DisplayName = "Positional Pursuit"),
	LeadGunRun        UMETA(DisplayName = "Lead Gun Run"),
	HighYoYo          UMETA(DisplayName = "High Yo-Yo"),
	LowYoYo           UMETA(DisplayName = "Low Yo-Yo"),
	MissileStandoff   UMETA(DisplayName = "Missile Standoff"),
	DefensiveScissors UMETA(DisplayName = "Defensive Scissors"),
	DefensiveBreak    UMETA(DisplayName = "Defensive Break Turn"),
	Disengage         UMETA(DisplayName = "Disengage / Out of Ammo")
};

/**
 * Ace-Level Combat AI & BFM Flight Controller Component.
 * Implements 3-Axis Critically Damped PD flight controls with rate feedback,
 * 3D ballistic intercept prediction with gravity compensation,
 * 5-ray predictive GCAS terrain avoidance, and tactical energy management.
 */
UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class AIRCRAFTFLIGHTRUNTIME_API UAircraftAIController : public UActorComponent
{
	GENERATED_BODY()

public:	
	UAircraftAIController();

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

public:	
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	// ── State & Maneuver ──────────────────────────────────────────────────────

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AI Flight|State")
	EAircraftAIState CurrentState = EAircraftAIState::Takeoff;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AI Flight|State")
	EBFMManeuver CurrentManeuver = EBFMManeuver::Pursuit;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Target")
	TObjectPtr<AActor> CurrentTargetActor = nullptr;

	/** Assigns a new hostile target to engage. Halts gun fire if target changes. */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Target")
	void SetHostileTarget(AActor* NewTarget);

	/** Clears the hostile target. AI resumes forward cruising flight. */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Target")
	void ClearHostileTarget();

	/** Returns the currently assigned hostile target actor. */
	UFUNCTION(BlueprintPure, Category = "AI Flight|Target")
	AActor* GetHostileTarget() const { return CurrentTargetActor; }

	// ── Flight & BFM Parameters ───────────────────────────────────────────────

	/** Ideal corner speed for maximum sustained turn rate (m/s) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Energy", meta = (ClampMin = "50.0", ClampMax = "350.0"))
	float CornerSpeed_ms = 175.0f;

	/** The distance behind the target the AI attempts to maintain during pursuit (in cm) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Engage")
	float EngagementDistance = 15000.0f; // 150 meters

	/** Multiplier for how far ahead of the target to aim based on its velocity */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Engage")
	float TargetLeadPrediction = 1.0f;

	/** Airspeed required before rotating/pulling up on takeoff (m/s) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Takeoff")
	float TakeoffSpeed = 75.0f;

	/** Target altitude (cm AGL) required to complete climb out and transition to combat */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Takeoff")
	float ClimbOutAltitude = 15000.0f; // 150 meters AGL

	// ── GCAS Safety Parameters ────────────────────────────────────────────────

	/** Absolute minimum safe radar altitude (cm AGL) before triggering evasive pullout */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Safety")
	float MinimumSafeAltitude = 10000.0f; // 100 meters AGL

	/** Maximum lookahead distance for GCAS terrain scanning rays (in cm) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Safety")
	float GCASLookaheadDistance = 250000.0f; // 2.5 km

	/** Dynamic lookahead time factor (seconds): Lookahead = Speed * GCASLookaheadTime */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Safety", meta = (ClampMin = "1.0", ClampMax = "10.0"))
	float GCASLookaheadTime = 3.5f;

	/** Maximum expected pullout G-load for kinematic radius calculation */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Safety", meta = (ClampMin = "2.0", ClampMax = "12.0"))
	float GCASPulloutMaxG = 6.0f;

	// ── PD Flight Controller Gains ────────────────────────────────────────────

	/** Proportional gain for Pitch axis */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|PD Gains", meta = (ClampMin = "0.001", ClampMax = "1.0"))
	float PitchKp = 0.035f;

	/** Derivative (rate damping) gain for Pitch axis */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|PD Gains", meta = (ClampMin = "0.0", ClampMax = "0.5"))
	float PitchKd = 0.012f;

	/** Proportional gain for Roll axis */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|PD Gains", meta = (ClampMin = "0.001", ClampMax = "1.0"))
	float RollKp = 0.025f;

	/** Derivative (rate damping) gain for Roll axis */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|PD Gains", meta = (ClampMin = "0.0", ClampMax = "0.5"))
	float RollKd = 0.008f;

	/** Proportional gain for Yaw axis */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|PD Gains", meta = (ClampMin = "0.001", ClampMax = "1.0"))
	float YawKp = 0.020f;

	/** Derivative (rate damping) gain for Yaw axis */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|PD Gains", meta = (ClampMin = "0.0", ClampMax = "0.5"))
	float YawKd = 0.006f;

	/** Additional pitch up back-pressure applied during steep bank turns to maintain altitude */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|PD Gains", meta = (ClampMin = "0.0", ClampMax = "2.0"))
	float TurnGCompensation = 0.45f;

	// ── Weapons & Ballistics ──────────────────────────────────────────────────

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	FName MuzzleSocketName = "Muzzle";

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	int32 BulletsCount = 511;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	int32 MissilesCount = 3;

	/** Projectile muzzle speed in cm/s (e.g., 105000.0 cm/s = 1050 m/s for 20mm M61 Vulcan) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float BulletSpeed = 105000.0f;

	/** Aerodynamic drag deceleration coefficient matching weapon system (dv/dt = -Cd * v^2) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float BulletDragCoefficient = 0.00002f;

	/** Gravity scale multiplier applied to bullet trajectory drop */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float BulletGravityScale = 1.0f;

	/** Maximum projectile flight lifetime before expiration in seconds */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float BulletLifespan = 4.0f;

	/** Gun rate of fire in rounds per minute */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float RateOfFireRPM = 6000.0f;

	/** Maximum effective gun engagement range in cm (e.g. 150000.0 cm = 1.5 km) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float GunEffectiveRange = 150000.0f;

	/** Maximum allowable aim angle error (in degrees) to open gun fire */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float GunAccuracyDegrees = 3.0f;

	/** Minimum range for launching heat-seeker missiles (cm) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float MissileMinRange = 100000.0f; // 1 km

	/** Maximum range for launching heat-seeker missiles (cm) */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float MissileMaxRange = 500000.0f; // 5 km

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Weapons")
	float MissileCooldownTime = 10.0f;

	/** True while the AI is actively holding the gun trigger down */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AI Flight|Weapons")
	bool bIsFiringGun = false;

	/** Stops continuous gun firing stream and broadcasts OnStopFireGun */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Weapons")
	void StopFiringGun();

	// ── Defenses ──────────────────────────────────────────────────────────────

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Defenses")
	float MissileThreatMinDistance = 5000.0f; // 50m

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Defenses")
	float MissileThreatMaxDistance = 500000.0f; // 5km

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Defenses")
	float MissileThreatConeAngle = 15.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Defenses")
	float FlareCooldownTime = 2.0f;

	// ── Debug Telemetry ───────────────────────────────────────────────────────

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI Flight|Debug")
	bool bShowDebugTraces = false;

	// ── Delegates ─────────────────────────────────────────────────────────────

	UPROPERTY(BlueprintAssignable, Category = "AI Flight|Defenses")
	FOnRequestFlareSignature OnRequestFlare;

	/** Triggered when the AI requests continuous gun firing to start */
	UPROPERTY(BlueprintAssignable, Category = "AI Flight|Weapons")
	FOnStartFireGunSignature OnStartFireGun;

	/** Triggered when the AI stops continuous gun firing */
	UPROPERTY(BlueprintAssignable, Category = "AI Flight|Weapons")
	FOnStopFireGunSignature OnStopFireGun;

	/** Legacy per-fire delegate retained for backwards compatibility */
	UPROPERTY(BlueprintAssignable, Category = "AI Flight|Weapons")
	FOnFireGunSignature OnFireGun;

	UPROPERTY(BlueprintAssignable, Category = "AI Flight|Weapons")
	FOnLaunchHeatSeekerSignature OnLaunchHeatSeeker;

	// ── Public Helper API ─────────────────────────────────────────────────────

	/**
	 * Critically damped 3-axis flight control with angular rate feedback.
	 * Computes decoupled lift-vector bank tracking, pitch pull, turn-G compensation, and yaw coordination.
	 */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Control")
	void ApplyPDControl(const FVector& DesiredDirection, float DeltaTime, bool bEnergyManagement = true);

	/** Backwards-compatible alias for ApplyPDControl */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Control")
	void ApplyBankAndPull(FVector DesiredDirection, float DeltaTime, bool bEnergyManagement = true);

	/** Levels the aircraft wings and pitch attitude */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Control")
	void MaintainLevelFlight(float DeltaTime);

	/**
	 * Exact 3D Ballistic Intercept Predictor with 4-pass fixed-point iteration,
	 * projectile muzzle velocity, own velocity inheritance, analytical aerodynamic drag deceleration,
	 * target acceleration, and gravity drop compensation.
	 */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Ballistics")
	bool CalculateBallisticLeadIntercept(
		const FVector& MuzzleLoc,
		const FVector& OwnVel,
		const FVector& TargetLoc,
		const FVector& TargetVel,
		const FVector& TargetAccel,
		float BulletMuzzleSpeed,
		float GravityZ,
		FVector& OutInterceptPoint,
		FVector& OutAimDirection,
		float& OutTimeOfFlight,
		float DragCoeff = 0.00002f,
		float MaxLifespan = 4.0f);

	/**
	 * Scans 5 forward/lateral/down rays for predictive Ground Collision Avoidance (GCAS).
	 * Calculates kinematic minimum pullout radius and blended escape normal.
	 */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Safety")
	bool ScanGCASMultiRay(float DeltaTime, FVector& OutEscapeNormal);

	/** Returns ground clearance / radar altitude in cm */
	UFUNCTION(BlueprintCallable, Category = "AI Flight|Safety")
	float GetRadarAltitude();

private:
	UPROPERTY()
	TObjectPtr<UAircraftComponent> FlightComp = nullptr;

	UPROPERTY()
	TObjectPtr<USkeletalMeshComponent> AircraftMesh = nullptr;

	float StateTimer = 0.0f;
	float ManeuverTimer = 0.0f;
	float CachedRadarAltitude = 100000.0f;
	float CurrentFlareCooldown = 0.0f;
	float CurrentMissileCooldown = 0.0f;

	// Defensive scissors oscillation state
	float ScissorsRollTimer = 0.0f;
	float ScissorsDirection = 1.0f;

	// Target kinematics tracking
	FVector PreviousTargetVelocity = FVector::ZeroVector;
	FVector TargetAcceleration = FVector::ZeroVector;

	// Cached GCAS escape normal
	FVector CachedEscapeNormal = FVector::UpVector;
	bool bGCASWarning = false;

	// State execution functions
	void ProcessStateTakeoff(float DeltaTime);
	void ProcessStateClimbOut(float DeltaTime);
	void ProcessStateEngage(float DeltaTime);
	void ProcessStateEvadeGround(float DeltaTime);

	// Subsystems
	void CheckGroundCollision(float DeltaTime);
	void CheckDefenses(float DeltaTime);
	void CheckWeapons(float DeltaTime);
	void ManageEnergyAndThrottle(float DesiredSpeedMS, float ClosureRate, bool bInHardTurn, float DeltaTime);

	// BFM Maneuver selection & execution
	EBFMManeuver EvaluateBFMManeuver(float DistToTarget, float ClosureRate, const FVector& LocalTargetDir, float DeltaTime);
	void ExecuteBFMManeuver(EBFMManeuver Maneuver, float DeltaTime);

	// Debug rendering
	void DrawDebugTelemetry(
		float DeltaTime,
		const FVector& MuzzleLoc,
		const FVector& InterceptLoc,
		const FVector& AimDir,
		float AimErrorDeg,
		float ClosureRate,
		float DistToTarget,
		bool bFiring);
};
