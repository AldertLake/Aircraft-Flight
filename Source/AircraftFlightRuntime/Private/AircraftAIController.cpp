// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Discord:  https://discord.gg/QpPPfh6WVn
// ---------------------------------------------------

#include "AircraftAIController.h"
#include "AircraftComponent.h"
#include "Kismet/GameplayStatics.h"
#include "GameFramework/Actor.h"
#include "GameFramework/Pawn.h"
#include "Engine/World.h"
#include "Engine/Engine.h"
#include "DrawDebugHelpers.h"
#include "Components/SkeletalMeshComponent.h"
#include "CollisionQueryParams.h"

UAircraftAIController::UAircraftAIController()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
}

void UAircraftAIController::BeginPlay()
{
	Super::BeginPlay();

	FlightComp = GetOwner() ? GetOwner()->FindComponentByClass<UAircraftComponent>() : nullptr;
	if (!FlightComp)
	{
		UE_LOG(LogTemp, Warning, TEXT("AircraftAIController: Could not find UAircraftComponent on owner!"));
	}

	AircraftMesh = GetOwner() ? GetOwner()->FindComponentByClass<USkeletalMeshComponent>() : nullptr;
	if (!AircraftMesh && FlightComp)
	{
		AircraftMesh = FlightComp->GetMesh();
	}

	if (IsValid(CurrentTargetActor))
	{
		PreviousTargetVelocity = CurrentTargetActor->GetVelocity();
	}

	// Initialize state safely based on initial aircraft contact
	if (FlightComp && !FlightComp->GetFlightAeroOutput().bHasGroundContact)
	{
		CurrentState = EAircraftAIState::Engage;
	}
	else
	{
		CurrentState = EAircraftAIState::Takeoff;
	}

	StateTimer = 0.0f;
	ManeuverTimer = 0.0f;
	ScissorsRollTimer = 0.0f;
	ScissorsDirection = 1.0f;
	CurrentFlareCooldown = 0.0f;
	CurrentMissileCooldown = 0.0f;
	bIsFiringGun = false;
	CachedEscapeNormal = FVector::UpVector;
	bGCASWarning = false;

	StopFiringGun();
}

void UAircraftAIController::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	StopFiringGun();
	Super::EndPlay(EndPlayReason);
}

void UAircraftAIController::SetHostileTarget(AActor* NewTarget)
{
	if (CurrentTargetActor != NewTarget)
	{
		StopFiringGun();
	}

	CurrentTargetActor = NewTarget;

	if (IsValid(CurrentTargetActor))
	{
		PreviousTargetVelocity = CurrentTargetActor->GetVelocity();
		TargetAcceleration = FVector::ZeroVector;
	}
	else
	{
		TargetAcceleration = FVector::ZeroVector;
	}
}

void UAircraftAIController::ClearHostileTarget()
{
	StopFiringGun();
	CurrentTargetActor = nullptr;
	TargetAcceleration = FVector::ZeroVector;
}

void UAircraftAIController::StopFiringGun()
{
	if (bIsFiringGun)
	{
		bIsFiringGun = false;
		OnStopFireGun.Broadcast();
	}
}

void UAircraftAIController::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!FlightComp || !GetOwner())
	{
		return;
	}

	// Always ensure aircraft engine master switch is energized
	FlightComp->SetEngineToggleInput(true);

	// Target kinematics tracking (Velocity & Smoothed Acceleration)
	if (IsValid(CurrentTargetActor))
	{
		const FVector CurrentTargetVel = CurrentTargetActor->GetVelocity();
		if (DeltaTime > 0.0001f)
		{
			FVector RawTargetAccel = (CurrentTargetVel - PreviousTargetVelocity) / DeltaTime;
			// Clamp target acceleration to realistic fighter physical envelope (max 12 Gs)
			constexpr float MaxTargetAccel = 12.0f * 980.665f; // cm/s^2
			RawTargetAccel = RawTargetAccel.GetClampedToMaxSize(MaxTargetAccel);
			TargetAcceleration = FMath::VInterpTo(TargetAcceleration, RawTargetAccel, DeltaTime, 8.0f);
		}
		PreviousTargetVelocity = CurrentTargetVel;
	}
	else
	{
		StopFiringGun();
		TargetAcceleration = FVector::ZeroVector;
	}

	// Update timers
	StateTimer += DeltaTime;
	ManeuverTimer += DeltaTime;

	if (CurrentFlareCooldown > 0.0f)
	{
		CurrentFlareCooldown -= DeltaTime;
	}
	if (CurrentMissileCooldown > 0.0f)
	{
		CurrentMissileCooldown -= DeltaTime;
	}

	// Cache radar altitude once per tick
	CachedRadarAltitude = GetRadarAltitude();

	// Check missile threats and deploy countermeasures
	CheckDefenses(DeltaTime);

	// Multi-cone GCAS safety scan
	CheckGroundCollision(DeltaTime);

	// Execute high-level state machine
	switch (CurrentState)
	{
		case EAircraftAIState::Takeoff:
			ProcessStateTakeoff(DeltaTime);
			break;

		case EAircraftAIState::ClimbOut:
			ProcessStateClimbOut(DeltaTime);
			break;

		case EAircraftAIState::Engage:
			ProcessStateEngage(DeltaTime);
			CheckWeapons(DeltaTime);
			break;

		case EAircraftAIState::EvadeGround:
			ProcessStateEvadeGround(DeltaTime);
			break;
	}
}

// =============================================================================
//  SYSTEM 1: CRITICALLY DAMPED 3-AXIS PD FLIGHT CONTROLLER
// =============================================================================

void UAircraftAIController::ApplyPDControl(const FVector& DesiredDirection, float DeltaTime, bool bEnergyManagement)
{
	if (!FlightComp || !GetOwner())
	{
		return;
	}

	FVector ClampedDesiredDir = DesiredDirection;
	if (ClampedDesiredDir.IsNearlyZero(0.001f))
	{
		ClampedDesiredDir = GetOwner()->GetActorForwardVector();
	}
	else
	{
		ClampedDesiredDir.Normalize();
	}

	// Transform desired world direction vector into aircraft body coordinates
	// Local coordinates: +X = Forward, +Y = Right, +Z = Up
	const FTransform ActorTransform = GetOwner()->GetActorTransform();
	const FVector LocalDesired = ActorTransform.InverseTransformVector(ClampedDesiredDir);

	// Read angular rate feedback directly from physics simulation
	FVector BodyAngVelDeg = FVector::ZeroVector;
	if (AircraftMesh && AircraftMesh->IsSimulatingPhysics())
	{
		const FVector WorldAngVelDeg = AircraftMesh->GetPhysicsAngularVelocityInDegrees();
		BodyAngVelDeg = ActorTransform.InverseTransformVector(WorldAngVelDeg);
	}

	// ── 1. ROLL CHANNEL (Decoupled Lift-Vector Bank Tracking) ─────────────────
	// Compute the roll angle needed to place DesiredDirection in the aircraft's pitch-up plane
	const float TargetBankRad = FMath::Atan2(LocalDesired.Y, LocalDesired.Z);
	const float BankErrorDeg = FMath::RadiansToDegrees(TargetBankRad);

	// Dampen roll authority near boresight to eliminate rapid roll-reversal oscillations
	const float ProjectionSize = FMath::Sqrt(LocalDesired.Y * LocalDesired.Y + LocalDesired.Z * LocalDesired.Z);
	const float RollScale = FMath::Clamp(ProjectionSize * 4.0f, 0.05f, 1.0f);

	// Polarity: SetRollInput(+1.0f) = Roll LEFT, SetRollInput(-1.0f) = Roll RIGHT.
	// Positive BankErrorDeg (target to the right) requires negative roll command.
	// BodyAngVelDeg.X is positive for rightward roll; adding (BodyAngVelDeg.X * RollKd) opposes rightward rate.
	float RollInput = (-BankErrorDeg * RollKp + BodyAngVelDeg.X * RollKd) * RollScale;

	// Inverted flight handling: If target is below and behind, roll into the slice turn
	if (LocalDesired.X < 0.0f && LocalDesired.Z < 0.0f)
	{
		RollInput = (LocalDesired.Y >= 0.0f) ? -1.0f : 1.0f;
	}

	// ── 2. PITCH CHANNEL (Elevation Pull with Turn-G Compensation) ─────────────
	// Compute pitch angle error in the forward-vertical plane
	float PitchAngleRad = FMath::Atan2(LocalDesired.Z, FMath::Max(LocalDesired.X, 0.05f));
	float PitchErrorDeg = FMath::RadiansToDegrees(PitchAngleRad);

	// If target is behind our 3-9 line, command maximum hard pitch-up into the turn
	if (LocalDesired.X < 0.0f)
	{
		PitchErrorDeg = (LocalDesired.Z >= 0.0f) ? 80.0f : -80.0f;
	}

	// Polarity: SetPitchInput(-1.0f) = Pitch UP (Climb), SetPitchInput(+1.0f) = Pitch DOWN (Dive).
	// Positive PitchErrorDeg (target above nose) requires negative pitch command.
	// BodyAngVelDeg.Y is negative for pitch-up rate; subtracting (BodyAngVelDeg.Y * PitchKd) opposes pitch-up rate.
	float PitchInput = -PitchErrorDeg * PitchKp - BodyAngVelDeg.Y * PitchKd;

	// Turn-G Altitude Compensation:
	// As bank angle increases, the vertical lift vector decreases by cos(bank).
	// Add pitch-up back-pressure proportional to sin^2(bank) when tracking forward targets.
	const float CosBank = FMath::Clamp(static_cast<float>(FVector::DotProduct(GetOwner()->GetActorUpVector(), FVector::UpVector)), -1.0f, 1.0f);
	const float BankAngleRad = FMath::Acos(CosBank);
	const float BankFactor = FMath::Sin(BankAngleRad);

	if (LocalDesired.X > 0.0f && BankFactor > 0.1f)
	{
		PitchInput -= TurnGCompensation * (BankFactor * BankFactor);
	}

	// ── 3. YAW CHANNEL (Coordination & Boresight Fine Tuning) ──────────────────
	// Polarity: SetYawInput(+1.0f) = Yaw RIGHT, SetYawInput(-1.0f) = Yaw LEFT.
	const float YawAngleRad = FMath::Atan2(LocalDesired.Y, FMath::Max(LocalDesired.X, 0.1f));
	const float YawErrorDeg = FMath::RadiansToDegrees(YawAngleRad);

	// BodyAngVelDeg.Z is negative for rightward yaw rate; adding (BodyAngVelDeg.Z * YawKd) provides rate damping.
	float YawInput = YawErrorDeg * YawKp + BodyAngVelDeg.Z * YawKd;

	// Coordinate turns by countering sideslip (beta)
	const float SideslipDeg = FlightComp->GetFlightAeroOutput().SideslipAngle_Degrees;
	YawInput -= SideslipDeg * 0.03f;

	// ── 4. ENERGY & ALTITUDE PROTECTION ───────────────────────────────────────
	if (bEnergyManagement)
	{
		const float AirspeedMS = FlightComp->GetFlightAeroOutput().Airspeed_ms;

		// Stall prevention: relax pitch stick if airspeed drops near stall boundary
		if (AirspeedMS < TakeoffSpeed * 1.35f)
		{
			PitchInput *= 0.5f;
		}

		// Low altitude dive restriction
		if (CachedRadarAltitude < ClimbOutAltitude * 1.5f)
		{
			if (PitchInput > 0.0f)
			{
				PitchInput = 0.0f; // Disallow commanded dives near terrain
			}

			// Force wings level if inverted close to ground
			if (CosBank < 0.0f)
			{
				const float RightDotUp = static_cast<float>(FVector::DotProduct(GetOwner()->GetActorRightVector(), FVector::UpVector));
				RollInput = -FMath::Clamp(RightDotUp * 3.0f, -1.0f, 1.0f);
			}
		}
	}

	// Clamp all final control surface inputs to standard physical bounds [-1.0, 1.0]
	RollInput = FMath::Clamp(RollInput, -1.0f, 1.0f);
	PitchInput = FMath::Clamp(PitchInput, -1.0f, 1.0f);
	YawInput = FMath::Clamp(YawInput, -1.0f, 1.0f);

	FlightComp->SetRollInput(RollInput);
	FlightComp->SetPitchInput(PitchInput);
	FlightComp->SetYawInput(YawInput);
}

void UAircraftAIController::ApplyBankAndPull(FVector DesiredDirection, float DeltaTime, bool bEnergyManagement)
{
	ApplyPDControl(DesiredDirection, DeltaTime, bEnergyManagement);
}

void UAircraftAIController::MaintainLevelFlight(float DeltaTime)
{
	if (!FlightComp || !GetOwner())
	{
		return;
	}

	const FVector RightVec = GetOwner()->GetActorRightVector();
	const float BankError = static_cast<float>(FVector::DotProduct(RightVec, FVector::UpVector));

	// If RightVec points UP (BankError > 0), aircraft is banked LEFT. Roll RIGHT (-1)
	float RollInp = -FMath::Clamp(BankError * 3.0f, -1.0f, 1.0f);

	// Inverted flight recovery
	if (FVector::DotProduct(GetOwner()->GetActorUpVector(), FVector::UpVector) < 0.0f)
	{
		RollInp = (BankError >= 0.0f) ? -1.0f : 1.0f;
	}

	const FVector ForwardVec = GetOwner()->GetActorForwardVector();
	const float PitchError = static_cast<float>(FVector::DotProduct(ForwardVec, FVector::UpVector));

	// If ForwardVec points UP (PitchError > 0), pitch DOWN (+1)
	const float PitchInp = FMath::Clamp(PitchError * 2.5f, -1.0f, 1.0f);

	FlightComp->SetRollInput(RollInp);
	FlightComp->SetPitchInput(PitchInp);
	FlightComp->SetYawInput(0.0f);
}

// =============================================================================
//  SYSTEM 2: EXACT 3D BALLISTIC INTERCEPT PREDICTOR
// =============================================================================

bool UAircraftAIController::CalculateBallisticLeadIntercept(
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
	float DragCoeff,
	float MaxLifespan)
{
	if (BulletMuzzleSpeed <= 100.0f)
	{
		OutInterceptPoint = TargetLoc;
		OutAimDirection = (TargetLoc - MuzzleLoc).GetSafeNormal();
		OutTimeOfFlight = 0.0f;
		return false;
	}

	const FVector GravityVec(0.0f, 0.0f, GravityZ);
	const FVector RelPos = TargetLoc - MuzzleLoc;
	const float InitialDist = RelPos.Size();

	// Initial time-of-flight estimation based on initial distance
	float TimeOfFlight = InitialDist / BulletMuzzleSpeed;

	// 4-pass fixed-point iteration with exact aerodynamic drag deceleration & gravity drop
	// Drag model matches weapon simulation: dv/dt = -Cd * v^2
	// Integrated path length: s(t) = (1/Cd) * ln(1 + Cd * Vb * t) -> Inverse: t = (exp(Cd * s) - 1) / (Cd * Vb)
	for (int32 Iter = 0; Iter < 4; ++Iter)
	{
		// Target future position: P_t(T) = TargetLoc + TargetVel * T + 0.5 * TargetAccel * T^2
		const FVector PredTargetPos = TargetLoc + (TargetVel * TimeOfFlight) + (0.5f * TargetAccel * TimeOfFlight * TimeOfFlight);

		// Projectile displacement required from muzzle in own aircraft's moving inertial frame:
		// Displacement(T) = PredTargetPos - MuzzleLoc - (OwnVel * T) - (0.5 * GravityVec * T^2)
		const FVector RequiredDisplacement = PredTargetPos - MuzzleLoc - (OwnVel * TimeOfFlight) - (0.5f * GravityVec * TimeOfFlight * TimeOfFlight);

		const float AimDist = RequiredDisplacement.Size();
		if (AimDist > 0.1f)
		{
			if (DragCoeff > 1e-8f)
			{
				const float ClampedExponent = FMath::Clamp(DragCoeff * AimDist, 0.0f, 10.0f);
				TimeOfFlight = (FMath::Exp(ClampedExponent) - 1.0f) / (DragCoeff * BulletMuzzleSpeed);
			}
			else
			{
				TimeOfFlight = AimDist / BulletMuzzleSpeed;
			}
		}
		TimeOfFlight = FMath::Clamp(TimeOfFlight, 0.001f, MaxLifespan);
	}

	// Compute finalized predicted intercept location in world space
	OutInterceptPoint = TargetLoc + (TargetVel * TimeOfFlight) + (0.5f * TargetAccel * TimeOfFlight * TimeOfFlight);

	// Compute finalized gun aiming displacement
	const FVector FinalDisplacement = OutInterceptPoint - MuzzleLoc - (OwnVel * TimeOfFlight) - (0.5f * GravityVec * TimeOfFlight * TimeOfFlight);

	if (FinalDisplacement.IsNearlyZero(0.01f) || TimeOfFlight >= MaxLifespan)
	{
		OutAimDirection = GetOwner() ? GetOwner()->GetActorForwardVector() : FVector::ForwardVector;
		OutTimeOfFlight = TimeOfFlight;
		return false;
	}

	OutAimDirection = FinalDisplacement.GetSafeNormal();
	OutTimeOfFlight = TimeOfFlight;
	return true;
}

// =============================================================================
//  SYSTEM 3: PREDICTIVE MULTI-CONE GCAS
// =============================================================================

float UAircraftAIController::GetRadarAltitude()
{
	if (!GetWorld() || !GetOwner())
	{
		return 100000.0f;
	}

	const FVector StartLoc = GetOwner()->GetActorLocation();
	const FVector EndLoc = StartLoc - FVector(0.0f, 0.0f, 100000.0f); // 1000 meters straight down

	FHitResult Hit;
	FCollisionQueryParams Params;
	Params.AddIgnoredActor(GetOwner());

	// Trace against WorldStatic and WorldDynamic to ensure landscape and obstacles are detected
	const bool bHit = GetWorld()->LineTraceSingleByChannel(Hit, StartLoc, EndLoc, ECC_WorldStatic, Params);

	if (bHit)
	{
		return Hit.Distance;
	}

	return FMath::Max(StartLoc.Z, 100000.0f);
}

bool UAircraftAIController::ScanGCASMultiRay(float DeltaTime, FVector& OutEscapeNormal)
{
	if (!GetWorld() || !GetOwner())
	{
		OutEscapeNormal = FVector::UpVector;
		return false;
	}

	const FVector StartLoc = GetOwner()->GetActorLocation();
	const FVector OwnVelocity = GetOwner()->GetVelocity();
	const float AirspeedCMS = OwnVelocity.Size();
	const FVector ForwardVec = GetOwner()->GetActorForwardVector();
	const FVector RightVec = GetOwner()->GetActorRightVector();
	const FVector UpVec = GetOwner()->GetActorUpVector();

	// Reference flight path vector
	const FVector FlightPathDir = (AirspeedCMS > 300.0f) ? OwnVelocity.GetSafeNormal() : ForwardVec;

	// Dynamic lookahead distance based on airspeed (600m to 2.5km)
	const float ScanDistance = FMath::Clamp(AirspeedCMS * GCASLookaheadTime, 60000.0f, GCASLookaheadDistance);

	// Kinematic pullout radius: R = V^2 / (2 * a_pullout)
	const float PulloutAccel = FMath::Max(GCASPulloutMaxG, 1.0f) * 980.665f; // cm/s^2
	const float KinematicPulloutRadius = (AirspeedCMS * AirspeedCMS) / (2.0f * PulloutAccel);
	const float SafetyPulloutDistance = KinematicPulloutRadius * 1.35f;

	// Construct 5 multi-cone scan ray directions:
	// 1. Velocity vector (Flight Path)
	// 2. Nose forward vector
	// 3. Right cone (+15° yaw)
	// 4. Left cone (-15° yaw)
	// 5. Down cone (-15° pitch)
	constexpr float Angle15Rad = 0.261799f;
	const float Cos15 = FMath::Cos(Angle15Rad);
	const float Sin15 = FMath::Sin(Angle15Rad);

	const FVector RayDirs[5] = {
		FlightPathDir,
		ForwardVec,
		(FlightPathDir * Cos15 + RightVec * Sin15).GetSafeNormal(),
		(FlightPathDir * Cos15 - RightVec * Sin15).GetSafeNormal(),
		(FlightPathDir * Cos15 - UpVec * Sin15).GetSafeNormal()
	};

	FCollisionQueryParams QueryParams;
	QueryParams.AddIgnoredActor(GetOwner());

	FVector BlendedHitNormal = FVector::ZeroVector;
	float TotalHitWeight = 0.0f;
	bool bCriticalCollisionImminent = false;

	for (int32 i = 0; i < 5; ++i)
	{
		const FVector EndLoc = StartLoc + (RayDirs[i] * ScanDistance);
		FHitResult HitResult;
		const bool bHit = GetWorld()->LineTraceSingleByChannel(HitResult, StartLoc, EndLoc, ECC_WorldStatic, QueryParams);

		if (bShowDebugTraces)
		{
			const FColor RayColor = bHit ? FColor::Red : (i == 0 ? FColor::Green : (i == 1 ? FColor::Cyan : FColor::Yellow));
			DrawDebugLine(GetWorld(), StartLoc, bHit ? HitResult.Location : EndLoc, RayColor, false, -1.0f, 0, 3.0f);
			if (bHit)
			{
				DrawDebugSphere(GetWorld(), HitResult.Location, 250.0f, 8, FColor::Red, false, -1.0f);
			}
		}

		if (bHit)
		{
			// Weight closer hits higher for terrain escape normal blending
			const float ProximityWeight = 1.0f - FMath::Clamp(HitResult.Distance / ScanDistance, 0.0f, 1.0f);
			BlendedHitNormal += HitResult.ImpactNormal * ProximityWeight;
			TotalHitWeight += ProximityWeight;

			// Check kinematic pullout danger
			if (HitResult.Distance <= SafetyPulloutDistance)
			{
				bCriticalCollisionImminent = true;
			}
		}
	}

	// Vertical sink rate check
	const float VerticalSinkRate = -OwnVelocity.Z;
	bool bCriticalSinkRate = false;
	if (VerticalSinkRate > 200.0f) // Sinking faster than 2 m/s
	{
		const float TimeToImpact = CachedRadarAltitude / VerticalSinkRate;
		if (TimeToImpact < 3.2f) // Less than 3.2 seconds to terrain contact
		{
			bCriticalSinkRate = true;
		}
	}

	// Altitude floor violation
	const bool bAltitudeViolation = (CachedRadarAltitude < MinimumSafeAltitude);

	const bool bThreatDetected = bCriticalCollisionImminent || bCriticalSinkRate || bAltitudeViolation;

	if (bThreatDetected)
	{
		if (TotalHitWeight > 0.001f && !BlendedHitNormal.IsNearlyZero(0.01f))
		{
			// Blend terrain repulsion normal with sky Up vector
			OutEscapeNormal = (BlendedHitNormal.GetSafeNormal() + FVector::UpVector * 1.5f).GetSafeNormal();
		}
		else
		{
			// Pure vertical climb
			OutEscapeNormal = FVector::UpVector;
		}
	}
	else
	{
		OutEscapeNormal = FVector::UpVector;
	}

	return bThreatDetected;
}

void UAircraftAIController::CheckGroundCollision(float DeltaTime)
{
	// Do not trigger GCAS during intentional ground takeoff roll
	if (CurrentState == EAircraftAIState::Takeoff)
	{
		return;
	}

	FVector EscapeNormal = FVector::UpVector;
	const bool bCollisionDanger = ScanGCASMultiRay(DeltaTime, EscapeNormal);

	if (bCollisionDanger)
	{
		CachedEscapeNormal = EscapeNormal;
		bGCASWarning = true;
		CurrentState = EAircraftAIState::EvadeGround;
		StopFiringGun();
	}
	else if (CurrentState == EAircraftAIState::EvadeGround)
	{
		// Hysteresis recovery check: safe altitude and all 5 scan rays clear
		if (CachedRadarAltitude > ClimbOutAltitude && !bCollisionDanger)
		{
			bGCASWarning = false;
			CurrentState = EAircraftAIState::Engage;
			StateTimer = 0.0f;
		}
	}
}

// =============================================================================
//  SYSTEM 4: CORNER-SPEED ENERGY GOVERNOR & THROTTLE MANAGEMENT
// =============================================================================

void UAircraftAIController::ManageEnergyAndThrottle(float DesiredSpeedMS, float ClosureRate, bool bInHardTurn, float DeltaTime)
{
	if (!FlightComp || !GetOwner())
	{
		return;
	}

	const float CurrentAirspeedMS = FlightComp->GetFlightAeroOutput().Airspeed_ms;

	float ThrottleOutput = 0.7f;
	bool bAfterburnerOutput = false;
	float AirbrakeOutput = 0.0f;

	// ── Low-Energy / Stall Recovery Override ──────────────────────────────────
	if (CurrentAirspeedMS < TakeoffSpeed * 1.4f)
	{
		// Low kinetic energy: Max power immediately, stow airbrakes
		FlightComp->SetThrottleInput(1.0f);
		FlightComp->SetAfterburnerInput(true);
		FlightComp->SetAirBrakeInput(0.0f);
		return;
	}

	// ── V_NE (Never-Exceed Speed) Overspeed Protection ─────────────────────────
	if (CurrentAirspeedMS > 400.0f) // Transonic barrier (> Mach 1.2)
	{
		FlightComp->SetThrottleInput(0.1f);
		FlightComp->SetAfterburnerInput(false);
		FlightComp->SetAirBrakeInput(1.0f);
		return;
	}
	else if (CurrentAirspeedMS > 360.0f)
	{
		FlightComp->SetThrottleInput(0.4f);
		FlightComp->SetAfterburnerInput(false);
		FlightComp->SetAirBrakeInput(0.5f);
		return;
	}

	// ── Anti-Overshoot Dynamic Airbrake Management ────────────────────────────
	if (ClosureRate > 20.0f)
	{
		// Rapid closure on target tail: dump excess kinetic energy
		ThrottleOutput = 0.0f;
		bAfterburnerOutput = false;
		AirbrakeOutput = 1.0f;
	}
	else if (ClosureRate > 10.0f)
	{
		ThrottleOutput = 0.2f;
		bAfterburnerOutput = false;
		AirbrakeOutput = 0.6f;
	}
	else
	{
		// Speed error relative to desired corner / pursuit speed
		const float SpeedError = CurrentAirspeedMS - DesiredSpeedMS;

		if (SpeedError > 15.0f)
		{
			// Too fast: throttle back and deploy partial airbrake
			ThrottleOutput = 0.3f;
			bAfterburnerOutput = false;
			AirbrakeOutput = 0.5f;
		}
		else if (SpeedError > 5.0f)
		{
			ThrottleOutput = 0.5f;
			bAfterburnerOutput = false;
			AirbrakeOutput = 0.0f;
		}
		else if (SpeedError < -20.0f)
			{
			// Significantly below corner speed: light afterburner
			ThrottleOutput = 1.0f;
			bAfterburnerOutput = true;
			AirbrakeOutput = 0.0f;
		}
		else if (SpeedError < -5.0f)
		{
			// Slightly below corner speed: full military dry power
			ThrottleOutput = 1.0f;
			bAfterburnerOutput = false;
			AirbrakeOutput = 0.0f;
		}
		else
		{
			// Sustained cornering cruise
			ThrottleOutput = bInHardTurn ? 0.9f : 0.75f;
			bAfterburnerOutput = bInHardTurn;
			AirbrakeOutput = 0.0f;
		}
	}

	FlightComp->SetThrottleInput(ThrottleOutput);
	FlightComp->SetAfterburnerInput(bAfterburnerOutput);
	FlightComp->SetAirBrakeInput(AirbrakeOutput);
}

// =============================================================================
//  SYSTEM 5: TACTICAL BFM STATE MACHINE & MANEUVER SELECTOR
// =============================================================================

EBFMManeuver UAircraftAIController::EvaluateBFMManeuver(float DistToTarget, float ClosureRate, const FVector& LocalTargetDir, float DeltaTime)
{
	// 1. Out of ammunition: Disengage
	if (BulletsCount <= 0 && MissilesCount <= 0)
	{
		return EBFMManeuver::Disengage;
	}

	// 2. Target is behind our 3-9 line (Defensive sector: LocalTargetDir.X < 0)
	if (LocalTargetDir.X < 0.0f)
	{
		if (DistToTarget < 120000.0f && ClosureRate > 10.0f) // Attacker closing fast within 1.2km
		{
			return EBFMManeuver::DefensiveScissors;
		}
		return EBFMManeuver::DefensiveBreak;
	}

	// 3. Target is in front of our 3-9 line (Offensive / Neutral sector)
	if (BulletsCount > 0 && DistToTarget <= GunEffectiveRange * 1.2f)
	{
		// Check for impending high-speed overshoot in a turn -> High Yo-Yo
		if (DistToTarget < 80000.0f && ClosureRate > 25.0f)
		{
			return EBFMManeuver::HighYoYo;
		}
		return EBFMManeuver::LeadGunRun;
	}

	// 4. Target opening distance or in a sustained turn with ample altitude -> Low Yo-Yo
	if (DistToTarget > 180000.0f && ClosureRate < -5.0f && CachedRadarAltitude > MinimumSafeAltitude * 2.0f)
	{
		return EBFMManeuver::LowYoYo;
	}

	// 5. Heatseeker missile standoff engagement window (1.0km - 3.5km)
	if (MissilesCount > 0 && DistToTarget >= MissileMinRange && DistToTarget <= MissileMaxRange * 0.7f)
	{
		return EBFMManeuver::MissileStandoff;
	}

	return EBFMManeuver::Pursuit;
}

void UAircraftAIController::ExecuteBFMManeuver(EBFMManeuver Maneuver, float DeltaTime)
{
	if (!FlightComp || !GetOwner() || !IsValid(CurrentTargetActor))
	{
		MaintainLevelFlight(DeltaTime);
		return;
	}

	const FVector MyLoc = GetOwner()->GetActorLocation();
	const FVector TargetLoc = CurrentTargetActor->GetActorLocation();
	const FVector TargetVel = CurrentTargetActor->GetVelocity();
	const FVector OwnVel = GetOwner()->GetVelocity();
	const FVector TargetForward = CurrentTargetActor->GetActorForwardVector();

	const float DistToTarget = FVector::Distance(MyLoc, TargetLoc);
	const FVector DirToTarget = (TargetLoc - MyLoc).GetSafeNormal();

	// Calculate closure rate (positive = closing in)
	const float ClosureRate = static_cast<float>(FVector::DotProduct(OwnVel - TargetVel, DirToTarget)) * 0.01f; // m/s

	FVector DesiredFlightDirection = DirToTarget;
	float DesiredSpeedMS = CornerSpeed_ms;
	bool bHardTurn = false;

	switch (Maneuver)
	{
		case EBFMManeuver::LeadGunRun:
		{
			// Exact 3D Ballistic Intercept computation
			const FTransform ActorTransform = GetOwner()->GetActorTransform();
			FTransform MuzzleTransform = ActorTransform;
			if (AircraftMesh && AircraftMesh->DoesSocketExist(MuzzleSocketName))
			{
				MuzzleTransform = AircraftMesh->GetSocketTransform(MuzzleSocketName);
			}

			const FVector MuzzleLoc = MuzzleTransform.GetLocation();
			const FVector MuzzleForward = MuzzleTransform.GetRotation().Vector();

			FVector InterceptPoint = TargetLoc;
			FVector AimDirection = MuzzleForward;
			float TimeOfFlight = 0.0f;

			CalculateBallisticLeadIntercept(
				MuzzleLoc,
				OwnVel,
				TargetLoc,
				TargetVel,
				TargetAcceleration,
				BulletSpeed,
				-980.0f * BulletGravityScale,
				InterceptPoint,
				AimDirection,
				TimeOfFlight,
				BulletDragCoefficient,
				BulletLifespan);

			// Account for muzzle socket local rotation offset so the AI aligns the gun barrel directly onto the lead intercept point
			const FQuat MuzzleLocalRot = ActorTransform.GetRotation().Inverse() * MuzzleTransform.GetRotation();
			const FVector DesiredNoseDir = MuzzleLocalRot.Inverse().RotateVector(AimDirection);

			DesiredFlightDirection = DesiredNoseDir;
			DesiredSpeedMS = FMath::Clamp(TargetVel.Size() * 0.01f, CornerSpeed_ms * 0.8f, CornerSpeed_ms * 1.2f);
			bHardTurn = true;
			break;
		}

		case EBFMManeuver::HighYoYo:
		{
			// Pitch out of plane into the vertical to trade airspeed for altitude and prevent overshoot
			const FVector VerticalClimbVec = (GetOwner()->GetActorUpVector() * 2.0f + DirToTarget).GetSafeNormal();
			DesiredFlightDirection = VerticalClimbVec;
			DesiredSpeedMS = CornerSpeed_ms * 0.85f;
			bHardTurn = true;
			break;
		}

		case EBFMManeuver::LowYoYo:
		{
			// Unload G, dive below the horizon to accelerate and cut across turn radius
			const FVector LowDiveVec = (DirToTarget - FVector(0.0f, 0.0f, 0.35f)).GetSafeNormal();
			DesiredFlightDirection = LowDiveVec;
			DesiredSpeedMS = CornerSpeed_ms * 1.2f;
			bHardTurn = false;
			break;
		}

		case EBFMManeuver::MissileStandoff:
		{
			// Position in the rear quarter cone behind target tail outside minimum missile range
			const float StandoffDistance = FMath::Max(EngagementDistance, MissileMinRange * 1.35f);
			const FVector GoalPos = TargetLoc - (TargetForward * StandoffDistance);
			DesiredFlightDirection = (GoalPos - MyLoc).GetSafeNormal();
			DesiredSpeedMS = CornerSpeed_ms;
			bHardTurn = false;
			break;
		}

		case EBFMManeuver::DefensiveScissors:
		{
			// Rolling scissors: alternate 70-degree bank turns every 2.5 seconds with low throttle to force attacker overshoot
			ScissorsRollTimer += DeltaTime;
			if (ScissorsRollTimer > 2.5f)
			{
				ScissorsRollTimer = 0.0f;
				ScissorsDirection *= -1.0f;
			}

			const FVector BreakVec = (GetOwner()->GetActorUpVector() * 1.2f + GetOwner()->GetActorRightVector() * ScissorsDirection).GetSafeNormal();
			DesiredFlightDirection = BreakVec;
			DesiredSpeedMS = CornerSpeed_ms * 0.7f; // Slow down aggressively to force flyby
			bHardTurn = true;
			break;
		}

		case EBFMManeuver::DefensiveBreak:
		{
			// Maximum G instantaneous break turn into the attacker's line of sight
			const FVector LocalVectorToTarget = GetOwner()->GetActorTransform().InverseTransformVector(TargetLoc - MyLoc);
			const float TurnSide = (LocalVectorToTarget.Y >= 0.0f) ? 1.0f : -1.0f;
			const FVector BreakVec = (GetOwner()->GetActorUpVector() * 2.0f + GetOwner()->GetActorRightVector() * TurnSide).GetSafeNormal();
			DesiredFlightDirection = BreakVec;
			DesiredSpeedMS = CornerSpeed_ms;
			bHardTurn = true;
			break;
		}

		case EBFMManeuver::Disengage:
		{
			// Unload, full afterburner, shallow dive to max speed away from target
			const FVector FleeVec = (-DirToTarget - FVector(0.0f, 0.0f, 0.2f)).GetSafeNormal();
			DesiredFlightDirection = FleeVec;
			DesiredSpeedMS = 380.0f; // Maximum military speed
			bHardTurn = false;
			break;
		}

		case EBFMManeuver::Pursuit:
		default:
		{
			// Pure positional lead pursuit
			const float LeadTime = FMath::Clamp(DistToTarget / FMath::Max(OwnVel.Size(), 5000.0f), 0.0f, 2.5f) * TargetLeadPrediction;
			const FVector PredictedTargetPos = TargetLoc + (TargetVel * LeadTime);
			const FVector DesiredOffset = -TargetForward * EngagementDistance;
			DesiredFlightDirection = (PredictedTargetPos + DesiredOffset - MyLoc).GetSafeNormal();
			DesiredSpeedMS = CornerSpeed_ms;
			bHardTurn = true;
			break;
		}
	}

	// Apply 3-axis flight control towards desired vector
	ApplyPDControl(DesiredFlightDirection, DeltaTime, true);

	// Energy & speed governor execution
	ManageEnergyAndThrottle(DesiredSpeedMS, ClosureRate, bHardTurn, DeltaTime);
}

// =============================================================================
//  HIGH-LEVEL STATES
// =============================================================================

void UAircraftAIController::ProcessStateTakeoff(float DeltaTime)
{
	FlightComp->SetThrottleInput(1.0f);
	FlightComp->SetAfterburnerInput(true);
	FlightComp->SetWheelBrakeInput(0.0f);
	FlightComp->SetAirBrakeInput(0.0f);
	FlightComp->SetFlapInput(0.5f);
	FlightComp->SetGearRetractionInput(false); // Gear DOWN on ground

	MaintainLevelFlight(DeltaTime);

	const float AirspeedMS = FlightComp->GetFlightAeroOutput().Airspeed_ms;

	if (AirspeedMS >= TakeoffSpeed)
	{
		// Rotate: command pitch UP (-1.0)
		FlightComp->SetPitchInput(-1.0f);
	}
	else
	{
		FlightComp->SetPitchInput(0.0f);
	}

	// Transition to climb out when fully unweighted and off the runway
	if (!FlightComp->GetFlightAeroOutput().bHasGroundContact && CachedRadarAltitude > 800.0f && StateTimer > 2.0f) // 8 meters AGL
	{
		CurrentState = EAircraftAIState::ClimbOut;
		StateTimer = 0.0f;
	}
}

void UAircraftAIController::ProcessStateClimbOut(float DeltaTime)
{
	FlightComp->SetThrottleInput(1.0f);
	FlightComp->SetAfterburnerInput(true);
	FlightComp->SetGearRetractionInput(true); // Gear UP
	FlightComp->SetFlapInput(0.0f);
	FlightComp->SetWheelBrakeInput(0.0f);
	FlightComp->SetAirBrakeInput(0.0f);

	MaintainLevelFlight(DeltaTime);

	// Maintain steady climb attitude (pitch UP = -0.45)
	FlightComp->SetPitchInput(-0.45f);

	if (CachedRadarAltitude > ClimbOutAltitude)
	{
		CurrentState = EAircraftAIState::Engage;
		CurrentManeuver = EBFMManeuver::Pursuit;
		StateTimer = 0.0f;
	}
}

void UAircraftAIController::ProcessStateEvadeGround(float DeltaTime)
{
	StopFiringGun();

	FlightComp->SetThrottleInput(1.0f); // Maximum military thrust
	FlightComp->SetAfterburnerInput(true);
	FlightComp->SetAirBrakeInput(0.0f);
	FlightComp->SetGearRetractionInput(true);
	FlightComp->SetFlapInput(0.0f);

	// Steer towards the blended GCAS escape normal
	ApplyPDControl(CachedEscapeNormal, DeltaTime, false);

	// Command hard pull-up (-1.0f) if aircraft is not inverted
	const float CosBank = static_cast<float>(FVector::DotProduct(GetOwner()->GetActorUpVector(), FVector::UpVector));
	if (CosBank > 0.0f)
	{
		FlightComp->SetPitchInput(-1.0f);
	}
}

void UAircraftAIController::ProcessStateEngage(float DeltaTime)
{
	FlightComp->SetGearRetractionInput(true);
	FlightComp->SetFlapInput(0.0f);
	FlightComp->SetWheelBrakeInput(0.0f);

	// When NO target is assigned, cruise forward peacefully with level wings
	if (!IsValid(CurrentTargetActor))
	{
		StopFiringGun();
		CurrentManeuver = EBFMManeuver::Pursuit;

		MaintainLevelFlight(DeltaTime);
		ManageEnergyAndThrottle(CornerSpeed_ms * 0.85f, 0.0f, false, DeltaTime);

		if (bShowDebugTraces)
		{
			const FVector StartLoc = GetOwner()->GetActorLocation();
			const FVector ForwardVec = GetOwner()->GetActorForwardVector();
			DrawDebugTelemetry(DeltaTime, StartLoc, StartLoc + ForwardVec * 5000.0f, ForwardVec, 0.0f, 0.0f, 0.0f, false);
		}
		return;
	}

	const FVector MyLoc = GetOwner()->GetActorLocation();
	const FVector TargetLoc = CurrentTargetActor->GetActorLocation();
	const FVector TargetVel = CurrentTargetActor->GetVelocity();
	const FVector OwnVel = GetOwner()->GetVelocity();

	const float DistToTarget = FVector::Distance(MyLoc, TargetLoc);
	const FVector DirToTarget = (TargetLoc - MyLoc).GetSafeNormal();
	const float ClosureRate = static_cast<float>(FVector::DotProduct(OwnVel - TargetVel, DirToTarget)) * 0.01f;

	const FVector LocalVectorToTarget = GetOwner()->GetActorTransform().InverseTransformVector(TargetLoc - MyLoc);

	// Evaluate BFM maneuver selector
	CurrentManeuver = EvaluateBFMManeuver(DistToTarget, ClosureRate, LocalVectorToTarget, DeltaTime);

	// Execute tactical maneuver
	ExecuteBFMManeuver(CurrentManeuver, DeltaTime);
}

// =============================================================================
//  WEAPONS & DEFENSES
// =============================================================================

void UAircraftAIController::CheckDefenses(float DeltaTime)
{
	if (!IsValid(CurrentTargetActor) || CurrentFlareCooldown > 0.0f)
	{
		return;
	}

	const FVector MyLoc = GetOwner()->GetActorLocation();
	const FVector TargetLoc = CurrentTargetActor->GetActorLocation();
	const FVector TargetForward = CurrentTargetActor->GetActorForwardVector();

	const float DistToTarget = FVector::Distance(MyLoc, TargetLoc);

	// Check if within missile threat envelope
	if (DistToTarget > MissileThreatMinDistance && DistToTarget < MissileThreatMaxDistance)
	{
		const FVector VectorToTarget = TargetLoc - MyLoc;
		const FVector LocalVectorToTarget = GetOwner()->GetActorTransform().InverseTransformVector(VectorToTarget);

		// Threat is behind our 3-9 line
		if (LocalVectorToTarget.X < 0.0f)
		{
			// Check if attacker is pointing at us
			const FVector DirFromTargetToMe = (MyLoc - TargetLoc).GetSafeNormal();
			const float ThreatAspectDot = FMath::Clamp(static_cast<float>(FVector::DotProduct(TargetForward, DirFromTargetToMe)), -1.0f, 1.0f);
			const float AngleToMeDeg = FMath::RadiansToDegrees(FMath::Acos(ThreatAspectDot));

			if (AngleToMeDeg < MissileThreatConeAngle)
			{
				// Hostile missile launch geometry detected! Deploy flares
				OnRequestFlare.Broadcast();
				CurrentFlareCooldown = FlareCooldownTime;
			}
		}
	}
}

void UAircraftAIController::CheckWeapons(float DeltaTime)
{
	if (!IsValid(CurrentTargetActor) || CurrentState != EAircraftAIState::Engage)
	{
		StopFiringGun();
		return;
	}

	const FTransform ActorTransform = GetOwner()->GetActorTransform();
	FTransform MuzzleTransform = ActorTransform;
	if (AircraftMesh && AircraftMesh->DoesSocketExist(MuzzleSocketName))
	{
		MuzzleTransform = AircraftMesh->GetSocketTransform(MuzzleSocketName);
	}

	const FVector MuzzleLoc = MuzzleTransform.GetLocation();
	const FVector MuzzleForward = MuzzleTransform.GetRotation().Vector();

	const FVector TargetLoc = CurrentTargetActor->GetActorLocation();
	const FVector TargetVel = CurrentTargetActor->GetVelocity();
	const FVector OwnVel = GetOwner()->GetVelocity();
	const FVector TargetForward = CurrentTargetActor->GetActorForwardVector();

	const float DistToTarget = FVector::Distance(MuzzleLoc, TargetLoc);
	const FVector DirToTarget = (TargetLoc - MuzzleLoc).GetSafeNormal();
	const float ClosureRate = static_cast<float>(FVector::DotProduct(OwnVel - TargetVel, DirToTarget)) * 0.01f;

	FVector InterceptPoint = TargetLoc;
	FVector AimDirection = MuzzleForward;
	float TimeOfFlight = 0.0f;

	// Gravity acceleration matching weapon simulation: -980.0f * BulletGravityScale
	const float EffectiveGravityZ = -980.0f * BulletGravityScale;

	// Compute exact ballistic lead intercept with drag and gravity
	const bool bValidSolution = CalculateBallisticLeadIntercept(
		MuzzleLoc,
		OwnVel,
		TargetLoc,
		TargetVel,
		TargetAcceleration,
		BulletSpeed,
		EffectiveGravityZ,
		InterceptPoint,
		AimDirection,
		TimeOfFlight,
		BulletDragCoefficient,
		BulletLifespan);

	// ── 1. CANNON / GUN LOGIC (Exact Muzzle Boresight Alignment) ─────────────
	const float AimDot = FMath::Clamp(static_cast<float>(FVector::DotProduct(MuzzleForward, AimDirection)), -1.0f, 1.0f);
	const float AimErrorDeg = FMath::RadiansToDegrees(FMath::Acos(AimDot));

	// Use hysteresis (wider angle tolerance while already firing) to prevent rapid on/off trigger chatter
	const float AllowedAccuracyAngle = bIsFiringGun ? (GunAccuracyDegrees * 1.8f) : GunAccuracyDegrees;

	if (bValidSolution && BulletsCount > 0 && DistToTarget <= GunEffectiveRange && AimErrorDeg <= AllowedAccuracyAngle)
	{
		if (!bIsFiringGun)
		{
			bIsFiringGun = true;
			OnStartFireGun.Broadcast();
		}
		OnFireGun.Broadcast();
	}
	else
	{
		StopFiringGun();
	}

	// ── 2. HEAT-SEEKER MISSILE LOGIC ──────────────────────────────────────────
	const FVector MyForward = GetOwner()->GetActorForwardVector();
	if (MissilesCount > 0 && CurrentMissileCooldown <= 0.0f && DistToTarget >= MissileMinRange && DistToTarget <= MissileMaxRange)
	{
		const float BoresightDot = FMath::Clamp(static_cast<float>(FVector::DotProduct(MyForward, DirToTarget)), -1.0f, 1.0f);
		const float BoresightAngleDeg = FMath::RadiansToDegrees(FMath::Acos(BoresightDot));

		if (BoresightAngleDeg < 15.0f)
		{
			// Rear-aspect heatseeker lock verification
			const float TargetAspectDot = static_cast<float>(FVector::DotProduct(MyForward, TargetForward));
			if (TargetAspectDot > 0.0f) // Rear hemisphere
			{
				MissilesCount = FMath::Max(0, MissilesCount - 1);
				OnLaunchHeatSeeker.Broadcast(CurrentTargetActor);
				CurrentMissileCooldown = MissileCooldownTime;
			}
		}
	}

	// ── 3. DEBUG TELEMETRY ───────────────────────────────────────────────────
	if (bShowDebugTraces)
	{
		DrawDebugTelemetry(
			DeltaTime,
			MuzzleLoc,
			InterceptPoint,
			AimDirection,
			AimErrorDeg,
			ClosureRate,
			DistToTarget,
			bIsFiringGun);
	}
}

// =============================================================================
//  SYSTEM 6: DEBUG TELEMETRY RENDERING
// =============================================================================

void UAircraftAIController::DrawDebugTelemetry(
	float DeltaTime,
	const FVector& MuzzleLoc,
	const FVector& InterceptLoc,
	const FVector& AimDir,
	float AimErrorDeg,
	float ClosureRate,
	float DistToTarget,
	bool bFiring)
{
	if (!GetWorld() || !GetOwner())
	{
		return;
	}

	const bool bHasTarget = IsValid(CurrentTargetActor);

	if (bHasTarget)
	{
		FTransform MuzzleTransform = GetOwner()->GetActorTransform();
		if (AircraftMesh && AircraftMesh->DoesSocketExist(MuzzleSocketName))
		{
			MuzzleTransform = AircraftMesh->GetSocketTransform(MuzzleSocketName);
		}
		const FVector MuzzleForward = MuzzleTransform.GetRotation().Vector();
		const float InterceptDist = FVector::Distance(MuzzleLoc, InterceptLoc);

		// 1. Ballistic Intercept Target Marker (Red Sphere)
		DrawDebugSphere(GetWorld(), InterceptLoc, 400.0f, 12, FColor::Red, false, -1.0f, 0, 4.0f);

		// 2. Gun Boresight line along actual muzzle barrel (Green)
		DrawDebugLine(GetWorld(), MuzzleLoc, MuzzleLoc + (MuzzleForward * InterceptDist), FColor::Green, false, -1.0f, 0, 5.0f);

		// 3. Required Lead Aim line (Yellow / Orange)
		DrawDebugLine(GetWorld(), MuzzleLoc, InterceptLoc, FColor::Yellow, false, -1.0f, 0, 3.0f);
	}

	// 4. On-Screen HUD Overlay Messages
	if (GEngine)
	{
		const TCHAR* StateStr = TEXT("Unknown");
		switch (CurrentState)
		{
			case EAircraftAIState::Takeoff:     StateStr = TEXT("TAKEOFF"); break;
			case EAircraftAIState::ClimbOut:    StateStr = TEXT("CLIMB OUT"); break;
			case EAircraftAIState::Engage:      StateStr = TEXT("ENGAGE"); break;
			case EAircraftAIState::EvadeGround: StateStr = TEXT("EVADE GROUND (GCAS)"); break;
		}

		const TCHAR* ManeuverStr = TEXT("None");
		switch (CurrentManeuver)
		{
			case EBFMManeuver::Pursuit:           ManeuverStr = bHasTarget ? TEXT("Positional Pursuit") : TEXT("Cruising Forward"); break;
			case EBFMManeuver::LeadGunRun:        ManeuverStr = TEXT("Lead Gun Run"); break;
			case EBFMManeuver::HighYoYo:          ManeuverStr = TEXT("High Yo-Yo"); break;
			case EBFMManeuver::LowYoYo:           ManeuverStr = TEXT("Low Yo-Yo"); break;
			case EBFMManeuver::MissileStandoff:   ManeuverStr = TEXT("Missile Standoff"); break;
			case EBFMManeuver::DefensiveScissors: ManeuverStr = TEXT("Defensive Scissors"); break;
			case EBFMManeuver::DefensiveBreak:    ManeuverStr = TEXT("Defensive Break Turn"); break;
			case EBFMManeuver::Disengage:         ManeuverStr = TEXT("Disengage / Out of Ammo"); break;
		}

		const float AirspeedMS = FlightComp ? FlightComp->GetFlightAeroOutput().Airspeed_ms : 0.0f;
		const float GForceAxial = FlightComp ? FlightComp->GetFlightAeroOutput().GForce_Axial : 1.0f;

		GEngine->AddOnScreenDebugMessage(1101, 0.0f, FColor::Emerald,
			FString::Printf(TEXT("[AI FLIGHT] State: %s | BFM: %s | G-Load: %.1f G"), StateStr, ManeuverStr, GForceAxial));

		GEngine->AddOnScreenDebugMessage(1102, 0.0f, FColor::Cyan,
			FString::Printf(TEXT("[FLIGHT] IAS: %.1f m/s (Target: %.1f m/s) | Radar Alt: %.0f m AGL"), AirspeedMS, CornerSpeed_ms, CachedRadarAltitude * 0.01f));

		if (bHasTarget)
		{
			GEngine->AddOnScreenDebugMessage(1103, 0.0f, FColor::Yellow,
				FString::Printf(TEXT("[COMBAT] Target: %s | Dist: %.0f m | Closure: %+.1f m/s | Aim Error: %.1f deg (Req: <= %.1f deg)"),
					*CurrentTargetActor->GetName(), DistToTarget * 0.01f, ClosureRate, AimErrorDeg, GunAccuracyDegrees));
		}
		else
		{
			GEngine->AddOnScreenDebugMessage(1103, 0.0f, FColor::Yellow,
				TEXT("[COMBAT] Target: NONE (Cruising Forward)"));
		}

		GEngine->AddOnScreenDebugMessage(1104, 0.0f, bIsFiringGun ? FColor::Red : FColor::White,
			FString::Printf(TEXT("[WEAPONS] Bullets: %d | Missiles: %d | Gun: %s"), BulletsCount, MissilesCount, bIsFiringGun ? TEXT("FIRING") : TEXT("OFF")));
	}
}
