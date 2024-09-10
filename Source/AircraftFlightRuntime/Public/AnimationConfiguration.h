#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Animation/PoseAsset.h"
#include "AircraftDataTypes.h"
#include "AnimationConfiguration.generated.h"


/* Animate Your Aircarft Surfaces By Moving Bones Based On Input & Aircraft Metrics. */
UCLASS(BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftAnimConfig : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	// ========================= Flight Controls =========================

	// --- Pitch ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Pitch")
	TArray<FAircraftSurfaceConfig> PitchBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Pitch")
	FAircraftAnimResponseConfig PitchResponse = { EAircraftAnimResponseMode::Smooth, 3.0f };


	// --- Roll ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Roll")
	TArray<FAircraftSurfaceConfig> RollBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Roll")
	FAircraftAnimResponseConfig RollResponse = { EAircraftAnimResponseMode::Smooth, 3.0f };


	// --- Yaw ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Yaw")
	TArray<FAircraftSurfaceConfig> YawBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Yaw")
	FAircraftAnimResponseConfig YawResponse = { EAircraftAnimResponseMode::Smooth, 3.0f };


	// ========================= Secondary Controls =========================

	// --- Flaps ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Flaps")
	TArray<FAircraftSurfaceConfig> FlapsBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Flaps")
	FAircraftAnimResponseConfig FlapsResponse = { EAircraftAnimResponseMode::Smooth, 1.5f };


	// --- Airbrake ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Airbrake")
	TArray<FAircraftSurfaceConfig> AirBrakeBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Airbrake")
	FAircraftAnimResponseConfig AirbrakeResponse = { EAircraftAnimResponseMode::Smooth, 2.0f };


	// ========================= Propulsion =========================

	// --- Throttle ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion|Throttle")
	TArray<FAircraftSurfaceConfig> ThrottleBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion|Throttle")
	FAircraftAnimResponseConfig ThrottleResponse = { EAircraftAnimResponseMode::Smooth, 2.0f };

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion|Rotary Fan Configuration")
	TArray<FAircraftFanConfig> RotaryFanBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion|Rotary Fan Configuration")
	FAircraftAnimResponseConfig RotaryFanResponse = { EAircraftAnimResponseMode::Smooth, 0.5f };

	// ========================= Landing Gear =========================

	// --- Wheels Retraction ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Wheels")
	TArray<FAircraftSurfaceConfig> WheelsRetractBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Wheels")
	FAircraftAnimResponseConfig WheelsRetractResponse = { EAircraftAnimResponseMode::Instant, 0.5f };


	// --- Brakes ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Brakes")
	TArray<FAircraftSurfaceConfig> BrakeBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Brakes")
	FAircraftAnimResponseConfig BrakeResponse = { EAircraftAnimResponseMode::Smooth, 2.0f };


	// --- Engine ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Engine")
	TArray<FAircraftSurfaceConfig> EngineBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Engine")
	FAircraftAnimResponseConfig EngineResponse = { EAircraftAnimResponseMode::Instant, 5.0f };
};
