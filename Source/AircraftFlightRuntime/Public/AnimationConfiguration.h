#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Animation/PoseAsset.h"
#include "AircraftDataTypes.h"
#include "AnimationConfiguration.generated.h"


/* Animate Your Jet Surfaces By Moving Bones Based On Input & Jet Metrics. */
UCLASS(BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API UJetAnimConfig : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	// ========================= Flight Controls =========================

	// --- Pitch ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Pitch")
	TArray<FJetSurfaceConfig> PitchBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Pitch")
	FJetAnimResponseConfig PitchResponse = { EJetAnimResponseMode::Smooth, 3.0f };


	// --- Roll ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Roll")
	TArray<FJetSurfaceConfig> RollBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Roll")
	FJetAnimResponseConfig RollResponse = { EJetAnimResponseMode::Smooth, 3.0f };


	// --- Yaw ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Yaw")
	TArray<FJetSurfaceConfig> YawBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls|Yaw")
	FJetAnimResponseConfig YawResponse = { EJetAnimResponseMode::Smooth, 3.0f };


	// ========================= Secondary Controls =========================

	// --- Flaps ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Flaps")
	TArray<FJetSurfaceConfig> FlapsBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Flaps")
	FJetAnimResponseConfig FlapsResponse = { EJetAnimResponseMode::Smooth, 1.5f };


	// --- Airbrake ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Airbrake")
	TArray<FJetSurfaceConfig> AirBrakeBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls|Airbrake")
	FJetAnimResponseConfig AirbrakeResponse = { EJetAnimResponseMode::Smooth, 2.0f };


	// ========================= Propulsion =========================

	// --- Throttle ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion|Throttle")
	TArray<FJetSurfaceConfig> ThrottleBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion|Throttle|Turbfan Configuration")
	TArray<FJetTurbofanConfig> TurbofanBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion|Throttle|Turbfan Configuration")
	FJetAnimResponseConfig TurbofanResponse = { EJetAnimResponseMode::Smooth, 0.5f };

	// ========================= Landing Gear =========================

	// --- Wheels Retraction ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Wheels")
	TArray<FJetSurfaceConfig> WheelsRetractBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Wheels")
	FJetAnimResponseConfig WheelsRetractResponse = { EJetAnimResponseMode::Instant, 0.5f };


	// --- Brakes ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Brakes")
	TArray<FJetSurfaceConfig> BrakeBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Brakes")
	FJetAnimResponseConfig BrakeResponse = { EJetAnimResponseMode::Smooth, 2.0f };


	// --- Engine ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Engine")
	TArray<FJetSurfaceConfig> EngineBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Engine")
	FJetAnimResponseConfig EngineResponse = { EJetAnimResponseMode::Instant, 5.0f };
};
