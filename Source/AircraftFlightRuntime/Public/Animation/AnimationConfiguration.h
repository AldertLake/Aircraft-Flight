// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Animation/PoseAsset.h"
#include "Common/AircraftDataTypes.h"
#include "Damage/AircraftDamageTypes.h"
#include "AnimationConfiguration.generated.h"

UENUM(BlueprintType)
enum class EAircraftEngineAnimationSource : uint8
{
    N1Percent,
    N2Percent,
    AppliedThrottle,
    NozzleAreaPercent,
    PropellerPitchDegrees,
    N3Percent,
    CrankshaftRPM,
    AccessoryRPM,
    OilPressurePsi,
    ReverserDeployPercent,
    NozzleThroatPosition,
    NozzleExitPosition,
    NozzleIndicationPercent,
    AppliedAugmentationFraction,
    Running
};

USTRUCT(BlueprintType)
struct FAircraftPhysicalSurfaceAnimationBinding
{
    GENERATED_BODY()
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) int32 SurfaceId=0;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) float MinimumAngleRadians=-0.5f;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) float MaximumAngleRadians=0.5f;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) FAircraftSurfaceConfig Transform;
};

USTRUCT(BlueprintType)
struct FAircraftEngineAnimationBinding
{
    GENERATED_BODY()
    /** Zero-based position in the authored Engines array. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, meta=(ClampMin="0", ClampMax="7")) int32 EngineIndex=0;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) EAircraftEngineAnimationSource Source=EAircraftEngineAnimationSource::N1Percent;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) float SourceMinimum=0.f;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) float SourceMaximum=100.f;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) FAircraftSurfaceConfig Transform;
};

USTRUCT(BlueprintType)
struct FAircraftEngineFanAnimationBinding
{
    GENERATED_BODY()
    /** Zero-based position in the authored Engines array. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, meta=(ClampMin="0", ClampMax="7")) int32 EngineIndex=0;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) bool bUsePropellerRPM=false;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly) FAircraftFanConfig Fan;
};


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


	// ========================= Landing Gear =========================

	// --- Wheels Retraction ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Wheels")
	TArray<FAircraftSurfaceConfig> WheelsRetractBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Wheels")
	FAircraftAnimResponseConfig WheelsRetractResponse = { EAircraftAnimResponseMode::Smooth, 0.5f };


	// --- Brakes ---
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Brakes")
	TArray<FAircraftSurfaceConfig> BrakeBones;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear|Brakes")
	FAircraftAnimResponseConfig BrakeResponse = { EAircraftAnimResponseMode::Smooth, 2.0f };


    /** Stage-7 bindings consume achieved physics state, not pilot input interpolation. */
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category="Applied Physics State")
    TArray<FAircraftPhysicalSurfaceAnimationBinding> PhysicalSurfaceBones;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category="Applied Physics State")
    TArray<FAircraftEngineAnimationBinding> PerEngineBones;
    UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category="Applied Physics State")
    TArray<FAircraftEngineFanAnimationBinding> PerEngineFans;
};

struct FReferenceSkeleton;
/** GT-only mapping from acknowledged physical loss to the exact visible subtree. */
AIRCRAFTFLIGHTRUNTIME_API TArray<int32> ResolveLostBoneMask_GameThread(
    const FAircraftDamageSettings& Settings,const FAircraftDamageOutput& Applied,
    const FReferenceSkeleton& Skeleton);
