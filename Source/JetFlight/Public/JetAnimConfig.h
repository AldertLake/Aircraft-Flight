#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Animation/PoseAsset.h"
#include "JetDataTypes.h"
#include "JetAnimConfig.generated.h"


// --- DATA ASSET CLASS ---

UCLASS(BlueprintType)
class JETFLIGHT_API UJetAnimConfig : public UPrimaryDataAsset
{
	GENERATED_BODY()

public:
	// --- Flight Control Surfaces ---
	// Primary surfaces driven by stick/pedal input
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls")
	TArray<FJetSurfaceConfig> PitchSurfaces;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls")
	TArray<FJetSurfaceConfig> RollSurfaces;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Flight Controls")
	TArray<FJetSurfaceConfig> YawSurfaces;

	// --- Secondary Control Surfaces ---
	// High-lift and drag devices
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls")
	TArray<FJetSurfaceConfig> FlapsSurfaces;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Secondary Controls")
	TArray<FJetSurfaceConfig> AirbrakeSurfaces;

	// --- Propulsion & Engine ---
	// Visuals for thrust and engine internals
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion")
	TArray<FJetSurfaceConfig> ThrottleSurfaces;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Propulsion")
	TArray<FJetSurfaceConfig> TurbofanSurfaces;

	// --- Landing Gear & Ground ---
	// Mechanics for ground operations
	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear")
	TArray<FJetSurfaceConfig> WheelsRetractSurfaces;

	UPROPERTY(EditDefaultsOnly, BlueprintReadOnly, Category = "Landing Gear")
	TArray<FJetSurfaceConfig> BrakeSurfaces;

};
