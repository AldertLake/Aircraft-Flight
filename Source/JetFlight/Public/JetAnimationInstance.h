// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "VehicleAnimationInstance.h"
#include "JetMovementCore.h"
#include "JetAnimationInstance.generated.h"

class AJetMovementCore;

UCLASS()
class JETFLIGHT_API UJetAnimationInstance : public UVehicleAnimationInstance
{
	GENERATED_BODY()

public:

    // --- Overrides needed for the C++ logic to run --- \\

    virtual void NativeInitializeAnimation() override;
    virtual void NativeUpdateAnimation(float DeltaTime) override;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|Animation", Transient)
    FJetAnimData JetAnimCache;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|State", Transient)
    TWeakObjectPtr<AJetMovementCore> FighterJetInstance;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|State", Transient)
    bool bIsFlying = false;

    UPROPERTY(BlueprintReadWrite, Category = "Jet|State", Transient)
    bool bIsEngineOn = false;
    
};
