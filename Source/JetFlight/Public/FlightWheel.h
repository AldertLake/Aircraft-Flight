// Fill out your copyright notice in the Description page of Project Settings.

#pragma once

#include "CoreMinimal.h"
#include "ChaosVehicleWheel.h"
#include "FlightWheel.generated.h"

/**
 * Ghost wheel used when landing gear is retracted.
 * Zeroes all suspension, friction, and drivetrain forces so the wheel
 * slot exists for Chaos but contributes nothing to simulation.
 */
UCLASS()
class JETFLIGHT_API UFlightWheel : public UChaosVehicleWheel
{
	GENERATED_BODY()

public:
	UFlightWheel();
	
};
