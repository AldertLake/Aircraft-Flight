// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "AircraftTableTypes.generated.h"

UENUM(BlueprintType)
enum class EAircraftExtrapolation : uint8 { Constant, Linear, Cycle, CycleWithOffset, Oscillate };
UENUM(BlueprintType)
enum class EAircraftInterpolation : uint8 { Linear, Bilinear, Trilinear };
UENUM(BlueprintType)
enum class EAircraftTableUnits : uint8 { Dimensionless, Degrees, Radians, MetresPerSecond, Newtons, KilogramsPerSecond, NewtonMetres, Kelvin, Pascals, Metres, Kilograms, RPM, Watts, KilogramMetresSquared, SquareMetres };

/** Regular Cartesian grid. Values are X-fastest: x + Nx*(y + Ny*z).
 * Empty Values means intentionally unavailable, never an implicit zero map. */
USTRUCT(BlueprintType)
struct FAircraftRegularTable
{
    GENERATED_BODY()
    /** X-axis grid coordinates; values are stored with X varying fastest. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="X")) TArray<float> X;
    /** Y-axis grid coordinates for bilinear or trilinear lookup. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Y", EditCondition="Interpolation != EAircraftInterpolation::Linear", EditConditionHides)) TArray<float> Y;
    /** Z-axis grid coordinates for trilinear lookup. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Z", EditCondition="Interpolation == EAircraftInterpolation::Trilinear", EditConditionHides)) TArray<float> Z;
    /** Grid samples in X-fastest order: x + Nx * (y + Ny * z). Empty means no table override. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Values")) TArray<float> Values;
    /** Selects the table dimension and interpolation rule; unused Y and Z axes are hidden. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Interpolation", DisplayPriority="0")) EAircraftInterpolation Interpolation=EAircraftInterpolation::Bilinear;
    /** Behavior outside the authored table range: clamp, linear, cycle or oscillate. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Extrapolation")) EAircraftExtrapolation Extrapolation=EAircraftExtrapolation::Constant;
    /** Units of X-axis coordinates checked when the table is baked. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="X Units")) EAircraftTableUnits XUnits=EAircraftTableUnits::Dimensionless;
    /** Units of Y-axis coordinates checked when the table is baked. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Y Units", EditCondition="Interpolation != EAircraftInterpolation::Linear", EditConditionHides)) EAircraftTableUnits YUnits=EAircraftTableUnits::Dimensionless;
    /** Units of Z-axis coordinates checked when the table is baked. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Z Units", EditCondition="Interpolation == EAircraftInterpolation::Trilinear", EditConditionHides)) EAircraftTableUnits ZUnits=EAircraftTableUnits::Dimensionless;
    /** Units of table samples checked by the consuming flight or engine setting. */
    UPROPERTY(EditAnywhere, Category="Table", meta=(DisplayName="Output Units")) EAircraftTableUnits OutputUnits=EAircraftTableUnits::Dimensionless;
};
