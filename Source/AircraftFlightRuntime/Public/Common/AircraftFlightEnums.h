// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "AircraftFlightEnums.generated.h"

UENUM(BlueprintType)
enum class EFlightModel : uint8
{
    Arcade          UMETA(DisplayName = "Arcade"),
    SemiRealistic   UMETA(DisplayName = "Semi-Realistic"),
    Realistic       UMETA(DisplayName = "Realistic"),
    Custom          UMETA(DisplayName = "Custom"),
};

UENUM(BlueprintType)
enum class EStallBehavior : uint8
{
    None        UMETA(DisplayName = "No Stall"),
    SoftDrop    UMETA(DisplayName = "Soft Lift Drop"),
    SpinEntry   UMETA(DisplayName = "Spin Entry"),
};

/** Serialized legacy authoring / development equation oracle only. Native selection uses names. */
UENUM()
enum class EAircraftControlLaw : uint8 { Direct, CStar, CStarU, SimpleRateDemand };
UENUM(BlueprintType)
enum class EAircraftAtmosphereModel : uint8 { Simple, ISA };
/** A lower bound is searched clearance, never a measured surface height. */
UENUM(BlueprintType)
enum class EAircraftSurfaceReference : uint8 { Unavailable, Collision, Ocean, LowerBound };
UENUM(BlueprintType)
enum class EAircraftAeroStationRole : uint8 { Wing, HorizontalTail, VerticalTail, Canard, Other };
UENUM(BlueprintType)
enum class EAircraftSweepReference : uint8 { LeadingEdge, QuarterChord };
UENUM(BlueprintType)
enum class EAircraftFlapDragModel : uint8 { IncrementalProfile, TotalCoefficient };
UENUM(BlueprintType)
enum class EAircraftMassMode : uint8 { Fixed, VariableMassFixedDistribution, Dynamic };
UENUM(BlueprintType)
enum class EAircraftEngineArchetype : uint8 { Turbofan, Turbojet, Turboprop, PistonProp };
UENUM(BlueprintType)
enum class EAircraftEngineStartCondition : uint8 { Cold, RunningIdle, Airborne };
UENUM(BlueprintType)
enum class EAircraftThrustDefinition : uint8 { NetReducedOrder, GrossMomentum };
UENUM(BlueprintType)
enum class EAircraftPropellerControl : uint8 { None, FixedPitch, ConstantSpeed };

/** Number of turbine shafts, including a turboprop free power turbine. */
UENUM(BlueprintType)
enum class EAircraftEngineSpoolCount : uint8 { One, Two, Three };
UENUM(BlueprintType)
enum class EAircraftVNEAirspeedBasis : uint8 { TAS, CAS, EAS };
/** Latched failure stage; no nonfinite payload is exposed to presentation. */
UENUM(BlueprintType)
enum class EAircraftNumericalFault : uint8 { None, BodyState, Environment, AirData, FlightLoads };
