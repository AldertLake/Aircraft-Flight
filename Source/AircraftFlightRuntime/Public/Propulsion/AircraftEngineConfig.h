// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftTableTypes.h"
#include "Propulsion/AircraftEngineNozzleTypes.h"
#include "Engine/DataAsset.h"
#include "Common/AircraftFlightEnums.h"
#include "Curves/CurveFloat.h"
#include "AircraftEngineConfig.generated.h"

USTRUCT(BlueprintType)
struct FAircraftEngineSpoolSettings
{
    GENERATED_BODY()
    /** Right-hand spin about the installed forward rotor axis: exactly +1 or -1. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Rotor Sense"))
    int32 RotorSense = 1;
    /** Reference speed for this shaft. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Rated Speed (RPM)", ClampMin="0.001"))
    float RatedRPM = 8000.f;
    /** Running idle as a percentage of rated speed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Idle Speed (%)", ClampMin="0", ClampMax="99.9"))
    float IdlePercent = 25.f;
    /** Physical polar inertia of this shaft, excluding the propeller. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Rotor Inertia (kg m2)", ClampMin="0.001"))
    float RotorInertiaKgM2 = 1.f;
    /** Reduced-order rotor acceleration time constant. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Acceleration Time (s)", ClampMin="0.001"))
    float AccelerationSeconds = 2.5f;
    /** Combusting response of independent turbine shafts. Connected propeller shafts instead follow torque/load dynamics. Independent of unpowered coastdown. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Powered Deceleration Time (s)", Units="s", ClampMin="0.001"))
    float DecelerationSeconds = 2.5f;
    /** Unpowered rotor decay toward its authored windmilling speed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Coastdown Time (s)", ClampMin="0.001"))
    float CoastdownSeconds = 5.f;
    /** Unpowered airflow-driven speed calibration for gas-generator shafts. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Windmill Speed Gain (% per m/s)", ClampMin="0"))
    float WindmillPercentPerMps = 0.15f;
    /** Upper end of the authored unpowered speed schedule. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Maximum Windmill Speed (%)", ClampMin="0", ClampMax="100"))
    float MaximumWindmillPercent = 20.f;
    /** Starter torque; used when this shaft is the highest-numbered core. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Core Starter Torque (N m)", ClampMin="0"))
    float StarterTorqueNm = 400.f;
    /** Core speed at which starter motoring authority tapers to zero. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Starter Disengagement Speed (%)", ClampMin="0", ClampMax="100"))
    float StarterDisengagePercent = 25.f;
    /** Dimensionless torque gain versus shaft speed percent. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Torque Gain Curve"))
    FRuntimeFloatCurve TorqueCurve;
    /** Dimensionless gain versus speed percent, positive power demand and inlet recovery. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Torque Gain Map"))
    FAircraftRegularTable TorqueMap;
    FAircraftEngineSpoolSettings() = default;
    FAircraftEngineSpoolSettings(float RPM, float Idle, float Acceleration, float Starter)
        : RatedRPM(RPM), IdlePercent(Idle), AccelerationSeconds(Acceleration), StarterTorqueNm(Starter) {}
};

USTRUCT(BlueprintType)
struct FAircraftEngineSettings
{
    GENERATED_BODY()
    /** Independent exhaust geometry, actuator schedules and cockpit calibration. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Nozzle", meta=(DisplayName="Exhaust Nozzle", EditCondition="Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet", EditConditionHides))
    FAircraftEngineNozzleSettings Nozzle;
    /** Continuous or staged augmentor calibration. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Augmentation Calibration", EditCondition="bHasAfterburner && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    FAircraftAugmentationSettings Augmentation;
    /** Total turbine shafts; free-turbine turboprops include the N1 power shaft and require at least two. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="Turbine Spool Count", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp", EditConditionHides))
    EAircraftEngineSpoolCount SpoolCount = EAircraftEngineSpoolCount::Two;
    /** Independent shaft settings; N1 drives turboprop propellers, highest-numbered shaft is the core. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="N1 Shaft", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp", EditConditionHides))
    FAircraftEngineSpoolSettings N1;
    /** Independent shaft settings; N1 drives turboprop propellers, highest-numbered shaft is the core. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="N2 Shaft", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp && SpoolCount != EAircraftEngineSpoolCount::One", EditConditionHides))
    FAircraftEngineSpoolSettings N2 = FAircraftEngineSpoolSettings(12000.f,55.f,1.5f,600.f);
    /** Independent shaft settings; N1 drives turboprop propellers, highest-numbered shaft is the core. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Spool", meta=(DisplayName="N3 Shaft", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp && SpoolCount == EAircraftEngineSpoolCount::Three", EditConditionHides))
    FAircraftEngineSpoolSettings N3 = FAircraftEngineSpoolSettings(15000.f,55.f,1.5f,600.f);
    /** Minimum core speed for turbine combustion. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Start", meta=(DisplayName="Core Light-Off Speed (%)", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0", ClampMax="100"))
    float LightoffCorePercent = 15.f;
    /** Minimum selected core speed for augmentor ignition. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Afterburner Core Threshold (%)", EditCondition="bHasAfterburner && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides, ClampMin="0", ClampMax="100"))
    float AfterburnerCoreThresholdPercent = 85.f;
    /** Minimum forward throttle detent for reheat eligibility, independent of rotor coastdown. One is military power; the separate afterburner input requests augmentation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Afterburner Minimum Throttle Fraction", EditCondition="bHasAfterburner && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides, ClampMin="0", ClampMax="1"))
    float AfterburnerMinimumThrottleFraction = 1.f;
    /** Mechanical resisting torque applied to seized rotors; its momentum reaction reaches the airframe. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Damage", meta=(DisplayName="Seizure Braking Torque (N m)", ClampMin="0"))
    float SeizureBrakingTorqueNm = 5000.f;
    /** Inhibits reverse without current supporting contact; disable only for an aircraft supporting airborne reverse. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Reverse Requires Ground Contact", EditCondition="bReverseAvailable", EditConditionHides))
    bool bReverseRequiresGroundContact = true;
    /** Positive engine power at full negative throttle, relative to forward maximum. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Maximum Reverse Power Fraction", EditCondition="bReverseAvailable", EditConditionHides, ClampMin="0", ClampMax="1"))
    float MaximumReversePowerFraction = 0.5f;
    /** Fully deployed reverse axial force relative to the same unreversed engine thrust. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Jet Reverse Effectiveness", EditCondition="bReverseAvailable && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides, ClampMin="0", ClampMax="1"))
    float JetReverseEffectiveness = 0.5f;
    /** Time for a healthy jet cowl to travel from stowed to deployed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Reverser Deployment Time (s)", EditCondition="bReverseAvailable && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides, ClampMin="0"))
    float ReverserDeploySeconds = 1.f;
    /** Time for a healthy jet cowl to travel from deployed to stowed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Reverser Stow Time (s)", EditCondition="bReverseAvailable && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides, ClampMin="0"))
    float ReverserStowSeconds = 1.f;
    /** Maximum rotor-speed excess above idle before a cowl may move. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Reverse Idle Speed Margin (%)", EditCondition="bReverseAvailable && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides, ClampMin="0", ClampMax="100"))
    float ReverseIdleMarginPercent = 2.f;
    /** Applied power tolerance permitting arcade cowl transit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Arcade Reverse Idle Power Margin", EditCondition="bReverseAvailable && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides, ClampMin="0", ClampMax="1"))
    float ArcadeReverseIdlePowerMargin = 0.02f;
    /** Oil pressure target at accessory running-idle speed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Oil", meta=(DisplayName="Idle Oil Pressure (psi)", ClampMin="0"))
    float IdleOilPressurePsi = 30.f;
    /** Unregulated pressure target at accessory rated speed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Oil", meta=(DisplayName="Rated Oil Pressure (psi)", ClampMin="0"))
    float RatedOilPressurePsi = 80.f;
    /** Relief-valve regulated maximum pressure. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Oil", meta=(DisplayName="Oil Relief Pressure (psi)", ClampMin="0"))
    float OilReliefPressurePsi = 100.f;
    /** Accessory RPM divided by core or crankshaft RPM. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Oil", meta=(DisplayName="Accessory Drive Ratio", ClampMin="0.001"))
    float AccessoryDriveRatio = 1.f;
    /** Physical pressure response time; arcade mode maps pressure directly. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Oil", meta=(DisplayName="Oil Pressure Response Time (s)", ClampMin="0"))
    float OilPressureResponseSeconds = 0.25f;
    /** Optional pressure fraction of rated pressure versus accessory RPM fraction of rated RPM; baked on GT. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Oil", meta=(DisplayName="Oil Pressure Calibration"))
    FRuntimeFloatCurve OilPressureCurve;
    /** Ignition exhaust-temperature target before startup-envelope decay; actual physical temperature retains thermal lag. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Thermal", meta=(DisplayName="Startup EGT Peak Target (C)"))
    float StartupEGTPeakCelsius = 650.f;
    /** Ignition turbine-temperature target before startup-envelope decay. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Thermal", meta=(DisplayName="Startup TIT Peak Target (C)", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float StartupTITPeakCelsius = 1000.f;
    /** Linear envelope decay after every successful ignition; zero disables the surge. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Thermal", meta=(DisplayName="Startup Thermal Decay Duration (s)", ClampMin="0"))
    float StartupThermalDecaySeconds = 3.f;
    /** Crankshaft rotational inertia excluding the mechanically linked propeller. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(DisplayName="Crankshaft Inertia (kg m2)", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0.001"))
    float CrankshaftInertiaKgM2 = 0.3f;
    /** Piston crankshaft spin about the forward rotor axis. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Crankshaft Rotor Sense")) int32 CrankshaftRotorSense = 1;
    /** Propeller spin relative to its driving crankshaft/N1 shaft. GearRatio remains positive. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Gearbox Rotation Sense")) int32 GearboxRotationSense = 1;
    /** Downstream distance/diameter -> remaining wake increment; empty means ideal unmixed flow. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Propwash Mixing Curve")) FRuntimeFloatCurve PropwashMixingCurve;
    /** Piston running-idle reference for initialization and accessory telemetry. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(DisplayName="Idle Crankshaft Speed (RPM)", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0.001"))
    float IdleCrankshaftRPM = 700.f;
    /** Minimum crankshaft speed for piston ignition and combustion. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(DisplayName="Cranking Ignition Speed (RPM)", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0"))
    float CrankingLightoffRPM = 200.f;
    /** Starter torque applied to the linked crankshaft and propeller below idle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(DisplayName="Crankshaft Starter Torque (N m)", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0"))
    float CrankshaftStarterTorqueNm = 40.f;
    /** Available manifold-pressure fraction at zero power demand. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(DisplayName="Closed-Throttle MAP Fraction", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0", ClampMax="1"))
    float ClosedThrottleMAPFraction = 0.35f;
    /** Viscous drivetrain friction at the drive shaft; reflected through the gearbox. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Shaft Friction (N m per rad/s)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0"))
    float ShaftFrictionNmPerRadPerSecond = 0.03f;
    /** Physical shaft torque ceiling used when converting available turbine power to drive torque. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Maximum Drive-Shaft Torque (N m)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop", EditConditionHides, ClampMin="0.001"))
    float MaximumShaftTorqueNm = 1000.f;
    /** Turboprop shaft power at running core idle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Idle Shaft Power Fraction", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop", EditConditionHides, ClampMin="0", ClampMax="1"))
    float IdleShaftPowerFraction = 0.05f;
    /** Static zero-thrust blade-pitch datum for reduced-order coefficients and reverse scheduling. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Zero-Thrust Reference Pitch (rad)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float ZeroThrustPitchRadians = -0.05f;
    /** Fallback signed thrust coefficient at maximum reverse pitch. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Static Reverse Thrust Coefficient", EditCondition="bReverseAvailable && (Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp)", EditConditionHides, ClampMax="0"))
    float StaticReversePropellerCT = -0.10f;
    /** Fallback resisting torque coefficient at maximum reverse pitch. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Static Reverse Torque Coefficient", EditCondition="bReverseAvailable && (Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp)", EditConditionHides, ClampMin="0"))
    float StaticReversePropellerCQ = 0.018f;
    /** Fallback lift/thrust coefficient at the normal maximum blade pitch. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="High-Pitch Thrust Coefficient", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0"))
    float HighPitchPropellerCT = 0.20f;
    /** Fallback resisting torque coefficient at the normal maximum blade pitch. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="High-Pitch Torque Coefficient", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0"))
    float HighPitchPropellerCQ = 0.06f;
    /** Fallback static thrust coefficient at the feather stop. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Feathered Thrust Coefficient", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0"))
    float FeatheredPropellerCT = 0.f;
    /** Fallback resisting torque coefficient at the feather stop. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Feathered Torque Coefficient", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0"))
    float FeatheredPropellerCQ = 0.001f;
    /** Representative blade-section radius divided by propeller tip radius for fallback inflow resolution. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Propeller Reference Radius Fraction", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0.001", ClampMax="1"))
    float PropellerReferenceRadiusFraction = 0.7f;
    /** Physical governor integrator travel calibration with position-stop anti-windup. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Governor Integral Limit (RPM s)", EditCondition="(Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp) && (PropellerControl == EAircraftPropellerControl::ConstantSpeed || bConstantSpeedPropeller)", EditConditionHides, ClampMin="0"))
    float GovernorIntegralLimitRPMSeconds = 1000.f;
    /** Passive disk drag remaining at authored feather pitch. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Feathered Windmill Drag Fraction", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides, ClampMin="0", ClampMax="1"))
    float FeatheredWindmillDragFraction = 0.15f;
    /** Optional jet thrust grid indexed by corrected N1, Mach and altitude; empty uses the reduced-order thrust estimate. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(DisplayName="Installed Net Thrust Map", EditCondition="Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet", EditConditionHides))
    FAircraftRegularTable NetThrustMap;
    /** Optional propeller thrust coefficient grid versus advance ratio, blade pitch and RPM; empty uses the static coefficient. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Thrust Coefficient Map (CT)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    FAircraftRegularTable PropellerCTMap;
    /** Optional propeller torque coefficient grid versus advance ratio, blade pitch and RPM; empty uses the static coefficient. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Torque Coefficient Map (CQ)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    FAircraftRegularTable PropellerCQMap;
    /** Optional piston torque multiplier grid versus crankshaft RPM percent, manifold pressure and mixture; empty uses one. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(DisplayName="Crankshaft Torque Gain Map", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    FAircraftRegularTable PistonTorqueMap;
    /** Installed inlet pressure-recovery factor used for corrected spool flow and jet thrust. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(ClampMin="0", ClampMax="1", DisplayName="Inlet Pressure Recovery", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float InletPressureRecovery=1.f;
    /** Drive-shaft RPM divided by propeller RPM; one means direct drive. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Drivetrain", meta=(DisplayName="Drive Shaft / Propeller RPM Ratio", ClampMin="0.001", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float GearRatio=1.f;
    /** Declares installed jet cowl or propeller reverse-pitch hardware. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Reverse", meta=(DisplayName="Reverse Hardware Available"))
    bool bReverseAvailable=false;
    /** Minimum normal-operation propeller blade pitch in radians. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Minimum Forward Pitch (rad)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float PropellerMinPitchRadians=0.f;
    /** Maximum normal-operation propeller blade pitch in radians. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Maximum Forward Pitch (rad)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float PropellerMaxPitchRadians=1.f;
    /** Physical response time (zero means instantaneous; arcade maps directly) for engine exhaust and turbine temperature telemetry. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Physical Thermal Response Time (s)", ClampMin="0"))
    float ThermalTimeSeconds=1.f;

    /** Declares whether MaxThrust/maps are already net, or whether ram drag is subtracted once. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(DisplayName="Jet Thrust Definition", DisplayPriority="0", EditCondition="Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet", EditConditionHides))
    EAircraftThrustDefinition ThrustDefinition = EAircraftThrustDefinition::NetReducedOrder;
    /** Sea-level core airflow used to calculate gross jet momentum thrust. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(ClampMin="0", DisplayName="Core Air Mass Flow (kg/s)", EditCondition="ThrustDefinition == EAircraftThrustDefinition::GrossMomentum && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    float CoreAirMassFlowKgPerSecond = 0.f;
    /** Effective jet exhaust speed used by the gross-momentum thrust model. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(ClampMin="0", DisplayName="Exhaust Velocity (m/s)", EditCondition="ThrustDefinition == EAircraftThrustDefinition::GrossMomentum && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    float ExhaustVelocityMps = 0.f;
    /** Static pressure-thrust addition in the gross-momentum jet model. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(ClampMin="0", DisplayName="Pressure Thrust (N)", EditCondition="ThrustDefinition == EAircraftThrustDefinition::GrossMomentum && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    float PressureThrustN = 0.f;

    /** Reduced-order maximum thrust in newtons; also used by the simple-spool fallback. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(DisplayName="Maximum Reduced Thrust (N)"))
    float MaxThrust = 10000.f;
    /** Throttle response speed in the airframe's simple arcade-spool path; physical spools use inertia and acceleration times. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Response", meta=(DisplayName="Arcade Power Slew (1/s)"))
    float ThrottleSpoolRate = 1.f;
    /** Enables the afterburner state machine and augmented jet thrust when requested by the pilot. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Afterburner Available", EditCondition="Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet", EditConditionHides))
    bool bHasAfterburner = false;
    /** Multiplies jet net thrust while the afterburner is active. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Afterburner Thrust Multiplier", EditCondition="bHasAfterburner && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    float AfterburnerMultiplier = 1.f;
    /** Optional Mach multiplier for reduced-order jet thrust when no net-thrust table is authored. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thrust", meta=(DisplayName="Reduced Thrust Mach Multiplier", EditCondition="Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet", EditConditionHides))
    FRuntimeFloatCurve ThrustVsMachCurve;
    /** Selects the jet, turboprop or piston-propeller simulation branch and which engine settings apply. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine", meta=(DisplayName="Engine Archetype", DisplayPriority="0"))
    EAircraftEngineArchetype Archetype = EAircraftEngineArchetype::Turbofan;
    /** Time spent priming fuel before afterburner ignition. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(DisplayName="Afterburner Priming Time (s)", EditCondition="bHasAfterburner && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    float AfterburnerPrimeSeconds = 1.5f;
    /** Time spent lighting the afterburner before it becomes active. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(ClampMin="0", DisplayName="Afterburner Light (s)", EditCondition="bHasAfterburner && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    float AfterburnerLightSeconds = 0.25f;
    /** Full active augmentation fuel increment. Unlit phases reserve this fuel without consuming the full increment. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Afterburner", meta=(ClampMin="0", DisplayName="Afterburner Fuel Flow (kg/s)", EditCondition="bHasAfterburner && (Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet)", EditConditionHides))
    float AfterburnerFuelFlowKgPerSecond = 0.f;
    // Package migration only. No PT code or snapshot baking reads these fields.
    UPROPERTY() float NozzleMinAreaM2 = 1.f;
    UPROPERTY() float NozzleMaxAreaM2 = 1.f;
    UPROPERTY() float NozzleSlewM2PerSecond = 1.f;
    /** Propeller diameter used in advance ratio, thrust and torque equations. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Propeller Diameter (m)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float PropellerDiameterM = 1.f;
    /** Selects an independent N1 power turbine; otherwise N1 is a gas-generator shaft mechanically driving the propeller. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Drivetrain", meta=(DisplayName="Free Power Turbine", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop", EditConditionHides))
    bool bFreeTurbine = false;
    /** Enables the propeller RPM governor even when Propeller Control is not set to Constant Speed. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Enable RPM Governor Override", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    bool bConstantSpeedPropeller = false;
    /** Minimum running fuel demand even at low throttle. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Fuel", meta=(ClampMin="0", DisplayName="Idle Fuel Flow (kg/s)"))
    float IdleFuelFlowKgPerSecond = 0.05f;
    /** Reduced-deck TSFC in kg/(N*s), used only for positive net jet thrust. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Fuel", meta=(ClampMin="0", DisplayName="Jet TSFC (kg/(N s))", EditCondition="Archetype == EAircraftEngineArchetype::Turbofan || Archetype == EAircraftEngineArchetype::Turbojet", EditConditionHides))
    float TSFCKgPerNewtonSecond = 0.000021f;
    /** Shaft-engine BSFC in kg/J. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Fuel", meta=(ClampMin="0", DisplayName="Shaft BSFC (kg/J)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float BSFCKgPerJoule = 0.000000125f;
    /** Exhaust gas temperature target at running idle, in Celsius. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thermal", meta=(DisplayName="Idle Exhaust Gas Temperature (C)"))
    float IdleEGTCelsius = 420.f;
    /** Exhaust gas temperature target at maximum dry power, in Celsius. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thermal", meta=(DisplayName="Maximum Exhaust Gas Temperature (C)"))
    float MaxEGTCelsius = 920.f;
    /** Turbine inlet temperature target at running idle, in Celsius. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thermal", meta=(DisplayName="Idle Turbine Inlet Temperature (C)", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float IdleTITCelsius = 650.f;
    /** Turbine inlet temperature target at maximum dry power, in Celsius. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Thermal", meta=(DisplayName="Maximum Turbine Inlet Temperature (C)", EditCondition="Archetype != EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float MaxTITCelsius = 1450.f;
    /** Rated shaft power: fixed shafts calibrate drive torque at rated shaft RPM; free turbines supply load-dependent power. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Drivetrain", meta=(ClampMin="0", DisplayName="Rated Shaft Power (W)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float MaximumShaftPowerW = 134000.f;
    /** Regulated absolute manifold-pressure limit; compressor/ambient supply may be lower. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(ClampMin="0", DisplayName="Maximum Manifold Pressure (Pa)", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float MaximumManifoldPressurePa = 101325.f;
    /** Compressor outlet/inlet absolute-pressure ratio. One preserves naturally aspirated intake; Maximum Manifold Pressure remains the regulator limit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(ClampMin="1", DisplayName="Compressor Pressure Ratio", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float CompressorPressureRatio = 1.f;
    /** Optional pressure-ratio schedule: X=crankshaft speed percent, Y=ambient pressure Pa, output=ratio >=1. Constant extrapolation only. Encodes an automatic gear schedule, not manual supercharger control. Empty uses Compressor Pressure Ratio. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(DisplayName="Compressor Pressure Ratio Map", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    FAircraftRegularTable CompressorPressureRatioMap;
    /** Time constant of piston manifold-pressure response. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Piston", meta=(ClampMin="0", DisplayName="Manifold Pressure Time (s)", EditCondition="Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float ManifoldPressureTimeSeconds = 0.25f;
    /** Selects fixed, manual or governed propeller blade-pitch control. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Propeller Control", DisplayPriority="0", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    EAircraftPropellerControl PropellerControl = EAircraftPropellerControl::None;
    /** Propeller rotational inertia used in shaft torque integration. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(ClampMin="0", DisplayName="Propeller Inertia (kg m2)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float PropellerInertiaKgM2 = 1.f;
    /** Reference propeller speed for the governor and shaft equations. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(ClampMin="0", DisplayName="Rated Propeller (RPM)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float RatedPropellerRPM = 2500.f;
    /** Proportional pitch correction from propeller RPM error. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(ClampMin="0", DisplayName="Governor Proportional Gain (rad/RPM)", EditCondition="(Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp) && (PropellerControl == EAircraftPropellerControl::ConstantSpeed || bConstantSpeedPropeller)", EditConditionHides))
    float GovernorGain = 0.005f;
    /** Integral pitch correction from accumulated propeller RPM error. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(ClampMin="0", DisplayName="Governor Integral Gain (rad/(RPM s))", EditCondition="(Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp) && (PropellerControl == EAircraftPropellerControl::ConstantSpeed || bConstantSpeedPropeller)", EditConditionHides))
    float GovernorIntegralGain = 0.001f;
    /** Maximum blade-pitch change rate. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(ClampMin="0", DisplayName="Propeller Pitch Slew (rad/s)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float PropellerPitchSlewRadiansPerSecond = 0.5f;
    /** Blade pitch commanded when feathering to reduce windmilling drag. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Feather Pitch (rad)", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float FeatherPitchRadians = 1.45f;
    /** Blade pitch commanded for reverse thrust. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(DisplayName="Reverse Pitch (rad)", EditCondition="(Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp) && bReverseAvailable", EditConditionHides))
    float ReversePitchRadians = -0.35f;
    /** CT at minimum forward pitch and zero axial flow, interpolated through authored pitch anchors when no map exists. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(ClampMin="0", DisplayName="Minimum Forward Pitch CT", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float StaticPropellerCT = 0.10f;
    /** CQ at minimum forward pitch and zero axial flow, interpolated through authored pitch anchors when no map exists. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Propeller", meta=(ClampMin="0", DisplayName="Minimum Forward Pitch CQ", EditCondition="Archetype == EAircraftEngineArchetype::Turboprop || Archetype == EAircraftEngineArchetype::PistonProp", EditConditionHides))
    float StaticPropellerCQ = 0.018f;
    /** Effective area for unpowered propeller drag or unpowered jet inlet spillage drag. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Damage", meta=(ClampMin="0", DisplayName="Windmill Drag Area (m2)"))
    float WindmillDragAreaM2 = 0.5f;
    /** Drag coefficient for an unpowered free rotor: propeller windmilling or jet inlet spillage. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Damage", meta=(ClampMin="0", DisplayName="Windmill Drag Coefficient"))
    float WindmillDragCoefficient = 0.8f;
    /** Drag coefficient for a seized propeller or blocked jet inlet. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Damage", meta=(ClampMin="0", DisplayName="Stopped Rotor Drag Coefficient"))
    float StoppedRotorDragCoefficient = 1.1f;
    /** Exposed drag area left on the aircraft when this engine is detached. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Engine|Damage", meta=(ClampMin="0", DisplayName="Exposed Mount Drag Area (m2)"))
    float ExposedMountDragAreaM2 = 0.f;
    // Load-only flat schema. Never baked or exposed as authoring controls.
    UPROPERTY() FAircraftRegularTable N1TorqueMap;
    UPROPERTY() FAircraftRegularTable N2TorqueMap;
    UPROPERTY() float RotorInertiaN1KgM2 = 1.f;
    UPROPERTY() float RotorInertiaN2KgM2 = 1.f;
    UPROPERTY() float RatedN1RPM = 8000.f;
    UPROPERTY() float RatedN2RPM = 12000.f;
    UPROPERTY() float IdleN1Percent = 25.f;
    UPROPERTY() float IdleN2Percent = 55.f;
    UPROPERTY() float StarterTorqueN1Nm = 400.f;
    UPROPERTY() float StarterTorqueN2Nm = 600.f;
    UPROPERTY() float N1AccelerationSeconds = 2.5f;
    UPROPERTY() float N2AccelerationSeconds = 1.5f;
    UPROPERTY() float CoastdownSeconds = 5.f;
    UPROPERTY() float LightoffN2Percent = 15.f;
    UPROPERTY() float AfterburnerN2ThresholdPercent=85.f;
    UPROPERTY() FRuntimeFloatCurve N1TorqueCurve;
    UPROPERTY() FRuntimeFloatCurve N2TorqueCurve;

};

/** Applies the shipped F110-GE-129 reduced-order reference calibration on the game thread. */
AIRCRAFTFLIGHTRUNTIME_API void InitializeF110GE129Defaults_GameThread(FAircraftEngineSettings& Settings);

UCLASS(BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftEngineConfig : public UPrimaryDataAsset
{
    GENERATED_BODY()
public:
    UAircraftEngineConfig();
    virtual void Serialize(FArchive& Ar) override;
    virtual void PostLoad() override;
    /** Versioned migration of legacy package data; never called by the physics thread. */
    void MigrateLegacySettings_GameThread();
    void MigrateLegacyNozzle_GameThread();
    void MigrateSpoolDeceleration_GameThread();
private:
    int32 LoadedEngineSchemaVersion=3;
public:
    /** Engine archetype, thrust, spool, fuel, thermal and propeller authoring data. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine", meta=(DisplayName="Settings"))
    FAircraftEngineSettings Settings;
};

USTRUCT(BlueprintType)
struct FAircraftEngineSlot
{
    GENERATED_BODY()
    /** Engine data asset whose settings are baked into this installed engine slot. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Engine Asset"))
    TObjectPtr<UAircraftEngineConfig> EngineAsset = nullptr;
    /** Engine thrust application point relative to body datum, in metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Mount Position M"))
    FVector MountPositionM = FVector::ZeroVector;
    /** Inlet position relative to the engine mount in engine-local metres. Zero uses the mount. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Inlet Offset Local M"))
    FVector InletOffsetLocalM = FVector::ZeroVector;
    /** Rotation of the engine thrust axis relative to the aircraft body. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Mount Orientation"))
    FQuat MountOrientation = FQuat::Identity;
    /** Tank array indices this engine can draw from with crossfeed closed. Empty means disconnected. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Plumbing", meta=(DisplayName="Fuel Tanks"))
    TArray<int32> FuelTanks;
    /** Initial engine state when the physics configuration is installed. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Start Condition"))
    EAircraftEngineStartCondition StartCondition = EAircraftEngineStartCondition::Cold;
    // Serialization tombstone only. Negative legacy installations require an authored engine variant.
    UPROPERTY() int32 RotorSense = 1;
    /** Station indices receiving this slot's propwash. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(DisplayName="Propwash Station Indices"))
    TArray<int32> PropwashStationIndices;
    /** Maximum pilot-commanded thrust-vector pitch angle for this mounted engine. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0", Units="rad", DisplayName="Maximum Vector Pitch (rad)"))
    float MaximumVectorPitchRadians = 0.f;
    /** Maximum pilot-commanded thrust-vector yaw angle for this mounted engine. */
    UPROPERTY(AdvancedDisplay, EditAnywhere, BlueprintReadWrite, Category="Aircraft", meta=(ClampMin="0", Units="rad", DisplayName="Maximum Vector Yaw (rad)"))
    float MaximumVectorYawRadians = 0.f;
};

