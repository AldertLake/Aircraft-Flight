// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Curves/CurveFloat.h"
#include "Common/AircraftFlightEnums.h"
#include "Controls/AircraftTrimTypes.h"
#include "AircraftDataTypes.generated.h"


// =============================================================================
//  PID CONTROLLER
// =============================================================================

USTRUCT(BlueprintType)
struct FFlightPIDController
{
    GENERATED_BODY()

    /** Proportional gain */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float Kp = 1.0f;

    /** Integral gain */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float Ki = 0.0f;

    /** Derivative gain */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float Kd = 0.0f;

    /** Minimum allowed control output */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float MinOutput = -1.0f;

    /** Maximum allowed control output */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float MaxOutput = 1.0f;

    /** Anti-windup limit for accumulated integral error */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "PID")
    float IntegralClamp = 1.0f;

    /** Accumulated error for integral calculation */
    UPROPERTY(Transient)
    float IntegralAccumulator = 0.0f;

    /** Previous error for derivative calculation */
    UPROPERTY(Transient)
    float PreviousError = 0.0f;

    /** Tracks if previous error has been initialized */
    UPROPERTY(Transient)
    bool bHasPreviousError = false;

    FFlightPIDController() = default;

    FFlightPIDController(float InKp, float InKi, float InKd, float InMinOut = -1.0f, float InMaxOut = 1.0f, float InIntClamp = 1.0f)
        : Kp(InKp), Ki(InKi), Kd(InKd), MinOutput(InMinOut), MaxOutput(InMaxOut), IntegralClamp(InIntClamp)
    {
    }

    void Reset()
    {
        IntegralAccumulator = 0.0f;
        PreviousError = 0.0f;
        bHasPreviousError = false;
    }

    float Update(float Error, float DeltaTime)
    {
        if (DeltaTime <= 0.0f)
        {
            return FMath::Clamp(Error * Kp, MinOutput, MaxOutput);
        }

        // 1. Proportional term
        const float P = Kp * Error;

        // 2. Derivative term (rate of change of error)
        float D = 0.0f;
        if (bHasPreviousError)
        {
            const float ErrorRate = (Error - PreviousError) / DeltaTime;
            D = Kd * ErrorRate;
        }
        else
        {
            bHasPreviousError = true;
        }
        PreviousError = Error;

        // 3. Integral term with conditional anti-windup clamping
        const float TentativeOutput = P + (Ki * IntegralAccumulator) + D;
        const bool bSaturatedHigh = (TentativeOutput >= MaxOutput && Error > 0.0f);
        const bool bSaturatedLow = (TentativeOutput <= MinOutput && Error < 0.0f);

        if (!bSaturatedHigh && !bSaturatedLow)
        {
            IntegralAccumulator += Error * DeltaTime;
            if (IntegralClamp > 0.0f)
            {
                IntegralAccumulator = FMath::Clamp(IntegralAccumulator, -IntegralClamp, IntegralClamp);
            }
        }
        const float I = Ki * IntegralAccumulator;

        // 4. Clamped output
        return FMath::Clamp(P + I + D, MinOutput, MaxOutput);
    }

    /**
     * Specialized PID update for angular errors (radians).
     * Uses shortest angular delta between frames to eliminate derivative kick across the +/- PI boundary.
     */
    float UpdateAngle(float AngleError, float DeltaTime)
    {
        const float NormalizedAngleError = FMath::FindDeltaAngleRadians(0.0f, AngleError);

        if (DeltaTime <= 0.0f)
        {
            return FMath::Clamp(NormalizedAngleError * Kp, MinOutput, MaxOutput);
        }

        // 1. Proportional term
        const float P = Kp * NormalizedAngleError;

        // 2. Derivative term using shortest angular difference across +/- PI wrap
        float D = 0.0f;
        if (bHasPreviousError)
        {
            const float AngularDelta = FMath::FindDeltaAngleRadians(PreviousError, NormalizedAngleError);
            const float AngleRate = AngularDelta / DeltaTime;
            D = Kd * AngleRate;
        }
        else
        {
            bHasPreviousError = true;
        }
        PreviousError = NormalizedAngleError;

        // 3. Integral term with conditional anti-windup clamping
        const float TentativeOutput = P + (Ki * IntegralAccumulator) + D;
        const bool bSaturatedHigh = (TentativeOutput >= MaxOutput && NormalizedAngleError > 0.0f);
        const bool bSaturatedLow = (TentativeOutput <= MinOutput && NormalizedAngleError < 0.0f);

        if (!bSaturatedHigh && !bSaturatedLow)
        {
            IntegralAccumulator += NormalizedAngleError * DeltaTime;
            if (IntegralClamp > 0.0f)
            {
                IntegralAccumulator = FMath::Clamp(IntegralAccumulator, -IntegralClamp, IntegralClamp);
            }
        }
        const float I = Ki * IntegralAccumulator;

        // 4. Clamped output
        return FMath::Clamp(P + I + D, MinOutput, MaxOutput);
    }

    float UpdateWithDerivative(float Error, float Derivative, float DeltaTime)
    {
        if (DeltaTime <= 0.0f)
        {
            return FMath::Clamp(Error * Kp, MinOutput, MaxOutput);
        }

        const float P = Kp * Error;
        const float D = Kd * Derivative;

        const float TentativeOutput = P + (Ki * IntegralAccumulator) + D;
        const bool bSaturatedHigh = (TentativeOutput >= MaxOutput && Error > 0.0f);
        const bool bSaturatedLow = (TentativeOutput <= MinOutput && Error < 0.0f);

        if (!bSaturatedHigh && !bSaturatedLow)
        {
            IntegralAccumulator += Error * DeltaTime;
            if (IntegralClamp > 0.0f)
            {
                IntegralAccumulator = FMath::Clamp(IntegralAccumulator, -IntegralClamp, IntegralClamp);
            }
        }
        const float I = Ki * IntegralAccumulator;

        PreviousError = Error;
        bHasPreviousError = true;

        return FMath::Clamp(P + I + D, MinOutput, MaxOutput);
    }
};


USTRUCT(BlueprintType)
struct FAircraftPhysicsProperties
{
    GENERATED_BODY()

    /** Overall mass of the aircraft in kg. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Aircraft Mass (kg)"))
    float AircraftMass = 1500.0f;

    /** If true, overrides the automatically calculated center of mass with the CenterOfMass vector. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Override Center of Mass", InlineEditConditionToggle))
    bool bOverrideCOM = false;

    /** Custom center of mass location relative to the root component. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Center of Mass Offset", EditCondition = "bOverrideCOM"))
    FVector CenterOfMass = FVector::ZeroVector;

    /** Scales the calculated inertia tensor of the aircraft. Values > 1 make rotation more sluggish. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Physics Settings", meta = (DisplayName = "Inertia Tensor Scale"))
    FVector InertiaScale = FVector(1.0f, 1.0f, 1.0f);
};

// =============================================================================
//  FLIGHT CONFIG
//
//  All aircraft-specific data. Stored in SI units throughout.
//  The physics tick converts to Chaos (cm) units internally — never pre-convert.
//
//  AERODYNAMIC REFERENCE LENGTHS:
//    Pitching moment   → Mean Aerodynamic Chord  (MeanAerodynamicChord_m)
//    Rolling  moment   → Wingspan                (Wingspan_m)
//    Yawing   moment   → Wingspan                (Wingspan_m)
//
//  THREAD SAFETY:
//    UCurveFloat* fields are GAME THREAD ONLY.
//    Call BakeCurves() once on the game thread before first tick.
//    Physics tick reads only from BakedCurves (plain float arrays).
//
//  REQUIRED COMPONENT SETUP (BeginPlay / OnComponentCreated):
//    MeshComp->SetEnableGravity(false);      // We own gravity
//    MeshComp->SetLinearDamping(0.0f);       // We own drag
//    MeshComp->SetAngularDamping(0.0f);      // We own angular damping
//    Authoritative component leases the root native NeverSleep policy; PT evolution owns activation.
// =============================================================================



// =============================================================================
//  AIRCRAFT INPUT DOMAINS
//
//  FAircraftInput holds complete latched pilot intent, reused by the physics callback across substeps.
//  Drive these from your InputAction bindings in the pawn subclass.
//
//  Sign convention (standard aviation):
//    Pitch: +1 = nose up    (pull stick back)
//    Roll:  +1 = right wing down  (stick right)
//    Yaw:   +1 = nose right       (right rudder)
//
//  COLD ENGINE START (latched once through the component):
//    SetEnginePowerState(true, true, false, Index); // crank, ignite, admit fuel
//    SetThrottleInput(1.f, Index);                 // one engine, full dry demand
//  Running engines can release the starter with (false, true, false, Index).
//  Actual startup and acceleration depend on the authored engine and airframe.
// =============================================================================

/** Immediate steering shaping and physics-thread hydraulic brake pressure slew. */
USTRUCT(BlueprintType)
struct FGearControlSettings
{
    GENERATED_BODY()

    /** Immediate signed steering response exponent. 1 is linear; 2 is squared. Each wheel's SteeringRateDegreesPerSecond is the sole physical steering slew. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.01", UIMin = "0.01"))
    float SteeringResponseExponent = 2.0f;

    /** Maximum hydraulic wheel-brake pressure increase per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float WheelBrakeApplicationRate = 6.0f;

    /** Maximum hydraulic wheel-brake pressure decrease per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Ground Control", meta = (ClampMin = "0.0", UIMin = "0.0"))
    float WheelBrakeReleaseRate = 10.0f;
};

/** Raw pilot wheel-brake and nosewheel steering commands. */
USTRUCT(BlueprintType)
struct FGroundControlInput
{
    GENERATED_BODY()

    /** Ground steering request [-1, 1]. Positive = steer right. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    float SteeringInput = 0.f;

    /** Raw left brake-channel request [0, 1]; routed to wheels assigned to the left channel. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    float LeftChannelBrake = 0.f;

    /** Raw right brake-channel request [0, 1]; routed to wheels assigned to the right channel. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    float RightChannelBrake = 0.f;

    /** Latched parking-brake switch state. It requests full pressure on both brake sides. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    bool bParkingBrakeEngaged = false;
    /** Retraction lever: false = gear down, true = gear up. */
    UPROPERTY(BlueprintReadWrite, Category = "Ground Control")
    bool bGearRetractionInput = false;
};

/** Complete, value-owned physical command for one engine slot. */
USTRUCT(BlueprintType)
struct FEngineCommandInput
{
    GENERATED_BODY()

    /** Signed throttle: positive forward power, negative reverse power, zero idle. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(ClampMin="-1", ClampMax="1", DisplayName="Signed Throttle"))
    float Throttle = 0.f;
    /** Fuel-air mixture fraction for piston engines. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Mixture Fraction", ClampMin="0", ClampMax="1"))
    float Mixture = 1.f;
    /** Governor RPM request as a fraction of authored rated propeller RPM. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Propeller RPM Demand", ClampMin="0", ClampMax="1"))
    float PropellerRPM = 1.f;
    /** Signed manual pitch request mapped to authored forward pitch stops. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Manual Propeller Pitch", ClampMin="-1", ClampMax="1"))
    float PropellerPitch = 0.f;
    /** Signed normalized mount-local pitch-vector request. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Thrust Vector Pitch", ClampMin="-1", ClampMax="1"))
    float ThrustVectorPitch = 0.f;
    /** Signed normalized mount-local yaw-vector request. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Thrust Vector Yaw", ClampMin="-1", ClampMax="1"))
    float ThrustVectorYaw = 0.f;
    /** Requests mechanical cranking subject to authored starter disengagement. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Starter"))
    bool bStarter = false;
    /** Enables ignition when speed and admitted fuel permit combustion. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Ignition"))
    bool bIgnition = false;
    /** Cuts combustion while allowing physical cranking or windmilling. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Fuel Cutoff"))
    bool bCutoff = true;
    /** Continuous augmentor demand subject to core, fuel, nozzle and reverse interlocks. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Augmentation Fraction", ClampMin="0", ClampMax="1"))
    float AugmentationFraction = 0.f;
    /** Commands authored feather pitch with priority over reverse. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Engine Control", meta=(DisplayName="Feather Propeller"))
    bool bFeather = false;
    /** Sanitize public/native/network input before crossing the physics boundary. */
    FEngineCommandInput Sanitized() const
    {
        FEngineCommandInput Result = *this;
        auto Safe = [](float Value, float Min, float Max, float Fallback)
        {
            return FMath::IsFinite(Value) ? FMath::Clamp(Value, Min, Max) : Fallback;
        };
        Result.Throttle = Safe(Throttle, -1.f, 1.f, 0.f);
        Result.AugmentationFraction = Safe(AugmentationFraction, 0.f, 1.f, 0.f);
        Result.Mixture = Safe(Mixture, 0.f, 1.f, 1.f);
        Result.PropellerRPM = Safe(PropellerRPM, 0.f, 1.f, 1.f);
        Result.PropellerPitch = Safe(PropellerPitch, -1.f, 1.f, 0.f);
        Result.ThrustVectorPitch = Safe(ThrustVectorPitch, -1.f, 1.f, 0.f);
        Result.ThrustVectorYaw = Safe(ThrustVectorYaw, -1.f, 1.f, 0.f);
        return Result;
    }
};

USTRUCT(BlueprintType)
struct FFlightControlInput
{
    GENERATED_BODY()

    UPROPERTY(BlueprintReadOnly, Category="Flight Control") FTrimCommandInput Trim;

    // Pitch axis [-1, 1]. +1 = nose up.
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float PitchInput = 0.f;

    // Roll axis [-1, 1]. +1 = right wing down. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float RollInput = 0.f;

    // Yaw axis [-1, 1]. +1 = nose right. */
    UPROPERTY(BlueprintReadWrite, Category = "Flight Control")
    float YawInput = 0.f;

     // Flap deployment [0, 1]. 0 = retracted, 1 = fully extended.
     // Increases CL and CD, creates nose-down pitch moment, lowers stall AoA.
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float FlapInput = 0.f;

    // Speed brake in the Air. 
    UPROPERTY(BlueprintReadWrite, Category = "Surfaces Control")
    float AirBrakeInput = 0.f;

#if WITH_DEV_AUTOMATION_TESTS
    // Development equation oracle only: neither reflected nor present in Shipping.
    EAircraftControlLaw RequestedControlLaw=EAircraftControlLaw::SimpleRateDemand;
    bool bControlLawRequestPresent=false;
#endif
};

USTRUCT(BlueprintType)
struct FFuelCommandInput
{
    GENERATED_BODY()
    /** Open tank boost pumps / supply valves, bits 0..15. Native unsigned mask. */
    UPROPERTY()
    uint32 TankFeedOpenMask = 0xFFFF;
    /** Active authored tank-to-tank transfer routes, bits 0..31. */
    UPROPERTY()
    uint32 FuelTransferEnabledMask = 0;
    UPROPERTY(BlueprintReadWrite, Category = "Fuel Control")
    bool bCrossfeedOpen = false;
    UPROPERTY(BlueprintReadWrite, Category = "Fuel Control")
    bool bFuelDumping = false;
};

namespace AircraftEngineSelection
{
    /** Setter-only selector: expand over installed engines on the authoritative game thread. INDEX_NONE stays invalid. */
    inline constexpr int32 AllEngines = -2;
}

namespace AircraftInputLimits
{
    inline constexpr uint8 MaxEngines = 8;
}

/** Complete value-owned aircraft command snapshot shared by GT and PT. */
USTRUCT(BlueprintType)
struct FAircraftInput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadWrite, Category = "Aircraft Input")
    FFlightControlInput FlightControlInput;
    /** Fixed native slots in authored engine order; no dynamic PT storage. */
    UPROPERTY()
    FEngineCommandInput EngineCommandInput[AircraftInputLimits::MaxEngines];
    /** Installed engine count, maintained from the validated configuration. */
    UPROPERTY(BlueprintReadOnly, Category = "Aircraft Input")
    uint8 EnginesNumber = 0;
    UPROPERTY(BlueprintReadWrite, Category = "Aircraft Input")
    FGroundControlInput GroundControlInput;
    UPROPERTY(BlueprintReadWrite, Category = "Aircraft Input")
    FFuelCommandInput FuelCommandInput;

    bool NetSerialize(FArchive& Ar, UPackageMap* Map, bool& bOutSuccess)
    {
        bOutSuccess = false;
        Ar << EnginesNumber;
        if (EnginesNumber > AircraftInputLimits::MaxEngines)
        {
            Ar.SetError();
            return false;
        }
        auto& F = FlightControlInput;
        Ar << F.PitchInput << F.RollInput << F.YawInput << F.FlapInput << F.AirBrakeInput;
#if WITH_DEV_AUTOMATION_TESTS
        if(Ar.IsLoading()){F.RequestedControlLaw=EAircraftControlLaw::SimpleRateDemand;F.bControlLawRequestPresent=false;}
#endif
        F.Trim.Serialize(Ar);
        auto& G = GroundControlInput;
        Ar << G.SteeringInput << G.LeftChannelBrake << G.RightChannelBrake;
        Ar << G.bParkingBrakeEngaged << G.bGearRetractionInput;
        auto& Fuel = FuelCommandInput;
        Ar << Fuel.TankFeedOpenMask << Fuel.FuelTransferEnabledMask << Fuel.bCrossfeedOpen << Fuel.bFuelDumping;
        for (auto& E : EngineCommandInput)
        {
            Ar << E.Throttle << E.Mixture << E.PropellerRPM << E.PropellerPitch << E.ThrustVectorPitch << E.ThrustVectorYaw;
            Ar << E.AugmentationFraction << E.bStarter << E.bIgnition << E.bCutoff << E.bFeather;
        }
        bOutSuccess = !Ar.IsError();
        return bOutSuccess;
    }
};

template<> struct TStructOpsTypeTraits<FAircraftInput> : TStructOpsTypeTraitsBase2<FAircraftInput>
{
    enum { WithNetSerializer = true };
};

// =============================================================================
//  FFlightOutput
//
//  Everything the physics simulation computes for the game thread.
//  Written each substep by FAircraftPhysicsAsync, read via ReceiveDataFromPhysicsThread().
//  Use for: HUD, avionics, audio, VFX, damage, mission logic, AI.
// =============================================================================
 
USTRUCT(BlueprintType)
struct FFlightAeroOutput
{
    GENERATED_BODY()

    /** True from JetFlight wheel contact, or supporting chassis/custom contact when its gear is disabled. */
    UPROPERTY(BlueprintReadOnly, Category = "State", meta = (DisplayName = "Has Ground Contact"))
    bool bHasGroundContact = false;

    /** Aircraft body yaw rate in degrees per second. */
    UPROPERTY(BlueprintReadOnly, Category = "Ground Control", meta = (DisplayName = "Body Yaw Rate (deg/s)"))
    float BodyYawRateDegreesPerSecond = 0.f;

    /** Current multiplier on the flight controller's yaw-rate damping term. */
    UPROPERTY(BlueprintReadOnly, Category = "Ground Control", meta = (DisplayName = "Ground Yaw Damper Scale"))
    float GroundYawDamperScale = 1.f;

    // ── Speed & atmosphere ────────────────────────────────────────────────────

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "True Airspeed (m/s)"))
    float TrueAirspeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Equivalent Airspeed (m/s)"))
    float EquivalentAirspeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Calibrated Airspeed (m/s)"))
    float CalibratedAirspeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Ground Speed (m/s)"))
    float GroundSpeedMps = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Mach"))
    float CurrentMach = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Dynamic Pressure"))
    float DynPressure = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Air Density"))
    float AirDensity = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Static Pressure (Pa)"))
    float StaticPressurePa = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Static Temperature (K)"))
    float StaticTemperatureK = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Speed of Sound (m/s)"))
    float SpeedOfSoundMps = 0.f;

    /** Angle of attack (°). +ve = nose above velocity vector. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Angle of Attack (deg)"))
    float AoA_Degrees = 0.f;

    /** Sideslip angle beta (deg). Positive means a positive rightward air-relative velocity component in body FRD. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Sideslip Angle (deg)"))
    float SideslipAngle_Degrees = 0.f;

    /** Altitude above WorldSeaLevelZ_cm (m). Negative = below sea level. */
    UPROPERTY(BlueprintReadOnly, Category = "Speed", meta = (DisplayName = "Altitude (m)"))
    float Altitude_m = 0.f;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data", meta = (DisplayName = "Geopotential Altitude (m)"))
    float GeopotentialAltitudeM = 0.f;

    /** Resolved world-space atmospheric velocity at COM in m/s, including mean wind, weather offset and gusts. */
    UPROPERTY(BlueprintReadOnly, Category="Air Data") FVector WindVelocityWorldMps=FVector::ZeroVector;

    /** Measured distance to the resolved local surface plane; valid only for Collision or Ocean. */
    UPROPERTY(BlueprintReadOnly, Category="Air Data") float HeightAboveSurfaceM=0.f;
    /** Completed downward search clearance; this is not a measured AGL. */
    UPROPERTY(BlueprintReadOnly, Category="Air Data") float SurfaceHeightLowerBoundM=0.f;
    UPROPERTY(BlueprintReadOnly, Category="Air Data") EAircraftSurfaceReference SurfaceReference=EAircraftSurfaceReference::Unavailable;

    UPROPERTY(BlueprintReadOnly, Category = "Air Data")
    bool bAtmosphereOutOfRange = false;

    // ── G-force ───────────────────────────────────────────────────────────────

    /** Axial g (body +Z, spine). +1g level, +9g hard pull, -1g inverted. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Axial G"))
    float GForce_Axial = 1.f;

    /** Lateral g (body +Y, right wing). Non-zero in uncoordinated turns. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Lateral G"))
    float GForce_Lateral = 0.f;

    /** Longitudinal g (body +X, nose). +ve = accelerating, -ve = braking. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Longitudinal G"))
    float GForce_Longitudinal = 0.f;

    /** Vector magnitude of all three g components. */
    UPROPERTY(BlueprintReadOnly, Category = "G-Force", meta = (DisplayName = "Total G"))
    float GForce_Total = 1.f;

    // ── Stall ─────────────────────────────────────────────────────────────────

    /** Stall status requires meaningful flow (section dynamic pressure >=1 Pa); it never gates aerodynamic forces. */
    UPROPERTY(BlueprintReadOnly, Category = "Stall", meta = (DisplayName = "Is Stalled"))
    bool bIsStalled = false;

    /** Flow-qualified [0, 1] warning intensity: smoothed in lumped mode, maximum qualifying station separation in station mode. Drives audio/shake/VFX; zero without meaningful flow. */
    UPROPERTY(BlueprintReadOnly, Category = "Stall", meta = (DisplayName = "Stall Intensity"))
    float StallIntensity = 0.f;

};
 




USTRUCT(BlueprintType)
struct FAircraftAnimRate
{
    GENERATED_BODY()

    // --- Flight Control Rates (0.0 to 1.0) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float PitchRate = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float RollRate = 0.5f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Flight Controls")
    float YawRate = 0.5f;

    // --- Secondary Control Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Secondary Controls")
    float FlapsRate = 0.0f;   

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Secondary Controls")
    float AirbrakeRate = 0.0f;  

    // --- Landing Gear Rates ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float WheelsRetractRate = 0.0f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Landing Gear")
    float BrakeRate = 0.0f;  

};


UENUM(BlueprintType)
enum class EAircraftBindingType : uint8
{   
    BoneRotation    UMETA(DisplayName = "Bone Rotation"),
    BoneScale       UMETA(DisplayName = "Bone Scale"),
    BoneLocation    UMETA(DisplayName = "Bone Location") 
};

UENUM(BlueprintType)
enum class ETurbofanAxis : uint8
{
    RollAxis	UMETA(DisplayName = "X Axis (Roll)"),
    PitchAxis	UMETA(DisplayName = "Y Axis (Pitch)"),
    YawAxis		UMETA(DisplayName = "Z Axis (Yaw)")
};

USTRUCT(BlueprintType)
struct FAircraftFanConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Identity")
    FName BoneName;

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    ETurbofanAxis SpinAxis = ETurbofanAxis::RollAxis;

    /* Fan RPM at 100% N1. Propeller bindings use measured propeller RPM directly. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    float MaxRPM = 2500.0f;

    /* If true, blends with other nodes/surfaces (vital for tilt-rotors or vectoring nozzles) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};

// --- MAIN STRUCT (CLEANED) ---

USTRUCT(BlueprintType)
struct FAircraftSurfaceConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    FName BoneName;

    // --- SELECTOR ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    EAircraftBindingType TargetType = EAircraftBindingType::BoneRotation;

    // --- ROTATION SETTINGS (Interpolates Rotators) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneRotation", EditConditionHides))
    FRotator MinRotation = FRotator::ZeroRotator;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneRotation", EditConditionHides))
    FRotator MaxRotation = FRotator::ZeroRotator;

    // --- SCALE SETTINGS (Interpolates Vectors) ---
    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneScale", EditConditionHides))
    FVector MinScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneScale", EditConditionHides))
    FVector MaxScale = FVector(1.0f, 1.0f, 1.0f);

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneLocation", EditConditionHides))
    FVector MinLocation = FVector::ZeroVector;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, meta = (EditCondition = "TargetType == EAircraftBindingType::BoneLocation", EditConditionHides))
    FVector MaxLocation = FVector::ZeroVector;

    // --- LOGIC CONTROL ---
    // If True: Adds this rotation to any existing rotation on the bone (Perfect for Elevons).
    // If False: Overwrites any previous rotation (Last one wins).
    UPROPERTY(EditAnywhere, BlueprintReadWrite)
    bool bAccumulate = true;
};


UENUM(BlueprintType)
enum class EAircraftAnimResponseMode : uint8
{
    Smooth        UMETA(DisplayName = "Smooth Response"),
    FastResponse  UMETA(DisplayName = "Fast Response"),
    Instant       UMETA(DisplayName = "Instant Response")
};


USTRUCT(BlueprintType)
struct FAircraftAnimResponseConfig
{
    GENERATED_BODY()

    // Which interpolation style to use for this surface group.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Mode"))
    EAircraftAnimResponseMode ResponseMode = EAircraftAnimResponseMode::Smooth;

    // How fast the surface responds. Higher = faster interpolation.
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Animation", meta = (DisplayName = "Response Speed", EditCondition = "ResponseMode != EAircraftAnimResponseMode::Instant", ClampMin = "0.0001", ClampMax = "20.0", UIMin = "0.0001", UIMax = "20.0"))
    float ResponseSpeed = 1.0f;
};


