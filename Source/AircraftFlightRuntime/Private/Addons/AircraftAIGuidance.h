// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Addons/AircraftAIController.h"
#include "Controls/AircraftControlTypes.h"
#include "Simulation/AircraftPhysicsTypes.h"
struct FFlightConfiguration;

/** GT-owned exact native revision. No current mutable author or UObject curves. */
struct FAircraftControlLawRevisionMetadata;
struct FAircraftAIPilotModel
{
    uint64 Revision=0;
    FName Entry;
    FGuid ProviderId;
    FAircraftControlPhysicsConfig Controls;
    TSharedPtr<const FAircraftControlLawRevisionMetadata> Source;
};
struct FAircraftAIObservation
{
    FVector PositionM = FVector::ZeroVector, VelocityMps = FVector::ZeroVector;
    FVector RatesFRD = FVector::ZeroVector, WindMps = FVector::ZeroVector;
    FQuat Orientation = FQuat::Identity;
    float CAS = 0, TAS = 0, AoADegrees = 0, BetaDegrees = 0, BankDegrees = 0, PitchDegrees = 0;
    float Gravity = 9.80665f, GroundBlend = 0, GroundSpeed = 0;
    float StaticPressurePa = 101325.f, SoundSpeedMps = 340.294f;
    float Density = 1.225f, DynamicPressure = 0, NormalLoadG = 1, StructuralPositiveG = 9, StructuralNegativeG = 3;
    bool bGround = false, bStalled = false, bFresh = false, bEnginesRunning = false, bGearUsable = false, bWheelSupport = false;
    bool bEngineTelemetryValid = false, bAfterburnerAvailable = false;
    bool bGearRetracted = false, bSurfaceClearanceValid = false;
    float SurfaceClearanceM = 0.f; // Conservative root clearance above supporting-gear datum.
    FName ControlLawEntry;
    FGuid ProviderId;
    TSharedPtr<const FAircraftAIPilotModel> NativePilot;
    // Legacy author-based numeric fixtures only; live observations use NativePilot.
    FAircraftBuiltInControlPolicy PilotPolicy{true,false,false};
    const FAircraftControlSettings* Controls = nullptr;
    const FFlightConfiguration* Configuration = nullptr;
    int64 Epoch = 0, Revision = 0;
};
struct FAircraftAIGuidance
{
    FVector TargetM = FVector::ZeroVector;
    float BankDegrees = 0, ClimbMps = 0, SpeedCAS = 0;
    float Afterburner = 0;
    float FlareEntrySinkMps = 0; // Retained measured entry sink, shared with final/flare prediction.
    float ThrottleOverride = -1, Brake = 0, Steering = 0, Flap = -1, Airbrake = 0;
    bool bPreserveDevices = false; // Stale telemetry or a control hitch cannot issue device transitions.
    bool bMatchThrottleOnRelease = false; // Planned departure power only; temporary fallback preserves speed trim.
    bool bGroundTrack = false, bGearDown = false, bParking = false, bForcePitch = false;
    bool bFormationPowerControl = false; // Only unsuspended formation may use automatic augmentation.
    bool bFormationSpeedPrediction = false; // Airspeed response is forecast only, never a physical force.
    float FormationSpeedResponseSeconds = 20.f;
    bool bStoppingEnvelope = false; // Sensing only: powered reaction interval followed by full braking.
    float PitchDegrees = 0;
    float PitchResponseSeconds = 0; // Optional attitude response; zero uses the normal flight-path response.
};
/** GT samples only; pure guidance never reads the target actor. */
struct FAircraftAIFormationMotion
{
    FVector PositionM = FVector::ZeroVector, VelocityMps = FVector::ZeroVector, Heading = FVector::ForwardVector;
    FVector AccelerationMps2 = FVector::ZeroVector;
    float HeadingRateRadians = 0.f, HeadingAccelerationRadians = 0.f;
    float MeanVerticalVelocityMps = 0.f;
    bool bUseMeanVerticalVelocity = false; // Guidance observation only; feasibility still uses the raw motion.
};
struct FAircraftAIFormationSolution
{
    FAircraftAIGuidance Guidance;
    float RangeM = 0.f, SlotErrorM = 0.f, ClosingSpeedMps = 0.f;
    float BearingDegrees = 0.f, HeightOffsetM = 0.f;
    FVector RelativeVelocityMps = FVector::ZeroVector;
    bool bWithinRange = false, bWithinAngle = false, bWithinHeight = false, bPredictedWithin = false;
    bool bMatchable = true;
    FString Reason;
};
struct FAircraftAIGearDecision
{
    bool bRetracted = false;
    const TCHAR* Reason = TEXT("Gear held");
};
struct FAircraftAIControlMemory
{
    FVector DirectIntegral = FVector::ZeroVector;
    FVector RateIntegral = FVector::ZeroVector;
    float SpeedIntegral = 0, FormationPowerIntegral = 0;
    bool bFormationPowerActive = false;
    float LastThrottle = 0;
    bool bThrottleHandoffPending = false;
};
struct FAircraftAIControls
{
    FVector Stick = FVector::ZeroVector; // roll, pitch, yaw
    float Throttle = 0, Afterburner = 0;
    float PitchRateDemandDegrees = 0;
    float NormalLoadDemand = 1;
};
struct FAircraftAIDepartureDistances
{
    float TakeoffM = 0, AccelerateStopM = 0;
    float RequiredM() const { return FMath::Max(TakeoffM,AccelerateStopM); }
};
struct FAircraftAIArrivalPath
{
    TArray<FVector> Points;
    float LengthM = 0, RadiusM = 0;
};
/** Landing forecast follows mission guidance and predicts gear contact only within the runway.
 * Contact changes the forecast, never the real body; actual rollout still requires telemetry. */
struct FAircraftAIRunwayPrediction
{
    FVector ThresholdM = FVector::ZeroVector, EndM = FVector::ZeroVector;
    float WidthM = 0, TrackOffsetM = 0;
    bool bGearReady = true;
    float CorrectionSeconds = 0; // Initial held bank/climb correction, then shared final/flare guidance.
};
/** An explicit forecast outcome, never observed ground contact. Rejected contact ends prediction. */
struct FAircraftAILandingPrediction
{
    bool bContact = false, bRejected = false;
    float ContactSeconds = -1.f;
    FVector ContactPositionM = FVector::ZeroVector;
    FString Reason;
};
/** Fixed-world collision query region. At most five disjoint boxes cover the swept body
 * outside the runway prism and above its surface; permitted support is the only omitted volume. */
struct FAircraftAIRunwayQueryVolume
{
    FVector CenterM = FVector::ZeroVector, HalfExtentM = FVector::ZeroVector;
    FQuat Orientation = FQuat::Identity;
    const TCHAR* Region = TEXT("full_body");
};
namespace AircraftAI
{
    float FormationCAS(const FAircraftAIObservation& O, float TAS);
    float FormationTAS(const FAircraftAIObservation& O, float CAS);
    bool ValidateFormationSettings(const FAircraftAIFormationSettings& F, float MinimumRangeM, float MaximumRangeM, FString& Reason);
    FVector FormationRegionOffset(const FVector& LocalOffsetM, float MinimumRangeM, float MaximumRangeM,
        const FAircraftAIFormationSettings& F, bool bCenter, const FVector& CenterAxes = FVector::ZeroVector);
    FAircraftAIFormationSolution FormationGuidance(const FAircraftAIObservation& O, const FAircraftAIFormationMotion& Target,
        float MinimumRangeM, float MaximumRangeM, const FAircraftAISettings& S,
        const FAircraftAIFormationSettings& Formation = FAircraftAIFormationSettings{}, bool bJoined = false, FVector* RecoverySides = nullptr);
    bool ValidateSettings(const FAircraftAISettings& S, FString& Reason);
    bool ValidateAircraftConfiguration(const FAircraftAISettings& S, const FFlightConfiguration& C, FString& Reason,const FAircraftAIObservation* NativeObservation=nullptr);
    /** True only when one simultaneous point of the measured segment enters the destination's horizontal/vertical acceptance volume. */
    bool ReachedLocation(const FVector& PreviousM, const FVector& CurrentM, const FVector& GoalM, const FAircraftAISettings& S);
    FAircraftAIGearDecision GearCommand(const FAircraftAIObservation& O, const FAircraftAIGuidance& G,
        const FAircraftAISettings& S, bool bCurrentRetracted, bool bHeightValid, float HeightM, float AirborneSeconds);
    float WingspanM(const FAircraftAIObservation& O);
    float MaximumAoADegrees(const FAircraftAIObservation& O);
    float MaximumLoadG(const FAircraftAIObservation& O);
    float MaximumRollRateDegrees(const FAircraftAIObservation& O);
    bool ValidateRunway(const FAircraftAIRunway& R, FString& Reason);
    float TurnRadius(float TAS, float Gravity, float BankDegrees);
    float FeasibleBank(const FAircraftAISettings& S, const FAircraftAIObservation& O);
    float StopDistance(float GroundSpeed, const FAircraftAISettings& S);
    FAircraftAIDepartureDistances DepartureDistances(float GroundSpeed, float RotationTAS, float AlongWind, const FAircraftAISettings& S);
    void RunwayCoordinates(const FVector& PositionM, const FVector& ThresholdM, const FVector& Direction,
        float& Along, float& Across);
    bool InsideAirspace(const FVector& PositionM, const FAircraftAIAirspace& A, float MarginM = 0);
    bool ValidateAirspace(const FAircraftAIAirspace& A, const FAircraftAISettings& S,
        const FAircraftAIObservation& O, float CruiseTAS, FString& Reason);
    FAircraftAIGuidance GuideTo(const FAircraftAIObservation& O, const FVector& TargetM, float SpeedCAS,
        const FAircraftAISettings& S);
    FAircraftAIGuidance PatrolGuidance(const FAircraftAIObservation& O, const FAircraftAIAirspace& Airspace, const FAircraftAISettings& S);
    /** Tangent turn-straight-turn arrivals ending on runway heading, followed by a straight roll-out lead. */
    bool ArrivalPaths(const FAircraftAIObservation& O,const FVector& Gate,const FVector& RunwayDirection,
        const FAircraftAISettings& S,TArray<FAircraftAIArrivalPath>& Paths,FString& Reason);
    /** Capture an extended final track inside a reachable correction corridor, independent of exact gate passage. */
    bool CanCaptureFinal(const FAircraftAIObservation& O,const FVector& Threshold,const FVector& Direction,
        float WidthM,const FAircraftAISettings& S);
    FVector RouteTarget(const FVector& Position,TArray<FVector>& Route,float LookaheadM);
    FAircraftAIControls Control(const FAircraftAIObservation& O, const FAircraftAIGuidance& G,
        const FAircraftAISettings& S, float Dt, FAircraftAIControlMemory& Memory);
    float RunwaySurfaceZ(const FVector& PositionM, const FAircraftAIRunwayPrediction& R);
    bool InsideRunway(const FVector& PositionM, const FAircraftAIRunwayPrediction& R, float LateralInsetM = 0.f);
    int32 RunwayQueryVolumes(const FVector& CenterA, const FVector& CenterB, const FQuat& BodyRotation,
        const FVector& BodyHalfExtentM, const FAircraftAIRunwayPrediction& R, float SurfaceToleranceM,
        FAircraftAIRunwayQueryVolume (&Volumes)[5]);
    float FlareEntryHeightM(float GroundSpeed, const FAircraftAISettings& S, float EntrySinkMps = -1.f);
    float LandingClimbMps(float GroundSpeed, float HeightM, float AlongM, const FAircraftAISettings& S, float EntrySinkMps = -1.f);
    void Predict(const FAircraftAIObservation& O, const FAircraftAIGuidance& G, const FAircraftAISettings& S,
        TArray<FAircraftAITrajectoryPoint>& Points, const FAircraftAIRunwayPrediction* Landing = nullptr, FAircraftAILandingPrediction* LandingResult = nullptr);
    /** Minimum relative separation over a continuous interval, not just at its endpoints. */
    float MovingSeparation(const FVector& AircraftStart, const FVector& AircraftEnd,
        const FVector& ObstacleStart, const FVector& ObstacleEnd);
    float IntegrateLimited(float Integral, float Error, float Gain, float Dt, float Proportional,
        float Minimum, float Maximum);
}
