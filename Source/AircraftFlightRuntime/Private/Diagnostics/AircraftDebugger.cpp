// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "LandingGear/AircraftGearMath.h"

#include "Aircraft/AircraftComponent.h"
#include "Diagnostics/AircraftDiagnosticTypes.h"
#include "Simulation/AircraftPhysicsTypes.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "Engine/Canvas.h"
#include "DisplayDebugHelpers.h"
#include "Engine/Engine.h"

#if !(UE_BUILD_SHIPPING)

DEFINE_LOG_CATEGORY_STATIC(LogJetFlightDiagnostics, Log, All);

namespace
{
    const TCHAR* BrakeSideText(EGearBrakeSide Side)
    {
        switch (Side)
        {
        case EGearBrakeSide::Left: return TEXT("LEFT");
        case EGearBrakeSide::Right: return TEXT("RIGHT");
        case EGearBrakeSide::Both:
        default: return TEXT("BOTH/MAX");
        }
    }

    const TCHAR* SurfaceReferenceText(EAircraftSurfaceReference Source)
    {
        switch(Source)
        {
        case EAircraftSurfaceReference::Collision: return TEXT("COLLISION");
        case EAircraftSurfaceReference::Ocean: return TEXT("OCEAN");
        case EAircraftSurfaceReference::LowerBound: return TEXT("SEARCH LOWER BOUND");
        default: return TEXT("UNAVAILABLE");
        }
    }

    // One field list serves the HUD and full-precision logs. All formatting stays on GT.
    struct FEngineDiagnosticReading
    {
        const TCHAR* Label;
        EAircraftEngineTelemetryField Field;
        float FAircraftEngineOutput::* Value;
        const TCHAR* Units;
        int32 DisplayDecimals;
    };

    const FEngineDiagnosticReading EngineReadings[] =
    {
        {TEXT("Applied throttle"), EAircraftEngineTelemetryField::AppliedThrottle, &FAircraftEngineOutput::AppliedThrottle, TEXT("signed"), 3},
        {TEXT("Net thrust"), EAircraftEngineTelemetryField::Thrust, &FAircraftEngineOutput::NetThrustN, TEXT("N"), 1},
        {TEXT("N1"), EAircraftEngineTelemetryField::N1, &FAircraftEngineOutput::N1Percent, TEXT("%"), 1},
        {TEXT("N2"), EAircraftEngineTelemetryField::N2, &FAircraftEngineOutput::N2Percent, TEXT("%"), 1},
        {TEXT("N3"), EAircraftEngineTelemetryField::N3, &FAircraftEngineOutput::N3Percent, TEXT("%"), 1},
        {TEXT("Crankshaft"), EAircraftEngineTelemetryField::Crankshaft, &FAircraftEngineOutput::CrankshaftRPM, TEXT("RPM"), 1},
        {TEXT("Accessory"), EAircraftEngineTelemetryField::Accessory, &FAircraftEngineOutput::AccessoryRPM, TEXT("RPM"), 1},
        {TEXT("Oil pressure"), EAircraftEngineTelemetryField::OilPressure, &FAircraftEngineOutput::OilPressurePsi, TEXT("psi"), 2},
        {TEXT("Fuel"), EAircraftEngineTelemetryField::FuelFlow, &FAircraftEngineOutput::FuelFlowKgPerSecond, TEXT("kg/s"), 6},
        {TEXT("Requested fuel"), EAircraftEngineTelemetryField::FuelDemand, &FAircraftEngineOutput::RequestedFuelFlowKgPerSecond, TEXT("kg/s"), 6},
        {TEXT("AB fuel"), EAircraftEngineTelemetryField::FuelDemand, &FAircraftEngineOutput::AfterburnerFuelFlowKgPerSecond, TEXT("kg/s"), 6},
        {TEXT("EGT"), EAircraftEngineTelemetryField::EGT, &FAircraftEngineOutput::ExhaustGasTemperatureC, TEXT("C"), 1},
        {TEXT("TIT"), EAircraftEngineTelemetryField::TIT, &FAircraftEngineOutput::TurbineInletTemperatureC, TEXT("C"), 1},
        {TEXT("Nozzle area"), EAircraftEngineTelemetryField::Nozzle, &FAircraftEngineOutput::NozzleAreaM2, TEXT("m2"), 4},
        {TEXT("Nozzle percent"), EAircraftEngineTelemetryField::Nozzle, &FAircraftEngineOutput::NozzleAreaPercent, TEXT("%"), 1},
        {TEXT("NozzleThroatPosition"), EAircraftEngineTelemetryField::NozzleTravel, &FAircraftEngineOutput::NozzleThroatPosition, TEXT("fraction"), 4},
        {TEXT("NozzleExitPosition"), EAircraftEngineTelemetryField::NozzleTravel, &FAircraftEngineOutput::NozzleExitPosition, TEXT("fraction"), 4},
        {TEXT("NozzleThroatTargetPosition"), EAircraftEngineTelemetryField::NozzleTravel, &FAircraftEngineOutput::NozzleThroatTargetPosition, TEXT("fraction"), 4},
        {TEXT("NozzleExitTargetPosition"), EAircraftEngineTelemetryField::NozzleTravel, &FAircraftEngineOutput::NozzleExitTargetPosition, TEXT("fraction"), 4},
        {TEXT("NozzleThroatAreaM2"), EAircraftEngineTelemetryField::Nozzle, &FAircraftEngineOutput::NozzleThroatAreaM2, TEXT("m2"), 4},
        {TEXT("NozzleExitAreaM2"), EAircraftEngineTelemetryField::Nozzle, &FAircraftEngineOutput::NozzleExitAreaM2, TEXT("m2"), 4},
        {TEXT("NozzleIndicationPercent"), EAircraftEngineTelemetryField::NozzleIndication, &FAircraftEngineOutput::NozzleIndicationPercent, TEXT("%"), 4},
        {TEXT("NozzleHydraulicPressurePsi"), EAircraftEngineTelemetryField::NozzleHydraulics, &FAircraftEngineOutput::NozzleHydraulicPressurePsi, TEXT("psi"), 4},
        {TEXT("RequestedAugmentationFraction"), EAircraftEngineTelemetryField::Augmentation, &FAircraftEngineOutput::RequestedAugmentationFraction, TEXT("fraction"), 4},
        {TEXT("AppliedAugmentationFraction"), EAircraftEngineTelemetryField::Augmentation, &FAircraftEngineOutput::AppliedAugmentationFraction, TEXT("fraction"), 4},
        {TEXT("NozzleThrustDelta"), EAircraftEngineTelemetryField::NozzleCorrections, &FAircraftEngineOutput::NozzleThrustDelta, TEXT("delta"), 4},
        {TEXT("NozzleFuelDelta"), EAircraftEngineTelemetryField::NozzleCorrections, &FAircraftEngineOutput::NozzleFuelDelta, TEXT("delta"), 4},
        {TEXT("Inlet recovery"), EAircraftEngineTelemetryField::Inlet, &FAircraftEngineOutput::InletPressureRecovery, TEXT("ratio"), 4},
        {TEXT("MAP"), EAircraftEngineTelemetryField::MAP, &FAircraftEngineOutput::ManifoldAbsolutePressurePa, TEXT("Pa"), 1},
        {TEXT("Propeller"), EAircraftEngineTelemetryField::Propeller, &FAircraftEngineOutput::PropellerRPM, TEXT("RPM"), 1},
        {TEXT("Blade pitch"), EAircraftEngineTelemetryField::Propeller, &FAircraftEngineOutput::PropellerBladePitchDegrees, TEXT("deg"), 2},
        {TEXT("Shaft power"), EAircraftEngineTelemetryField::Shaft, &FAircraftEngineOutput::ShaftPowerW, TEXT("W"), 1},
        {TEXT("Shaft torque"), EAircraftEngineTelemetryField::Shaft, &FAircraftEngineOutput::ShaftTorqueNm, TEXT("Nm"), 1},
        {TEXT("Reverser deployment"), EAircraftEngineTelemetryField::Reverser, &FAircraftEngineOutput::ReverserDeployPercent, TEXT("fraction"), 3},
    };

    FString EngineReadingText(const FAircraftEngineOutput& Engine, const FEngineDiagnosticReading& Reading, bool bLog)
    {
        if ((Engine.ValidFields & int32(Reading.Field)) == 0) return TEXT("UNAVAILABLE");
        const float Value = Engine.*Reading.Value;
        if (!FMath::IsFinite(Value)) return TEXT("INVALID (non-finite)");
        return FString::Printf(TEXT("%+.*f %s"), bLog ? 6 : Reading.DisplayDecimals, Value, Reading.Units);
    }

    template<typename T> FString EngineEnumText(T Value)
    {
        const UEnum* Enum = StaticEnum<T>();
        const int64 Index = int64(Value);
        return Enum && Enum->IsValidEnumValue(Index) ? Enum->GetNameStringByValue(Index) : TEXT("UNKNOWN");
    }

    FString EngineStatusText(int32 StatusFlags)
    {
        const struct { EAircraftEngineStatus Flag; const TCHAR* Label; } Flags[] =
        {
            {EAircraftEngineStatus::Running, TEXT("Running")},
            {EAircraftEngineStatus::SpoolingUp, TEXT("SpoolingUp")},
            {EAircraftEngineStatus::SpoolingDown, TEXT("SpoolingDown")},
            {EAircraftEngineStatus::Reverse, TEXT("Reverse")},
            {EAircraftEngineStatus::Flameout, TEXT("Flameout")},
            {EAircraftEngineStatus::Starved, TEXT("Starved")},
            {EAircraftEngineStatus::Feathered, TEXT("Feathered")},
            {EAircraftEngineStatus::Starter, TEXT("Starter")},
            {EAircraftEngineStatus::Overtemperature, TEXT("Overtemperature")},
            {EAircraftEngineStatus::Seized, TEXT("Seized")},
            {EAircraftEngineStatus::Detached, TEXT("Detached")},
            {EAircraftEngineStatus::Arcade, TEXT("Arcade")},
            {EAircraftEngineStatus::UncalibratedPropwashMixing, TEXT("UncalibratedPropwashMixing")}
        };
        FString Result;
        uint32 Unknown = uint32(StatusFlags);
        for (const auto& Flag : Flags)
        {
            if ((uint32(StatusFlags) & uint32(Flag.Flag)) == 0) continue;
            if (!Result.IsEmpty()) Result += TEXT(" | ");
            Result += Flag.Label;
            Unknown &= ~uint32(Flag.Flag);
        }
        if (Unknown)
        {
            if (!Result.IsEmpty()) Result += TEXT(" | ");
            Result.Appendf(TEXT("Unknown(0x%X)"), Unknown);
        }
        return Result.IsEmpty() ? FString(TEXT("None")) : Result;
    }

    void AppendControlDiagnostics(FString& Snapshot, const TCHAR* Label, const FAircraftInput& Input, int32 EngineCount)
    {
        Snapshot.Appendf(TEXT("\n[%s] Pitch/roll/yaw: %+.4f/%+.4f/%+.4f | Flap/airbrake: %.4f/%.4f | Retracted: %d"
            "\nSteering: %+.4f | Brake L/R: %.4f/%.4f | Parking: %d"
            "\nTransfer enabled: 0x%X | Feed open: 0x%X"),
            Label, Input.Flight.Pitch, Input.Flight.Roll, Input.Flight.Yaw, Input.Flight.Flaps, Input.Flight.AirBrake,
            int32(Input.Gear.bGearRetracted), Input.Gear.Steering, Input.Gear.LeftBrake,
            Input.Gear.RightBrake, int32(Input.Gear.bParkingBrake),
            Input.Fuel.FuelTransferEnabledMask, Input.Fuel.TankFeedOpenMask);
        const int32 BoundedEngines = FMath::Clamp(EngineCount, 0, AircraftInputLimits::MaxEngines);
        for (int32 Index = 0; Index < BoundedEngines; ++Index)
        {
            const auto& Engine = Input.Engines[Index];
            Snapshot.Appendf(TEXT("\n[%s ENGINE INDEX %d] Throttle/mixture/prop RPM request/prop pitch: %.4f/%.4f/%.4f/%.4f"
                " | Vector pitch/yaw: %+.4f/%+.4f | Starter/ignition/cutoff/feather: %d/%d/%d/%d | Augmentation: %.6f"),
                Label, Index, Engine.Throttle, Engine.Mixture, Engine.PropellerRPM, Engine.PropellerPitch,
                Engine.ThrustVectorPitch, Engine.ThrustVectorYaw, int32(Engine.bStarter), int32(Engine.bIgnition),
                int32(Engine.bCutoff), int32(Engine.bFeather), Engine.AugmentationFraction);
        }
    }
}

void UAircraftComponent::UpdateDiagnosticSnapshotLogging(float DeltaTime)
{
    if (!bEnableDebugMode || !bLogDiagnosticSnapshots || UE_LOG_ACTIVE(LogJetFlightDiagnostics, Display) == false)
    {
        DiagnosticSnapshotElapsedSeconds = 0.0f;
        return;
    }

    const float Interval = FMath::Max(
        FMath::IsFinite(DiagnosticSnapshotInterval) ? DiagnosticSnapshotInterval : 1.0f,
        0.1f);
    DiagnosticSnapshotElapsedSeconds += FMath::IsFinite(DeltaTime) ? FMath::Max(DeltaTime, 0.0f) : 0.0f;
    if (DiagnosticSnapshotElapsedSeconds < Interval)
    {
        return;
    }

    DiagnosticSnapshotElapsedSeconds = FMath::Fmod(DiagnosticSnapshotElapsedSeconds, Interval);
    UE_LOG(LogJetFlightDiagnostics, Display, TEXT("%s"), *BuildDiagnosticSnapshot());
}

FAircraftDiagnosticModel UAircraftComponent::BuildDiagnosticModel() const
{
    FAircraftDiagnosticModel Model;

    const UWorld* World = GetWorld();
    Model.ActorName = GetNameSafe(GetOwner());
    Model.ComponentPath = GetPathName();
    Model.WorldTimeSeconds = World ? World->GetTimeSeconds() : 0.0f;
    Model.FrameCounter = static_cast<uint64>(GFrameCounter);

    const FAircraftSystemsOutput& SystemsOutput = AircraftSystemsOutput;
    Model.SimulationEpoch = SystemsOutput.SimulationEpoch;
    Model.SimulationStep = SystemsOutput.SimulationStep;
    Model.SimulationTimeSeconds = SystemsOutput.SimulationTimeSeconds;
    Model.AppliedConfigurationRevision = SystemsOutput.AppliedConfigurationRevision;
    Model.PublishedFieldMask = SystemsOutput.PublishedFieldMask;
    Model.OutputAgeSeconds = SystemsOutput.OutputAgeSeconds;
    Model.Safety = SystemsOutput.Safety;
    Model.Control = SystemsOutput.Controls;
    Model.ControlLaw = SystemsOutput.ControlLaw;
    Model.Damage = SystemsOutput.Damage;
    Model.Engines = SystemsOutput.Engines;
    Model.AeroDevices = SystemsOutput.AeroDevices;
    Model.Stations = LocalDiagnostics.Stations;
    Model.SurfaceQueries = LocalDiagnostics.SurfaceQueries;
    const FAircraftAirDataOutput& AirData = SystemsOutput.AirData;
    const FAircraftAeroOutput& Aero = SystemsOutput.Aero;
    const FAircraftInput& CtrlOut = SystemsOutput.ResultInput;
    const FAircraftInput PilotIn = RawAircraftInput;
    const FAircraftGearOutput& GearOut = SystemsOutput.Gear;
    const FAircraftGearDiagnostics& GearDiag = LocalDiagnostics.Gear;
    const USkeletalMeshComponent* TargetMesh = GetMesh();
    const FBodyInstance* BI = TargetMesh ? TargetMesh->GetBodyInstance() : nullptr;

    // Sample the integration mesh on the GT; never read a PT particle or use actor velocity here.
    Model.SimulatedBody.MeshName = GetNameSafe(TargetMesh);
    Model.SimulatedBody.bHasMesh = TargetMesh != nullptr;
    Model.SimulatedBody.bHasValidBody = BI && BI->IsValidBodyInstance();
    Model.SimulatedBody.bIsSimulatingPhysics = Model.SimulatedBody.bHasValidBody && BI->IsInstanceSimulatingPhysics();
    if (TargetMesh)
    {
        Model.SimulatedBody.WorldLocationCm = TargetMesh->GetComponentLocation();
        Model.SimulatedBody.WorldRotationDegrees = TargetMesh->GetComponentRotation();
        if (Model.SimulatedBody.bIsSimulatingPhysics)
        {
            Model.SimulatedBody.PhysicsLinearVelocityCmPerSec = TargetMesh->GetPhysicsLinearVelocity();
        }
    }

    // 1. Flight Dynamics
    Model.Dynamics.AirData = AirData;
    Model.Dynamics.Aero = Aero;
    Model.Dynamics.AirspeedMps = AirData.TrueAirspeedMps;
    Model.Dynamics.AirspeedKmh = AirData.TrueAirspeedMps * 3.6f;
    Model.Dynamics.CalibratedAirspeedMps = AirData.CalibratedAirspeedMps;
    Model.Dynamics.GroundSpeedMps = AirData.GroundSpeedMps;
    Model.Dynamics.SideslipDegrees = Aero.SideslipDegrees;
    Model.Dynamics.DynamicPressurePa = AirData.DynamicPressurePa;
    Model.Dynamics.StaticPressurePa = AirData.StaticPressurePa;
    Model.Dynamics.StaticTemperatureK = AirData.StaticTemperatureK;
    Model.Dynamics.bAtmosphereOutOfRange = AirData.bAtmosphereOutOfRange;
    Model.Dynamics.AltitudeM = AirData.AltitudeM;
    Model.Dynamics.Mach = AirData.Mach;
    Model.Dynamics.AoADegrees = Aero.AoADegrees;
    Model.Dynamics.GForceTotal = Aero.GForceTotal;
    if (Model.SimulatedBody.bIsSimulatingPhysics)
    {
        const FQuat BodyOrientation = BI->GetUnrealWorldTransform().GetRotation();
        const FVector BodyAngularVelocity = AircraftPhysicsMath::AxialUEToFRD_Internal(
            BodyOrientation.UnrotateVector(TargetMesh->GetPhysicsAngularVelocityInRadians()));
        Model.Dynamics.bHasBodyRates = !BodyOrientation.ContainsNaN() && !BodyAngularVelocity.ContainsNaN();
        Model.Dynamics.PitchAttitudeDegrees = FMath::RadiansToDegrees(FMath::Asin(FMath::Clamp(
            BodyOrientation.GetForwardVector().Z, -1.0, 1.0)));
        Model.Dynamics.BodyPitchRateDegPerSec = FMath::RadiansToDegrees(BodyAngularVelocity.Y);
        Model.Dynamics.BankAngleDegrees = BodyOrientation.Rotator().Roll;
        Model.Dynamics.BodyRollRateDegPerSec = FMath::RadiansToDegrees(BodyAngularVelocity.X);
        Model.Dynamics.BodyYawRateDegPerSec = FMath::RadiansToDegrees(BodyAngularVelocity.Z);
    }
    Model.Dynamics.GroundYawDamperScale = Aero.GroundYawDamperScale;
    Model.Dynamics.bIsStalled = Aero.bIsStalled;
    Model.Dynamics.StallIntensity = Aero.StallIntensity;

    // 2. Pilot & Control Inputs
    Model.Inputs.RawControls = PilotIn;
    Model.Inputs.AppliedControls = CtrlOut;
    Model.Inputs.EngineZeroThrottlePercent = PilotIn.Engines[0].Throttle * 100.0f;
    Model.Inputs.StickPitch = PilotIn.Flight.Pitch;
    Model.Inputs.StickRoll = PilotIn.Flight.Roll;
    Model.Inputs.RudderYaw = PilotIn.Flight.Yaw;
    Model.Inputs.RawSteeringPercent = PilotIn.Gear.Steering * 100.0f;
    Model.Inputs.AppliedSteeringPercent = CtrlOut.Gear.Steering * 100.0f;
    Model.Inputs.RawLeftBrakePercent = PilotIn.Gear.LeftBrake * 100.0f;
    Model.Inputs.RawRightBrakePercent = PilotIn.Gear.RightBrake * 100.0f;
    Model.Inputs.AppliedLeftBrakePercent = CtrlOut.Gear.LeftBrake * 100.0f;
    Model.Inputs.AppliedRightBrakePercent = CtrlOut.Gear.RightBrake * 100.0f;
    Model.Inputs.bParkingBrakeEngaged = PilotIn.Gear.bParkingBrake;
    for (const auto& Engine : AircraftSystemsOutput.Engines)
    {
        Model.Inputs.bEngineRunning |= (Engine.StatusFlags & int32(EAircraftEngineStatus::Running)) != 0;
        Model.Inputs.bAfterburnerEngaged |= Engine.AppliedAugmentationFraction > 0.f;
    }
    Model.Inputs.bGearRetracted = CtrlOut.Gear.bGearRetracted;
    Model.Inputs.FlapPercent = CtrlOut.Flight.Flaps * 100.0f;

    // 3. Gear Overview
    Model.Gear.bGearSystemEnabled = bEnableGearSystem;
    Model.Gear.bAnyWheelOnGround = GearOut.bAnyWheelOnGround;
    Model.Gear.NumWheelsOnGround = GearOut.NumWheelsOnGround;
    Model.Gear.bGearRetracted = PilotIn.Gear.bGearRetracted;
    Model.Gear.GroundSupportRatio = GearOut.GroundSupportRatio;
    Model.Gear.EffectiveGravityMagnitude = GearOut.EffectiveGravityMagnitude;
    Model.Gear.AppliedSteeringPercent = GearOut.AppliedSteeringCommand * 100.0f;
    Model.Gear.AppliedLeftBrakePressure = GearOut.AppliedLeftBrakePressure;
    Model.Gear.AppliedRightBrakePressure = GearOut.AppliedRightBrakePressure;
    Model.Gear.bParkingBrakeCommand = GearOut.bParkingBrakeCommand;

    float TotalSpringLoad = 0.0f;
    float TotalTireLoad = 0.0f;

    const int32 NumSetups = GearWheelSetups.Num();
    Model.Gear.Wheels.Reserve(NumSetups);

    for (int32 WheelIndex = 0; WheelIndex < NumSetups; ++WheelIndex)
    {
        const FAircraftWheelSetup& Setup = GearWheelSetups[WheelIndex];
        FAircraftWheelDiagnostic WheelDiag;
        WheelDiag.WheelIndex = WheelIndex;
        WheelDiag.BoneName = Setup.BoneName;
        WheelDiag.SuspensionMaxDropCm = Setup.WheelConfig.SuspensionMaxDrop;
        WheelDiag.SuspensionMaxRaiseCm = Setup.WheelConfig.SuspensionMaxRaise;
        WheelDiag.BrakeSide = Setup.WheelConfig.BrakeSide;

        if (GearOut.Wheels.IsValidIndex(WheelIndex) && GearOut.Wheels[WheelIndex].bIsValid)
        {
            const FAircraftWheelOutput& WheelOut = GearOut.Wheels[WheelIndex];
            WheelDiag.bHasPhysicsOutput = true;
            WheelDiag.WheelOutput = WheelOut;
            if (GearDiag.WheelTraces.IsValidIndex(WheelIndex))
            {
                WheelDiag.Trace = GearDiag.WheelTraces[WheelIndex];
            }
            WheelDiag.bInContact = WheelOut.bInContact;
            WheelDiag.SuspensionOffsetCm = WheelOut.SuspensionOffsetCm;
            WheelDiag.CompressionRatio = WheelOut.SuspensionCompression;
            WheelDiag.WheelRPM = WheelOut.WheelRPM;

            WheelDiag.bBottomed = (WheelOut.SuspensionOffsetCm >= Setup.WheelConfig.SuspensionMaxRaise - 0.1f)
                || (WheelDiag.CompressionRatio >= 0.99f);

            WheelDiag.SpringForceN = WheelOut.SpringForceN;
            WheelDiag.WheelLoadForceN = WheelOut.WheelLoadForceN;
            WheelDiag.SteeringSpeedScale = WheelDiag.Trace.SteeringSpeedScale;
            WheelDiag.SteeringTargetAngleDeg = WheelDiag.Trace.SteeringTargetAngleDegrees;
            WheelDiag.SteeringAngleDeg = WheelOut.SteeringAngleDegrees;
            WheelDiag.AppliedBrakePressure = WheelOut.AppliedBrakePressure;
            WheelDiag.AppliedBrakeTorqueNm = WheelOut.AppliedBrakeTorqueNm;
            WheelDiag.SlipAngleDeg = WheelOut.SlipAngleDegrees;
            WheelDiag.bIsSkidding = WheelOut.bIsSkidding;
            WheelDiag.bAntiSkidActive = WheelOut.bAntiSkidActive;

            TotalSpringLoad += WheelOut.SpringForceN;
            TotalTireLoad += WheelOut.WheelLoadForceN;
        }

        Model.Gear.Wheels.Add(WheelDiag);
    }

    Model.Gear.TotalSpringLoadN = TotalSpringLoad;
    Model.Gear.TotalTireLoadN = TotalTireLoad;
    const FAircraftMassBalanceOutput& MassOut = SystemsOutput.MassBalance;
    Model.Gear.TotalGravityLoadN = MassOut.TotalGravityLoad_N;
    Model.Gear.SuspensionLoadRatio = MassOut.TotalGravityLoad_N > 0.0f ? (TotalSpringLoad / MassOut.TotalGravityLoad_N) : 0.0f;

    // 4. Authoritative rigid body and mass/fuel telemetry
    Model.MassAndPhysics.MassBalance = MassOut;

    Model.MassAndPhysics.MeshTotalMassKg = TargetMesh ? TargetMesh->GetMass() : 0.0f;
    Model.MassAndPhysics.RootBodyMassKg = BI ? BI->GetBodyMass() : 0.0f;
    Model.MassAndPhysics.bMassOverridden = BI && BI->bOverrideMass;
    Model.MassAndPhysics.MassOverrideKg = BI ? BI->GetMassOverride() : 0.0f;
    Model.MassAndPhysics.bIsPhysSimulating = Model.SimulatedBody.bIsSimulatingPhysics;

    if (CachedPhysicsConfiguration)
    {
        Model.MassAndPhysics.ConfiguredAircraftMassKg = CachedPhysicsConfiguration->MassBalance.DryMassKg;
        Model.MassAndPhysics.ConfiguredCOM = CachedPhysicsConfiguration->MassBalance.DryCOMDatumM;
    }
    else if (FlightConfiguration)
    {
        const auto& Mass=FlightConfiguration->FlightConfiguration.MassBalance;
        Model.MassAndPhysics.ConfiguredAircraftMassKg = Mass.DryMassKg;
        Model.MassAndPhysics.ConfiguredCOM = Mass.DryCOMDatumM;
    }

    return Model;
}

FString UAircraftComponent::BuildDiagnosticSnapshot() const
{
    const FAircraftDiagnosticModel Model = BuildDiagnosticModel();

    FString Snapshot;
    Snapshot.Reserve(8192 + Model.Gear.Wheels.Num() * 1536
        + Model.Engines.Num() * 1536 + Model.Control.Surfaces.Num() * 256 + Model.Stations.Num() * 512
        + Model.Damage.AppliedSeverity.Num() * 160);
    Snapshot.Appendf(TEXT("========== JETFLIGHT DIAGNOSTIC SNAPSHOT ==========\n"
        "Actor: %s | Component: %s | World Time: %.6f s | Frame: %llu\n"
        "Record counts: wheels=%d engines=%d surfaces=%d stations=%d damage_targets=%d"),
        *Model.ActorName, *Model.ComponentPath, Model.WorldTimeSeconds, Model.FrameCounter,
        Model.Gear.Wheels.Num(), Model.Engines.Num(), Model.Control.Surfaces.Num(), Model.Stations.Num(),
        Model.Damage.AppliedSeverity.Num());
    // Read the immutable GT bake, not the mutable asset's current editor values.
    // Its revision can still be awaiting PT acknowledgement; label both revisions.
    if(CachedPhysicsConfiguration)
    {
        const auto& C=*CachedPhysicsConfiguration;
        const auto& Applied=AircraftSystemsOutput.ResultInput;
        Snapshot.Appendf(
            TEXT("\n[FLIGHT CONFIG] Asset: %s | Baked revision: %llu | Applied revision: %lld"
                 "\nLaw default/active: %s/%s | Requested: %s"
                 "\nWind: %d | Stations: %d | Simple spool: %d | Infinite fuel: %d | Mass mode: %d"
                 "\nDynamic stall: %d | Wake lag: %d | Alpha protection: %d | Auto trim: %d"
                 "\nApplied pitch/roll/yaw: %+.3f/%+.3f/%+.3f"),
            *GetPathNameSafe(FlightConfiguration),C.Revision,Model.AppliedConfigurationRevision,
            *Model.ControlLaw.Identity.DefaultEntry.ToString(),*Model.ControlLaw.Identity.ActiveEntry.ToString(),*RequestedControlLaw.ToString(),
            int32(C.Execution.bWind),int32(!C.Execution.bLumpedAero),int32(C.Execution.bSimpleSpool),
            int32(C.Fidelity.bInfiniteFuel),int32(C.MassBalance.Mode),
            int32(C.Aerodynamics.bEnableDynamicStall),int32(C.Aerodynamics.bEnableWakeLag),
            int32(C.Controls.bEnableAlphaProtection),int32(C.Controls.bEnableAutoTrim),
            Applied.Flight.Pitch,Applied.Flight.Roll,Applied.Flight.Yaw);
    }
    else
    {
        Snapshot.Append(TEXT("\n[FLIGHT CONFIG] No baked configuration; applied telemetry may be unavailable."));
    }
    Snapshot.Appendf(TEXT("\nControl law configured/active names: %s/%s"),
        *Model.ControlLaw.Identity.DefaultEntry.ToString(),*Model.ControlLaw.Identity.ActiveEntry.ToString());
    const auto RateText=[&Model](float Rate){return Model.Dynamics.bHasBodyRates?
        FString::Printf(TEXT("%+.2f deg/s"),Rate):FString(TEXT("UNAVAILABLE"));};
    if(Model.Dynamics.bHasBodyRates)
        Snapshot.Appendf(TEXT("\n[BODY RATES FRD_V1 GT ROOT] p=%+.6f q=%+.6f r=%+.6f deg/s | positive: right-wing-down/nose-up/nose-right"),
            Model.Dynamics.BodyRollRateDegPerSec,Model.Dynamics.BodyPitchRateDegPerSec,Model.Dynamics.BodyYawRateDegPerSec);
    else Snapshot.Append(TEXT("\n[BODY RATES FRD_V1 GT ROOT] UNAVAILABLE"));
    Snapshot.Appendf(TEXT("\n[RETAINED PT RATE] r=%+.6f deg/s | latest envelope epoch=%llu step=%llu age=%.6f s (not rate-specific time)"),
        Model.Dynamics.Aero.BodyYawRateDegPerSec,Model.SimulationEpoch,Model.SimulationStep,Model.OutputAgeSeconds);
    Snapshot.Appendf(
        TEXT("\n[FLIGHT DYNAMICS]"
             "\nTAS: %.1f m/s (%.0f km/h) | Altitude: %.1f m | Mach: %.2f"
             "\nAoA: %.2f deg | G-Force: %.2f G"
             "\nPitch attitude: %+.2f deg | Body pitch rate: %s"
             "\nBank angle: %+.2f deg | Body roll rate: %s"
             "\n[PILOT INPUTS]"
             "\nEngine 0 throttle: %.1f%% | Pitch: %.2f | Roll: %.2f | Yaw: %.2f"
             "\nSteering Raw/Applied: %+.1f%% / %+.1f%%"
             "\nBrake Raw L/R: %.1f%% / %.1f%% | Applied L/R: %.1f%% / %.1f%% | Parking: %s"
             "\nBody Yaw Rate: %s | Ground Yaw Damper: %.2f"
             "\n[AIRCRAFT SYSTEMS]"
             "\nEngine: %s | Afterburner: %s | Gear: %s | Flaps: %.0f%%"
             "\n[FLIGHT STATUS]"
             "\nStall: %s | Stall Intensity: %.2f"
             "\n[PHYSICS PROPERTIES]"
             "\nConfigured dry mass: %.1f kg | Dry COM datum: X:%.3f Y:%.3f Z:%.3f m"),
        Model.Dynamics.AirspeedMps, Model.Dynamics.AirspeedKmh,
        Model.Dynamics.AltitudeM, Model.Dynamics.Mach,
        Model.Dynamics.AoADegrees, Model.Dynamics.GForceTotal,
        Model.Dynamics.PitchAttitudeDegrees, *RateText(Model.Dynamics.BodyPitchRateDegPerSec),
        Model.Dynamics.BankAngleDegrees, *RateText(Model.Dynamics.BodyRollRateDegPerSec),
        Model.Inputs.EngineZeroThrottlePercent, Model.Inputs.StickPitch,
        Model.Inputs.StickRoll, Model.Inputs.RudderYaw,
        Model.Inputs.RawSteeringPercent, Model.Inputs.AppliedSteeringPercent,
        Model.Inputs.RawLeftBrakePercent,
        Model.Inputs.RawRightBrakePercent,
        Model.Inputs.AppliedLeftBrakePercent,
        Model.Inputs.AppliedRightBrakePercent,
        Model.Inputs.bParkingBrakeEngaged ? TEXT("SET") : TEXT("RELEASED"),
        *RateText(Model.Dynamics.BodyYawRateDegPerSec), Model.Dynamics.GroundYawDamperScale,
        Model.Inputs.bEngineRunning ? TEXT("RUNNING") : TEXT("OFF"),
        Model.Inputs.bAfterburnerEngaged ? TEXT("ENGAGED") : TEXT("IDLE"),
        Model.Inputs.bGearRetracted ? TEXT("RETRACTED") : TEXT("DEPLOYED"),
        Model.Inputs.FlapPercent,
        Model.Dynamics.bIsStalled ? TEXT("STALLED") : TEXT("NOMINAL"),
        Model.Dynamics.StallIntensity,
        Model.MassAndPhysics.ConfiguredAircraftMassKg,
        Model.MassAndPhysics.ConfiguredCOM.X, Model.MassAndPhysics.ConfiguredCOM.Y, Model.MassAndPhysics.ConfiguredCOM.Z);

    Snapshot+=FString::Printf(TEXT("\nNATIVE LAW requested=%s active=%s fallback=%s provider=%s revision=%lld transition=%lld evaluations=%lld fault=%u rejection=%u latched=%d age=%.6f\n"),
        *Model.ControlLaw.Identity.RequestedEntry.ToString(),*Model.ControlLaw.Identity.ActiveEntry.ToString(),*Model.ControlLaw.Identity.FallbackEntry.ToString(),
        *Model.ControlLaw.Identity.ProviderId.ToString(),Model.ControlLaw.Identity.Revision,Model.ControlLaw.TransitionSequence,Model.ControlLaw.EvaluationCount,
        uint8(Model.ControlLaw.Identity.Fault),uint8(Model.ControlLaw.Identity.LastRejection),Model.ControlLaw.bFaultLatched,Model.ControlLaw.CommandAgeSeconds);
    for(const auto& Channel:Model.ControlLaw.Diagnostics)
        Snapshot+=FString::Printf(TEXT("LAW CHANNEL %s valid=%d value=%.9g units=%s\n"),*Channel.Name.ToString(),Channel.bValid,Channel.Value,*Channel.Units.ToString());
    const int32 DiagEngineCount = FMath::Max(int32(InstalledEngineCount), Model.Engines.Num());
    AppendControlDiagnostics(Snapshot, TEXT("RAW CONTROLS"), Model.Inputs.RawControls, DiagEngineCount);
    AppendControlDiagnostics(Snapshot, TEXT("APPLIED CONTROLS"), Model.Inputs.AppliedControls, DiagEngineCount);

    Snapshot.Appendf(
        TEXT("\n[LANDING GEAR OVERVIEW]"
             "\nSystem: %s | Weight on Wheels: %s (%d wheels) | Deployment: %s"
             "\nClean Ground Support: %.1f%%"
             "\nSuspension Load: %.0f N (%.1f%% of Weight) | Tire Reference Load: %.0f N"
             "\nGravity Load: %.0f N (%.3f m/s^2)"
             "\nApplied Steering: %+.1f%% | Brake L/R: %.1f%% / %.1f%% | Parking: %s"),
        Model.Gear.bGearSystemEnabled ? TEXT("ENABLED") : TEXT("DISABLED"),
        Model.Gear.bAnyWheelOnGround ? TEXT("ON GROUND") : TEXT("IN FLIGHT"),
        Model.Gear.NumWheelsOnGround,
        Model.Gear.bGearRetracted ? TEXT("RETRACTED") : TEXT("DEPLOYED"),
        Model.Gear.GroundSupportRatio * 100.0f,
        Model.Gear.TotalSpringLoadN, Model.Gear.SuspensionLoadRatio * 100.0f,
        Model.Gear.TotalTireLoadN, Model.Gear.TotalGravityLoadN, Model.Gear.EffectiveGravityMagnitude,
        Model.Gear.AppliedSteeringPercent,
        Model.Gear.AppliedLeftBrakePressure * 100.0f,
        Model.Gear.AppliedRightBrakePressure * 100.0f,
        Model.Gear.bParkingBrakeCommand ? TEXT("SET") : TEXT("RELEASED"));

    for (const FAircraftWheelDiagnostic& WheelDiag : Model.Gear.Wheels)
    {
        if (!WheelDiag.bHasPhysicsOutput)
        {
            Snapshot.Appendf(TEXT("\n[WHEEL %d: %s] No physics output"),
                WheelDiag.WheelIndex, *WheelDiag.BoneName.ToString());
            continue;
        }

        Snapshot.Appendf(
            TEXT("\n[WHEEL %d: %s]"
                 "\nContact: %s | Strut: %.1f cm (%.1f%%)%s | Limits: -%.1f/+%.1f cm"
                 "\nSpring/Tire Load: %.0f/%.0f N | Steering Scale: %.2f"
                 "\nSteer Target/Actual: %+.1f/%+.1f deg | Spin: %.0f RPM"
                 "\nBrake Side/Pressure: %s / %.1f%% | Torque: %.0f Nm"
                 "\nSlip: %.1f deg | Skidding: %s | Anti-Skid: %s"),
            WheelDiag.WheelIndex, *WheelDiag.BoneName.ToString(), WheelDiag.bInContact ? TEXT("CONTACT") : TEXT("AIR"),
            WheelDiag.SuspensionOffsetCm, WheelDiag.CompressionRatio * 100.0f, WheelDiag.bBottomed ? TEXT(" [BOTTOMED]") : TEXT(""),
            WheelDiag.SuspensionMaxDropCm, WheelDiag.SuspensionMaxRaiseCm,
            WheelDiag.SpringForceN, WheelDiag.WheelLoadForceN, WheelDiag.SteeringSpeedScale,
            WheelDiag.SteeringTargetAngleDeg, WheelDiag.SteeringAngleDeg, WheelDiag.WheelRPM,
            BrakeSideText(WheelDiag.BrakeSide), WheelDiag.AppliedBrakePressure * 100.0f,
            WheelDiag.AppliedBrakeTorqueNm, WheelDiag.SlipAngleDeg,
            WheelDiag.bIsSkidding ? TEXT("TRUE") : TEXT("FALSE"),
            WheelDiag.bAntiSkidActive ? TEXT("ACTIVE") : TEXT("INACTIVE"));
        const FAircraftWheelOutput& Wheel = WheelDiag.WheelOutput;
        const FAircraftWheelTraceDiagnostic& Trace = WheelDiag.Trace;
        Snapshot.Appendf(TEXT("\nBrake force fallback: %d | Native/contact solve failed: %d"),
            int32(Trace.bBrakeFallbackActive), int32(Trace.bBrakeSolveFailed));
        Snapshot.Appendf(TEXT("\nRadius: %.3f cm | Rotation: %.3f deg | Angular velocity: %+.6f rad/s"
            " | Slipping/locked: %d/%d | Slip magnitude: %.4f %% | Skid magnitude: %.4f deg"
            "\nContact point world: X=%.6f Y=%.6f Z=%.6f cm | Hit location world: X=%.6f Y=%.6f Z=%.6f cm"
            "\nTrace start world: X=%.6f Y=%.6f Z=%.6f cm | Trace end world: X=%.6f Y=%.6f Z=%.6f cm"
            "\nHit normal: X=%.6f Y=%.6f Z=%.6f | Skid normal: X=%.6f Y=%.6f Z=%.6f"),
            Wheel.WheelRadiusCm, Wheel.SpinAngleDegrees, Wheel.WheelRPM * (UE_PI / 30.0f),
            int32(Wheel.bIsSlipping), int32(Wheel.bIsLocked), Wheel.SlipMagnitudePercent, Wheel.SkidMagnitudeDegrees,
            Trace.ContactPoint.X, Trace.ContactPoint.Y, Trace.ContactPoint.Z,
            Trace.HitLocation.X, Trace.HitLocation.Y, Trace.HitLocation.Z,
            Trace.TraceStart.X, Trace.TraceStart.Y, Trace.TraceStart.Z,
            Trace.TraceEnd.X, Trace.TraceEnd.Y, Trace.TraceEnd.Z,
            Trace.HitNormal.X, Trace.HitNormal.Y, Trace.HitNormal.Z,
            Trace.SkidNormal.X, Trace.SkidNormal.Y, Trace.SkidNormal.Z);
    }

    const FAircraftSimulatedBodyDiagnostic& Body = Model.SimulatedBody;
    Snapshot.Appendf(TEXT("\n[SIMULATED MESH] Mesh: %s | Mesh valid: %d | Root body valid: %d | Simulating: %d"
        "\nSample: game-thread component world pose and root-body physics velocity; async age: %.6f s"),
        *Body.MeshName, int32(Body.bHasMesh), int32(Body.bHasValidBody), int32(Body.bIsSimulatingPhysics), Model.OutputAgeSeconds);
    if (Body.bHasMesh)
    {
        Snapshot.Appendf(TEXT("\nWorld location: X=%.6f Y=%.6f Z=%.6f cm"
            "\nWorld rotation: Pitch=%+.6f Yaw=%+.6f Roll=%+.6f deg"),
            Body.WorldLocationCm.X, Body.WorldLocationCm.Y, Body.WorldLocationCm.Z,
            Body.WorldRotationDegrees.Pitch, Body.WorldRotationDegrees.Yaw, Body.WorldRotationDegrees.Roll);
    }
    else Snapshot.Append(TEXT("\nWorld location/rotation: UNAVAILABLE (no mesh)"));
    if (Body.bIsSimulatingPhysics)
    {
        Snapshot.Appendf(TEXT("\nPhysics linear velocity world: X=%+.6f Y=%+.6f Z=%+.6f cm/s | Speed: %.6f cm/s"),
            Body.PhysicsLinearVelocityCmPerSec.X, Body.PhysicsLinearVelocityCmPerSec.Y,
            Body.PhysicsLinearVelocityCmPerSec.Z, Body.PhysicsLinearVelocityCmPerSec.Size());
    }
    else Snapshot.Append(TEXT("\nPhysics linear velocity world: UNAVAILABLE (root body not simulating)"));

    Snapshot.Appendf(
        TEXT("\n[SIMULATED BODY & MASS]"
             "\nParticle Mass: %.1f kg | Particle COM local: X:%.3f Y:%.3f Z:%.3f cm"
             "\nParticle Inertia: %.3f, %.3f, %.3f kg m^2"
             "\nMesh Total Mass: %.1f kg | Root Body Mass: %.1f kg"
             "\nMass Overridden: %s | Override Value: %.1f kg | Phys Simulating: %s"),
        Model.MassAndPhysics.MassBalance.SimulatedMassKg,
        Model.MassAndPhysics.MassBalance.CenterOfMassLocal_cm.X, Model.MassAndPhysics.MassBalance.CenterOfMassLocal_cm.Y, Model.MassAndPhysics.MassBalance.CenterOfMassLocal_cm.Z,
        Model.MassAndPhysics.MassBalance.PrincipalInertia_kgm2.X, Model.MassAndPhysics.MassBalance.PrincipalInertia_kgm2.Y, Model.MassAndPhysics.MassBalance.PrincipalInertia_kgm2.Z,
        Model.MassAndPhysics.MeshTotalMassKg, Model.MassAndPhysics.RootBodyMassKg,
        Model.MassAndPhysics.bMassOverridden ? TEXT("TRUE") : TEXT("FALSE"),
        Model.MassAndPhysics.MassOverrideKg,
        Model.MassAndPhysics.bIsPhysSimulating ? TEXT("TRUE") : TEXT("FALSE"));

    Snapshot.Appendf(
        TEXT("\n[APPLIED STATE] Epoch: %lld | Step: %lld | Config: %lld | Field mask: 0x%X | Age: %.3f s"
             "\n[ATMOSPHERE] CAS/TAS/GS: %.1f/%.1f/%.1f m/s | Beta: %+.2f deg | q: %.0f Pa"
             "\nStatic p/T: %.0f Pa / %.2f K | Atmosphere: %s"
             "\n[CONTROL] Law: %s | Demand: %s | Achieved: %s | C*: %.3f/%.3f | nz: %.3f g | Ground blend: %.3f | Flags: 0x%X"
             "\n[MASS] Total/applied/fuel: %.1f/%.1f/%.1f kg | COM datum: %s m"
             "\nInertia principal: %s kg m^2 | Off-diagonal: %s kg m^2 | Orientation: %s"
             "\nLeak/detached fuel: %.2f/%.2f kg | Application fault: %s"
             "\n[DAMAGE] Valid: %s | Ack/loss sequence: %lld/%lld | Station/surface/engine/tank/gear masks: %X/%X/%X/%X/%X"),
        Model.SimulationEpoch, Model.SimulationStep, Model.AppliedConfigurationRevision,
        Model.PublishedFieldMask, Model.OutputAgeSeconds,
        Model.Dynamics.CalibratedAirspeedMps, Model.Dynamics.AirspeedMps,
        Model.Dynamics.GroundSpeedMps, Model.Dynamics.SideslipDegrees,
        Model.Dynamics.DynamicPressurePa, Model.Dynamics.StaticPressurePa,
        Model.Dynamics.StaticTemperatureK,
        Model.Dynamics.bAtmosphereOutOfRange ? TEXT("OUT OF RANGE") : TEXT("VALID"),
        *Model.ControlLaw.Identity.ActiveEntry.ToString(),
        *Model.Control.VirtualDemand.ToCompactString(), *Model.Control.AchievedVirtualControl.ToCompactString(),
        Model.Control.DemandedCStar, Model.Control.MeasuredCStar,
        Model.Control.MeasuredNormalLoadG, Model.Control.GroundControlBlend, Model.Control.StatusFlags,
        Model.MassAndPhysics.MassBalance.TotalMassKg,
        Model.MassAndPhysics.MassBalance.SimulatedMassKg,
        Model.MassAndPhysics.MassBalance.FuelMassKg,
        *Model.MassAndPhysics.MassBalance.CenterOfMassDatum_m.ToCompactString(),
        *Model.MassAndPhysics.MassBalance.PrincipalInertia_kgm2.ToCompactString(),
        *Model.MassAndPhysics.MassBalance.InertiaOffDiagonal_kgm2.ToCompactString(),
        *Model.MassAndPhysics.MassBalance.PrincipalOrientation.ToString(),
        Model.MassAndPhysics.MassBalance.LeakedFuelKg,
        Model.MassAndPhysics.MassBalance.DetachedFuelKg,
        Model.MassAndPhysics.MassBalance.bMassApplicationFault ? TEXT("YES") : TEXT("NO"),
        Model.Damage.bValid ? TEXT("YES") : TEXT("UNAVAILABLE"),
        Model.Damage.AcknowledgedSequence, Model.Damage.LossTransitionSequence,
        Model.Damage.SeveredAeroStationMask, Model.Damage.LostControlSurfaceMask,
        Model.Damage.DetachedEngineMask, Model.Damage.LostFuelTankMask,
        Model.Damage.LostLandingGearMask);

    const FAircraftAirDataOutput& Air = Model.Dynamics.AirData;
    const FAircraftAeroOutput& AeroDetail = Model.Dynamics.Aero;
    Snapshot.Appendf(TEXT("\n[AIR DATA DETAIL] EAS: %.6f m/s | Density: %.6f kg/m^3 | Sound speed: %.6f m/s"
        " | Geopotential altitude: %.6f m | Resolved ground contact: %d"
        "\nG axial/lateral/longitudinal: %+.6f/%+.6f/%+.6f g"
        "\n[CONTROL DETAIL] Law: %s | Integrator: X=%+.6f Y=%+.6f Z=%+.6f"
        " | Command age: %.6f s | FCS ticks: %d | Law transitions: %d"
        "\n[MASS DETAIL] Valid: 0x%X | Gravity: %.6f m/s^2 | Weight: %.6f N"
        "\n[DAMAGE DETAIL] Epoch/config: %lld/%lld | Severity/status counts: %d/%d"
        "\n[PUBLICATION] Simulation time: %.6f s | Station records: %d (retained local diagnostics; empty on remote clients)"),
        Air.EquivalentAirspeedMps, Air.AirDensityKgM3, Air.SpeedOfSoundMps, Air.GeopotentialAltitudeM,
        int32(AeroDetail.bHasGroundContact), AeroDetail.GForceAxial, AeroDetail.GForceLateral, AeroDetail.GForceLongitudinal,
        *Model.ControlLaw.Identity.ActiveEntry.ToString(), Model.Control.TrackingIntegrator.X, Model.Control.TrackingIntegrator.Y,
        Model.Control.TrackingIntegrator.Z, Model.Control.CommandAgeSeconds, Model.Control.FCSTickCount,
        Model.Control.LawTransitionCounter, Model.MassAndPhysics.MassBalance.ValidFields,
        Model.MassAndPhysics.MassBalance.EffectiveGravity_mps2, Model.MassAndPhysics.MassBalance.TotalGravityLoad_N,
        Model.Damage.SimulationEpoch, Model.Damage.ConfigurationRevision,
        Model.Damage.AppliedSeverity.Num(), Model.Damage.AppliedStatus.Num(), Model.SimulationTimeSeconds, Model.Stations.Num());
    Snapshot.Appendf(TEXT("\n[WIND] Resolved world velocity: X=%+.6f Y=%+.6f Z=%+.6f m/s"),Air.WindVelocityWorldMps.X,Air.WindVelocityWorldMps.Y,Air.WindVelocityWorldMps.Z);
    Snapshot.Appendf(TEXT("\n[SURFACE] Source: %s | Height: %.6f m | Search lower bound: %.6f m | COM/station rays: %d/%d | Broadphase passes/skips: %d/%d | Cache reuse: %d | Collision/ocean samples: %d/%d | Candidate overflow: %d"),
        SurfaceReferenceText(Air.SurfaceReference),Air.HeightAboveSurfaceM,Air.SurfaceHeightLowerBoundM,
        Model.SurfaceQueries.COMRaycasts,Model.SurfaceQueries.StationRaycasts,Model.SurfaceQueries.BroadphasePasses,
        Model.SurfaceQueries.BroadphaseSkips,Model.SurfaceQueries.CacheReuses,Model.SurfaceQueries.CollisionSamples,
        Model.SurfaceQueries.OceanSamples,Model.SurfaceQueries.CandidateOverflows);
    for(int32 Axis=0;Axis<3;++Axis)
    {
        const auto& T=Model.Control.Trim.Axis(Axis);
        Snapshot.Appendf(TEXT("\n[TRIM %d roll/pitch/rudder] target=%.9g position=%.9g rate=%.9g mode=%d ack=%lld flags=0x%X"),Axis,T.Target,T.Position,T.RateInput,int32(T.Mode),T.AcknowledgedSequence,T.Status);
    }
    Snapshot.Appendf(TEXT("\n[TRIM REFERENCES] surface_rad=%s reference=%s CAS_mps=%.9g auto_pitch_rad=%.9g rejected=%d"),
        *Model.Control.Trim.AppliedSurfaceRadians.ToString(),*Model.Control.Trim.ReferenceOffsets.ToString(),Model.Control.Trim.TrimCASMps,Model.Control.Trim.AutoPitchRadians,Model.Control.Trim.RejectedOperations);
    const int32 DamageCount = FMath::Max(Model.Damage.AppliedSeverity.Num(), Model.Damage.AppliedStatus.Num());
    for (int32 Index = 0; Index < DamageCount; ++Index)
    {
        Snapshot.Appendf(TEXT("\n[DAMAGE TARGET %d] Severity valid/value: %d/%.6f | Status valid/value: %d/0x%X (jammed=1 severed=2)"),
            Index, int32(Model.Damage.AppliedSeverity.IsValidIndex(Index)),
            Model.Damage.AppliedSeverity.IsValidIndex(Index) ? Model.Damage.AppliedSeverity[Index] : 0.0f,
            int32(Model.Damage.AppliedStatus.IsValidIndex(Index)),
            Model.Damage.AppliedStatus.IsValidIndex(Index) ? uint32(Model.Damage.AppliedStatus[Index]) : 0u);
    }

    for (int32 EngineIndex = 0; EngineIndex < Model.Engines.Num(); ++EngineIndex)
    {
        const FAircraftEngineOutput& Engine = Model.Engines[EngineIndex];
        Snapshot.Appendf(TEXT("\n[ENGINE %d] Type: %s (%d) | State: %s (%d) | AB: %s (%d)"
            " | Valid: 0x%X | Flags: 0x%X | Transitions: %d\nStatus: %s"),
            EngineIndex, *EngineEnumText(Engine.EngineType), int32(Engine.EngineType),
            *EngineEnumText(Engine.OperatingState), int32(Engine.OperatingState),
            *EngineEnumText(Engine.AfterburnerState), int32(Engine.AfterburnerState),
            Engine.ValidFields, Engine.StatusFlags, Engine.StateTransitionCounter, *EngineStatusText(Engine.StatusFlags));
        for (const FEngineDiagnosticReading& Reading : EngineReadings)
            Snapshot.Appendf(TEXT("\n%s: %s"), Reading.Label, *EngineReadingText(Engine, Reading, true));
        Snapshot.Appendf(TEXT("\nNozzle supply/light-off ready: %s/%s"),(Engine.ValidFields&int32(EAircraftEngineTelemetryField::Nozzle))?(Engine.bNozzleSupplyAvailable?TEXT("AVAILABLE"):TEXT("UNAVAILABLE")):TEXT("UNAVAILABLE"),(Engine.ValidFields&int32(EAircraftEngineTelemetryField::Nozzle))?(Engine.bNozzleLightoffReady?TEXT("READY"):TEXT("BLOCKED")):TEXT("UNAVAILABLE"));
        Snapshot.Appendf(TEXT("\nReverser state: %s"), *EngineEnumText(Engine.ReverserState));
    }
    for (const FAircraftSurfaceOutput& Surface : Model.Control.Surfaces)
    {
        Snapshot.Appendf(
            TEXT("\n[SURFACE %d] Valid: 0x%X | Desired/achieved: %+.2f/%+.2f deg"
                 " | Hinge: %+.1f Nm | Authority: %.2f | Flags: 0x%X"),
            Surface.SurfaceId, Surface.ValidFields,
            FMath::RadiansToDegrees(Surface.DesiredAngleRadians),
            FMath::RadiansToDegrees(Surface.AchievedAngleRadians),
            Surface.AerodynamicHingeMomentNm, Surface.RemainingAuthority, Surface.StatusFlags);
    }
    for (const FAircraftStationOutput& Station : Model.Stations)
    {
        Snapshot.Appendf(
            TEXT("\n[STATION %d] Area: %.3f m^2 | Damage/separation: %.2f/%.2f"
                 " | Alpha/beta: %+.2f/%+.2f deg | q: %.0f Pa | CL/CD: %+.3f/%.3f"
                 " | F: %s N | M: %s Nm"),
            Station.StationId, Station.EffectiveAreaM2, Station.Damage, Station.Separation,
            Station.AlphaDegrees, Station.BetaDegrees, Station.DynamicPressurePa,
            Station.CL, Station.CD,*Station.ForceBodyN.ToCompactString(),
            *Station.MomentBodyNm.ToCompactString());
    }
    Snapshot.Append(TEXT("\n========== END JETFLIGHT DIAGNOSTIC SNAPSHOT ==========\n"));
    return Snapshot;
}

void UAircraftComponent::DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos)
{
    if (!Canvas || !bEnableDebugMode ||
        !(bShowFlightSystemDebug || bShowGearSystemDebug || bShowSimulatedBodyDebug || bShowAppliedStateDebug || bShowEngineDebug))
    {
        return;
    }
    UFont* Font = GEngine ? GEngine->GetSmallFont() : nullptr;
    if (!Font || Canvas->SizeX <= 50 || Canvas->SizeY <= YPos + 20.0f) return;

    const FAircraftDiagnosticModel Model = BuildDiagnosticModel();
    const float TextScale = 0.75f;
    const float TitleScale = 0.85f;
    const float RowStep = 14.0f;
    const float Gap = 10.0f;
    const FLinearColor BgColor(0.015f, 0.015f, 0.015f, 0.82f);
    const FLinearColor BorderColor(0.12f, 0.12f, 0.12f, 1.0f);
    const FLinearColor SectionTitleColor(0.0f, 0.8f, 1.0f, 1.0f);
    const FLinearColor LabelColor(0.68f, 0.68f, 0.68f, 1.0f);
    const FLinearColor WarningColor(1.0f, 0.25f, 0.25f, 1.0f);
    const FLinearColor SuccessColor(0.25f, 1.0f, 0.35f, 1.0f);
    const FLinearColor ValueColor(0.95f, 0.95f, 0.95f, 1.0f);

    struct FRow
    {
        FString Label, Value;
        FLinearColor Color;
        bool bSection = false;
    };
    struct FPanel
    {
        FString Title;
        TArray<FRow> Rows;
        float LabelWidth = 0.0f, Height = 42.0f;
        FVector2D Position = FVector2D::ZeroVector;
    };
    constexpr int32 MaxDebugPanels = 5;
    TArray<FPanel, TInlineAllocator<MaxDebugPanels>> Panels;
    FPanel* CurrentPanel = nullptr;
    auto BeginPanel = [&](const TCHAR* Title)
    {
        CurrentPanel = &Panels.AddDefaulted_GetRef();
        CurrentPanel->Title = Title;
    };
    auto DrawSection = [&](const TCHAR* Title)
    {
        CurrentPanel->Rows.Add({Title, FString(), SectionTitleColor, true});
    };
    auto DrawRow = [&](const TCHAR* Label, const FString& Value, FLinearColor Color = FLinearColor::White)
    {
        CurrentPanel->Rows.Add({Label, Value, Color, false});
    };

    if (bShowFlightSystemDebug)
    {
        BeginPanel(TEXT("FLIGHT SYSTEM DIAGNOSTICS"));
        // --- DYNAMICS ---
        DrawSection(TEXT("[ FLIGHT DYNAMICS ]"));
        DrawRow(TEXT("TAS"), FString::Printf(TEXT("%.1f m/s (%.0f km/h)"), Model.Dynamics.AirspeedMps, Model.Dynamics.AirspeedKmh));
        DrawRow(TEXT("Altitude"), FString::Printf(TEXT("%.1f m"), Model.Dynamics.AltitudeM));
        DrawRow(TEXT("Mach"), FString::Printf(TEXT("%.2f"), Model.Dynamics.Mach));
        DrawRow(TEXT("Angle of Attack"), FString::Printf(TEXT("%.2f deg"), Model.Dynamics.AoADegrees));
        DrawRow(TEXT("G-Force (Total)"), FString::Printf(TEXT("%.2f G"), Model.Dynamics.GForceTotal));
        DrawRow(TEXT("GT root FRD p/q/r"),Model.Dynamics.bHasBodyRates?FString::Printf(TEXT("%+.2f / %+.2f / %+.2f deg/s"),
            Model.Dynamics.BodyRollRateDegPerSec,Model.Dynamics.BodyPitchRateDegPerSec,Model.Dynamics.BodyYawRateDegPerSec):TEXT("UNAVAILABLE"));

        // --- CONTROLS ---
        DrawSection(TEXT("[ PILOT INPUTS ]"));
        DrawRow(TEXT("Engine 0 throttle"), FString::Printf(TEXT("%.1f%%"), Model.Inputs.EngineZeroThrottlePercent));
        DrawRow(TEXT("Stick Pitch"), FString::Printf(TEXT("%.2f"), Model.Inputs.StickPitch));
        DrawRow(TEXT("Stick Roll"), FString::Printf(TEXT("%.2f"), Model.Inputs.StickRoll));
        DrawRow(TEXT("Rudder Yaw"), FString::Printf(TEXT("%.2f"), Model.Inputs.RudderYaw));
        DrawRow(TEXT("Steering Raw / App"), FString::Printf(TEXT("%+.2f / %+.2f"),
            Model.Inputs.RawSteeringPercent / 100.0f, Model.Inputs.AppliedSteeringPercent / 100.0f));
        DrawRow(TEXT("Brake Raw L / R"), FString::Printf(TEXT("%.1f%% / %.1f%%"),
            Model.Inputs.RawLeftBrakePercent, Model.Inputs.RawRightBrakePercent));
        DrawRow(TEXT("Brake App L / R"), FString::Printf(TEXT("%.1f%% / %.1f%%"),
            Model.Inputs.AppliedLeftBrakePercent, Model.Inputs.AppliedRightBrakePercent));
        DrawRow(TEXT("Parking Brake"), Model.Inputs.bParkingBrakeEngaged ? TEXT("SET") : TEXT("RELEASED"),
            Model.Inputs.bParkingBrakeEngaged ? SuccessColor : ValueColor);
        DrawRow(TEXT("Retained PT yaw / damper"), FString::Printf(TEXT("%+.2f deg/s / %.2f"),
            Model.Dynamics.Aero.BodyYawRateDegPerSec, Model.Dynamics.GroundYawDamperScale));

        // --- SYSTEMS ---
        DrawSection(TEXT("[ AIRCRAFT SYSTEMS ]"));
        DrawRow(TEXT("Engine Status"), Model.Inputs.bEngineRunning ? TEXT("RUNNING") : TEXT("OFF"), Model.Inputs.bEngineRunning ? SuccessColor : WarningColor);
        DrawRow(TEXT("Afterburner"), Model.Inputs.bAfterburnerEngaged ? TEXT("ENGAGED") : TEXT("IDLE"), Model.Inputs.bAfterburnerEngaged ? SuccessColor : LabelColor);
        DrawRow(TEXT("Landing Gear"), Model.Inputs.bGearRetracted ? TEXT("RETRACTED") : TEXT("DEPLOYED"), Model.Inputs.bGearRetracted ? LabelColor : SuccessColor);
        DrawRow(TEXT("Flaps"), FString::Printf(TEXT("%.0f%%"), Model.Inputs.FlapPercent));

        // --- STATUS / WARNINGS ---
        DrawSection(TEXT("[ FLIGHT STATUS ]"));
        DrawRow(TEXT("Stall Condition"), Model.Dynamics.bIsStalled ? TEXT("STALLED") : TEXT("NOMINAL"), Model.Dynamics.bIsStalled ? WarningColor : SuccessColor);

        if (Model.Dynamics.bIsStalled)
        {
            DrawRow(TEXT("Stall Intensity"), FString::Printf(TEXT("%.2f"), Model.Dynamics.StallIntensity), WarningColor);
        }

        // --- PHYSICS PROPERTIES ---
        DrawSection(TEXT("[ PHYSICS PROPERTIES ]"));
        DrawRow(TEXT("Configured Dry Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.ConfiguredAircraftMassKg));
        DrawRow(TEXT("Dry COM Datum"), FString::Printf(TEXT("X:%.1f Y:%.1f Z:%.1f m"), Model.MassAndPhysics.ConfiguredCOM.X, Model.MassAndPhysics.ConfiguredCOM.Y, Model.MassAndPhysics.ConfiguredCOM.Z));
    }

    if (bShowGearSystemDebug)
    {
        BeginPanel(TEXT("LANDING GEAR TELEMETRY"));
        if (!Model.Gear.bGearSystemEnabled)
        {
            DrawRow(TEXT("Gear System"), TEXT("DISABLED (Conventional Flight Model)"), LabelColor);
        }
        else
        {
            DrawSection(TEXT("[ GEAR OVERVIEW ]"));

            if (Model.Gear.bAnyWheelOnGround)
            {
                DrawRow(TEXT("Weight on Wheels"), FString::Printf(TEXT("ON GROUND (%d wheels)"), Model.Gear.NumWheelsOnGround), SuccessColor);
            }
            else
            {
                DrawRow(TEXT("Weight on Wheels"), TEXT("IN FLIGHT"), SectionTitleColor);
            }

            DrawRow(TEXT("Gear Deployment"), !Model.Gear.bGearRetracted ? TEXT("DEPLOYED") : TEXT("RETRACTED"), !Model.Gear.bGearRetracted ? SuccessColor : LabelColor);
            DrawRow(TEXT("Ground Support"), FString::Printf(TEXT("%.0f%%"),
                Model.Gear.GroundSupportRatio * 100.0f));

            DrawRow(TEXT("Suspension Load"), FString::Printf(TEXT("%.0f N (%.0f%% Weight)"),
                Model.Gear.TotalSpringLoadN, Model.Gear.SuspensionLoadRatio * 100.0f));
            DrawRow(TEXT("Tire Load"), FString::Printf(TEXT("%.0f N"), Model.Gear.TotalTireLoadN));

            DrawRow(TEXT("Steering Raw / App"), FString::Printf(TEXT("%+.0f%% / %+.0f%%"),
                Model.Inputs.RawSteeringPercent, Model.Gear.AppliedSteeringPercent));
            DrawRow(TEXT("Brake Raw L / R"), FString::Printf(TEXT("%.0f%% / %.0f%%"),
                Model.Inputs.RawLeftBrakePercent, Model.Inputs.RawRightBrakePercent));
            DrawRow(TEXT("Brake App L / R"), FString::Printf(TEXT("%.0f%% / %.0f%% | Park: %s"),
                Model.Gear.AppliedLeftBrakePressure * 100.0f,
                Model.Gear.AppliedRightBrakePressure * 100.0f,
                Model.Gear.bParkingBrakeCommand ? TEXT("SET") : TEXT("OFF")));

            for (const FAircraftWheelDiagnostic& WheelDiag : Model.Gear.Wheels)
            {
                DrawSection(*FString::Printf(TEXT("[ WHEEL %d: %s ]"), WheelDiag.WheelIndex, *WheelDiag.BoneName.ToString()));

                if (WheelDiag.bHasPhysicsOutput)
                {
                    DrawRow(TEXT("Contact State"), WheelDiag.bInContact ? TEXT("CONTACT (Ground)") : TEXT("AIR"), WheelDiag.bInContact ? SuccessColor : WarningColor);
                    DrawRow(TEXT("Strut Offset"), FString::Printf(TEXT("%.1f cm (Rate: %.0f%%)%s"), WheelDiag.SuspensionOffsetCm, WheelDiag.CompressionRatio * 100.0f, WheelDiag.bBottomed ? TEXT(" [BOTTOMED]") : TEXT("")), WheelDiag.bBottomed ? WarningColor : SuccessColor);
                    DrawRow(TEXT("Stroke Limits"), FString::Printf(TEXT("Drop: -%.1f | Raise: +%.1f cm"), WheelDiag.SuspensionMaxDropCm, WheelDiag.SuspensionMaxRaiseCm));
                    DrawRow(TEXT("Spring / Tire Load"), FString::Printf(TEXT("%.0f / %.0f N"),
                        WheelDiag.SpringForceN, WheelDiag.WheelLoadForceN));
                    DrawRow(TEXT("Steering Scale"), FString::Printf(TEXT("%.2f"), WheelDiag.SteeringSpeedScale));
                    DrawRow(TEXT("Steer / RPM"), FString::Printf(TEXT("%+.1f / %+.1f deg | %.0f RPM"),
                        WheelDiag.SteeringTargetAngleDeg, WheelDiag.SteeringAngleDeg, WheelDiag.WheelRPM));
                    DrawRow(TEXT("Brake / Torque"), FString::Printf(TEXT("%s / %.0f%% | %.0f Nm"),
                        BrakeSideText(WheelDiag.BrakeSide), WheelDiag.AppliedBrakePressure * 100.0f,
                        WheelDiag.AppliedBrakeTorqueNm));
                    DrawRow(TEXT("Slip / Friction"), FString::Printf(TEXT("Slip: %.1f deg%s"), WheelDiag.SlipAngleDeg, WheelDiag.bAntiSkidActive ? TEXT(" (ANTI-SKID)") : TEXT("")), (WheelDiag.bIsSkidding || WheelDiag.bAntiSkidActive) ? WarningColor : ValueColor);
                }
                else DrawRow(TEXT("Physics Output"), TEXT("UNAVAILABLE"), LabelColor);
            }
        }
    }

    if (bShowSimulatedBodyDebug)
    {
        BeginPanel(TEXT("SIMULATED BODY & MASS"));
        DrawSection(TEXT("[ SIMULATED MESH WORLD MOTION ]"));
        DrawRow(TEXT("Mesh"), Model.SimulatedBody.MeshName);
        DrawRow(TEXT("Mesh / Body Valid"), FString::Printf(TEXT("%s / %s"),
            Model.SimulatedBody.bHasMesh ? TEXT("YES") : TEXT("NO"),
            Model.SimulatedBody.bHasValidBody ? TEXT("YES") : TEXT("NO")));
        if (Model.SimulatedBody.bHasMesh)
        {
            DrawRow(TEXT("World X / Y (cm)"), FString::Printf(TEXT("%.3f / %.3f"),
                Model.SimulatedBody.WorldLocationCm.X, Model.SimulatedBody.WorldLocationCm.Y));
            DrawRow(TEXT("World Z (cm)"), FString::Printf(TEXT("%.3f"), Model.SimulatedBody.WorldLocationCm.Z));
            DrawRow(TEXT("Pitch / Yaw (deg)"), FString::Printf(TEXT("%+.3f / %+.3f"),
                Model.SimulatedBody.WorldRotationDegrees.Pitch, Model.SimulatedBody.WorldRotationDegrees.Yaw));
            DrawRow(TEXT("Roll (deg)"), FString::Printf(TEXT("%+.3f"), Model.SimulatedBody.WorldRotationDegrees.Roll));
        }
        if (Model.SimulatedBody.bIsSimulatingPhysics)
        {
            DrawRow(TEXT("Physics Vx / Vy"), FString::Printf(TEXT("%+.4f / %+.4f cm/s"),
                Model.SimulatedBody.PhysicsLinearVelocityCmPerSec.X, Model.SimulatedBody.PhysicsLinearVelocityCmPerSec.Y));
            DrawRow(TEXT("Physics Vz"), FString::Printf(TEXT("%+.4f cm/s"), Model.SimulatedBody.PhysicsLinearVelocityCmPerSec.Z));
        }
        else
        {
            DrawRow(TEXT("Physics Velocity"), TEXT("UNAVAILABLE (not simulating)"), WarningColor);
        }

        DrawSection(TEXT("[ CHAOS SOLVER PARTICLE ]"));
        DrawRow(TEXT("Particle Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.MassBalance.SimulatedMassKg));
        DrawRow(TEXT("Gravity Load"), FString::Printf(TEXT("%.0f N (%.2f m/s^2)"),
            Model.MassAndPhysics.MassBalance.TotalGravityLoad_N, Model.MassAndPhysics.MassBalance.EffectiveGravity_mps2));
        DrawRow(TEXT("Particle COM (cm)"), FString::Printf(TEXT("X:%.1f Y:%.1f Z:%.1f"), Model.MassAndPhysics.MassBalance.CenterOfMassLocal_cm.X, Model.MassAndPhysics.MassBalance.CenterOfMassLocal_cm.Y, Model.MassAndPhysics.MassBalance.CenterOfMassLocal_cm.Z));
        DrawRow(TEXT("Inertia (kg m^2)"), FString::Printf(TEXT("%.0f, %.0f, %.0f"), Model.MassAndPhysics.MassBalance.PrincipalInertia_kgm2.X, Model.MassAndPhysics.MassBalance.PrincipalInertia_kgm2.Y, Model.MassAndPhysics.MassBalance.PrincipalInertia_kgm2.Z));

        DrawSection(TEXT("[ SKELETAL MESH BODY ]"));
        DrawRow(TEXT("Mesh Total Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.MeshTotalMassKg));
        DrawRow(TEXT("Root Body Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.RootBodyMassKg));
        DrawRow(TEXT("Mass Overridden"), Model.MassAndPhysics.bMassOverridden ? TEXT("TRUE") : TEXT("FALSE"), Model.MassAndPhysics.bMassOverridden ? SuccessColor : WarningColor);
        DrawRow(TEXT("Override Value"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.MassOverrideKg));
        DrawRow(TEXT("Phys Simulating"), Model.MassAndPhysics.bIsPhysSimulating ? TEXT("TRUE") : TEXT("FALSE"));

        DrawSection(TEXT("[ COMPONENT SETTING ]"));
        DrawRow(TEXT("Configured Dry Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.ConfiguredAircraftMassKg));
    }

    if (bShowAppliedStateDebug)
    {
        BeginPanel(TEXT("APPLIED FLIGHT STATE"));
        DrawRow(TEXT("Epoch / Revision"), FString::Printf(TEXT("%lld / %lld"), Model.SimulationEpoch, Model.AppliedConfigurationRevision));
        DrawRow(TEXT("Step / Age"), FString::Printf(TEXT("%lld / %.3f s"), Model.SimulationStep, Model.OutputAgeSeconds));
        DrawRow(TEXT("CAS / GS"), FString::Printf(TEXT("%.1f / %.1f m/s"), Model.Dynamics.CalibratedAirspeedMps, Model.Dynamics.GroundSpeedMps));
        DrawRow(TEXT("Static p / T"), Model.Dynamics.bAtmosphereOutOfRange ? TEXT("OUT OF RANGE") :
            FString::Printf(TEXT("%.0f Pa / %.1f K"), Model.Dynamics.StaticPressurePa, Model.Dynamics.StaticTemperatureK));
        DrawRow(TEXT("Law / Flags"), FString::Printf(TEXT("%s / 0x%X"), *Model.ControlLaw.Identity.ActiveEntry.ToString(), Model.Control.StatusFlags));
        DrawRow(TEXT("Requested / fallback"),FString::Printf(TEXT("%s / %s"),*Model.ControlLaw.Identity.RequestedEntry.ToString(),*Model.ControlLaw.Identity.FallbackEntry.ToString()));
        DrawRow(TEXT("Law revision / evaluations"),FString::Printf(TEXT("%lld / %lld"),Model.ControlLaw.Identity.Revision,Model.ControlLaw.EvaluationCount));
        DrawRow(TEXT("Law fault / rejection"),FString::Printf(TEXT("%u / %u%s"),uint8(Model.ControlLaw.Identity.Fault),uint8(Model.ControlLaw.Identity.LastRejection),Model.ControlLaw.bFaultLatched?TEXT(" LATCHED"):TEXT("")));
        for(const auto& Channel:Model.ControlLaw.Diagnostics)
            DrawRow(*Channel.Name.ToString(),Channel.bValid?FString::Printf(TEXT("%.6g %s"),Channel.Value,*Channel.Units.ToString()):TEXT("UNAVAILABLE"));
        DrawRow(TEXT("Trim R/P/Y"),FString::Printf(TEXT("%+.3f / %+.3f / %+.3f"),Model.Control.Trim.Roll.Position,Model.Control.Trim.Pitch.Position,Model.Control.Trim.Rudder.Position));
        DrawRow(TEXT("Trim CAS / Auto"),FString::Printf(TEXT("%.1f m/s / %+.3f rad"),Model.Control.Trim.TrimCASMps,Model.Control.Trim.AutoPitchRadians));
        DrawRow(TEXT("Demand / Actual"), FString::Printf(TEXT("%.2f / %.2f C*"), Model.Control.DemandedCStar, Model.Control.MeasuredCStar));
        DrawRow(TEXT("Mass / Fuel"), FString::Printf(TEXT("%.1f / %.1f kg"), Model.MassAndPhysics.MassBalance.SimulatedMassKg, Model.MassAndPhysics.MassBalance.FuelMassKg));
        DrawRow(TEXT("Damage loss"), Model.Damage.bValid ? FString::Printf(TEXT("S:%X C:%X E:%X"),
            Model.Damage.SeveredAeroStationMask, Model.Damage.LostControlSurfaceMask,
            Model.Damage.DetachedEngineMask) : TEXT("UNAVAILABLE"));
        for (const FAircraftSurfaceOutput& Surface : Model.Control.Surfaces)
        {
            DrawRow(*FString::Printf(TEXT("Surface %d (deg)"), Surface.SurfaceId),
                FString::Printf(TEXT("%+.1f / %+.1f 0x%X"),
                    FMath::RadiansToDegrees(Surface.DesiredAngleRadians),
                    FMath::RadiansToDegrees(Surface.AchievedAngleRadians), Surface.StatusFlags));
        }
        for (const FAircraftStationOutput& Station : Model.Stations)
        {
            DrawRow(*FString::Printf(TEXT("Station %d alpha/q"), Station.StationId),
                FString::Printf(TEXT("%+.1f deg / %.0f Pa  CL %.2f"),
                    Station.AlphaDegrees, Station.DynamicPressurePa, Station.CL));
        }
    }

    if (bShowEngineDebug)
    {
        BeginPanel(TEXT("ENGINE DEBUG"));
        DrawRow(TEXT("Epoch / Revision"), FString::Printf(TEXT("%lld / %lld"), Model.SimulationEpoch, Model.AppliedConfigurationRevision));
        DrawRow(TEXT("Published time / Age"), FString::Printf(TEXT("%.3f / %.3f s"), Model.SimulationTimeSeconds, Model.OutputAgeSeconds));
        DrawRow(TEXT("Gear contact"), Model.Gear.bAnyWheelOnGround ? TEXT("ON GROUND") : TEXT("AIR"));
        if (Model.Engines.IsEmpty()) DrawRow(TEXT("Engine telemetry"), TEXT("UNAVAILABLE (no published engines)"));
        for (int32 EngineIndex = 0; EngineIndex < Model.Engines.Num(); ++EngineIndex)
        {
            const FAircraftEngineOutput& Engine = Model.Engines[EngineIndex];
            DrawSection(*FString::Printf(TEXT("[ ENGINE %d : %s ]"), EngineIndex, *EngineEnumText(Engine.EngineType)));
            DrawRow(TEXT("Pilot / command throttle"), FString::Printf(TEXT("%+.3f / %+.3f"), Model.Inputs.RawControls.Engines[EngineIndex].Throttle, Model.Inputs.AppliedControls.Engines[EngineIndex].Throttle));
            DrawRow(TEXT("Operating / AB"), EngineEnumText(Engine.OperatingState) + TEXT(" / ") + EngineEnumText(Engine.AfterburnerState));
            DrawRow(TEXT("Validity / Status mask"), FString::Printf(TEXT("0x%X / 0x%X"), Engine.ValidFields, Engine.StatusFlags));
            DrawRow(TEXT("Status"), EngineStatusText(Engine.StatusFlags));
            DrawRow(TEXT("State transitions"), FString::FromInt(Engine.StateTransitionCounter));
            DrawRow(TEXT("Nozzle supply / light-off"),(Engine.ValidFields&int32(EAircraftEngineTelemetryField::Nozzle))?(FString(Engine.bNozzleSupplyAvailable?TEXT("Available"):TEXT("Unavailable"))+TEXT(" / ")+(Engine.bNozzleLightoffReady?TEXT("Ready"):TEXT("Blocked"))):FString(TEXT("UNAVAILABLE")));
            DrawRow(TEXT("Reverser state"), EngineEnumText(Engine.ReverserState));
            for (const FEngineDiagnosticReading& Reading : EngineReadings)
            {
                const bool bInvalid = (Engine.ValidFields & int32(Reading.Field)) != 0 && !FMath::IsFinite(Engine.*Reading.Value);
                DrawRow(Reading.Label, EngineReadingText(Engine, Reading, false), bInvalid ? WarningColor : ValueColor);
            }
        }
    }

    // Measure actual text/rows, then place each enabled panel in the shortest column.
    // Hidden windows reserve no space; final fitting keeps the whole overlay inside the canvas.
    auto TextWidth = [&](const FString& Text, float Scale)
    {
        float Width = 0.0f, Height = 0.0f;
        Canvas->StrLen(Font, Text, Width, Height);
        return Width * Scale;
    };
    float PanelWidth = 310.0f;
    for (FPanel& Panel : Panels)
    {
        float ValueWidth = 0.0f;
        PanelWidth = FMath::Max(PanelWidth, TextWidth(Panel.Title, TitleScale) + 20.0f);
        for (const FRow& Row : Panel.Rows)
        {
            Panel.Height += RowStep + (Row.bSection ? 4.0f : 0.0f);
            if (Row.bSection)
                PanelWidth = FMath::Max(PanelWidth, TextWidth(Row.Label, TextScale) + 16.0f);
            else
            {
                Panel.LabelWidth = FMath::Max(Panel.LabelWidth, TextWidth(Row.Label, TextScale));
                ValueWidth = FMath::Max(ValueWidth, TextWidth(Row.Value, TextScale));
            }
        }
        PanelWidth = FMath::Max(PanelWidth, Panel.LabelWidth + ValueWidth + 28.0f);
    }
    const FVector2D Origin(25.0f, YPos + 8.0f);
    const float AvailableWidth = Canvas->SizeX - Origin.X - 10.0f;
    const float AvailableHeight = Canvas->SizeY - Origin.Y - 10.0f;
    const int32 ColumnCount = FMath::Clamp(FMath::FloorToInt((AvailableWidth + Gap) / (PanelWidth + Gap)), 1, Panels.Num());
    float ColumnBottoms[MaxDebugPanels] = {};
    for (FPanel& Panel : Panels)
    {
        int32 Column = 0;
        for (int32 I = 1; I < ColumnCount; ++I)
            if (ColumnBottoms[I] < ColumnBottoms[Column]) Column = I;
        Panel.Position = FVector2D(Column * (PanelWidth + Gap), ColumnBottoms[Column]);
        ColumnBottoms[Column] += Panel.Height + Gap;
    }
    float LayoutHeight = 0.0f;
    for (int32 I = 0; I < ColumnCount; ++I) LayoutHeight = FMath::Max(LayoutHeight, ColumnBottoms[I] - Gap);
    const float LayoutWidth = ColumnCount * (PanelWidth + Gap) - Gap;
    const float FitScale = FMath::Min3(1.0f, AvailableWidth / LayoutWidth, AvailableHeight / LayoutHeight);
    auto DrawTile = [&](FVector2D Position, FVector2D Size, const FLinearColor& Color)
    {
        FCanvasTileItem Tile(Origin + Position * FitScale, Size * FitScale, Color);
        Tile.BlendMode = SE_BLEND_Translucent;
        Canvas->DrawItem(Tile);
    };
    auto DrawText = [&](FVector2D Position, const FString& Text, const FLinearColor& Color, float Scale)
    {
        FCanvasTextItem Item(Origin + Position * FitScale, FText::FromString(Text), Font, Color);
        Item.Scale = FVector2D(Scale * FitScale, Scale * FitScale);
        Canvas->DrawItem(Item);
    };
    for (const FPanel& Panel : Panels)
    {
        const FVector2D P = Panel.Position;
        DrawTile(P, FVector2D(PanelWidth, Panel.Height), BgColor);
        DrawTile(P, FVector2D(PanelWidth, 1.0f), BorderColor);
        DrawTile(P + FVector2D(0, Panel.Height), FVector2D(PanelWidth, 1.0f), BorderColor);
        DrawTile(P, FVector2D(1.0f, Panel.Height), BorderColor);
        DrawTile(P + FVector2D(PanelWidth, 0), FVector2D(1.0f, Panel.Height), BorderColor);
        DrawTile(P + FVector2D(0, 26), FVector2D(PanelWidth, 1), SectionTitleColor);
        DrawText(P + FVector2D(10, 6), Panel.Title, SectionTitleColor, TitleScale);
        float RowY = 34.0f;
        for (const FRow& Row : Panel.Rows)
        {
            if (Row.bSection) RowY += 4.0f;
            DrawText(P + FVector2D(8, RowY), Row.Label, Row.bSection ? Row.Color : LabelColor, TextScale);
            if (!Row.bSection) DrawText(P + FVector2D(20 + Panel.LabelWidth, RowY), Row.Value, Row.Color, TextScale);
            RowY += RowStep;
        }
    }
    YPos = Origin.Y + LayoutHeight * FitScale + Gap;
}

#endif // !(UE_BUILD_SHIPPING)
