// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// ---------------------------------------------------

#include "AircraftComponent.h"
#include "AircraftDiagnosticTypes.h"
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
}

void UAircraftComponent::UpdateDiagnosticSnapshotLogging(float DeltaTime)
{
    if (!bEnableDebugMode || !bLogDiagnosticSnapshots)
    {
        DiagnosticSnapshotElapsedSeconds = 0.0f;
        return;
    }

    const float Interval = FMath::Max(
        FMath::IsFinite(DiagnosticSnapshotInterval) ? DiagnosticSnapshotInterval : 1.0f,
        0.1f);
    DiagnosticSnapshotElapsedSeconds += FMath::Max(DeltaTime, 0.0f);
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
    Model.WorldTimeSeconds = World ? World->GetTimeSeconds() : 0.0f;
    Model.FrameCounter = static_cast<uint64>(GFrameCounter);

    const FAircraftSystemsOutput& SystemsOutput = AircraftSystemsOutput;
    const FFlightAeroOutput& FlightAero = SystemsOutput.FlightAeroOutput;
    const FFlightControlInput& CtrlOut = SystemsOutput.FlightControlOutput;
    const FFlightControlInput PilotIn = GetRawFlightControlInput();
    const FGearResultOutput& GearOut = GetGearOutput();
    const USkeletalMeshComponent* TargetMesh = GetMesh();
    const FBodyInstance* BI = TargetMesh ? TargetMesh->GetBodyInstance() : nullptr;

    // 1. Flight Dynamics
    Model.Dynamics.AirspeedMps = FlightAero.Airspeed_ms;
    Model.Dynamics.AirspeedKmh = FlightAero.Airspeed_ms * 3.6f;
    Model.Dynamics.AltitudeM = FlightAero.Altitude_m;
    Model.Dynamics.Mach = FlightAero.CurrentMach;
    Model.Dynamics.AoADegrees = FlightAero.AoA_Degrees;
    Model.Dynamics.GForceTotal = FlightAero.GForce_Total;
    Model.Dynamics.BodyYawRateDegPerSec = FlightAero.BodyYawRateDegreesPerSecond;
    Model.Dynamics.GroundYawDamperScale = FlightAero.GroundYawDamperScale;
    Model.Dynamics.bIsStalled = FlightAero.bIsStalled;
    Model.Dynamics.StallIntensity = FlightAero.StallIntensity;

    // 2. Pilot & Control Inputs
    Model.Inputs.ThrottlePercent = PilotIn.ThrottleInput * 100.0f;
    Model.Inputs.StickPitch = PilotIn.PitchInput;
    Model.Inputs.StickRoll = PilotIn.RollInput;
    Model.Inputs.RudderYaw = PilotIn.YawInput;
    Model.Inputs.RawSteeringPercent = PilotIn.GearInput.SteeringInput * 100.0f;
    Model.Inputs.AppliedSteeringPercent = CtrlOut.GearInput.SteeringInput * 100.0f;
    Model.Inputs.RawLeftBrakePercent = PilotIn.GearInput.LeftWheelBrakeInput * 100.0f;
    Model.Inputs.RawRightBrakePercent = PilotIn.GearInput.RightWheelBrakeInput * 100.0f;
    Model.Inputs.AppliedLeftBrakePercent = CtrlOut.GearInput.LeftWheelBrakeInput * 100.0f;
    Model.Inputs.AppliedRightBrakePercent = CtrlOut.GearInput.RightWheelBrakeInput * 100.0f;
    Model.Inputs.bParkingBrakeEngaged = PilotIn.GearInput.bParkingBrakeEngaged;
    Model.Inputs.bEngineRunning = CtrlOut.bEngineToggleInput;
    Model.Inputs.bAfterburnerEngaged = CtrlOut.bAfterburnerInput;
    Model.Inputs.bGearRetracted = CtrlOut.bGearRetractionInput;
    Model.Inputs.FlapPercent = CtrlOut.FlapInput * 100.0f;

    // 3. Gear Overview
    Model.Gear.bGearSystemEnabled = bEnableGearSystem;
    Model.Gear.bAnyWheelOnGround = GearOut.bAnyWheelOnGround;
    Model.Gear.NumWheelsOnGround = GearOut.NumWheelsOnGround;
    Model.Gear.bGearRetracted = PilotIn.bGearRetractionInput;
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

        if (GearOut.Wheels.IsValidIndex(WheelIndex))
        {
            const FWheelResultOutput& WheelOut = GearOut.Wheels[WheelIndex];
            WheelDiag.bHasPhysicsOutput = true;
            WheelDiag.bInContact = WheelOut.bInContact;
            WheelDiag.SuspensionOffsetCm = WheelOut.SuspensionOffset;

            const FGearWheelOutput* AnimOut = SystemsOutput.GearWheelsOutput.IsValidIndex(WheelIndex)
                ? &SystemsOutput.GearWheelsOutput[WheelIndex]
                : nullptr;

            WheelDiag.CompressionRatio = AnimOut ? AnimOut->SuspensionCompression : 0.0f;
            WheelDiag.WheelRPM = AnimOut ? AnimOut->WheelRPM
                : -WheelOut.AngularVelocityRadPerSecond * (30.0f / UE_PI);

            WheelDiag.bBottomed = (WheelOut.SuspensionOffset >= Setup.WheelConfig.SuspensionMaxRaise - 0.1f)
                || (WheelDiag.CompressionRatio >= 0.99f);

            WheelDiag.SpringForceN = WheelOut.SpringForce;
            WheelDiag.WheelLoadForceN = WheelOut.WheelLoadForce;
            WheelDiag.SteeringSpeedScale = WheelOut.SteeringSpeedScale;
            WheelDiag.SteeringTargetAngleDeg = WheelOut.SteeringTargetAngle;
            WheelDiag.SteeringAngleDeg = WheelOut.SteeringAngle;
            WheelDiag.AppliedBrakePressure = WheelOut.AppliedBrakePressure;
            WheelDiag.AppliedBrakeTorqueNm = WheelOut.AppliedBrakeTorqueNm;
            WheelDiag.SlipAngleDeg = WheelOut.SlipAngle;
            WheelDiag.bIsSkidding = WheelOut.bIsSkidding;
            WheelDiag.bAntiSkidActive = WheelOut.bAntiSkidActive;

            TotalSpringLoad += WheelOut.SpringForce;
            TotalTireLoad += WheelOut.WheelLoadForce;
        }

        Model.Gear.Wheels.Add(WheelDiag);
    }

    Model.Gear.TotalSpringLoadN = TotalSpringLoad;
    Model.Gear.TotalTireLoadN = TotalTireLoad;
    const FAircraftPhysicsOutput& PhysOut = SystemsOutput.PhysicsOutput;
    Model.Gear.TotalGravityLoadN = PhysOut.TotalGravityLoadN;
    Model.Gear.SuspensionLoadRatio = PhysOut.TotalGravityLoadN > 0.0f ? (TotalSpringLoad / PhysOut.TotalGravityLoadN) : 0.0f;

    // 4. Rigid Body Physics & Mass
    Model.MassAndPhysics.ParticleMassKg = PhysOut.ParticleMassKg;
    Model.MassAndPhysics.ParticleCOM = PhysOut.ParticleCenterOfMass;
    Model.MassAndPhysics.ParticleInertia = PhysOut.ParticleMomentOfInertia;
    Model.MassAndPhysics.GravityLoadN = PhysOut.TotalGravityLoadN;
    Model.MassAndPhysics.EffectiveGravityMagnitude = PhysOut.EffectiveGravityMagnitude;

    Model.MassAndPhysics.MeshTotalMassKg = TargetMesh ? TargetMesh->GetMass() : 0.0f;
    Model.MassAndPhysics.RootBodyMassKg = BI ? BI->GetBodyMass() : 0.0f;
    Model.MassAndPhysics.bMassOverridden = BI && BI->bOverrideMass;
    Model.MassAndPhysics.MassOverrideKg = BI ? BI->GetMassOverride() : 0.0f;
    Model.MassAndPhysics.bIsPhysSimulating = BI && BI->IsInstanceSimulatingPhysics();

    Model.MassAndPhysics.ConfiguredAircraftMassKg = PhysicsProperties.AircraftMass;
    Model.MassAndPhysics.bOverrideCOM = PhysicsProperties.bOverrideCOM;
    Model.MassAndPhysics.ConfiguredCOM = PhysicsProperties.CenterOfMass;
    Model.MassAndPhysics.ConfiguredInertiaScale = PhysicsProperties.InertiaScale;

    return Model;
}

FString UAircraftComponent::BuildDiagnosticSnapshot() const
{
    const FAircraftDiagnosticModel Model = BuildDiagnosticModel();

    FString Snapshot;
    Snapshot.Reserve(2048 + Model.Gear.Wheels.Num() * 320);
    Snapshot += FString::Printf(
        TEXT("\n========== JETFLIGHT DIAGNOSTIC SNAPSHOT =========="
             "\nActor: %s | World Time: %.3f s | Frame: %llu"
             "\n[FLIGHT DYNAMICS]"
             "\nAirspeed: %.1f m/s (%.0f km/h) | Altitude: %.1f m | Mach: %.2f"
             "\nAoA: %.2f deg | G-Force: %.2f G"
             "\n[PILOT INPUTS]"
             "\nThrottle: %.1f%% | Pitch: %.2f | Roll: %.2f | Yaw: %.2f"
             "\nSteering Raw/Applied: %+.1f%% / %+.1f%%"
             "\nBrake Raw L/R: %.1f%% / %.1f%% | Applied L/R: %.1f%% / %.1f%% | Parking: %s"
             "\nBody Yaw Rate: %+.2f deg/s | Ground Yaw Damper: %.2f"
             "\n[AIRCRAFT SYSTEMS]"
             "\nEngine: %s | Afterburner: %s | Gear: %s | Flaps: %.0f%%"
             "\n[FLIGHT STATUS]"
             "\nStall: %s | Stall Intensity: %.2f"
             "\n[PHYSICS PROPERTIES]"
             "\nAircraft Mass: %.1f kg | Override COM: %s | COM: X:%.1f Y:%.1f Z:%.1f"
             "\nInertia Scale: X:%.2f Y:%.2f Z:%.2f"),
        *Model.ActorName, Model.WorldTimeSeconds, Model.FrameCounter,
        Model.Dynamics.AirspeedMps, Model.Dynamics.AirspeedKmh,
        Model.Dynamics.AltitudeM, Model.Dynamics.Mach,
        Model.Dynamics.AoADegrees, Model.Dynamics.GForceTotal,
        Model.Inputs.ThrottlePercent, Model.Inputs.StickPitch,
        Model.Inputs.StickRoll, Model.Inputs.RudderYaw,
        Model.Inputs.RawSteeringPercent, Model.Inputs.AppliedSteeringPercent,
        Model.Inputs.RawLeftBrakePercent,
        Model.Inputs.RawRightBrakePercent,
        Model.Inputs.AppliedLeftBrakePercent,
        Model.Inputs.AppliedRightBrakePercent,
        Model.Inputs.bParkingBrakeEngaged ? TEXT("SET") : TEXT("RELEASED"),
        Model.Dynamics.BodyYawRateDegPerSec, Model.Dynamics.GroundYawDamperScale,
        Model.Inputs.bEngineRunning ? TEXT("RUNNING") : TEXT("OFF"),
        Model.Inputs.bAfterburnerEngaged ? TEXT("ENGAGED") : TEXT("IDLE"),
        Model.Inputs.bGearRetracted ? TEXT("RETRACTED") : TEXT("DEPLOYED"),
        Model.Inputs.FlapPercent,
        Model.Dynamics.bIsStalled ? TEXT("STALLED") : TEXT("NOMINAL"),
        Model.Dynamics.StallIntensity,
        Model.MassAndPhysics.ConfiguredAircraftMassKg,
        Model.MassAndPhysics.bOverrideCOM ? TEXT("TRUE") : TEXT("FALSE"),
        Model.MassAndPhysics.ConfiguredCOM.X, Model.MassAndPhysics.ConfiguredCOM.Y, Model.MassAndPhysics.ConfiguredCOM.Z,
        Model.MassAndPhysics.ConfiguredInertiaScale.X, Model.MassAndPhysics.ConfiguredInertiaScale.Y, Model.MassAndPhysics.ConfiguredInertiaScale.Z);

    Snapshot += FString::Printf(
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
            Snapshot += FString::Printf(TEXT("\n[WHEEL %d: %s] No physics output"),
                WheelDiag.WheelIndex, *WheelDiag.BoneName.ToString());
            continue;
        }

        Snapshot += FString::Printf(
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
    }

    Snapshot += FString::Printf(
        TEXT("\n[SIMULATED BODY & MASS]"
             "\nParticle Mass: %.1f kg | Particle COM: X:%.1f Y:%.1f Z:%.1f"
             "\nParticle Inertia: %.0f, %.0f, %.0f"
             "\nMesh Total Mass: %.1f kg | Root Body Mass: %.1f kg"
             "\nMass Overridden: %s | Override Value: %.1f kg | Phys Simulating: %s"
             "\n=================================================="),
        Model.MassAndPhysics.ParticleMassKg,
        Model.MassAndPhysics.ParticleCOM.X, Model.MassAndPhysics.ParticleCOM.Y, Model.MassAndPhysics.ParticleCOM.Z,
        Model.MassAndPhysics.ParticleInertia.X, Model.MassAndPhysics.ParticleInertia.Y, Model.MassAndPhysics.ParticleInertia.Z,
        Model.MassAndPhysics.MeshTotalMassKg, Model.MassAndPhysics.RootBodyMassKg,
        Model.MassAndPhysics.bMassOverridden ? TEXT("TRUE") : TEXT("FALSE"),
        Model.MassAndPhysics.MassOverrideKg,
        Model.MassAndPhysics.bIsPhysSimulating ? TEXT("TRUE") : TEXT("FALSE"));

    return Snapshot;
}

void UAircraftComponent::DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos)
{
    if (!Canvas || !bEnableDebugMode)
    {
        return;
    }

    UFont* Font = GEngine ? GEngine->GetSmallFont() : nullptr;
    if (!Font)
    {
        return;
    }

    const FAircraftDiagnosticModel Model = BuildDiagnosticModel();

    // Responsive compact layout sizing
    const float TextScale = 0.75f;
    const float TitleScale = 0.85f;
    const float RowStep = 14.0f;
    const float Indent = 8.0f;

    const float X = 25.0f;
    const float Y = YPos + 8.0f;
    const float W = 310.0f;
    const float H = 452.0f + (Model.Dynamics.bIsStalled ? RowStep : 0.0f);

    const FLinearColor BgColor(0.015f, 0.015f, 0.015f, 0.82f);
    const FLinearColor BorderColor(0.12f, 0.12f, 0.12f, 1.0f);
    const FLinearColor HeaderBorderColor(0.0f, 0.5f, 0.7f, 0.6f);
    const FLinearColor SectionTitleColor(0.0f, 0.8f, 1.0f, 1.0f); // Bright Cyan
    const FLinearColor LabelColor(0.68f, 0.68f, 0.68f, 1.0f);
    const FLinearColor WarningColor(1.0f, 0.25f, 0.25f, 1.0f);
    const FLinearColor SuccessColor(0.25f, 1.0f, 0.35f, 1.0f);
    const FLinearColor ValueColor(0.95f, 0.95f, 0.95f, 1.0f); // Soft White

    auto DrawBoxLine = [&](float LineX, float LineY, float LineW, float LineH, const FLinearColor& Color)
    {
        FCanvasTileItem Line(FVector2D(LineX, LineY), FVector2D(LineW, LineH), Color);
        Line.BlendMode = SE_BLEND_Translucent;
        Canvas->DrawItem(Line);
    };

    auto DrawPanelBg = [&](float PanelX, float PanelY, float PanelW, float PanelH, const FString& Title)
    {
        FCanvasTileItem Background(FVector2D(PanelX, PanelY), FVector2D(PanelW, PanelH), BgColor);
        Background.BlendMode = SE_BLEND_Translucent;
        Canvas->DrawItem(Background);

        DrawBoxLine(PanelX, PanelY, PanelW, 1.0f, BorderColor);
        DrawBoxLine(PanelX, PanelY + PanelH, PanelW, 1.0f, BorderColor);
        DrawBoxLine(PanelX, PanelY, 1.0f, PanelH, BorderColor);
        DrawBoxLine(PanelX + PanelW, PanelY, 1.0f, PanelH, BorderColor);
        DrawBoxLine(PanelX, PanelY + 26.0f, PanelW, 1.0f, HeaderBorderColor);

        FCanvasTextItem TitleItem(FVector2D(PanelX + 10.0f, PanelY + 6.0f), FText::FromString(Title), Font, SectionTitleColor);
        TitleItem.Scale = FVector2D(TitleScale, TitleScale);
        Canvas->DrawItem(TitleItem);
    };

    // -------------------------------------------------------------
    // PANEL 1: FLIGHT DYNAMICS & PILOT INPUTS
    // -------------------------------------------------------------
    DrawPanelBg(X, Y, W, H, TEXT("JETFLIGHT SYSTEM DIAGNOSTICS"));

    float CurrentY = Y + 34.0f;
    float CurrentX = X;
    float ColumnX = CurrentX + 130.0f;

    auto DrawSection = [&](const TCHAR* Title)
    {
        CurrentY += 4.0f;
        FCanvasTextItem SectionItem(FVector2D(CurrentX + 6.0f, CurrentY), FText::FromString(Title), Font, SectionTitleColor);
        SectionItem.Scale = FVector2D(TextScale, TextScale);
        Canvas->DrawItem(SectionItem);
        CurrentY += RowStep;
    };

    auto DrawRow = [&](const TCHAR* Label, const FString& Value, FLinearColor Color = FLinearColor::White)
    {
        FCanvasTextItem LabelItem(FVector2D(CurrentX + Indent, CurrentY), FText::FromString(Label), Font, LabelColor);
        LabelItem.Scale = FVector2D(TextScale, TextScale);
        Canvas->DrawItem(LabelItem);

        FCanvasTextItem ValueItem(FVector2D(ColumnX, CurrentY), FText::FromString(Value), Font, Color);
        ValueItem.Scale = FVector2D(TextScale, TextScale);
        Canvas->DrawItem(ValueItem);
        CurrentY += RowStep;
    };

    // --- DYNAMICS ---
    DrawSection(TEXT("[ FLIGHT DYNAMICS ]"));
    DrawRow(TEXT("Airspeed"), FString::Printf(TEXT("%.1f m/s (%.0f km/h)"), Model.Dynamics.AirspeedMps, Model.Dynamics.AirspeedKmh));
    DrawRow(TEXT("Altitude"), FString::Printf(TEXT("%.1f m"), Model.Dynamics.AltitudeM));
    DrawRow(TEXT("Mach"), FString::Printf(TEXT("%.2f"), Model.Dynamics.Mach));
    DrawRow(TEXT("Angle of Attack"), FString::Printf(TEXT("%.2f deg"), Model.Dynamics.AoADegrees));
    DrawRow(TEXT("G-Force (Total)"), FString::Printf(TEXT("%.2f G"), Model.Dynamics.GForceTotal));

    // --- CONTROLS ---
    DrawSection(TEXT("[ PILOT INPUTS ]"));
    DrawRow(TEXT("Throttle"), FString::Printf(TEXT("%.1f%%"), Model.Inputs.ThrottlePercent));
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
    DrawRow(TEXT("Yaw Rate / Damper"), FString::Printf(TEXT("%+.2f deg/s / %.2f"),
        Model.Dynamics.BodyYawRateDegPerSec, Model.Dynamics.GroundYawDamperScale));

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
    DrawRow(TEXT("Aircraft Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.ConfiguredAircraftMassKg));
    DrawRow(TEXT("Override COM"), Model.MassAndPhysics.bOverrideCOM ? TEXT("TRUE") : TEXT("FALSE"), Model.MassAndPhysics.bOverrideCOM ? SuccessColor : LabelColor);
    DrawRow(TEXT("Center of Mass"), FString::Printf(TEXT("X:%.1f Y:%.1f Z:%.1f"), Model.MassAndPhysics.ConfiguredCOM.X, Model.MassAndPhysics.ConfiguredCOM.Y, Model.MassAndPhysics.ConfiguredCOM.Z));
    DrawRow(TEXT("Inertia Scale"), FString::Printf(TEXT("X:%.2f Y:%.2f Z:%.2f"), Model.MassAndPhysics.ConfiguredInertiaScale.X, Model.MassAndPhysics.ConfiguredInertiaScale.Y, Model.MassAndPhysics.ConfiguredInertiaScale.Z));


    // -------------------------------------------------------------
    // PANEL 2: LANDING GEAR TELEMETRY
    // -------------------------------------------------------------
    const float GearX = X + W + 10.0f; // 345.0f
    const float GearY = Y;
    const float GearW = 340.0f;
    const float GearH = Model.Gear.bGearSystemEnabled
        ? (172.0f + Model.Gear.Wheels.Num() * 130.0f)
        : 80.0f;

    DrawPanelBg(GearX, GearY, GearW, GearH, TEXT("LANDING GEAR TELEMETRY"));

    CurrentX = GearX;
    CurrentY = GearY + 34.0f;
    ColumnX = CurrentX + 130.0f;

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
        }
    }

    // -------------------------------------------------------------
    // PANEL 3: SIMULATED RIGID BODY & MASS
    // -------------------------------------------------------------
    const float PhysDesiredX = GearX + GearW + 10.0f; // 695.0f
    const float PhysW = 280.0f;
    const float PhysH = 236.0f;
    const bool bFitOnScreen = Canvas && (PhysDesiredX + PhysW <= Canvas->SizeX - 10.0f);
    const float PhysX = bFitOnScreen ? PhysDesiredX : X;
    const float PhysY = bFitOnScreen ? Y : (Y + H + 10.0f);

    DrawPanelBg(PhysX, PhysY, PhysW, PhysH, TEXT("SIMULATED BODY & MASS"));

    CurrentX = PhysX;
    CurrentY = PhysY + 34.0f;
    ColumnX = CurrentX + 115.0f;

    DrawSection(TEXT("[ CHAOS SOLVER PARTICLE ]"));
    DrawRow(TEXT("Particle Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.ParticleMassKg), Model.MassAndPhysics.ParticleMassKg > 5000.0f ? SuccessColor : (Model.MassAndPhysics.ParticleMassKg < 3000.0f ? WarningColor : ValueColor));
    DrawRow(TEXT("Gravity Load"), FString::Printf(TEXT("%.0f N (%.2f m/s^2)"),
        Model.MassAndPhysics.GravityLoadN, Model.MassAndPhysics.EffectiveGravityMagnitude));
    DrawRow(TEXT("Particle COM"), FString::Printf(TEXT("X:%.1f Y:%.1f Z:%.1f"), Model.MassAndPhysics.ParticleCOM.X, Model.MassAndPhysics.ParticleCOM.Y, Model.MassAndPhysics.ParticleCOM.Z));
    DrawRow(TEXT("Particle Inertia"), FString::Printf(TEXT("%.0f, %.0f, %.0f"), Model.MassAndPhysics.ParticleInertia.X, Model.MassAndPhysics.ParticleInertia.Y, Model.MassAndPhysics.ParticleInertia.Z));

    DrawSection(TEXT("[ SKELETAL MESH BODY ]"));
    DrawRow(TEXT("Mesh Total Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.MeshTotalMassKg));
    DrawRow(TEXT("Root Body Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.RootBodyMassKg));
    DrawRow(TEXT("Mass Overridden"), Model.MassAndPhysics.bMassOverridden ? TEXT("TRUE") : TEXT("FALSE"), Model.MassAndPhysics.bMassOverridden ? SuccessColor : WarningColor);
    DrawRow(TEXT("Override Value"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.MassOverrideKg));
    DrawRow(TEXT("Phys Simulating"), Model.MassAndPhysics.bIsPhysSimulating ? TEXT("TRUE") : TEXT("FALSE"));

    DrawSection(TEXT("[ COMPONENT SETTING ]"));
    DrawRow(TEXT("BP Variable Mass"), FString::Printf(TEXT("%.1f kg"), Model.MassAndPhysics.ConfiguredAircraftMassKg));

    YPos = FMath::Max3(YPos + H, YPos + GearH, PhysY + PhysH) + 10.0f;
}

#endif // !(UE_BUILD_SHIPPING)
