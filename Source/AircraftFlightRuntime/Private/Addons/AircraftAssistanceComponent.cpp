// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Addons/AircraftAssistanceComponent.h"
#include "Addons/AircraftAssistanceMath.h"
#include "Aircraft/AircraftComponent.h"
#include "Configuration/FlightConfiguration.h"
#include "Controls/AircraftBuiltInControlLaws.h"
#include "Components/SkeletalMeshComponent.h"
#include "DrawDebugHelpers.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/Controller.h"

namespace
{
    float Axis(float Value) { return FMath::IsFinite(Value) ? FMath::Clamp(Value, -1.0f, 1.0f) : 0.0f; }
    float Positive(float Value, float Fallback) { return FMath::IsFinite(Value) && Value > 0 ? Value : Fallback; }
}

UAircraftAssistanceComponent::UAircraftAssistanceComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.TickGroup = TG_PrePhysics;
    bAutoActivate = true;
}

void UAircraftAssistanceComponent::BeginPlay()
{
    Super::BeginPlay();
    ResolveComponents();
    EnsureAimInitialized(); // Never replace an explicit target or input received before BeginPlay.
}

void UAircraftAssistanceComponent::EndPlay(const EEndPlayReason::Type Reason)
{
    ReleaseControls();
    if (CachedFlightComponent.IsValid()) CachedFlightComponent->RemoveTickPrerequisiteComponent(this);
    Super::EndPlay(Reason);
}

void UAircraftAssistanceComponent::InitializeWithComponents(UAircraftComponent* Flight, USkeletalMeshComponent* Mesh)
{
    if (CachedFlightComponent.Get() != Flight || CachedMeshComponent.Get() != Mesh)
    {
        ReleaseControls();
        if (CachedFlightComponent.IsValid()) CachedFlightComponent->RemoveTickPrerequisiteComponent(this);
        ResetController();
    }
    CachedFlightComponent = Flight;
    CachedMeshComponent = Mesh;
    if (Flight) Flight->AddTickPrerequisiteComponent(this);
}

void UAircraftAssistanceComponent::ResolveComponents()
{
    AActor* Owner = GetOwner();
    UAircraftComponent* Flight = CachedFlightComponent.Get();
    if (!Flight && Owner) Flight = Owner->FindComponentByClass<UAircraftComponent>();
    USkeletalMeshComponent* Mesh = CachedMeshComponent.Get();
    if (!Mesh && Flight) Mesh = Flight->GetMesh();
    if (!Mesh && Owner) Mesh = Owner->FindComponentByClass<USkeletalMeshComponent>();
    InitializeWithComponents(Flight, Mesh);
    // Input collected by the controller must precede guidance and GT -> PT dispatch.
    if (const APawn* Pawn = Cast<APawn>(Owner))
        if (AController* Controller = Pawn->GetController()) AddTickPrerequisiteActor(Controller);
}

bool UAircraftAssistanceComponent::CanDriveControls() const
{
    const AActor* Owner = GetOwner();
    if (!Owner || Owner->GetLocalRole() == ROLE_SimulatedProxy) return false;
    const APawn* Pawn = Cast<APawn>(Owner);
    return !Pawn || Pawn->IsLocallyControlled() || (Pawn->HasAuthority() && !Pawn->GetController());
}

void UAircraftAssistanceComponent::EnsureAimInitialized()
{
    if (bWorldAimInitialized) return;
    const FVector Forward = CachedMeshComponent.IsValid() ? CachedMeshComponent->GetForwardVector() :
        (GetOwner() ? GetOwner()->GetActorForwardVector() : FVector::ForwardVector);
    const FRotator Rotation = DesiredAimDirectionWorld.IsNearlyZero() ? Forward.Rotation() : DesiredAimDirectionWorld.Rotation();
    WorldAimYaw = Rotation.Yaw;
    WorldAimPitch = Rotation.Pitch;
    DesiredAimDirectionWorld = Rotation.Vector();
    bWorldAimInitialized = true;
}

void UAircraftAssistanceComponent::SetAssistedInput(float X, float Y)
{
    ResolveComponents();
    EnsureAimInitialized();
    AssistedInputX = Axis(X);
    AssistedInputY = Axis(Y);
    // A released axis cannot coast and move an unattended marker.
    if (AssistedInputX == 0) SmoothedInputX = 0;
    if (AssistedInputY == 0) SmoothedInputY = 0;
    bHasVirtualTargetInput = true;
    bHasExplicitAimLocation = false;
}

void UAircraftAssistanceComponent::AddAssistedInput(float X, float Y)
{
    if (!FMath::IsFinite(X) || !FMath::IsFinite(Y)) return;
    ResolveComponents();
    EnsureAimInitialized();
    // Delta mode and held-rate mode are exclusive. A mouse event is consumed once.
    AssistedInputX = AssistedInputY = SmoothedInputX = SmoothedInputY = 0;
    const float PitchSign = AssistanceSettings.bInvertAssistedPitch ? -1.0f : 1.0f;
    WorldAimYaw = FRotator::NormalizeAxis(double(WorldAimYaw) + double(X) * Positive(AssistanceSettings.VirtualTargetSensitivityX, 1));
    const float MaxPitch = FMath::Clamp(Positive(AssistanceSettings.VirtualTargetMaxPitchAngle, 85), 1.0f, 89.9f);
    if (Y != 0) WorldAimPitch = FMath::Clamp(double(WorldAimPitch) + double(Y) * Positive(AssistanceSettings.VirtualTargetSensitivityY, 1) * PitchSign, -double(MaxPitch), double(MaxPitch));
    DesiredAimDirectionWorld = FRotator(WorldAimPitch, WorldAimYaw, 0).Vector();
    bHasVirtualTargetInput = true;
    bHasExplicitAimLocation = false;
    PublishTarget(CachedMeshComponent.IsValid() ? CachedMeshComponent->GetComponentLocation() : (GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector));
}

void UAircraftAssistanceComponent::ResetAssistedTarget()
{
    ResolveComponents();
    DesiredAimDirectionWorld = FVector::ZeroVector;
    bWorldAimInitialized = false;
    EnsureAimInitialized();
    AssistedInputX = AssistedInputY = SmoothedInputX = SmoothedInputY = 0;
    bHasVirtualTargetInput = true;
    bHasExplicitAimLocation = false;
    ResetController();
    PublishTarget(CachedMeshComponent.IsValid() ? CachedMeshComponent->GetComponentLocation() : (GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector));
}

void UAircraftAssistanceComponent::SetAimDirection(FVector Direction)
{
    if (Direction.ContainsNaN() || !Direction.Normalize()) return;
    DesiredAimDirectionWorld = Direction;
    const FRotator R = Direction.Rotation();
    WorldAimYaw = R.Yaw;
    WorldAimPitch = R.Pitch;
    bWorldAimInitialized = true;
    bHasExplicitAimLocation = bHasVirtualTargetInput = false;
    ResolveComponents();
    PublishTarget(CachedMeshComponent.IsValid() ? CachedMeshComponent->GetComponentLocation() :
        (GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector));
    AssistedInputX = AssistedInputY = SmoothedInputX = SmoothedInputY = 0;
}

void UAircraftAssistanceComponent::SetAimLocation(FVector Location)
{
    if (Location.ContainsNaN()) return;
    ResolveComponents();
    EnsureAimInitialized();
    DesiredAimLocationWorld = Location;
    bHasExplicitAimLocation = true;
    bHasVirtualTargetInput = false;
    AssistedInputX = AssistedInputY = SmoothedInputX = SmoothedInputY = 0;
    PublishTarget(CachedMeshComponent.IsValid() ? CachedMeshComponent->GetComponentLocation() :
        (GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector));
}

void UAircraftAssistanceComponent::ClearAimLocation()
{
    // Continue along the last resolved ray; do not resurrect an old direction.
    if (bHasExplicitAimLocation) DesiredAimDirectionWorld = VirtualTargetDirectionWorld;
    bHasExplicitAimLocation = false;
}

void UAircraftAssistanceComponent::PublishTarget(const FVector& Position)
{
    if (bHasExplicitAimLocation)
    {
        const FVector Delta = DesiredAimLocationWorld - Position;
        // At the target itself direction is undefined. Retain the last ray.
        if (!Delta.IsNearlyZero()) DesiredAimDirectionWorld = Delta.GetSafeNormal();
        VirtualTargetLocationWorld = DesiredAimLocationWorld;
    }
    else
    {
        DesiredAimDirectionWorld = FRotator(WorldAimPitch, WorldAimYaw, 0).Vector();
        VirtualTargetLocationWorld = Position + DesiredAimDirectionWorld * Positive(AssistanceSettings.VirtualTargetRange, 50000);
    }
    VirtualTargetDirectionWorld = DesiredAimDirectionWorld.GetSafeNormal(UE_SMALL_NUMBER, FVector::ForwardVector);
    const FRotator R = VirtualTargetDirectionWorld.Rotation();
    WorldAimYaw = R.Yaw;
    WorldAimPitch = R.Pitch;
}

void UAircraftAssistanceComponent::ResetController()
{
    RollIntegrator = PitchIntegrator = YawIntegrator = 0;
    RollBlendTimer = PitchBlendTimer = YawBlendTimer = 0;
    LastManualRoll = LastManualPitch = LastManualYaw = 0;
    bHavePreviousRotation = false;
}

void UAircraftAssistanceComponent::ReleaseControls()
{
    if (bWasDrivingControls && CachedFlightComponent.IsValid() && CanDriveControls())
    {
        CachedFlightComponent->SetRollInput(ManualRoll);
        CachedFlightComponent->SetPitchInput(ManualPitch);
        CachedFlightComponent->SetYawInput(ManualYaw);
        if (bOwnedGroundSteering) CachedFlightComponent->SetSteeringInput(ManualYaw);
    }
    if (bWasDrivingControls) ManualRoll = ManualPitch = ManualYaw = 0;
    bWasDrivingControls = bOwnedGroundSteering = false;
    AssistanceTelemetry = {};
    AssistedInputX = AssistedInputY = SmoothedInputX = SmoothedInputY = 0;
    ResetController();
}

void UAircraftAssistanceComponent::Deactivate()
{
    ReleaseControls();
    Super::Deactivate();
}

void UAircraftAssistanceComponent::OnUnregister()
{
    ReleaseControls();
    if (CachedFlightComponent.IsValid()) CachedFlightComponent->RemoveTickPrerequisiteComponent(this);
    Super::OnUnregister();
}

void UAircraftAssistanceComponent::SetAssistanceEnabled(bool bEnabled)
{
    const bool bReactivating = bEnabled && !IsAssistanceEnabled();
    bEnableAssistance = bEnabled;
    if (!bEnabled) ReleaseControls();
    else
    {
        // While assistance was off, the pawn routed input directly to flight.
        // Reacquire that current held input rather than resurrecting an old key.
        if (bReactivating && CachedFlightComponent.IsValid())
        {
            const auto& Current = CachedFlightComponent->GetFlightInput();
            ManualRoll = Axis(Current.Roll);
            ManualPitch = Axis(Current.Pitch);
            ManualYaw = Axis(Current.Yaw);
        }
        if (!IsActive()) Activate(true);
    }
}

void UAircraftAssistanceComponent::SetManualRollInput(float Value) { ManualRoll = Axis(Value); }
void UAircraftAssistanceComponent::SetManualPitchInput(float Value) { ManualPitch = Axis(Value); }
void UAircraftAssistanceComponent::SetManualYawInput(float Value) { ManualYaw = Axis(Value); }

void UAircraftAssistanceComponent::TickComponent(float Dt, ELevelTick Type, FActorComponentTickFunction* Tick)
{
    Super::TickComponent(Dt, Type, Tick);
    if (!IsAssistanceEnabled() || !CanDriveControls()) { ReleaseControls(); return; }
    if (!FMath::IsFinite(Dt) || Dt <= 0) return;
    UpdateAssistance(Dt);
}

float UAircraftAssistanceComponent::CalculateGainScale(float Pressure) const
{
    if (!AssistanceSettings.bEnableGainScheduling || !FMath::IsFinite(Pressure) || Pressure <= 1) return 1;
    const float Speed = Positive(AssistanceSettings.ReferenceAirspeedMps, 100);
    return FMath::Clamp(FMath::Sqrt(0.5f * 1.225f * Speed * Speed / Pressure),
        FMath::Clamp(AssistanceSettings.MinGainScale, 0.01f, 1.0f), 1.5f);
}

void UAircraftAssistanceComponent::ApplyEnvelopeProtection(float& Pitch, const FAircraftAirDataOutput& AirData, const FAircraftAeroOutput& Aero)
{
    if (!AssistanceSettings.bEnableEnvelopeProtection || AirData.TrueAirspeedMps < 20 || AirData.DynamicPressurePa < 100) return;
    const float Margin = Positive(AssistanceSettings.CriticalAoAMarginDegrees, 2);
    float Stall = Positive(AssistanceSettings.FallbackStallAoADegrees, 16);
    if (CachedFlightComponent.IsValid() && CachedFlightComponent->FlightConfiguration)
    {
        const UFixedWingFlightConfig* Asset = CachedFlightComponent->FlightConfiguration;
        const auto& C = Asset->FlightConfiguration;
        Stall = Positive(C.Aerodynamics.StallAoA_Degrees, Positive(C.Aerodynamics.DynamicStallOnsetDegrees, Stall));
        // Built-in provider settings supersede the legacy controls authoring block.
        for (const auto& Entry : Asset->FlightConfiguration.ControlLaws)
            if (Entry.Name == CachedFlightComponent->GetActiveControlLaw())
                if (const auto* Law = Cast<UAircraftBuiltInControlLaw>(Entry.Resolve()))
                    if (Law->Settings.bEnableAlphaProtection)
                        Stall = FMath::Min(Stall, FMath::RadiansToDegrees(Law->Settings.AlphaMaximumRadians));
    }
    const float Before = Pitch;
    const float Alpha = Aero.AoADegrees;
    const float AlphaTowardLimit = Pitch >= 0 ? Alpha : -Alpha;
    AssistanceTelemetry.AoALimitFactor = FMath::Clamp((Stall - AlphaTowardLimit) / Margin, 0.0f, 1.0f);
    const float G = Pitch >= 0 ? Aero.GForceAxial : -Aero.GForceAxial;
    const float Limit = Pitch >= 0 ? Positive(AssistanceSettings.MaxPositiveG, 9) : Positive(AssistanceSettings.MaxNegativeG, 3);
    AssistanceTelemetry.GLimitFactor = FMath::Clamp(Limit - G, 0.0f, 1.0f);
    Pitch *= FMath::Min(AssistanceTelemetry.AoALimitFactor, AssistanceTelemetry.GLimitFactor);
    // Reconcile memory with the authority actually allowed by protection.
    if (Before * PitchIntegrator > 0) PitchIntegrator *= Before != 0 ? FMath::Abs(Pitch / Before) : 1;
}

void UAircraftAssistanceComponent::UpdateAssistance(float Dt)
{
    using namespace AircraftAssistanceMath;
    ResolveComponents();
    if (!CachedFlightComponent.IsValid()) { ReleaseControls(); return; }
    EnsureAimInitialized();
    UAircraftComponent* Flight = CachedFlightComponent.Get();
    USkeletalMeshComponent* Mesh = CachedMeshComponent.Get();
    const FVector Position = Mesh ? Mesh->GetComponentLocation() : GetOwner()->GetActorLocation();
    const FQuat Q = Mesh ? Mesh->GetComponentQuat() : GetOwner()->GetActorQuat();
    if (Position.ContainsNaN() || Q.ContainsNaN()) { ReleaseControls(); return; }
    const auto& S = AssistanceSettings;
    const auto& AirData = Flight->GetAirDataOutput();
    const auto& Aero = Flight->GetAeroOutput();

    if (bHasVirtualTargetInput)
    {
        // Analytic integral of a first-order rate response: same angular travel at
        // 30/60/144 Hz. Stopping a released axis is immediate by contract.
        const auto Travel = [Dt, &S](float Input, float& Smoothed)
        {
            if (Input == 0) { Smoothed = 0; return 0.0f; }
            const float Tau = FMath::Max(0.0f, S.AssistedInputResponseSeconds);
            if (Tau == 0) { Smoothed = Input; return Input * Dt; }
            const float Decay = FMath::Exp(-Dt / Tau);
            const float Integrated = Input * Dt + (Smoothed - Input) * Tau * (1 - Decay);
            Smoothed = Input + (Smoothed - Input) * Decay;
            return Integrated;
        };
        const float Speed = Positive(S.VirtualTargetSlewRateDegPerSec, 90);
        WorldAimYaw = FRotator::NormalizeAxis(WorldAimYaw + Travel(AssistedInputX, SmoothedInputX) * Speed * Positive(S.VirtualTargetSensitivityX, 1));
        const float MaxPitch = FMath::Clamp(Positive(S.VirtualTargetMaxPitchAngle, 85), 1.0f, 89.9f);
        const float PitchTravel = Travel(AssistedInputY, SmoothedInputY);
        if (PitchTravel != 0) WorldAimPitch = FMath::Clamp(WorldAimPitch + PitchTravel * Speed * Positive(S.VirtualTargetSensitivityY, 1) *
            (S.bInvertAssistedPitch ? -1.0f : 1.0f), -MaxPitch, MaxPitch);
    }
    PublishTarget(Position);
    AssistanceTelemetry = {};
    auto& T = AssistanceTelemetry;
    T.VirtualTargetLocationWorld = VirtualTargetLocationWorld;
    T.VirtualTargetDirectionWorld = VirtualTargetDirectionWorld;
    T.WorldAimYaw = WorldAimYaw;
    T.WorldAimPitch = WorldAimPitch;
    T.AssistedInputX = AssistedInputX;
    T.AssistedInputY = AssistedInputY;
    T.bDrivingControls = bWasDrivingControls = true;

    FVector Rates = FVector::ZeroVector;
    if (Mesh && Mesh->IsSimulatingPhysics())
    {
        const FVector Omega = Q.UnrotateVector(Mesh->GetPhysicsAngularVelocityInRadians());
        // Chaos axial vector -> FRD: BOTH X and Y change sign. Right roll is -UE X.
        Rates = FVector(-Omega.X, -Omega.Y, Omega.Z) * (180.0 / UE_PI);
    }
    else if (bHavePreviousRotation)
    {
        FQuat Delta = PreviousAircraftRotation.Inverse() * Q;
        if (Delta.W < 0) Delta = Delta * -1.0;
        FVector AxisVector; double Angle;
        Delta.ToAxisAndAngle(AxisVector, Angle);
        Rates = FVector(-AxisVector.X, -AxisVector.Y, AxisVector.Z) * (FMath::RadiansToDegrees(Angle) / Dt);
    }
    PreviousAircraftRotation = Q;
    bHavePreviousRotation = true;
    if (Rates.ContainsNaN()) { ReleaseControls(); return; }
    T.MeasuredBodyRatesDegPerSec = Rates;

    const FPointingError VisibleError = PointingError(Q, VirtualTargetDirectionWorld);
    T.OffBoresightAngleDegrees = VisibleError.Angle;
    T.ElevationErrorDegrees = VisibleError.Pitch;
    T.AzimuthErrorDegrees = VisibleError.Yaw;
    // An unreachable authored attitude limit constrains guidance, never the user's marker.
    FRotator GuidanceRotation = VirtualTargetDirectionWorld.Rotation();
    const float PitchLimit = FMath::Clamp(Positive(S.MaxPitchDegrees, 89), 1.0f, 90.0f);
    GuidanceRotation.Pitch = FMath::Clamp(float(GuidanceRotation.Pitch), -PitchLimit, PitchLimit);
    const FPointingError Error = PointingError(Q, GuidanceRotation.Vector());

    const FVector Forward = Q.GetForwardVector();
    FVector HorizonRight = FVector::CrossProduct(FVector::UpVector, Forward).GetSafeNormal();
    if (HorizonRight.IsNearlyZero()) HorizonRight = FRotator(0, WorldAimYaw, 0).RotateVector(FVector::RightVector);
    const FVector HorizonUp = FVector::CrossProduct(Forward, HorizonRight).GetSafeNormal();
    const float Bank = FMath::RadiansToDegrees(FMath::Atan2(FVector::DotProduct(Q.GetUpVector(), HorizonRight), FVector::DotProduct(Q.GetUpVector(), HorizonUp)));
    const FVector Heading = FVector(Forward.X, Forward.Y, 0).GetSafeNormal();
    const FVector TargetHeading = FVector(VirtualTargetDirectionWorld.X, VirtualTargetDirectionWorld.Y, 0).GetSafeNormal();
    const float HeadingError = Heading.IsNearlyZero() || TargetHeading.IsNearlyZero() ? 0.0f : FMath::RadiansToDegrees(FMath::Atan2(
        FVector::DotProduct(TargetHeading, HorizonRight), FVector::DotProduct(TargetHeading, Heading)));
    const float TurnWeight = SmoothWeight(FMath::Abs(HeadingError) / Positive(S.MicroAimAzimuthThresholdDegrees, 2));
    T.bGroundModeActive = Aero.bHasGroundContact;
    const bool bGround = Aero.bHasGroundContact && S.bSuppressBankOnGround;
    const float TargetBank = !bGround && S.bEnableBankToTurn && S.bEnableRollControl ?
        FMath::Clamp(HeadingError * S.BankLeadGain, -S.MaxBankDegrees, S.MaxBankDegrees) * TurnWeight : 0;
    T.TargetRollDegrees = TargetBank;
    const float Precision = Positive(S.AimDeadbandDegrees, 0.25f);
    const float PrecisionWeight = SmoothWeight(Error.Angle / Precision);
    const FVector MaxRates(Positive(S.MaximumBodyRatesDegPerSec.X, 90), Positive(S.MaximumBodyRatesDegPerSec.Y, 45), Positive(S.MaximumBodyRatesDegPerSec.Z, 20));
    FVector Desired;
    Desired.X = DesiredRate(FMath::FindDeltaAngleDegrees(Bank, TargetBank), S.BankResponseSeconds, MaxRates.X, S.bEnableDecelerationCurve, S.AngularDecelerationMaxDegPerSec2);
    Desired.Y = DesiredRate(Error.Pitch * PrecisionWeight, S.PitchResponseSeconds, MaxRates.Y, S.bEnableDecelerationCurve, S.AngularDecelerationMaxDegPerSec2);
    Desired.Z = DesiredRate(Error.Yaw * PrecisionWeight, S.PitchResponseSeconds, MaxRates.Z, S.bEnableDecelerationCurve, S.AngularDecelerationMaxDegPerSec2);
    if (!bGround && S.bEnableTurnCoordination && S.bEnableBankToTurn && AirData.TrueAirspeedMps >= 20)
    {
        // Body yaw of a coordinated turn. Heading rate itself is g*tan(bank)/V.
        const float Coordinated = FMath::RadiansToDegrees(9.80665f / AirData.TrueAirspeedMps * FMath::Sin(FMath::DegreesToRadians(Bank)));
        Desired.Z = FMath::Lerp(float(Desired.Z), Coordinated, TurnWeight * FMath::Clamp(S.YawRateCoordinationGain, 0.0f, 1.0f));
    }
    T.DesiredBodyRatesDegPerSec = Desired;
    T.DynamicPressureGainScale = CalculateGainScale(AirData.DynamicPressurePa);
    const float Threshold = FMath::Clamp(S.ManualOverrideThreshold, 0.0f, 1.0f);
    const bool bRollManual = !S.bEnableRollControl || FMath::Abs(ManualRoll) > Threshold;
    const bool bPitchManual = !S.bEnablePitchControl || FMath::Abs(ManualPitch) > Threshold;
    const bool bYawManual = !S.bEnableYawControl || FMath::Abs(ManualYaw) > Threshold;
    if (bGround || bRollManual) RollIntegrator = 0;
    if (bGround || bPitchManual) PitchIntegrator = 0;
    if (bGround || bYawManual) YawIntegrator = 0;
    const float IntegralLimit = FMath::Clamp(S.IntegralAuthorityLimit, 0.0f, 1.0f);
    const auto Control = [&](int I, bool bManual, float& Integral)
    {
        return RateControl(Desired[I], Rates[I], MaxRates[I], S.RateProportionalGains[I], S.RateIntegralGains[I],
            T.DynamicPressureGainScale, Dt, IntegralLimit, !bGround && !bManual, Integral);
    };
    float Roll = bGround ? 0 : Control(0, bRollManual, RollIntegrator);
    float Pitch = Control(1, bPitchManual, PitchIntegrator);
    float Yaw = Control(2, bYawManual, YawIntegrator);
    if (!bGround && S.bEnableTurnCoordination && AirData.TrueAirspeedMps >= 20 && FMath::IsFinite(Aero.SideslipDegrees))
        Yaw = Axis(Yaw + Aero.SideslipDegrees * S.SideslipDampingGain * T.DynamicPressureGainScale);
    ApplyEnvelopeProtection(Pitch, AirData, Aero);
    const float Blend = FMath::Max(0.0f, S.ManualOverrideBlendTimeSeconds);
    T.CommandedRoll = ManualHandoff(Roll, ManualRoll, S.bEnableRollControl, Threshold, Blend, Dt, RollBlendTimer, LastManualRoll, T.bRollOverridden);
    T.CommandedPitch = ManualHandoff(Pitch, ManualPitch, S.bEnablePitchControl, Threshold, Blend, Dt, PitchBlendTimer, LastManualPitch, T.bPitchOverridden);
    T.CommandedYaw = ManualHandoff(Yaw, ManualYaw, S.bEnableYawControl, Threshold, Blend, Dt, YawBlendTimer, LastManualYaw, T.bYawOverridden);
    if (bGround)
    {
        const float Steering = Axis(HeadingError * S.GroundSteeringGain / 20.0f);
        T.CommandedSteering = bYawManual ? ManualYaw : Steering;
        Flight->SetSteeringInput(T.CommandedSteering);
        bOwnedGroundSteering = true;
    }
    else if (bOwnedGroundSteering)
    {
        Flight->SetSteeringInput(0);
        bOwnedGroundSteering = false;
    }
    Flight->SetRollInput(T.CommandedRoll);
    Flight->SetPitchInput(T.CommandedPitch);
    Flight->SetYawInput(T.CommandedYaw);
#if !UE_BUILD_SHIPPING
    if (S.bDrawDebugVirtualTarget && GetWorld())
    {
        DrawDebugSphere(GetWorld(), VirtualTargetLocationWorld, 100, 16, FColor::Emerald, false, -1, 0, 2);
        DrawDebugLine(GetWorld(), Position, VirtualTargetLocationWorld, FColor::Cyan, false, -1, 0, 1.5f);
    }
#endif
}
