// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "Addons/AircraftAssistanceTypes.h"
#include "Common/AircraftDataTypes.h"
#include "AircraftAssistanceComponent.generated.h"

class UAircraftComponent;
class USkeletalMeshComponent;
class USceneComponent;

/**
 * Optional world-direction mouse-aim instructor; commands ordinary pilot inputs on GT.
 * Converts 3D camera aim vectors into coordinated real-time aileron, elevator, and rudder deflections
 * using separate horizon guidance, body-rate feedback, turn coordination and envelope protection.
 */
UCLASS(ClassGroup = (Aircraft), meta = (BlueprintSpawnableComponent))
class AIRCRAFTFLIGHTRUNTIME_API UAircraftAssistanceComponent : public UActorComponent
{
    GENERATED_BODY()

public:
    UAircraftAssistanceComponent();

    /** Master enable toggle for flight assistance. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Assistance", meta = (DisplayName = "Enable Flight Assistance"))
    bool bEnableAssistance = true;

    /** Configuration settings for maneuver limits, response timing, precision, and envelope protection. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Aircraft Assistance", meta = (DisplayName = "Assistance Settings"))
    FAircraftAssistanceSettings AssistanceSettings;

    /** Real-time diagnostic telemetry published each tick for HUD and debugging. */
    UPROPERTY(VisibleInstanceOnly, BlueprintReadOnly, Category = "Aircraft Assistance", meta = (DisplayName = "Assistance Telemetry"))
    FAircraftAssistanceTelemetry AssistanceTelemetry;

    /** Sets continuous assisted input X (horizontal [-1, 1], right = +) and Y (vertical [-1, 1], up = +). Displaces virtual target point. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|VirtualTarget")
    void SetAssistedInput(float InputX, float InputY);

    /** Adds delta movement to the virtual target point (e.g. Enhanced Input mouse delta, in degrees before sensitivity). Never multiply by DeltaTime. Selects delta mode and clears held input. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|VirtualTarget")
    void AddAssistedInput(float DeltaX, float DeltaY);

    /** Resets the virtual target point back to the forward boresight. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|VirtualTarget")
    void ResetAssistedTarget();

    /** Returns current 3D world space position of the virtual target point being chased (ideal for HUD reticle rendering). */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|VirtualTarget")
    FVector GetVirtualTargetLocation() const { return VirtualTargetLocationWorld; }

    /** Returns current unit direction vector in world space from aircraft to the virtual target. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|VirtualTarget")
    FVector GetVirtualTargetDirection() const { return VirtualTargetDirectionWorld; }

    /** Returns the current horizontal assisted input [-1, 1]. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|VirtualTarget")
    float GetAssistedInputX() const { return AssistedInputX; }

    /** Returns the current vertical assisted input [-1, 1]. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|VirtualTarget")
    float GetAssistedInputY() const { return AssistedInputY; }

    /** Returns the current persistent world heading in degrees [-180, 180] of the virtual target. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|VirtualTarget")
    float GetWorldAimYaw() const { return WorldAimYaw; }

    /** Returns the current persistent world pitch in degrees of the virtual target. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|VirtualTarget")
    float GetWorldAimPitch() const { return WorldAimPitch; }

    /** Sets the 3D target look direction in world space (e.g. from mouse ray or camera forward vector). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Targeting")
    void SetAimDirection(FVector WorldDirection);

    /** Returns the desired aim direction if set. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Targeting")
    FVector GetAimDirection() const { return DesiredAimDirectionWorld; }

    /** Sets a 3D world location target to steer toward. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Targeting")
    void SetAimLocation(FVector WorldLocation);

    /** Returns the explicit aim location if set. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Targeting")
    FVector GetAimLocation() const { return DesiredAimLocationWorld; }

    /** Clears any explicit target location and reverts to direction / assisted aim. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Targeting")
    void ClearAimLocation();

    /** Deprecated: Scene component targeting is removed in favor of Virtual Target Point (SetAssistedInput). Kept for Blueprint backward compatibility. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Targeting", meta = (DeprecatedFunction, DeprecationMessage = "SceneComponent aim tracking is removed in favor of Virtual Target Point (SetAssistedInput) or SetAimDirection."))
    void SetAimSourceComponent(USceneComponent* InComponent) {}

    /** Deprecated: Scene component targeting is removed. Kept for Blueprint backward compatibility. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Targeting", meta = (DeprecatedFunction, DeprecationMessage = "SceneComponent aim tracking is removed in favor of Virtual Target Point or GetAimDirection."))
    USceneComponent* GetAimSourceComponent() const { return nullptr; }

    /** Enables or disables the flight assistance helper at runtime. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance")
    void SetAssistanceEnabled(bool bEnabled);

    /** Returns true if flight assistance is currently enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance")
    bool IsAssistanceEnabled() const { return bEnableAssistance && IsActive(); }

    /** Returns the latest diagnostic telemetry. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance")
    const FAircraftAssistanceTelemetry& GetAssistanceTelemetry() const { return AssistanceTelemetry; }

    /** Informs assistance of manual roll input (e.g. A/D keys). Non-zero overrides roll axis; 0 re-engages assistance smoothly. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Override")
    void SetManualRollInput(float Roll);

    /** Informs assistance of manual pitch input (e.g. W/S keys). Non-zero overrides pitch axis; 0 re-engages assistance smoothly. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Override")
    void SetManualPitchInput(float Pitch);

    /** Informs assistance of manual yaw input (e.g. Q/E keys). Non-zero overrides yaw axis; 0 re-engages assistance smoothly. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Override")
    void SetManualYawInput(float Yaw);

    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Override")
    float GetManualRollInput() const { return ManualRoll; }

    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Override")
    float GetManualPitchInput() const { return ManualPitch; }

    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Override")
    float GetManualYawInput() const { return ManualYaw; }

    /** Enables or disables assistance control over the pitch axis (elevator). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Axes")
    void SetPitchControlEnabled(bool bEnabled) { AssistanceSettings.bEnablePitchControl = bEnabled; }

    /** Returns true if pitch assistance is enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Axes")
    bool IsPitchControlEnabled() const { return AssistanceSettings.bEnablePitchControl; }

    /** Enables or disables assistance control over the roll axis (ailerons). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Axes")
    void SetRollControlEnabled(bool bEnabled) { AssistanceSettings.bEnableRollControl = bEnabled; }

    /** Returns true if roll assistance is enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Axes")
    bool IsRollControlEnabled() const { return AssistanceSettings.bEnableRollControl; }

    /** Enables or disables assistance control over the yaw axis (rudder). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance|Axes")
    void SetYawControlEnabled(bool bEnabled) { AssistanceSettings.bEnableYawControl = bEnabled; }

    /** Returns true if yaw assistance is enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft Assistance|Axes")
    bool IsYawControlEnabled() const { return AssistanceSettings.bEnableYawControl; }

    /** Explicitly binds the flight movement component if not attached to the same owner. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft Assistance")
    void InitializeWithComponents(UAircraftComponent* InFlightComponent, USkeletalMeshComponent* InMeshComponent);

    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
    virtual void Deactivate() override;

protected:
    virtual void BeginPlay() override;
    virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
    virtual void OnUnregister() override;

private:
    void UpdateAssistance(float DeltaTime);
    void ResolveComponents();
    void EnsureAimInitialized();
    void PublishTarget(const FVector& AircraftPosition);
    void ResetController();
    void ReleaseControls();
    bool CanDriveControls() const;
    float CalculateGainScale(float DynamicPressure) const;
    void ApplyEnvelopeProtection(float& PitchDemand, const FFlightAeroOutput& Aero);

    UPROPERTY(Transient)
    TWeakObjectPtr<UAircraftComponent> CachedFlightComponent = nullptr;

    UPROPERTY(Transient)
    TWeakObjectPtr<USkeletalMeshComponent> CachedMeshComponent = nullptr;

    FVector DesiredAimDirectionWorld = FVector::ZeroVector;
    FVector DesiredAimLocationWorld = FVector::ZeroVector;
    bool bHasExplicitAimLocation = false;

    // Persistent World Aim State
    float WorldAimYaw = 0.0f;
    float WorldAimPitch = 0.0f;
    bool bWorldAimInitialized = false;
    bool bHasVirtualTargetInput = false;

    float AssistedInputX = 0.0f;
    float AssistedInputY = 0.0f;

    FVector VirtualTargetLocationWorld = FVector::ZeroVector;
    FVector VirtualTargetDirectionWorld = FVector::ForwardVector;

    // Manual override inputs
    float ManualRoll = 0.0f;
    float ManualPitch = 0.0f;
    float ManualYaw = 0.0f;

    // Bumpless transfer blend timers
    float RollBlendTimer = 0.0f;
    float PitchBlendTimer = 0.0f;
    float YawBlendTimer = 0.0f;
    float LastManualRoll = 0.0f;
    float LastManualPitch = 0.0f;
    float LastManualYaw = 0.0f;

    // Rate feedback, in normalized pilot-command units. No forces are applied here.
    float RollIntegrator = 0.0f;
    float PitchIntegrator = 0.0f;
    float YawIntegrator = 0.0f;
    float SmoothedInputX = 0.0f;
    float SmoothedInputY = 0.0f;
    FQuat PreviousAircraftRotation = FQuat::Identity;
    bool bHavePreviousRotation = false;
    bool bWasDrivingControls = false;
    bool bOwnedGroundSteering = false;
};
