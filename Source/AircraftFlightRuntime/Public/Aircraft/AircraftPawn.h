// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "Components/SkeletalMeshComponent.h"
#include "Aircraft/AircraftComponent.h"
#include "Addons/AircraftAssistanceComponent.h"
#include "AircraftPawn.generated.h"

UCLASS(config = Game, BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API AAircraftPawn : public APawn
{
    GENERATED_BODY()

private:

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft", meta = (AllowPrivateAccess = "true")) TObjectPtr<USkeletalMeshComponent> AircraftMesh;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft", meta = (AllowPrivateAccess = "true")) TObjectPtr<UAircraftComponent> FlightMovementComponent;
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Aircraft", meta = (AllowPrivateAccess = "true")) TObjectPtr<UAircraftAssistanceComponent> FlightAssistanceComponent;
protected:

    virtual void BeginPlay() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

public:

    AAircraftPawn();
    virtual void UnPossessed() override;
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") void SetTrimPosition(EAircraftTrimAxis Axis,float Position);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") void SetTrimRate(EAircraftTrimAxis Axis,float Rate);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") void StepTrim(EAircraftTrimAxis Axis,float Direction);
    UFUNCTION(BlueprintCallable, Category="Aircraft|Trim") void StopAllTrimInputs();

    UFUNCTION(BlueprintPure, Category = "Aircraft") USkeletalMeshComponent* GetMesh() const { return AircraftMesh; }
    UFUNCTION(BlueprintPure, Category = "Aircraft") UAircraftComponent* GetFlightComponent() const { return FlightMovementComponent; }
    UFUNCTION(BlueprintPure, Category = "Aircraft") UAircraftAssistanceComponent* GetFlightAssistanceComponent() const;

    /** Sets continuous assisted input X (horizontal [-1, 1], right = +) and Y (vertical [-1, 1], up = +). Displaces virtual target point. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void SetAssistedInput(float InputX, float InputY);

    /** Returns current 3D world space position of the virtual target point being chased. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Assistance")
    FVector GetVirtualTargetLocation() const;

    /** Returns current unit direction vector in world space from aircraft to the virtual target. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Assistance")
    FVector GetVirtualTargetDirection() const;

    /** Adds delta movement to the virtual target point (e.g. mouse look delta in Enhanced Input). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void AddAssistedInput(float DeltaX, float DeltaY);

    /** Resets the virtual target point back to the forward boresight. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void ResetAssistedTarget();

    /** Sets the 3D mouse aim / camera target look direction in world space. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void SetAimDirection(FVector WorldDirection);

    /** Sets a 3D target world position for the flight assistance to steer toward. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void SetAimLocation(FVector WorldLocation);

    /** Clears explicit target location, reverting to direction-based aim. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void ClearAimLocation();

    /** Deprecated: Scene component targeting is removed in favor of Virtual Target Point (SetAssistedInput). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance", meta = (DeprecatedFunction, DeprecationMessage = "SceneComponent aim tracking is removed in favor of SetAssistedInput or SetAimDirection."))
    void SetAimSourceComponent(USceneComponent* InComponent) {}

    /** Deprecated: Scene component targeting is removed. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Assistance", meta = (DeprecatedFunction, DeprecationMessage = "SceneComponent aim tracking is removed in favor of GetVirtualTargetLocation or GetVirtualTargetDirection."))
    USceneComponent* GetAimSourceComponent() const { return nullptr; }

    /** Enables or disables the Virtual Instructor / Mouse Aim helper at runtime. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void SetAssistanceEnabled(bool bEnabled);

    /** Returns true if flight assistance is currently enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Assistance")
    bool IsAssistanceEnabled() const;

    /** Enables or disables assistance control over pitch (elevator). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void SetPitchControlEnabled(bool bEnabled);

    /** Returns true if pitch assistance is enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Assistance")
    bool IsPitchControlEnabled() const;

    /** Enables or disables assistance control over roll (ailerons). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void SetRollControlEnabled(bool bEnabled);

    /** Returns true if roll assistance is enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Assistance")
    bool IsRollControlEnabled() const;

    /** Enables or disables assistance control over yaw (rudder). */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Assistance")
    void SetYawControlEnabled(bool bEnabled);

    /** Returns true if yaw assistance is enabled. */
    UFUNCTION(BlueprintPure, Category = "Aircraft|Assistance")
    bool IsYawControlEnabled() const;

    /** Sets pitch input [-1, 1]. Informs assistance for manual override if enabled, else dispatches directly. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Input")
    void SetPitchInput(float Pitch);

    /** Sets roll input [-1, 1]. Informs assistance for manual override if enabled, else dispatches directly. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Input")
    void SetRollInput(float Roll);

    /** Sets yaw input [-1, 1]. Informs assistance for manual override if enabled, else dispatches directly. */
    UFUNCTION(BlueprintCallable, Category = "Aircraft|Input")
    void SetYawInput(float Yaw);

    virtual void DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos) override;
};
