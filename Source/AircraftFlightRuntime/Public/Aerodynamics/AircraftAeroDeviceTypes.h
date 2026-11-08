// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftTableTypes.h"
#include "AircraftAeroDeviceTypes.generated.h"

/** Reusable drag device or lift spoiler. Coefficients refer to this device's explicit reference area/chord. */
USTRUCT(BlueprintType)
struct FAircraftAeroDeviceConfig
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Device", meta=(DisplayName="Device Id")) int32 DeviceId=0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Device", meta=(DisplayName="Enabled")) bool bEnabled=true;
    /** -1 is an independent body device. Other IDs bind availability and lift loss to an authored aero station. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Device", meta=(DisplayName="Station Id")) int32 StationId=-1;
    /** Coefficient reference point relative to the aircraft datum, in Unreal body axes/metres. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Device", meta=(Units="m", DisplayName="Position Datum M")) FVector PositionDatumM=FVector::ZeroVector;
    /** Local chord/right-span/up-lift axes. Positive intrinsic Cm acts nose up about local span. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Device", meta=(DisplayName="Orientation")) FQuat Orientation=FQuat::Identity;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Device", meta=(ClampMin="0.001", DisplayName="Reference Area (m2)")) float ReferenceAreaM2=1.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Device", meta=(ClampMin="0.001", Units="m", DisplayName="Reference Chord M")) float ReferenceChordM=1.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Actuation", meta=(ClampMin="0.001", Units="s", DisplayName="Extension Time")) float ExtensionTimeSeconds=2.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Actuation", meta=(ClampMin="0.001", Units="s", DisplayName="Retraction Time")) float RetractionTimeSeconds=2.f;
    /** Normalized target = airbrake gain * pilot airbrake + roll gain * held FCS virtual roll; bounded by mechanical stops. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Actuation", meta=(ClampMin="0.0", DisplayName="Airbrake Command Gain")) float AirbrakeCommandGain=1.f;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Actuation", meta=(DisplayName="Roll Command Gain")) float RollCommandGain=0.f;
    /** Incremental profile drag, excluding the owning station's induced drag. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aerodynamics", meta=(ClampMin="0.0", DisplayName="Full Deployment Drag Coefficient")) float DragCoefficient=0.f;
    /** Signed intrinsic local span-axis coefficient about PositionDatumM, separate from r cross F. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aerodynamics", meta=(DisplayName="Full Deployment Moment Coefficient")) float MomentCoefficient=0.f;
    /** Fraction of owning station lift removed at full deployment. Requires a station binding; does not reverse lift. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aerodynamics", meta=(ClampMin="0.0", ClampMax="1.0", DisplayName="Full Deployment Lift Loss Fraction")) float LiftLossFraction=0.f;
    /** Actual delta-CD map: X=deployment, Y=local alpha (deg/rad), Z=Mach. Empty uses DragCoefficient * achieved stroke. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aerodynamics", meta=(DisplayName="Drag Increment Table")) FAircraftRegularTable DragTable;
    /** Actual delta-Cm with the same axes. Every stowed row must be zero; no additional stroke multiplier is applied. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aerodynamics", meta=(DisplayName="Moment Increment Table")) FAircraftRegularTable MomentTable;
    /** Actual lift-loss fraction [0,1] with the same axes. Empty uses LiftLossFraction * achieved stroke. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Aerodynamics", meta=(DisplayName="Lift Loss Table")) FAircraftRegularTable LiftLossTable;
};
