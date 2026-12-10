// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Common/AircraftFlightEnums.h"
#include "AircraftTrimTypes.generated.h"

UENUM(BlueprintType)
enum class EAircraftTrimAxis : uint8 { Roll, Pitch, Rudder };
UENUM(BlueprintType)
enum class EAircraftTrimOperation : uint8 { Position, Rate, Adjust, Step, Reset };
UENUM(BlueprintType)
enum class EAircraftTrimMode : uint8 { Position, Rate };

/** Last pilot operation, not an achieved surface angle. Positive: right roll / nose up / nose right. */
USTRUCT(BlueprintType)
struct FAircraftTrimAxisInput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Trim") EAircraftTrimOperation Operation=EAircraftTrimOperation::Rate;
    UPROPERTY(BlueprintReadOnly, Category="Trim") float Value=0;
    UPROPERTY(BlueprintReadOnly, Category="Trim") int64 Sequence=0;
};
USTRUCT(BlueprintType)
struct FAircraftTrimInput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Trim") FAircraftTrimAxisInput Pitch;
    UPROPERTY(BlueprintReadOnly, Category="Trim") FAircraftTrimAxisInput Roll;
    UPROPERTY(BlueprintReadOnly, Category="Trim") FAircraftTrimAxisInput Rudder;
    FAircraftTrimAxisInput& Axis(int32 I) { return I==0?Roll:(I==1?Pitch:Rudder); }
    const FAircraftTrimAxisInput& Axis(int32 I) const { return I==0?Roll:(I==1?Pitch:Rudder); }
    bool IsDefault() const
    {
        for(int32 I=0;I<3;++I)
        {
            const auto& A=Axis(I);
            if(A.Operation!=EAircraftTrimOperation::Rate || A.Value!=0.f || A.Sequence!=0) return false;
        }
        return true;
    }
    void Serialize(FArchive& Ar) { for(int32 I=0;I<3;++I){auto& A=Axis(I);Ar<<A.Operation<<A.Value<<A.Sequence;} }
};

/** Host-owned normalized pilot trim travel. Hidden endpoints are legacy migration data. */
USTRUCT(BlueprintType)
struct FAircraftTrimAxisSettings
{
    GENERATED_BODY()
    /** Enables normalized pilot trim travel, independent of the selected provider. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim") bool bEnabled=false;
    /** Serialized legacy migration input only; never copied into physics data. */
    UPROPERTY() int32 EnabledLaws=0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim", meta=(DisplayName="Initial Position",ToolTip="Initial normalized pilot trim position, between minus one and plus one.")) float InitialPosition=0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim", meta=(DisplayName="Positive Travel Rate (1/s)",ToolTip="Maximum positive normalized trim travel per solver second.")) float PositiveRatePerSecond=0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim", meta=(DisplayName="Negative Travel Rate (1/s)",ToolTip="Maximum negative normalized trim travel per solver second, authored as a positive magnitude.")) float NegativeRatePerSecond=0;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim", meta=(DisplayName="Click Step",ToolTip="Normalized trim target increment per button click, greater than zero for enabled axes.")) float ClickStep=0;
    /** Direct and physical-FBW ground equivalent surface offsets, radians. */
    UPROPERTY() float SurfaceMinimumRadians=0;
    UPROPERTY() float SurfaceMaximumRadians=0;
    /** CStar: roll rad/s, pitch C* units, rudder signed nose-right sideslip correction in radians.
     * CStarU uses roll/rudder here; pitch uses CAS endpoints below. */
    UPROPERTY() float ReferenceMinimum=0;
    UPROPERTY() float ReferenceMaximum=0;
    UPROPERTY() float ArcadeMinimumRateRadiansPerSecond=0;
    UPROPERTY() float ArcadeMaximumRateRadiansPerSecond=0;
};
USTRUCT(BlueprintType)
struct FAircraftPilotTrimSettings
{
    GENERATED_BODY()
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim", meta=(DisplayName="Pitch Trim",ToolTip="Normalized pilot pitch trim travel; each native provider owns its interpretation.")) FAircraftTrimAxisSettings Pitch;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim", meta=(DisplayName="Roll Trim",ToolTip="Normalized pilot roll trim travel; each native provider owns its interpretation.")) FAircraftTrimAxisSettings Roll;
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Trim", meta=(DisplayName="Rudder Trim",ToolTip="Normalized pilot rudder trim travel; each native provider owns its interpretation.")) FAircraftTrimAxisSettings Rudder;
    /** Positive pitch trim selects the minimum; negative selects the maximum. Baseline is TrimCalibratedAirspeedMps. */
    UPROPERTY() float MinimumCASMps=0;
    UPROPERTY() float MaximumCASMps=0;
    const FAircraftTrimAxisSettings& Axis(int32 I) const { return I==0?Roll:(I==1?Pitch:Rudder); }
    FAircraftTrimAxisSettings& Axis(int32 I) { return I==0?Roll:(I==1?Pitch:Rudder); }
};
namespace AircraftTrimStatus
{
    inline constexpr int32 Disabled=1, Endpoint=2, Moving=4, ProtectionLimited=8, TransportRejected=16, AutoTransferLimited=32;
}
USTRUCT(BlueprintType)
struct FAircraftTrimAxisOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Trim") float Target=0;
    UPROPERTY(BlueprintReadOnly, Category="Trim") float Position=0;
    UPROPERTY(BlueprintReadOnly, Category="Trim") float RateInput=0;
    UPROPERTY(BlueprintReadOnly, Category="Trim") EAircraftTrimMode Mode=EAircraftTrimMode::Position;
    UPROPERTY(BlueprintReadOnly, Category="Trim") int64 AcknowledgedSequence=0;
    UPROPERTY(BlueprintReadOnly, Category="Trim") int32 Status=0;
};
USTRUCT(BlueprintType)
struct FAircraftTrimOutput
{
    GENERATED_BODY()
    UPROPERTY(BlueprintReadOnly, Category="Trim") FAircraftTrimAxisOutput Pitch;
    UPROPERTY(BlueprintReadOnly, Category="Trim") FAircraftTrimAxisOutput Roll;
    UPROPERTY(BlueprintReadOnly, Category="Trim") FAircraftTrimAxisOutput Rudder;
    UPROPERTY(BlueprintReadOnly, Category="Trim") FVector AppliedSurfaceRadians=FVector::ZeroVector;
    /** Roll rate, C* offset (CStar only), signed sideslip-reference correction. */
    UPROPERTY(BlueprintReadOnly, Category="Trim") FVector ReferenceOffsets=FVector::ZeroVector;
    UPROPERTY(BlueprintReadOnly, Category="Trim") float TrimCASMps=0;
    UPROPERTY(BlueprintReadOnly, Category="Trim") float AutoPitchRadians=0;
    UPROPERTY(BlueprintReadOnly, Category="Trim") int32 RejectedOperations=0;
    FAircraftTrimAxisOutput& Axis(int32 I) { return I==0?Roll:(I==1?Pitch:Rudder); }
    const FAircraftTrimAxisOutput& Axis(int32 I) const { return I==0?Roll:(I==1?Pitch:Rudder); }
    bool IsDefault() const
    {
        for(int32 I=0;I<3;++I)
        {
            const auto& A=Axis(I);
            if(A.Target!=0.f || A.Position!=0.f || A.RateInput!=0.f ||
                A.Mode!=EAircraftTrimMode::Position || A.AcknowledgedSequence!=0 || A.Status!=0) return false;
        }
        return AppliedSurfaceRadians.IsZero() && ReferenceOffsets.IsZero() &&
            TrimCASMps==0.f && AutoPitchRadians==0.f && RejectedOperations==0;
    }
    void Serialize(FArchive& Ar)
    {
        for(int32 I=0;I<3;++I){auto& A=Axis(I);Ar<<A.Target<<A.Position<<A.RateInput<<A.Mode<<A.AcknowledgedSequence<<A.Status;}
        Ar<<AppliedSurfaceRadians<<ReferenceOffsets<<TrimCASMps<<AutoPitchRadians<<RejectedOperations;
    }
};
