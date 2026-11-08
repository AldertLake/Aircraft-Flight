// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"

#if WITH_DEV_AUTOMATION_TESTS
/** Development evidence only. World/SI vectors; no native pointers leave the solve. */
struct FAircraftGroundWheelBalance
{
    FVector MountWorldM=FVector::ZeroVector,ContactWorldM=FVector::ZeroVector,Normal=FVector::ZeroVector;
    FVector RelativeVelocityMps=FVector::ZeroVector;
    FVector SuspensionForceWorldN=FVector::ZeroVector,SuspensionMomentWorldNm=FVector::ZeroVector;
    FVector TireForceWorldN=FVector::ZeroVector,TireMomentWorldNm=FVector::ZeroVector;
    FVector TangentialImpulseNs=FVector::ZeroVector,TangentialAngularImpulseNms=FVector::ZeroVector;
    // Raw Chaos solver result channels are retained separately. Pushout has units kg*cm;
    // divide by solver Dt and multiply .01 for equivalent linear impulse Ns.
    FVector SpringPushOut=FVector::ZeroVector,HardStopPushOut=FVector::ZeroVector,HardStopImpulse=FVector::ZeroVector;
    double ReferenceLoadN=0,SpringReferenceN=0,SteeringTarget=0,SteeringActual=0,Pressure=0,GripN=0,MaterialFriction=0,RadiusM=0;
    FVector ReactionPointM=FVector::ZeroVector;
    double SuspensionProjection=0,AppliedNormalForceN=0;
    uint8 RequestedSuspensionMode=0,SuspensionFallbackReason=0;
    bool bNativeSpringPrepared=false,bNativeHardstopPrepared=false,bNativeSpringSolved=false;
    bool bDirectSpring=false,bDirectHardstop=false;
    bool bContact=false,bRecovery=false,bLost=false,bNativeSuspension=false,bNativeBrake=false,bFallback=false,bSolveFailed=false;
};
struct FAircraftHullBalance
{
    uint32 OtherParticle=0;
    FVector PointWorldM=FVector::ZeroVector,Normal=FVector::ZeroVector;
    FVector PushOutImpulseNs=FVector::ZeroVector,VelocityImpulseNs=FVector::ZeroVector;
    FVector AngularImpulseNms=FVector::ZeroVector;
    bool bProbe=false,bSupporting=false,bValid=false;
};
struct FAircraftGroundBalance
{
    static constexpr uint32 MaxHullPoints=64;
    FAircraftGroundWheelBalance Wheels[16];
    FAircraftHullBalance Hull[MaxHullPoints];
    FVector DirectForceWorldN=FVector::ZeroVector,DirectMomentWorldNm=FVector::ZeroVector;
    FVector HullNetImpulseNs=FVector::ZeroVector;
    FVector PreviousPostCOM=FVector::ZeroVector,PreviousPostV=FVector::ZeroVector,PreviousPostW=FVector::ZeroVector;
    FQuat PreviousPostQ=FQuat::Identity;
    uint64 PreviousStep=0;
    uint32 WheelCount=0,HullCount=0,HullOverflow=0,HullConstraints=0;
    bool bSprungEquilibriumValid=false,bPreviousValid=false;
};
struct FAircraftFlightBalanceSample;
FString FormatAircraftGroundBalance(const FAircraftFlightBalanceSample& Sample);
#endif
