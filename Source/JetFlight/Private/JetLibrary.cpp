// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE STATIC FUNCTIONS 
//RETURNING A SPECIFIC DATA OR STATE ABOUT THE JET

#include "JetMovementCore.h"
#include "JetAnimationInstance.h"
#include "ChaosWheeledVehicleMovementComponent.h"

// DEBUG FUNCTIONS ------ //

void AJetMovementCore::PrintError(FString ErrorText)
{
#if WITH_EDITOR
    if (GEngine && EnableDebugMode)
    {
        GEngine->AddOnScreenDebugMessage(-1, 15.f, FColor::Red, ErrorText);
    }
#endif
}

// GET STATE OF THROTTLE INPUT ------ //

float AJetMovementCore::GetJetCurrentThrottle() const {
    return Throttle;
}

float AJetMovementCore::GetJetTargetThrottle() const {
    return TargetThrottle;
}

// GET STATE OF ROTATORS INPUT ------ //

float AJetMovementCore::GetJetPitchInput() const {
	return PitchInput;
}

float AJetMovementCore::GetJetRollInput() const {
	return RollInput;
}

float AJetMovementCore::GetJetYawInput() const {
	return YawInput;
}

// GET STATE OF BRAKE INPUT ------ //

float AJetMovementCore::GetJetAirBrakeInput() const {
	return AirBrakeInput;
}

float AJetMovementCore::GetJetBrakeInput() const {

    if (GetVehicleMovementComponent())
    {
        return GetVehicleMovementComponent()->GetBrakeInput();
    }

    else return 0.f;
}

// GET ANIMATION INSTANCE ------ //

UJetAnimationInstance* AJetMovementCore::GetJetAnimationInstance() const {
	return JetAnimationInstance.IsValid() ? JetAnimationInstance.Get() : nullptr;
}

FJetAnimRates AJetMovementCore::GetJetCurrentAnimationRates() const
{
    if (JetAnimationInstance.IsValid())
    {
        return JetAnimationInstance.Get()->GetAnimationRates();
    }

    return FJetAnimRates{};
}

UJetAnimConfig* AJetMovementCore::GetJetAnimationConfiguration() const {
    return AnimationConfiguration;
}

FJetAnimRates AJetMovementCore::GetJetLocalAnimationRates() const {
    return AnimationRates;
}

// GET JET PHYSICS RESULT ------ //

float AJetMovementCore::GetJetAngleOfAttack() const {
	return AOA;
}

FVector AJetMovementCore::GetJetVelocity() const {
    if (!JetMesh) return FVector::ZeroVector;
    return JetMesh->GetComponentVelocity();
}

float AJetMovementCore::GetJetAppliedLift() const {
	return AppliedLift;
}

bool AJetMovementCore::IsJetFlying() const
{
    if (!ChaosWheeledVehicleComponent) return false;

    if (ChaosWheeledVehicleComponent->Wheels.Num() == 0) return false;

    for (const UChaosVehicleWheel* Wheel : ChaosWheeledVehicleComponent->Wheels)
    {
        if (Wheel && !Wheel->IsInAir())
        {
            return false;
        }
    }

    return true;
}

bool AJetMovementCore::AreFlightWheelsEnabled() const {
    return bIsFlightWheelsEnabled;
}

bool AJetMovementCore::AreWheelsRetracted() const {
    return bAreWheelsRetracted;
}

float AJetMovementCore::GetJetForwardSpeed() const
{
    if (!JetMesh) return 0.0f;

    const float ForwardCmPerSec = FVector::DotProduct(JetMesh->GetComponentVelocity(), JetMesh->GetForwardVector());
    return FMath::Max(ForwardCmPerSec, 0.0f);
}

float AJetMovementCore::GetJetCurrentSpeed() const {
    const float speed = JetMesh->GetComponentVelocity().Size();
    return speed;
}

float AJetMovementCore::GetJetAltitudeAboveSea() const {

    if (!JetMesh) return 0.f;

    float AltitudeUU = JetMesh->GetComponentLocation().Z - SeaLevel;
    return FMath::Max(0.f, AltitudeUU);

}

float AJetMovementCore::GetJetTurnRate() const
{
    return TurnRateDeg;
}

float AJetMovementCore::GetJetSlipAngle() const
{
    return SlipAngleDeg;
}

bool AJetMovementCore::IsJetStalling() const
{
    return bIsStalling;
}

float AJetMovementCore::GetJetStallAlpha() const
{
    return StallAlpha;
}

float AJetMovementCore::GetAppliedGForce() const
{
    return AppliedGForce;
}

bool AJetMovementCore::GetJetEngineState() const {
    return bIsEngineOn;
}

float AJetMovementCore::GetFlapsLevel() const {
    return FlapsState.Level;
}

EFlapMode AJetMovementCore::GetFlapsMode() const {
    return FlapsState.Mode;
}
