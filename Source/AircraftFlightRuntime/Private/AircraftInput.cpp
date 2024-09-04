// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//INPUT IS FULLY REPLICATED !

#include "AircraftComponent.h"
#include "ChaosWheeledVehicleMovementComponent.h"


void UAircraftComponent::SetThrottleInput(float Throttle)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetThrottleInput(Throttle); return; }
    PlayerInput.ThrottleInput = FMath::Clamp(Throttle, 0.0f, 1.0f);
}
void UAircraftComponent::Server_SetThrottleInput_Implementation(float Throttle) { SetThrottleInput(Throttle); }


void UAircraftComponent::SetPitchInput(float Pitch)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetPitchInput(Pitch); return; }
    PlayerInput.PitchInput = FMath::Clamp(Pitch, -1.0f, 1.0f);
}
void UAircraftComponent::Server_SetPitchInput_Implementation(float Pitch) { SetPitchInput(Pitch); }


void UAircraftComponent::SetRollInput(float Roll)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetRollInput(Roll); return; }
    PlayerInput.RollInput = FMath::Clamp(Roll, -1.0f, 1.0f);
}
void UAircraftComponent::Server_SetRollInput_Implementation(float Roll) { SetRollInput(Roll); }


void UAircraftComponent::SetYawInput(float Yaw)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetYawInput(Yaw); return; }
    PlayerInput.YawInput = FMath::Clamp(Yaw, -1.0f, 1.0f);
}
void UAircraftComponent::Server_SetYawInput_Implementation(float Yaw) { SetYawInput(Yaw); }


void UAircraftComponent::SetBrakeInput(float Brake)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetBrakeInput(Brake); return; }
    PlayerInput.BrakeInput = FMath::Clamp(Brake, 0.0f, 1.0f);
}
void UAircraftComponent::Server_SetBrakeInput_Implementation(float Brake) { SetBrakeInput(Brake); }


void UAircraftComponent::SetFlapInput(float Flap)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetFlapInput(Flap); return; }
    PlayerInput.FlapInput = FMath::Clamp(Flap, 0.0f, 1.0f);
}
void UAircraftComponent::Server_SetFlapInput_Implementation(float Flap) { SetFlapInput(Flap); }


void UAircraftComponent::SetAirBrakeInput(float AirBrake)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetAirBrakeInput(AirBrake); return; }
    PlayerInput.AirBrakeInput = FMath::Clamp(AirBrake, 0.0f, 1.0f);
}
void UAircraftComponent::Server_SetAirBrakeInput_Implementation(float AirBrake) { SetAirBrakeInput(AirBrake); }



void UAircraftComponent::SetEngineToggleInput(bool bEnabled)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetEngineToggleInput(bEnabled); return; }
    PlayerInput.bEngineToggleInput = bEnabled;
}
void UAircraftComponent::Server_SetEngineToggleInput_Implementation(bool bEnabled) { SetEngineToggleInput(bEnabled); }


void UAircraftComponent::SetGearRetractionInput(bool bRetracted)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetGearRetractionInput(bRetracted); return; }
    PlayerInput.bGearRetractionInput = bRetracted;
}
void UAircraftComponent::Server_SetGearRetractionInput_Implementation(bool bRetracted) { SetGearRetractionInput(bRetracted); }


void UAircraftComponent::SetAfterburnerInput(bool bActivate)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetAfterburnerInput(bActivate); return; }
    PlayerInput.bAfterburnerInput = bActivate;
}
void UAircraftComponent::Server_SetAfterburnerInput_Implementation(bool bActivate) { SetAfterburnerInput(bActivate); }


void UAircraftComponent::SetTillerInput(float Tiller)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetTillerInput(Tiller); return; }
    PlayerInput.TillerInput = FMath::Clamp(Tiller, -1.0f, 1.0f);
}
void UAircraftComponent::Server_SetTillerInput_Implementation(float Tiller) { SetTillerInput(Tiller); }
