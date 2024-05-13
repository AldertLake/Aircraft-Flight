// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//INPUT IS FULLY REPLICATED !

#include "AircraftComponent.h"
#include "ChaosWheeledVehicleMovementComponent.h"


void AAircraftPawn::SetThrottleInput(float Throttle)
{
    if (!HasAuthority()) { Server_SetThrottleInput(Throttle); return; }
    PlayerInput.ThrottleInput = FMath::Clamp(Throttle, 0.0f, 1.0f);
}
void AAircraftPawn::Server_SetThrottleInput_Implementation(float Throttle) { SetThrottleInput(Throttle); }


void AAircraftPawn::SetPitchInput(float Pitch)
{
    if (!HasAuthority()) { Server_SetPitchInput(Pitch); return; }
    PlayerInput.PitchInput = FMath::Clamp(Pitch, -1.0f, 1.0f);
}
void AAircraftPawn::Server_SetPitchInput_Implementation(float Pitch) { SetPitchInput(Pitch); }


void AAircraftPawn::SetRollInput(float Roll)
{
    if (!HasAuthority()) { Server_SetRollInput(Roll); return; }
    PlayerInput.RollInput = FMath::Clamp(Roll, -1.0f, 1.0f);
}
void AAircraftPawn::Server_SetRollInput_Implementation(float Roll) { SetRollInput(Roll); }


void AAircraftPawn::SetYawInput(float Yaw)
{
    if (!HasAuthority()) { Server_SetYawInput(Yaw); return; }
    PlayerInput.YawInput = FMath::Clamp(Yaw, -1.0f, 1.0f);
}
void AAircraftPawn::Server_SetYawInput_Implementation(float Yaw) { SetYawInput(Yaw); }


void AAircraftPawn::SetBrakeInput(float Brake)
{
    if (!HasAuthority()) { Server_SetBrakeInput(Brake); return; }
    PlayerInput.BrakeInput = FMath::Clamp(Brake, 0.0f, 1.0f);
}
void AAircraftPawn::Server_SetBrakeInput_Implementation(float Brake) { SetBrakeInput(Brake); }


void AAircraftPawn::SetFlapInput(float Flap)
{
    if (!HasAuthority()) { Server_SetFlapInput(Flap); return; }
    PlayerInput.FlapInput = FMath::Clamp(Flap, 0.0f, 1.0f);
}
void AAircraftPawn::Server_SetFlapInput_Implementation(float Flap) { SetFlapInput(Flap); }


void AAircraftPawn::SetAirBrakeInput(float AirBrake)
{
    if (!HasAuthority()) { Server_SetAirBrakeInput(AirBrake); return; }
    PlayerInput.AirBrakeInput = FMath::Clamp(AirBrake, 0.0f, 1.0f);
}
void AAircraftPawn::Server_SetAirBrakeInput_Implementation(float AirBrake) { SetAirBrakeInput(AirBrake); }



void AAircraftPawn::SetEngineToggleInput(bool bEnabled)
{
    if (!HasAuthority()) { Server_SetEngineToggleInput(bEnabled); return; }
    PlayerInput.bEngineToggleInput = bEnabled;
}
void AAircraftPawn::Server_SetEngineToggleInput_Implementation(bool bEnabled) { SetEngineToggleInput(bEnabled); }


void AAircraftPawn::SetGearRetractionInput(bool bRetracted)
{
    if (!HasAuthority()) { Server_SetGearRetractionInput(bRetracted); return; }
    PlayerInput.bGearRetractionInput = bRetracted;
}
void AAircraftPawn::Server_SetGearRetractionInput_Implementation(bool bRetracted) { SetGearRetractionInput(bRetracted); }


void AAircraftPawn::SetAfterburnerInput(bool bActivate)
{
    if (!HasAuthority()) { Server_SetAfterburnerInput(bActivate); return; }
    PlayerInput.bAfterburnerInput = bActivate;
}
void AAircraftPawn::Server_SetAfterburnerInput_Implementation(bool bActivate) { SetAfterburnerInput(bActivate); }
