// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//INPUT IS FULLY REPLICATED !

#include "JetAircraftPawn.h"
#include "ChaosWheeledVehicleMovementComponent.h"


void AJetAircraftPawn::SetThrottleInput(float Throttle)
{
    if (!HasAuthority()) { Server_SetThrottleInput(Throttle); return; }
    PlayerInput.ThrottleInput = FMath::Clamp(Throttle, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetThrottleInput_Implementation(float Throttle) { SetThrottleInput(Throttle); }


void AJetAircraftPawn::SetPitchInput(float Pitch)
{
    if (!HasAuthority()) { Server_SetPitchInput(Pitch); return; }
    PlayerInput.PitchInput = FMath::Clamp(Pitch, -1.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetPitchInput_Implementation(float Pitch) { SetPitchInput(Pitch); }


void AJetAircraftPawn::SetRollInput(float Roll)
{
    if (!HasAuthority()) { Server_SetRollInput(Roll); return; }
    PlayerInput.RollInput = FMath::Clamp(Roll, -1.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetRollInput_Implementation(float Roll) { SetRollInput(Roll); }


void AJetAircraftPawn::SetYawInput(float Yaw)
{
    if (!HasAuthority()) { Server_SetYawInput(Yaw); return; }
    PlayerInput.YawInput = FMath::Clamp(Yaw, -1.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetYawInput_Implementation(float Yaw) { SetYawInput(Yaw); }


void AJetAircraftPawn::SetBrakeInput(float Brake)
{
    if (!HasAuthority()) { Server_SetBrakeInput(Brake); return; }
    PlayerInput.BrakeInput = FMath::Clamp(Brake, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetBrakeInput_Implementation(float Brake) { SetBrakeInput(Brake); }


void AJetAircraftPawn::SetFlapInput(float Flap)
{
    if (!HasAuthority()) { Server_SetFlapInput(Flap); return; }
    PlayerInput.FlapInput = FMath::Clamp(Flap, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetFlapInput_Implementation(float Flap) { SetFlapInput(Flap); }


void AJetAircraftPawn::SetAirBrakeInput(float AirBrake)
{
    if (!HasAuthority()) { Server_SetAirBrakeInput(AirBrake); return; }
    PlayerInput.AirBrakeInput = FMath::Clamp(AirBrake, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetAirBrakeInput_Implementation(float AirBrake) { SetAirBrakeInput(AirBrake); }



void AJetAircraftPawn::SetEngineToggleInput(bool bEnabled)
{
    if (!HasAuthority()) { Server_SetEngineToggleInput(bEnabled); return; }
    PlayerInput.bEngineToggleInput = bEnabled;
}
void AJetAircraftPawn::Server_SetEngineToggleInput_Implementation(bool bEnabled) { SetEngineToggleInput(bEnabled); }


void AJetAircraftPawn::SetGearRetractionInput(bool bRetracted)
{
    if (!HasAuthority()) { Server_SetGearRetractionInput(bRetracted); return; }
    PlayerInput.bGearRetractionInput = bRetracted;
}
void AJetAircraftPawn::Server_SetGearRetractionInput_Implementation(bool bRetracted) { SetGearRetractionInput(bRetracted); }


void AJetAircraftPawn::SetAfterburnerInput(bool bActivate)
{
    if (!HasAuthority()) { Server_SetAfterburnerInput(bActivate); return; }
    PlayerInput.bAfterburnerInput = bActivate;
}
void AJetAircraftPawn::Server_SetAfterburnerInput_Implementation(bool bActivate) { SetAfterburnerInput(bActivate); }