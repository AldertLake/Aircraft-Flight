// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//INPUT IS FULLY REPLICATED !

#include "JetAircraftPawn.h"
#include "ChaosWheeledVehicleMovementComponent.h"


void AJetAircraftPawn::SetThrottleInput(float Value)
{
    if (!HasAuthority()) { Server_SetThrottleInput(Value); return; }
    PlayerInput.ThrottleInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetThrottleInput_Implementation(float Value) { SetThrottleInput(Value); }


void AJetAircraftPawn::SetPitchInput(float Value)
{
    if (!HasAuthority()) { Server_SetPitchInput(Value); return; }
    PlayerInput.PitchInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetPitchInput_Implementation(float Value) { SetPitchInput(Value); }


void AJetAircraftPawn::SetRollInput(float Value)
{
    if (!HasAuthority()) { Server_SetRollInput(Value); return; }
    PlayerInput.RollInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetRollInput_Implementation(float Value) { SetRollInput(Value); }


void AJetAircraftPawn::SetYawInput(float Value)
{
    if (!HasAuthority()) { Server_SetYawInput(Value); return; }
    PlayerInput.YawInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetYawInput_Implementation(float Value) { SetYawInput(Value); }


void AJetAircraftPawn::SetBrakeInput(float Value)
{
    if (!HasAuthority()) { Server_SetBrakeInput(Value); return; }
    PlayerInput.BrakeInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetBrakeInput_Implementation(float Value) { SetBrakeInput(Value); }


void AJetAircraftPawn::SetFlapInput(float Value)
{
    if (!HasAuthority()) { Server_SetFlapInput(Value); return; }
    PlayerInput.FlapInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetFlapInput_Implementation(float Value) { SetFlapInput(Value); }


void AJetAircraftPawn::SetAirBrakeInput(float Value)
{
    if (!HasAuthority()) { Server_SetAirBrakeInput(Value); return; }
    PlayerInput.AirBrakeInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetAircraftPawn::Server_SetAirBrakeInput_Implementation(float Value) { SetAirBrakeInput(Value); }



void AJetAircraftPawn::SetEngineToggleInput(bool bIsOn)
{
    if (!HasAuthority()) { Server_SetEngineToggleInput(bIsOn); return; }
    PlayerInput.bEngineToggleInput = bIsOn;
}
void AJetAircraftPawn::Server_SetEngineToggleInput_Implementation(bool bIsOn) { SetEngineToggleInput(bIsOn); }


void AJetAircraftPawn::SetGearRetractionInput(bool bIsRetracted)
{
    if (!HasAuthority()) { Server_SetGearRetractionInput(bIsRetracted); return; }
    PlayerInput.bGearRetractionInput = bIsRetracted;
}
void AJetAircraftPawn::Server_SetGearRetractionInput_Implementation(bool bIsRetracted) { SetGearRetractionInput(bIsRetracted); }


void AJetAircraftPawn::SetAfterburnerInput(bool bIsActive)
{
    if (!HasAuthority()) { Server_SetAfterburnerInput(bIsActive); return; }
    PlayerInput.bAfterburnerInput = bIsActive;
}
void AJetAircraftPawn::Server_SetAfterburnerInput_Implementation(bool bIsActive) { SetAfterburnerInput(bIsActive); }