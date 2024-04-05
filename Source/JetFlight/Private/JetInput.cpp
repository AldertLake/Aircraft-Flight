// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//INPUT IS FULLY REPLICATED !

#include "JetMovementCore.h"
#include "ChaosWheeledVehicleMovementComponent.h"


void AJetMovementCore::SetThrottleInput(float Value)
{
    if (!HasAuthority()) { Server_SetThrottleInput(Value); return; }
    PlayerInput.ThrottleInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetThrottleInput_Implementation(float Value) { SetThrottleInput(Value); }


void AJetMovementCore::SetPitchInput(float Value)
{
    if (!HasAuthority()) { Server_SetPitchInput(Value); return; }
    PlayerInput.PitchInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetMovementCore::Server_SetPitchInput_Implementation(float Value) { SetPitchInput(Value); }


void AJetMovementCore::SetRollInput(float Value)
{
    if (!HasAuthority()) { Server_SetRollInput(Value); return; }
    PlayerInput.RollInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetMovementCore::Server_SetRollInput_Implementation(float Value) { SetRollInput(Value); }


void AJetMovementCore::SetYawInput(float Value)
{
    if (!HasAuthority()) { Server_SetYawInput(Value); return; }
    PlayerInput.YawInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetMovementCore::Server_SetYawInput_Implementation(float Value) { SetYawInput(Value); }


void AJetMovementCore::SetBrakeInput(float Value)
{
    if (!HasAuthority()) { Server_SetBrakeInput(Value); return; }
    PlayerInput.BrakeInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetBrakeInput_Implementation(float Value) { SetBrakeInput(Value); }


void AJetMovementCore::SetFlapInput(float Value)
{
    if (!HasAuthority()) { Server_SetFlapInput(Value); return; }
    PlayerInput.FlapInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetFlapInput_Implementation(float Value) { SetFlapInput(Value); }


void AJetMovementCore::SetAirBrakeInput(float Value)
{
    if (!HasAuthority()) { Server_SetAirBrakeInput(Value); return; }
    PlayerInput.AirBrakeInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetAirBrakeInput_Implementation(float Value) { SetAirBrakeInput(Value); }



void AJetMovementCore::SetEngineToggleInput(bool bIsOn)
{
    if (!HasAuthority()) { Server_SetEngineToggleInput(bIsOn); return; }
    PlayerInput.bEngineToggleInput = bIsOn;
}
void AJetMovementCore::Server_SetEngineToggleInput_Implementation(bool bIsOn) { SetEngineToggleInput(bIsOn); }


void AJetMovementCore::SetGearRetractionInput(bool bIsRetracted)
{
    if (!HasAuthority()) { Server_SetGearRetractionInput(bIsRetracted); return; }
    PlayerInput.bGearRetractionInput = bIsRetracted;
}
void AJetMovementCore::Server_SetGearRetractionInput_Implementation(bool bIsRetracted) { SetGearRetractionInput(bIsRetracted); }


void AJetMovementCore::SetAfterburnerInput(bool bIsActive)
{
    if (!HasAuthority()) { Server_SetAfterburnerInput(bIsActive); return; }
    PlayerInput.bAfterburnerInput = bIsActive;
}
void AJetMovementCore::Server_SetAfterburnerInput_Implementation(bool bIsActive) { SetAfterburnerInput(bIsActive); }