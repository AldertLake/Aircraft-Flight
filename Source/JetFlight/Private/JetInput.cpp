// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//DOES FUNCTIONS JOB IS SEND INPUT INFORMATIONS FROM BP CHILD TO CORE CPP CLASS

#include "JetMovementCore.h"
#include "ChaosWheeledVehicleMovementComponent.h"



void AJetMovementCore::SetThrottleInput(float Value)
{
    if (!HasAuthority()) { Server_SetThrottleInput(Value); return; }
    PlayerInput.ThrottleInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetThrottleInput_Implementation(float Value) { SetThrottleInput(Value); }
bool AJetMovementCore::Server_SetThrottleInput_Validate(float Value) { return true; }


void AJetMovementCore::SetPitchInput(float Value)
{
    if (!HasAuthority()) { Server_SetPitchInput(Value); return; }
    PlayerInput.PitchInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetMovementCore::Server_SetPitchInput_Implementation(float Value) { SetPitchInput(Value); }
bool AJetMovementCore::Server_SetPitchInput_Validate(float Value) { return true; }


void AJetMovementCore::SetRollInput(float Value)
{
    if (!HasAuthority()) { Server_SetRollInput(Value); return; }
    PlayerInput.RollInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetMovementCore::Server_SetRollInput_Implementation(float Value) { SetRollInput(Value); }
bool AJetMovementCore::Server_SetRollInput_Validate(float Value) { return true; }


void AJetMovementCore::SetYawInput(float Value)
{
    if (!HasAuthority()) { Server_SetYawInput(Value); return; }
    PlayerInput.YawInput = FMath::Clamp(Value, -1.0f, 1.0f);
}
void AJetMovementCore::Server_SetYawInput_Implementation(float Value) { SetYawInput(Value); }
bool AJetMovementCore::Server_SetYawInput_Validate(float Value) { return true; }


void AJetMovementCore::SetBrakeInput(float Value)
{
    if (!HasAuthority()) { Server_SetBrakeInput(Value); return; }
    PlayerInput.BrakeInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetBrakeInput_Implementation(float Value) { SetBrakeInput(Value); }
bool AJetMovementCore::Server_SetBrakeInput_Validate(float Value) { return true; }


void AJetMovementCore::SetAirBrakeInput(float Value)
{
    if (!HasAuthority()) { Server_SetAirBrakeInput(Value); return; }
    PlayerInput.AirBrakeInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetAirBrakeInput_Implementation(float Value) { SetAirBrakeInput(Value); }
bool AJetMovementCore::Server_SetAirBrakeInput_Validate(float Value) { return true; }


void AJetMovementCore::SetFlapsInput(float Value)
{
    if (!HasAuthority()) { Server_SetFlapsInput(Value); return; }
    PlayerInput.FlapInput = FMath::Clamp(Value, 0.0f, 1.0f);
}
void AJetMovementCore::Server_SetFlapsInput_Implementation(float Value) { SetFlapsInput(Value); }
bool AJetMovementCore::Server_SetFlapsInput_Validate(float Value) { return true; }

// ---------------------------------------------------------
// BOOLS (Reliable RPCs)
// ---------------------------------------------------------

void AJetMovementCore::SetEngineInput(bool bState)
{
    if (!HasAuthority()) { Server_SetEngineInput(bState); return; }
    PlayerInput.bEngineToggleInput = bState;
}
void AJetMovementCore::Server_SetEngineInput_Implementation(bool bState) { SetEngineInput(bState); }
bool AJetMovementCore::Server_SetEngineInput_Validate(bool bState) { return true; }


void AJetMovementCore::SetGearInput(bool bState)
{
    if (!HasAuthority()) { Server_SetGearInput(bState); return; }
    PlayerInput.bGearRetractionInput = bState;
}
void AJetMovementCore::Server_SetGearInput_Implementation(bool bState) { SetGearInput(bState); }
bool AJetMovementCore::Server_SetGearInput_Validate(bool bState) { return true; }