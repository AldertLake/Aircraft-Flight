// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//INPUT IS FULLY REPLICATED !

#include "AircraftComponent.h"


void UAircraftComponent::SetThrottleInput(float Throttle)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetThrottleInput(Throttle); return; }
    FlightControlInput.ThrottleInput = FMath::Clamp(Throttle, 0.0f, 1.0f);
}
void UAircraftComponent::Server_SetThrottleInput_Implementation(float Throttle) { SetThrottleInput(Throttle); }


void UAircraftComponent::SetPitchInput(float Pitch)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetPitchInput(Pitch); return; }
    FlightControlInput.PitchInput = FMath::Clamp(Pitch, -1.0f, 1.0f);
}
void UAircraftComponent::Server_SetPitchInput_Implementation(float Pitch) { SetPitchInput(Pitch); }


void UAircraftComponent::SetRollInput(float Roll)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetRollInput(Roll); return; }
    FlightControlInput.RollInput = FMath::Clamp(Roll, -1.0f, 1.0f);
}
void UAircraftComponent::Server_SetRollInput_Implementation(float Roll) { SetRollInput(Roll); }


void UAircraftComponent::SetYawInput(float Yaw)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetYawInput(Yaw); return; }
    FlightControlInput.YawInput = FMath::Clamp(Yaw, -1.0f, 1.0f);
}
void UAircraftComponent::Server_SetYawInput_Implementation(float Yaw) { SetYawInput(Yaw); }


void UAircraftComponent::SetWheelBrakeInput(float Brake, EGearBrakeSide Side)
{
    Brake = FMath::IsFinite(Brake) ? FMath::Clamp(Brake, 0.0f, 1.0f) : 0.0f;
    float NewLeft = FlightControlInput.GearInput.LeftWheelBrakeInput;
    float NewRight = FlightControlInput.GearInput.RightWheelBrakeInput;

    switch (Side)
    {
    case EGearBrakeSide::Left:
        NewLeft = Brake;
        break;
    case EGearBrakeSide::Right:
        NewRight = Brake;
        break;
    case EGearBrakeSide::Both:
    default:
        NewLeft = Brake;
        NewRight = Brake;
        break;
    }

    SetDifferentialWheelBrakeInputs(NewLeft, NewRight);
}

void UAircraftComponent::SetDifferentialWheelBrakeInputs(float LeftBrake, float RightBrake)
{
    LeftBrake = FMath::IsFinite(LeftBrake) ? FMath::Clamp(LeftBrake, 0.0f, 1.0f) : 0.0f;
    RightBrake = FMath::IsFinite(RightBrake) ? FMath::Clamp(RightBrake, 0.0f, 1.0f) : 0.0f;
    if (GetOwner() && !GetOwner()->HasAuthority())
    {
        Server_SetWheelBrakeInputs(LeftBrake, RightBrake);
        return;
    }
    FlightControlInput.GearInput.LeftWheelBrakeInput = LeftBrake;
    FlightControlInput.GearInput.RightWheelBrakeInput = RightBrake;
}
void UAircraftComponent::Server_SetWheelBrakeInputs_Implementation(float LeftBrake, float RightBrake)
{
    SetDifferentialWheelBrakeInputs(LeftBrake, RightBrake);
}

void UAircraftComponent::SetParkingBrakeInput(bool bEnabled)
{
    if (GetOwner() && !GetOwner()->HasAuthority())
    {
        Server_SetParkingBrakeInput(bEnabled);
        return;
    }
    FlightControlInput.GearInput.bParkingBrakeEngaged = bEnabled;
}
void UAircraftComponent::Server_SetParkingBrakeInput_Implementation(bool bEnabled)
{
    SetParkingBrakeInput(bEnabled);
}

void UAircraftComponent::SetExternalGroundContact(bool bInGroundContact)
{
    if (GetOwner() && !GetOwner()->HasAuthority())
    {
        return;
    }
    bExternalGroundContact = bInGroundContact;
}


void UAircraftComponent::SetFlapInput(float Flap)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetFlapInput(Flap); return; }
    FlightControlInput.FlapInput = FMath::Clamp(Flap, 0.0f, 1.0f);
}
void UAircraftComponent::Server_SetFlapInput_Implementation(float Flap) { SetFlapInput(Flap); }


void UAircraftComponent::SetAirBrakeInput(float AirBrake)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetAirBrakeInput(AirBrake); return; }
    FlightControlInput.AirBrakeInput = FMath::Clamp(AirBrake, 0.0f, 1.0f);
}
void UAircraftComponent::Server_SetAirBrakeInput_Implementation(float AirBrake) { SetAirBrakeInput(AirBrake); }



void UAircraftComponent::SetEngineToggleInput(bool bEnabled)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetEngineToggleInput(bEnabled); return; }
    FlightControlInput.bEngineToggleInput = bEnabled;
}
void UAircraftComponent::Server_SetEngineToggleInput_Implementation(bool bEnabled) { SetEngineToggleInput(bEnabled); }


void UAircraftComponent::SetGearRetractionInput(bool bRetracted)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetGearRetractionInput(bRetracted); return; }
    FlightControlInput.bGearRetractionInput = bRetracted;
}
void UAircraftComponent::Server_SetGearRetractionInput_Implementation(bool bRetracted) { SetGearRetractionInput(bRetracted); }


void UAircraftComponent::SetAfterburnerInput(bool bActivate)
{
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetAfterburnerInput(bActivate); return; }
    FlightControlInput.bAfterburnerInput = bActivate;
}
void UAircraftComponent::Server_SetAfterburnerInput_Implementation(bool bActivate) { SetAfterburnerInput(bActivate); }


void UAircraftComponent::SetSteeringInput(float Steering)
{
    Steering = FMath::IsFinite(Steering) ? FMath::Clamp(Steering, -1.0f, 1.0f) : 0.0f;
    if (GetOwner() && !GetOwner()->HasAuthority()) { Server_SetSteeringInput(Steering); return; }
    FlightControlInput.GearInput.SteeringInput = Steering;
}
void UAircraftComponent::Server_SetSteeringInput_Implementation(float Steering) { SetSteeringInput(Steering); }
