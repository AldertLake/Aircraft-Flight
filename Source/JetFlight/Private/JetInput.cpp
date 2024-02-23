// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//DOES FUNCTIONS JOB IS SEND INPUT INFORMATIONS FROM BP CHILD TO CORE CPP CLASS

#include "JetMovementCore.h"
#include "ChaosWheeledVehicleMovementComponent.h"


// ---------- REGISTER INPUT LOGIC (WITH VALIDATION) ---------- //

/*
void AJetMovementCore::SetPitchInput_Implementation(float input) {

    const float RawInput = FMath::Clamp(input, -1.0f, 1.0f);

    float ScaledInput = RawInput;

    if (AffectedRotations.AffectPitch) {

        ScaledInput = ApplyRotationFactor(RawInput);

    }

    PitchInput = ScaledInput;

    OnPitchInputReceived(RawInput, ScaledInput);

}

void AJetMovementCore::SetRollInput_Implementation(float input) {

    const float RawInput = FMath::Clamp(input, -1.0f, 1.0f);

    float ScaledInput = RawInput;

    if (AffectedRotations.AffectRoll) {

        ScaledInput = ApplyRotationFactor(RawInput);

    }

    RollInput = ScaledInput;

    OnRollInputReceived(RawInput, ScaledInput);

}

void AJetMovementCore::SetYawInput_Implementation(float input) {

    const float RawInput = FMath::Clamp(input, -1.0f, 1.0f);

    float ScaledInput = RawInput;

    if (AffectedRotations.AffectYaw) {

        ScaledInput = ApplyRotationFactor(RawInput);

    }

    if (IsJetFlying()) {

        YawInput = ScaledInput;
        PrintError("Yaw Input !!!");
    }
    else {

        GetVehicleMovementComponent()->SetSteeringInput(RawInput);
        PrintError("Steering !!!");
    }

    OnYawInputReceived(RawInput, ScaledInput);

}

void AJetMovementCore::SetThrottleInput_Implementation(float input) {

    if (!bIsEngineOn || input == 0.f) return;

    const float ThrottleInput = FMath::Clamp(input, -1.0f, 1.0f);

    //SELECT WICH VALUE TO UPDATE DEPENDING ON IF INTERPOLATION IS ON OR OFF
    float& ValueToUpdate = bInterpolateThrottle ? TargetThrottle : Throttle;

    if (ThrottleInput > 0.0f)
    {
        // ACCELERATION - AUGMENTE THROTTLE
        float AccelVal = AccelerationCurve ? AccelerationCurve->GetFloatValue(ValueToUpdate) : ThrottleInput;
        ValueToUpdate = FMath::Clamp(ValueToUpdate + AccelVal, 0.0f, 1.0f);
    }
    else
    {
        // DEACELERATION - DIMINUE THROTTLE
        UCurveFloat* CurveToUse = bUseOneThrottleCurve ? AccelerationCurve : DecelerationCurve;
        float DecayVal = CurveToUse ? CurveToUse->GetFloatValue(ValueToUpdate) : 0.0f;
        ValueToUpdate = FMath::Clamp(ValueToUpdate - DecayVal, 0.0f, 1.0f);
    }

    //IN CASE OF PLAYER WITH THROTTLE INTERPOLATION OFF THEN DIRECTLY TRANSFER IT TO THROTTLE VARIABLE

    if (!bInterpolateThrottle)
    {
        TargetThrottle = Throttle;
    }

    //REPORT TO BLUEPRINT MAIN CLASS
    OnThrottleInputReceived(ThrottleInput);

}
*/

/*
void AJetMovementCore::SetJetEngineState_Implementation(bool bEnabled) {

    if (bEnabled)
    {
        if (bIsEngineOn)
        {
            PrintError("Engine already ON");
            return;
        }

        bIsEngineOn = true;
        if (bBrakeOnEngineOff) {
        GetVehicleMovementComponent()->SetHandbrakeInput(false);
        }
        PrintError("Engine turned ON Succesfully");
        OnEngineStateChanged(true);
        return;
    }

    if (!bIsEngineOn)
    {
        PrintError("Engine already OFF");
        return;
    }

    if (!FMath::IsNearlyZero(TargetThrottle))
    {
        PrintError("Cannot turn engine OFF while Throttle Is Not Null");
        return;
    }

    bIsEngineOn = false;
    if (bBrakeOnEngineOff){
    GetVehicleMovementComponent()->SetHandbrakeInput(true);
    }
    OnEngineStateChanged(false);
    PrintError("Jet Engine turned OFF Succesfully");
}
*/





void AJetMovementCore::SetFlapsMode(EFlapMode Mode)
{
    if (!HasAuthority())
    {
        Server_SetFlapsMode(Mode);
        return;
    }

    if (FlapsState.Mode != Mode)
    {
        FlapsState.Mode = Mode;

        // Auto-adjust level if not custom
        if (FlapsState.Mode != EFlapMode::FlapCustom)
        {
            switch (Mode)
            {
            case EFlapMode::FlapRetracted:
                FlapsState.Level = 0.0f;
                break;
            case EFlapMode::FlapExtended:
                FlapsState.Level = 1.0f;
                break;
            default:
                FlapsState.Level = 0.0f;
                break;
            }
        }

        OnRep_FlapsState(); // Manual fire for Server
    }
}

void AJetMovementCore::Server_SetFlapsMode_Implementation(EFlapMode Mode)
{
    SetFlapsMode(Mode);
}

bool AJetMovementCore::Server_SetFlapsMode_Validate(EFlapMode Mode)
{
    return true;
}

// ==========================================
//            CUSTOM FLAPS LEVEL
// ==========================================

void AJetMovementCore::SetCustomFlapsLevel(float Level, bool bApplyMode)
{
    if (!HasAuthority())
    {
        Server_SetCustomFlapsLevel(Level, bApplyMode);
        return;
    }

    bool bChanged = false;
    const float ClampedLevel = FMath::Clamp(Level, 0.0f, 1.0f);

    // Update Mode if requested
    if (bApplyMode && FlapsState.Mode != EFlapMode::FlapCustom)
    {
        FlapsState.Mode = EFlapMode::FlapCustom;
        bChanged = true;
    }

    // Update Level
    if (FlapsState.Level != ClampedLevel)
    {
        FlapsState.Level = ClampedLevel;
        bChanged = true;
    }

    // Fire events if anything changed
    if (bChanged)
    {
        OnRep_FlapsState(); // Manual fire for Server
    }
}

void AJetMovementCore::Server_SetCustomFlapsLevel_Implementation(float Level, bool bApplyMode)
{
    SetCustomFlapsLevel(Level, bApplyMode);
}

bool AJetMovementCore::Server_SetCustomFlapsLevel_Validate(float Level, bool bApplyMode)
{
    return true;
}

// ==========================================
//               REP NOTIFY
// ==========================================

void AJetMovementCore::OnRep_FlapsState()
{
    // Fires EXACTLY ONCE on clients with perfectly synced Mode and Level
    OnFlapsModeChanged(FlapsState.Mode, FlapsState.Level);
}









// 1. PUBLIC ENTRY POINT & SERVER LOGIC
void AJetMovementCore::SetJetEngineState(bool bEnabled)
{
    // A. CLIENT: Send Request
    if (!HasAuthority())
    {
        Server_SetJetEngineState(bEnabled);
        return;
    }

    // B. SERVER: Validate and Update State
    if (bEnabled)
    {
        if (bIsEngineOn)
        {
            PrintError("Engine already ON");
            return;
        }

        bIsEngineOn = true;
        PrintError("Engine turned ON Succesfully");
    }
    else
    {
        if (!bIsEngineOn)
        {
            PrintError("Engine already OFF");
            return;
        }

        if (!FMath::IsNearlyZero(TargetThrottle))
        {
            PrintError("Cannot turn engine OFF while Throttle Is Not Null");
            return;
        }

        bIsEngineOn = false;
        PrintError("Jet Engine turned OFF Succesfully");
    }

    // C. SERVER: Manually trigger the RepNotify to update itself
    OnRep_IsEngineOn();
}

// 2. SERVER RPC IMPLEMENTATION
void AJetMovementCore::Server_SetJetEngineState_Implementation(bool bEnabled)
{
    SetJetEngineState(bEnabled);
}

bool AJetMovementCore::Server_SetJetEngineState_Validate(bool bEnabled)
{
    return true;
}

// 3. REP NOTIFIER (Executes on EVERY machine: Server + Clients)
void AJetMovementCore::OnRep_IsEngineOn()
{
    // 1. Apply Physical logic (Handbrake)
    if (bBrakeOnEngineOff && GetVehicleMovementComponent())
    {
        // If Engine is ON, Handbrake is FALSE. If Engine is OFF, Handbrake is TRUE.
        GetVehicleMovementComponent()->SetHandbrakeInput(!bIsEngineOn);
    }

    // 2. Fire Blueprint Event (Sounds, Particles, UI)
    OnEngineStateChanged(bIsEngineOn);
}



// 1. PUBLIC ENTRY POINT
void AJetMovementCore::SetThrottleInput(float Input)
{
    // A. CLIENT: Request Server to do the math
    if (!HasAuthority())
    {
        Server_SetThrottleInput(Input);
        return;
    }

    // B. SERVER: Execute Your Original Logic
    Server_SetThrottleInput_Implementation(Input);
}

void AJetMovementCore::Server_SetThrottleInput_Implementation(float input)
{
    if (!bIsEngineOn || input == 0.f) return;

    // Renamed local variable to ClampedInput to avoid conflict with class member ThrottleInput
    const float ClampedInput = FMath::Clamp(input, -1.0f, 1.0f);

    // 1. SAVE RAW INPUT FOR BLUEPRINT
    ThrottleInput = ClampedInput;

    // 2. STORE OLD VALUE TO CHECK FOR CHANGES
    const float OldTarget = TargetThrottle;

    // 3. SELECT WHICH VALUE TO UPDATE DEPENDING ON INTERPOLATION
    float& ValueToUpdate = bInterpolateThrottle ? TargetThrottle : Throttle;

    if (ClampedInput > 0.0f)
    {
        // ACCELERATION - AUGMENTE THROTTLE
        float AccelVal = AccelerationCurve ? AccelerationCurve->GetFloatValue(ValueToUpdate) : ClampedInput;
        ValueToUpdate = FMath::Clamp(ValueToUpdate + AccelVal, 0.0f, 1.0f);
    }
    else
    {
        // DECELERATION - DIMINUE THROTTLE
        UCurveFloat* CurveToUse = bUseOneThrottleCurve ? AccelerationCurve : DecelerationCurve;
        float DecayVal = CurveToUse ? CurveToUse->GetFloatValue(ValueToUpdate) : 0.0f;
        ValueToUpdate = FMath::Clamp(ValueToUpdate - DecayVal, 0.0f, 1.0f);
    }

    // 4. IN CASE OF INTERPOLATION OFF, DIRECTLY TRANSFER TO TARGET THROTTLE FOR NETWORK SYNC
    if (!bInterpolateThrottle)
    {
        TargetThrottle = Throttle;
    }

    // 5. MANUAL REP NOTIFY FOR SERVER VISUALS/EVENTS IF CHANGED
    if (TargetThrottle != OldTarget)
    {
        OnRep_TargetThrottle();
    }
}

bool AJetMovementCore::Server_SetThrottleInput_Validate(float Input)
{
    return true;
}

// 3. REP NOTIFIER (Runs on Clients + Server Manual Call)
void AJetMovementCore::OnRep_TargetThrottle()
{
    // Notify Blueprint
    OnThrottleInputReceived(ThrottleInput);
}

void AJetMovementCore::SetPitchInput(float Input)
{
    const float ClampedInput = FMath::Clamp(Input, -1.0f, 1.0f);

    if (!HasAuthority())
    {
        Server_SetPitchInput(ClampedInput);
        return;
    }

    if (!FMath::IsNearlyEqual(PitchInput, ClampedInput, 0.01f))
    {
        PitchInput = ClampedInput;
        OnRep_PitchInput(); // Manual call for Server
    }
}

void AJetMovementCore::Server_SetPitchInput_Implementation(float Input)
{
    SetPitchInput(Input);
}

void AJetMovementCore::OnRep_PitchInput()
{
    // Notify Blueprint
    OnPitchInputReceived(PitchInput);
}

// ==========================================
//                 ROLL
// ==========================================

void AJetMovementCore::SetRollInput(float Input)
{
    const float ClampedInput = FMath::Clamp(Input, -1.0f, 1.0f);

    if (!HasAuthority())
    {
        Server_SetRollInput(ClampedInput);
        return;
    }

    if (!FMath::IsNearlyEqual(RollInput, ClampedInput, 0.01f))
    {
        RollInput = ClampedInput;
        OnRep_RollInput(); // Manual call for Server
    }
}

void AJetMovementCore::Server_SetRollInput_Implementation(float Input)
{
    SetRollInput(Input);
}


void AJetMovementCore::OnRep_RollInput()
{
    // Notify Blueprint
    OnRollInputReceived(RollInput);
}

// ==========================================
//                 YAW
// ==========================================

void AJetMovementCore::SetYawInput(float Input)
{
    const float ClampedInput = FMath::Clamp(Input, -1.0f, 1.0f);

    if (!HasAuthority())
    {
        Server_SetYawInput(ClampedInput);
        return;
    }

    if (!FMath::IsNearlyEqual(YawInput, ClampedInput, 0.01f))
    {
        YawInput = ClampedInput;
        OnRep_YawInput(); // Manual call for Server
    }
}

void AJetMovementCore::Server_SetYawInput_Implementation(float Input)
{
    SetYawInput(Input);
}

void AJetMovementCore::OnRep_YawInput()
{
    // 1. Handle Ground Steering vs Air Yaw
    if (!IsJetFlying())
    {
        // On ground, apply as steering to the vehicle component
        if (GetVehicleMovementComponent())
        {
            GetVehicleMovementComponent()->SetSteeringInput(YawInput);
        }
    }

    // 2. Notify Blueprint
    OnYawInputReceived(YawInput);
}






void AJetMovementCore::SetLandingWheelsState(bool bRetracted)
{
    if (!HasAuthority())
    {
        Server_SetLandingWheelsState(bRetracted);
        return;
    }

    if (bAreWheelsRetracted != bRetracted)
    {
        bAreWheelsRetracted = bRetracted;
        OnRep_AreWheelsRetracted();
    }
}

void AJetMovementCore::Server_SetLandingWheelsState_Implementation(bool bRetracted)
{
    SetLandingWheelsState(bRetracted);
}

void AJetMovementCore::OnRep_AreWheelsRetracted()
{
    EnableFlightWheels(bAreWheelsRetracted);
    OnWheelsStatueChanged(bAreWheelsRetracted);
}


// ---------- INPUT HELPERS ---------- //

float AJetMovementCore::ApplyRotationFactor_Implementation(float Input) const {
    return 0; //IMPLEMENTED IN THE BP CHILD
}




void AJetMovementCore::SetBrakeInput(float Input)
{
    const float ClampedInput = FMath::Clamp(Input, 0.0f, 1.0f);

    if (!HasAuthority())
    {
        Server_SetBrakeInput(ClampedInput);
        return;
    }

    if (!FMath::IsNearlyEqual(BrakeInput, ClampedInput, 0.01f))
    {
        BrakeInput = ClampedInput;

        OnRep_BrakeInput();
    }
}

void AJetMovementCore::Server_SetBrakeInput_Implementation(float Input)
{
    SetBrakeInput(Input);
}

void AJetMovementCore::OnRep_BrakeInput()
{

    if (!IsJetFlying() && GetVehicleMovementComponent())
    {
        GetVehicleMovementComponent()->SetBrakeInput(BrakeInput);
    }

    OnBrakeInputReceived(BrakeInput);
}