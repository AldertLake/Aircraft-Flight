// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE INPUT FUNCTIONS
//DOES FUNCTIONS JOB IS SEND INPUT INFORMATIONS FROM BP CHILD TO CORE CPP CLASS

#include "JetMovementCore.h"

// ---------- REGISTER INPUT LOGIC (WITH VALIDATION) ---------- //

void AJetMovementCore::SetPitchInput_Implementation(float input) {
    const float Result = FMath::Clamp(input, -1.0f, 1.0f);
    PitchInput = input;
}

bool AJetMovementCore::SetPitchInput_Validate(float input) {
    //PROTECTION FROM CHEATERS WHO SEND BIG INPUT AMOUNT
    //USELESS TBH BECAUSE WE ALWAYS CLAMP INPUT AT EACH STEP
    if (FMath::Abs(input) > 1.1f)
    {
        return false;
    }
    return true;
}


void AJetMovementCore::SetRollInput_Implementation(float input) {
    const float Result = FMath::Clamp(input, -1.0f, 1.0f);
    RollInput = input;
}

bool AJetMovementCore::SetRollInput_Validate(float input) {
    //PROTECTION FROM CHEATERS WHO SEND BIG INPUT AMOUNT
    //USELESS TBH BECAUSE WE ALWAYS CLAMP INPUT AT EACH STEP
    if (FMath::Abs(input) > 1.1f)
    {
        return false;
    }
    return true;
}


void AJetMovementCore::SetYawInput_Implementation(float input) {
    const float Result = FMath::Clamp(input, -1.0f, 1.0f);
    YawInput = input;
}

bool AJetMovementCore::SetYawInput_Validate(float input) {
    //PROTECTION FROM CHEATERS WHO SEND BIG INPUT AMOUNT
    //USELESS TBH BECAUSE WE ALWAYS CLAMP INPUT AT EACH STEP
    if (FMath::Abs(input) > 1.1f)
    {
        return false;
    }
    return true;
}


void AJetMovementCore::SetThrottleInput_Implementation(float input) {

    if (!bIsEngineOn) return;

    //SELECT WICH VALUE TO UPDATE DEPENDING ON IF INTERPOLATION IS ON OR OFF
    float& ValueToUpdate = bInterpolateThrottle ? TargetThrottle : Throttle;

    if (input > 0.0f)
    {
        // ACCELERATION - AUGMENTE THROTTLE
        float AccelVal = AccelerationCurve ? AccelerationCurve->GetFloatValue(ValueToUpdate) : input;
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
}

bool AJetMovementCore::SetThrottleInput_Validate(float input) {
    //PROTECTION FROM CHEATERS WHO SEND BIG INPUT AMOUNT
    //USELESS TBH BECAUSE WE ALWAYS CLAMP INPUT AT EACH STEP
    if (FMath::Abs(input) > 1.1f)
    {
        return false;
    }
    return true;
}


void AJetMovementCore::SetBrakeInput_Implementation(float input) {
    const float Result = FMath::Clamp(input, 0.0f, 1.0f);
    BrakeInput = input;
}

bool AJetMovementCore::SetBrakeInput_Validate(float input) {
    //PROTECTION FROM CHEATERS WHO SEND BIG INPUT AMOUNT
    //USELESS TBH BECAUSE WE ALWAYS CLAMP INPUT AT EACH STEP
    if (input > 1.1f || input < 0.0f)
    {
        return false;
    }
    return true;
}

void AJetMovementCore::SetJetEngineState_Implementation(bool bEnabled) {

    if (bEnabled)
    {
        if (bIsEngineOn)
        {
            PrintError("SetJetEnabled: Engine already ON");
            return;
        }

        bIsEngineOn = true;
        PrintError("SetJetEnabled: Engine turned ON");
        return;
    }

    if (!bIsEngineOn)
    {
        PrintError("SetJetEnabled: Engine already OFF");
        return;
    }

    if (!FMath::IsNearlyZero(TargetThrottle))
    {
        PrintError("SetJetEnabled: Cannot turn engine OFF while TargetThrottle != 0");
        return;
    }

    bIsEngineOn = false;
    PrintError("SetJetEnabled: Engine turned OFF");
}

bool AJetMovementCore::SetJetEngineState_Validate(bool bEnabled) {

    return true;
}