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

void AJetMovementCore::SetPitchInput_Implementation(float input) {

    const float Result = FMath::Clamp(input, -1.0f, 1.0f);
    if (AffectedRotations.AffectPitch)
    {
        PitchInput = ApplyRotationFactor(Result);
    }
    else
    {
        PitchInput = Result;
    }

    //REPORT TO BLUEPRINT MAIN CLASS
    OnPitchInputReceived(input);
}

void AJetMovementCore::SetRollInput_Implementation(float input) {

    const float Result = FMath::Clamp(input, -1.0f, 1.0f);
    if (AffectedRotations.AffectRoll)
    {
        RollInput = ApplyRotationFactor(Result);
    }
    else
    {
        RollInput = Result;
    }

    //REPORT TO BLUEPRINT MAIN CLASS
    OnRollInputReceived(input);
}

void AJetMovementCore::SetYawInput_Implementation(float input) {

    const float Result = FMath::Clamp(input, -1.0f, 1.0f);
    if (AffectedRotations.AffectYaw)
    {
        YawInput = ApplyRotationFactor(Result);
    }
    else
    {
        YawInput = Result;
    }

    GetVehicleMovementComponent()->SetSteeringInput(input);

    //REPORT TO BLUEPRINT MAIN CLASS
    OnYawInputReceived(input);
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

void AJetMovementCore::SetBrakeInput_Implementation(float input) {

    const float Result = FMath::Clamp(input, 0.0f, 1.0f);
    BrakeInput = Result;

    //REPORT TO BLUEPRINT MAIN CLASS
    OnBrakeInputReceived(Result);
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
        OnEngineStateChanged(true);  //REPORT TO BP NOTIFIER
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
    OnEngineStateChanged(false); //REPORT TO BP NOTIFIER
    PrintError("SetJetEnabled: Engine turned OFF");
}

// ---------- INPUT HELPERS ---------- //

float AJetMovementCore::ApplyRotationFactor_Implementation(float Input) const {
    return 0; //IMPLEMENTED IN THE BP CHILD
}
