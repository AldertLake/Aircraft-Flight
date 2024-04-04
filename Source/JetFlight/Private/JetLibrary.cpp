// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE STATIC FUNCTIONS 
//RETURNING A SPECIFIC DATA OR STATE ABOUT THE JET

#include "JetMovementCore.h"
#include "JetAnimationInstance.h"
#include "ChaosWheeledVehicleMovementComponent.h"

// DEBUG FUNCTIONS ------ //

void AJetMovementCore::PrintError(FString ErrorText)
{
#if WITH_EDITOR
    if (GEngine && bEnableDebugMode)
    {
        GEngine->AddOnScreenDebugMessage(-1, 15.f, FColor::Red, ErrorText);
    }
#endif
}

void AJetMovementCore::DrawJetDebugUI()
{
#if WITH_EDITOR
    if (!bEnableDebugMode || !GEngine || !GetMesh()) return;
    
    FColor DrawColor = DebugColor.ToFColor(true);
    /*
    // 1. Replication State
    if (bShowReplicationState)
    {
        GEngine->AddOnScreenDebugMessage(100, 0.0f, DrawColor, TEXT("--- REPLICATION STATE ---"));
        GEngine->AddOnScreenDebugMessage(101, 0.0f, DrawColor, FString::Printf(TEXT("Server Location: %s"), *ReplicationState.Location.ToString()));
        GEngine->AddOnScreenDebugMessage(102, 0.0f, DrawColor, FString::Printf(TEXT("Server Rotation: %s"), *ReplicationState.Rotation.ToString()));
        GEngine->AddOnScreenDebugMessage(103, 0.0f, DrawColor, FString::Printf(TEXT("Server Lin Vel: %s"), *ReplicationState.LinearVelocity.ToString()));
        GEngine->AddOnScreenDebugMessage(104, 0.0f, DrawColor, FString::Printf(TEXT("Server Ang Vel: %s"), *ReplicationState.AngularVelocity.ToString()));
    }

   

    // 2. Physics & Local State
    if (bShowPhysicsState)
    {
        GEngine->AddOnScreenDebugMessage(200, 0.0f, DrawColor, TEXT("--- LOCAL PHYSICS STATE ---"));
        GEngine->AddOnScreenDebugMessage(201, 0.0f, DrawColor, FString::Printf(TEXT("Engine State: %s"), GetJetEngineState() ? TEXT("ON") : TEXT("OFF")));
        GEngine->AddOnScreenDebugMessage(202, 0.0f, DrawColor, FString::Printf(TEXT("Simulating Physics: %s"), GetMesh()->IsSimulatingPhysics() ? TEXT("True") : TEXT("False")));
        GEngine->AddOnScreenDebugMessage(203, 0.0f, DrawColor, FString::Printf(TEXT("Is Airborne: %s"), IsJetFlying() ? TEXT("True") : TEXT("False")));
        GEngine->AddOnScreenDebugMessage(204, 0.0f, DrawColor, FString::Printf(TEXT("Landing Gear Retracted: %s"), AreWheelsRetracted() ? TEXT("True") : TEXT("False")));
        GEngine->AddOnScreenDebugMessage(205, 0.0f, DrawColor, FString::Printf(TEXT("Local Location: %s"), *GetMesh()->GetComponentLocation().ToString()));
        GEngine->AddOnScreenDebugMessage(206, 0.0f, DrawColor, FString::Printf(TEXT("Local Rotation: %s"), *GetMesh()->GetComponentRotation().ToString()));
    }
    */













    // 3. Aerodynamics State
    if (bShowAerodynamicsState)
    {
        GEngine->AddOnScreenDebugMessage(300, 0.0f, DrawColor, TEXT("--- AERODYNAMICS ---"));
        GEngine->AddOnScreenDebugMessage(301, 0.0f, DrawColor, FString::Printf(TEXT("Current Throttle: %.2f"), FlightDataOutput.CurrentThrottle));
        GEngine->AddOnScreenDebugMessage(302, 0.0f, DrawColor, FString::Printf(TEXT("Airspeed (m/s): %.2f"), FlightDataOutput.Airspeed_ms));
        GEngine->AddOnScreenDebugMessage(303, 0.0f, DrawColor, FString::Printf(TEXT("Mach: %.2f"), FlightDataOutput.CurrentMach));
        GEngine->AddOnScreenDebugMessage(304, 0.0f, DrawColor, FString::Printf(TEXT("Dynamic Pressure: %.2f"), FlightDataOutput.DynPressure));
        GEngine->AddOnScreenDebugMessage(305, 0.0f, DrawColor, FString::Printf(TEXT("Air Density: %.4f"), FlightDataOutput.AirDensity));
        GEngine->AddOnScreenDebugMessage(306, 0.0f, DrawColor, FString::Printf(TEXT("AoA (deg): %.2f"), FlightDataOutput.AoA_Degrees));
        GEngine->AddOnScreenDebugMessage(307, 0.0f, DrawColor, FString::Printf(TEXT("Sideslip (deg): %.2f"), FlightDataOutput.SideslipAngle_Degrees));
        GEngine->AddOnScreenDebugMessage(308, 0.0f, DrawColor, FString::Printf(TEXT("Altitude (m): %.2f"), FlightDataOutput.Altitude_m));
    }

    // 4. G-Force State
    if (bShowGForceState)
    {
        GEngine->AddOnScreenDebugMessage(310, 0.0f, DrawColor, TEXT("--- G-FORCE ---"));
        GEngine->AddOnScreenDebugMessage(311, 0.0f, DrawColor, FString::Printf(TEXT("Axial G: %.2f"), FlightDataOutput.GForce_Axial));
        GEngine->AddOnScreenDebugMessage(312, 0.0f, DrawColor, FString::Printf(TEXT("Lateral G: %.2f"), FlightDataOutput.GForce_Lateral));
        GEngine->AddOnScreenDebugMessage(313, 0.0f, DrawColor, FString::Printf(TEXT("Longitudinal G: %.2f"), FlightDataOutput.GForce_Longitudinal));
        GEngine->AddOnScreenDebugMessage(314, 0.0f, DrawColor, FString::Printf(TEXT("Total G: %.2f"), FlightDataOutput.GForce_Total));
    }

    // 5. Surfaces / Stall / Engine / Limits
    if (bShowSystemsState)
    {
        GEngine->AddOnScreenDebugMessage(320, 0.0f, DrawColor, TEXT("--- SYSTEMS ---"));
        GEngine->AddOnScreenDebugMessage(321, 0.0f, DrawColor, FString::Printf(TEXT("Flap: %.2f"), FlightDataOutput.CurrentFlap));
        GEngine->AddOnScreenDebugMessage(322, 0.0f, DrawColor, FString::Printf(TEXT("Stalled: %s"), FlightDataOutput.bIsStalled ? TEXT("YES") : TEXT("NO")));
        GEngine->AddOnScreenDebugMessage(323, 0.0f, DrawColor, FString::Printf(TEXT("Stall Intensity: %.2f"), FlightDataOutput.StallIntensity));
        GEngine->AddOnScreenDebugMessage(324, 0.0f, DrawColor, FString::Printf(TEXT("Engine On: %s"), FlightDataOutput.bEngineOn ? TEXT("YES") : TEXT("NO")));
        GEngine->AddOnScreenDebugMessage(325, 0.0f, DrawColor, FString::Printf(TEXT("Afterburner: %s"), FlightDataOutput.bAfterburnerOn ? TEXT("YES") : TEXT("NO")));
        GEngine->AddOnScreenDebugMessage(326, 0.0f, DrawColor, FString::Printf(TEXT("Exceeding VNE: %s"), FlightDataOutput.bExceedingVNE ? TEXT("YES") : TEXT("NO")));
        GEngine->AddOnScreenDebugMessage(327, 0.0f, DrawColor, FString::Printf(TEXT("Positive G Limit: %s"), FlightDataOutput.bExceedingPositiveGLimit ? TEXT("YES") : TEXT("NO")));
        GEngine->AddOnScreenDebugMessage(328, 0.0f, DrawColor, FString::Printf(TEXT("Negative G Limit: %s"), FlightDataOutput.bExceedingNegativeGLimit ? TEXT("YES") : TEXT("NO")));
    }













    /*

    // 4. Input State
    if (bShowInputState)
    {
        GEngine->AddOnScreenDebugMessage(400, 0.0f, DrawColor, TEXT("--- FLIGHT CONTROLS ---"));
        GEngine->AddOnScreenDebugMessage(401, 0.0f, DrawColor, FString::Printf(TEXT("Current Throttle: %.0f %%"), GetJetCurrentThrottle() * 100.f));
        GEngine->AddOnScreenDebugMessage(402, 0.0f, DrawColor, FString::Printf(TEXT("Target Throttle: %.0f %%"), GetJetTargetThrottle() * 100.f));
        GEngine->AddOnScreenDebugMessage(403, 0.0f, DrawColor, FString::Printf(TEXT("Pitch Command: %.2f"), GetJetPitchInput()));
        GEngine->AddOnScreenDebugMessage(404, 0.0f, DrawColor, FString::Printf(TEXT("Roll Command: %.2f"), GetJetRollInput()));
        GEngine->AddOnScreenDebugMessage(405, 0.0f, DrawColor, FString::Printf(TEXT("Yaw Command: %.2f"), GetJetYawInput()));
        GEngine->AddOnScreenDebugMessage(406, 0.0f, DrawColor, FString::Printf(TEXT("Wheel Brake: %.2f"), GetJetBrakeInput()));
        GEngine->AddOnScreenDebugMessage(407, 0.0f, DrawColor, FString::Printf(TEXT("Airbrake: %.2f"), GetJetAirBrakeInput()));
        //GEngine->AddOnScreenDebugMessage(408, 0.0f, DrawColor, FString::Printf(TEXT("Flaps Deployment: %.2f"), GetFlapsLevel()));
    }

    // 5. Center of Mass
    if (bShowCenterOfMass)
    {
        DrawDebugSphere(GetWorld(), GetMesh()->GetCenterOfMass(), 100.f, 12, DrawColor, false, -1.f, 0, 1.0f);
    }
    */
#endif
}

// GET STATE OF THROTTLE INPUT ------ //



float AJetMovementCore::GetJetBrakeInput() const {

    if (GetVehicleMovementComponent())
    {
        return GetVehicleMovementComponent()->GetBrakeInput();
    }

    else return 0.f;
}

// GET ANIMATION INSTANCE ------ //

UJetAnimationInstance* AJetMovementCore::GetJetAnimationInstance() const {
	return JetAnimationInstance.IsValid() ? JetAnimationInstance.Get() : nullptr;
}

FJetAnimRates AJetMovementCore::GetJetCurrentAnimationRates() const
{
    if (JetAnimationInstance.IsValid())
    {
        return JetAnimationInstance.Get()->GetAnimationRates();
    }

    return FJetAnimRates{};
}

UJetAnimConfig* AJetMovementCore::GetJetAnimationConfiguration() const {
    return AnimationConfiguration;
}

FJetAnimRates AJetMovementCore::GetJetLocalAnimationRates() const {
    return AnimationRates;
}

// GET JET PHYSICS RESULT ------ //



FVector AJetMovementCore::GetJetVelocity() const {
    if (!JetMesh) return FVector::ZeroVector;
    return JetMesh->GetComponentVelocity();
}


bool AJetMovementCore::IsJetFlying() const
{
    if (!ChaosWheeledVehicleComponent) return false;

    if (ChaosWheeledVehicleComponent->Wheels.Num() == 0) return false;

    for (const UChaosVehicleWheel* Wheel : ChaosWheeledVehicleComponent->Wheels)
    {
        if (Wheel && !Wheel->IsInAir())
        {
            return false;
        }
    }

    return true;
}


float AJetMovementCore::GetJetForwardSpeed() const
{
    if (!JetMesh) return 0.0f;

    const float ForwardCmPerSec = FVector::DotProduct(JetMesh->GetComponentVelocity(), JetMesh->GetForwardVector());
    return FMath::Max(ForwardCmPerSec, 0.0f);
}

float AJetMovementCore::GetJetCurrentSpeed() const {
    const float speed = JetMesh->GetComponentVelocity().Size();
    return speed;
}

