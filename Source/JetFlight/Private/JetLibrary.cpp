// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

//THIS FILE IS USED TO DEFINE STATIC FUNCTIONS 
//RETURNING A SPECIFIC DATA OR STATE ABOUT THE JET

#include "JetAircraftPawn.h"
#include "JetAnimationInstance.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "PhysicsProxy/SingleParticlePhysicsProxy.h"
//#include "Chaos/PhysicsSolver.h"
#include "Physics/PhysicsInterfaceCore.h"
#include "PBDRigidsSolver.h"

// DEBUG FUNCTIONS ------ //

void AJetAircraftPawn::PrintError(FString ErrorText)
{
#if WITH_EDITOR
    if (GEngine && bEnableDebugMode)
    {
        GEngine->AddOnScreenDebugMessage(-1, 15.f, FColor::Red, ErrorText);
    }
#endif
}

void AJetAircraftPawn::DrawJetDebugUI()
{
#if WITH_EDITOR
    if (!bEnableDebugMode || !GEngine) return;
    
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

UJetAircraftConfigComponent* AJetAircraftPawn::GetVehicleMovementComponent() const
{
    if (JetAircraftConfigComponent)
    {
        return JetAircraftConfigComponent;
    }

    const_cast<AJetAircraftPawn*>(this)->PrintError(TEXT("JetAircraftConfigComponent Is Not Valid !"));
    return nullptr;
}



UJetAnimationInstance* AJetAircraftPawn::GetJetAnimationInstance() const
{
    if (JetAnimationInstance)
    {
        return JetAnimationInstance.Get();
    }

    const_cast<AJetAircraftPawn*>(this)->PrintError(TEXT("Jet Animation Instance Is Not Valid !"));
    return nullptr;
}

USkeletalMeshComponent* AJetAircraftPawn::GetJetMesh() const
{
    if (Mesh)
    {
        return Mesh;
    }

    const_cast<AJetAircraftPawn*>(this)->PrintError(TEXT("Jet Mesh Component Is Not Valid !"));
    return nullptr;
}

FJetAnimRates AJetAircraftPawn::GetJetCurrentAnimationRates() const
{
    if (JetAnimationInstance)
    {
        return JetAnimationInstance.Get()->GetAnimationRates();
    }

    return FJetAnimRates{};
}

UJetAnimConfig* AJetAircraftPawn::GetJetAnimationConfiguration() const {
    return GetVehicleMovementComponent() ? GetVehicleMovementComponent()->AnimationConfiguration : nullptr;
}

UJetFlightConfig* AJetAircraftPawn::GetFlightConfiguration() const
{
    if (auto* VMC = GetVehicleMovementComponent())
    {
        if (VMC->FlightConfiguration)
        {
            return VMC->FlightConfiguration;
        }
    }

    const_cast<AJetAircraftPawn*>(this)->PrintError(TEXT("FlightConfiguration Asset Is Not Valid !"));
    return nullptr;
}


void AJetAircraftPawn::SetFlightConfiguration(UJetFlightConfig* Configuration, bool bPhysicsThread)
{
    if (Configuration)
    {
        if (auto* VMC = GetVehicleMovementComponent())
        {
            VMC->FlightConfiguration = Configuration;
        }
        CachedFlightConfiguration = Configuration->FlightConfiguration;
        
        if (bPhysicsThread)
        {
            if (!PhysicsJetAsync) 
            {
                PrintError(TEXT("Physics Thread Is Undefined/Expired, Maybe you did recreat physics without updating refference."));
                return;
            }

            CachedFlightConfiguration.ApplyFlightModelPreset();

            if (auto* AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
            {
                AsyncInput->Configuration = CachedFlightConfiguration;
            }

            // Re-sync the Chaos particle's inertia tensor and max speed cap.
            // OnPostInitialize_Internal only runs once (at registration) so it won't
            // automatically pick up a new MoI or VNE from an aircraft swap at runtime.
            // We call SetI/SetInvI/SetMaxLinearSpeedSq on the physics thread directly
            // by posting a lambda to the physics scene's command queue.
            if (UWorld* World = GetWorld())
            {
                if (FPhysScene* PhysScene = World->GetPhysicsScene())
                {
                    if (Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver())
                    {
                        // Capture by value — lambda executes on physics thread after this frame.
                        const float Ixx_UE = CachedFlightConfiguration.MomentOfInertia_Roll  * 10000.f;
                        const float Iyy_UE = CachedFlightConfiguration.MomentOfInertia_Pitch * 10000.f;
                        const float Izz_UE = CachedFlightConfiguration.MomentOfInertia_Yaw   * 10000.f;
                        const float MaxCms = CachedFlightConfiguration.VNE_Speed * 100.f * 4.f;
                        Chaos::FPBDRigidParticleHandle* Particle = PhysicsJetAsync->GetRigidParticle_External();

                        Solver->EnqueueCommandImmediate([Particle, Ixx_UE, Iyy_UE, Izz_UE, MaxCms]()
                        {
                            if (!Particle) return;
                            using FCR = Chaos::FRealSingle;
                            const FCR Ixx = static_cast<FCR>(Ixx_UE);
                            const FCR Iyy = static_cast<FCR>(Iyy_UE);
                            const FCR Izz = static_cast<FCR>(Izz_UE);
                            // TVec3 diagonal form — same API as OnPostInitialize_Internal.
                            Particle->SetI   (Chaos::TVec3<FCR>(Ixx,       Iyy,       Izz));
                            Particle->SetInvI(Chaos::TVec3<FCR>(1.f / Ixx, 1.f / Iyy, 1.f / Izz));
                            const FCR MaxSpeedSq = static_cast<FCR>(MaxCms * MaxCms);
                            Particle->SetMaxLinearSpeedSq(MaxSpeedSq);
                        });
                    }
                }
            }
        }
    }
    else { PrintError(TEXT("Tried to set an invalid FlightConfiguration asset !")); }

}

void AJetAircraftPawn::RecreateJetPhysics() {
    if (!GetVehicleMovementComponent()) return;
    if (!GetJetMesh()) return;

    UPrimitiveComponent* PrimComp = GetVehicleMovementComponent()->UpdatedPrimitive;

    //Save current velocities so the aircraft doesn't freeze mid-flight
    FVector SavedLinearVel = FVector::ZeroVector;
    FVector SavedAngularVel = FVector::ZeroVector;

    if (PrimComp)
    {
        SavedLinearVel = PrimComp->GetPhysicsLinearVelocity();
        SavedAngularVel = PrimComp->GetPhysicsAngularVelocityInDegrees();
    }

    //Invalidate the physics handle before recreation to avoid stale pointer access
    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->PhysicsObject = nullptr;
    }

    //Recreate the physics state
    GetVehicleMovementComponent()->RecreatePhysicsState();

    //Restore velocities
    if (PrimComp)
    {
        PrimComp->SetPhysicsLinearVelocity(SavedLinearVel);
        PrimComp->SetPhysicsAngularVelocityInDegrees(SavedAngularVel);
    }

    // 5. Rebind the new physics object handle to the existing callback
    if (PhysicsJetAsync && GetJetMesh())
    {
        PhysicsJetAsync->PhysicsObject = GetJetMesh()->GetPhysicsObjectByName(NAME_None);
    }

    //Re-push the current flight configuration to the physics thread
    UJetFlightConfig* CurrentConfig = GetVehicleMovementComponent() ? GetVehicleMovementComponent()->FlightConfiguration : nullptr;
    SetFlightConfiguration(CurrentConfig, true);
}

FJetAnimRates AJetAircraftPawn::GetJetLocalAnimationRates() const {
    return AnimationRates;
}


bool AJetAircraftPawn::IsJetFlying() const {
#if WITH_CHAOS_VEHICLE
    const auto* VMC = GetVehicleMovementComponent();
    if (!VMC || VMC->Wheels.Num() == 0) return false;

    for (const UChaosVehicleWheel* Wheel : VMC->Wheels)
    {
        if (Wheel && !Wheel->IsInAir())
        {
            return false;
        }
    }

    return true;
#else
    return false;
#endif

}
