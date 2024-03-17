#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"
#include "Components/PrimitiveComponent.h"

void AJetMovementCore::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(AJetMovementCore, TargetThrottle);
    DOREPLIFETIME(AJetMovementCore, ThrottleInput);
    DOREPLIFETIME(AJetMovementCore, YawInput);
    DOREPLIFETIME(AJetMovementCore, RollInput);
    DOREPLIFETIME(AJetMovementCore, PitchInput);
    DOREPLIFETIME(AJetMovementCore, AirBrakeInput);
    DOREPLIFETIME(AJetMovementCore, AnimationRates);
    DOREPLIFETIME(AJetMovementCore, bIsEngineOn);
    DOREPLIFETIME(AJetMovementCore, FlapsState);
    DOREPLIFETIME(AJetMovementCore, bAreWheelsRetracted);
    DOREPLIFETIME(AJetMovementCore, FlightOutput);

    DOREPLIFETIME(AJetMovementCore, ReplicationState);
}


void AJetMovementCore::MoveSimulatedClient(float DeltaTime)
{

    // Linear velocity
    FVector NewLinearVel = FMath::VInterpTo(
        JetMesh->GetPhysicsLinearVelocity(),
        ReplicationState.LinearVelocity,
        DeltaTime,
        ReplicationInterpSpeed
    );
    JetMesh->SetPhysicsLinearVelocity(NewLinearVel);

    // Angular velocity
    FVector NewAngularVel = FMath::VInterpTo(
        JetMesh->GetPhysicsAngularVelocityInDegrees(),
        ReplicationState.AngularVelocity,
        DeltaTime,
        ReplicationInterpSpeed
    );
    JetMesh->SetPhysicsAngularVelocityInDegrees(NewAngularVel);

    // Location
    FVector NewLocation = FMath::VInterpTo(
        JetMesh->GetComponentLocation(),
        ReplicationState.Location,
        DeltaTime,
        ReplicationInterpSpeed
    );

    // Rotation
    FRotator NewRotation = FMath::RInterpTo(
        JetMesh->GetComponentRotation(),
        ReplicationState.Rotation,
        DeltaTime,
        ReplicationInterpSpeed
    );

    JetMesh->SetWorldLocationAndRotation(NewLocation, NewRotation, false, nullptr, ETeleportType::TeleportPhysics);
}


void AJetMovementCore::CaptureServerState()
{

    ReplicationState.Location = JetMesh->GetComponentLocation();
    ReplicationState.Rotation = JetMesh->GetComponentRotation();

    ReplicationState.LinearVelocity = JetMesh->GetPhysicsLinearVelocity();
    ReplicationState.AngularVelocity = JetMesh->GetPhysicsAngularVelocityInDegrees();
}