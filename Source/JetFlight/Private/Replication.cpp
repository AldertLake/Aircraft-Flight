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

    DOREPLIFETIME(AJetMovementCore, NetSimMode);
    DOREPLIFETIME(AJetMovementCore, ReplicationState);
}


void AJetMovementCore::MoveSimulatedClient(float DeltaTime)
{
    if (!JetMesh) return;

    // Remote proxies: keep it smooth and avoid fighting Chaos.
    const float Speed = FMath::Max(0.0f, ReplicationInterpSpeed);

    // Linear velocity
    FVector NewLinearVel = FMath::VInterpTo(
        JetMesh->GetPhysicsLinearVelocity(),
        ReplicationState.LinearVelocity,
        DeltaTime,
        Speed
    );
    JetMesh->SetPhysicsLinearVelocity(NewLinearVel);

    // Angular velocity
    FVector NewAngularVel = FMath::VInterpTo(
        JetMesh->GetPhysicsAngularVelocityInRadians(),
        ReplicationState.AngularVelocity,
        DeltaTime,
        Speed
    );
    JetMesh->SetPhysicsAngularVelocityInRadians(NewAngularVel);

    const FVector NewLocation = FMath::VInterpTo(
        JetMesh->GetComponentLocation(),
        ReplicationState.Location,
        DeltaTime,
        Speed
    );

    const FRotator NewRotation = FMath::RInterpTo(
        JetMesh->GetComponentRotation(),
        ReplicationState.Rotation,
        DeltaTime,
        Speed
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

void AJetMovementCore::SendClientStateToServer(float DeltaTime)
{
    if (ClientStateSendRateHz <= 0.0f) return;

    ClientStateSendAccumulator += DeltaTime;
    const float Interval = 1.0f / FMath::Max(1.0f, ClientStateSendRateHz);
    if (ClientStateSendAccumulator < Interval) return;
    ClientStateSendAccumulator = 0.0f;

    if (!JetMesh) return;

    FJetRepState ClientState;
    ClientState.Location = JetMesh->GetComponentLocation();
    ClientState.Rotation = JetMesh->GetComponentRotation();
    ClientState.LinearVelocity = JetMesh->GetComponentVelocity();
    ClientState.AngularVelocity = JetMesh->GetPhysicsAngularVelocityInDegrees();

    Server_ReceiveClientState(ClientState);
}

void AJetMovementCore::Server_ReceiveClientState_Implementation(const FJetRepState& ClientState)
{
    // Trust-based mode: server relays state to everyone via replication.
    ReplicationState = ClientState;

    // Also update server's own view of the mesh when it isn't simulating this pawn.
    if (JetMesh)
    {
        JetMesh->SetWorldLocationAndRotation(ClientState.Location, ClientState.Rotation, false, nullptr, ETeleportType::TeleportPhysics);

        // Keep velocities in sync for anyone doing effects from velocity on server.
        if (JetMesh->IsSimulatingPhysics())
        {
            JetMesh->SetPhysicsLinearVelocity(ClientState.LinearVelocity);
            JetMesh->SetPhysicsAngularVelocityInDegrees(ClientState.AngularVelocity);
        }
    }
}