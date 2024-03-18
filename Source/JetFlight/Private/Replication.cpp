#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"
#include "Components/PrimitiveComponent.h"

float AJetMovementCore::ComputeLocationError(const FVector& CurrentLocation, const FVector& ReplicatedLocation) const
{
    return FVector::Dist(CurrentLocation, ReplicatedLocation);
}

float AJetMovementCore::ComputeRotationErrorDeg(const FRotator& CurrentRotation, const FRotator& ReplicatedRotation) const
{
    const FQuat A = CurrentRotation.Quaternion();
    const FQuat B = ReplicatedRotation.Quaternion();
    return FMath::RadiansToDegrees(A.AngularDistance(B));
}

static float GetInterpSpeedOrFallback(float PerChannelSpeed, float FallbackSpeed)
{
    if (PerChannelSpeed > 0.0f) return PerChannelSpeed;
    return FMath::Max(0.0f, FallbackSpeed);
}

void AJetMovementCore::ApplyReplicatedPhysicsState(const FJetRepState& State, float DeltaTime, bool bApplyLocationRotation)
{
    if (!JetMesh) return;

    const float LinSpeed = GetInterpSpeedOrFallback(LinearVelocityInterpSpeed, ReplicationInterpSpeed);
    const float AngSpeed = GetInterpSpeedOrFallback(AngularVelocityInterpSpeed, ReplicationInterpSpeed);
    const float LocSpeed = GetInterpSpeedOrFallback(LocationInterpSpeed, ReplicationInterpSpeed);
    const float RotSpeed = GetInterpSpeedOrFallback(RotationInterpSpeed, ReplicationInterpSpeed);

    // Linear velocity (always)
    if (LinSpeed > 0.0f)
    {
        const FVector NewLinearVel = FMath::VInterpTo(
            JetMesh->GetPhysicsLinearVelocity(),
            State.LinearVelocity,
            DeltaTime,
            LinSpeed
        );
        JetMesh->SetPhysicsLinearVelocity(NewLinearVel);
    }
    else
    {
        JetMesh->SetPhysicsLinearVelocity(State.LinearVelocity);
    }

    // Angular velocity (always, radians/sec)
    if (AngSpeed > 0.0f)
    {
        const FVector NewAngularVel = FMath::VInterpTo(
            JetMesh->GetPhysicsAngularVelocityInRadians(),
            State.AngularVelocity,
            DeltaTime,
            AngSpeed
        );
        JetMesh->SetPhysicsAngularVelocityInRadians(NewAngularVel);
    }
    else
    {
        JetMesh->SetPhysicsAngularVelocityInRadians(State.AngularVelocity);
    }

    if (!bApplyLocationRotation)
    {
        return;
    }

    const FVector NewLocation = (LocSpeed > 0.0f)
        ? FMath::VInterpTo(JetMesh->GetComponentLocation(), State.Location, DeltaTime, LocSpeed)
        : State.Location;

    const FRotator NewRotation = (RotSpeed > 0.0f)
        ? FMath::RInterpTo(JetMesh->GetComponentRotation(), State.Rotation, DeltaTime, RotSpeed)
        : State.Rotation;

    JetMesh->SetWorldLocationAndRotation(NewLocation, NewRotation, false, nullptr, ETeleportType::TeleportPhysics);
}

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

    bool bApplyLocRot = true;
    if (bUseErrorMargin)
    {
        const float LocError = ComputeLocationError(JetMesh->GetComponentLocation(), ReplicationState.Location);
        const float RotError = ComputeRotationErrorDeg(JetMesh->GetComponentRotation(), ReplicationState.Rotation);

        bApplyLocRot = (LocError > MaxLocationError) || (RotError > MaxRotationError);

        if (bApplyLocRot && HasAuthority())
        {
            const float CurrentError = FMath::Max(LocError, RotError);
            OnErrorMarginExceeded(CurrentError);
        }
    }

    ApplyReplicatedPhysicsState(ReplicationState, DeltaTime, bApplyLocRot);
}


void AJetMovementCore::CaptureServerState()
{

    ReplicationState.Location = JetMesh->GetComponentLocation();
    ReplicationState.Rotation = JetMesh->GetComponentRotation();

    ReplicationState.LinearVelocity = JetMesh->GetPhysicsLinearVelocity();
    ReplicationState.AngularVelocity = JetMesh->GetPhysicsAngularVelocityInRadians();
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
    ClientState.LinearVelocity = JetMesh->GetPhysicsLinearVelocity();
    ClientState.AngularVelocity = JetMesh->GetPhysicsAngularVelocityInRadians();

    Server_ReceiveClientState(ClientState);
}

void AJetMovementCore::Server_ReceiveClientState_Implementation(const FJetRepState& ClientState)
{
    // Trust-based mode: server relays state to everyone via replication.
    ReplicationState = ClientState;

    // Also update server's own view of the mesh when it isn't simulating this pawn.
    if (JetMesh)
    {
        bool bApplyLocRot = true;
        if (bUseErrorMargin)
        {
            const float LocError = ComputeLocationError(JetMesh->GetComponentLocation(), ClientState.Location);
            const float RotError = ComputeRotationErrorDeg(JetMesh->GetComponentRotation(), ClientState.Rotation);
            bApplyLocRot = (LocError > MaxLocationError) || (RotError > MaxRotationError);

            if (bApplyLocRot)
            {
                const float CurrentError = FMath::Max(LocError, RotError);
                OnErrorMarginExceeded(CurrentError);
            }
        }

        // In client-authoritative mode, server applies immediately (DeltaTime not meaningful in RPC).
        ApplyReplicatedPhysicsState(ClientState, 0.0f, bUseErrorMargin ? bApplyLocRot : true);
    }
}