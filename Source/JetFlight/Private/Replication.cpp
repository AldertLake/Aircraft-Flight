#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"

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

    DOREPLIFETIME(AJetMovementCore, FlightJetRepMode);
    DOREPLIFETIME(AJetMovementCore, ReplicationState);
}


void AJetMovementCore::ApplySimulatedJetState(float DeltaTime, FJetRepState State) {

    // ANGULAR VELOCITY
    if (bSyncAngularVelocity) {
        const FVector NewAngular = bInterpolateAngularVelocity ? FMath::VInterpTo(JetMesh->GetPhysicsAngularVelocityInRadians(), State.AngularVelocity, DeltaTime, AngularVelocityInterpSpeed) : State.AngularVelocity;
        JetMesh->SetPhysicsAngularVelocityInRadians(NewAngular);
    }

    // LINEAR VELOCITY
    if (bSyncLinearVelocity) {
        const FVector NewLinear = bInterpolateLinearVelocity ? FMath::VInterpTo(JetMesh->GetPhysicsLinearVelocity(), State.LinearVelocity, DeltaTime, LinearVelocityInterpSpeed) : State.LinearVelocity;
        JetMesh->SetPhysicsLinearVelocity(NewLinear);
    }

    // LOCATION
    if (IsLocationErrorExceeded() && bSyncPawnLocation) {
        const FVector NewLocation = bInterpolatePawnRotation ? FMath::VInterpTo(JetMesh->GetComponentLocation(), State.Location, DeltaTime, LocationInterpSpeed) : State.Location;
        JetMesh->SetWorldLocation(NewLocation, false, nullptr, ETeleportType::TeleportPhysics);
    }

    // ROTATION
    if (IsRotationErrorExceeded() && bSyncPawnRotation) {
        const FRotator NewRotation = bInterpolatePawnRotation ? FMath::RInterpTo(JetMesh->GetComponentRotation(), State.Rotation, DeltaTime, RotationInterpSpeed) : State.Rotation;
        JetMesh->SetWorldRotation(NewRotation, false, nullptr, ETeleportType::TeleportPhysics);
    }
}


FJetRepState AJetMovementCore::GetSimulatedJetState() const
{
    const FTransform Transform = JetMesh->GetComponentTransform();

    return {
        Transform.GetLocation(),
        Transform.Rotator(),
        JetMesh->GetPhysicsLinearVelocity(),
        JetMesh->GetPhysicsAngularVelocityInRadians()
    };
}

bool AJetMovementCore::IsLocationErrorExceeded()
{
    if (!bPositionReconciliation)
        return true;

    const FVector Delta = JetMesh->GetComponentLocation() - ReplicationState.Location;

    const float Error = FMath::Sqrt(
        (Delta.X * Delta.X + Delta.Y * Delta.Y + Delta.Z * Delta.Z) / 3.f
    );

    return Error > LocationErrorThreshold;
}

bool AJetMovementCore::IsRotationErrorExceeded()
{
    if (!bPositionReconciliation)
        return true;

    const FRotator Current = JetMesh->GetComponentRotation();
    const FRotator Target = ReplicationState.Rotation;

    const float DPitch = FMath::Abs(FMath::FindDeltaAngleDegrees(Current.Pitch, Target.Pitch));
    const float DYaw = FMath::Abs(FMath::FindDeltaAngleDegrees(Current.Yaw, Target.Yaw));
    const float DRoll = FMath::Abs(FMath::FindDeltaAngleDegrees(Current.Roll, Target.Roll));

    const float Error = FMath::Sqrt(
        (DPitch * DPitch + DYaw * DYaw + DRoll * DRoll) / 3.f
    );

    return Error > RotationErrorThreshold;
}