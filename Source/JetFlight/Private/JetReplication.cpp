#include "JetAircraftPawn.h"
#include "Net/UnrealNetwork.h"

void AJetAircraftPawn::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    DOREPLIFETIME(AJetAircraftPawn, PlayerInput);


    DOREPLIFETIME(AJetAircraftPawn, AnimationRates);

    DOREPLIFETIME(AJetAircraftPawn, FlightJetRepMode);
    DOREPLIFETIME(AJetAircraftPawn, ReplicationState);
}


void AJetAircraftPawn::ApplySimulatedJetState(float DeltaTime, FJetRepState State) {

    // ANGULAR VELOCITY
    if (bSyncAngularVelocity) {
        const FVector NewAngular = bInterpolateAngularVelocity ? FMath::VInterpTo(Mesh->GetPhysicsAngularVelocityInRadians(), State.AngularVelocity, DeltaTime, AngularVelocityInterpSpeed) : State.AngularVelocity;
        Mesh->SetPhysicsAngularVelocityInRadians(NewAngular);
    }

    // LINEAR VELOCITY
    if (bSyncLinearVelocity) {
        const FVector NewLinear = bInterpolateLinearVelocity ? FMath::VInterpTo(Mesh->GetPhysicsLinearVelocity(), State.LinearVelocity, DeltaTime, LinearVelocityInterpSpeed) : State.LinearVelocity;
        Mesh->SetPhysicsLinearVelocity(NewLinear);
    }

    // LOCATION
    if (IsLocationErrorExceeded() && bSyncPawnLocation) {
        const FVector NewLocation = bInterpolatePawnRotation ? FMath::VInterpTo(Mesh->GetComponentLocation(), State.Location, DeltaTime, LocationInterpSpeed) : State.Location;
        Mesh->SetWorldLocation(NewLocation, false, nullptr, ETeleportType::TeleportPhysics);
    }

    // ROTATION
    if (IsRotationErrorExceeded() && bSyncPawnRotation) {
        const FRotator NewRotation = bInterpolatePawnRotation ? FMath::RInterpTo(Mesh->GetComponentRotation(), State.Rotation, DeltaTime, RotationInterpSpeed) : State.Rotation;
        Mesh->SetWorldRotation(NewRotation, false, nullptr, ETeleportType::TeleportPhysics);
    }
}


FJetRepState AJetAircraftPawn::GetSimulatedJetState() const
{
    const FTransform Transform = Mesh->GetComponentTransform();

    return {
        Transform.GetLocation(),
        Transform.Rotator(),
        Mesh->GetPhysicsLinearVelocity(),
        Mesh->GetPhysicsAngularVelocityInRadians()
    };
}

bool AJetAircraftPawn::IsLocationErrorExceeded()
{
    if (!bPositionReconciliation)
        return true;

    const FVector Delta = Mesh->GetComponentLocation() - ReplicationState.Location;

    const float Error = FMath::Sqrt(
        (Delta.X * Delta.X + Delta.Y * Delta.Y + Delta.Z * Delta.Z) / 3.f
    );

    return Error > LocationErrorThreshold;
}

bool AJetAircraftPawn::IsRotationErrorExceeded()
{
    if (!bPositionReconciliation)
        return true;

    const FRotator Current = Mesh->GetComponentRotation();
    const FRotator Target = ReplicationState.Rotation;

    const float DPitch = FMath::Abs(FMath::FindDeltaAngleDegrees(Current.Pitch, Target.Pitch));
    const float DYaw = FMath::Abs(FMath::FindDeltaAngleDegrees(Current.Yaw, Target.Yaw));
    const float DRoll = FMath::Abs(FMath::FindDeltaAngleDegrees(Current.Roll, Target.Roll));

    const float Error = FMath::Sqrt(
        (DPitch * DPitch + DYaw * DYaw + DRoll * DRoll) / 3.f
    );

    return Error > RotationErrorThreshold;
}