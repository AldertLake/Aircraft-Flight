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

    DOREPLIFETIME(AJetMovementCore, NetSimMode);
    DOREPLIFETIME(AJetMovementCore, ReplicationState);
}

void AJetMovementCore::SyncClientState(float DeltaTime) {

    // ANGULAR VELOCITY
    if (bSyncLinearVelocity) {
    const FVector NewAngular = bInterpolateAngularVelocity ? FMath::VInterpTo(JetMesh->GetPhysicsAngularVelocityInRadians(), ReplicationState.AngularVelocity, DeltaTime, AngularVelocityInterpSpeed) : ReplicationState.AngularVelocity;
    JetMesh->SetPhysicsAngularVelocityInRadians(NewAngular);}

    // LINEAR VELOCITY
    if (bSyncAngularVelocity) {
    const FVector NewLinear = bInterpolateLinearVelocity ? FMath::VInterpTo(JetMesh->GetPhysicsLinearVelocity(), ReplicationState.LinearVelocity, DeltaTime, LinearVelocityInterpSpeed) : ReplicationState.LinearVelocity;
    JetMesh->SetPhysicsLinearVelocity(NewLinear);}

    // LOCATION
    if (IsLocationErrorExceeded() && bSyncPawnLocation) {
        const FVector NewLocation = bInterpolatePawnRotation ? FMath::VInterpTo(GetActorLocation(), ReplicationState.Location, DeltaTime, LocationInterpSpeed) : ReplicationState.Location;
        SetActorLocation(NewLocation, false, nullptr, ETeleportType::TeleportPhysics);}

    // ROTATION
    if (IsRotationErrorExceeded() && bSyncPawnRotation) {
        const FRotator NewRotation = bInterpolatePawnRotation ? FMath::RInterpTo(GetActorRotation(), ReplicationState.Rotation, DeltaTime, RotationInterpSpeed) : ReplicationState.Rotation;
        SetActorRotation(NewRotation, ETeleportType::TeleportPhysics);}
}

bool AJetMovementCore::IsLocationErrorExceeded()
{
    if (!bPositionReconciliation)
        return true;

    return true;
}


bool AJetMovementCore::IsRotationErrorExceeded() {

    if (!bPositionReconciliation)
        return true;

    return true;

}