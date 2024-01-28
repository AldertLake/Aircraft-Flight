#include "JetMovementCore.h"
#include "Net/UnrealNetwork.h"
#include "Components/PrimitiveComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "JetAnimationInstance.h"
#include "FlightWheel.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ChaosVehicleWheel.h"
#include "Kismet/KismetMathLibrary.h"


float AJetMovementCore::GetJetCurrentSpeed() const {
    return Speed;
}

float AJetMovementCore::GetAppliedLift() const {
    return AppliedLift;
}

bool AJetMovementCore::AreFlightWheelsEnabled() const {
    return bIsFlightWheelsEnabled;
}

float AJetMovementCore::GetAltitudeAboveSea() const {

    if (!JetMesh) return 0.f;

    // Z position minus sea level, still in cm (Unreal units)
    float AltitudeUU = JetMesh->GetComponentLocation().Z - SeaLevel;
    return FMath::Max(0.f, AltitudeUU); // clamp to >= 0

}

bool AJetMovementCore::IsJetFlying() const
{
    if (!ChaosRef) return false;

    if (ChaosRef->Wheels.Num() == 0) return false;

    for (const UChaosVehicleWheel* Wheel : ChaosRef->Wheels)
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




void AJetMovementCore::PrintError(FString ErrorText)
{
#if WITH_EDITOR

    if (GEngine && EnableDebugMode)
    {
        GEngine->AddOnScreenDebugMessage(
            -1,
            15.f,
            FColor::Red,
            ErrorText
        );
    }
#endif
}



void AJetMovementCore::PostInitializeComponents()
{
    Super::PostInitializeComponents();

    ChaosRef = Cast<UChaosWheeledVehicleMovementComponent>(GetVehicleMovementComponent());

    JetMesh = GetMesh();


    if (ChaosRef)
    {
        DefaultWheelClasses.Empty();
        for (const FChaosWheelSetup& Setup : ChaosRef->WheelSetups)
        {

            DefaultWheelClasses.Add(Setup.WheelClass);
        }
    }
}

void AJetMovementCore::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);

    // input
    DOREPLIFETIME(AJetMovementCore, Throttle);
    DOREPLIFETIME(AJetMovementCore, YawInput);
    DOREPLIFETIME(AJetMovementCore, RollInput);
    DOREPLIFETIME(AJetMovementCore, PitchInput);
    DOREPLIFETIME(AJetMovementCore, BrakeInput);

    DOREPLIFETIME(AJetMovementCore, JetAnimData);
    DOREPLIFETIME(AJetMovementCore, bIsFlying);
    DOREPLIFETIME(AJetMovementCore, bIsEngineOn);
    DOREPLIFETIME(AJetMovementCore, FlapMode);
    DOREPLIFETIME(AJetMovementCore, CustomFlap);
    DOREPLIFETIME(AJetMovementCore, CameraMode);
    DOREPLIFETIME(AJetMovementCore, bAreWheelsRetracted);
}

AJetMovementCore::AJetMovementCore()
{
    PrimaryActorTick.bCanEverTick = true;
}


void AJetMovementCore::EnableFlightWheels(bool bEnable)
{
    if (bIsFlightWheelsEnabled == bEnable) return;

    if (!ChaosRef) return;

    bIsFlightWheelsEnabled = bEnable;

    UPrimitiveComponent* PrimComp = ChaosRef->UpdatedPrimitive;
    FVector SavedLinearVel = FVector::ZeroVector;
    FVector SavedAngularVel = FVector::ZeroVector;

    if (PrimComp)
    {
        SavedLinearVel = PrimComp->GetPhysicsLinearVelocity();
        SavedAngularVel = PrimComp->GetPhysicsAngularVelocityInDegrees();
    }

    if (DefaultWheelClasses.Num() != ChaosRef->WheelSetups.Num()) return;

    for (int32 i = 0; i < ChaosRef->WheelSetups.Num(); i++)
    {
        if (bEnable)
        {
            ChaosRef->WheelSetups[i].WheelClass = UFlightWheel::StaticClass();
        }
        else
        {
            ChaosRef->WheelSetups[i].WheelClass = DefaultWheelClasses[i];
        }
    }


    ChaosRef->RecreatePhysicsState();

    if (PrimComp)
    {
        PrimComp->SetPhysicsLinearVelocity(SavedLinearVel);
        PrimComp->SetPhysicsAngularVelocityInDegrees(SavedAngularVel);
    }
}

void AJetMovementCore::BeginPlay()
{
    Super::BeginPlay();

    if (ChaosRef && HasAuthority())
    {
        ChaosRef->TorqueControl.Enabled = true;
        ChaosRef->TorqueControl.PitchTorqueScaling = PitchTorque;
        ChaosRef->TorqueControl.RollTorqueScaling = RollTorque;
        ChaosRef->TorqueControl.YawTorqueScaling = YawTorque;
        ChaosRef->TorqueControl.RotationDamping = RotationDamping; //0.02 defaul but agile
    }

    if (JetMesh)
    {

        MaxLiftForce = JetMesh->GetMass() * MaxLiftAcceleration * 100.0f;

        JetAnimationInstance = Cast<UJetAnimationInstance>(JetMesh->GetAnimInstance());

        if (!JetAnimationInstance.IsValid())
        {
            PrintError("Error: Your Animation Instance Is Not A Child Of UJetAnimationInstance. Please Reparent Your Animation Instance & Follow The Documentation!");
        }

        if (!bReplicates)
        {
            JetMesh->SetSimulatePhysics(true);
            JetMesh->SetEnableGravity(true);
        }
        else
        {
            if (SimulatePhysicsIn == EPhysRepMode::Server)
            {
                JetMesh->SetSimulatePhysics(bKeepSimulationEnabled);

                if (HasAuthority())
                {
                    JetMesh->SetSimulatePhysics(true);
                }
            }
            else if (SimulatePhysicsIn == EPhysRepMode::Local)
            {
                JetMesh->SetSimulatePhysics(true);
            }
        }

    }
}

void AJetMovementCore::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);

    /*
    if (!bIsEngineOn) return;

    if (!bReplicates)
    {
        ApplyJetPhysics();
    }
    else
    {
        if (SimulatePhysicsIn == EPhysRepMode::Server)
        {
            if (HasAuthority())
            {
                ApplyJetPhysics();
            }
            else
            {
                return;
            }
        }
        else if (SimulatePhysicsIn == EPhysRepMode::Local)
        {
            if (IsLocallyControlled() || HasAuthority())
            {
                ApplyJetPhysics();
            }
        }
    }
    */

}


void AJetMovementCore::ApplyJetPhysics()
{
    bIsFlying = IsJetFlying();
    Speed = JetMesh->GetComponentVelocity().Size();
    ApplyThrustForce(Throttle);
    AOA = GetAngleOfAttack();
    ApplyLiftForce();
    ApplyDragForce();
}

float AJetMovementCore::CalculateThrustForce(float Acceleration)
{
    if (!JetMesh) return 0.0f;
    return JetMesh->GetMass() * Acceleration * 100.0f;
}

void AJetMovementCore::ApplyThrustForce(float ThrottleInput)
{
    if (!JetMesh) return;

    FVector ForceVector = JetMesh->GetForwardVector() * CalculateThrustForce(ThrustPower) * ThrottleInput;

    FVector ForceLocation = JetMesh->GetSkeletalCenterOfMass();

    JetMesh->AddForceAtLocation(ForceVector, ForceLocation, FName(JetBodyBone));
}

float AJetMovementCore::GetAngleOfAttack()
{
    if (!JetMesh) return 0.0f;

    FVector Vel = JetMesh->GetComponentVelocity();

    if (Vel.SizeSquared() < 1.0f) return 0.0f;

    FVector Vn = Vel.GetSafeNormal();
    FVector Fwd = JetMesh->GetForwardVector();
    FVector Up = JetMesh->GetUpVector();
    FVector Right = JetMesh->GetRightVector();

    float Dot = FVector::DotProduct(Fwd, Vn);
    float AngleDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(Dot, -1.0f, 1.0f)));

    float UpDot = FVector::DotProduct(Vn, Up);

    float Sign = (UpDot < 0.0f) ? 1.0f : -1.0f;

    return AngleDeg * Sign;
}

float AJetMovementCore::CalculateLiftForce(UCurveFloat* Curve)
{
    if (!Curve)
    {
        PrintError("Cannot Calculate Lift Cuz Curve is null!");
        return 0.0f;
    }

    float PoweredSpeed = FMath::Pow(Speed, 2.0f);

    float LiftMultiplier = (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps.LiftProperties.LiftMultiplier :
                           (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps.LiftProperties.LiftMultiplier :
                           FlapsEffectsOnJet.Custom.LiftProperties.LiftMultiplier * CustomFlap;

    float CalculatedVal = (PoweredSpeed / 100.0f) * LiftMultiplier;

    float ClampedVal = FMath::Clamp(CalculatedVal, 0.0f, MaxLiftForce);

    float CurveVal = Curve->GetFloatValue(AOA) * ClampedVal;

    return CurveVal;
}

void AJetMovementCore::ApplyLiftForce()
{
    if (!JetMesh) return;

    UCurveFloat* LiftCurve = (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps.LiftProperties.LiftCurve :
                             (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps.LiftProperties.LiftCurve :
                             FlapsEffectsOnJet.Custom.LiftProperties.LiftCurve;

    float LiftForceResult = CalculateLiftForce(LiftCurve);
    AppliedLift = LiftForceResult; // for test n debug shit

    FVector ForceVector = JetMesh->GetUpVector() * LiftForceResult;
    FVector ForceLocation = JetMesh->GetSkeletalCenterOfMass();
    JetMesh->AddForceAtLocation(ForceVector, ForceLocation, FName(JetBodyBone));
}

void AJetMovementCore::ApplyDragForce()
{
    if (!JetMesh) return;

    FVector VelocitySpeed = JetMesh->GetComponentVelocity() * -1 * FMath::Pow(Speed / 100.0f, 2.0f);

    const FDragSettings& Drag =
        (FlapMode == EFlapMode::FlapRetracted) ? FlapsEffectsOnJet.RetractedFlaps.DragProperties :
        (FlapMode == EFlapMode::FlapExtended) ? FlapsEffectsOnJet.ExtandedFlaps.DragProperties :
        FlapsEffectsOnJet.Custom.DragProperties;

    float MinDrag = (FlapMode == EFlapMode::FlapCustom) ? Drag.MinDragCoefficient * CustomFlap : Drag.MinDragCoefficient;
    float MaxDrag = (FlapMode == EFlapMode::FlapCustom) ? Drag.MaxDragCoefficient * CustomFlap : Drag.MaxDragCoefficient;

    float CurrentDragCoeff = FMath::Lerp(MinDrag, MaxDrag, Throttle);

    FVector ForceVector = VelocitySpeed * CurrentDragCoeff;

    FVector ForceLocation = JetMesh->GetSkeletalCenterOfMass();

    JetMesh->AddForceAtLocation(ForceVector, ForceLocation, FName(JetBodyBone));
}





