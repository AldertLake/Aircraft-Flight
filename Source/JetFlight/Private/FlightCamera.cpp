#include "FlightCamera.h"
#include "JetMovementCore.h"
#include "Camera/CameraComponent.h"
#include "GameFramework/SpringArmComponent.h"
#include "Kismet/KismetMathLibrary.h"
#include "Engine/Engine.h"
#include "GameFramework/Actor.h"

UFlightCamera::UFlightCamera()
{
    PrimaryComponentTick.bCanEverTick = false;
}

void UFlightCamera::BeginPlay()
{
    Super::BeginPlay();

    JetPawn = Cast<AJetMovementCore>(GetOwner());
    if (!JetPawn)
    {
        UE_LOG(LogTemp, Error, TEXT("[FlightCamera] Owner is not AJetMovementCore - component disabled."));
        SetComponentTickEnabled(false);
        return;
    }

    ResolveNamedComponents();

    if (!FirstPersonCamera || !ThirdPersonCamera)
    {
        UE_LOG(LogTemp, Error, TEXT("[FlightCamera] Could not resolve cameras by name (%s / %s)."),
            *FirstPersonCameraName.ToString(), *ThirdPersonCameraName.ToString());
        SetComponentTickEnabled(false);
        return;
    }

    // Ensure the selected camera is active initially
    const bool bFP = (CameraMode == ECameraMode::FirstPerson);
    FirstPersonCamera->SetActive(bFP);
    ThirdPersonCamera->SetActive(!bFP);

    // Initialize offsets from current pawn+camera orientation
    {
        // source rotation (use springarm if TP and found)
        USceneComponent* Source = nullptr;
        if (CameraMode == ECameraMode::ThirdPerson && ThirdPersonSpringArm)
            Source = ThirdPersonSpringArm;
        else
            Source = (CameraMode == ECameraMode::FirstPerson) ? (USceneComponent*)FirstPersonCamera : (USceneComponent*)ThirdPersonCamera;

        if (Source)
        {
            const FRotator SourceRot = Source->GetComponentRotation();
            const FRotator PawnRot = JetPawn->GetActorRotation();
            const FRotator Rel = UKismetMathLibrary::NormalizedDeltaRotator(SourceRot, PawnRot);
            CameraYaw = Rel.Yaw;
            CameraPitch = Rel.Pitch;
        }
    }
}

void UFlightCamera::ResolveNamedComponents()
{
    FirstPersonCamera = nullptr;
    ThirdPersonCamera = nullptr;
    ThirdPersonSpringArm = nullptr;

    if (!JetPawn) return;

    // find camera components
    TArray<UCameraComponent*> Cameras;
    JetPawn->GetComponents<UCameraComponent>(Cameras);
    for (UCameraComponent* Cam : Cameras)
    {
        if (!Cam) continue;
        const FName N = Cam->GetFName();
        if (N == FirstPersonCameraName) FirstPersonCamera = Cam;
        else if (N == ThirdPersonCameraName) ThirdPersonCamera = Cam;
    }

    // find spring arm by name
    TArray<USpringArmComponent*> Arms;
    JetPawn->GetComponents<USpringArmComponent>(Arms);
    for (USpringArmComponent* Arm : Arms)
    {
        if (!Arm) continue;
        if (Arm->GetFName() == ThirdPersonSpringArmName)
        {
            ThirdPersonSpringArm = Arm;
            break;
        }
    }

    // if spring arm exists but camera not set, try to find a camera child
    if (ThirdPersonSpringArm && !ThirdPersonCamera)
    {
        TArray<USceneComponent*> Children;
        ThirdPersonSpringArm->GetChildrenComponents(false, Children);
        for (USceneComponent* C : Children)
        {
            if (UCameraComponent* Cam = Cast<UCameraComponent>(C))
            {
                ThirdPersonCamera = Cam;
                break;
            }
        }
    }
}

void UFlightCamera::SetCameraMode(ECameraMode NewMode, bool bNotify /*= true*/)
{
    CameraMode = NewMode;

    const bool bFP = (CameraMode == ECameraMode::FirstPerson);
    if (FirstPersonCamera) FirstPersonCamera->SetActive(bFP);
    if (ThirdPersonCamera) ThirdPersonCamera->SetActive(!bFP);

    // no event system here per your "simple" request; leaving bNotify parameter for compatibility
}

void UFlightCamera::ApplyTargetRotation(const FRotator& TargetWorldRot, float DeltaSeconds)
{
    if (!JetPawn) return;

    // If third-person and we have a spring arm -> set relative rotation on arm
    if (CameraMode == ECameraMode::ThirdPerson && ThirdPersonSpringArm)
    {
        const FRotator CurrentRel = ThirdPersonSpringArm->GetRelativeRotation();
        const FRotator DesiredRel = UKismetMathLibrary::NormalizedDeltaRotator(TargetWorldRot, JetPawn->GetActorRotation());
        // simple immediate set (no smoothing). If you want smoothing add FMath::RInterpTo here.
        ThirdPersonSpringArm->SetRelativeRotation(DesiredRel);
        return;
    }

    // Otherwise (first-person or no spring arm) apply world rotation to the active camera directly
    UCameraComponent* ActiveCam = (CameraMode == ECameraMode::FirstPerson) ? FirstPersonCamera : ThirdPersonCamera;
    if (!ActiveCam) return;

    ActiveCam->SetWorldRotation(TargetWorldRot);
}

void UFlightCamera::MoveCamera(float InputX, float InputY)
{
    if (!JetPawn)
    {
        UE_LOG(LogTemp, Warning, TEXT("[FlightCamera] MoveCamera called but JetPawn null."));
        return;
    }

    // accumulate offsets (these are offsets relative to pawn rotation)
    CameraYaw += InputX;
    CameraPitch += InputY;

    // apply clamps per-mode
    if (CameraMode == ECameraMode::FirstPerson)
    {
        CameraYaw = FMath::Clamp(CameraYaw, FirstPersonYawMin, FirstPersonYawMax);
        CameraPitch = FMath::Clamp(CameraPitch, FirstPersonPitchMin, FirstPersonPitchMax);
    }
    else
    {
        CameraYaw = FMath::Clamp(CameraYaw, ThirdPersonYawMin, ThirdPersonYawMax);
        CameraPitch = FMath::Clamp(CameraPitch, ThirdPersonPitchMin, ThirdPersonPitchMax);
    }

    // build TargetWorld rotation from pawn + offsets
    const FRotator PawnRot = JetPawn->GetActorRotation();

    FRotator TargetWorld;
    TargetWorld.Pitch = PawnRot.Pitch + CameraPitch;
    TargetWorld.Yaw = PawnRot.Yaw + CameraYaw;

    // roll: if bSkipRollRotation -> inverse pawn roll; else follow pawn roll
    const float PawnRoll = PawnRot.Roll;
    TargetWorld.Roll = bSkipRollRotation ? -PawnRoll : PawnRoll;

    // apply rotation (spring arm or camera)
    ApplyTargetRotation(TargetWorld, GetWorld() ? GetWorld()->GetDeltaSeconds() : 0.0f);
}
