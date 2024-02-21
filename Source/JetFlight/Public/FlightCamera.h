#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "FlightCamera.generated.h"

UENUM(BlueprintType)
enum class ECameraMode : uint8
{
    FirstPerson UMETA(DisplayName = "First Person"),
    ThirdPerson UMETA(DisplayName = "Third Person")
};

class AJetMovementCore;
class UCameraComponent;
class USpringArmComponent;

UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class JETFLIGHT_API UFlightCamera : public UActorComponent
{
    GENERATED_BODY()

public:
    UFlightCamera();

    // Names (designer types the actual component names present on the pawn)
    UPROPERTY(EditAnywhere, Category = "Camera|Names")
    FName FirstPersonCameraName = FName(TEXT("First_Person_Camera"));

    UPROPERTY(EditAnywhere, Category = "Camera|Names")
    FName ThirdPersonCameraName = FName(TEXT("Third_Person_Camera"));

    UPROPERTY(EditAnywhere, Category = "Camera|Names")
    FName ThirdPersonSpringArmName = FName(TEXT("ThirdPerson_SpringArm"));

    // Mode
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Camera")
    ECameraMode CameraMode = ECameraMode::ThirdPerson;

    // Per-camera clamps (offsets applied relative to pawn)
    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "FP Pitch Min"))
    float FirstPersonPitchMin = -89.0f;
    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "FP Pitch Max"))
    float FirstPersonPitchMax = 89.0f;
    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "FP Yaw Min"))
    float FirstPersonYawMin = -180.0f;
    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "FP Yaw Max"))
    float FirstPersonYawMax = 180.0f;

    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "TP Pitch Min"))
    float ThirdPersonPitchMin = -60.0f;
    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "TP Pitch Max"))
    float ThirdPersonPitchMax = 30.0f;
    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "TP Yaw Min"))
    float ThirdPersonYawMin = -180.0f;
    UPROPERTY(EditAnywhere, Category = "Camera|Clamps", meta = (DisplayName = "TP Yaw Max"))
    float ThirdPersonYawMax = 180.0f;

    // If true -> camera roll becomes inverse of pawn roll
    UPROPERTY(EditAnywhere, Category = "Camera")
    bool bSkipRollRotation = false;

    // Resolved runtime pointers
    UPROPERTY(Transient)
    UCameraComponent* FirstPersonCamera = nullptr;

    UPROPERTY(Transient)
    UCameraComponent* ThirdPersonCamera = nullptr;

    UPROPERTY(Transient)
    USpringArmComponent* ThirdPersonSpringArm = nullptr;

    UPROPERTY(Transient)
    AJetMovementCore* JetPawn = nullptr;

    // accumulated offsets (applied relative to pawn rotation)
    UPROPERTY(Transient)
    float CameraYaw = 0.0f;

    UPROPERTY(Transient)
    float CameraPitch = 0.0f;

    // Public API: feed input deltas (call from Enhanced Input axis or tick)
    UFUNCTION(BlueprintCallable, Category = "Camera")
    void MoveCamera(float InputX, float InputY);

    UFUNCTION(BlueprintCallable, Category = "Camera")
    void SetCameraMode(ECameraMode NewMode, bool bNotify = true);

protected:
    virtual void BeginPlay() override;

private:
    void ResolveNamedComponents();
    void ApplyTargetRotation(const FRotator& TargetWorldRot, float DeltaSeconds);
};
