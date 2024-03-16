#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "GameFramework/ProjectileMovementComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Net/UnrealNetwork.h"
#include "MissileBase.generated.h"

UENUM(BlueprintType)
enum class EWeaponType : uint8
{
    EW_Infrared    UMETA(DisplayName = "IR Missile"),
    EW_Radar       UMETA(DisplayName = "Radar Missile")
};

USTRUCT(BlueprintType)
struct FWeaponSlot
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapons")
    EWeaponType WeaponType;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapons", meta = (EditCondition = "WeaponType == EWeaponType::EW_Infrared", EditConditionHides, DisplayAfter = "IR Missile"))
    TSubclassOf<AIRMissile> IRMissile;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapons", meta = (EditCondition = "WeaponType == EWeaponType::EW_Radar", EditConditionHides, DisplayName = "Radar Missile"))
    TSubclassOf<ARadarMissile> RadarMissile;
};

UCLASS(ClassGroup = (Custom), meta = (BlueprintSpawnableComponent))
class JETWEAPONS_API UPngGuidanceComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UPngGuidanceComponent();
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
	virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

	// Call this ONLY on the Server
	UFUNCTION(BlueprintCallable, BlueprintAuthorityOnly, Category = "Guidance")
	void SetTarget(AActor* NewTarget);

protected:
	virtual void BeginPlay() override;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Guidance Settings")
	float NavigationConstant = 4.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Guidance Settings")
	float MaxGForce = 35.0f;

	UPROPERTY(BlueprintReadOnly, Replicated, Category = "Guidance")
	AActor* TargetActor;

private:
	UPROPERTY()
	UProjectileMovementComponent* MovementComp;

	FVector PreviousLOSDir;
	bool bHasPreviousLOS = false;
};


UCLASS(Abstract)
class JETWEAPONS_API AMissileBase : public AActor
{
    GENERATED_BODY()

public:

    AMissileBase();

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Components")
	UProjectileMovementComponent* ProjectileMovement;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Components")
	UPngGuidanceComponent* PngGuidanceComponent;

    virtual void Tick(float DeltaTime) override;
    virtual void BeginPlay() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
};

UCLASS(Abstract)
class JETWEAPONS_API AIRMissile : public AMissileBase
{
    GENERATED_BODY()

public:
    AIRMissile();

};


UCLASS(Abstract)
class JETWEAPONS_API ARadarMissile : public AMissileBase
{
    GENERATED_BODY()

public:
    ARadarMissile();

};