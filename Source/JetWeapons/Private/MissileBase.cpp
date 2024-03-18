#include "MissileBase.h"
//#include "Kismet/KismetMathLibrary.h"
#include "Net/UnrealNetwork.h"



UPngGuidanceComponent::UPngGuidanceComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	SetIsReplicatedByDefault(true); // Enable component replication
}

void UPngGuidanceComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
	Super::GetLifetimeReplicatedProps(OutLifetimeProps);
	DOREPLIFETIME(UPngGuidanceComponent, TargetActor);
}

void UPngGuidanceComponent::BeginPlay()
{
	Super::BeginPlay();
	MovementComp = GetOwner()->FindComponentByClass<UProjectileMovementComponent>();
}

void UPngGuidanceComponent::SetTarget(AActor* NewTarget)
{
	if (GetOwner()->HasAuthority())
	{
		TargetActor = NewTarget;
		bHasPreviousLOS = false;
	}
}

void UPngGuidanceComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!GetOwner()->HasAuthority() ||
		!TargetActor ||
		!MovementComp ||
		!MovementComp->IsActive() ||
		!IsActive() ||
		DeltaTime <= 0.0f)
	{
		return;
	}

	FVector MissileLoc = GetOwner()->GetActorLocation();
	FVector TargetLoc = TargetActor->GetActorLocation();
	FVector LOS = TargetLoc - MissileLoc;
	float Distance = LOS.Size();

	// Safety: Prevent divide by zero if exactly inside the target
	if (Distance < 10.0f) return;

	FVector LOSDir = LOS / Distance;
	FVector MissileVel = MovementComp->Velocity;
	FVector TargetVel = TargetActor->GetVelocity(); // Safely returns 0,0,0 if stationary
	FVector RelVel = TargetVel - MissileVel;

	// 1. Closing Velocity (Positive if getting closer)
	float Vc = -FVector::DotProduct(RelVel, LOSDir);

	// Safety: Stop guiding if target is outrunning the missile
	if (Vc <= 0.0f) return;

	// 2. Instantaneous LOS Rate Vector
	FVector LOSRate = FVector::CrossProduct(LOSDir, RelVel) / Distance;

	// 3. True Proportional Navigation Command
	FVector CommandedAccel = NavigationConstant * Vc * FVector::CrossProduct(LOSRate, LOSDir);
	CommandedAccel = CommandedAccel.GetClampedToMaxSize(MaxGForce * 980.0f);

	// 4. Apply to velocity and rotate
	FVector NewVelocity = MissileVel + (CommandedAccel * DeltaTime);

	MovementComp->Velocity = NewVelocity.GetSafeNormal() * MissileVel.Size();
	GetOwner()->SetActorRotation(MovementComp->Velocity.Rotation(), ETeleportType::TeleportPhysics);
}


AMissileBase::AMissileBase()
{

	PrimaryActorTick.bCanEverTick = true;

	// Multiplayer requirement for moving actors
	bReplicates = true;
	SetReplicateMovement(true);

	// 1. Create and configure the Projectile Movement Component
	ProjectileMovement = CreateDefaultSubobject<UProjectileMovementComponent>(TEXT("ProjectileMovement"));
	ProjectileMovement->InitialSpeed = 30000.f; // Adjust to your needs
	ProjectileMovement->MaxSpeed = 0.f;
	ProjectileMovement->bRotationFollowsVelocity = true;
	ProjectileMovement->ProjectileGravityScale = 0.0f; // Usually 0 for propelled missiles

	// 2. Create the Custom Guidance Component
	PngGuidanceComponent = CreateDefaultSubobject<UPngGuidanceComponent>(TEXT("PngGuidanceComponent"));
	PngGuidanceComponent->bAutoActivate = false;


}

void AMissileBase::BeginPlay()
{
    Super::BeginPlay();
}



void AMissileBase::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);
}

void AMissileBase::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);
}

AIRMissile::AIRMissile()
{

}


ARadarMissile::ARadarMissile()
{

}