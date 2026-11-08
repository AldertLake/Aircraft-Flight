// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Aircraft/AircraftPawn.h"
#include "Engine/CollisionProfile.h"
#include "Net/UnrealNetwork.h"

AAircraftPawn::AAircraftPawn()
{
    PrimaryActorTick.bCanEverTick = true;
    AircraftMesh = CreateDefaultSubobject<USkeletalMeshComponent>(TEXT("AircraftMesh"));
    SetRootComponent(AircraftMesh);
    AircraftMesh->SetCollisionProfileName(UCollisionProfile::Vehicle_ProfileName);
    AircraftMesh->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    AircraftMesh->bLocalSpaceKinematics = true;
    AircraftMesh->SetSimulatePhysics(true);

    FlightMovementComponent = CreateDefaultSubobject<UAircraftComponent>(TEXT("FlightMovementComponent"));

    if (FlightMovementComponent && AircraftMesh)
    {
        FlightMovementComponent->SetMesh(AircraftMesh);

        AircraftMesh->bLocalSpaceKinematics = true;
        AircraftMesh->SetSimulatePhysics(true);
        AircraftMesh->SetEnableGravity(false);
        AircraftMesh->SetAngularDamping(0.0f);
        AircraftMesh->SetLinearDamping(0.0f);
    }

    // ACTOR REPLICATION SETTINGS
    SetReplicateMovement(false);
    bAlwaysRelevant = true;
    SetNetUpdateFrequency(150.0f);
    SetMinNetUpdateFrequency(100.0f);
    NetPriority = 300.0f;
}

void AAircraftPawn::BeginPlay()
{
    Super::BeginPlay();

    if (!FlightAssistanceComponent)
    {
        FlightAssistanceComponent = FindComponentByClass<UAircraftAssistanceComponent>();
    }

    if (FlightAssistanceComponent && FlightMovementComponent && AircraftMesh)
    {
        FlightAssistanceComponent->InitializeWithComponents(FlightMovementComponent, AircraftMesh);
    }
}

void AAircraftPawn::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);
}

UAircraftAssistanceComponent* AAircraftPawn::GetFlightAssistanceComponent() const
{
    if (!FlightAssistanceComponent)
    {
        return const_cast<AAircraftPawn*>(this)->FindComponentByClass<UAircraftAssistanceComponent>();
    }
    return FlightAssistanceComponent;
}

void AAircraftPawn::SetAssistedInput(float InputX, float InputY)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->SetAssistedInput(InputX, InputY);
    }
}

void AAircraftPawn::AddAssistedInput(float DeltaX, float DeltaY)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->AddAssistedInput(DeltaX, DeltaY);
    }
}

void AAircraftPawn::ResetAssistedTarget()
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->ResetAssistedTarget();
    }
}

FVector AAircraftPawn::GetVirtualTargetLocation() const
{
    return FlightAssistanceComponent ? FlightAssistanceComponent->GetVirtualTargetLocation() : (AircraftMesh ? AircraftMesh->GetComponentLocation() + AircraftMesh->GetForwardVector() * 50000.0f : GetActorLocation() + GetActorForwardVector() * 50000.0f);
}

FVector AAircraftPawn::GetVirtualTargetDirection() const
{
    return FlightAssistanceComponent ? FlightAssistanceComponent->GetVirtualTargetDirection() : (AircraftMesh ? AircraftMesh->GetForwardVector() : GetActorForwardVector());
}

void AAircraftPawn::SetAimDirection(FVector WorldDirection)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->SetAimDirection(WorldDirection);
    }
}

void AAircraftPawn::SetAimLocation(FVector WorldLocation)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->SetAimLocation(WorldLocation);
    }
}

void AAircraftPawn::ClearAimLocation()
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->ClearAimLocation();
    }
}

void AAircraftPawn::SetAssistanceEnabled(bool bEnabled)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->SetAssistanceEnabled(bEnabled);
    }
}

bool AAircraftPawn::IsAssistanceEnabled() const
{
    return FlightAssistanceComponent && FlightAssistanceComponent->IsAssistanceEnabled();
}

void AAircraftPawn::SetPitchControlEnabled(bool bEnabled)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->SetPitchControlEnabled(bEnabled);
    }
}

bool AAircraftPawn::IsPitchControlEnabled() const
{
    return FlightAssistanceComponent && FlightAssistanceComponent->IsPitchControlEnabled();
}

void AAircraftPawn::SetRollControlEnabled(bool bEnabled)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->SetRollControlEnabled(bEnabled);
    }
}

bool AAircraftPawn::IsRollControlEnabled() const
{
    return FlightAssistanceComponent && FlightAssistanceComponent->IsRollControlEnabled();
}

void AAircraftPawn::SetYawControlEnabled(bool bEnabled)
{
    if (FlightAssistanceComponent)
    {
        FlightAssistanceComponent->SetYawControlEnabled(bEnabled);
    }
}

bool AAircraftPawn::IsYawControlEnabled() const
{
    return FlightAssistanceComponent && FlightAssistanceComponent->IsYawControlEnabled();
}

void AAircraftPawn::SetPitchInput(float Pitch)
{
    if (FlightAssistanceComponent && FlightAssistanceComponent->IsAssistanceEnabled())
    {
        FlightAssistanceComponent->SetManualPitchInput(Pitch);
    }
    else if (FlightMovementComponent)
    {
        FlightMovementComponent->SetPitchInput(Pitch);
    }
}

void AAircraftPawn::SetRollInput(float Roll)
{
    if (FlightAssistanceComponent && FlightAssistanceComponent->IsAssistanceEnabled())
    {
        FlightAssistanceComponent->SetManualRollInput(Roll);
    }
    else if (FlightMovementComponent)
    {
        FlightMovementComponent->SetRollInput(Roll);
    }
}

void AAircraftPawn::SetYawInput(float Yaw)
{
    if (FlightAssistanceComponent && FlightAssistanceComponent->IsAssistanceEnabled())
    {
        FlightAssistanceComponent->SetManualYawInput(Yaw);
    }
    else if (FlightMovementComponent)
    {
        FlightMovementComponent->SetYawInput(Yaw);
    }
}

void AAircraftPawn::DisplayDebug(UCanvas* Canvas, const FDebugDisplayInfo& DebugDisplay, float& YL, float& YPos)
{
    Super::DisplayDebug(Canvas, DebugDisplay, YL, YPos);

#if !UE_BUILD_SHIPPING
    if (FlightMovementComponent)
    {
        FlightMovementComponent->DisplayDebug(Canvas, DebugDisplay, YL, YPos);
    }
#endif
}

void AAircraftPawn::UnPossessed(){if(FlightMovementComponent)FlightMovementComponent->StopAllTrimInputs();Super::UnPossessed();}
void AAircraftPawn::SetTrimPosition(EAircraftTrimAxis Axis,float Position){if(FlightMovementComponent)FlightMovementComponent->SetTrimPosition(Axis,Position);}
void AAircraftPawn::SetTrimRate(EAircraftTrimAxis Axis,float Rate){if(FlightMovementComponent)FlightMovementComponent->SetTrimRate(Axis,Rate);}
void AAircraftPawn::StepTrim(EAircraftTrimAxis Axis,float Direction){if(FlightMovementComponent)FlightMovementComponent->StepTrim(Axis,Direction);}
void AAircraftPawn::StopAllTrimInputs(){if(FlightMovementComponent)FlightMovementComponent->StopAllTrimInputs();}
