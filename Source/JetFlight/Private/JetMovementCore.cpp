#include "JetMovementCore.h"
//#include "PhysicsEngine/BodyInstance.h"
#include "JetAnimationInstance.h"
#include "FlightWheel.h"
#include "ChaosWheeledVehicleMovementComponent.h"
#include "ChaosVehicleWheel.h"
//#include "Kismet/KismetMathLibrary.h"
//#include "Math/RotationMatrix.h"
//#include "Chaos/SimCallbackObject.h"
//#include "Physics/Experimental/PhysScene_Chaos.h"
#include "PBDRigidsSolver.h"
//#include "Chaos/PhysicsObjectInternalInterface.h"

AJetMovementCore::AJetMovementCore()
{

    bAsyncPhysicsTickEnabled = true;
    PrimaryActorTick.bCanEverTick = true;

    bReplicates = true;
    SetReplicateMovement(false);
    JetMesh = GetMesh();
    bAlwaysRelevant = true;
    SetNetUpdateFrequency(150);
    SetMinNetUpdateFrequency(100);
    NetPriority = 300.f;
    SetPhysicsReplicationMode(EPhysicsReplicationMode::Default);



    if (JetMesh) {
        JetMesh->SetSimulatePhysics(true);
        JetMesh->SetEnableGravity(false);
        JetMesh->SetIsReplicated(false);
        JetMesh->SetAngularDamping(0.f);
        JetMesh->SetLinearDamping(0.f);
    }









    // Async physics tick fires once per Chaos substep — not once per game frame.
    bAsyncPhysicsTickEnabled = true;

    // ── F-16 default curve keys ───────────────────────────────────────────────
    //  These give a smooth, physically plausible F-16 experience out of the box.
    //  Override in your subclass constructor (after Super()) to customise.
    //
    //  Lift curve: CL vs AoA (degrees)
    //    F-16 delta wing has good lift up to ~20° before stalling.
    {
        FRichCurve* C = FlightConfiguration.LiftCurve_AoA.GetRichCurve();
        C->AddKey(-15.f, -0.90f);
        C->AddKey(-10.f, -0.60f);
        C->AddKey(-5.f, -0.25f);
        C->AddKey(0.f, 0.05f);
        C->AddKey(5.f, 0.50f);
        C->AddKey(10.f, 1.00f);
        C->AddKey(15.f, 1.40f);
        C->AddKey(20.f, 1.65f);
        C->AddKey(25.f, 1.50f);   // stall onset
        C->AddKey(30.f, 1.10f);
        C->AddKey(35.f, 0.60f);   // deep stall
        C->AddKey(45.f, 0.40f);
    }

    //  Thrust vs Mach: F-16 F110 turbofan
    //  Slight thrust rise through transonic (ram effect), then falls supersonically.
    {
        FRichCurve* C = FlightConfiguration.ThrustVsMachCurve.GetRichCurve();
        C->AddKey(0.0f, 1.00f);
        C->AddKey(0.5f, 0.97f);
        C->AddKey(0.9f, 1.02f);   // slight transonic boost
        C->AddKey(1.0f, 1.05f);
        C->AddKey(1.2f, 0.95f);
        C->AddKey(1.5f, 0.88f);
        C->AddKey(2.0f, 0.72f);
    }

    //  Authority curves: linear ramp with speed (0 at 0 m/s → 1 at MinControllableAirspeed)
    //  then stays at 1. Using curves makes this explicit and editable in the Details panel.
    //  MinControllableAirspeed = 65 m/s (default), so authority is 0 below that.
    //  At 100 m/s: ~1.5× reference authority (control feels crisper fast).
    {
        auto AddAuthorityKeys = [](FRichCurve* C)
            {
                C->AddKey(0.f, 0.00f);
                C->AddKey(30.f, 0.30f);
                C->AddKey(65.f, 0.80f);   // near MinControllableAirspeed
                C->AddKey(100.f, 1.00f);   // reference speed
                C->AddKey(200.f, 1.20f);   // over-speed boost
                C->AddKey(400.f, 1.40f);   // high-speed precision
                C->AddKey(686.f, 1.50f);   // VNE
            };
        AddAuthorityKeys(FlightConfiguration.PitchAuthorityCurve.GetRichCurve());
        AddAuthorityKeys(FlightConfiguration.RollAuthorityCurve.GetRichCurve());
        AddAuthorityKeys(FlightConfiguration.YawAuthorityCurve.GetRichCurve());
    }


    FlightConfiguration.DragCurve_Mach.GetRichCurve()->AddKey(0.0f, 0.02f);
    FlightConfiguration.DragCurve_Mach.GetRichCurve()->AddKey(2.0f, 0.03f);

    // Apply SemiRealistic preset defaults over these values.
    FlightConfiguration.ApplyFlightModelPreset();



}

void AJetMovementCore::PostInitializeComponents()
{
    Super::PostInitializeComponents();
    /*
    UWorld* World = GetWorld();
    if (!World) return;

    FPhysScene* PhysScene = World->GetPhysicsScene();
    if (!PhysScene) return;

    Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver();
    if (Solver)
    {
        PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();

        if (PhysicsJetAsync && JetMesh)
        {
            PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);

            if (auto AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
            {

            }
        }
    }

    */




    if (!JetMesh) return;

    UWorld* World = GetWorld();
    if (!World) return;

    FPhysScene* PhysScene = World->GetPhysicsScene();
    if (!PhysScene) return;

    Chaos::FPhysicsSolver* Solver = PhysScene->GetSolver();
    if (!Solver) return;

    // ── Register the physics callback ─────────────────────────────────────────
    PhysicsJetAsync = Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>();
    if (!PhysicsJetAsync)
    {
        UE_LOG(LogTemp, Error, TEXT("AJetMovementCore: Failed to register physics callback."));
        return;
    }

    // ── Bind PhysicsObject so OnPostInitialize_Internal can acquire the particle ──
    PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);
    if (!PhysicsJetAsync->PhysicsObject)
    {
        UE_LOG(LogTemp, Error,
            TEXT("AJetMovementCore: No PhysicsObject on JetMesh. "
                "Ensure JetMesh has 'Simulate Physics' enabled in its Body Instance."));
    }

    // ── Send configuration ONCE ───────────────────────────────────────────────
    //  This is the only place Configuration is written unless UpdateFlightConfiguration()
    //  is called explicitly. Reset() in FJetAsyncInput does NOT reset Configuration,
    //  so this value persists across all subsequent Chaos buffer swaps.
    if (auto* AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        FlightConfiguration.ApplyFlightModelPreset();
        AsyncInput->Configuration = FlightConfiguration;
    }








    ChaosWheeledVehicleComponent = Cast<UChaosWheeledVehicleMovementComponent>(GetVehicleMovementComponent());

    if (!ChaosWheeledVehicleComponent) return;

    const TArray<FChaosWheelSetup>& WheelSetups = ChaosWheeledVehicleComponent->WheelSetups;
    DefaultWheelClasses.Reset(WheelSetups.Num());

    for (const FChaosWheelSetup& Setup : WheelSetups)
    {
        DefaultWheelClasses.Add(Setup.WheelClass);
    }
}


void AJetMovementCore::UpdateFlightConfiguration()
{
    if (!PhysicsJetAsync) return;

    FlightConfiguration.ApplyFlightModelPreset();

    if (auto* AsyncInput = PhysicsJetAsync->GetProducerInputData_External())
    {
        AsyncInput->Configuration = FlightConfiguration;
    }
}


void AJetMovementCore::BeginPlay()
{
    Super::BeginPlay();

    if (!JetMesh)
    {
        UE_LOG(LogTemp, Error,
            TEXT("AJetMovementCore: JetMesh is null. "
                "Create and assign it in your subclass constructor."));
        return;
    }

    // Warn if callback wasn't created (PostInitializeComponents may have failed).
    if (!PhysicsJetAsync)
    {
        UE_LOG(LogTemp, Error,
            TEXT("AJetMovementCore: PhysicsJetAsync is null at BeginPlay. "
                "PostInitializeComponents may not have found a physics solver."));
    }

    //Get Refference To Animation Instacne 
    if (JetMesh)
    {
        JetAnimationInstance = Cast<UJetAnimationInstance>(JetMesh->GetAnimInstance());
        if (!JetAnimationInstance.IsValid())
        {
            PrintError("Error: Your Animation Instance Is Not A Child Of UJetAnimationInstance.");
        }
    }
    else {
        PrintError("Jet Mesh Is Not Valid, Reffear To Docs To Setup The Plugin Correctly !");
    }


    /* Apply Brake When Engine Is Off & User Want brake On When Engine Off 
    const float BrakeValue = (bBrakeOnEngineOff && !bIsEngineOn) ? 1.0f : 0.0f;
    GetVehicleMovementComponent()->SetBrakeInput(BrakeValue);*/
    
}

void AJetMovementCore::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
    if (PhysicsJetAsync)
    {
        if (UWorld* World = GetWorld())
        {
            if (FPhysScene* PhysScene = World->GetPhysicsScene())
            {
                if (auto* Solver = PhysScene->GetSolver())
                {
                    Solver->UnregisterAndFreeSimCallbackObject_External(PhysicsJetAsync);
                    PhysicsJetAsync = nullptr;
                }
            }
        }
    }

    Super::EndPlay(EndPlayReason);

}

void AJetMovementCore::Tick(float DeltaTime)
{
    Super::Tick(DeltaTime);


    DrawJetDebugUI();

    
    if (FlightJetRepMode == EJetNetSimMode::ServerAuthoritative) {

        if (HasAuthority()) {

            ReplicationState = GetSimulatedJetState();
        }
        else ApplySimulatedJetState(DeltaTime, ReplicationState);

    }

    else if (FlightJetRepMode == EJetNetSimMode::ClientAuthoritative) {

        if (HasAuthority()) {

            ApplySimulatedJetState(DeltaTime, ReplicationState);

        }

        else ReplicationState = GetSimulatedJetState();

    }

    else return;
    
}



void AJetMovementCore::EnableFlightWheels(bool bEnable)
{
    if (!ChaosWheeledVehicleComponent) return;

    UPrimitiveComponent* PrimComp = ChaosWheeledVehicleComponent->UpdatedPrimitive;
    FVector SavedLinearVel = FVector::ZeroVector;
    FVector SavedAngularVel = FVector::ZeroVector;

    if (PrimComp)
    {
        SavedLinearVel = PrimComp->GetPhysicsLinearVelocity();
        SavedAngularVel = PrimComp->GetPhysicsAngularVelocityInDegrees();
    }

    if (DefaultWheelClasses.Num() != ChaosWheeledVehicleComponent->WheelSetups.Num()) return;

    for (int32 i = 0; i < ChaosWheeledVehicleComponent->WheelSetups.Num(); i++)
    {
        ChaosWheeledVehicleComponent->WheelSetups[i].WheelClass = bEnable ? UFlightWheel::StaticClass() : DefaultWheelClasses[i].Get();
    }

    if (PhysicsJetAsync)
    {
        PhysicsJetAsync->PhysicsObject = nullptr;
    }

    ChaosWheeledVehicleComponent->RecreatePhysicsState();

    if (PrimComp)
    {
        PrimComp->SetPhysicsLinearVelocity(SavedLinearVel);
        PrimComp->SetPhysicsAngularVelocityInDegrees(SavedAngularVel);
    }

    if (PhysicsJetAsync && JetMesh)
    {
        PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None);
    }
}