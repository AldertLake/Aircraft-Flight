#include "AircraftGearMath.h"
#include "AircraftComponent.h"
#include "Misc/AutomationTest.h"

#include <limits>

#if WITH_DEV_AUTOMATION_TESTS
#include "Components/BoxComponent.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "GameFramework/Actor.h"
#include "Physics/Experimental/PhysScene_Chaos.h"

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearSceneQueryTest, "AircraftFlight.Gear.SceneQueries",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearSceneQueryTest::RunTest(const FString& Parameters)
{
    const UWorld::InitializationValues Init = UWorld::InitializationValues().AllowAudioPlayback(false)
        .RequiresHitProxies(false).CreatePhysicsScene(true).CreateNavigation(false)
        .CreateAISystem(false).ShouldSimulatePhysics(true).SetTransactional(false);
    UWorld* World = UWorld::CreateWorld(EWorldType::Game, false, NAME_None, nullptr, true, ERHIFeatureLevel::Num, &Init);
    if (!TestNotNull(TEXT("Collision test world created"), World)) return false;
    GEngine->CreateNewWorldContext(EWorldType::Game).SetCurrentWorld(World);
    AActor* Floor = World->SpawnActor<AActor>();
    UBoxComponent* Box = NewObject<UBoxComponent>(Floor);
    Floor->SetRootComponent(Box);
    Box->SetBoxExtent(FVector(1000,1000,10));
    Box->SetWorldLocation(FVector(0,0,-10));
    Box->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
    Box->SetCollisionObjectType(ECC_WorldStatic);
    Box->SetCollisionResponseToAllChannels(ECR_Block);
    Box->RegisterComponent();
    World->Tick(LEVELTICK_All, 1.0f/60.0f);
    World->GetPhysicsScene()->WaitPhysScenes();

    FCollisionQueryParams Params(SCENE_QUERY_STAT(AircraftGearTest), false);
    FCollisionResponseParams Responses(ECR_Block);
    const FVector Down(0,0,-1);
    auto Query = [&](const FVector& Rest, bool bSphere, ECollisionChannel Channel, FHitResult& Hit)
    {
        const auto Trace = AircraftGearMath::MakeTrace(Rest,Down,10,20,32,25,bSphere);
        return bSphere ? World->SweepSingleByChannel(Hit,Trace.Start,Trace.End,FQuat::Identity,Channel,
            FCollisionShape::MakeSphere(32),Params,Responses) :
            World->LineTraceSingleByChannel(Hit,Trace.Start,Trace.End,Channel,Params,Responses);
    };
    for (const bool bSphere : {false,true})
    {
        FHitResult Hit;
        const FVector Rest(0,0,42);
        TestTrue(TEXT("Floor within travel supports wheel"),Query(Rest,bSphere,ECC_WorldDynamic,Hit));
        const FVector Center = AircraftGearMath::WheelCenter(Hit.Location,Hit.ImpactPoint,Down,32,bSphere);
        TestTrue(TEXT("Ray and sphere place center one radius above floor"),FMath::IsNearlyEqual(Center.Z,32.0,0.1));
        TestTrue(TEXT("Wheel below authored rest has negative offset"),FMath::IsNearlyEqual(AircraftGearMath::SuspensionOffset(Rest,Center,Down),-10.0f,0.1f));
        TestFalse(TEXT("Floor beyond full droop cannot produce hovering contact"),Query(FVector(0,0,53),bSphere,ECC_WorldDynamic,Hit));
        Responses.CollisionResponse.SetResponse(ECC_WorldStatic,ECR_Ignore);
        TestFalse(TEXT("Authored object response ignores floor"),Query(Rest,bSphere,ECC_WorldDynamic,Hit));
        Responses.CollisionResponse.SetResponse(ECC_WorldStatic,ECR_Block);
    }
    FHitResult OverlapHit;
    const FCollisionShape WheelSphere = FCollisionShape::MakeSphere(32.0f);
    const FVector OverlapStart(0, 0, 10);
    const FVector OverlapEnd(0, 0, -50);
    TestTrue(TEXT("Sphere sweep reports initial runway overlap"),
        World->SweepSingleByChannel(OverlapHit, OverlapStart, OverlapEnd, FQuat::Identity,
            ECC_WorldDynamic, WheelSphere, Params, Responses));
    TestTrue(TEXT("Initial runway overlap is identified"), OverlapHit.bStartPenetrating);
    const FVector RetryStart = OverlapStart - Down * AircraftGearMath::PenetrationRecoveryDistance(
        OverlapHit.PenetrationDepth, 25.0f);
    FHitResult RecoveredHit;
    TestTrue(TEXT("Retry from beyond penetration reacquires runway"),
        World->SweepSingleByChannel(RecoveredHit, RetryStart, OverlapEnd, FQuat::Identity,
            ECC_WorldDynamic, WheelSphere, Params, Responses));
    TestFalse(TEXT("Recovered runway hit has a usable time of impact"), RecoveredHit.bStartPenetrating);
    TestTrue(TEXT("Recovered sphere center rests at wheel radius"),
        FMath::IsNearlyEqual(RecoveredHit.Location.Z, 32.0f, 0.1f));
    Box->SetCollisionResponseToChannel(ECC_WorldDynamic,ECR_Ignore);
    for (const bool bSphere : {false,true})
    {
        FHitResult Hit;
        TestFalse(TEXT("Suspension channel respects target ignore"),Query(FVector(0,0,42),bSphere,ECC_WorldDynamic,Hit));
        TestTrue(TEXT("Visibility fallback would incorrectly restore ignored contact"),Query(FVector(0,0,42),bSphere,ECC_Visibility,Hit));
    }
    World->DestroyWorld(false);
    GEngine->DestroyWorldContext(World);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearTraceTest, "AircraftFlight.Gear.TraceGeometry",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearTraceTest::RunTest(const FString& Parameters)
{
    const FVector Rest(170.0, -90.0, 45.0);
    for (const FVector Down : { FVector(0, 0, -1), FVector(1, 2, -3).GetSafeNormal() })
    {
        for (const float Margin : { 0.0f, 25.0f, 80.0f })
        {
            const auto Ray = AircraftGearMath::MakeTrace(Rest, Down, 10, 20, 32, Margin, false);
            const auto Sphere = AircraftGearMath::MakeTrace(Rest, Down, 10, 20, 32, Margin, true);
            TestTrue(TEXT("Ray endpoint is full droop plus radius"), Ray.End.Equals(Rest + Down * 52));
            TestTrue(TEXT("Sphere endpoint is exactly full droop"), Sphere.End.Equals(Rest + Down * 20));
            TestTrue(TEXT("Sphere trace covers same starting support as ray"), Sphere.Start.Equals(Ray.Start - Down * 32));
            for (const float Offset : { -20.0f, 0.0f, 10.0f, 18.0f })
            {
                const FVector ExpectedCenter = Rest - Down * Offset;
                const FVector Impact = ExpectedCenter + Down * 32;
                const FVector RayCenter = AircraftGearMath::WheelCenter(Impact, Impact, Down, 32, false);
                const FVector SphereCenter = AircraftGearMath::WheelCenter(ExpectedCenter, Impact, Down, 32, true);
                TestTrue(TEXT("Ray and sphere center agree for a flat support normal to the strut"), RayCenter.Equals(SphereCenter));
                TestTrue(TEXT("Offset independent of safety margin, root translation and strut rake"),
                    FMath::IsNearlyEqual(AircraftGearMath::SuspensionOffset(Rest, RayCenter, Down), Offset, 0.001f));
            }
        }
    }
    const FVector DirectDown(0, 0, -1);
    const FVector DirectRest(0, 0, 20);
    const FVector ChassisCOM(0, 0, 120);
    const float RecoveryRaise = AircraftGearMath::DirectTraceRaise(DirectRest, ChassisCOM, DirectDown, 10.0f);
    TestEqual(TEXT("Direct trace reaches chassis COM projection"), RecoveryRaise, 100.0f);
    const auto RecoveryTrace = AircraftGearMath::MakeTrace(DirectRest, DirectDown,
        RecoveryRaise, 20.0f, 32.0f, 25.0f, true);
    TestEqual(TEXT("Direct sphere surface starts above COM by safety margin"),
        (RecoveryTrace.Start + DirectDown * 32.0f).Z, 145.0);
    TestEqual(TEXT("Penetration retry clears MTD and safety margin"),
        AircraftGearMath::PenetrationRecoveryDistance(12.0f, 25.0f), 37.0f);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearSpringTest, "AircraftFlight.Gear.SpringAndContactVelocity",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearSpringTest::RunTest(const FString& Parameters)
{
    TestEqual(TEXT("Chaos rate250 and10cm compression produce2500N"), AircraftGearMath::SpringForce(10, 0, 250, 0), 2500.0f);
    TestEqual(TEXT("Zero authored stiffness remains zero"), AircraftGearMath::SpringForce(10, 0, 0, 0), 0.0f);
    TestTrue(TEXT("Critical damping conversion to Newtons per cm/s"),
        FMath::IsNearlyEqual(AircraftGearMath::DampingCoefficient(250, 1000, 0.5f), 50.0f));
    TestEqual(TEXT("Rebound cannot pull ground upward"), AircraftGearMath::SpringForce(1, -100, 250, 50), 0.0f);
    const float NineThousandKgWheelLoad = (9000.0f / 3.0f) * 9.80665f;
    TestEqual(TEXT("Hardstop stiffness uses force over explicit one-centimetre compliance"),
        AircraftGearMath::HardstopStiffness(NineThousandKgWheelLoad, 500.0f), NineThousandKgWheelLoad);
    const float HardstopAtLimit = AircraftGearMath::HardstopForce(10000.0f,
        NineThousandKgWheelLoad, 3000.0f, 0.0f, 0.0f, 500.0f, 0.5f);
    TestTrue(TEXT("Direct hardstop carries a 9000kg aircraft at full stroke"),
        FMath::IsFinite(HardstopAtLimit) && HardstopAtLimit >= NineThousandKgWheelLoad);
    const float HardstopAfterPenetration = AircraftGearMath::HardstopForce(10000.0f,
        NineThousandKgWheelLoad, 3000.0f, 10.0f, 250.0f, 500.0f, 0.5f);
    TestTrue(TEXT("Direct hardstop grows with overtravel and compression speed"),
        FMath::IsFinite(HardstopAfterPenetration) && HardstopAfterPenetration > HardstopAtLimit);
    TestEqual(TEXT("Stationary contact reacquisition has no damping kick"),
        AircraftGearMath::ContactCompressionSpeed(FVector::ZeroVector, FVector::UpVector, -FVector::UpVector), 0.0f);
    TestEqual(TEXT("Descending landing damps compression"),
        AircraftGearMath::ContactCompressionSpeed(FVector(0,0,-100), FVector::UpVector, -FVector::UpVector), 100.0f);
    const FVector Slope = FVector(-1,0,1).GetSafeNormal();
    TestTrue(TEXT("Moving up slope generates compression from tangential aircraft motion"),
        FMath::IsNearlyEqual(AircraftGearMath::ContactCompressionSpeed(FVector(100,0,0), Slope, -FVector::UpVector), 100.0f));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearMassTest, "AircraftFlight.Gear.SprungMassEquilibrium",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearMassTest::RunTest(const FString& Parameters)
{
    TArray<float> Masses;
    TestTrue(TEXT("Longitudinal pair solves"), AircraftGearMath::ComputeSprungMasses({FVector(-100,0,0), FVector(300,0,0)}, FVector::ZeroVector, 1000, Masses));
    TestEqual(TEXT("Nearer wheel carries75percent"), Masses[0], 750.0f);
    TestTrue(TEXT("Lateral pair solves"), AircraftGearMath::ComputeSprungMasses({FVector(0,-100,0), FVector(0,300,0)}, FVector::ZeroVector, 1000, Masses));
    TestEqual(TEXT("Lateral COM lever arm respected"), Masses[0], 750.0f);
    const TArray<TArray<FVector>> Layouts = {
        {FVector(300,30,0),FVector(-100,-160,0),FVector(-70,210,0)},
        {FVector(300,30,0),FVector(-100,-160,0),FVector(-70,210,0),FVector(220,180,0)}
    };
    for (const auto& Positions : Layouts)
    {
        const FVector COM(20,20,0);
        TestTrue(TEXT("Asymmetric layout solves"), AircraftGearMath::ComputeSprungMasses(Positions, COM, 12000, Masses));
        FVector Moment = FVector::ZeroVector;
        float Sum = 0;
        for (int32 I=0; I<Masses.Num(); ++I)
        {
            Sum += Masses[I]; Moment += (Positions[I]-COM)*Masses[I];
            TestTrue(TEXT("Load nonnegative"), Masses[I]>=0);
        }
        TestTrue(TEXT("Mass conserved"), FMath::IsNearlyEqual(Sum, 12000.0f, 0.01f));
        TestTrue(TEXT("Both COM moments balanced"), Moment.IsNearlyZero(0.5));
    }
    TestFalse(TEXT("COM outside support gives explicit fallback"), AircraftGearMath::ComputeSprungMasses({FVector(-1,0,0),FVector(1,0,0)}, FVector(5,0,0),1000,Masses));
    TestEqual(TEXT("Fallback remains finite and conserves mass"), Masses[0]+Masses[1],1000.0f);
    TestFalse(TEXT("Off-axis collinear support cannot balance COM"), AircraftGearMath::ComputeSprungMasses({FVector(-1,1,0),FVector(1,1,0)},FVector::ZeroVector,1000,Masses));
    const TArray<FVector> Rectangle = {FVector(-100,-100,0), FVector(100,-100,0), FVector(100,100,0), FVector(-100,100,0)};
    const FVector CornerCOM(90,90,0);
    TestTrue(TEXT("COM near corner remains inside support polygon"), AircraftGearMath::ComputeSprungMasses(Rectangle,CornerCOM,1000,Masses));
    FVector CornerMoment = FVector::ZeroVector;
    float CornerMass = 0;
    for (int32 I=0; I<Masses.Num(); ++I)
    {
        CornerMoment += (Rectangle[I]-CornerCOM)*Masses[I];
        CornerMass += Masses[I];
        TestTrue(TEXT("Corner support loads are nonnegative"), Masses[I]>=0);
    }
    TestTrue(TEXT("Corner support conserves mass and moments"), FMath::IsNearlyEqual(CornerMass,1000.0f,0.01f) && CornerMoment.IsNearlyZero(0.01));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearAntiRollTopologyTest,
    "AircraftFlight.Gear.AntiRollTopology",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearAntiRollTopologyTest::RunTest(const FString& Parameters)
{
    auto MakeWheel = [](const TCHAR* BoneName)
    {
        FAircraftWheelSetup Setup;
        Setup.BoneName = FName(BoneName);
        return Setup;
    };
    auto MakePair = [](const TCHAR* PairName, const TCHAR* FirstBone, const TCHAR* SecondBone,
        float Scaling = 0.15f)
    {
        FAircraftAntiRollPair Pair;
        Pair.PairName = FName(PairName);
        Pair.FirstWheelBone = FName(FirstBone);
        Pair.SecondWheelBone = FName(SecondBone);
        Pair.RollbarScaling = Scaling;
        return Pair;
    };

    const TArray<FAircraftWheelSetup> Wheels = {
        MakeWheel(TEXT("Wheel_Fore_L")),
        MakeWheel(TEXT("Wheel_Fore_R")),
        MakeWheel(TEXT("Wheel_Aft_L")),
        MakeWheel(TEXT("Wheel_Aft_R"))
    };
    const TArray<FAircraftAntiRollPair> Pairs = {
        MakePair(TEXT("ForeAxle"), TEXT("Wheel_Fore_L"), TEXT("Wheel_Fore_R"), 0.25f),
        MakePair(TEXT("AftAxle"), TEXT("Wheel_Aft_L"), TEXT("Wheel_Aft_R"), 0.50f)
    };

    TArray<FResolvedGearAntiRollPair> ResolvedPairs;
    TArray<FString> Diagnostics;
    AircraftGearMath::ResolveAntiRollPairs(Wheels, Pairs, ResolvedPairs, Diagnostics);
    TestEqual(TEXT("Four-wheel gear resolves two independent anti-roll pairs"), ResolvedPairs.Num(), 2);
    TestTrue(TEXT("Valid pairs produce no diagnostics"), Diagnostics.IsEmpty());
    TestEqual(TEXT("Fore pair resolves its first wheel"), ResolvedPairs[0].FirstWheelIndex, 0);
    TestEqual(TEXT("Aft pair resolves its second wheel"), ResolvedPairs[1].SecondWheelIndex, 3);

    const TArray<FAircraftWheelSetup> ReorderedWheels = {
        Wheels[3], Wheels[1], Wheels[0], Wheels[2]
    };
    AircraftGearMath::ResolveAntiRollPairs(ReorderedWheels, Pairs, ResolvedPairs, Diagnostics);
    TestEqual(TEXT("Reordered setups preserve pair membership by bone name"),
        ResolvedPairs[0].FirstWheelIndex, 2);
    TestEqual(TEXT("Reordered setups preserve opposite pair membership by bone name"),
        ResolvedPairs[1].SecondWheelIndex, 0);

    AircraftGearMath::ResolveAntiRollPairs({}, {}, ResolvedPairs, Diagnostics);
    TestTrue(TEXT("No-wheel asset resolves no anti-roll pairs without diagnostics"),
        ResolvedPairs.IsEmpty() && Diagnostics.IsEmpty());
    AircraftGearMath::ResolveAntiRollPairs({MakeWheel(TEXT("Wheel_Nose"))}, {},
        ResolvedPairs, Diagnostics);
    TestTrue(TEXT("One-wheel asset resolves no anti-roll pairs without diagnostics"),
        ResolvedPairs.IsEmpty() && Diagnostics.IsEmpty());

    const TArray<FAircraftAntiRollPair> OverlappingPairs = {
        Pairs[0],
        MakePair(TEXT("PartialOverlap"), TEXT("Wheel_Fore_R"), TEXT("Wheel_Aft_L")),
        MakePair(TEXT("FlippedDuplicate"), TEXT("Wheel_Fore_R"), TEXT("Wheel_Fore_L"))
    };
    AircraftGearMath::ResolveAntiRollPairs(Wheels, OverlappingPairs, ResolvedPairs, Diagnostics);
    TestEqual(TEXT("Partial and flipped overlaps are skipped"), ResolvedPairs.Num(), 1);
    TestEqual(TEXT("Each overlapping pair emits one diagnostic"), Diagnostics.Num(), 2);

    AircraftGearMath::ResolveAntiRollPairs(Wheels,
        {MakePair(TEXT("Self"), TEXT("Wheel_Fore_L"), TEXT("Wheel_Fore_L"))}, ResolvedPairs, Diagnostics);
    TestTrue(TEXT("Self pair is rejected"), ResolvedPairs.IsEmpty() && Diagnostics.Num() == 1);
    AircraftGearMath::ResolveAntiRollPairs(Wheels,
        {MakePair(TEXT("Missing"), TEXT("Wheel_Fore_L"), TEXT("UnknownWheel"))}, ResolvedPairs, Diagnostics);
    TestTrue(TEXT("Unresolved wheel bone is rejected"), ResolvedPairs.IsEmpty() && Diagnostics.Num() == 1);

    TArray<FAircraftWheelSetup> DuplicateBones = Wheels;
    DuplicateBones[3].BoneName = TEXT("Wheel_Fore_L");
    AircraftGearMath::ResolveAntiRollPairs(DuplicateBones,
        {MakePair(TEXT("DuplicateBone"), TEXT("Wheel_Fore_L"), TEXT("Wheel_Fore_R"))}, ResolvedPairs, Diagnostics);
    TestTrue(TEXT("Ambiguous duplicate wheel bone is rejected"), ResolvedPairs.IsEmpty() && Diagnostics.Num() == 1);

    AircraftGearMath::ResolveAntiRollPairs(Wheels,
        {MakePair(TEXT("Negative"), TEXT("Wheel_Fore_L"), TEXT("Wheel_Fore_R"), -0.5f)}, ResolvedPairs, Diagnostics);
    TestTrue(TEXT("Negative scale clamps to zero"),
        ResolvedPairs.Num() == 1 && FMath::IsNearlyZero(ResolvedPairs[0].RollbarScaling));
    AircraftGearMath::ResolveAntiRollPairs(Wheels,
        {MakePair(TEXT("OverRange"), TEXT("Wheel_Fore_L"), TEXT("Wheel_Fore_R"), 2.0f)}, ResolvedPairs, Diagnostics);
    TestTrue(TEXT("Over-range scale clamps to one"),
        ResolvedPairs.Num() == 1 && FMath::IsNearlyEqual(ResolvedPairs[0].RollbarScaling, 1.0f));
    AircraftGearMath::ResolveAntiRollPairs(Wheels,
        {MakePair(TEXT("NonFinite"), TEXT("Wheel_Fore_L"), TEXT("Wheel_Fore_R"), std::numeric_limits<float>::quiet_NaN())},
        ResolvedPairs, Diagnostics);
    TestTrue(TEXT("Non-finite scale defaults to 0.15"),
        ResolvedPairs.Num() == 1 && FMath::IsNearlyEqual(ResolvedPairs[0].RollbarScaling, 0.15f));

    const float ForeForce_N = AircraftGearMath::AntiRollForceNewtons(1000.0f, 500.0f, 0.25f);
    const float AftForce_N = AircraftGearMath::AntiRollForceNewtons(800.0f, 600.0f, 0.50f);
    TestTrue(TEXT("Each pair computes only from its own wheel loads"),
        FMath::IsNearlyEqual(ForeForce_N, 125.0f) && FMath::IsNearlyEqual(AftForce_N, 100.0f));
    TestTrue(TEXT("Anti-roll forces remain equal and opposite"),
        FMath::IsNearlyZero(ForeForce_N + -ForeForce_N));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearBrakingAndSteeringMathTest,
    "AircraftFlight.Gear.BrakingAndSteeringMath",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearBrakingAndSteeringMathTest::RunTest(const FString& Parameters)
{
    const float StopForce = AircraftGearMath::StoppingForceMagnitude(3000.0f, 100.0f, 0.016f);
    TestTrue(TEXT("Stopping clamp converts centimetres per second to Newtons"),
        FMath::IsNearlyEqual(StopForce, 75000.0f, 0.01f));
    TestEqual(TEXT("A stationary wheel needs no stopping force"),
        AircraftGearMath::StoppingForceMagnitude(3000.0f, 0.0f, 0.016f), 0.0f);
    TestEqual(TEXT("An invalid substep cannot create an impulse"),
        AircraftGearMath::StoppingForceMagnitude(3000.0f, 100.0f, 0.0f), 0.0f);

    float LongitudinalForce = 8000.0f;
    float LateralForce = 6000.0f;
    TestTrue(TEXT("Combined demand above grip is clipped"),
        AircraftGearMath::ApplyFrictionCircle(5000.0f, 0.8f,
            LongitudinalForce, LateralForce));
    TestTrue(TEXT("Friction circle preserves direction and applies skid retention once"),
        FMath::IsNearlyEqual(LongitudinalForce, 3200.0f, 0.01f) &&
        FMath::IsNearlyEqual(LateralForce, 2400.0f, 0.01f) &&
        FMath::IsNearlyEqual(FMath::Sqrt(FMath::Square(LongitudinalForce) +
            FMath::Square(LateralForce)), 4000.0f, 0.01f));

    LongitudinalForce = 3000.0f;
    LateralForce = 4000.0f;
    TestFalse(TEXT("Demand exactly at available grip remains unchanged"),
        AircraftGearMath::ApplyFrictionCircle(5000.0f, 0.8f,
            LongitudinalForce, LateralForce));
    TestTrue(TEXT("Unclipped forces are not reduced by skid retention"),
        LongitudinalForce == 3000.0f && LateralForce == 4000.0f);

    const float EarthRestingLoad = AircraftGearMath::RestingForceNewtons(3000.0f, 9.80665f);
    const float HalfGravityRestingLoad = AircraftGearMath::RestingForceNewtons(3000.0f, 4.903325f);
    TestTrue(TEXT("Resting tire load follows configured gravity"),
        FMath::IsNearlyEqual(HalfGravityRestingLoad, EarthRestingLoad * 0.5f, 0.01f));
    TestEqual(TEXT("Weightless flight configuration has no artificial resting tire load"),
        AircraftGearMath::RestingForceNewtons(3000.0f, 0.0f), 0.0f);

    LongitudinalForce = 10.0f;
    LateralForce = -20.0f;
    TestTrue(TEXT("Zero available grip safely removes tire forces"),
        AircraftGearMath::ApplyFrictionCircle(0.0f, 0.8f,
            LongitudinalForce, LateralForce));
    TestTrue(TEXT("Zero-grip result remains finite and zero"),
        LongitudinalForce == 0.0f && LateralForce == 0.0f);

    LongitudinalForce = -8000.0f;
    LateralForce = 6000.0f;
    TestTrue(TEXT("Aircraft anti-skid releases braking above combined grip"),
        AircraftGearMath::ApplyAntiSkidBrakeLimit(9000.0f, LateralForce,
            LongitudinalForce));
    TestTrue(TEXT("Anti-skid preserves lateral authority and keeps combined demand below its margin"),
        FMath::IsNearlyEqual(LateralForce, 6000.0f) && LongitudinalForce < 0.0f &&
        FMath::Sqrt(FMath::Square(LongitudinalForce) + FMath::Square(LateralForce)) <=
            9000.0f * 0.98f + 0.01f);

    LongitudinalForce = -3000.0f;
    TestFalse(TEXT("Anti-skid leaves a request inside available grip unchanged"),
        AircraftGearMath::ApplyAntiSkidBrakeLimit(9000.0f, 4000.0f,
            LongitudinalForce));
    TestEqual(TEXT("Unneeded anti-skid intervention does not alter braking"),
        LongitudinalForce, -3000.0f);

    LongitudinalForce = -5000.0f;
    TestTrue(TEXT("Lateral demand consuming all grip fully releases braking"),
        AircraftGearMath::ApplyAntiSkidBrakeLimit(5000.0f, 6000.0f,
            LongitudinalForce));
    TestEqual(TEXT("Anti-skid cannot steal grip from lateral control"),
        LongitudinalForce, 0.0f);

    TestFalse(TEXT("Aircraft anti-skid cuts out below ten knots"),
        AircraftGearMath::IsAntiSkidOperational(true, 500.0f, 10.0f));
    TestTrue(TEXT("Aircraft anti-skid operates at ten knots"),
        AircraftGearMath::IsAntiSkidOperational(true,
            AircraftGearMath::KnotsToCentimetersPerSecond(10.0f), 10.0f));
    TestFalse(TEXT("Disabled anti-skid remains unavailable at speed"),
        AircraftGearMath::IsAntiSkidOperational(false, 5000.0f, 10.0f));

    TestTrue(TEXT("Default steering curve starts at full authority"),
        FMath::IsNearlyEqual(AircraftGearMath::DefaultSteeringScale(0.0f), 1.0f));
    TestTrue(TEXT("Default steering curve matches the 20 mph point"),
        FMath::IsNearlyEqual(AircraftGearMath::DefaultSteeringScale(894.0f), 0.8f));
    TestTrue(TEXT("Default steering curve matches the 60 mph point"),
        FMath::IsNearlyEqual(AircraftGearMath::DefaultSteeringScale(2682.0f), 0.4f));
    TestTrue(TEXT("Default steering curve matches the 120 mph point"),
        FMath::IsNearlyEqual(AircraftGearMath::DefaultSteeringScale(5364.0f), 0.3f));

    const float NaN = std::numeric_limits<float>::quiet_NaN();
    TestEqual(TEXT("Non-finite control input falls back before clamping"),
        AircraftGearMath::FiniteClamp(NaN, -1.0f, 1.0f, 0.0f), 0.0f);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGroundControlInputTest,
    "AircraftFlight.Gear.GroundControlInputs",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGroundControlInputTest::RunTest(const FString& Parameters)
{
    UAircraftComponent* Component = NewObject<UAircraftComponent>();
    if (!TestNotNull(TEXT("Ground-control component created"), Component)) return false;
    Component->SetWheelBrakeInput(0.4f);
    TestEqual(TEXT("Combined brake setter writes left raw intent"),
        Component->GetRawFlightControlInput().GearInput.LeftWheelBrakeInput, 0.4f);
    TestEqual(TEXT("Combined brake setter writes right raw intent"),
        Component->GetRawFlightControlInput().GearInput.RightWheelBrakeInput, 0.4f);
    Component->SetDifferentialWheelBrakeInputs(0.2f, 0.8f);
    TestEqual(TEXT("Differential setter preserves left raw intent"),
        Component->GetRawFlightControlInput().GearInput.LeftWheelBrakeInput, 0.2f);
    TestEqual(TEXT("Differential setter preserves right raw intent"),
        Component->GetRawFlightControlInput().GearInput.RightWheelBrakeInput, 0.8f);
    Component->SetWheelBrakeInput(0.6f, EGearBrakeSide::Left);
    TestEqual(TEXT("Left-side brake setter writes left raw intent"),
        Component->GetRawFlightControlInput().GearInput.LeftWheelBrakeInput, 0.6f);
    TestEqual(TEXT("Left-side brake setter preserves right raw intent"),
        Component->GetRawFlightControlInput().GearInput.RightWheelBrakeInput, 0.8f);
    Component->SetWheelBrakeInput(0.9f, EGearBrakeSide::Right);
    TestEqual(TEXT("Right-side brake setter preserves left raw intent"),
        Component->GetRawFlightControlInput().GearInput.LeftWheelBrakeInput, 0.6f);
    TestEqual(TEXT("Right-side brake setter writes right raw intent"),
        Component->GetRawFlightControlInput().GearInput.RightWheelBrakeInput, 0.9f);
    Component->SetParkingBrakeInput(true);
    Component->SetParkingBrakeInput(true);
    TestTrue(TEXT("Parking setter is idempotently latched"),
        Component->GetRawFlightControlInput().GearInput.bParkingBrakeEngaged);
    Component->SetSteeringInput(0.75f);
    TestEqual(TEXT("Steering setter writes raw intent"),
        Component->GetRawFlightControlInput().GearInput.SteeringInput, 0.75f);
    TestEqual(TEXT("Wheel config defaults to NativeChaosConstraint suspension mode"),
        FAircraftWheelConfig{}.SuspensionMode, EAircraftSuspensionMode::NativeChaosConstraint);
    TestEqual(TEXT("Wheel setup defaults to ZeroVector position offset"),
        FAircraftWheelSetup{}.PositionOffset, FVector::ZeroVector);

    TestEqual(TEXT("Steering rises at Chaos default rate"),
        AircraftGearMath::RateLimitInput(0.0f, 1.0f, 0.1f, 2.5f, 5.0f), 0.25f);
    TestEqual(TEXT("Steering falls at Chaos default rate"),
        AircraftGearMath::RateLimitInput(1.0f, 0.0f, 0.1f, 2.5f, 5.0f), 0.5f);

    float Reversal = AircraftGearMath::RateLimitInput(1.0f, -1.0f, 0.1f, 2.5f, 5.0f);
    TestEqual(TEXT("Reversal first returns toward center at fall rate"), Reversal, 0.5f);
    Reversal = AircraftGearMath::RateLimitInput(Reversal, -1.0f, 0.1f, 2.5f, 5.0f);
    TestEqual(TEXT("Reversal reaches center before changing sign"), Reversal, 0.0f);
    Reversal = AircraftGearMath::RateLimitInput(Reversal, -1.0f, 0.1f, 2.5f, 5.0f);
    TestEqual(TEXT("Reversal rises on the opposite side after center"), Reversal, -0.25f);

    float FineStep = 0.0f;
    for (int32 Step = 0; Step < 10; ++Step)
    {
        FineStep = AircraftGearMath::RateLimitInput(FineStep, 1.0f, 0.01f, 2.5f, 5.0f);
    }
    const float CoarseStep = AircraftGearMath::RateLimitInput(0.0f, 1.0f, 0.1f, 2.5f, 5.0f);
    TestTrue(TEXT("Input rate is stable across physics timesteps"),
        FMath::IsNearlyEqual(FineStep, CoarseStep, 0.0001f));

    TestEqual(TEXT("Positive steering uses signed squared response"),
        AircraftGearMath::SignedPower(0.5f, 2.0f), 0.25f);
    TestEqual(TEXT("Negative steering preserves sign through shaping"),
        AircraftGearMath::SignedPower(-0.5f, 2.0f), -0.25f);

    const float NaN = std::numeric_limits<float>::quiet_NaN();
    TestEqual(TEXT("Invalid rate input is sanitized"),
        AircraftGearMath::RateLimitInput(NaN, NaN, 0.1f, 2.5f, 5.0f), 0.0f);
    TestEqual(TEXT("Invalid shaping input is sanitized"),
        AircraftGearMath::SignedPower(NaN, 2.0f), 0.0f);

    TestEqual(TEXT("Brake pressure applies at hydraulic rate"),
        AircraftGearMath::RateLimitUnsignedInput(0.0f, 1.0f, 0.1f, 6.0f, 10.0f), 0.6f);
    TestEqual(TEXT("Brake pressure releases at hydraulic rate"),
        AircraftGearMath::RateLimitUnsignedInput(1.0f, 0.0f, 0.05f, 6.0f, 10.0f), 0.5f);
    TestEqual(TEXT("Parking brake overrides a lower toe request"),
        AircraftGearMath::BrakePressureTarget(0.2f, true), 1.0f);
    TestEqual(TEXT("Toe request remains authoritative without parking"),
        AircraftGearMath::BrakePressureTarget(0.2f, false), 0.2f);

    TestEqual(TEXT("Left wheel selects left circuit"),
        ResolveGearBrakePressure(EGearBrakeSide::Left, 0.25f, 0.75f), 0.25f);
    TestEqual(TEXT("Right wheel selects right circuit"),
        ResolveGearBrakePressure(EGearBrakeSide::Right, 0.25f, 0.75f), 0.75f);
    TestEqual(TEXT("Both compatibility mode selects greater pressure"),
        ResolveGearBrakePressure(EGearBrakeSide::Both, 0.25f, 0.75f), 0.75f);

    TestTrue(TEXT("Deployed enabled gear may simulate wheel forces"),
        AircraftGearMath::ShouldSimulateGearForces(true, true));
    TestFalse(TEXT("Retracted gear cannot simulate wheel forces"),
        AircraftGearMath::ShouldSimulateGearForces(true, false));
    TestFalse(TEXT("Disabled JetFlight gear cannot simulate wheel forces"),
        AircraftGearMath::ShouldSimulateGearForces(false, true));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftFallbackGroundContactTest,
    "AircraftFlight.Gear.FallbackGroundContact",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftFallbackGroundContactTest::RunTest(const FString& Parameters)
{
    TestTrue(TEXT("Level contact supports against gravity"),
        AircraftGearMath::IsSupportingContactNormal(FVector::UpVector, FVector::UpVector));
    TestTrue(TEXT("Runway slope supports against gravity"),
        AircraftGearMath::IsSupportingContactNormal(FVector(1.0f, 0.0f, 1.0f).GetSafeNormal(), FVector::UpVector));
    TestFalse(TEXT("Side wall alone is not ground"),
        AircraftGearMath::IsSupportingContactNormal(FVector::RightVector, FVector::UpVector));
    TestFalse(TEXT("Overhead contact is not supporting ground"),
        AircraftGearMath::IsSupportingContactNormal(-FVector::UpVector, FVector::UpVector));

    TestTrue(TEXT("Nose-only contact contributes only its expected load share"),
        FMath::IsNearlyEqual(AircraftGearMath::GroundSupportRatio(
            10000.0f, 100000.0f, 1, 3), 0.10f));
    TestTrue(TEXT("Main-gear contact preserves its dominant expected load share"),
        FMath::IsNearlyEqual(AircraftGearMath::GroundSupportRatio(
            90000.0f, 100000.0f, 2, 3), 0.90f));
    TestEqual(TEXT("Full clean support removes flight yaw-rate damping"),
        AircraftGearMath::FlightYawControllerScale(
            AircraftGearMath::GroundSupportRatio(100000.0f, 100000.0f, 3, 3)), 0.0f);
    TestTrue(TEXT("Main-gear support leaves only the unsupported yaw-controller share"),
        FMath::IsNearlyEqual(AircraftGearMath::FlightYawControllerScale(
            AircraftGearMath::GroundSupportRatio(90000.0f, 100000.0f, 2, 3)),
            0.10f, 0.0001f));
    TestEqual(TEXT("Airborne state retains full flight yaw-rate damping"),
        AircraftGearMath::FlightYawControllerScale(
            AircraftGearMath::GroundSupportRatio(0.0f, 100000.0f, 0, 3)), 1.0f);
    TestEqual(TEXT("Missing expected loads safely fall back to clean contact count"),
        AircraftGearMath::GroundSupportRatio(0.0f, 0.0f, 2, 4), 0.5f);
    TestEqual(TEXT("Ground support cannot exceed one"),
        AircraftGearMath::GroundSupportRatio(120000.0f, 100000.0f, 3, 3), 1.0f);

    const float NaN = std::numeric_limits<float>::quiet_NaN();
    TestEqual(TEXT("Invalid ground support cannot suppress airborne yaw damping"),
        AircraftGearMath::FlightYawControllerScale(NaN), 1.0f);

    float GraceRemaining = 0.0f;
    TestFalse(TEXT("Airborne state has no fallback contact"),
        AircraftGearMath::ResolveGroundContact(false, false, 1.0f / 60.0f, 0.1f, GraceRemaining));
    TestTrue(TEXT("Supporting Chaos contact establishes ground state"),
        AircraftGearMath::ResolveGroundContact(true, false, 1.0f / 60.0f, 0.1f, GraceRemaining));
    TestTrue(TEXT("One-frame contact loss remains grounded during grace"),
        AircraftGearMath::ResolveGroundContact(false, false, 1.0f / 60.0f, 0.1f, GraceRemaining));
    TestFalse(TEXT("Ground state clears after contact-loss grace"),
        AircraftGearMath::ResolveGroundContact(false, false, 0.2f, 0.1f, GraceRemaining));
    TestTrue(TEXT("External custom gear contact establishes ground state"),
        AircraftGearMath::ResolveGroundContact(false, true, 1.0f / 60.0f, 0.1f, GraceRemaining));
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearWheelKinematicsTest,
    "AircraftFlight.Gear.WheelKinematicsAndAnimation",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearWheelKinematicsTest::RunTest(const FString& Parameters)
{
    constexpr float RadiusCm = 32.0f;
    const float OneCircumferencePerSecondCmS = 2.0f * UE_PI * RadiusCm;
    const float ForwardOmega = AircraftGearMath::FreeRollingAngularVelocityRadS(
        OneCircumferencePerSecondCmS, RadiusCm);
    const float ReverseOmega = AircraftGearMath::FreeRollingAngularVelocityRadS(
        -OneCircumferencePerSecondCmS, RadiusCm);
    TestTrue(TEXT("One circumference per second produces one revolution per second"),
        FMath::IsNearlyEqual(ForwardOmega, 2.0f * UE_PI, 0.0001f));
    TestTrue(TEXT("Reverse travel preserves angular-velocity sign"),
        FMath::IsNearlyEqual(ReverseOmega, -2.0f * UE_PI, 0.0001f));
    TestTrue(TEXT("Forward physical rotation exposes animation-signed negative RPM"),
        FMath::IsNearlyEqual(AircraftGearMath::AnimationWheelRPM(ForwardOmega),
            -60.0f, 0.001f));
    TestTrue(TEXT("Reverse physical rotation exposes animation-signed positive RPM"),
        FMath::IsNearlyEqual(AircraftGearMath::AnimationWheelRPM(ReverseOmega),
            60.0f, 0.001f));

    const double QuarterTurnRadians = AircraftGearMath::IntegrateWrappedAngleRadians(
        0.0, ForwardOmega, 0.25f);
    const float ReadyQuarterTurnDegrees =
        AircraftGearMath::AnimationAngleDegrees(QuarterTurnRadians);
    const float IntegratedFromRPM =
        AircraftGearMath::AnimationWheelRPM(ForwardOmega) * 6.0f * 0.25f;
    TestTrue(TEXT("RPM times six times delta matches ready Pitch rotation sign"),
        FMath::IsNearlyEqual(ReadyQuarterTurnDegrees, IntegratedFromRPM, 0.001f));
    const double FullTurnRadians = AircraftGearMath::IntegrateWrappedAngleRadians(
        0.0, ForwardOmega, 1.0f);
    TestTrue(TEXT("Accumulated rotation wraps after one complete revolution"),
        FMath::IsNearlyZero(static_cast<float>(FullTurnRadians), 0.0001f));

    const FVector CenterOfMass = FVector::ZeroVector;
    const FVector WheelCenter(120.0f, 70.0f, -30.0f);
    const FVector ContactPoint(120.0f, 70.0f, -62.0f);
    const FVector LinearVelocity(1000.0f, -25.0f, 10.0f);
    for (const FVector AngularVelocityRadS : {
        FVector(2.0f, 0.0f, 0.0f),
        FVector(0.0f, 2.0f, 0.0f),
        FVector(0.0f, 0.0f, 2.0f) })
    {
        const FVector ExpectedWheelCenterVelocity = LinearVelocity +
            FVector::CrossProduct(AngularVelocityRadS, WheelCenter - CenterOfMass);
        TestTrue(TEXT("Wheel-center velocity includes chassis pitch, roll, and yaw rates"),
            AircraftGearMath::VelocityAtPoint(LinearVelocity, AngularVelocityRadS,
                WheelCenter, CenterOfMass).Equals(ExpectedWheelCenterVelocity, 0.001f));
    }
    const FVector PitchRate(0.0f, 2.0f, 0.0f);
    const FVector RollRate(2.0f, 0.0f, 0.0f);
    const FVector YawRate(0.0f, 0.0f, 2.0f);
    TestFalse(TEXT("Pitch produces different center and contact-point velocities"),
        AircraftGearMath::VelocityAtPoint(LinearVelocity, PitchRate, WheelCenter, CenterOfMass)
            .Equals(AircraftGearMath::VelocityAtPoint(LinearVelocity, PitchRate,
                ContactPoint, CenterOfMass), 0.001f));
    TestFalse(TEXT("Roll produces different center and contact-point velocities"),
        AircraftGearMath::VelocityAtPoint(LinearVelocity, RollRate, WheelCenter, CenterOfMass)
            .Equals(AircraftGearMath::VelocityAtPoint(LinearVelocity, RollRate,
                ContactPoint, CenterOfMass), 0.001f));
    TestTrue(TEXT("Yaw is unchanged by a purely vertical center-to-contact offset"),
        AircraftGearMath::VelocityAtPoint(LinearVelocity, YawRate, WheelCenter, CenterOfMass)
            .Equals(AircraftGearMath::VelocityAtPoint(LinearVelocity, YawRate,
                ContactPoint, CenterOfMass), 0.001f));

    FVector GroundForward;
    FVector GroundRight;
    TestTrue(TEXT("Chaos ground frame builds from vehicle-right cross contact-normal"),
        AircraftGearMath::BuildGroundFrame(FVector::ForwardVector,
            FVector::RightVector, FVector::UpVector, GroundForward, GroundRight));
    TestTrue(TEXT("Chaos ground frame preserves forward and right on flat ground"),
        GroundForward.Equals(FVector::ForwardVector) &&
        GroundRight.Equals(FVector::RightVector));
    TestTrue(TEXT("Degenerate right axis safely falls back to projected vehicle forward"),
        AircraftGearMath::BuildGroundFrame(FVector::ForwardVector,
            FVector::UpVector, FVector::UpVector, GroundForward, GroundRight) &&
        GroundForward.Equals(FVector::ForwardVector));

    const float LockedForward = AircraftGearMath::ResolveLockedAngularVelocityRadS(
        100.0f, 10.0f, 1.0f / 60.0f);
    TestTrue(TEXT("Locked wheel cannot exceed free-rolling angular speed"),
        LockedForward >= 0.0f && LockedForward <= 10.0f);
    TestEqual(TEXT("Locked wheel cannot spin opposite current travel"),
        AircraftGearMath::ResolveLockedAngularVelocityRadS(
            -20.0f, 10.0f, 1.0f / 60.0f), 0.0f);

    TestEqual(TEXT("Animation compression is zero at full droop"),
        AircraftGearMath::SuspensionCompression(-20.0f, 10.0f, 20.0f), 0.0f);
    TestEqual(TEXT("Animation compression is one at full bump"),
        AircraftGearMath::SuspensionCompression(10.0f, 10.0f, 20.0f), 1.0f);
    TestEqual(TEXT("Zero suspension travel remains finite"),
        AircraftGearMath::SuspensionCompression(0.0f, 0.0f, 0.0f), 0.0f);

    const float NaN = std::numeric_limits<float>::quiet_NaN();
    TestEqual(TEXT("Non-finite wheel speed cannot escape to animation"),
        AircraftGearMath::AnimationWheelRPM(NaN), 0.0f);
    TestEqual(TEXT("Invalid wheel radius cannot produce angular velocity"),
        AircraftGearMath::FreeRollingAngularVelocityRadS(1000.0f, NaN), 0.0f);
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftGearAnimationOutputTest,
    "AircraftFlight.Gear.AnimationOutputPreparation",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftGearAnimationOutputTest::RunTest(const FString& Parameters)
{
    UAircraftComponent* Component = NewObject<UAircraftComponent>();
    if (!TestNotNull(TEXT("Component created"), Component)) return false;

    Component->bEnableGearSystem = true;
    Component->GearWheelSetups.SetNum(2);
    Component->GearWheelSetups[0].BoneName = TEXT("Wheel_Left");
    Component->GearWheelSetups[1].BoneName = TEXT("Wheel_Right");
    Component->GearWheelSetups[0].WheelConfig.WheelRadius = 30.0f;
    Component->GearWheelSetups[1].WheelConfig.WheelRadius = 35.0f;
    Component->InitializeGearWheelsOutput();

    TestEqual(TEXT("Prepared result count follows setup count"),
        Component->AircraftSystemsOutput.GearWheelsOutput.Num(), 2);
    TestEqual(TEXT("Prepared result zero preserves setup order"),
        Component->AircraftSystemsOutput.GearWheelsOutput[0].WheelIndex, 0);
    TestEqual(TEXT("Prepared result one preserves setup order"),
        Component->AircraftSystemsOutput.GearWheelsOutput[1].BoneName, FName(TEXT("Wheel_Right")));

    Component->GearInternalOutput.Wheels.SetNum(2);
    FWheelResultOutput& WheelOutput = Component->GearInternalOutput.Wheels[0];
    WheelOutput.RotationAngleDegrees = -45.0f;
    WheelOutput.AngularVelocityRadPerSecond = UE_PI;
    WheelOutput.SuspensionOffset = 5.0f;
    WheelOutput.SpringForce = 1000.0f;
    WheelOutput.AppliedBrakeTorqueNm = 750.0f;
    WheelOutput.bInContact = true;
    FWheelResultOutput& SecondWheelOutput = Component->GearInternalOutput.Wheels[1];
    SecondWheelOutput.RotationAngleDegrees = -90.0f;
    SecondWheelOutput.AngularVelocityRadPerSecond = 2.0f * UE_PI;
    SecondWheelOutput.SuspensionOffset = 4.0f;
    SecondWheelOutput.bInContact = true;
    Component->AircraftSystemsOutput.GearWheelsOutput = Component->CalculateGearWheelsOutput();

    TestTrue(TEXT("Available output becomes a valid prepared result"),
        Component->AircraftSystemsOutput.GearWheelsOutput[0].bIsValid);
    TestEqual(TEXT("Prepared applied brake torque transfers to wheel output"),
        Component->AircraftSystemsOutput.GearWheelsOutput[0].AppliedBrakeTorqueNm, 750.0f);
    TestTrue(TEXT("Ready rotation and RPM share animation sign"),
        Component->AircraftSystemsOutput.GearWheelsOutput[0].RotationOffset.Pitch < 0.0f &&
        Component->AircraftSystemsOutput.GearWheelsOutput[0].WheelRPM < 0.0f);
    TestTrue(TEXT("Second complete output becomes valid before omission"),
        Component->AircraftSystemsOutput.GearWheelsOutput[1].bIsValid &&
        !Component->AircraftSystemsOutput.GearWheelsOutput[1].RotationOffset.IsNearlyZero());

    Component->GearInternalOutput.Wheels.SetNum(1);
    Component->AircraftSystemsOutput.GearWheelsOutput = Component->CalculateGearWheelsOutput();
    TestFalse(TEXT("Missing wheel output is explicitly invalidated"),
        Component->AircraftSystemsOutput.GearWheelsOutput[1].bIsValid);
    TestTrue(TEXT("Missing wheel output cannot retain dynamic transforms"),
        Component->AircraftSystemsOutput.GearWheelsOutput[1].RotationOffset.IsNearlyZero() &&
        Component->AircraftSystemsOutput.GearWheelsOutput[1].LocationOffset.IsNearlyZero());
    TestEqual(TEXT("Missing wheel keeps stable setup radius"),
        Component->AircraftSystemsOutput.GearWheelsOutput[1].WheelRadiusCm, 35.0f);

    FWheelResultOutput& InvalidWheelOutput = Component->GearInternalOutput.Wheels[0];
    InvalidWheelOutput.RotationAngleDegrees = std::numeric_limits<float>::quiet_NaN();
    InvalidWheelOutput.AngularVelocityRadPerSecond = std::numeric_limits<float>::infinity();
    InvalidWheelOutput.SuspensionOffset = std::numeric_limits<float>::quiet_NaN();
    Component->AircraftSystemsOutput.GearWheelsOutput = Component->CalculateGearWheelsOutput();
    const FGearWheelOutput& Sanitized = Component->AircraftSystemsOutput.GearWheelsOutput[0];
    TestTrue(TEXT("Prepared transforms sanitize non-finite physics output"),
        !Sanitized.RotationOffset.ContainsNaN() && !Sanitized.LocationOffset.ContainsNaN());
    TestTrue(TEXT("Prepared scalar rates sanitize non-finite physics output"),
        FMath::IsFinite(Sanitized.WheelRPM) &&
        FMath::IsFinite(Sanitized.SuspensionCompression));

    Component->bEnableGearSystem = false;
    Component->AircraftSystemsOutput.GearWheelsOutput = Component->CalculateGearWheelsOutput();
    TestTrue(TEXT("Disabling gear clears prepared results"),
        Component->AircraftSystemsOutput.GearWheelsOutput.IsEmpty());
    return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FAircraftDiagnosticModelTest,
    "AircraftFlight.Gear.DiagnosticModel",
    EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)
bool FAircraftDiagnosticModelTest::RunTest(const FString& Parameters)
{
    UAircraftComponent* Component = NewObject<UAircraftComponent>();
    if (!TestNotNull(TEXT("Diagnostic component created"), Component)) return false;

    // 1. Initial defaults
    const FAircraftDiagnosticModel InitialModel = Component->BuildDiagnosticModel();
    TestEqual(TEXT("Initial total spring load is zero"), InitialModel.Gear.TotalSpringLoadN, 0.0f);
    TestEqual(TEXT("Initial total tire load is zero"), InitialModel.Gear.TotalTireLoadN, 0.0f);
    TestEqual(TEXT("Initial total gravity load is zero"), InitialModel.Gear.TotalGravityLoadN, 0.0f);
    TestEqual(TEXT("Initial suspension load ratio is zero"), InitialModel.Gear.SuspensionLoadRatio, 0.0f);
    TestFalse(TEXT("Initial parking brake is released"), InitialModel.Inputs.bParkingBrakeEngaged);

    // 2. Pilot inputs propagation
    Component->SetSteeringInput(0.6f);
    Component->SetDifferentialWheelBrakeInputs(0.25f, 0.85f);
    Component->SetParkingBrakeInput(true);

    const FAircraftDiagnosticModel InputModel = Component->BuildDiagnosticModel();
    TestEqual(TEXT("Raw steering percent maps correctly"), InputModel.Inputs.RawSteeringPercent, 60.0f);
    TestEqual(TEXT("Raw left brake percent maps correctly"), InputModel.Inputs.RawLeftBrakePercent, 25.0f);
    TestEqual(TEXT("Raw right brake percent maps correctly"), InputModel.Inputs.RawRightBrakePercent, 85.0f);
    TestTrue(TEXT("Parking brake engaged maps correctly"), InputModel.Inputs.bParkingBrakeEngaged);

    // 3. Wheel setups, load summation, and bottoming checks
    FAircraftWheelSetup Setup0;
    Setup0.BoneName = TEXT("NoseWheel");
    Setup0.WheelConfig.SuspensionMaxDrop = 15.0f;
    Setup0.WheelConfig.SuspensionMaxRaise = 10.0f;
    Setup0.WheelConfig.BrakeSide = EGearBrakeSide::Both;

    FAircraftWheelSetup Setup1;
    Setup1.BoneName = TEXT("MainWheel_L");
    Setup1.WheelConfig.SuspensionMaxDrop = 20.0f;
    Setup1.WheelConfig.SuspensionMaxRaise = 12.0f;
    Setup1.WheelConfig.BrakeSide = EGearBrakeSide::Left;

    Component->GearWheelSetups.Add(Setup0);
    Component->GearWheelSetups.Add(Setup1);

    // Populate AircraftSystemsOutput.PhysicsOutput and GearInternalOutput
    Component->AircraftSystemsOutput.PhysicsOutput.ParticleMassKg = 10000.0f;
    Component->AircraftSystemsOutput.PhysicsOutput.EffectiveGravityMagnitude = 9.8f;
    Component->AircraftSystemsOutput.PhysicsOutput.TotalGravityLoadN = 98000.0f;
    Component->AircraftSystemsOutput.PhysicsOutput.ParticleCenterOfMass = FVector(10.0f, 0.0f, -5.0f);
    Component->AircraftSystemsOutput.PhysicsOutput.ParticleMomentOfInertia = FVector(5000.0f, 12000.0f, 15000.0f);

    Component->GearInternalOutput.EffectiveGravityMagnitude = 9.8f;
    Component->GearInternalOutput.bAnyWheelOnGround = true;
    Component->GearInternalOutput.NumWheelsOnGround = 2;
    Component->GearInternalOutput.GroundSupportRatio = 0.95f;
    Component->GearInternalOutput.AppliedSteeringCommand = 0.5f;

    FWheelResultOutput WheelOut0;
    WheelOut0.bInContact = true;
    WheelOut0.SpringForce = 20000.0f;
    WheelOut0.WheelLoadForce = 21000.0f;
    WheelOut0.SuspensionOffset = 5.0f; // Mid-stroke
    WheelOut0.AngularVelocityRadPerSecond = -50.0f; // Forward rotation

    FWheelResultOutput WheelOut1;
    WheelOut1.bInContact = true;
    WheelOut1.SpringForce = 40000.0f;
    WheelOut1.WheelLoadForce = 42000.0f;
    WheelOut1.SuspensionOffset = 10.0f; // Below 12.0 - 0.1, not bottomed yet
    WheelOut1.AngularVelocityRadPerSecond = -100.0f;

    Component->GearInternalOutput.Wheels.Add(WheelOut0);
    Component->GearInternalOutput.Wheels.Add(WheelOut1);

    const FAircraftDiagnosticModel LoadedModel = Component->BuildDiagnosticModel();
    TestEqual(TEXT("Total spring load matches sum of wheel spring forces"),
        LoadedModel.Gear.TotalSpringLoadN, 60000.0f);
    TestEqual(TEXT("Total tire load matches sum of wheel load forces"),
        LoadedModel.Gear.TotalTireLoadN, 63000.0f);
    TestEqual(TEXT("Total gravity load matches mass * gravity"),
        LoadedModel.Gear.TotalGravityLoadN, 98000.0f);
    TestEqual(TEXT("Physics output mass matches"),
        Component->GetPhysicsOutput().ParticleMassKg, 10000.0f);
    TestEqual(TEXT("Diagnostic model mass matches physics output"),
        LoadedModel.MassAndPhysics.ParticleMassKg, 10000.0f);
    TestEqual(TEXT("Diagnostic model COM matches physics output"),
        LoadedModel.MassAndPhysics.ParticleCOM, FVector(10.0f, 0.0f, -5.0f));
    TestEqual(TEXT("Diagnostic model inertia matches physics output"),
        LoadedModel.MassAndPhysics.ParticleInertia, FVector(5000.0f, 12000.0f, 15000.0f));
    TestTrue(TEXT("Suspension load ratio computes correctly"),
        FMath::IsNearlyEqual(LoadedModel.Gear.SuspensionLoadRatio, 60000.0f / 98000.0f, 0.0001f));
    TestEqual(TEXT("Applied steering percent matches command"),
        LoadedModel.Gear.AppliedSteeringPercent, 50.0f);

    TestEqual(TEXT("Model contains two wheel diagnostics"), LoadedModel.Gear.Wheels.Num(), 2);
    TestFalse(TEXT("Wheel 0 is not bottomed"), LoadedModel.Gear.Wheels[0].bBottomed);
    TestTrue(TEXT("Wheel 0 RPM derived from angular velocity fallback"),
        LoadedModel.Gear.Wheels[0].WheelRPM > 0.0f);

    // Test bottoming trigger when offset reaches MaxRaise - 0.1f
    Component->GearInternalOutput.Wheels[1].SuspensionOffset = 11.95f; // >= 12.0 - 0.1
    const FAircraftDiagnosticModel BottomedModel = Component->BuildDiagnosticModel();
    TestTrue(TEXT("Wheel 1 triggers bottomed on stroke limit"),
        BottomedModel.Gear.Wheels[1].bBottomed);

    return true;
}

#endif
