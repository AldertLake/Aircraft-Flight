// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Simulation/PhysicsSceneQueries.h"
#include "SQAccelerator.h"
#include "CollisionQueryFilterCallbackCore.h"
#include "PBDRigidsSolver.h"
#include "Chaos/Sphere.h"
#include "Chaos/PhysicalMaterials.h"
#include "Chaos/ISpatialAcceleration.h"
#include "Simulation/AircraftPhysicsMath.h"
#include "Algo/Sort.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/EngineTypes.h"
#include "GameFramework/Actor.h"

namespace
{
class FAircraftQueryFilter final : public FBlockAllCollisionQueryFilterCallback
{
public:
    const FAircraftSceneQueryContext& Context;
    const FAircraftGroundQueryFilter& Filter;
    FAircraftQueryFilter(const FAircraftSceneQueryContext& C, const FAircraftGroundQueryFilter& F) : Context(C), Filter(F) {}
    ECollisionQueryHitType PreFilter(const FQueryFilterData&, const Chaos::FPerShapeData&, const Chaos::FGeometryParticle&) override
    { return ECollisionQueryHitType::None; } // No external-particle path.
    ECollisionQueryHitType PreFilter(const FQueryFilterData& Query, const Chaos::FPerShapeData& Shape,
        const Chaos::FGeometryParticleHandle& Actor) override
    {
        if (&Actor == Context.Chassis) return ECollisionQueryHitType::None;
        const auto& Data = Shape.GetCombinedShapeFilterData();
        const auto& Instance = Data.GetInstanceData();
        if ((Filter.IgnoredOwnerId && Instance.GetOwnerId() == Filter.IgnoredOwnerId) ||
            (Filter.IgnoredComponentId && Instance.GetComponentId() == Filter.IgnoredComponentId))
            return ECollisionQueryHitType::None;
        for (uint16 I=0;I<Filter.IgnoredAttachedOwnerCount;++I)
            if (Instance.GetOwnerId()==Filter.IgnoredAttachedOwnerIds[I])
                return ECollisionQueryHitType::None;
        return Query.NarrowFilter(Data.GetShapeFilterData()) == Chaos::Filter::ENarrowFilterResult::Block ?
            ECollisionQueryHitType::Block : ECollisionQueryHitType::None;
    }
};
void ConvertHit(const FAircraftSceneQueryContext& Context, const ChaosInterface::FPTLocationHit& Hit,
    const FVector& Start, const FVector& Direction, FAircraftNativeGroundHit& Out)
{
    if (!FMath::IsFinite(Hit.Distance) || Hit.WorldPosition.ContainsNaN() || Hit.WorldNormal.ContainsNaN()) return;
    Out.bBlockingHit = true;
    Out.bStartPenetrating = Hit.Distance <= 0;
    Out.PenetrationDepth = FMath::Max(0.f, -Hit.Distance);
    Out.Location = Start + Direction * FMath::Max(0.f, Hit.Distance);
    Out.ImpactPoint = Hit.WorldPosition;
    Out.Normal = Hit.WorldNormal.GetSafeNormal();
    Out.ImpactNormal = Hit.FaceNormal.IsNearlyZero() ? Out.Normal : Hit.FaceNormal.GetSafeNormal();
    Out.Support = Hit.Actor;
    // Native face material selection; texture masks use the selected base material.
    // Mask UV lookup is deliberately not routed through UObject/engine user data.
    if (Hit.Shape)
    {
        const int32 MaterialCount = Hit.Shape->NumMaterials();
        const auto Geometry = Hit.Shape->GetGeometry();
        const int32 MaterialIndex = MaterialCount>1 && Geometry && Hit.FaceIndex >= 0 ? Geometry->GetMaterialIndex(Hit.FaceIndex) : 0;
        if (MaterialIndex>=0 && MaterialIndex<MaterialCount)
            if (const auto* Material = Hit.Shape->GetMaterial(MaterialIndex).GetInternal(&Context.Solver->GetSimMaterials()))
                Out.Friction = FMath::IsFinite(Material->Friction) ? FMath::Max(0.f, Material->Friction) : 1.f;
    }
}
}
bool QueryGround_Internal(const FAircraftSceneQueryContext& Context, const FAircraftGroundQueryFilter& Filter,
    const FVector& Start, const FVector& End, float Radius, bool bComplex, FAircraftNativeGroundHit& OutHit)
{
    OutHit = {};
    if (!Context.Solver || Start.ContainsNaN() || End.ContainsNaN() || !FMath::IsFinite(Radius) || Radius < 0) return false;
    const auto* Acceleration = Context.Solver->GetInternalAccelerationStructure_Internal();
    const FVector Delta = End - Start;
    const float Length = Delta.Size();
    if (!Acceleration || !FMath::IsFinite(Length) || Length <= UE_SMALL_NUMBER) return false;
    const FVector Direction = Delta / Length;
    FChaosSQAccelerator Accelerator(*Acceleration);
    FAircraftQueryFilter Callback(Context, Filter);
    ChaosInterface::FSceneQueryCommonParams Params(Callback, bComplex ? Filter.Complex : Filter.Simple, EQueryFlags::PreFilter);
    const EHitFlags Flags = EHitFlags::Position | EHitFlags::Normal | EHitFlags::Distance | EHitFlags::FaceIndex | EHitFlags::MTD;
    if (Radius > 0)
    {
        ChaosInterface::FSQHitBuffer<ChaosInterface::FPTSweepHit> Hits(true);
        Chaos::FSphere Sphere(Chaos::FVec3(0), Radius);
        Accelerator.Sweep(Sphere, FTransform(Start), Direction, Length, Hits, Flags, Params);
        if (const auto* Hit = Hits.GetBlock()) ConvertHit(Context, *Hit, Start, Direction, OutHit);
    }
    else
    {
        ChaosInterface::FSQHitBuffer<ChaosInterface::FPTRaycastHit> Hits(true);
        Accelerator.Raycast(Start, Direction, Length, Hits, Flags, Params);
        if (const auto* Hit = Hits.GetBlock()) ConvertHit(Context, *Hit, Start, Direction, OutHit);
    }
    return OutHit.bBlockingHit;
}

FAircraftGroundQueryFilter BuildAircraftGroundQueryFilter_GameThread(
    const FCollisionResponseContainer& InResponses, const USkeletalMeshComponent* Mesh)
{
    check(IsInGameThread());
    FCollisionResponseContainer Responses=InResponses;
    Responses.SetResponse(ECC_Vehicle,ECR_Ignore);
    uint64 Blocks=0,Overlaps=0;
    for(int32 Channel=0;Channel<32;++Channel)
    {
        if(Responses.GetResponse(ECollisionChannel(Channel))==ECR_Block) Blocks|=uint64(1)<<Channel;
        if(Responses.GetResponse(ECollisionChannel(Channel))==ECR_Overlap) Overlaps|=uint64(1)<<Channel;
    }
    auto Builder=Chaos::Filter::FQueryTraceFilterBuilder().SetCollisionChannelIndex(ECC_WorldDynamic)
        .SetBlockChannelMask(Blocks).SetOverlapChannelMask(Overlaps);
    FAircraftGroundQueryFilter Result;
    Result.Simple=Builder.SetFilterFlags(Chaos::EFilterFlags::SimpleCollision).Build();
    Result.Complex=Builder.SetFilterFlags(Chaos::EFilterFlags::ComplexCollision).Build();
    Result.IgnoredOwnerId=Mesh && Mesh->GetOwner() ? Mesh->GetOwner()->GetUniqueID() : 0;
    Result.IgnoredComponentId=Mesh ? Mesh->GetUniqueID() : 0;
    if (Mesh && Mesh->GetOwner())
    {
        TArray<AActor*> AttachedActors;
        Mesh->GetOwner()->GetAttachedActors(AttachedActors,true,true);
        for (const AActor* Attached : AttachedActors)
        {
            if (!Attached) continue;
            if (Result.IgnoredAttachedOwnerCount>=UE_ARRAY_COUNT(Result.IgnoredAttachedOwnerIds)) break;
            Result.IgnoredAttachedOwnerIds[Result.IgnoredAttachedOwnerCount++]=Attached->GetUniqueID();
        }
    }
    return Result;
}

bool QueryGroundSample_Internal(const FAircraftSceneQueryContext& Context,
    const FAircraftGroundQueryFilter& Filter, const FVector& PositionWorldM,
    float DepthM, double SimulationTimeSeconds, FAircraftGroundSample& OutSample, int32* RaycastCounter)
{
    OutSample={};
    if (!Context.Solver || !Context.Solver->GetInternalAccelerationStructure_Internal() ||
        PositionWorldM.ContainsNaN() || !FMath::IsFinite(DepthM) || DepthM<=0 ||
        !FMath::IsFinite(SimulationTimeSeconds)) return false;
    const FVector StartCm=PositionWorldM*100.f;
    const FVector EndCm=(PositionWorldM-FVector(0,0,DepthM))*100.f;
    const double LengthCm=(EndCm-StartCm).Size();
    if (!FMath::IsFinite(LengthCm) || LengthCm<=UE_SMALL_NUMBER || LengthCm>double(MAX_flt)) return false;
    FAircraftNativeGroundHit SimpleHit,ComplexHit;
    if (RaycastCounter) *RaycastCounter+=2;
    const bool bSimple=QueryGround_Internal(Context,Filter,StartCm,EndCm,0.f,false,SimpleHit);
    const bool bComplex=QueryGround_Internal(Context,Filter,StartCm,EndCm,0.f,true,ComplexHit);
    if (!bSimple && !bComplex)
    {
        OutSample.bQueryComplete=true;
        OutSample.TimeSeconds=SimulationTimeSeconds;
        OutSample.SearchDepthM=DepthM;
        OutSample.Source=EAircraftSurfaceReference::LowerBound;
        return false;
    }
    const FAircraftNativeGroundHit& Hit=(!bSimple || (bComplex &&
        FVector::DistSquared(StartCm,ComplexHit.ImpactPoint)<FVector::DistSquared(StartCm,SimpleHit.ImpactPoint))) ?
        ComplexHit : SimpleHit;
    if (Hit.ImpactNormal.IsNearlyZero()) return false;
    OutSample.bValid=true;
    OutSample.PointWorldM=Hit.ImpactPoint*0.01f;
    OutSample.NormalWorld=Hit.ImpactNormal.GetSafeNormal();
    OutSample.TimeSeconds=SimulationTimeSeconds;
    OutSample.Source=EAircraftSurfaceReference::Collision;
    OutSample.bQueryComplete=true;
    OutSample.SearchDepthM=DepthM;
    OutSample.bStaticSurface=Hit.Support && Hit.Support->ObjectState()==Chaos::EObjectStateType::Static;
    return true;
}

FAircraftGroundSample ResolveAircraftSurface_Internal(const FAircraftAtmospherePhysicsConfig& Config,
    const FVector& PositionWorldM, double Now, const FAircraftGroundSample& Collision)
{
    FAircraftGroundSample Result;
    if (PositionWorldM.ContainsNaN() || !FMath::IsFinite(Now)) return Result;
    const double Age=Now-Collision.TimeSeconds;
    const bool bFresh=FMath::IsFinite(Age) && Age>=-UE_DOUBLE_SMALL_NUMBER &&
        (Age<=UE_DOUBLE_SMALL_NUMBER || Age<double(Config.GroundSampleMaxAgeSeconds));
    if (Collision.bValid && bFresh && !Collision.PointWorldM.ContainsNaN() &&
        !Collision.NormalWorld.ContainsNaN() && !Collision.NormalWorld.IsNearlyZero() &&
        Collision.PointWorldM.Z<=PositionWorldM.Z+UE_SMALL_NUMBER)
    {
        Result=Collision;
        Result.NormalWorld=Result.NormalWorld.GetSafeNormal();
        Result.Source=Collision.Source==EAircraftSurfaceReference::Ocean ?
            EAircraftSurfaceReference::Ocean : EAircraftSurfaceReference::Collision;
    }
    else if (!Collision.bValid && bFresh && Collision.bQueryComplete && FMath::IsFinite(Collision.SearchDepthM) && Collision.SearchDepthM>0)
    {
        Result.bQueryComplete=true;
        Result.TimeSeconds=Collision.TimeSeconds;
        Result.SearchDepthM=Collision.SearchDepthM;
        Result.Source=EAircraftSurfaceReference::LowerBound;
    }
    const double OceanZ=double(Config.WorldSeaLevelZ_cm)*0.01;
    if (Config.bEnableOceanSurface && FMath::IsFinite(OceanZ) && PositionWorldM.Z>=OceanZ &&
        (!Result.bValid || OceanZ>Result.PointWorldM.Z))
    {
        Result={};Result.bValid=true;Result.bStaticSurface=true;
        Result.PointWorldM=FVector(PositionWorldM.X,PositionWorldM.Y,OceanZ);
        Result.TimeSeconds=Now;Result.Source=EAircraftSurfaceReference::Ocean;
    }
    return Result;
}

void CountAircraftSurface_Internal(const FAircraftGroundSample& Sample, FAircraftSurfaceQueryDiagnostics& Counters)
{
    if (Sample.bValid && Sample.Source==EAircraftSurfaceReference::Ocean) ++Counters.OceanSamples;
    else if (Sample.bValid) ++Counters.CollisionSamples;
}

float AircraftGroundEffectQueryReach_Internal(float WingspanM, float ResidualTolerance)
{
    if (!FMath::IsFinite(WingspanM) || WingspanM<=0 || !FMath::IsFinite(ResidualTolerance) ||
        ResidualTolerance<=0 || ResidualTolerance>=1) return 0;
    // Invert exp(-2.48 * (2h/b)^0.768): no arbitrary altitude threshold.
    return float(0.5*double(WingspanM)*FMath::Pow(-FMath::Loge(double(ResidualTolerance))/2.48,1.0/0.768));
}

bool FAircraftGroundCandidate::SameGeometry(const FAircraftGroundCandidate& Other) const
{
    return ParticleId==Other.ParticleId && ShapeIndex==Other.ShapeIndex && GeometryIdentity==Other.GeometryIdentity &&
        BoundsMinCm==Other.BoundsMinCm && BoundsMaxCm==Other.BoundsMaxCm &&
        ParticlePositionCm==Other.ParticlePositionCm && ParticleRotation==Other.ParticleRotation && bStatic==Other.bStatic;
}

namespace
{
class FAircraftWingCandidateVisitor final : public Chaos::ISpatialVisitor<Chaos::FAccelerationStructureHandle,Chaos::FReal>
{
public:
    const FAircraftSceneQueryContext& Context;
    FAircraftQueryFilter QueryFilter;
    Chaos::FAABB3 StationBounds[AircraftLimits::MaxAeroStations];
    FAircraftGroundCandidate Candidates[FAircraftWingGroundCache::MaxCandidates];
    uint32 EnabledMask=0, NonStaticMask=0, PotentialMask=0;
    uint8 Count=0;
    bool bOverflow=false;
    FAircraftWingCandidateVisitor(const FAircraftSceneQueryContext& C,const FAircraftGroundQueryFilter& F)
        : Context(C), QueryFilter(C,F) {}
    bool Overlap(const Chaos::TSpatialVisitorData<Chaos::FAccelerationStructureHandle>& Instance) override
    {
        const auto* Particle=Instance.Payload.GetGeometryParticleHandle_PhysicsThread();
        if (!Particle || Particle==Context.Chassis) return true;
        for (const auto& ShapeOwner:Particle->ShapesArray())
        {
            const auto* Shape=ShapeOwner.Get();
            if (!Shape || !Shape->GetQueryEnabled()) continue;
            if (QueryFilter.PreFilter(QueryFilter.Filter.Simple,*Shape,*Particle)!=ECollisionQueryHitType::Block &&
                QueryFilter.PreFilter(QueryFilter.Filter.Complex,*Shape,*Particle)!=ECollisionQueryHitType::Block) continue;
            const auto Geometry=Shape->GetGeometry();
            const bool bBounded=Particle->HasBounds() && Geometry && Geometry->HasBoundingBox();
            const auto& Bounds=Shape->GetWorldSpaceShapeBounds();
            uint32 Mask=0;
            for(uint8 I=0;I<AircraftLimits::MaxAeroStations;++I)
                if ((EnabledMask&(1u<<I)) && (!bBounded || StationBounds[I].Intersects(Bounds))) Mask|=1u<<I;
            if (!Mask) continue;
            PotentialMask|=Mask;
            const bool bStatic=bBounded && Particle->ObjectState()==Chaos::EObjectStateType::Static;
            if (!bStatic) NonStaticMask|=Mask;
            if (Count==FAircraftWingGroundCache::MaxCandidates)
            {
                bOverflow=true;PotentialMask=NonStaticMask=EnabledMask;
                return false; // Fall back to uncached full-depth queries; never drop geometry.
            }
            auto& Candidate=Candidates[Count++];
            Candidate.ParticleId=Particle->UniqueIdx().Idx;Candidate.ShapeIndex=Shape->GetShapeIndex();
            // Immutable native geometry identity is compared as a scalar, never converted back to a pointer.
            Candidate.GeometryIdentity=uint64(reinterpret_cast<UPTRINT>(Geometry));
            Candidate.BoundsMinCm=FVector(Bounds.Min());Candidate.BoundsMaxCm=FVector(Bounds.Max());
            Candidate.ParticlePositionCm=FVector(Particle->GetX());Candidate.ParticleRotation=FQuat(Particle->GetR());
            Candidate.StationMask=Mask;Candidate.bStatic=bStatic;
        }
        return true;
    }
    bool Raycast(const Chaos::TSpatialVisitorData<Chaos::FAccelerationStructureHandle>&,Chaos::FQueryFastData&) override { return true; }
    bool Sweep(const Chaos::TSpatialVisitorData<Chaos::FAccelerationStructureHandle>&,Chaos::FQueryFastData&) override { return true; }
    bool SameCandidates(uint8 Station,const FAircraftWingGroundCache& Cache) const
    {
        if (bOverflow || Cache.bCandidateOverflow) return false;
        const uint32 Bit=1u<<Station;
        uint8 I=0,J=0;
        for(;;)
        {
            while(I<Count && !(Candidates[I].StationMask&Bit))++I;
            while(J<Cache.CandidateCount && !(Cache.Candidates[J].StationMask&Bit))++J;
            if(I==Count || J==Cache.CandidateCount)return I==Count && J==Cache.CandidateCount;
            if(!Candidates[I].SameGeometry(Cache.Candidates[J]))return false;
            ++I;++J;
        }
    }
};
}

void SampleAircraftWingGround_Internal(const FAircraftSceneQueryContext& Context,
    const FAircraftGroundQueryFilter& Filter, const FAircraftPhysicsConfig& Config,
    const FAircraftBodyState& Body, double Now, FAircraftWingGroundCache& Cache,
    FAircraftGroundSamples& OutSamples, FAircraftSurfaceQueryDiagnostics& Counters)
{
    OutSamples={};OutSamples.Count=FMath::Min(uint32(Config.Geometry.StationsCount),AircraftLimits::MaxAeroStations);
    if (Cache.ConfigurationRevision!=Config.Revision) { Cache.Reset();Cache.ConfigurationRevision=Config.Revision; }
    FAircraftWingCandidateVisitor Visitor(Context,Filter);
    FVector Positions[AircraftLimits::MaxAeroStations];
    Chaos::FAABB3 Union=Chaos::FAABB3::EmptyAABB();
    const double Reach=Config.Aerodynamics.GroundEffectQueryReachM;
    if (!FMath::IsFinite(Reach) || Reach<=0 || !FMath::IsFinite(Now)) { Cache.Reset();return; }
    for(uint8 I=0;I<OutSamples.Count;++I)
    {
        const auto& Station=Config.Geometry.Stations[I];
        if (!Station.bEnabled || !Station.bEnableGroundEffect || Station.Role!=EAircraftAeroStationRole::Wing)
        { Cache.Stations[I]={};continue; }
        Positions[I]=Body.DatumWorldM+Body.Orientation.RotateVector(AircraftPhysicsMath::PolarUEToFRD_Internal(Station.PositionDatumFRDM));
        if (Positions[I].ContainsNaN()) { Cache.Stations[I]={};continue; }
        Visitor.EnabledMask|=1u<<I;
        // A neighborhood, rather than a COM gate or a thin vertical column, retains nearby sloped surfaces.
        const FVector Center=Positions[I]*100.0;
        const FVector Extent((Reach+double(Config.Atmosphere.GroundSampleReuseDistanceM))*100.0);
        Visitor.StationBounds[I]=Chaos::FAABB3(Chaos::FVec3(Center-Extent),Chaos::FVec3(Center+Extent));
        Union.GrowToInclude(Visitor.StationBounds[I]);
    }
    if (!Visitor.EnabledMask) { Cache.CandidateCount=0;Cache.bCandidateOverflow=false;return; }
    const auto* Acceleration=Context.Solver ? Context.Solver->GetInternalAccelerationStructure_Internal() : nullptr;
    if (Acceleration)
    {
        ++Counters.BroadphasePasses;
        Acceleration->Overlap(Union,Visitor);
        if (Visitor.bOverflow) ++Counters.CandidateOverflows;
        // Sort once in place, then compare each wing's candidate subset in linear time.
        Algo::Sort(MakeArrayView(Visitor.Candidates,Visitor.Count),[](const auto& A,const auto& B)
        { return A.ParticleId!=B.ParticleId ? A.ParticleId<B.ParticleId : A.ShapeIndex<B.ShapeIndex; });
    }
    for(uint8 I=0;I<OutSamples.Count;++I) if(Visitor.EnabledMask&(1u<<I))
    {
        auto& Observation=Cache.Stations[I];
        FAircraftGroundSample Collision;
        const uint32 Bit=1u<<I;
        if (!Acceleration) Observation={};
        else if (!(Visitor.PotentialMask&Bit))
        {
            ++Counters.BroadphaseSkips;
            Observation={}; // An empty volume is proven again each substep, never guessed from a cached ray miss.
        }
        else
        {
            const double Age=Now-Observation.Sample.TimeSeconds;
            const double Budget=Config.Atmosphere.GroundSampleReuseDistanceM;
            const bool bReuse=Observation.bReusable && !(Visitor.NonStaticMask&Bit) && Age>=0 &&
                Age<double(Config.Atmosphere.GroundSampleMaxAgeSeconds) && Budget>0 &&
                FVector::DistSquared(Positions[I],Observation.OriginWorldM)<=Budget*Budget && Visitor.SameCandidates(I,Cache);
            if(bReuse) { Collision=Observation.Sample;++Counters.CacheReuses; }
            else
            {
                double Depth=Config.Atmosphere.TerrainQueryDepthM;
                if(!Visitor.bOverflow && !(Visitor.NonStaticMask&Bit))
                {
                    double LowestZ=Positions[I].Z*100.0;
                    for(uint8 J=0;J<Visitor.Count;++J) if(Visitor.Candidates[J].StationMask&Bit)
                        LowestZ=FMath::Min(LowestZ,Visitor.Candidates[J].BoundsMinCm.Z);
                    // Include the bound endpoint by Chaos query precision; retain full depth for unbounded/non-static geometry.
                    Depth=FMath::Min(Depth,FMath::Max(0.0,Positions[I].Z-LowestZ*0.01)+double(UE_KINDA_SMALL_NUMBER));
                }
                QueryGroundSample_Internal(Context,Filter,Positions[I],float(Depth),Now,Collision,&Counters.StationRaycasts);
                Observation.Sample=Collision;Observation.OriginWorldM=Positions[I];
                Observation.bReusable=Collision.bValid && Collision.bStaticSurface && !(Visitor.NonStaticMask&Bit) && !Visitor.bOverflow;
            }
        }
        OutSamples.Samples[I]=ResolveAircraftSurface_Internal(Config.Atmosphere,Positions[I],Now,Collision);
        CountAircraftSurface_Internal(OutSamples.Samples[I],Counters);
    }
    Cache.CandidateCount=Visitor.Count;Cache.bCandidateOverflow=Visitor.bOverflow;
    for(uint8 I=0;I<Visitor.Count;++I) Cache.Candidates[I]=Visitor.Candidates[I];
}
