// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Chaos/CollisionFilterData.h"
#include "LandingGear/AircraftGearPhysicsTypes.h"
#include "Simulation/AircraftPhysicsTypes.h"
namespace Chaos { class FPBDRigidsSolver; }
class USkeletalMeshComponent;
struct FCollisionResponseContainer;

// Borrowed for one solver substep. Never retained by a public output.
struct FAircraftSceneQueryContext
{
    Chaos::FPBDRigidsSolver* Solver = nullptr;
    const Chaos::FGeometryParticleHandle* Chassis = nullptr;
};
struct FAircraftGroundQueryFilter
{
    Chaos::Filter::FQueryFilterData Simple, Complex;
    uint32 IgnoredOwnerId = 0, IgnoredComponentId = 0;
    uint32 IgnoredAttachedOwnerIds[128]{};
    uint16 IgnoredAttachedOwnerCount=0;
};
bool QueryGround_Internal(const FAircraftSceneQueryContext& Context,
    const FAircraftGroundQueryFilter& Filter, const FVector& Start, const FVector& End,
    float Radius, bool bComplex, FAircraftNativeGroundHit& OutHit);

FAircraftGroundQueryFilter BuildAircraftGroundQueryFilter_GameThread(
    const FCollisionResponseContainer& Responses, const USkeletalMeshComponent* Mesh);

bool QueryGroundSample_Internal(const FAircraftSceneQueryContext& Context,
    const FAircraftGroundQueryFilter& Filter, const FVector& PositionWorldM,
    float DepthM, double SimulationTimeSeconds, FAircraftGroundSample& OutSample,
    int32* OptionalRaycastCounter=nullptr);

FAircraftGroundSample ResolveAircraftSurface_Internal(const FAircraftAtmospherePhysicsConfig& Config,
    const FVector& PositionWorldM, double SimulationTimeSeconds, const FAircraftGroundSample& Collision);
void CountAircraftSurface_Internal(const FAircraftGroundSample& Sample, FAircraftSurfaceQueryDiagnostics& Counters);
float AircraftGroundEffectQueryReach_Internal(float WingspanM, float ResidualTolerance);

// Bounded value records. GeometryIdentity is an opaque scalar identity only;
// no cached record retains or dereferences a native particle/shape/geometry pointer.
struct FAircraftGroundCandidate
{
    int32 ParticleId=INDEX_NONE, ShapeIndex=INDEX_NONE;
    uint64 GeometryIdentity=0;
    FVector BoundsMinCm=FVector::ZeroVector, BoundsMaxCm=FVector::ZeroVector;
    FVector ParticlePositionCm=FVector::ZeroVector;
    FQuat ParticleRotation=FQuat::Identity;
    uint32 StationMask=0;
    bool bStatic=false;
    bool SameGeometry(const FAircraftGroundCandidate& Other) const;
};
struct FAircraftWingGroundCache
{
    static constexpr int32 MaxCandidates=64;
    struct FObservation
    {
        FAircraftGroundSample Sample;
        FVector OriginWorldM=FVector::ZeroVector;
        bool bReusable=false;
    };
    FObservation Stations[AircraftLimits::MaxAeroStations];
    FAircraftGroundCandidate Candidates[MaxCandidates];
    uint8 CandidateCount=0;
    bool bCandidateOverflow=false;
    uint64 ConfigurationRevision=0;
    void Reset() { *this={}; }
};
void SampleAircraftWingGround_Internal(const FAircraftSceneQueryContext& Context,
    const FAircraftGroundQueryFilter& Filter, const FAircraftPhysicsConfig& Config,
    const FAircraftBodyState& Body, double SimulationTimeSeconds, FAircraftWingGroundCache& Cache,
    FAircraftGroundSamples& OutSamples, FAircraftSurfaceQueryDiagnostics& Counters);
