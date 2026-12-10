// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "MassBalance/PhysicsMassBalance.h"
#include <limits>
#include "Configuration/AircraftConfigSnapshot.h"

#include "Simulation/AircraftPhysicsMath.h"
#include "Chaos/MassProperties.h"
#include "Chaos/Matrix.h"
#include "Chaos/Particle/ParticleUtilities.h"

namespace
{
double InertiaTensorScale(const FVector& D,const FVector& O)
{
    return FMath::Max(FMath::Max3(FMath::Abs(D.X),FMath::Abs(D.Y),FMath::Abs(D.Z)),
        FMath::Max3(FMath::Abs(O.X),FMath::Abs(O.Y),FMath::Abs(O.Z)));
}

struct FTensorAccumulator
{
    double Mass=0;
    FVector First=FVector::ZeroVector;
    FVector DatumDiagonal=FVector::ZeroVector;
    FVector DatumOffDiagonal=FVector::ZeroVector;

    void Add(double InMass, const FVector& Centroid, const FVector& Diagonal,
        const FVector& OffDiagonal, double Sign=1.0)
    {
        const double M=InMass*Sign;
        Mass+=M;
        First+=Centroid*M;
        const double X=Centroid.X,Y=Centroid.Y,Z=Centroid.Z;
        DatumDiagonal+=Diagonal*Sign+FVector(M*(Y*Y+Z*Z),M*(X*X+Z*Z),M*(X*X+Y*Y));
        DatumOffDiagonal+=OffDiagonal*Sign+FVector(-M*X*Y,-M*X*Z,-M*Y*Z);
    }

    bool Finish(FAircraftMassProperties& Out) const
    {
        Out={};
        if(!FMath::IsFinite(Mass) || Mass<=UE_SMALL_NUMBER) return false;
        const FVector C=First/Mass;
        if(C.ContainsNaN()) return false;
        const double X=C.X,Y=C.Y,Z=C.Z;
        Out.MassKg=Mass;
        Out.COMDatumM=C;
        Out.InertiaDiagonalKgM2=DatumDiagonal-FVector(Mass*(Y*Y+Z*Z),Mass*(X*X+Z*Z),Mass*(X*X+Y*Y));
        Out.InertiaOffDiagonalKgM2=DatumOffDiagonal+FVector(Mass*X*Y,Mass*X*Z,Mass*Y*Z);
        Out.bValid=IsAircraftInertiaTensorSPD_Internal(Out.InertiaDiagonalKgM2,Out.InertiaOffDiagonalKgM2);
        return Out.bValid;
    }
};

bool IsTargetLost(const FAircraftDamagePhysicsConfig& Config, const FAircraftDamageState& Damage,
    EAircraftDamageTargetType Type, int32 DomainIndex)
{
    for(uint8 I=0;I<Config.TargetCount;++I)
        if(Config.Targets[I].TargetType==Type && Config.Targets[I].DomainIndex==DomainIndex)
        {
            int32 Target=I;
            for(uint32 Depth=0;Depth<AircraftLimits::MaxDamageTargets && Target>=0 && Target<Config.TargetCount;++Depth)
            {if(Damage.Targets[Target].bSevered)return true;Target=Config.Targets[Target].ParentTargetIndex;}
            return false;
        }
    return false;
}

float TargetDamage(const FAircraftDamagePhysicsConfig& Config, const FAircraftDamageState& Damage,
    EAircraftDamageTargetType Type, int32 DomainIndex)
{
    float Result=0;
    for(uint8 I=0;I<Config.TargetCount;++I)
        if(Config.Targets[I].TargetType==Type && Config.Targets[I].DomainIndex==DomainIndex)
            Result=FMath::Max(Result,Damage.Targets[I].AppliedDamage);
    return FMath::Clamp(Result,0.f,1.f);
}

bool Diagonalize_Internal(FAircraftMassProperties& Mass)
{
    const FVector& D=Mass.InertiaDiagonalKgM2;
    const FVector& O=Mass.InertiaOffDiagonalKgM2;
    Mass.bValid=false;
    if(!IsAircraftInertiaTensorSPD_Internal(D,O))return false;
    // Normalize before the eigensolve as well: its numerical convergence must
    // not depend on the chosen SI magnitude. Restore physical units afterwards.
    const double Scale=InertiaTensorScale(D,O);
    Chaos::FMatrix33 Tensor(D.X/Scale,O.X/Scale,O.Y/Scale,D.Y/Scale,O.Z/Scale,D.Z/Scale);
    const Chaos::FRotation3 Rotation=Chaos::TransformToLocalSpace(Tensor);
    Mass.PrincipalKgM2=FVector(Tensor.M[0][0],Tensor.M[1][1],Tensor.M[2][2])*Scale;
    Mass.PrincipalOrientation=FQuat(Rotation);
    if(Mass.PrincipalOrientation.ContainsNaN() || Mass.PrincipalOrientation.SizeSquared()<=0)return false;
    Mass.PrincipalOrientation.Normalize();
    Mass.bValid=!Mass.PrincipalKgM2.ContainsNaN() && Mass.PrincipalKgM2.GetMin()>0 &&
        !Mass.PrincipalOrientation.ContainsNaN() && Mass.PrincipalOrientation.IsNormalized();
    return Mass.bValid;
}

FVector TankSchedule(const FAircraftCurveTablePoolPhysics& Pool, FAircraftTableHandle Handle, float Fill)
{
    return FVector(EvaluateTable_Internal(Pool,Handle,FVector(Fill,0,0),0.f),
        EvaluateTable_Internal(Pool,Handle,FVector(Fill,1,0),0.f),
        EvaluateTable_Internal(Pool,Handle,FVector(Fill,2,0),0.f));
}

FVector TankCentroid(const FAircraftCurveTablePoolPhysics& Pool, const FAircraftFuelTankPhysics& Tank, double FuelKg)
{
    const float Fill=Tank.CapacityKg>UE_SMALL_NUMBER ? FMath::Clamp(float(FuelKg/Tank.CapacityKg),0.f,1.f) : 0.f;
    if(Tank.CentroidVersusFill.Index<Pool.TableCount)
        return TankSchedule(Pool,Tank.CentroidVersusFill,Fill);
    return FMath::Lerp(Tank.EmptyCentroidM,Tank.CentroidM,Fill);
}

FVector TankInertia(const FAircraftCurveTablePoolPhysics& Pool, const FAircraftFuelTankPhysics& Tank, double FuelKg)
{
    const float Fill=Tank.CapacityKg>UE_SMALL_NUMBER ? FMath::Clamp(float(FuelKg/Tank.CapacityKg),0.f,1.f) : 0.f;
    if(Tank.InertiaVersusFill.Index<Pool.TableCount)
        return TankSchedule(Pool,Tank.InertiaVersusFill,Fill);
    return FMath::Lerp(Tank.EmptyLocalInertiaKgM2,Tank.LocalInertiaKgM2,Fill);
}
}

bool IsAircraftInertiaTensorSPD_Internal(const FVector& Diagonal,const FVector& OffDiagonal)
{
    if(Diagonal.ContainsNaN() || OffDiagonal.ContainsNaN())return false;
    const double Scale=InertiaTensorScale(Diagonal,OffDiagonal);
    if(!(Scale>0))return false;
    // A fixed 3x3 Cholesky test on I/Scale. The margin bounds roundoff in
    // dimensionless Schur pivots; it is not an inertia floor or regularization.
    constexpr double PivotTolerance=64.0*std::numeric_limits<double>::epsilon();
    // Divide components directly so a reciprocal cannot overflow for tiny Scale.
    const FVector D(Diagonal.X/Scale,Diagonal.Y/Scale,Diagonal.Z/Scale);
    const FVector O(OffDiagonal.X/Scale,OffDiagonal.Y/Scale,OffDiagonal.Z/Scale);
    if(!(D.X>PivotTolerance))return false;
    const double L00=FMath::Sqrt(D.X),L10=O.X/L00,L20=O.Y/L00;
    const double P11=D.Y-L10*L10;
    if(!FMath::IsFinite(P11) || P11<=PivotTolerance)return false;
    const double L21=(O.Z-L20*L10)/FMath::Sqrt(P11);
    const double P22=D.Z-L20*L20-L21*L21;
    return FMath::IsFinite(P22) && P22>PivotTolerance;
}

bool BuildDryCorePartition_Internal(FAircraftMassBalancePhysicsConfig& Mass,
    const FAircraftDamagePhysicsConfig& Damage, FString& OutError)
{
    FTensorAccumulator Core;
    Core.Add(Mass.DryMassKg,Mass.DryCOMDatumM,
        FVector(Mass.MomentOfInertia_Roll,Mass.MomentOfInertia_Pitch,Mass.MomentOfInertia_Yaw),
        Mass.InertiaOffDiagonalKgM2);
    for(uint8 I=0;I<Damage.TargetCount;++I)
    {
        const auto& Target=Damage.Targets[I];
        if(Target.StructuralMassKg>0)
            Core.Add(Target.StructuralMassKg,Target.StructuralCentroidDatumM,
                Target.StructuralInertiaDiagonalKgM2,Target.StructuralInertiaOffDiagonalKgM2,-1.0);
    }
    FAircraftMassProperties Result;
    if(!Core.Finish(Result))
    {
        OutError=TEXT("Damage structural partition leaves a retained dry core with non-positive mass or non-finite, non-SPD, or numerically unresolved inertia.");
        Mass.bCorePartitionValid=false;
        return false;
    }
    Mass.CoreDryMassKg=Result.MassKg;
    Mass.CoreDryCOMDatumM=Result.COMDatumM;
    Mass.CoreDryInertiaDiagonalKgM2=Result.InertiaDiagonalKgM2;
    Mass.CoreDryInertiaOffDiagonalKgM2=Result.InertiaOffDiagonalKgM2;
    Mass.bCorePartitionValid=true;
    return true;
}

FAircraftFuelInput MakeInitialFuelCommandInput_Internal(const FAircraftMassBalancePhysicsConfig& Config)
{
    FAircraftFuelInput Input;
    for(uint8 I=0; I<Config.TransfersCount; ++I)
        if(Config.Transfers[I].bInitiallyEnabled) Input.FuelTransferEnabledMask |= 1u << I;
    return Input;
}

void InitializeMassBalance_Internal(const FAircraftMassBalancePhysicsConfig& Config,
    FAircraftPhysicsState& State)
{
    State.Fuel={};
    for(uint8 I=0;I<Config.TanksCount;++I)
    {
        State.Fuel.Tanks[I].bAttached=Config.Tanks[I].bAttached;
        State.Fuel.Tanks[I].FuelKg=Config.Tanks[I].bAttached?FMath::Clamp<double>(Config.Tanks[I].InitialFuelKg,0,Config.Tanks[I].CapacityKg):0;
    }
    for(uint8 I=0;I<Config.TransfersCount;++I) State.Fuel.TransferEnabled[I]=Config.Transfers[I].bInitiallyEnabled;
    State.Fuel.bInitialized=true;
    State.Mass={};
}

void SynchronizeFuelDamage_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Damage, FAircraftFuelState& State)
{
    for(uint8 I=0;I<Config.MassBalance.TanksCount;++I)
    {
        auto& Tank=State.Tanks[I];
        if(Tank.bAttached && IsTargetLost(Config.Damage,Damage,EAircraftDamageTargetType::FuelTank,I))
        {
            const double Removed=FMath::Max(0.0,Tank.FuelKg);
            Tank.DetachedFuelKg+=Removed;
            State.TotalDetachedFuelKg+=Removed;
            Tank.FuelKg=Tank.ReservedKg=0;
            Tank.bAttached=false;
        }
    }
}

void AllocateFuel_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftFuelInput& Input,
    const FAircraftFuelDemand& Demand, const FAircraftDamageState& Damage,
    FAircraftFuelState& State, FAircraftFuelAllocation& Out)
{
    Out={}; Out.Count=Demand.Count;
    if(Step.DtSeconds<=0) return;
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
        State.Tanks[T].bFeedValveOpen=(Input.TankFeedOpenMask&(1u<<T))!=0;
    SynchronizeFuelDamage_Internal(Config,Damage,State);
    if(Config.Fidelity.bInfiniteFuel)
    {
        for(uint8 E=0;E<Demand.Count;++E) Out.DeliveredKgPerSecond[E]=FMath::Max(0.0,Demand.RequestedKgPerSecond[E]);
        return;
    }
    SynchronizeFuelDamage_Internal(Config,Damage,State);
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T) State.Tanks[T].ReservedKg=0;

    double EngineDemandMass[AircraftLimits::MaxEngines]{};
    for(uint8 E=0;E<Demand.Count;++E)
        EngineDemandMass[E]+=FMath::Max(0.0,Demand.RequestedKgPerSecond[E])*Step.DtSeconds;

    int32 Priorities[AircraftLimits::MaxTanks]{};
    uint8 PriorityCount=0;
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
    {
        const int32 Value=Config.MassBalance.Tanks[T].Priority;
        uint8 Position=0;
        while(Position<PriorityCount && Priorities[Position]>Value) ++Position;
        if(Position<PriorityCount && Priorities[Position]==Value) continue;
        for(uint8 J=PriorityCount;J>Position;--J) Priorities[J]=Priorities[J-1];
        Priorities[Position]=Value;
        ++PriorityCount;
    }
    double EngineTankMass[AircraftLimits::MaxEngines][AircraftLimits::MaxTanks]{};
    double EngineRemaining[AircraftLimits::MaxEngines]{};
    for(uint8 G=0;G<Demand.Count;++G) EngineRemaining[G]=EngineDemandMass[G];
    double TotalDemandForTolerance=0;for(uint8 E=0;E<Demand.Count;++E)TotalDemandForTolerance+=EngineDemandMass[E];
    const double FlowTolerance=FMath::Max(1.e-12,64.0*std::numeric_limits<double>::epsilon()*TotalDemandForTolerance);
    for(uint8 P=0;P<PriorityCount;++P)
    {
        const int32 Priority=Priorities[P];
        double TankRemaining[AircraftLimits::MaxTanks]{};
        double TankWeight[AircraftLimits::MaxTanks]{};
        double PathRemaining[AircraftLimits::MaxEngines][AircraftLimits::MaxTanks]{};
        for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
        {
            const auto& TankCfg=Config.MassBalance.Tanks[T];
            const auto& Tank=State.Tanks[T];
            if(!Tank.bAttached || !Tank.bFeedValveOpen || TankCfg.Priority!=Priority) continue;
            const double Usable=FMath::Max(0.0,Tank.FuelKg-TankCfg.UnusableFuelKg-Tank.ReservedKg);
            TankWeight[T]=Usable;
            TankRemaining[T]=TankCfg.MaxFlowKgPerSecond>0?
                FMath::Min(Usable,double(TankCfg.MaxFlowKgPerSecond)*Step.DtSeconds):Usable;
        }
        for(uint8 E=0;E<Demand.Count;++E)
            for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
                if(Input.bCrossfeedOpen || (Config.Engines[E].FuelTankMask&(1u<<T)))
                    PathRemaining[E][T]=TankRemaining[T];
        // Simultaneous bounded water filling: all engines propose against the same
        // source snapshot, then contested tank capacity is shared proportionally.
        uint8 ActiveTanks=0;for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)ActiveTanks+=TankRemaining[T]>FlowTolerance;
        // Each productive round exhausts a tank or satisfies all remaining engines.
        for(uint8 Round=0;Round<ActiveTanks+1;++Round)
        {
            double Unmet=0;for(uint8 E=0;E<Demand.Count;++E)Unmet+=EngineRemaining[E];
            if(Unmet<=FlowTolerance)break;
            ++Out.Diagnostics.FeedRounds;
            double Proposal[AircraftLimits::MaxEngines][AircraftLimits::MaxTanks]{};
            double TankProposal[AircraftLimits::MaxTanks]{};
            for(uint8 G=0;G<Demand.Count;++G)
            {
                if(EngineRemaining[G]<=1.e-12) continue;
                double WeightSum=0;
                for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
                    if(TankRemaining[T]>1.e-12 && PathRemaining[G][T]>1.e-12) WeightSum+=TankWeight[T];
                if(WeightSum<=0) continue;
                for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
                {
                    if(TankRemaining[T]<=1.e-12 || PathRemaining[G][T]<=1.e-12) continue;
                    Proposal[G][T]=FMath::Min3(EngineRemaining[G]*TankWeight[T]/WeightSum,
                        PathRemaining[G][T],TankRemaining[T]);
                    TankProposal[T]+=Proposal[G][T];
                }
            }
            double Progress=0;
            for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
            {
                if(TankProposal[T]<=0) continue;
                const double Scale=FMath::Min(1.0,TankRemaining[T]/TankProposal[T]);
                for(uint8 G=0;G<Demand.Count;++G)
                {
                    const double Share=Proposal[G][T]*Scale;
                    EngineTankMass[G][T]+=Share;
                    EngineRemaining[G]=FMath::Max(0.0,EngineRemaining[G]-Share);
                    PathRemaining[G][T]=FMath::Max(0.0,PathRemaining[G][T]-Share);
                    TankRemaining[T]=FMath::Max(0.0,TankRemaining[T]-Share);
                    State.Tanks[T].ReservedKg+=Share;
                    Progress+=Share;
                }
            }
            if(Progress<=1.e-12) break;
        }
    }
    // Proportional proposals alone can strand usable fuel with overlapping
    // plumbing (A-only engine versus A/B engine). Complete the feasible flow
    // through residual alternating paths, moving another engine's reservation
    // to a spare tank without reducing its delivered quantity.
    constexpr uint8 TankNode=AircraftLimits::MaxEngines;
    constexpr uint8 NodeCount=AircraftLimits::MaxEngines+AircraftLimits::MaxTanks;
    uint16 Eligible[AircraftLimits::MaxEngines]{};
    double Spare[AircraftLimits::MaxTanks]{};
    uint8 Order[AircraftLimits::MaxEngines]{};
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
    {
        const auto& Tank=State.Tanks[T];const auto& TC=Config.MassBalance.Tanks[T];
        if(!Tank.bAttached || !Tank.bFeedValveOpen)continue;
        const double Usable=FMath::Max(0.0,Tank.FuelKg-TC.UnusableFuelKg);
        const double Capacity=TC.MaxFlowKgPerSecond>0?FMath::Min(Usable,double(TC.MaxFlowKgPerSecond)*Step.DtSeconds):Usable;
        Spare[T]=FMath::Max(0.0,Capacity-Tank.ReservedKg);
        for(uint8 E=0;E<Demand.Count;++E)
            if(Input.bCrossfeedOpen || (Config.Engines[E].FuelTankMask&(1u<<T)))Eligible[E]|=uint16(1u<<T);
    }
    // Canonical plumbing/demand order keeps residual tie-breaking independent
    // of engine installation order. Equivalent plumbing is averaged below.
    for(uint8 E=0;E<Demand.Count;++E)
    {
        uint8 At=E;
        while(At && (Eligible[Order[At-1]]>Eligible[E] ||
            (Eligible[Order[At-1]]==Eligible[E] && EngineDemandMass[Order[At-1]]>EngineDemandMass[E])))
        {Order[At]=Order[At-1];--At;}
        Order[At]=E;
    }
    uint32 Links=0;
    for(uint8 E=0;E<Demand.Count;++E)for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)Links+=(Eligible[E]&(1u<<T))!=0;
    // Include implicit source->engine and tank->sink edges in the E-K bound.
    const uint32 LiveNodes=2+Demand.Count+Config.MassBalance.TanksCount;
    const uint32 MaxAugmentations=LiveNodes*(Links+Demand.Count+Config.MassBalance.TanksCount);
    Out.Diagnostics.AugmentationLimit=MaxAugmentations;
    for(uint32 Pass=0;Pass<MaxAugmentations;++Pass)
    {
        double Unmet=0;for(uint8 E=0;E<Demand.Count;++E)Unmet+=EngineRemaining[E];
        if(Unmet<=FlowTolerance)break;
        int16 Parent[NodeCount];for(auto& V:Parent)V=-1;
        uint8 Queue[NodeCount]{},Head=0,Tail=0;
        for(uint8 I=0;I<Demand.Count;++I)
        {const uint8 E=Order[I];if(EngineRemaining[E]>1.e-12){Parent[E]=-2;Queue[Tail++]=E;}}
        int16 End=-1;
        while(Head<Tail && End<0)
        {
            const uint8 N=Queue[Head++];
            if(N<TankNode)
            {
                for(uint8 P=0;P<PriorityCount && End<0;++P)
                    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
                    {
                        const uint8 TN=TankNode+T;
                        if(Config.MassBalance.Tanks[T].Priority!=Priorities[P] || !(Eligible[N]&(1u<<T)) || Parent[TN]!=-1)continue;
                        Parent[TN]=N;Queue[Tail++]=TN;
                        if(Spare[T]>1.e-12){End=TN;break;}
                    }
            }
            else
            {
                const uint8 T=N-TankNode;
                for(uint8 I=0;I<Demand.Count;++I)
                {const uint8 E=Order[I];if(Parent[E]==-1 && EngineTankMass[E][T]>1.e-12){Parent[E]=N;Queue[Tail++]=E;}}
            }
        }
        if(End<0)break;
        double Amount=Spare[End-TankNode];int16 N=End;
        while(Parent[N]>=0)
        {const int16 From=Parent[N];if(From>=TankNode)Amount=FMath::Min(Amount,EngineTankMass[N][From-TankNode]);N=From;}
        const uint8 Root=uint8(N);Amount=FMath::Min(Amount,EngineRemaining[Root]);
        if(!(Amount>0) || !FMath::IsFinite(Amount)){Out.Diagnostics.bNonProgress=true;break;}
        ++Out.Diagnostics.Augmentations;
        Out.Diagnostics.bCeilingExhausted=Pass+1==MaxAugmentations;
        for(N=End;Parent[N]>=0;N=Parent[N])
        {
            const int16 From=Parent[N];
            if(N>=TankNode)EngineTankMass[From][N-TankNode]+=Amount;
            else EngineTankMass[N][From-TankNode]-=Amount;
        }
        Spare[End-TankNode]-=Amount;EngineRemaining[Root]=FMath::Max(0.0,EngineRemaining[Root]-Amount);
    }
    // Equivalent engine plumbing shares every tank in proportion to demand.
    // This also removes arbitrary source assignment among equivalent BFS roots.
    for(uint8 I=0;I<Demand.Count;)
    {
        uint8 End=I+1;while(End<Demand.Count && Eligible[Order[End]]==Eligible[Order[I]])++End;
        double TotalRequest=0;double Sources[AircraftLimits::MaxTanks]{};
        for(uint8 J=I;J<End;++J)
        {const uint8 E=Order[J];TotalRequest+=EngineDemandMass[E];for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)Sources[T]+=EngineTankMass[E][T];}
        for(uint8 J=I;J<End;++J)
        {
            const uint8 E=Order[J];const double Share=TotalRequest>0?EngineDemandMass[E]/TotalRequest:0;
            double Delivered=0;
            for(uint8 T=0;T<Config.MassBalance.TanksCount;++T){EngineTankMass[E][T]=Sources[T]*Share;Delivered+=EngineTankMass[E][T];}
            EngineRemaining[E]=FMath::Max(0.0,EngineDemandMass[E]-Delivered);
        }
        I=End;
    }
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
    {State.Tanks[T].ReservedKg=0;for(uint8 E=0;E<Demand.Count;++E)State.Tanks[T].ReservedKg+=EngineTankMass[E][T];}
    for(uint8 E=0;E<Demand.Count;++E)
    {
        const double Reserved=EngineDemandMass[E]-EngineRemaining[E];
        Out.DeliveredKgPerSecond[E]=Reserved/Step.DtSeconds;
        Out.Starved[E]=Reserved+1.e-9<EngineDemandMass[E];
        for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)Out.SourceMassKg[E][T]=EngineTankMass[E][T];
        Out.TotalReservedKg+=Reserved;
    }
}

void CommitFuel_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftFuelInput& Input,
    const FAircraftFuelAllocation& Allocation, const float* ActualFuelFlowKgPerSecond,
    const FAircraftDamageState& Damage, FAircraftFuelState& State,FAircraftFuelSearchDiagnostics* Diagnostics)
{
    if(Diagnostics)*Diagnostics={};
    if(Step.DtSeconds<=0) return;
    SynchronizeFuelDamage_Internal(Config,Damage,State);
    double BurnByTank[AircraftLimits::MaxTanks]{};
    for(uint8 E=0;!Config.Fidelity.bInfiniteFuel && E<Allocation.Count;++E)
    {
        const double ReservedRate=Allocation.DeliveredKgPerSecond[E];
        if(!(ReservedRate>0))continue;
        const double Fraction=FMath::Clamp<double>(ActualFuelFlowKgPerSecond?ActualFuelFlowKgPerSecond[E]:0,0,ReservedRate)/ReservedRate;
        for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
            BurnByTank[T]+=Allocation.SourceMassKg[E][T]*Fraction;
    }
    // The allocation already owns the source masses. Debit their consumed
    // fraction once per tank, without a second physical-size cutoff per engine.
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
    {
        if(!Config.Fidelity.bInfiniteFuel)
            State.Tanks[T].FuelKg=FMath::Max(0.0,State.Tanks[T].FuelKg-BurnByTank[T]);
        State.Tanks[T].ReservedKg=0;
    }

    double SourceRemaining[AircraftLimits::MaxTanks]{};
    double DestinationRemaining[AircraftLimits::MaxTanks]{};
    double EdgeRemaining[32]{};
    double Accepted[32]{};
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
    {
        const auto& TankCfg=Config.MassBalance.Tanks[T];
        const auto& Tank=State.Tanks[T];
        if(!Tank.bAttached) continue;
        SourceRemaining[T]=FMath::Max(0.0,Tank.FuelKg-TankCfg.UnusableFuelKg);
        DestinationRemaining[T]=FMath::Max(0.0,double(TankCfg.CapacityKg)-Tank.FuelKg);
        if(TankCfg.MaxFlowKgPerSecond>0)
        {
            SourceRemaining[T]=FMath::Min(SourceRemaining[T],
                FMath::Max(0.0,double(TankCfg.MaxFlowKgPerSecond)*Step.DtSeconds-BurnByTank[T]));
            DestinationRemaining[T]=FMath::Min(DestinationRemaining[T],
                double(TankCfg.MaxFlowKgPerSecond)*Step.DtSeconds);
        }
    }
    for(uint8 I=0;I<Config.MassBalance.TransfersCount;++I)
    {
        State.TransferEnabled[I]=(Input.FuelTransferEnabledMask&(1u<<I))!=0;
        if(State.TransferEnabled[I])
            EdgeRemaining[I]=double(Config.MassBalance.Transfers[I].MaxFlowKgPerSecond)*Step.DtSeconds;
    }
    // Progressive filling against one inventory snapshot. A round retires at
    // least one edge (its own cap or an exhausted endpoint), so <= edge count.
    bool Active[32]{};double Weight[32]{};
    for(uint8 I=0;I<Config.MassBalance.TransfersCount;++I)
    {
        const auto& E=Config.MassBalance.Transfers[I];
        if(E.SourceTankIndex<0 || E.DestinationTankIndex<0 || E.SourceTankIndex>=Config.MassBalance.TanksCount || E.DestinationTankIndex>=Config.MassBalance.TanksCount)continue;
        Weight[I]=EdgeRemaining[I];Active[I]=Weight[I]>0 && SourceRemaining[E.SourceTankIndex]>0 && DestinationRemaining[E.DestinationTankIndex]>0;
    }
    for(uint8 Round=0;Round<Config.MassBalance.TransfersCount;++Round)
    {
        double SourceWeight[AircraftLimits::MaxTanks]{},DestinationWeight[AircraftLimits::MaxTanks]{};
        double Fraction=1;bool Any=false;int32 LimitingEdge=-1,LimitingSource=-1,LimitingDestination=-1;
        for(uint8 I=0;I<Config.MassBalance.TransfersCount;++I)if(Active[I])
        {
            Any=true;const auto& E=Config.MassBalance.Transfers[I];
            SourceWeight[E.SourceTankIndex]+=Weight[I];DestinationWeight[E.DestinationTankIndex]+=Weight[I];
            const double F=EdgeRemaining[I]/Weight[I];
            if(F<=Fraction){Fraction=F;LimitingEdge=I;LimitingSource=LimitingDestination=-1;}
        }
        if(!Any)break;
        for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
        {
            if(SourceWeight[T]>0 && SourceRemaining[T]/SourceWeight[T]<Fraction)
            {Fraction=SourceRemaining[T]/SourceWeight[T];LimitingSource=T;LimitingEdge=LimitingDestination=-1;}
            if(DestinationWeight[T]>0 && DestinationRemaining[T]/DestinationWeight[T]<Fraction)
            {Fraction=DestinationRemaining[T]/DestinationWeight[T];LimitingDestination=T;LimitingEdge=LimitingSource=-1;}
        }
        if(Diagnostics)++Diagnostics->TransferRounds;
        for(uint8 I=0;I<Config.MassBalance.TransfersCount;++I)if(Active[I])
        {
            const auto& E=Config.MassBalance.Transfers[I];const double Moved=Weight[I]*Fraction;
            Accepted[I]+=Moved;EdgeRemaining[I]=FMath::Max(0.0,EdgeRemaining[I]-Moved);
            SourceRemaining[E.SourceTankIndex]=FMath::Max(0.0,SourceRemaining[E.SourceTankIndex]-Moved);
            DestinationRemaining[E.DestinationTankIndex]=FMath::Max(0.0,DestinationRemaining[E.DestinationTankIndex]-Moved);
        }
        // Pin the mathematically limiting resource to zero; this removes only
        // subtraction roundoff, never an unserved physical flow allowance.
        if(LimitingEdge>=0)EdgeRemaining[LimitingEdge]=0;
        if(LimitingSource>=0)SourceRemaining[LimitingSource]=0;
        if(LimitingDestination>=0)DestinationRemaining[LimitingDestination]=0;
        for(uint8 I=0;I<Config.MassBalance.TransfersCount;++I)if(Active[I])
        {const auto& E=Config.MassBalance.Transfers[I];Active[I]=EdgeRemaining[I]>0 && SourceRemaining[E.SourceTankIndex]>0 && DestinationRemaining[E.DestinationTankIndex]>0;}
    }
    double TransferDelta[AircraftLimits::MaxTanks]{};
    double TransferOut[AircraftLimits::MaxTanks]{};
    for(uint8 I=0;I<Config.MassBalance.TransfersCount;++I)
    {
        const auto& Edge=Config.MassBalance.Transfers[I];
        if(Edge.SourceTankIndex<0 || Edge.DestinationTankIndex<0 ||
            Edge.SourceTankIndex>=Config.MassBalance.TanksCount ||
            Edge.DestinationTankIndex>=Config.MassBalance.TanksCount) continue;
        TransferDelta[Edge.SourceTankIndex]-=Accepted[I];
        TransferDelta[Edge.DestinationTankIndex]+=Accepted[I];
        TransferOut[Edge.SourceTankIndex]+=Accepted[I];
    }

    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
    {
        auto& Tank=State.Tanks[T];
        Tank.FuelKg+=TransferDelta[T];
        const auto& TankCfg=Config.MassBalance.Tanks[T];
        if(!Input.bFuelDumping || !Tank.bAttached || TankCfg.DumpRateKgPerSecond<=0)continue;
        // SourceRemaining is the pre-transfer inventory budget: fuel arriving in
        // this substep cannot create a new same-step dumping path.
        double Available=SourceRemaining[T];
        if(TankCfg.MaxFlowKgPerSecond>0)
            Available=FMath::Min(Available,FMath::Max(0.0,double(TankCfg.MaxFlowKgPerSecond)*Step.DtSeconds-BurnByTank[T]-TransferOut[T]));
        const double Dump=FMath::Min(Available,double(TankCfg.DumpRateKgPerSecond)*Step.DtSeconds);
        Tank.FuelKg-=Dump;State.TotalDumpedKg+=Dump;
    }
    // Preserve the established infinite-fuel leak policy without freezing explicit transfers/dump.
    if(Config.Fidelity.bInfiniteFuel)return;
    for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
    {
        auto& Tank=State.Tanks[T];
        if(!Tank.bAttached) continue;
        const float Severity=TargetDamage(Config.Damage,Damage,EAircraftDamageTargetType::FuelTank,T);
        float Rate=0;
        for(uint8 I=0;I<Config.Damage.TargetCount;++I)
            if(Config.Damage.Targets[I].TargetType==EAircraftDamageTargetType::FuelTank && Config.Damage.Targets[I].DomainIndex==T)
                Rate=FMath::Max(Rate,Config.Damage.Targets[I].LeakKgPerSecondAtFullDamage*Severity);
        const double Leak=FMath::Min(Tank.FuelKg,double(Rate)*Step.DtSeconds);
        Tank.FuelKg-=Leak; Tank.LeakedKg+=Leak; State.TotalLeakedKg+=Leak;
    }
}

double TotalFuelMass_Internal(const FAircraftMassBalancePhysicsConfig& Config,
    const FAircraftFuelState& State)
{
    double Total=0;
    for(uint8 I=0;I<Config.TanksCount;++I) if(State.Tanks[I].bAttached) Total+=FMath::Max(0.0,State.Tanks[I].FuelKg);
    return Total;
}

bool ComputeMassProperties_Internal(const FAircraftPhysicsConfig& Config,
    const FAircraftDamageState& Damage, const FAircraftFuelState& Fuel,
    FAircraftMassProperties& Out)
{
    Out={};
    const auto& Mass=Config.MassBalance;
    if(!Mass.bCorePartitionValid) return false;
    FTensorAccumulator Total;
    Total.Add(Mass.CoreDryMassKg,Mass.CoreDryCOMDatumM,Mass.CoreDryInertiaDiagonalKgM2,Mass.CoreDryInertiaOffDiagonalKgM2);
    for(uint8 I=0;I<Config.Damage.TargetCount;++I)
    {
        const auto& Target=Config.Damage.Targets[I];
        if(Target.StructuralMassKg>0 && !Damage.Targets[I].bSevered)
            Total.Add(Target.StructuralMassKg,Target.StructuralCentroidDatumM,
                Target.StructuralInertiaDiagonalKgM2,Target.StructuralInertiaOffDiagonalKgM2);
    }
    for(uint8 I=0;I<Mass.PayloadsCount;++I)
    {
        const auto& Payload=Mass.Payloads[I];
        if(!Payload.bIncludedInDryMass && Payload.MassKg>0)
            Total.Add(Payload.MassKg,Payload.PositionDatumM,Payload.InertiaKgM2,FVector::ZeroVector);
    }
    for(uint8 I=0;I<Mass.TanksCount;++I)
    {
        const double FuelKg=Fuel.Tanks[I].bAttached?FMath::Max(0.0,Fuel.Tanks[I].FuelKg):0;
        if(FuelKg>0) Total.Add(FuelKg,TankCentroid(Config.Tables,Mass.Tanks[I],FuelKg),TankInertia(Config.Tables,Mass.Tanks[I],FuelKg),FVector::ZeroVector);
    }
    if(!Total.Finish(Out) || !Diagonalize_Internal(Out)){Out.bValid=false;return false;}
    Out.bValid=true;
    return true;
}

bool ApplyMassProperties_Internal(Chaos::FPBDRigidParticleHandle& Particle,
    const FAircraftPhysicsConfig& Config, const FAircraftMassProperties& NewMass,
    FAircraftMassApplicationState& State, bool bImmediate, float DeltaTimeSeconds)
{
    if(!NewMass.bValid || NewMass.MassKg<=UE_SMALL_NUMBER){State.bFault=true;return false;}
    FAircraftMassProperties Candidate=NewMass;
    if(State.bInitialized)
    {
        if(Config.MassBalance.Mode==EAircraftMassMode::Fixed) return true;
        if(Config.MassBalance.Mode==EAircraftMassMode::VariableMassFixedDistribution)
        {
            const double Ratio=Candidate.MassKg/State.Reference.MassKg;
            Candidate.COMDatumM=State.Reference.COMDatumM;
            Candidate.InertiaDiagonalKgM2=State.Reference.InertiaDiagonalKgM2*Ratio;
            Candidate.InertiaOffDiagonalKgM2=State.Reference.InertiaOffDiagonalKgM2*Ratio;
            if(!Diagonalize_Internal(Candidate)){State.bFault=true;return false;}
        }
        State.ElapsedSinceApplication+=FMath::Max(0.f,DeltaTimeSeconds);
        const double MassError=FMath::Abs(Candidate.MassKg-State.Applied.MassKg)/FMath::Max(1.0,State.Applied.MassKg);
        const double COMError=(Candidate.COMDatumM-State.Applied.COMDatumM).Size();
        const FVector DeltaDiagonal=Candidate.InertiaDiagonalKgM2-State.Applied.InertiaDiagonalKgM2;
        const FVector DeltaOffDiagonal=Candidate.InertiaOffDiagonalKgM2-State.Applied.InertiaOffDiagonalKgM2;
        const double TensorDelta=FMath::Sqrt(DeltaDiagonal.SizeSquared()+2.0*DeltaOffDiagonal.SizeSquared());
        const double AppliedTensorNorm=FMath::Sqrt(State.Applied.InertiaDiagonalKgM2.SizeSquared()+
            2.0*State.Applied.InertiaOffDiagonalKgM2.SizeSquared());
        const double TensorError=TensorDelta/FMath::Max(1.0,AppliedTensorNorm);
        if(!bImmediate && State.ElapsedSinceApplication<Config.MassBalance.MaximumUpdateIntervalSeconds &&
            MassError<Config.MassBalance.RelativeMassUpdateThreshold && COMError<Config.MassBalance.COMUpdateThresholdM &&
            TensorError<Config.MassBalance.RelativeTensorUpdateThreshold) return true;
    }

    const FVector OldCOMWorld=FVector(Chaos::FParticleUtilitiesXR::GetCoMWorldPosition(&Particle));
    const FVector OldV=FVector(Particle.GetV());
    const FVector OldPreV=FVector(Particle.GetPreV());
    const FVector OldVSmooth=FVector(Particle.VSmooth());
    const FVector Omega=FVector(Particle.GetW());
    const FVector LocalCOMCm=Config.DatumInBodyCm+Candidate.COMDatumM*JetPhysics::kMToCm;
    const FVector PrincipalChaos=Candidate.PrincipalKgM2*JetPhysics::kMoItoUE;
    const Chaos::FVec3f StoredInertia(PrincipalChaos);
    if(LocalCOMCm.ContainsNaN() || FVector(StoredInertia).ContainsNaN() ||
        FVector(StoredInertia).GetMin()<=0 || Candidate.PrincipalOrientation.ContainsNaN() ||
        !Candidate.PrincipalOrientation.IsNormalized())
    {State.bFault=true;return false;}
    const Chaos::FVec3f StoredInverseInertia(1.f/StoredInertia.X,1.f/StoredInertia.Y,1.f/StoredInertia.Z);
    if(FVector(StoredInverseInertia).ContainsNaN() || FVector(StoredInverseInertia).GetMin()<=0)
    {State.bFault=true;return false;}

    Particle.SetM(Candidate.MassKg); Particle.SetInvM(1.0/Candidate.MassKg);
    Particle.SetCenterOfMass(Chaos::FVec3(LocalCOMCm));
    Particle.SetRotationOfMass(Chaos::FRotation3(Candidate.PrincipalOrientation));
    Particle.SetI(StoredInertia);
    Particle.SetInvI(StoredInverseInertia);
    Particle.SetInertiaConditioningDirty();
    const FVector NewCOMWorld=FVector(Chaos::FParticleUtilitiesXR::GetCoMWorldPosition(&Particle));
    const FVector VelocityShift=FVector::CrossProduct(Omega,NewCOMWorld-OldCOMWorld);
    Particle.SetV(Chaos::FVec3(OldV+VelocityShift),false);
    Particle.SetPreV(Chaos::FVec3(OldPreV+VelocityShift));
    Particle.SetVSmooth(Chaos::FVec3(OldVSmooth+VelocityShift));
    if(!State.bInitialized) State.Reference=Candidate;
    State.Applied=Candidate; State.bInitialized=true; State.bFault=false; State.ElapsedSinceApplication=0;
    return true;
}

bool ApplyFuelCommands_Internal(const FAircraftPhysicsConfig& Config,const FAircraftDamageState& Damage,
    const FAircraftFuelCommands& Commands,uint64 PacketEpoch,uint64 Epoch,
    FAircraftFuelState& Fuel,FAircraftMassApplicationState& Mass,Chaos::FPBDRigidParticleHandle* Particle)
{
    if(!Epoch || PacketEpoch!=Epoch || Commands.ConfigurationRevision!=Config.Revision || Commands.Count>64)return false;
    // Validate the complete packet before mutating any authoritative state.
    uint64 Previous=0;
    for(uint8 I=0;I<Commands.Count;++I)
    {
        const auto& C=Commands.Commands[I];
        if(!C.Sequence || C.Sequence<=Previous || !FMath::IsFinite(C.Value) || uint8(C.Operation)>uint8(EAircraftFuelOperation::Attach) ||
            (C.Operation!=EAircraftFuelOperation::RefuelAll && (C.TankIndex<0 || C.TankIndex>=Config.MassBalance.TanksCount)))return false;
        Previous=C.Sequence;
    }
    for(uint8 I=0;I<Commands.Count;++I)
    {
        const auto& C=Commands.Commands[I];
        if(C.Sequence<=Fuel.AcknowledgedSequence)continue;
        FAircraftFuelState Candidate=Fuel;
        if(C.Operation==EAircraftFuelOperation::RefuelAll)
        {
            for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)
                if(Candidate.Tanks[T].bAttached)
                    Candidate.Tanks[T].FuelKg=Config.MassBalance.Tanks[T].CapacityKg*double(FMath::Clamp(C.Value,0.f,1.f));
        }
        else
        {
            auto& Tank=Candidate.Tanks[C.TankIndex];
            switch(C.Operation)
            {
            case EAircraftFuelOperation::SetMass:
                if(Tank.bAttached)Tank.FuelKg=FMath::Clamp<double>(C.Value,0,Config.MassBalance.Tanks[C.TankIndex].CapacityKg);
                break;
            case EAircraftFuelOperation::Jettison:
                if(Tank.bAttached)
                {Tank.DetachedFuelKg+=Tank.FuelKg;Candidate.TotalDetachedFuelKg+=Tank.FuelKg;Tank.FuelKg=0;Tank.bAttached=false;}
                break;
            case EAircraftFuelOperation::Attach:
                if(!Tank.bAttached && !IsTargetLost(Config.Damage,Damage,EAircraftDamageTargetType::FuelTank,C.TankIndex))
                {Tank.bAttached=true;Tank.FuelKg=0;}
                break;
            default:break;
            }
        }
        for(uint8 T=0;T<Config.MassBalance.TanksCount;++T)Candidate.Tanks[T].ReservedKg=0;
        FAircraftMassProperties CandidateMass;
        if(!ComputeMassProperties_Internal(Config,Damage,Candidate,CandidateMass))
        {Mass.bFault=true;return false;}
        if(Particle && !ApplyMassProperties_Internal(*Particle,Config,CandidateMass,Mass,true,0))return false;
        Candidate.AcknowledgedSequence=C.Sequence;
        Fuel=Candidate;
    }
    return true;
}
