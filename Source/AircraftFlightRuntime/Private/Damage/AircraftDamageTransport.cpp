// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Damage/AircraftDamageTransport.h"
#include "Components/SkeletalMeshComponent.h"
#include "Engine/SkinnedAsset.h"

uint32 AircraftDamageBindingTopology_GameThread(const USkeletalMeshComponent* Mesh,
    const TArray<FAircraftWheelSetup>& Wheels,uint32 Hash)
{
    check(IsInGameThread());
    if(Mesh && Mesh->GetSkinnedAsset())
    {
        const auto& Skeleton=Mesh->GetSkinnedAsset()->GetRefSkeleton();
        Hash=HashCombine(Hash,GetTypeHash(Skeleton.GetNum()));
        for(int32 I=0;I<Skeleton.GetNum();++I)
        {
            Hash=HashCombine(Hash,GetTypeHash(Skeleton.GetBoneName(I)));
            Hash=HashCombine(Hash,GetTypeHash(Skeleton.GetParentIndex(I)));
        }
    }
    Hash=HashCombine(Hash,GetTypeHash(Wheels.Num()));
    for(const auto& Wheel:Wheels) Hash=HashCombine(Hash,GetTypeHash(Wheel.BoneName));
    return Hash;
}

FAircraftDamageReceipt PrepareAircraftDamage_Internal(const FAircraftDamagePhysicsConfig& Config,
    const FAircraftDamageState& Applied, const FAircraftDamageCommands& Commands,
    uint64 PacketEpoch, uint64 Epoch, uint64 Revision, FAircraftDamageState& Candidate)
{
    FAircraftDamageReceipt Receipt{PacketEpoch, Commands.ConfigurationRevision, Commands.Sequence};
    auto Reject=[&](EAircraftDamageTransactionResult R){Receipt.Result=R; return Receipt;};
    Candidate=Applied;
    if(PacketEpoch!=Epoch) return Reject(EAircraftDamageTransactionResult::WrongEpoch);
    if(Commands.ConfigurationRevision!=Revision) return Reject(EAircraftDamageTransactionResult::WrongRevision);
    if(!Commands.Sequence || !Commands.Count || Commands.Count>AircraftLimits::MaxDamageTargets ||
        Config.TargetCount>AircraftLimits::MaxDamageTargets) return Reject(EAircraftDamageTransactionResult::InvalidPacket);
    if(Commands.Sequence<=Applied.AcknowledgedSequence) return Reject(Commands.Sequence==Applied.AcknowledgedSequence ?
        EAircraftDamageTransactionResult::Duplicate : EAircraftDamageTransactionResult::Stale);
    bool Seen[AircraftLimits::MaxDamageTargets]{};
    for(uint8 I=0;I<Commands.Count;++I)
    {
        const auto& C=Commands.Commands[I];
        if(C.TargetIndex>=Config.TargetCount || Seen[C.TargetIndex] || !FMath::IsFinite(C.RequestedDamage) ||
            C.RequestedDamage<0 || C.RequestedDamage>1) return Reject(EAircraftDamageTransactionResult::InvalidPacket);
        Seen[C.TargetIndex]=true;
    }
    // Validate closure before indexing parents, including corrupt internal fixtures.
    for(uint8 I=0;I<Config.TargetCount;++I)
    {
        int32 Parent=Config.Targets[I].ParentTargetIndex;
        for(int32 Depth=0;Parent!=-1;++Depth)
        {
            if(Parent<0 || Parent>=Config.TargetCount || Parent==I || Depth>=Config.TargetCount)
                return Reject(EAircraftDamageTransactionResult::InvalidPacket);
            Parent=Config.Targets[Parent].ParentTargetIndex;
        }
    }
    for(uint8 I=0;I<Commands.Count;++I)
    {
        const auto& C=Commands.Commands[I];
        Candidate.Targets[C.TargetIndex].AppliedDamage=FMath::Max(Applied.Targets[C.TargetIndex].AppliedDamage,C.RequestedDamage);
    }
    for(uint8 Pass=0;Pass<Config.TargetCount;++Pass)
        for(uint8 I=0;I<Config.TargetCount;++I)
        {
            const int32 Parent=Config.Targets[I].ParentTargetIndex;
            if(Parent>=0 && Candidate.Targets[Parent].AppliedDamage>=1) Candidate.Targets[I].AppliedDamage=1;
            Candidate.Targets[I].bSevered=Candidate.Targets[I].AppliedDamage>=1;
        }
    return Reject(EAircraftDamageTransactionResult::Prepared);
}

bool FAircraftDamageLedger::HasDamage() const
{
    for(uint8 I=0;I<Count;++I) if(Requested[I]>0 || Applied[I]>0 || OverspeedResidual[I]>0) return true;
    return false;
}
bool FAircraftDamageLedger::Bind(const FAircraftDamageSettings& Settings,uint32 NewTopology,uint64 NewEpoch,uint64 NewRevision)
{
    check(IsInGameThread());
    if(Settings.Targets.Num()>AircraftLimits::MaxDamageTargets || (HasDamage() && Topology!=NewTopology)) return false;
    if(HasDamage())
    {
        if(Settings.Targets.Num()!=Count) return false;
        for(uint8 I=0;I<Count;++I)
            if(!Settings.Targets.ContainsByPredicate([&](const FAircraftDamageTargetConfig& Target)
                {return Target.TargetType==Types[I] && Target.TargetId==Ids[I];})) return false;
    }
    const auto Previous=*this;
    *this={}; Epoch=NewEpoch; Revision=NewRevision; Topology=NewTopology; Count=uint8(Settings.Targets.Num());
    Sequence=Previous.Sequence+1;
    if(NewEpoch==Previous.Epoch)OverspeedSequence=Previous.OverspeedSequence;
    for(uint8 I=0;I<Count;++I)
    {
        Types[I]=Settings.Targets[I].TargetType; Ids[I]=Settings.Targets[I].TargetId;
        for(uint8 J=0;J<Previous.Count;++J)
            if(Types[I]==Previous.Types[J] && Ids[I]==Previous.Ids[J])
            { Requested[I]=Previous.Requested[J]; Applied[I]=Previous.Applied[J];OverspeedResidual[I]=Previous.OverspeedResidual[J];
              if(NewEpoch==Previous.Epoch)OverspeedConsumed[I]=Previous.OverspeedConsumed[J];break; }
    }
    return true;
}
bool FAircraftDamageLedger::ReceiveOverspeed(const FAircraftOverspeedDamageRequest& R)
{
    check(IsInGameThread());
    if(R.Epoch!=Epoch || R.Revision!=Revision || R.Count!=Count || R.Sequence<=OverspeedSequence)return false;
    for(uint8 I=0;I<Count;++I)
        if(!FMath::IsFinite(R.TotalDose[I]) || R.TotalDose[I]<OverspeedConsumed[I] || R.TotalDose[I]>1)return false;
    bool Changed=false;
    for(uint8 I=0;I<Count;++I)
    {
        OverspeedResidual[I]+=R.TotalDose[I]-OverspeedConsumed[I];OverspeedConsumed[I]=R.TotalDose[I];
        const float Next=float(FMath::Min(1.0,double(Requested[I])+OverspeedResidual[I]));
        OverspeedResidual[I]-=double(Next)-Requested[I];
        if(Next>=1)OverspeedResidual[I]=0;
        Changed|=Next!=Requested[I];Requested[I]=Next;
    }
    OverspeedSequence=R.Sequence;if(Changed)++Sequence;
    return true;
}

bool FAircraftDamageLedger::Increment(const bool* Targets,float Amount)
{
    check(IsInGameThread());
    if(!Targets || !FMath::IsFinite(Amount) || Amount<0 || Amount>1) return false;
    bool Changed=false;
    for(uint8 I=0;I<Count;++I) if(Targets[I])
    {
        const float Next=FMath::Min(1.f,Requested[I]+Amount);
        Changed|=Next!=Requested[I]; Requested[I]=Next;
    }
    if(Changed) ++Sequence;
    return Changed;
}
bool FAircraftDamageLedger::IncrementAtBone(const FAircraftDamageSettings& Settings,FName Bone,float Amount)
{
    check(IsInGameThread());
    if(Bone.IsNone()) return false;
    bool Targets[AircraftLimits::MaxDamageTargets]{};
    for(const auto& Mapping:Settings.BoneMappings) if(Mapping.BoneName==Bone)
        for(uint8 I=0;I<Count;++I)
            if(Types[I]==Mapping.TargetType && Ids[I]==Mapping.TargetId) Targets[I]=true;
    return Increment(Targets,Amount);
}
void FAircraftDamageLedger::Publish(FAircraftDamageCommands& Out) const
{
    check(IsInGameThread()); Out.Reset();
    if(AcknowledgedSequence==Sequence) return;
    for(uint8 I=0;I<Count;++I) if(Requested[I]>0)
        Out.Commands[Out.Count++]={I,Requested[I]};
    // Full absolute state is intentionally resent after recreation, including acknowledged loss.
    if(Out.Count){Out.Sequence=Sequence; Out.ConfigurationRevision=Revision;}
}
bool FAircraftDamageLedger::Receive(const FAircraftDamageReceipt& Receipt,const FAircraftDamageState& State)
{
    check(IsInGameThread());
    if(Receipt.Epoch!=Epoch || Receipt.Revision!=Revision || Receipt.Sequence!=Sequence ||
        Receipt.Result!=EAircraftDamageTransactionResult::Applied || State.AcknowledgedSequence!=Sequence) return false;
    for(uint8 I=0;I<Count;++I) if(!FMath::IsFinite(State.Targets[I].AppliedDamage) ||
        State.Targets[I].AppliedDamage<Requested[I] || State.Targets[I].AppliedDamage>1) return false;
    for(uint8 I=0;I<Count;++I) Applied[I]=Requested[I]=State.Targets[I].AppliedDamage;
    AcknowledgedSequence=Sequence;
    return true;
}

bool ValidateAircraftDamageBindings_GameThread(const FAircraftDamageSettings& Settings,
    const USkeletalMeshComponent* Mesh,const TArray<FAircraftWheelSetup>& Wheels,FText& Error)
{
    check(IsInGameThread());
    if(!Settings.bSupportSurfacesDamage) return true;
    for(const auto& Mapping:Settings.BoneMappings)
        if(!Mesh || Mesh->GetBoneIndex(Mapping.BoneName)==INDEX_NONE)
        { Error=FText::FromString(FString::Printf(TEXT("Damage bone '%s' is absent from the selected mesh."),*Mapping.BoneName.ToString())); return false; }
    for(const auto& Target:Settings.Targets)
        if(Target.TargetType==EAircraftDamageTargetType::LandingGear && !Wheels.IsValidIndex(Target.TargetId))
        { Error=FText::FromString(FString::Printf(TEXT("Damage landing gear index %d has no installed wheel."),Target.TargetId)); return false; }
    return true;
}
