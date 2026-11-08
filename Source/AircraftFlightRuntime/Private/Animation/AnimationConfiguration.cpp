// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Animation/AnimationConfiguration.h"
#include "ReferenceSkeleton.h"

TArray<int32> ResolveLostBoneMask_GameThread(const FAircraftDamageSettings& Settings,
    const FAircraftDamageOutput& Applied,const FReferenceSkeleton& Skeleton)
{
    check(IsInGameThread());
    TArray<int32> Hidden;
    if(!Applied.bValid)return Hidden;
    for(const auto& Mapping:Settings.BoneMappings)
    {
        if(!Mapping.bHideBoneOnLoss)continue;
        const int32 TargetIndex=Settings.Targets.IndexOfByPredicate([&](const FAircraftDamageTargetConfig& Target)
            {return Target.TargetType==Mapping.TargetType&&Target.TargetId==Mapping.TargetId;});
        if(!Applied.AppliedStatus.IsValidIndex(TargetIndex)||
            (Applied.AppliedStatus[TargetIndex]&2u)==0)continue;
        const int32 Root=Skeleton.FindBoneIndex(Mapping.BoneName);
        if(Root==INDEX_NONE)continue;
        Hidden.AddUnique(Root);
        for(int32 Child=Root+1;Child<Skeleton.GetNum();++Child)
            if(Skeleton.BoneIsChildOf(Child,Root))Hidden.AddUnique(Child);
    }
    Hidden.Sort();
    return Hidden;
}
