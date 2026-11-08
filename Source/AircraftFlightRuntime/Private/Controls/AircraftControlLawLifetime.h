// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include <atomic>

struct FAircraftControlLawRuntime;
/** GT owns this token in the retained runtime. PT only signals completion. */
struct FAircraftControlLawRetirementToken
{
    std::atomic<bool> bHostUseFinished{false};
};
static_assert(std::atomic<bool>::is_always_lock_free);
/** Declare first in the callback so it is destroyed after all other derived members.
 * Its destructor never releases ownership, allocates or accesses a UObject. */
struct FAircraftControlLawRetirementSignal
{
    FAircraftControlLawRetirementToken* Token=nullptr;
    ~FAircraftControlLawRetirementSignal()
    {if(Token)Token->bHostUseFinished.store(true,std::memory_order_release);}
};
void StartAircraftControlLawRetirement_GameThread();
void StopAircraftControlLawRetirement_GameThread();
void RetainRetiringAircraftControlLawRuntime_GameThread(TSharedPtr<FAircraftControlLawRuntime> Runtime);
void CollectRetiredAircraftControlLaws_GameThread();
int32 GetPendingAircraftControlLawRetirements_GameThread();
