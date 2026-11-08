// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "Controls/AircraftControlLawLifetime.h"
#include "Controls/AircraftControlLawRuntime.h"
#include "Containers/Ticker.h"

namespace
{
TArray<TSharedPtr<FAircraftControlLawRuntime>> RetiringRuntimes;
FTSTicker::FDelegateHandle RetirementTicker;
bool TickRetirement(float)
{
    CollectRetiredAircraftControlLaws_GameThread();return true;
}
}
void CollectRetiredAircraftControlLaws_GameThread()
{
    check(IsInGameThread());
    RetiringRuntimes.RemoveAllSwap([](const auto& R){return R->Retirement.bHostUseFinished.load(std::memory_order_acquire);},EAllowShrinking::No);
}
void RetainRetiringAircraftControlLawRuntime_GameThread(TSharedPtr<FAircraftControlLawRuntime> Runtime)
{
    check(IsInGameThread());CollectRetiredAircraftControlLaws_GameThread();
    if(Runtime && !Runtime->Retirement.bHostUseFinished.load(std::memory_order_acquire))RetiringRuntimes.AddUnique(MoveTemp(Runtime));
}
int32 GetPendingAircraftControlLawRetirements_GameThread()
{
    check(IsInGameThread());return RetiringRuntimes.Num();
}
void StartAircraftControlLawRetirement_GameThread()
{
    check(IsInGameThread());
    RetirementTicker=FTSTicker::GetCoreTicker().AddTicker(FTickerDelegate::CreateStatic(&TickRetirement));
}
void StopAircraftControlLawRetirement_GameThread()
{
    check(IsInGameThread());
    FTSTicker::GetCoreTicker().RemoveTicker(RetirementTicker);RetirementTicker.Reset();
    CollectRetiredAircraftControlLaws_GameThread();
    checkf(RetiringRuntimes.IsEmpty(),TEXT("AircraftFlight cannot unload while Chaos still owns native control-law callbacks."));
}
