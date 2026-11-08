// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
#include "Controls/AircraftControlLawEvaluator.h"

#if WITH_DEV_AUTOMATION_TESTS
/** Opt-in allocator interception for unattended development validation only. */
void InstallAircraftControlLawAllocationAudit_GameThread();
bool IsAircraftControlLawAllocationAuditInstalled();
struct FAircraftControlLawAuditSample
{
    uint64 Calls=0,AllocationCalls=0,FreeCalls=0,TotalCycles=0,MaximumCycles=0;
};
struct FAircraftControlLawAudit
{
    FAircraftControlLawAuditSample Initialize,Activate,Evaluate;
};
class FAircraftControlLawAuditScope
{
public:
    explicit FAircraftControlLawAuditScope(FAircraftControlLawAuditSample& Sample);
    ~FAircraftControlLawAuditScope();
private:
    FAircraftControlLawAuditSample& Target;
    uint64 Start=0,AllocationStart=0,FreeStart=0;
    bool bPrevious=false;
};
#endif
