// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#include "AircraftFlightRuntime.h"
#include "Controls/AircraftControlLawLifetime.h"
#include "Controls/AircraftControlLawAudit.h"
#include "UObject/CoreRedirects.h"

#define LOCTEXT_NAMESPACE "FAircraftFlightRuntimeModule"

void FAircraftFlightRuntimeModule::StartupModule()
{
    // Preserve saved authoring references without retaining obsolete reflected APIs.
    const FCoreRedirect ProfileRedirects[] = {
        {ECoreRedirectFlags::Type_Class, TEXT("/Script/AircraftFlightRuntime.AircraftControlLawAsset"), TEXT("/Script/AircraftFlightRuntime.AircraftControlLawProfile")},
        {ECoreRedirectFlags::Type_Property, TEXT("/Script/AircraftFlightRuntime.AircraftControlLawEntry.Asset"), TEXT("/Script/AircraftFlightRuntime.AircraftControlLawEntry.Profile")},
        {ECoreRedirectFlags::Type_Property, TEXT("/Script/AircraftFlightRuntime.AircraftControlLawEntry.InlineLaw"), TEXT("/Script/AircraftFlightRuntime.AircraftControlLawEntry.ControlLaw")}
    };
    FCoreRedirects::AddRedirectList(ProfileRedirects, TEXT("AircraftFlightControlLawProfile"));
#if WITH_DEV_AUTOMATION_TESTS
    InstallAircraftControlLawAllocationAudit_GameThread();
#endif
    StartAircraftControlLawRetirement_GameThread();
}

void FAircraftFlightRuntimeModule::ShutdownModule()
{
    StopAircraftControlLawRetirement_GameThread();
}

#undef LOCTEXT_NAMESPACE

IMPLEMENT_MODULE(FAircraftFlightRuntimeModule, AircraftFlightRuntime)
