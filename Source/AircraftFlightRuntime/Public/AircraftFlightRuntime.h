// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "Modules/ModuleManager.h"

class FAircraftFlightRuntimeModule : public IModuleInterface
{
public:

	/** IModuleInterface implementation */
	virtual void StartupModule() override;
	virtual void ShutdownModule() override;
    // Chaos retains plugin constraint vtables for each solver's lifetime.
    virtual bool SupportsDynamicReloading() override { return false; }
};
