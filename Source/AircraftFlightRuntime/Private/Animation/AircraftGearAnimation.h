// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"

/** Pure value normalization, shared by GT preparation and replication rebinding. */
inline bool TryNormalizeAircraftSpindleAxis(const FVector& Authored, FVector& Normalized)
{
    Normalized = FVector::RightVector;
    if (Authored.ContainsNaN()) return false;
    const double Largest = Authored.GetAbsMax();
    if (!FMath::IsFinite(Largest) || Largest <= UE_SMALL_NUMBER) return false;
    // Scale before squaring so very large finite authoring vectors cannot overflow.
    Normalized = (Authored / Largest).GetSafeNormal(UE_SMALL_NUMBER, FVector::RightVector);
    return true;
}

inline FVector NormalizeAircraftSpindleAxis(const FVector& Authored)
{
    FVector Normalized;
    TryNormalizeAircraftSpindleAxis(Authored, Normalized);
    return Normalized;
}
