// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "CoreMinimal.h"
namespace JetPhysics
{
    constexpr float kGravity_SI = 9.80665f;
    constexpr float kCmToM = 0.01f;
    constexpr float kMToCm = 100.0f;
    constexpr float kNmToUE = 10000.0f;
    constexpr float kMoItoUE = 10000.0f;
    constexpr float kISALapseRatio = 0.000022557f;   // L/T0 = 0.0065/288.15
    constexpr float kAtmScaleHeight = 8500.0f;
    constexpr float kMinSpeed_ms = 0.5f;
    constexpr float kMaxSubstepDt = 0.05f;
    constexpr float kTwoPi = 2.0f * UE_PI;
}
namespace AircraftPhysicsMath
{
    // PreSimulate observes the velocity produced by the completed preceding
    // Chaos solve. Its finite difference includes suspension and contact
    // impulses, which are not available in the flight force accumulator.
    struct FSpecificForceHistory
    {
        FVector PreviousVelocityWorldMps = FVector::ZeroVector;
        FVector PreviousGravityWorldMps2 = FVector::ZeroVector;
        float PreviousDtSeconds = 0.f;
        bool bValid = false;

        void Reset() { *this = FSpecificForceHistory{}; }

        // Mass/COM installation preserves the datum velocity by changing the
        // stored COM velocity. Do not mistake that frame shift for acceleration
        // in the next completed solve.
        void RebaseVelocity(const FVector& VelocityWorldMps)
        {
            if (VelocityWorldMps.ContainsNaN()) Reset();
            else if (bValid) PreviousVelocityWorldMps = VelocityWorldMps;
        }

        bool Sample(const FVector& VelocityWorldMps, const FVector& GravityWorldMps2,
            float CurrentDtSeconds, FVector& OutSpecificForceWorldMps2)
        {
            OutSpecificForceWorldMps2 = FVector::ZeroVector;
            if (VelocityWorldMps.ContainsNaN() || GravityWorldMps2.ContainsNaN() ||
                !FMath::IsFinite(CurrentDtSeconds) || CurrentDtSeconds <= 0.f)
            {
                Reset();
                return false;
            }

            const bool bCanMeasure = bValid && PreviousDtSeconds > 0.f;
            if (bCanMeasure)
            {
                OutSpecificForceWorldMps2 =
                    (VelocityWorldMps - PreviousVelocityWorldMps) / PreviousDtSeconds -
                    PreviousGravityWorldMps2;
            }
            PreviousVelocityWorldMps = VelocityWorldMps;
            PreviousGravityWorldMps2 = GravityWorldMps2;
            PreviousDtSeconds = CurrentDtSeconds;
            bValid = true;
            if (OutSpecificForceWorldMps2.ContainsNaN())
            {
                Reset();
                OutSpecificForceWorldMps2 = FVector::ZeroVector;
                return false;
            }
            return bCanMeasure;
        }
    };

    inline FVector PolarUEToFRD_Internal(const FVector& V) { return FVector(V.X,V.Y,-V.Z); }
    inline FVector AxialUEToFRD_Internal(const FVector& V) { return FVector(-V.X,-V.Y,V.Z); }
    inline FVector ForceFRDToWorldChaos_Internal(const FQuat& Q,const FVector& F) { return Q.RotateVector(PolarUEToFRD_Internal(F))*100.0; }
    inline FVector MomentFRDToWorldChaos_Internal(const FQuat& Q,const FVector& M) { return Q.RotateVector(AxialUEToFRD_Internal(M))*10000.0; }
    inline FVector InertiaChaosToSI_Internal(const FVector& I) { return I*0.0001; }
}
