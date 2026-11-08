// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"

// Guidance math only. Units are degrees, seconds and normalized pilot commands.
namespace AircraftAssistanceMath
{
    inline float SmoothWeight(float Value)
    {
        const float T = FMath::Clamp(Value, 0.0f, 1.0f);
        return T * T * (3.0f - 2.0f * T);
    }

    struct FPointingError
    {
        float Angle = 0, Pitch = 0, Yaw = 0;
    };

    inline FPointingError PointingError(const FQuat& BodyToWorld, const FVector& Aim)
    {
        const FVector D = BodyToWorld.UnrotateVector(Aim).GetSafeNormal();
        const double Transverse = FMath::Sqrt(D.Y * D.Y + D.Z * D.Z);
        FPointingError E;
        E.Angle = FMath::RadiansToDegrees(FMath::Atan2(Transverse, D.X));
        if (Transverse > 1.e-8)
        {
            // Logarithm of the shortest nose-to-target rotation. Already body-local:
            // do not rotate these errors through bank a second time.
            E.Pitch = E.Angle * D.Z / Transverse;
            E.Yaw = E.Angle * D.Y / Transverse;
        }
        else if (D.X < 0)
        {
            // Exactly astern has no unique shortest turn. Choose a right turn.
            E.Yaw = 180.0f;
        }
        return E;
    }

    inline float DesiredRate(float Error, float ResponseSeconds, float MaximumRate,
        bool bStoppingCurve, float Deceleration)
    {
        float Rate = FMath::Abs(Error) / FMath::Max(ResponseSeconds, 0.01f);
        if (bStoppingCurve)
        {
            Rate = FMath::Min(Rate, FMath::Sqrt(2.0f * FMath::Max(Deceleration, 0.0f) * FMath::Abs(Error)));
        }
        return FMath::Sign(Error) * FMath::Min(Rate, FMath::Max(MaximumRate, 0.01f));
    }

    inline float RateControl(float Desired, float Measured, float Scale, float Kp, float Ki,
        float GainSchedule, float Dt, float IntegralLimit, bool bIntegrate, float& Integral)
    {
        const float Error = (Desired - Measured) / FMath::Max(Scale, 0.01f);
        const float P = FMath::Max(Kp, 0.0f) * GainSchedule * Error;
        const float Increment = FMath::Max(Ki, 0.0f) * GainSchedule * Error * Dt;
        // Conditional integration: do not wind up against the real input endpoints.
        if (bIntegrate && (FMath::Abs(P + Integral) < 1.0f || (P + Integral) * Increment < 0))
        {
            Integral = FMath::Clamp(Integral + Increment, -IntegralLimit, IntegralLimit);
        }
        return FMath::Clamp(P + Integral, -1.0f, 1.0f);
    }

    inline float ManualHandoff(float Automatic, float Manual, bool bAxisEnabled, float Threshold,
        float BlendSeconds, float Dt, float& Remaining, float& LastManual, bool& bOverridden)
    {
        bOverridden = bAxisEnabled && FMath::Abs(Manual) > Threshold;
        if (!bAxisEnabled || bOverridden)
        {
            Remaining = bOverridden ? BlendSeconds : 0.0f;
            LastManual = Manual;
            return Manual;
        }
        Remaining = FMath::Max(0.0f, Remaining - Dt);
        const float Weight = BlendSeconds > 0 ? 1.0f - Remaining / BlendSeconds : 1.0f;
        return FMath::Lerp(LastManual, Automatic, SmoothWeight(Weight));
    }
}
