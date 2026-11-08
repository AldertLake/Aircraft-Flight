// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

#include "CoreMinimal.h"
#include "LandingGear/AircraftGearPhysicsTypes.h"

// All lengths/velocities are cm and cm/s; force results are Newtons.
namespace AircraftGearMath
{
    /** Resolves author-facing anti-roll wheel bone names to immutable wheel indices before the physics thread starts.
     *  Invalid entries are reported to the caller and omitted; valid pairs remain independent. */
    inline void ResolveAntiRollPairs(const TArray<FAircraftWheelSetup>& WheelSetups,
        const TArray<FAircraftAntiRollPair>& AuthoredPairs,
        TArray<FResolvedGearAntiRollPair>& OutPairs, TArray<FString>& OutDiagnostics)
    {
        OutPairs.Reset();
        OutDiagnostics.Reset();

        TMap<FName, int32> WheelBoneToIndex;
        TSet<FName> DuplicateWheelBones;
        for (int32 WheelIndex = 0; WheelIndex < WheelSetups.Num(); ++WheelIndex)
        {
            const FName WheelBone = WheelSetups[WheelIndex].BoneName;
            if (WheelBone.IsNone())
            {
                continue;
            }

            if (WheelBoneToIndex.Contains(WheelBone))
            {
                DuplicateWheelBones.Add(WheelBone);
                continue;
            }

            WheelBoneToIndex.Add(WheelBone, WheelIndex);
        }

        TSet<int32> ClaimedWheelIndices;
        for (int32 PairIndex = 0; PairIndex < AuthoredPairs.Num(); ++PairIndex)
        {
            const FAircraftAntiRollPair& AuthoredPair = AuthoredPairs[PairIndex];
            const FString PairLabel = AuthoredPair.PairName.IsNone() ?
                FString::Printf(TEXT("Anti-roll pair %d"), PairIndex) :
                FString::Printf(TEXT("Anti-roll pair '%s'"), *AuthoredPair.PairName.ToString());

            if (AuthoredPair.FirstWheelBone.IsNone() || AuthoredPair.SecondWheelBone.IsNone())
            {
                OutDiagnostics.Add(FString::Printf(TEXT("%s skipped: both wheel bone names are required."), *PairLabel));
                continue;
            }

            if (AuthoredPair.FirstWheelBone == AuthoredPair.SecondWheelBone)
            {
                OutDiagnostics.Add(FString::Printf(TEXT("%s skipped: wheel bone '%s' cannot pair with itself."),
                    *PairLabel, *AuthoredPair.FirstWheelBone.ToString()));
                continue;
            }

            if (DuplicateWheelBones.Contains(AuthoredPair.FirstWheelBone) ||
                DuplicateWheelBones.Contains(AuthoredPair.SecondWheelBone))
            {
                OutDiagnostics.Add(FString::Printf(TEXT("%s skipped: wheel bones '%s' and '%s' must each resolve to exactly one wheel setup."),
                    *PairLabel, *AuthoredPair.FirstWheelBone.ToString(), *AuthoredPair.SecondWheelBone.ToString()));
                continue;
            }

            const int32* FirstIndex = WheelBoneToIndex.Find(AuthoredPair.FirstWheelBone);
            const int32* SecondIndex = WheelBoneToIndex.Find(AuthoredPair.SecondWheelBone);
            if (!FirstIndex || !SecondIndex)
            {
                OutDiagnostics.Add(FString::Printf(TEXT("%s skipped: wheel bones '%s' and '%s' must resolve to configured wheel setups."),
                    *PairLabel, *AuthoredPair.FirstWheelBone.ToString(), *AuthoredPair.SecondWheelBone.ToString()));
                continue;
            }

            if (ClaimedWheelIndices.Contains(*FirstIndex) || ClaimedWheelIndices.Contains(*SecondIndex))
            {
                OutDiagnostics.Add(FString::Printf(TEXT("%s skipped: wheel bones '%s' and '%s' overlap an earlier valid anti-roll pair."),
                    *PairLabel, *AuthoredPair.FirstWheelBone.ToString(), *AuthoredPair.SecondWheelBone.ToString()));
                continue;
            }

            FResolvedGearAntiRollPair& ResolvedPair = OutPairs.AddDefaulted_GetRef();
            ResolvedPair.PairName = AuthoredPair.PairName;
            ResolvedPair.FirstWheelBone = AuthoredPair.FirstWheelBone;
            ResolvedPair.SecondWheelBone = AuthoredPair.SecondWheelBone;
            ResolvedPair.FirstWheelIndex = *FirstIndex;
            ResolvedPair.SecondWheelIndex = *SecondIndex;
            ResolvedPair.RollbarScaling = FMath::Clamp(
                FMath::IsFinite(AuthoredPair.RollbarScaling) ? AuthoredPair.RollbarScaling : 0.15f,
                0.0f, 1.0f);
            ClaimedWheelIndices.Add(*FirstIndex);
            ClaimedWheelIndices.Add(*SecondIndex);

            if (!FMath::IsFinite(AuthoredPair.RollbarScaling) ||
                !FMath::IsNearlyEqual(ResolvedPair.RollbarScaling, AuthoredPair.RollbarScaling))
            {
                OutDiagnostics.Add(FString::Printf(TEXT("%s RollbarScaling sanitized from %g to %g."),
                    *PairLabel, AuthoredPair.RollbarScaling, ResolvedPair.RollbarScaling));
            }
        }
    }

    inline FVector VelocityAtPoint(const FVector& LinearVelocityCmS,
        const FVector& AngularVelocityRadS, const FVector& Point,
        const FVector& CenterOfMass)
    {
        if (LinearVelocityCmS.ContainsNaN() || AngularVelocityRadS.ContainsNaN() ||
            Point.ContainsNaN() || CenterOfMass.ContainsNaN())
        {
            return FVector::ZeroVector;
        }

        const FVector Velocity = LinearVelocityCmS +
            FVector::CrossProduct(AngularVelocityRadS, Point - CenterOfMass);
        return Velocity.ContainsNaN() ? FVector::ZeroVector : Velocity;
    }

    inline bool BuildGroundFrame(const FVector& VehicleForward, const FVector& VehicleRight,
        const FVector& ContactNormal, FVector& OutGroundForward, FVector& OutGroundRight)
    {
        const FVector GroundNormal = ContactNormal.ContainsNaN() ?
            FVector::ZeroVector : ContactNormal.GetSafeNormal();
        if (GroundNormal.IsNearlyZero())
        {
            OutGroundForward = FVector::ZeroVector;
            OutGroundRight = FVector::ZeroVector;
            return false;
        }

        // Match Chaos Vehicles: ground-forward is vehicle-right crossed with
        // the contact normal. Projecting vehicle-forward is only a fallback for
        // degenerate authored axes.
        OutGroundForward = FVector::CrossProduct(VehicleRight, GroundNormal).GetSafeNormal();
        if (OutGroundForward.ContainsNaN() || OutGroundForward.IsNearlyZero())
        {
            OutGroundForward = FVector::VectorPlaneProject(
                VehicleForward, GroundNormal).GetSafeNormal();
        }
        OutGroundRight = FVector::CrossProduct(GroundNormal, OutGroundForward).GetSafeNormal();

        if (OutGroundForward.ContainsNaN() || OutGroundRight.ContainsNaN() ||
            OutGroundForward.IsNearlyZero() || OutGroundRight.IsNearlyZero())
        {
            OutGroundForward = FVector::ZeroVector;
            OutGroundRight = FVector::ZeroVector;
            return false;
        }
        return true;
    }

    inline float FreeRollingAngularVelocityRadS(float WheelCenterForwardSpeedCmS,
        float WheelRadiusCm)
    {
        if (!FMath::IsFinite(WheelCenterForwardSpeedCmS) ||
            !FMath::IsFinite(WheelRadiusCm) || WheelRadiusCm <= UE_SMALL_NUMBER)
        {
            return 0.0f;
        }
        return WheelCenterForwardSpeedCmS / WheelRadiusCm;
    }

    inline float AnimationWheelRPM(float AngularVelocityRadS)
    {
        return FMath::IsFinite(AngularVelocityRadS) ?
            AngularVelocityRadS * (30.0f / UE_PI) : 0.0f;
    }

    inline double IntegrateWrappedAngleRadians(double AngularPositionRadians,
        float AngularVelocityRadS, float DeltaTime)
    {
        if (!FMath::IsFinite(AngularPositionRadians) ||
            !FMath::IsFinite(AngularVelocityRadS) || !FMath::IsFinite(DeltaTime))
        {
            return 0.0;
        }

        const double TwoPi = 2.0 * static_cast<double>(UE_PI);
        double Wrapped = FMath::Fmod(AngularPositionRadians +
            static_cast<double>(AngularVelocityRadS) * DeltaTime + UE_PI, TwoPi);
        if (Wrapped < 0.0)
        {
            Wrapped += TwoPi;
        }
        return Wrapped - UE_PI;
    }

    inline float AnimationAngleDegrees(double AngularPositionRadians)
    {
        return FMath::IsFinite(AngularPositionRadians) ?
            static_cast<float>(FMath::RadiansToDegrees(AngularPositionRadians)) : 0.0f;
    }

    inline float ResolveLockedAngularVelocityRadS(float CurrentAngularVelocityRadS,
        float FreeRollingAngularVelocityRadS, float DeltaTime)
    {
        if (!FMath::IsFinite(CurrentAngularVelocityRadS) ||
            !FMath::IsFinite(FreeRollingAngularVelocityRadS) ||
            !FMath::IsFinite(DeltaTime) || DeltaTime <= 0.0f ||
            FMath::Abs(FreeRollingAngularVelocityRadS) <= UE_SMALL_NUMBER ||
            CurrentAngularVelocityRadS * FreeRollingAngularVelocityRadS <= 0.0f)
        {
            return 0.0f;
        }

        const float DecayedSpeed = FMath::Abs(CurrentAngularVelocityRadS) *
            FMath::Pow(0.9f, DeltaTime * 60.0f);
        const float LimitedSpeed = FMath::Min(
            DecayedSpeed, FMath::Abs(FreeRollingAngularVelocityRadS));
        return LimitedSpeed >= 0.1f ?
            FMath::Sign(FreeRollingAngularVelocityRadS) * LimitedSpeed : 0.0f;
    }

    inline float SuspensionCompression(float SmoothedSuspensionOffsetCm,
        float MaxRaiseCm, float MaxDropCm)
    {
        if (!FMath::IsFinite(SmoothedSuspensionOffsetCm) ||
            !FMath::IsFinite(MaxRaiseCm) || !FMath::IsFinite(MaxDropCm))
        {
            return 0.0f;
        }

        const float SafeRaise = FMath::Max(0.0f, MaxRaiseCm);
        const float SafeDrop = FMath::Max(0.0f, MaxDropCm);
        const float TotalTravel = SafeRaise + SafeDrop;
        return TotalTravel > UE_SMALL_NUMBER ?
            FMath::Clamp((SmoothedSuspensionOffsetCm + SafeDrop) / TotalTravel,
                0.0f, 1.0f) : 0.0f;
    }

    inline float FiniteClamp(float Value, float Min, float Max, float Fallback)
    {
        return FMath::Clamp(FMath::IsFinite(Value) ? Value : Fallback, Min, Max);
    }

    /** Signed anti-roll force for the first wheel in a resolved pair, in Newtons.
     *  The caller applies the exact opposite force to the second wheel. */
    inline float AntiRollForceNewtons(float LeftLoadNewtons, float RightLoadNewtons,
        float RollbarScaling)
    {
        const float LeftLoad = FMath::Max(0.0f,
            FMath::IsFinite(LeftLoadNewtons) ? LeftLoadNewtons : 0.0f);
        const float RightLoad = FMath::Max(0.0f,
            FMath::IsFinite(RightLoadNewtons) ? RightLoadNewtons : 0.0f);
        const float Scale = FiniteClamp(RollbarScaling, 0.0f, 1.0f, 0.15f);
        return (LeftLoad - RightLoad) * Scale;
    }

    /** Matches Chaos Vehicles' rise/fall selection, including reversals through zero. */
    inline float RateLimitInput(float CurrentValue, float TargetValue, float DeltaTime,
        float RiseRate, float FallRate)
    {
        const float Current = FiniteClamp(CurrentValue, -1.0f, 1.0f, 0.0f);
        const float Target = FiniteClamp(TargetValue, -1.0f, 1.0f, 0.0f);
        const float Dt = FMath::IsFinite(DeltaTime) ? FMath::Max(0.0f, DeltaTime) : 0.0f;
        const float Rise = FMath::IsFinite(RiseRate) ? FMath::Max(0.0f, RiseRate) : 0.0f;
        const float Fall = FMath::IsFinite(FallRate) ? FMath::Max(0.0f, FallRate) : 0.0f;
        const float Delta = Target - Current;
        const bool bRising = ((Delta > 0.0f) == (Current > 0.0f)) ||
            ((Delta != 0.0f) && (Current == 0.0f));
        const float MaxDelta = Dt * (bRising ? Rise : Fall);
        return FMath::Clamp(Current + FMath::Clamp(Delta, -MaxDelta, MaxDelta), -1.0f, 1.0f);
    }

    inline float RateLimitUnsignedInput(float CurrentValue, float TargetValue, float DeltaTime,
        float ApplicationRate, float ReleaseRate)
    {
        return FMath::Clamp(RateLimitInput(
            FiniteClamp(CurrentValue, 0.0f, 1.0f, 0.0f),
            FiniteClamp(TargetValue, 0.0f, 1.0f, 0.0f), DeltaTime,
            ApplicationRate, ReleaseRate), 0.0f, 1.0f);
    }

    inline float BrakePressureTarget(float RawPressure, bool bParkingBrake)
    {
        return FMath::Max(FiniteClamp(RawPressure, 0.0f, 1.0f, 0.0f),
            bParkingBrake ? 1.0f : 0.0f);
    }

    inline bool ShouldSimulateGearForces(bool bGearSystemEnabled, bool bGearDown)
    {
        return bGearSystemEnabled && bGearDown;
    }

    inline float SignedPower(float Input, float Exponent)
    {
        const float SafeInput = FiniteClamp(Input, -1.0f, 1.0f, 0.0f);
        const float SafeExponent = FMath::IsFinite(Exponent) ? FMath::Max(0.01f, Exponent) : 1.0f;
        const float Output = FMath::Pow(FMath::Abs(SafeInput), SafeExponent);
        return FMath::IsFinite(Output) ? FMath::Sign(SafeInput) * Output : 0.0f;
    }

    inline bool IsSupportingContactNormal(const FVector& ContactNormal,
        const FVector& OppositeGravity, float MinimumDot = 0.25f)
    {
        if (ContactNormal.ContainsNaN() || OppositeGravity.ContainsNaN())
        {
            return false;
        }
        const FVector Normal = ContactNormal.GetSafeNormal();
        const FVector Up = OppositeGravity.GetSafeNormal();
        return !Normal.IsNearlyZero() && !Up.IsNearlyZero() &&
            FVector::DotProduct(Normal, Up) >= FMath::Clamp(MinimumDot, 0.0f, 1.0f);
    }

    inline bool ResolveGroundContact(bool bSupportingChaosContact, bool bExternalContact,
        float DeltaTime, float GraceDuration, float& InOutGraceRemaining)
    {
        if (bSupportingChaosContact || bExternalContact)
        {
            InOutGraceRemaining = FMath::Max(0.0f,
                FMath::IsFinite(GraceDuration) ? GraceDuration : 0.0f);
            return true;
        }
        const float Dt = FMath::Max(0.0f, FMath::IsFinite(DeltaTime) ? DeltaTime : 0.0f);
        InOutGraceRemaining = FMath::Max(0.0f,
            FMath::IsFinite(InOutGraceRemaining) ? InOutGraceRemaining - Dt : 0.0f);
        return InOutGraceRemaining > 0.0f;
    }

    struct FGroundSupportState
    {
        bool bHasGroundContact = false;
        float SupportRatio = 0.f;
    };

    inline FGroundSupportState CombineWheelAndHullSupport(bool bGearActive,
        bool bWheelContact, float WheelSupportRatio, bool bFallbackContact)
    {
        const bool bActiveWheelContact = bGearActive && bWheelContact;
        FGroundSupportState Result;
        Result.bHasGroundContact = bActiveWheelContact || bFallbackContact;
        // The wheel ratio preserves partial load share. A hull-only contact has
        // no wheel distribution, so ground mode takes full ownership.
        Result.SupportRatio = bActiveWheelContact ?
            FiniteClamp(WheelSupportRatio, 0.f, 1.f, 0.f) :
            (bFallbackContact ? 1.f : 0.f);
        return Result;
    }

    /** Fraction of the aircraft's expected static gear load represented by wheels
     *  that currently have clean supporting contact. Expected load is used instead
     *  of instantaneous spring force so suspension transients cannot modulate the
     *  flight-controller handoff. */
    inline float GroundSupportRatio(float SupportedExpectedLoad_N,
        float TotalExpectedLoad_N, int32 NumCleanContacts, int32 NumWheels)
    {
        const float SupportedLoad = FMath::IsFinite(SupportedExpectedLoad_N) ?
            FMath::Max(0.0f, SupportedExpectedLoad_N) : 0.0f;
        const float TotalLoad = FMath::IsFinite(TotalExpectedLoad_N) ?
            FMath::Max(0.0f, TotalExpectedLoad_N) : 0.0f;
        if (TotalLoad > UE_SMALL_NUMBER)
        {
            return FMath::Clamp(SupportedLoad / TotalLoad, 0.0f, 1.0f);
        }

        const int32 SafeWheelCount = FMath::Max(0, NumWheels);
        if (SafeWheelCount == 0)
        {
            return 0.0f;
        }
        return FMath::Clamp(static_cast<float>(FMath::Clamp(
            NumCleanContacts, 0, SafeWheelCount)) / static_cast<float>(SafeWheelCount),
            0.0f, 1.0f);
    }

    inline float FlightYawControllerScale(float GroundSupportRatio)
    {
        return 1.0f - FiniteClamp(GroundSupportRatio, 0.0f, 1.0f, 0.0f);
    }

    inline float RestingForceNewtons(float SprungMassKg, float GravityMagnitudeMps2)
    {
        if (!FMath::IsFinite(SprungMassKg) || !FMath::IsFinite(GravityMagnitudeMps2))
        {
            return 0.0f;
        }

        const double Force = static_cast<double>(FMath::Max(0.0f, SprungMassKg)) *
            static_cast<double>(FMath::Max(0.0f, GravityMagnitudeMps2));
        return FMath::IsFinite(Force) ? static_cast<float>(FMath::Min(
            Force, static_cast<double>(TNumericLimits<float>::Max()))) : 0.0f;
    }

    /** Acute slip for forward/reverse rolling, in radians. No speed dead zone:
     *  the force's stopping bound supplies its continuous zero-speed limit. */
    inline float LateralSlipAngleRadians(float LateralSpeedCmS,float ForwardSpeedCmS)
    {
        if(!FMath::IsFinite(LateralSpeedCmS)||!FMath::IsFinite(ForwardSpeedCmS))return 0.f;
        return FMath::Atan2(FMath::Abs(LateralSpeedCmS),FMath::Abs(ForwardSpeedCmS));
    }

    /** Telemetry/VFX only: meaningful support-relative contact-plane motion.
     *  Tire resistance remains continuous below this 0.1 m/s status floor. */
    inline bool HasMeaningfulSkidMotion(float LateralSpeedCmS,float ForwardSpeedCmS)
    {
        return FMath::IsFinite(LateralSpeedCmS)&&FMath::IsFinite(ForwardSpeedCmS)&&
            FMath::Square(double(LateralSpeedCmS))+FMath::Square(double(ForwardSpeedCmS))>=100.;
    }

    /** Point inverse effective mass along a unit contact direction. Inertia is
     *  principal inverse inertia in kg*cm^2, lever arm is cm; result is 1/kg. */
    inline double PointInverseEffectiveMass(float InverseMassKg,const FVector& PrincipalInverseInertia,
        const FQuat& MassToWorld,const FVector& LeverArmCm,const FVector& UnitDirection)
    {
        if(!FMath::IsFinite(InverseMassKg)||InverseMassKg<=0||PrincipalInverseInertia.ContainsNaN()||
            MassToWorld.ContainsNaN()||LeverArmCm.ContainsNaN()||UnitDirection.ContainsNaN())return 0;
        const FVector Axial=MassToWorld.UnrotateVector(FVector::CrossProduct(LeverArmCm,UnitDirection));
        const double Rotation=FMath::Square(Axial.X)*FMath::Max(PrincipalInverseInertia.X,0.)+
            FMath::Square(Axial.Y)*FMath::Max(PrincipalInverseInertia.Y,0.)+
            FMath::Square(Axial.Z)*FMath::Max(PrincipalInverseInertia.Z,0.);
        const double Inverse=InverseMassKg+Rotation;
        return FMath::IsFinite(Inverse)&&Inverse>0?Inverse:0;
    }

    inline float StoppingForceMagnitude(float Mass_kg, float Speed_cm_s, float DeltaTime,
        float Response = 0.4f)
    {
        if (!FMath::IsFinite(Mass_kg) || !FMath::IsFinite(Speed_cm_s) ||
            !FMath::IsFinite(DeltaTime) || !FMath::IsFinite(Response) ||
            Mass_kg <= 0.0f || DeltaTime <= UE_SMALL_NUMBER || Response <= 0.0f)
        {
            return 0.0f;
        }

        const double Force_N = static_cast<double>(Mass_kg) * static_cast<double>(Response) *
            (FMath::Abs(static_cast<double>(Speed_cm_s)) * 0.01) / static_cast<double>(DeltaTime);
        return FMath::IsFinite(Force_N) ? static_cast<float>(FMath::Min(
            Force_N, static_cast<double>(TNumericLimits<float>::Max()))) : 0.0f;
    }

    inline float KnotsToCentimetersPerSecond(float SpeedKnots)
    {
        return FMath::IsFinite(SpeedKnots) ? FMath::Max(0.0f, SpeedKnots) * 51.444444f : 0.0f;
    }

    inline bool IsAntiSkidOperational(bool bEnabled, float WheelForwardSpeedCmS,
        float MinimumSpeedKnots)
    {
        if (!bEnabled || !FMath::IsFinite(WheelForwardSpeedCmS))
        {
            return false;
        }
        return FMath::Abs(WheelForwardSpeedCmS) >=
            KnotsToCentimetersPerSecond(MinimumSpeedKnots);
    }

    /** Releases only longitudinal brake force when combined tire demand exceeds
     *  grip. Lateral demand is deliberately preserved for directional control. */
    template<typename Real>
    inline bool ApplyAntiSkidBrakeLimit(Real AvailableGrip_N, Real LateralForce_N,
        Real& LongitudinalBrakeForce_N, Real GripMargin = Real(0.98))
    {
        if (!FMath::IsFinite(AvailableGrip_N) || !FMath::IsFinite(LateralForce_N) ||
            !FMath::IsFinite(LongitudinalBrakeForce_N) || !FMath::IsFinite(GripMargin))
        {
            LongitudinalBrakeForce_N = 0.0f;
            return true;
        }

        const Real SafeGrip = FMath::Max(Real(0), AvailableGrip_N);
        const double LongMagnitude = FMath::Abs(static_cast<double>(LongitudinalBrakeForce_N));
        const double LateralMagnitude = FMath::Abs(static_cast<double>(LateralForce_N));
        const double GripSquared = static_cast<double>(SafeGrip) * SafeGrip;
        const double DemandSquared = LongMagnitude * LongMagnitude +
            LateralMagnitude * LateralMagnitude;
        if (DemandSquared <= GripSquared || LongMagnitude <= UE_SMALL_NUMBER)
        {
            return false;
        }

        const double TargetGrip = static_cast<double>(SafeGrip) *
            FMath::Clamp(GripMargin, Real(0), Real(1));
        const double RemainingSquared = FMath::Max(0.0,
            TargetGrip * TargetGrip - LateralMagnitude * LateralMagnitude);
        const Real LimitedMagnitude = static_cast<Real>(FMath::Sqrt(RemainingSquared));
        LongitudinalBrakeForce_N = FMath::Sign(LongitudinalBrakeForce_N) *
            FMath::Min(FMath::Abs(LongitudinalBrakeForce_N), LimitedMagnitude);
        return true;
    }

    template<typename Real>
    inline bool ApplyFrictionCircle(Real AvailableGrip_N, Real SideSlipModifier,
        Real& LongitudinalForce_N, Real& LateralForce_N)
    {
        if (!FMath::IsFinite(AvailableGrip_N) || !FMath::IsFinite(SideSlipModifier) ||
            !FMath::IsFinite(LongitudinalForce_N) || !FMath::IsFinite(LateralForce_N))
        {
            LongitudinalForce_N = 0.0f;
            LateralForce_N = 0.0f;
            return true;
        }

        const Real SafeGrip = FMath::Max(Real(0), AvailableGrip_N);
        const double LengthSquared = static_cast<double>(LongitudinalForce_N) * LongitudinalForce_N +
            static_cast<double>(LateralForce_N) * LateralForce_N;
        const double GripSquared = static_cast<double>(SafeGrip) * SafeGrip;
        if (LengthSquared <= GripSquared || LengthSquared <= UE_SMALL_NUMBER)
        {
            return false;
        }

        const Real Scale = static_cast<Real>(SafeGrip / FMath::Sqrt(LengthSquared)) *
            FMath::Clamp(SideSlipModifier, Real(0), Real(1));
        LongitudinalForce_N *= Scale;
        LateralForce_N *= Scale;
        return true;
    }

    inline float DefaultSteeringScale(float AbsForwardSpeed_cm_s)
    {
        const float Speed = FMath::Max(0.0f,
            FMath::IsFinite(AbsForwardSpeed_cm_s) ? AbsForwardSpeed_cm_s : 0.0f);
        if (Speed <= 894.0f)
        {
            return FMath::Lerp(1.0f, 0.8f, Speed / 894.0f);
        }
        if (Speed <= 2682.0f)
        {
            return FMath::Lerp(0.8f, 0.4f, (Speed - 894.0f) / (2682.0f - 894.0f));
        }
        if (Speed <= 5364.0f)
        {
            return FMath::Lerp(0.4f, 0.3f, (Speed - 2682.0f) / (5364.0f - 2682.0f));
        }
        return 0.3f;
    }

    struct FTrace
    {
        FVector Start;
        FVector End;
    };

    inline FTrace MakeTrace(const FVector& Rest, const FVector& Down, float Raise, float Drop,
        float Radius, float SafetyMargin, bool bSphere)
    {
        // A sphere already includes its radius. Both shapes stop at the same reachable ground.
        return { Rest - Down * (Raise + SafetyMargin + (bSphere ? Radius : 0.0f)),
                 Rest + Down * (Drop + (bSphere ? 0.0f : Radius)) };
    }

    inline float DirectTraceRaise(const FVector& Rest, const FVector& ChassisCOM,
        const FVector& Down, float AuthoredRaise)
    {
        // Direct suspension has no positional constraint. Start its query at
        // least as high as the chassis COM projection so the complete segment
        // cannot move below a supporting surface before the chassis reaches it.
        const float RestToCOM = FVector::DotProduct(Rest - ChassisCOM, Down);
        return FMath::Max(FMath::Max(0.0f, AuthoredRaise), RestToCOM);
    }

    inline float PenetrationRecoveryDistance(float PenetrationDepth, float SafetyMargin)
    {
        // Move a penetrating query start beyond its reported MTD and leave a
        // small positive gap. The retry then produces a usable time of impact.
        const float Padding = FMath::Max(1.0f, SafetyMargin);
        return FMath::Max(0.0f, PenetrationDepth) + Padding;
    }

    inline FVector WheelCenter(const FVector& HitLocation, const FVector& ImpactPoint,
        const FVector& Down, float Radius, bool bSphere)
    {
        return bSphere ? HitLocation : ImpactPoint - Down * Radius;
    }

    inline float SuspensionOffset(const FVector& Rest, const FVector& Center, const FVector& Down)
    {
        return FVector::DotProduct(Rest - Center, Down);
    }

    inline float ContactCompressionSpeed(const FVector& RelativeVelocity, const FVector& Normal, const FVector& Down)
    {
        const double Projection = FVector::DotProduct(Normal, Down);
        return FMath::Abs(Projection) > UE_KINDA_SMALL_NUMBER ?
            FVector::DotProduct(RelativeVelocity, Normal) / Projection : 0.0f;
    }

    // Axial travel dx maps to normal travel p*dx. Its work-conjugate
    // normal reaction is Q/p; never substitute a tangential strut reaction.
    inline bool SuspensionNormalProjection(const FVector& Down, const FVector& Normal, double& Projection)
    {
        Projection = 0;
        if (Down.ContainsNaN() || Normal.ContainsNaN() || !Down.IsNormalized() || !Normal.IsNormalized()) return false;
        Projection = FVector::DotProduct(-Down, Normal);
        return FMath::IsFinite(Projection) && Projection > UE_KINDA_SMALL_NUMBER;
    }

    inline bool SuspensionAxialSpeed(const FVector& RelativeVelocityCmS, const FVector& Normal,
        double Projection, double& SpeedCmS)
    {
        SpeedCmS = 0;
        if (RelativeVelocityCmS.ContainsNaN() || Normal.ContainsNaN() || !Normal.IsNormalized() ||
            !FMath::IsFinite(Projection) || Projection <= UE_KINDA_SMALL_NUMBER) return false;
        SpeedCmS = -FVector::DotProduct(RelativeVelocityCmS, Normal) / Projection;
        return FMath::IsFinite(SpeedCmS) && FMath::Abs(SpeedCmS) <= TNumericLimits<float>::Max();
    }

    inline bool SuspensionNormalReaction(double AxialForceN, const FVector& Normal, double Projection,
        FVector& ForceWorldN)
    {
        ForceWorldN = FVector::ZeroVector;
        if (!FMath::IsFinite(AxialForceN) || AxialForceN < 0 || Normal.ContainsNaN() || !Normal.IsNormalized() ||
            !FMath::IsFinite(Projection) || Projection <= UE_KINDA_SMALL_NUMBER) return false;
        ForceWorldN = Normal * (AxialForceN / Projection);
        return !ForceWorldN.ContainsNaN() && !FVector(ForceWorldN * 100.).ContainsNaN();
    }

    inline float DampingCoefficient(float Stiffness_N_cm, float Mass_kg, float Ratio)
    {
        return 0.2f * Ratio * FMath::Sqrt(FMath::Max(0.0f, Stiffness_N_cm * Mass_kg));
    }

    inline float SpringForce(float Compression, float CompressionSpeed, float Stiffness_N_cm, float Damping)
    {
        return FMath::Max(0.0f, Compression * Stiffness_N_cm + CompressionSpeed * Damping);
    }

    /**
     * Force used by the direct-force suspension path once the legal stroke is
     * exhausted.  A direct spring has no Chaos constraint hard stop to enforce
     * MaxRaise, so this barrier must remain load bearing even when the authored
     * spring is too soft for the configured aircraft mass.  Inputs and output
     * are Newtons / centimetres; the caller converts Newtons to Chaos' cm-based
     * force units exactly once.
     */
    inline float HardstopStiffness(float RestingForce_N, float Stiffness_N_cm)
    {
        // One centimetre of compliance keeps this explicit penalty stable at
        // normal physics rates while making its units explicit. The resulting
        // stiffness scales with the wheel's actual static load.
        constexpr float StopCompliance_cm = 1.0f;
        return FMath::Max(FMath::Max(0.0f, Stiffness_N_cm),
            FMath::Max(0.0f, RestingForce_N) / StopCompliance_cm);
    }

    inline float HardstopForce(float LegalSpringForce_N, float RestingForce_N,
        float SprungMass_kg, float Penetration_cm, float CompressionSpeed_cm_s,
        float Stiffness_N_cm, float DampingRatio)
    {
        if (!FMath::IsFinite(LegalSpringForce_N) || !FMath::IsFinite(RestingForce_N) ||
            !FMath::IsFinite(SprungMass_kg) || !FMath::IsFinite(Penetration_cm) ||
            !FMath::IsFinite(CompressionSpeed_cm_s) || !FMath::IsFinite(Stiffness_N_cm) ||
            !FMath::IsFinite(DampingRatio))
        {
            return 0.0f;
        }

        const float SafeRestingForce = FMath::Max(0.0f, RestingForce_N);
        const float SafeBaseForce = FMath::Max(0.0f, LegalSpringForce_N);
        const float SafePenetration = FMath::Max(0.0f, Penetration_cm);
        const float SafeSpeed = FMath::Max(0.0f, CompressionSpeed_cm_s);

        // At the stop the gear must at least be able to carry its static share
        // of gravity.  This does not retune the authored spring in normal
        // travel; it only prevents a direct-mode wheel from falling through the
        // runway after the finite stroke has been exhausted.
        const float StopStiffness = HardstopStiffness(SafeRestingForce, Stiffness_N_cm);
        const float StopDamping = DampingCoefficient(StopStiffness,
            FMath::Max(0.0f, SprungMass_kg), FMath::Clamp(DampingRatio, 0.0f, 1.0f));
        const float Force = FMath::Max(SafeBaseForce, SafeRestingForce) +
            SafePenetration * StopStiffness + SafeSpeed * StopDamping;

        // Keep pathological impulses finite while leaving ample headroom for
        // heavy aircraft and strong touchdown forces.
        const float ForceLimit = FMath::Max(1.0e6f, SafeRestingForce * 1024.0f);
        return FMath::Min(FMath::Max(0.0f, Force), ForceLimit);
    }

    // Bounded shared GT/PT equilibrium solve. A false result retains an
    // explicit equal-load estimate; it never describes that fallback as balanced.
    inline bool TryMinimumVarianceMassesBounded(const FVector* Positions,int32 Count,
        const FVector& COM,float TotalMass,float* Masses)
    {
        if(Count<=0||Count>16||!FMath::IsFinite(TotalMass)||TotalMass<=0||COM.ContainsNaN())return false;
        FVector2D Mean=FVector2D::ZeroVector;
        for(int32 I=0;I<Count;++I)
        {
            if(Positions[I].ContainsNaN())return false;
            Mean+=FVector2D(Positions[I].X-COM.X,Positions[I].Y-COM.Y);
        }
        Mean/=Count;
        double XX=0,XY=0,YY=0;FVector2D Longest=FVector2D::ZeroVector;
        for(int32 I=0;I<Count;++I)
        {
            const FVector2D D(Positions[I].X-COM.X-Mean.X,Positions[I].Y-COM.Y-Mean.Y);
            XX+=D.X*D.X;XY+=D.X*D.Y;YY+=D.Y*D.Y;
            if(D.SizeSquared()>Longest.SizeSquared())Longest=D;
        }
        const double Determinant=XX*YY-XY*XY;
        FVector2D Lambda=FVector2D::ZeroVector;
        if(Determinant>1.e-10*FMath::Square(XX+YY))
        {
            Lambda.X=TotalMass*(-Mean.X*YY+Mean.Y*XY)/Determinant;
            Lambda.Y=TotalMass*(-Mean.Y*XX+Mean.X*XY)/Determinant;
        }
        else if(XX+YY>UE_SMALL_NUMBER)
        {
            const FVector2D Direction=Longest.GetSafeNormal();
            if(FMath::Abs(Mean.X*Direction.Y-Mean.Y*Direction.X)>0.01)return false;
            Lambda=Direction*(-TotalMass*FVector2D::DotProduct(Mean,Direction)/(XX+YY));
        }
        else if(!Mean.IsNearlyZero(0.01))return false;
        float Candidate[16]{};double Sum=0;FVector2D Moment=FVector2D::ZeroVector;
        for(int32 I=0;I<Count;++I)
        {
            const FVector2D D(Positions[I].X-COM.X-Mean.X,Positions[I].Y-COM.Y-Mean.Y);
            const double Mass=TotalMass/Count+FVector2D::DotProduct(D,Lambda);
            if(!FMath::IsFinite(Mass)||Mass<-TotalMass*1.e-6)return false;
            Candidate[I]=float(FMath::Max(0.0,Mass));Sum+=Candidate[I];
            Moment+=FVector2D(Positions[I].X-COM.X,Positions[I].Y-COM.Y)*Candidate[I];
        }
        const double Tolerance=FMath::Max(0.01,TotalMass*1.e-5);
        if(FMath::Abs(Sum-TotalMass)>Tolerance||Moment.Size()>Tolerance*FMath::Max(1.0,Longest.Size()))return false;
        for(int32 I=0;I<Count;++I)Masses[I]=Candidate[I];
        return true;
    }

    inline bool ComputeSprungMassesBounded(const FVector* Positions,int32 Count,
        const FVector& COM,float TotalMass,float* Masses)
    {
        if(Count<0||Count>16)return false;
        const float Equal=Count&&FMath::IsFinite(TotalMass)?FMath::Max(0.f,TotalMass)/Count:0.f;
        for(int32 I=0;I<Count;++I)Masses[I]=Equal;
        if(TryMinimumVarianceMassesBounded(Positions,Count,COM,TotalMass,Masses))return true;
        // The COM may be inside the convex hull despite negative unconstrained
        // loads. Average feasible faces (at most 560 triangles / 120 segments).
        // In 2D every supported COM has a feasible subset of at most 3 points.
        double Sum[16]{};int32 Solutions=0;
        for(int32 A=0;A<Count-2;++A)for(int32 B=A+1;B<Count-1;++B)for(int32 C=B+1;C<Count;++C)
        {
            const FVector Triangle[3]={Positions[A],Positions[B],Positions[C]};float Loads[3]{};
            if(TryMinimumVarianceMassesBounded(Triangle,3,COM,TotalMass,Loads))
            {Sum[A]+=Loads[0];Sum[B]+=Loads[1];Sum[C]+=Loads[2];++Solutions;}
        }
        if(!Solutions)for(int32 A=0;A<Count-1;++A)for(int32 B=A+1;B<Count;++B)
        {
            const FVector Segment[2]={Positions[A],Positions[B]};float Loads[2]{};
            if(TryMinimumVarianceMassesBounded(Segment,2,COM,TotalMass,Loads))
            {Sum[A]+=Loads[0];Sum[B]+=Loads[1];++Solutions;}
        }
        if(!Solutions)for(int32 A=0;A<Count;++A)
        {
            float Load=0;
            if(TryMinimumVarianceMassesBounded(Positions+A,1,COM,TotalMass,&Load))
            {Sum[A]+=Load;++Solutions;}
        }
        if(!Solutions)return false;
        for(int32 I=0;I<Count;++I)Masses[I]=float(Sum[I]/Solutions);
        return true;
    }

    inline bool TryMinimumVarianceMasses(const TArray<FVector>& Positions,const FVector& COM,
        float TotalMass,TArray<float>& Masses)
    {
        Masses.Init(Positions.Num()?TotalMass/Positions.Num():0.f,Positions.Num());
        return TryMinimumVarianceMassesBounded(Positions.GetData(),Positions.Num(),COM,TotalMass,Masses.GetData());
    }

    inline bool ComputeSprungMasses(const TArray<FVector>& Positions,const FVector& COM,
        float TotalMass,TArray<float>& Masses)
    {
        Masses.SetNum(Positions.Num());
        return ComputeSprungMassesBounded(Positions.GetData(),Positions.Num(),COM,TotalMass,Masses.GetData());
    }

}
