// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once
#include "Simulation/AircraftPhysicsTypes.h"

/** Shared empirical wave polar. Snapshot validation guarantees positive widths/scales.
 * The smooth transonic join regularizes the thin-airfoil supersonic trend; no constant drag floor.
 * Double intermediates avoid underflow when squaring small positive authored scales. */
inline float ComputeAircraftWaveDragCoefficient_Internal(const FAircraftAeroPhysicsConfig& C, float Mach)
{
    if (!C.bEnableMachEffects || C.CD_WaveDragPeak==0.f) return 0.f;
    const double M=Mach, Peak=C.WaveDragMachPeak, Delta=M-Peak;
    if (Delta<=0)
    {
        const double X=Delta/double(C.WaveDragWidth);
        return float(double(C.CD_WaveDragPeak)*FMath::Exp(-X*X));
    }
    const double U=FMath::Clamp(Delta/double(C.WaveDragWidth),0.0,1.0);
    const double H=U*U*(3.0-2.0*U), R=C.WaveDragSupersonicDecayScale;
    return float(double(C.CD_WaveDragPeak)*R/FMath::Sqrt(R*R+(M-Peak)*(M+Peak)*H));
}

/** Station-area referenced increments. Sum squares before mixing: opposite angles never cancel drag.
 * Achieved angles already encode jam/loss/parent suppression. All work/storage is fixed capacity. */
inline void ComputeAircraftControlProfileDrag_Internal(const FAircraftPhysicsConfig& C,
    const FAircraftSurfaceState& S, float (&OutCD)[AircraftLimits::MaxAeroStations])
{
    for (float& CD:OutCD) CD=0.f;
    if (S.Count>0)
    {
        const uint8 Count=FMath::Min(S.Count,C.Controls.ActuatorsCount);
        for (uint8 I=0;I<Count;++I)
        {
            const auto& A=C.Controls.Actuators[I];
            if (A.StationIndex<0 || A.StationIndex>=C.Geometry.StationsCount) continue;
            OutCD[A.StationIndex]+=A.ProfileDragCoefficientPerRadianSquared*FMath::Square(S.AchievedRadians[I]);
        }
    }
    else
    {
        for (uint8 I=0;I<C.Geometry.StationsCount;++I)
        {
            const auto& Station=C.Geometry.Stations[I];
            const float Incidence=S.PitchCommand*Station.ControlInputToIncidenceRadians.X+
                S.RollCommand*Station.ControlInputToIncidenceRadians.Y+
                S.YawCommand*Station.ControlInputToIncidenceRadians.Z;
            OutCD[I]=Station.FallbackControlProfileDragCoefficientPerRadianSquared*FMath::Square(Incidence);
        }
    }
}
