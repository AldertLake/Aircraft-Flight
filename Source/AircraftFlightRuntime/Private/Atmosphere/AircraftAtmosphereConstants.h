// -----------------------------------------------------
// Copyright   (c) 2025 AldertLake. All Rights Reserved.
// GitHub:     https://github.com/AldertLake/
// Discord:    https://discord.gg/QpPPfh6WVn
// -----------------------------------------------------

#pragma once

namespace AircraftAtmosphereConstants
{
constexpr double GasConstant=287.0528;
constexpr double Gamma=1.4;
constexpr double StandardGravity=9.80665;
constexpr double StandardTemperature=288.15;
constexpr double StandardPressure=101325.0;
constexpr double StandardDensity=1.225;
constexpr double EarthGeopotentialRadiusM=6356766.0;
constexpr double MinimumGeometricAltitudeM=-2000.0;
constexpr double MaximumGeopotentialAltitudeM=30000.0;
constexpr double MaximumGeometricAltitudeM=EarthGeopotentialRadiusM*MaximumGeopotentialAltitudeM/
    (EarthGeopotentialRadiusM-MaximumGeopotentialAltitudeM);
// Evaluated once from the constants above; independent reference tests verify the derivations.
// P11 = p0*(216.65/T0)^(g/(0.0065*R)); P20 = P11*exp(-g*9000/(R*216.65)).
constexpr double Pressure11KmPa=22632.03182222118;
constexpr double Pressure20KmPa=5474.873528270829;
constexpr double StandardSoundSpeedMps=340.29394653446303; // sqrt(gamma*R*T0)
constexpr double SonicImpactPressurePa=90476.04700911304; // p0*(1.2^3.5-1)
constexpr double RayleighCoefficient=1.2875597357914663; // (6/5)^3.5*(6/7)^2.5
constexpr double InvSqrtThree=0.57735026918962576451;
}
