// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Discord:  https://discord.gg/QpPPfh6WVn
// ---------------------------------------------------

#include "FlightConfiguration.h"


UFixedWingFlightConfig::UFixedWingFlightConfig() {

    // ── F-16 default curve keys ───────────────────────────────────────────────
    //  These give a smooth, physically plausible F-16 experience out of the box.
    //  Override in your subclass constructor (after Super()) to customise.
    //
    //  Lift curve: CL vs AoA (degrees)
    //    F-16 delta wing has good lift up to ~20° before stalling.
    {
        FRichCurve* C = FlightConfiguration.LiftCurve_AoA.GetRichCurve();
        C->AddKey(-15.f, -0.90f);
        C->AddKey(-10.f, -0.60f);
        C->AddKey(-5.f, -0.25f);
        C->AddKey(0.f, 0.05f);
        C->AddKey(5.f, 0.50f);
        C->AddKey(10.f, 1.00f);
        C->AddKey(15.f, 1.40f);
        C->AddKey(20.f, 1.65f);
        C->AddKey(25.f, 1.50f);   // stall onset
        C->AddKey(30.f, 1.10f);
        C->AddKey(35.f, 0.60f);   // deep stall
        C->AddKey(45.f, 0.40f);
    }

    //  Thrust vs Mach: F-16 F110 turbofan
    //  Slight thrust rise through transonic (ram effect), then falls supersonically.
    {
        FRichCurve* C = FlightConfiguration.ThrustVsMachCurve.GetRichCurve();
        C->AddKey(0.0f, 1.00f);
        C->AddKey(0.5f, 0.97f);
        C->AddKey(0.9f, 1.02f);   // slight transonic boost
        C->AddKey(1.0f, 1.05f);
        C->AddKey(1.2f, 0.95f);
        C->AddKey(1.5f, 0.88f);
        C->AddKey(2.0f, 0.72f);
    }

    //  Authority curves: ramp 0→1 from 0→100 m/s, then boosts slightly at high speed.
    //  MinControllableAirspeed = 20 m/s (default) — authority fades to 0 below that.
    //  Curve provides fine control at taxi speed and crisper feel at high speed.
    {
        auto AddAuthorityKeys = [](FRichCurve* C)
            {
                C->AddKey(0.f, 0.00f);
                C->AddKey(30.f, 0.30f);
                C->AddKey(65.f, 0.80f);   // near MinControllableAirspeed
                C->AddKey(100.f, 1.00f);   // reference speed
                C->AddKey(200.f, 1.20f);   // over-speed boost
                C->AddKey(400.f, 1.40f);   // high-speed precision
                C->AddKey(686.f, 1.50f);   // VNE
            };
        AddAuthorityKeys(FlightConfiguration.PitchAuthorityCurve.GetRichCurve());
        AddAuthorityKeys(FlightConfiguration.RollAuthorityCurve.GetRichCurve());
        AddAuthorityKeys(FlightConfiguration.YawAuthorityCurve.GetRichCurve());
    }

    // Apply SemiRealistic preset defaults over these values.
    FlightConfiguration.ApplyFlightModelPreset();


}

#if WITH_EDITOR
void UFixedWingFlightConfig::PostEditChangeProperty(FPropertyChangedEvent& PropertyChangedEvent)
{
    Super::PostEditChangeProperty(PropertyChangedEvent);

    if (PropertyChangedEvent.GetPropertyName() == GET_MEMBER_NAME_CHECKED(FJetFlightConfiguration, FlightModel))
    {
        FlightConfiguration.ApplyFlightModelPreset();
    }
}
#endif
