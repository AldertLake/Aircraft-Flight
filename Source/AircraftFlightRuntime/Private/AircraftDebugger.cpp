// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "AircraftComponent.h"
#include "Engine/Canvas.h"
#include "DisplayDebugHelpers.h"



void UAircraftComponent::DisplayDebug(
    UCanvas* Canvas,
    const FDebugDisplayInfo& DebugDisplay,
    float& YL,
    float& YPos)
{

#if !(UE_BUILD_SHIPPING)
    if (!Canvas || !DebugDisplay.IsDisplayOn(TEXT("AircraftFlight")))
    {
        return;
    }

    UFont* Font = GEngine ? GEngine->GetSmallFont() : nullptr;
    if (!Font)
    {
        return;
    }

    const float X = 50.0f;
    const float Y = 80.0f;
    const float W = 320.0f;
    const float H = 420.0f;

    const FLinearColor BgColor(0.02f, 0.02f, 0.02f, 0.75f);
    const FLinearColor BorderColor(0.1f, 0.1f, 0.1f, 1.0f);
    const FLinearColor SectionTitleColor(0.0f, 0.8f, 1.0f, 1.0f); // Bright Cyan
    const FLinearColor LabelColor(0.7f, 0.7f, 0.7f, 1.0f);
    const FLinearColor ValueColor(1.0f, 1.0f, 1.0f, 1.0f);
    const FLinearColor WarningColor(1.0f, 0.2f, 0.2f, 1.0f);
    const FLinearColor SuccessColor(0.2f, 1.0f, 0.2f, 1.0f);

    // Background
    FCanvasTileItem Background(FVector2D(X, Y), FVector2D(W, H), BgColor);
    Background.BlendMode = SE_BLEND_Translucent;
    Canvas->DrawItem(Background);

    // Helper for lines
    auto DrawBoxLine = [&](float LineX, float LineY, float LineW, float LineH, const FLinearColor& Color)
    {
        FCanvasTileItem Line(FVector2D(LineX, LineY), FVector2D(LineW, LineH), Color);
        Line.BlendMode = SE_BLEND_Translucent;
        Canvas->DrawItem(Line);
    };

    // Border & Header Line
    DrawBoxLine(X, Y, W, 1.0f, BorderColor);          // Top
    DrawBoxLine(X, Y + H, W, 1.0f, BorderColor);      // Bottom
    DrawBoxLine(X, Y, 1.0f, H, BorderColor);          // Left
    DrawBoxLine(X + W, Y, 1.0f, H, BorderColor);      // Right
    DrawBoxLine(X, Y + 35.0f, W, 1.0f, BorderColor);  // Header Separator

    // Title
    FCanvasTextItem TitleItem(FVector2D(X + 12.0f, Y + 10.0f), FText::FromString(TEXT("JETFLIGHT SYSTEM DIAGNOSTICS")), Font, SectionTitleColor);
    TitleItem.Scale = FVector2D(1.0f, 1.0f);
    Canvas->DrawItem(TitleItem);

    float CurrentY = Y + 45.0f;
    const float RowStep = 18.0f;
    const float Indent = 12.0f;
    const float ColumnX = X + 180.0f;

    auto DrawSection = [&](const TCHAR* Title)
    {
        CurrentY += 5.0f;
        FCanvasTextItem SectionItem(FVector2D(X + 8.0f, CurrentY), FText::FromString(Title), Font, SectionTitleColor);
        SectionItem.Scale = FVector2D(0.85f, 0.85f);
        Canvas->DrawItem(SectionItem);
        CurrentY += RowStep;
    };

    auto DrawRow = [&](const TCHAR* Label, const FString& Value, FLinearColor Color = FLinearColor::White)
    {
        FCanvasTextItem LabelItem(FVector2D(X + Indent, CurrentY), FText::FromString(Label), Font, LabelColor);
        LabelItem.Scale = FVector2D(0.9f, 0.9f);
        Canvas->DrawItem(LabelItem);

        FCanvasTextItem ValueItem(FVector2D(ColumnX, CurrentY), FText::FromString(Value), Font, Color);
        ValueItem.Scale = FVector2D(0.9f, 0.9f);
        Canvas->DrawItem(ValueItem);
        CurrentY += RowStep;
    };

    // --- DYNAMICS ---
    DrawSection(TEXT("[ FLIGHT DYNAMICS ]"));
    DrawRow(TEXT("Airspeed"), FString::Printf(TEXT("%.1f m/s (%.0f km/h)"), FlightDataOutput.Airspeed_ms, FlightDataOutput.Airspeed_ms * 3.6f));
    DrawRow(TEXT("Altitude"), FString::Printf(TEXT("%.1f m"), FlightDataOutput.Altitude_m));
    DrawRow(TEXT("Mach"), FString::Printf(TEXT("%.2f"), FlightDataOutput.CurrentMach));
    DrawRow(TEXT("Angle of Attack"), FString::Printf(TEXT("%.2f deg"), FlightDataOutput.AoA_Degrees));
    DrawRow(TEXT("G-Force (Total)"), FString::Printf(TEXT("%.2f G"), FlightDataOutput.GForce_Total), 
        (FlightDataOutput.bExceedingPositiveGLimit || FlightDataOutput.bExceedingNegativeGLimit) ? WarningColor : FLinearColor::White);

    // --- CONTROLS ---
    const FJetPlayerInput CurrentPlayerInput = GetPlayerInput();
    DrawSection(TEXT("[ PILOT INPUTS ]"));
    DrawRow(TEXT("Throttle"), FString::Printf(TEXT("%.1f%%"), CurrentPlayerInput.ThrottleInput * 100.0f));
    DrawRow(TEXT("Stick Pitch"), FString::Printf(TEXT("%.2f"), CurrentPlayerInput.PitchInput));
    DrawRow(TEXT("Stick Roll"), FString::Printf(TEXT("%.2f"), CurrentPlayerInput.RollInput));
    DrawRow(TEXT("Rudder Yaw"), FString::Printf(TEXT("%.2f"), CurrentPlayerInput.YawInput));
    DrawRow(TEXT("Brakes"), FString::Printf(TEXT("%.1f%%"), CurrentPlayerInput.BrakeInput * 100.0f), CurrentPlayerInput.BrakeInput > 0.1f ? SuccessColor : FLinearColor::White);

    // --- SYSTEMS ---
    DrawSection(TEXT("[ AIRCRAFT SYSTEMS ]"));
    DrawRow(TEXT("Engine Status"), FlightDataOutput.bEngineOn ? TEXT("RUNNING") : TEXT("OFF"), FlightDataOutput.bEngineOn ? SuccessColor : WarningColor);
    DrawRow(TEXT("Afterburner"), FlightDataOutput.bAfterburnerOn ? TEXT("ENGAGED") : TEXT("IDLE"), FlightDataOutput.bAfterburnerOn ? SuccessColor : LabelColor);
    DrawRow(TEXT("Landing Gear"), CurrentPlayerInput.bGearRetractionInput ? TEXT("RETRACTED") : TEXT("DEPLOYED"), CurrentPlayerInput.bGearRetractionInput ? LabelColor : SuccessColor);
    DrawRow(TEXT("Flaps"), FString::Printf(TEXT("%.0f%%"), FlightDataOutput.CurrentFlap * 100.0f));
    
    // --- STATUS / WARNINGS ---
    DrawSection(TEXT("[ SAFETY LIMITS ]"));
    DrawRow(TEXT("Stall Condition"), FlightDataOutput.bIsStalled ? TEXT("STALLED") : TEXT("NOMINAL"), FlightDataOutput.bIsStalled ? WarningColor : SuccessColor);
    DrawRow(TEXT("VNE Limit"), FlightDataOutput.bExceedingVNE ? TEXT("EXCEEDED") : TEXT("SAFE"), FlightDataOutput.bExceedingVNE ? WarningColor : SuccessColor);
    
    if (FlightDataOutput.bIsStalled)
    {
        DrawRow(TEXT("Stall Intensity"), FString::Printf(TEXT("%.2f"), FlightDataOutput.StallIntensity), WarningColor);
    }
#endif
}
