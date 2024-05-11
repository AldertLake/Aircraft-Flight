// ---------------------------------------------------
// Copyright (c) 2025 AldertLake. All Rights Reserved.
// GitHub:   https://github.com/AldertLake/
// Support:  https://ko-fi.com/aldertlake
// ---------------------------------------------------

#include "JetAircraftPawn.h"
#include "Engine/Canvas.h"
#include "DisplayDebugHelpers.h"


//AJetAircraftPawn


void AJetAircraftPawn::DisplayDebug(
    UCanvas* Canvas,
    const FDebugDisplayInfo& DebugDisplay,
    float& YL,
    float& YPos)
{
    Super::DisplayDebug(Canvas, DebugDisplay, YL, YPos);

#if !(UE_BUILD_SHIPPING)
    if (!Canvas || !DebugDisplay.IsDisplayOn(TEXT("JetFlight")))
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
    const float W = 360.0f;
    const float H = 230.0f;

    const FLinearColor BgColor(0.f, 0.f, 0.f, 0.65f);
    const FLinearColor BorderColor(FColor::Cyan);
    const FLinearColor TextColor(FColor::White);
    const FLinearColor TitleColor(FColor::Cyan);

    // Background
    FCanvasTileItem Background(
        FVector2D(X, Y),
        FVector2D(W, H),
        BgColor
    );
    Background.BlendMode = SE_BLEND_Translucent;
    Canvas->DrawItem(Background);

    // Border
    auto DrawBoxLine = [&](float LineX, float LineY, float LineW, float LineH)
        {
            FCanvasTileItem Line(
                FVector2D(LineX, LineY),
                FVector2D(LineW, LineH),
                BorderColor
            );
            Line.BlendMode = SE_BLEND_Translucent;
            Canvas->DrawItem(Line);
        };

    DrawBoxLine(X, Y, W, 2.0f);          // Top
    DrawBoxLine(X, Y + H, W, 2.0f);      // Bottom
    DrawBoxLine(X, Y, 2.0f, H);          // Left
    DrawBoxLine(X + W, Y, 2.0f, H);      // Right

    // Title
    FCanvasTextItem TitleItem(
        FVector2D(X + 12.0f, Y + 10.0f),
        FText::FromString(TEXT("JetFlight Debug")),
        Font,
        TitleColor
    );
    TitleItem.Scale = FVector2D(1.2f, 1.2f);
    Canvas->DrawItem(TitleItem);

    // Columns
    const float LeftCol = X + 16.0f;
    const float RightCol = X + 185.0f;
    float RowY = Y + 48.0f;
    const float RowStep = 22.0f;

    auto DrawRow = [&](const TCHAR* Label, const TCHAR* Value)
        {
            FCanvasTextItem LabelItem(
                FVector2D(LeftCol, RowY),
                FText::FromString(Label),
                Font,
                TextColor
            );
            Canvas->DrawItem(LabelItem);

            FCanvasTextItem ValueItem(
                FVector2D(RightCol, RowY),
                FText::FromString(Value),
                Font,
                TextColor
            );
            Canvas->DrawItem(ValueItem);

            RowY += RowStep;
        };

    DrawRow(TEXT("Airspeed"), TEXT("850 km/h"));
    DrawRow(TEXT("Altitude"), TEXT("4500 m"));
    DrawRow(TEXT("Throttle"), TEXT("92%"));
    DrawRow(TEXT("Engine RPM"), TEXT("2300"));
    DrawRow(TEXT("Pitch"), TEXT("12.5"));
    DrawRow(TEXT("Roll"), TEXT("-4.2"));
    DrawRow(TEXT("Stall"), TEXT("NO"));
#endif
}