// Fill out your copyright notice in the Description page of Project Settings.


#include "FlightWheel.h"

UFlightWheel::UFlightWheel()
{
    SuspensionAxis = FVector(0.f, 1.f, 0.f);


    SuspensionMaxRaise = 0.f;
    SuspensionMaxDrop = 0.f;


    WheelRadius = 35.f;
    bAffectedByEngine = false;
    bAffectedByBrake = false;
    bAffectedByHandbrake = false;
    FrictionForceMultiplier = 0.0f;
    MaxSteerAngle = 0.0f;
    bAffectedBySteering = false;
}

