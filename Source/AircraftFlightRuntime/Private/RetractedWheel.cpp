// Fill out your copyright notice in the Description page of Project Settings.


#include "RetractedWheel.h"

URetractedWheel::URetractedWheel()
{
    // Suspension — fully collapsed, produces no force
    SuspensionAxis = FVector(0.f, 0.f, -1.f);
    SuspensionMaxRaise = 0.f;
    SuspensionMaxDrop = 0.f;
    SuspensionForceOffset = FVector(0.f, 0.f, 0.f);
    SpringRate = 0.f;
    SuspensionDampingRatio = 0.f;

    // Wheel geometry — smallest possible footprint
    WheelRadius = 1.f;
    WheelWidth = 1.f;
    WheelMass = 0.f;

    // Friction — no ground interaction
    FrictionForceMultiplier = 0.f;
    CorneringStiffness = 0.f;
    SideSlipModifier = 0.f;
    SlipThreshold = 0.f;
    SkidThreshold = 0.f;

    // Steering & drivetrain — fully disconnected
    MaxSteerAngle = 0.f;
    bAffectedBySteering = false;
    bAffectedByEngine = false;
    bAffectedByBrake = false;
    bAffectedByHandbrake = false;

    // Lateral & longitudinal authority — zero
    MaxBrakeTorque = 0.f;
    MaxHandBrakeTorque = 0.f;
}

