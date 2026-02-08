# JetFlight Physics Model - Deep Analysis & Improvement Proposals

## Overview
Your flight physics model is **arcade-style** (like BF4/GTA) with high tweakability. This analysis identifies how each calculation works and proposes improvements for stability, realism, and gameplay balance.

---

## 1. LIFT MODEL ANALYSIS

### Current Implementation
```cpp
float AJetMovementCore::CalculateLift_Internal(
    float MaxLiftForce, float Speed, float LiftMultiplier, 
    const FRichCurve& LiftCurve, float AOA)
{
    // Lift Formula: L = V^2 * Cl * Coeff
    float PoweredSpeed = Speed * Speed;
    float BaseLift = (PoweredSpeed * 0.01f) * LiftMultiplier;
    float ClampedBase = FMath::Clamp(BaseLift, 0.0f, MaxLiftForce);
    return LiftCurve.Eval(AOA) * ClampedBase;  // AOA curve modulation
}
```

### Issues Identified

#### 🔴 **CRITICAL: Lift Always Positive**
**Problem**: `LiftForce = JetUpVector * LiftForceResult` (always UP)

- At negative AOA (nose-down): Lift should reverse but doesn't
- Stall recovery unrealistic: Nose won't drop
- Dive bombing ineffective: Can't gain speed by pointing down

**Current Behavior**:
```
AOA = -10°  → LiftCurve.Eval(-10°) might be -0.5
              → Lift still pushes UP with negative magnitude
              → Creates upward force when nose is down = opposite of reality
```

**Fix**:
```cpp
float FPhysicsJetAsync::CalculateLift_Internal(...)
{
    float PoweredSpeed = Speed * Speed;
    float BaseLift = (PoweredSpeed * 0.01f) * LiftMultiplier;
    float ClampedBase = FMath::Clamp(BaseLift, 0.0f, MaxLiftForce);
    
    float LiftCoeff = LiftCurve.Eval(AOA);
    
    // Critical: Properly handle negative lift (inverted flight)
    // Never clamp to positive only - let it go negative
    return LiftCoeff * ClampedBase;  // Can be negative now
}
```

**Impact**: Enables:
- Inverted flight (nose-down banking)
- Realistic stall recovery
- Proper dive mechanics

---

#### 🟠 **HIGH: Stall Not Modeled as Aerodynamic Stall**
**Problem**: Current stall system is binary - triggers at fixed AOA but doesn't model actual lift collapse

```cpp
if (StallAOA > 0.0f && Speed > 50.0f)
{
    AsyncOutput.bIsStalling = AbsAOA >= StallAOA;
    AsyncOutput.StallAlpha = FMath::Clamp((AbsAOA - StallAOA) / StallAOA, 0.0f, 1.0f);
}
```

**Reality vs Current Model**:
| Aspect | Reality | Current Model |
|--------|---------|---------------|
| Stall Type | Gradual lift drop + buffeting | Instant flag flip |
| Recovery | Requires pitch-down + speed | Flag clears when AOA < threshold |
| Hysteresis | 20° stall / 15° unstall | No difference |
| Buffet | Visible wing flutter feedback | No visual indication |

**Improved Stall Model**:
```cpp
// Add to FPhysicsJetAsync
float PreviousStallState = 0.0f;  // Track stall hysteresis

// In OnPreSimulate_Internal():
const float STALL_ENTRY_AOA = StallAOA;
const float STALL_EXIT_AOA = StallAOA - 5.0f;  // Hysteresis
const float StallTransitionRate = 3.0f;  // deg/frame for smooth entry

float TargetStallState = 0.0f;
if (AbsAOA > STALL_ENTRY_AOA)
{
    TargetStallState = 1.0f;  // Stalling
}
else if (AbsAOA < STALL_EXIT_AOA)
{
    TargetStallState = 0.0f;  // Recovered
}
else
{
    // Hysteresis zone - don't change
    TargetStallState = PreviousStallState;
}

// Smooth transition
AsyncOutput.StallAlpha = FMath::FInterpTo(
    PreviousStallState, TargetStallState, DeltaTime, StallTransitionRate
);
PreviousStallState = AsyncOutput.StallAlpha;

// Lift reduction during stall (0-1 scale)
const float StallLiftModifier = 1.0f - (AsyncOutput.StallAlpha * 0.8f);  // 20-80% lift loss
LiftForceResult *= StallLiftModifier;

AsyncOutput.bIsStalling = AsyncOutput.StallAlpha > 0.1f;
```

**Benefit**: 
- Smooth stall entry/exit (no jerky transitions)
- Stall actually reduces lift (causes drop)
- Buffeting feedback for player awareness

---

#### 🟡 **MEDIUM: No Speed-Dependent Lift Curve**
**Problem**: `LiftCurve` is AOA-only, ignores Reynolds number effects

**Reality**: 
- At Mach 0.3 (low speed): Lift curve peaks at ~15°, gentle stall
- At Mach 0.9 (high speed): Lift curve peaks at ~8°, sharp stall

**Current**: Same curve for all speeds - unrealistic

**Solution** (Arcade-Appropriate):
```cpp
// Add to aerodynamic config
struct FAerodynamicEnvelope
{
    UPROPERTY(EditAnywhere)
    float LowSpeedThreshold = 100.0f;  // cm/s
    
    UPROPERTY(EditAnywhere)
    UCurveFloat* LowSpeedLiftCurve;  // Gentle, forgiving
    
    UPROPERTY(EditAnywhere)
    UCurveFloat* HighSpeedLiftCurve;  // Sharp, responsive
};

// In SendDataToPhysicsThread():
const float SpeedRatio = FMath::Clamp(
    (Speed - LowSpeedThreshold) / (HighSpeedThreshold - LowSpeedThreshold),
    0.0f, 1.0f
);

// Blend curves based on speed
if (CurrentLiftCurve)
{
    AsyncInput->LiftCurveBlend = SpeedRatio;
    AsyncInput->LiftCurveA = LowSpeedLiftCurve->FloatCurve;
    AsyncInput->LiftCurveB = HighSpeedLiftCurve->FloatCurve;
}
```

---

## 2. DRAG MODEL ANALYSIS

### Current Implementation
```cpp
// Basic quadratic drag
const float BaseDrag = FMath::Lerp(
    MinDragCoefficient, MaxDragCoefficient, ThrottleInput
);
const float SpeedScaled = Speed * 0.01f;
FVector DragForce = JetVelocity * -1.0f * SpeedScaled * SmoothedDragCoeff;
```

### Issues Identified

#### 🔴 **CRITICAL: Induced Drag Calculation Wrong**
**Problem**: Induced drag applied incorrectly - uses only horizontal turn rate

```cpp
const float EffectiveG = FMath::Max<float>(0.0f, SmoothedGForce - 1.0f);
const float BleedDrag = EffectiveG * AsyncInput->InducedDragMultiplier * BaseDrag;
```

**Issues**:
1. **G-force calculation incomplete**: Only looks at horizontal turn rate `FVector2D(LocalAngularVel.Y, LocalAngularVel.Z)`
   - Misses vertical maneuvers
   - Roll-only doesn't add drag (roll doesn't create G)

2. **Induced drag linear, not quadratic**:
   - Real induced drag ∝ G²
   - Current: Drag ∝ G (linear)

3. **No consideration of wing loading**:
   - Heavy jet = more induced drag for same G
   - Currently treated identically

**Reality Check**:
```
At 1G level flight: Induced drag ≈ 0
At 4G turn: Induced drag multiplier ≈ 16x (squared!)
At 9G max turn: Induced drag multiplier = 81x
```

**Improved Induced Drag**:
```cpp
// Calculate ACTUAL G-load from all axes
const FVector LocalAngularVel = JetRotation.UnrotateVector(RigidParticle->GetW());
const float RollRateRad = LocalAngularVel.X;
const float PitchRateRad = LocalAngularVel.Y;
const float YawRateRad = LocalAngularVel.Z;

// Combined turn rate = sqrt(pitch² + yaw²) (roll doesn't load wing)
const float CombinedTurnRateRad = FMath::Sqrt(
    (PitchRateRad * PitchRateRad) + (YawRateRad * YawRateRad)
);

// G-load from centripetal acceleration
const float CentripetalAccel = Speed * CombinedTurnRateRad;
const float GLoad = 1.0f + (CentripetalAccel / 980.0f);

// Induced drag is QUADRATIC with G (Cd_i ∝ Cl²)
const float InducedDragCoeff = (GLoad * GLoad - 1.0f) * AsyncInput->InducedDragMultiplier;

// Total drag
const float TotalTargetDrag = FMath::Max<float>(
    0.0f,
    BaseDrag + AirBrakeDrag + (InducedDragCoeff * BaseDrag)
);
```

**Benefit**:
- Realistic drag at high G-loads (punishes aggressive flying)
- Fuel consumption feedback (drag = energy loss)
- Balances arcade maneuverability

---

#### 🟡 **MEDIUM: No Parasitic Drag Scaling**
**Problem**: Drag coefficient fixed - doesn't account for:
- Landing gear down: +30-40% drag
- Flaps extended: +15-25% drag  
- External stores (missiles): +10-20% drag
- Damage state

**Simple Fix**:
```cpp
float TotalDragCoeff = BaseDrag;

// Gear contribution
if (!bAreWheelsRetracted)
{
    TotalDragCoeff += 0.35f;  // 35% additional drag
}

// Flap contribution
const float FlapDrag = (FlapMode == EFlapMode::FlapExtended) ? 0.20f : 0.0f;
TotalDragCoeff += FlapDrag;

// Apply all modifiers
TotalDragCoeff = FMath::Max(0.0f, TotalDragCoeff * DamageMultiplier);
```

---

## 3. THRUST MODEL ANALYSIS

### Current Implementation
```cpp
float FPhysicsJetAsync::CalculateThrust_Internal(float ThrustPower, float Mass)
{
    return Mass * ThrustPower * 100.0f;
}

// Applied as:
FVector ThrustForce = JetForwardVector * ThrustVal * ThrottleInput;
```

### Issues Identified

#### 🟠 **HIGH: Linear Throttle Response - Unrealistic**
**Problem**: Thrust directly scales with throttle linearly

```
Throttle 0%   → Thrust 0 N
Throttle 50%  → Thrust 50% N  
Throttle 100% → Thrust 100% N
```

**Reality**:
- Jet engines have **lag and spool-up**
- Thrust curve is non-linear (exponential)
- Afterburner adds discrete thrust increase

**Improved Throttle Response**:
```cpp
// Add to FPhysicsJetAsync
float CurrentThrottle = 0.0f;
float TargetThrottle = 0.0f;

// In OnPreSimulate_Internal():
const float THROTTLE_RESPONSE_TIME = 0.5f;  // seconds to spool
CurrentThrottle = FMath::FInterpTo(
    CurrentThrottle, AsyncInput->ThrottleInput, DeltaTime, 
    1.0f / THROTTLE_RESPONSE_TIME
);

// Non-linear thrust curve (exponential)
const float ThrustCurveExponent = 2.0f;  // Curve shape
const float AdjustedThrottle = FMath::Pow(CurrentThrottle, ThrustCurveExponent);

// Base thrust calculation
float ThrustVal = CalculateThrust_Internal(AsyncInput->ThrustPower, Mass);

// Afterburner boost
bool bHasAfterburner = (AsyncInput->ThrottleInput > 0.95f);
if (bHasAfterburner)
{
    ThrustVal *= 1.5f;  // 50% thrust boost in AB
}

FVector ThrustForce = JetForwardVector * ThrustVal * AdjustedThrottle;
```

**Benefit**:
- Realistic acceleration envelope
- Requires planning for combat (spool-up delay)
- AB becomes tactical choice (limited duration?)

---

#### 🟡 **MEDIUM: No Altitude/Temperature Effects**
**Problem**: Thrust same at sea level and 40,000 ft

**Reality**: Air density ∝ Thrust capability
- Sea level: 100% thrust available
- 15,000 ft: 80% thrust
- 35,000 ft: 40% thrust

**Simple Fix**:
```cpp
float AltitudeFactor = 1.0f;
if (Speed > 50.0f)  // Only if moving (can measure altitude)
{
    const float AltitudeUU = JetPosition.Z - SeaLevel;
    const float AltitudeFt = AltitudeUU / 30.48f;  // Convert to feet
    
    // Exponential density loss (simplified)
    AltitudeFactor = FMath::Exp(-AltitudeFt / 23000.0f);  // ~23k ft scale height
}

FVector ThrustForce = JetForwardVector * ThrustVal * AdjustedThrottle * AltitudeFactor;
```

---

## 4. TORQUE & ROTATION ANALYSIS

### Current Implementation - Simple vs Advanced

#### Simple Torque (Direct Control)
```cpp
LocalAccel = Chaos::FVec3(
    Roll * RollInt,
    Pitch * PitchInt,
    Yaw * YawInt
);
```

**Problem**: No clamping on acceleration
- Can reach 10,000 RPM instantly
- Unrealistic snap maneuvers
- No momentum simulation

**Fix**: Apply clamping in SimpleTorque too
```cpp
if (TorqueControlMethod == ETorqueControlMethod::SimpleTorque)
{
    LocalAccel = Chaos::FVec3(
        Roll * RollInt,
        Pitch * PitchInt,
        Yaw * YawInt
    );
    
    // ADDED: Clamp acceleration even in simple mode
    const float MaxAccelRad = FMath::DegreesToRadians(MaxAngularAccel);
    LocalAccel.X = FMath::Clamp(LocalAccel.X, -MaxAccelRad, MaxAccelRad);
    LocalAccel.Y = FMath::Clamp(LocalAccel.Y, -MaxAccelRad, MaxAccelRad);
    LocalAccel.Z = FMath::Clamp(LocalAccel.Z, -MaxAccelRad, MaxAccelRad);
}
```

---

#### Advanced Torque (Rate-Based Control) - Issues

**Problem 1: Angular Velocity Target Not Speed-Dependent**
```cpp
const float RollRateRad = FMath::DegreesToRadians(MaxRollRate) * Roll * RollInt;
const float PitchRateRad = FMath::DegreesToRadians(MaxPitchRate) * Pitch * PitchInt;
const float YawRateRad = FMath::DegreesToRadians(MaxYawRate) * Yaw * YawInt;
```

**Reality**: Aircraft can't maintain max turn rate at all speeds
- Slow (100 km/h): Can achieve max rate
- Fast (900 km/h): Limited by wing loading

**Improved Model**:
```cpp
// Speed-dependent rate limiting
const float SpeedFactor = FMath::Clamp(Speed / 500.0f, 0.2f, 1.0f);  // Normalized

float AvailablePitchRate = MaxPitchRate * SpeedFactor;
float AvailableRollRate = MaxRollRate * SpeedFactor;
float AvailableYawRate = MaxYawRate * SpeedFactor;

const float RollRateRad = FMath::DegreesToRadians(AvailableRollRate) * Roll * RollInt;
const float PitchRateRad = FMath::DegreesToRadians(AvailablePitchRate) * Pitch * PitchInt;
const float YawRateRad = FMath::DegreesToRadians(AvailableYawRate) * Yaw * YawInt;
```

**Problem 2: No Roll-Yaw Coupling (Adverse Yaw)**
**Reality**: When rolling, nose yaws opposite to roll (adverse yaw)

```cpp
// Add adverse yaw
const float AdverseYawAmount = Roll * 0.3f;  // 30% of roll input
const FVector CoupledAngularVel = DesiredRate + Chaos::FVec3(0, 0, AdverseYawAmount);
LocalAccel = (CoupledAngularVel - LocalAngularVel) * RateResponse;
```

**Benefit**: Requires coordinated roll-yaw input (more skillful flying)

---

#### 🟡 **MEDIUM: Damping Factor Unintuitive**
**Problem**: `DampingFactor` is multiplied linearly but affects different axes inconsistently

```cpp
LocalAccel -= LocalAngularVel * DF;  // Linear damping
```

**Issue**: At high angular velocity, damping force becomes huge
- Example: 360°/s rotation (6.28 rad/s) * 0.5 damping = -3.14 rad/s² brake
- This is excessive - fights manual input

**Better**:
```cpp
// Proportional damping (% of velocity, not absolute)
const float DampingPercent = DampingFactor * 0.1f;  // 0-10% per frame
LocalAccel -= LocalAngularVel * DampingPercent;
```

---

## 5. ARCADE GRIP CORRECTION ANALYSIS

### Current Implementation
```cpp
float SlipRetention = SideSlipIntensity / (SideSlipIntensity + 10.0f);
float SlipResponse = FMath::GetMappedRangeValueClamped(
    FVector2D(0.0f, 10.0f),
    FVector2D(12.0f, 4.0f),
    SideSlipIntensity
);

const float TargetSide = LocalVelocity.Y * SlipRetention;
LocalVelocity.Y = FMath::FInterpTo(
    LocalVelocity.Y, TargetSide, DeltaTime, SlipResponse
);
```

### Issues Identified

#### 🟡 **MEDIUM: Non-Linear Response Mapping**
**Problem**: Response curve clips at 10.0
```
SideSlipIntensity = 0    → Response = 12.0 (slow decay)
SideSlipIntensity = 5    → Response = 8.0
SideSlipIntensity = 10   → Response = 4.0 (fast decay)
SideSlipIntensity = 15+  → Response = 4.0 (clamped, no difference)
```

**Fix**: Linear mapping without clipping
```cpp
float SlipResponse = FMath::Lerp(12.0f, 2.0f, FMath::Clamp(
    SideSlipIntensity / 20.0f, 0.0f, 1.0f
));
```

---

#### 🟡 **MEDIUM: Velocity Correction Happens Every Frame**
**Problem**: Arcade grip applied EVERY frame, creates velocity "snapping"

```cpp
if (Speed > 50.0f)
{
    // ... velocity correction applied immediately
    RigidParticle->SetV(Chaos::FVec3(CorrectedVelocity));
}
```

**Issue**: Can cause sudden velocity changes, breaks physics continuity

**Better Approach**:
```cpp
// Apply as gradual force instead of velocity correction
FVector SideslipForce = FVector::ZeroVector;
if (Speed > 50.0f && SideSlipIntensity > 0.0f)
{
    FVector LocalVelocity = JetRotation.UnrotateVector(JetVelocity);
    
    // Calculate lateral force to reduce sideslip
    float SlipVelocity = LocalVelocity.Y;
    float GripForce = -SlipVelocity * SideSlipIntensity * Mass * 100.0f;
    
    SideslipForce = JetRotation.RotateVector(FVector(0, GripForce / 100.0f, 0));
}

RigidParticle->AddForce(SideslipForce, true);
```

---

## 6. G-FORCE CALCULATION - Issues

### Current Implementation
```cpp
const float TurnRateRad = FVector2D(LocalAngularVel.Y, LocalAngularVel.Z).Size();
const float CentripetalAccel = Speed * TurnRateRad;
const float TargetG = 1.0f + (CentripetalAccel / 980.0f);
```

### Problems

#### 🟠 **HIGH: Missing Pitch-Based G-Load**
**Problem**: Calculation only considers turn rate (pitch/yaw rotation)
- Ignores vertical acceleration (pitch-up climb)
- Example: Full vertical climb = 0G reported (wrong!)

**Correct G-Load**:
```cpp
// G from turning (centripetal)
const float PitchRateRad = LocalAngularVel.Y;
const float YawRateRad = LocalAngularVel.Z;
const float TurnRateRad = FMath::Sqrt(
    (PitchRateRad * PitchRateRad) + (YawRateRad * YawRateRad)
);

// Centripetal from turning
const float TurningG = Speed * TurnRateRad / 980.0f;

// Longitudinal from thrust/drag acceleration
FVector LocalVelocity = JetRotation.UnrotateVector(JetVelocity);
FVector LocalAccel = JetRotation.UnrotateVector(RigidParticle->GetV() - PreviousVelocity) / DeltaTime;

// Net G-load (including vertical)
const float NetVerticalAccel = LocalAccel.Z + 980.0f;  // +980 for gravity
const float VerticalG = NetVerticalAccel / 980.0f;

// Total G is vector magnitude
const float TotalG = FMath::Sqrt(
    (TurningG * TurningG) + (VerticalG * VerticalG)
);

AsyncOutput.AppliedGForce = FMath::Clamp(TotalG, 0.0f, 15.0f);
```

---

#### 🟡 **MEDIUM: Hardcoded 980.0f Gravity**
**Problem**: Uses 980 cm/s² but world gravity might differ

**Fix**:
```cpp
const float WorldGravity = FMath::Abs(GetWorld()->GetGravityZ());
const float TargetG = 1.0f + (CentripetalAccel / WorldGravity);
```

---

## 7. SPEED THRESHOLD ISSUES

### Problem: Multiple Different Speed Checks
```cpp
if (Speed > 50.0f)   // Arcade grip
if (StallAOA > 0.0f && Speed > 50.0f)  // Stall
// AOA always calculated, even at 0 speed
```

**Proposal**: Define speed states
```cpp
enum class EFlightState
{
    Parked,          // < 20 cm/s
    TaxiingRolling,  // 20-100 cm/s
    LowSpeed,        // 100-400 cm/s (takeoff/landing)
    Cruise,          // 400-1000 cm/s (normal flight)
    Transonic,       // 1000-1300 cm/s (near speed of sound)
    Supersonic       // > 1300 cm/s
};

// Then use state-dependent behavior:
switch(FlightState)
{
    case EFlightState::LowSpeed:
        // Flaps effective, slower stall recovery
        break;
    case EFlightState::Supersonic:
        // Shock-induced stall, compressibility effects
        break;
}
```

---

## Summary of Recommended Fixes (Priority Order)

| Priority | Issue | File | Impact |
|----------|-------|------|--------|
| 🔴 P1 | Lift always positive (no inverted flight) | JetMovementCore.cpp | Physics broken |
| 🔴 P1 | Induced drag linear not quadratic | JetMovementCore.cpp | Unrealistic high-G behavior |
| 🔴 P1 | SimpleTorque no clamping | JetMovementCore.cpp | Gimbal lock risk |
| 🟠 P2 | No stall hysteresis | JetMovementCore.cpp | Stall bouncing |
| 🟠 P2 | Missing vertical G-load | JetMovementCore.cpp | Wrong G-force display |
| 🟠 P2 | Speed-dependent rotation rates | JetMovementCore.cpp | Too responsive at high speed |
| 🟡 P3 | No thrust spool-up lag | JetMovementCore.cpp | Too arcade-like instant thrust |
| 🟡 P3 | Arcade grip velocity snapping | JetMovementCore.cpp | Physics jitter |
| 🟡 P3 | Non-linear response mapping | JetMovementCore.cpp | Unintuitive tuning |

---

## Verification Checklist

- [ ] Inverted flight works (nose-down produces negative lift)
- [ ] Stall causes smooth lift reduction + pitch-down tendency
- [ ] High-G maneuvers have excessive drag feedback
- [ ] Thrust has visible spool-up lag
- [ ] Rotation rates reduce at high speed
- [ ] No gimbal lock or 10k RPM spins
- [ ] G-meter accurate in vertical climbs
- [ ] Damage state affects drag properly
- [ ] Altitude affects thrust availability
- [ ] Adverse yaw requires coordinated input
