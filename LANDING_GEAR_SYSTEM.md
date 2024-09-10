# JetFlight — Landing Gear System Documentation

## Overview

The **JetFlight Landing Gear System** is a high-performance, physics-thread-authoritative landing gear simulation designed specifically for fixed-wing aircraft in Unreal Engine 5.4+. It provides realistic oleo-pneumatic suspension, tire friction, nosewheel steering, differential braking, and anti-roll stabilization without the overhead or architectural conflicts of automotive vehicle plugins.

---

## 1. Why We Replaced Epic's `ChaosVehiclesPlugin`

Previously, landing gear simulation relied on Epic's `ChaosVehiclesPlugin`. While that plugin provided functional suspension traces and wheel animation setups, it created fundamental conflicts with an authoritative flight model:

1. **Automotive Bloat & Performance Penalty:**
   - `ChaosVehiclesPlugin` is architected for cars and trucks. It simulates internal combustion engines, torque curves, transmissions, clutch slip, differentials, and handbrake drift mechanics—none of which apply to aircraft.
   - Aircraft paid CPU and memory overhead every frame for systems that were completely irrelevant to taxiing, takeoff, and touchdown.

2. **Destructive Gear Retraction:**
   - Chaos Vehicles expects a static set of wheels initialized at spawn.
   - Retracting gear previously required swapping active wheels for dummy/empty wheel classes (`URetractedWheel`) and tearing down/rebuilding the physics state at runtime. This was destructive to the continuous Chaos solver state and disrupted flight simulation stability.

3. **Physics Authority Clashes:**
   - JetFlight completely owns aircraft gravity, linear drag, and angular damping, applying forces directly to the rigid particle handle on the Chaos physics thread (`FPhysicsJetAsync`).
   - The vehicle movement component fought against this custom physics authority, leading to conflicting forces, oscillation, and integration complexity.

**The Solution:**
Extract the core physical principles of Chaos wheels (suspension spring-dampers, tire friction, steering geometry, anti-roll coupling) and rebuild them as a lean, self-contained system isolated inside `AircraftGearSystem.h` and `AircraftGearSystem.cpp`.

---

## 2. Architecture & Thread Integration

The landing gear system operates across three distinct execution layers: the **Game Thread**, the **Chaos Physics Thread**, and the **Animation Pipeline**.

```
 ┌─────────────────────────────────────────────────────────────┐
 │                    GAME THREAD                              │
 │  UAircraftComponent::TickComponent                          │
 │  - Perform ground traces (Raycast / Spherecast)             │
 │  - Gather player inputs (Brake, Tiller, Gear Retract)       │
 │  - Cache in CachedWheelTraces                               │
 └──────────────────────────────┬──────────────────────────────┘
                                │ FJetAsyncInput (buffered)
                                ▼
 ┌─────────────────────────────────────────────────────────────┐
 │                 CHAOS PHYSICS THREAD                        │
 │  FPhysicsJetAsync::OnPreSimulate_Internal                   │
 │  - Execute FAircraftGearSimulation::Simulate()              │
 │  - Compute suspension forces & bump-stop resistance         │
 │  - Compute tire lateral/longitudinal friction & braking     │
 │  - Compute nosewheel steering & anti-roll bar moments       │
 │  - Apply forces directly: Particle->AddForce / AddTorque    │
 └──────────────────────────────┬──────────────────────────────┘
                                │ FJetAsyncOutput (buffered)
                                ▼
 ┌─────────────────────────────────────────────────────────────┐
 │                 ANIMATION PIPELINE                          │
 │  UAircraftAnimationInstance + FAnimNode_GearController      │
 │  - Read FGearWheelOutput (Spin, Steer Yaw, Strut Offset)    │
 │  - Smoothly evaluate bone transforms in local/component     │
 │    space (suspension stroke, tire roll, steering angle)     │
 └─────────────────────────────────────────────────────────────┘
```

### Game Thread (`UAircraftComponent`)
- **Collision Traces:** Performs raycasts or sphere sweeps along each wheel's suspension axis using `World->LineTraceSingleByChannel()` or `SweepSingleByChannel()`.
- **Thread Safety:** Unreal Engine strictly requires collision queries to execute on the game thread. Results are stored in `CachedWheelTraces`.
- **Data Packaging:** Inside `SendDataToPhysicsThread()`, the cached trace results, wheel configuration arrays, and player inputs (`bGearRetractionInput`, `BrakeInput`, `TillerInput`) are copied into `FJetAsyncInput`.
- **Zero Overhead When Disabled:** If `bEnableGearSystem` is false, no traces or gear computations run.

### Physics Thread (`FPhysicsJetAsync` / `FAircraftGearSimulation`)
- Executes inside `FPhysicsJetAsync::OnPreSimulate_Internal()`.
- **Suspension:** Evaluates spring equilibrium forces ($F_{\text{resting}} = M_{\text{sprung}} \times g$), dynamic spring stiffness, damping, and progressive bump-stop hardstops.
- **Friction & Braking:** Calculates longitudinal slip ratio and lateral slip angle. Applies braking torques and side-slip cornering forces with PhysMaterial friction scaling.
- **Steering:** Dynamically attenuates nosewheel steering authority as forward speed increases (preventing high-speed rollover).
- **Anti-Roll Bar:** Pairs wheels on the same axle (`EGearAxleType::NoseGear` or `MainGear`) and balances cross-axle forces using `RollbarScaling`.
- **Direct Particle Force Application:** Translates wheel forces and torque moment arms directly to the aircraft's `Chaos::FPBDRigidParticleHandle`.

### Animation Pipeline (`UAircraftAnimationInstance` & `FAnimNode_GearController`)
- Custom AnimGraph node `FAnimNode_GearController` (derived from `FAnimNode_SkeletalControlBase`).
- Automatically locates bones specified in `FAircraftWheelSetup::BoneName`.
- Applies:
  - **Pitch rotation:** Integrated wheel spin ($\omega \cdot \Delta t$).
  - **Yaw rotation:** Steer angle.
  - **Translation along suspension axis:** Low-pass smoothed strut stroke (`SmoothedSuspensionOffset`).
- If no AnimBP is assigned, the wheels remain cleanly static at their rest positions without popping or detaching.

---

## 3. Major Bugs & Technical Challenges Resolved

During development and validation, several critical bugs were encountered and resolved:

### Bug 1: `IsInGameThreadContext()` Ensure Crash on Spawn
- **Symptom:** Immediate crash/ensure failure inside `Chaos::EnsureIsInGameThreadContext()` right after `BeginPlay`.
- **Root Cause:** Ground collision traces (`World->LineTraceSingleByChannel`) were initially called from `SendDataToPhysicsThread()`, which runs inside `AsyncPhysicsTickComponent` on worker/physics solver threads. Unreal Engine forbids scene traces outside the game thread.
- **Fix:** Relocated trace execution to `UAircraftComponent::TickComponent()` on the game thread. The results are cached in `CachedWheelTraces` and thread-safely passed into the physics async input buffer.

### Bug 2: Instant Sky Launch Bug (~41G Spring Force Explosion)
- **Symptom:** Upon ground contact (or spawn), the aircraft launched hundreds of meters into the sky. Setting suspension travel to 0 stopped the launch but caused the wheels to sink.
- **Root Cause:** 
  1. Suspension pre-compression was calculated from full suspension droop rather than the aircraft's resting stance.
  2. Spring rate formulas were generating excessive, non-physical stiffness ($>40\text{G}$ equivalent upward force).
- **Fix:**
  - Implemented the static equilibrium model from Chaos: resting force is calibrated directly to gravity balance:
    $$F_{\text{resting}} = M_{\text{sprung}} \times g$$
  - Evaluated suspension offset relative to the resting ground plane ($Offset = 0$ at rest).
  - Added auto-tuning for spring stiffness ($k_{\text{auto}} = F_{\text{resting}} / \text{SuspensionMaxDrop}$), ensuring smooth force delivery from zero force at full droop to double resting load under hard bumps.

### Bug 3: Chassis Sinking, Air Gaps & Wheel Bone Detachment
- **Symptom:** The aircraft chassis sank until the collision hulls hit the ground, or floated above the ground with an empty gap, and wheel bones detached from the fuselage when moving.
- **Root Cause:**
  1. Ground hit offsets were being projected in world coordinates instead of the local chassis coordinate system, causing severe geometric errors when the aircraft pitched or rolled.
  2. Torque moment arms were calculated from the root bone origin instead of the aircraft's true Center of Mass (`CoMWorld`), producing massive artificial pitch-up and roll torques upon wheel contact.
- **Fix:**
  - Standardized hit offset calculations in the chassis local reference frame:
    $$\text{Offset} = \text{LocalHitPoint.Z} - \text{LocalRestPos.Z} + \text{WheelRadius}$$
  - Recomputed all torque moment arms and surface velocities relative to `CoMWorld`.
  - Added progressive bump-stop damping to prevent bottoming out under heavy landing impacts.

### Bug 4: `RigidParticle is null` Error & Slow-Motion Drift
- **Symptom:** Output log reported:
  `Error: FPhysicsJetAsync::OnPostInitialize_Internal: RigidParticle is null.`
  The aircraft drifted downwards in slow motion without responding to physics.
- **Root Cause:** In `UAircraftComponent::OnCreatePhysicsState()`, the component requested the physics object using `TargetMesh->GetPhysicsObjectByName(NAME_None)`. On skeletal meshes with multiple bodies, `NAME_None` defaulted to body index `0`. Because wheel bones had been configured as kinematic bodies, body `0` was a kinematic wheel body rather than the dynamic fuselage root, returning `nullptr` for `GetRigidParticle()`. The physics callback aborted, leaving the aircraft to drift under default engine ether drag.
- **Fix:** Updated `OnCreatePhysicsState()` to explicitly query the root body's bone name via `RootBI->GetBodySetup()->BoneName`. Added resilient fallback logic ensuring the solver always binds to the dynamic root body particle.

### Bug 5: Null Pointer Dereference Crash (`EXCEPTION_ACCESS_VIOLATION`)
- **Symptom:** Crash on the physics solver thread:
  `EXCEPTION_ACCESS_VIOLATION reading address 0x0000000b0000002a in FPhysicsJetAsync::EnsureInitialized_Internal()`
- **Root Cause:** A raw pointer `FSingleParticlePhysicsProxy*` (`PhysicsActorHandle`) was obtained on the game thread and passed directly to the physics thread. Dereferencing this pointer on the solver thread (`PhysicsActorHandle->GetHandle_LowLevel()`) violated Chaos thread boundaries while the solver was actively stepping.
- **Fix:** Completely eliminated the raw proxy pointer. Replaced it with Chaos's official, thread-safe access API:
  ```cpp
  RigidParticle = Chaos::FPhysicsObjectInternalInterface::GetWrite().GetRigidParticle(PhysicsObject);
  ```
  Added validation checks so that if the handle is temporarily unavailable during registration, the system gracefully retries on the next substep without crashing.

---

## 4. Key Data Structures

All data structures are defined in [`AircraftGearSystem.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftGearSystem.h):

- **`FAircraftWheelConfig`**: Plain USTRUCT containing wheel properties:
  - Dimensions: `WheelRadius`, `WheelWidth`, `WheelMass`, `Offset`
  - Axle Type: `EGearAxleType AxleType` (`Undefined`, `NoseGear`, `MainGear`)
  - Friction: `CorneringStiffness`, `FrictionForceMultiplier`, `SideSlipModifier`, `LateralSlipGraph`
  - Steering: `MaxSteerAngle`, `bAffectedBySteering`, `SteeringSpeedCurve`, `SteeringRate`
  - Braking: `MaxBrakeTorque`, `bAffectedByBrake`, `bABSEnabled`
  - Suspension: `SuspensionMaxRaise`, `SuspensionMaxDrop`, `SpringRate`, `SuspensionDampingRatio`, `RollbarScaling`, `SweepShape`
- **`FAircraftWheelSetup`**: Connects a `FAircraftWheelConfig` to a specific skeletal mesh bone (`BoneName`) with an optional positional offset.
- **`FGearAxle`**: Internal grouping structure used to link left and right wheels on the same axle for anti-roll calculations.
- **`FGearWheelOutput`**: Physics thread output data (spin rotation angle, steering angle, suspension offset, contact and skid states).
- **`FAircraftAnimRate::WheelsSuspensionRates`**: Replicated array of normalized floats ($0.0 = \text{hanging in air / droop}, 1.0 = \text{fully compressed / bump}$), indexed 1:1 with `GearWheelSetups`. Accessible in Blueprint via `GetWheelSuspensionRate(WheelIndex)` or `GetAnimationRates()`.

---

## 5. Summary of Files

| File | Purpose |
|------|---------|
| [`Source/AircraftFlightRuntime/Public/AircraftGearSystem.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftGearSystem.h) | Primary declarations for wheel configs, setups, outputs, and `FAircraftGearSimulation`. |
| [`Source/AircraftFlightRuntime/Private/AircraftGearSystem.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftGearSystem.cpp) | Full implementation of suspension, tire friction, steering attenuation, anti-roll, and mesh fixup. |
| [`Source/AircraftFlightRuntime/Public/AircraftComponent.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftComponent.h) | `UAircraftComponent` gear properties (`bEnableGearSystem`, `GearWheelSetups`), async buffers, and public getters. |
| [`Source/AircraftFlightRuntime/Private/AircraftComponent.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftComponent.cpp) | Game-thread ground traces (`PerformWheelTraces`), async data marshaling, and root body resolution. |
| [`Source/AircraftFlightRuntime/Private/PhysicsThread.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/PhysicsThread.cpp) | Physics-thread hooks calling `GearSimulation.Simulate()` and applying resulting forces to `RigidParticle`. |
| [`Source/AircraftFlightRuntime/Public/AircraftAnimationInstance.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftAnimationInstance.h) | Animation proxy data structures and `FAnimNode_GearController` declaration. |
| [`Source/AircraftFlightRuntime/Private/AircraftAnimationInstance.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftAnimationInstance.cpp) | Anim instance proxy updates for wheel spin, steering yaw, and suspension translation offsets. |
| [`Source/AircraftFlightUncooked/Private/AircraftAnimationController.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightUncooked/Private/AircraftAnimationController.cpp) | Uncooked AnimGraph node implementation for editor evaluation and previewing. |
