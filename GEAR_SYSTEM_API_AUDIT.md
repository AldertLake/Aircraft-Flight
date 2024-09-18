# JetFlight Gear System API Audit (Active Defects & Technical Debt)

## Scope

This document tracks the active defects, architectural redundancies, network serialization inefficiencies, and API improvements in the JetFlight landing gear system.

All previously resolved issues (including multi-wheel axle topology, unused configuration fields, retracted wheel legacy code, dynamic data path, duplicate position offsets, suspension mode enums, brake vocabulary, steering nomenclature unification, shared diagnostic model, and rigid-body telemetry decoupling) have been verified and removed from this active defect register.

---

## Active & Partially Addressed Issues

### 1. Physics Telemetry Mixed with Replicated Animation State
- **Status**: Open / Unresolved
- **Subsystem**: Networking & Skeletal Animation
- **Problem**:
  `AircraftSystemsOutput.GearWheelsOutput` (`TArray<FGearWheelOutput>`) is marked `Replicated` on `UAircraftComponent`. Each wheel entry bundles visual animation state with heavy physical simulation telemetry:
  - Visual transforms: `RotationOffset`, `LocationOffset`, `WheelRPM`, `SuspensionCompression`.
  - Local simulation telemetry: `SpringForceN`, `AppliedBrakeTorqueNm`, `SlipAngleDegrees`, `SlipMagnitudePercent`, `SkidMagnitudeDegrees`, `bInContact`, `bIsSkidding`, `bAntiSkidActive`.
- **Impact**:
  Severe replication bandwidth bloat in multiplayer sessions. Remote simulated proxies only need wheel transforms and suspension compression to drive the Animation Blueprint; they never evaluate tire slip or spring loads.
- **Recommended Action**:
  Split `FGearWheelOutput` into two distinct structures:
  1. `FAircraftGearWheelAnimationState` (Replicated): strictly `LocationOffset`, `RotationOffset`, `SuspensionCompression`, and `WheelRPM`.
  2. `FAircraftGearWheelTelemetry` (Local / Non-Replicated): spring loads, tire forces, brake torque, slip angles, and skid states.

---

### 2. Internal Simulation & Solver Types Exposed in Public Header
- **Status**: Open / Unresolved
- **Subsystem**: Module Architecture & Compilation Encapsulation
- **Problem**:
  [`Public/AircraftGearSystem.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftGearSystem.h) currently declares internal physics-thread solver classes and transient simulation data structures:
  - `FGearWheelRuntimeState`
  - `FGearSuspensionState`
  - `FResolvedGearAntiRollPair`
  - `FAircraftGearSimulation`
  - `FGearFBWCommand`
  - Internal helper `ResolveGearBrakePressure`
- **Impact**:
  Leans internal physics solver dependencies into game-thread and gameplay code. Any internal change to `FAircraftGearSimulation` triggers a full rebuild of all gameplay files including `AircraftComponent.h` and animation classes.
- **Recommended Action**:
  - Keep `Public/AircraftGearSystem.h` strictly for public configuration (`FAircraftWheelSetup`, `FAircraftWheelConfig`, `FAircraftAntiRollPair`, `FGearControlSettings`) and public results (`FGearResultOutput`, `FWheelResultOutput`).
  - Move `FAircraftGearSimulation`, `FGearWheelRuntimeState`, `FGearSuspensionState`, and `FResolvedGearAntiRollPair` to `Private/AircraftGearSimulation.h`.
  - Relocate `ResolveGearBrakePressure` into `Private/AircraftGearMath.h`.

---

### 3. Telemetry & Rate Naming Integrity
- **Status**: Open / Unresolved
- **Subsystem**: Diagnostics & Animation Configuration
- **Problem**:
  - `FAircraftAnimRate`: despite its name suggesting velocities or angular rates (e.g. degrees/sec), members like `BrakeRate` and `WheelsRetractRate` are actually dimensionless normalized animation interpolation alphas ($[0 \dots 1]$).
  - In `FWheelResultOutput` and `FGearWheelOutput`:
    - `SkidMagnitude` is currently assigned directly from `SlipAngle` (`Output.SkidMagnitude = Wheel.SlipAngle`), duplicating telemetry.
    - `SlipMagnitude` is a dimensionless $[0 \dots 1]$ ratio rather than a physical magnitude.
- **Impact**:
  Causes confusion when authoring Animation Blueprints or reading diagnostic logs.
- **Recommended Action**:
  - Rename `FAircraftAnimRate` properties to clarify progression semantics (e.g., `BrakeAnimationAlpha`, `GearRetractionAlpha`).
  - Separate `SkidMagnitude` and `SlipAngle` to reflect distinct longitudinal vs. lateral scrub kinematics, or eliminate the redundant `SkidMagnitude` field.
  - Rename `SlipMagnitude` to `LongitudinalSlipPercent` or `SlipRatio`.

---

### 4. Continuous Input RPC Consolidation
- **Status**: Open / Unresolved
- **Subsystem**: Networking & Client-Server Replication
- **Problem**:
  Ground and flight controls use fine-grained, individual Server RPCs:
  - `Server_SetSteeringInput(float Steering)`
  - `Server_SetWheelBrakeInput(float Brake, EGearBrakeSide Side)`
  - `Server_SetDifferentialWheelBrakeInputs(float LeftBrake, float RightBrake)`
  - `Server_SetPitchInput`, `Server_SetRollInput`, `Server_SetYawInput`, `Server_SetThrottleInput`
- **Impact**:
  High network packet overhead when pilots articulate controls smoothly (especially with flight sticks, pedals, and steering tillers). Dropped unreliable packets during packet loss can result in stale control inputs on the server.
- **Recommended Action**:
  - Pack continuous pilot controls into a single tick-rate `FFlightControlSnapshot` replicated via a single consolidated RPC or client-authoritative movement record.
  - Retain discrete reliable RPCs strictly for state toggles (`Server_SetParkingBrakeInput`, `Server_SetEngineToggleInput`, `Server_SetGearRetractionInput`).

---

### 5. Public Gameplay Access Façade & Per-Wheel Accessors
- **Status**: Partially Addressed
- **Subsystem**: Public Gameplay API
- **Current Progress**:
  Domain-level getters have been standardized on `UAircraftComponent`:
  - `GetFlightAeroOutput()` for aerodynamic telemetry
  - `GetRawFlightControlInput()` for raw pilot intent
  - `GetFlightControlOutput()` for applied control surface state
  - `GetPhysicsOutput()` for authoritative Chaos solver particle state
  - `GetGearOutput()` for raw physics gear simulation output
  - `GetGearWheelsOutput()` for prepared wheel animation results
- **Remaining Debt**:
  - `GetGearWheelsOutput()` returns a `const TArray<FGearWheelOutput>&`, forcing Blueprint and C++ callers to manage array indexing, bounds checking, and internal array references.
  - `AircraftSystemsOutput` remains a public replicated property on `UAircraftComponent`, allowing callers to bypass domain accessors.
- **Recommended Action**:
  - Add safe, indexed convenience accessors:
    - `GetGearWheelCount() const`
    - `GetGearWheelState(int32 WheelIndex, FGearWheelOutput& OutState) const`
  - Restrict raw property visibility or encapsulate `AircraftSystemsOutput` behind accessors.

---

## Active Task Priority & Roadmap

| Priority | Issue | Complexity | Primary Benefit |
| :--- | :--- | :--- | :--- |
| **High** | **1. Separate Replicated Animation State from Local Physics Telemetry** | Medium | Drastically reduces network replication bandwidth in multiplayer |
| **High** | **2. Move Internal Simulation Types to Private Header** | Medium | Decouples Chaos internals, prevents downstream header re-compiles |
| **Medium** | **3. Telemetry & Rate Naming Integrity** | Low | Eliminates duplicate fields (`SkidMagnitude`) and clarifies animation units |
| **Medium** | **4. Continuous Input RPC Consolidation** | Medium | Eliminates RPC packet spam and avoids stuck control states on packet loss |
| **Low** | **5. Safe Indexed Wheel Accessors & Component Encapsulation** | Low | Prevents array out-of-bounds in Blueprints and cleans component façade |
