# JetFlight Plugin - AI Development Guide

## Project Overview
**JetFlight** is an Unreal Engine plugin providing advanced jet/fighter aircraft flight physics simulation. It replaces traditional vehicle physics with aerodynamic-based movement using Chaos Physics callbacks. The plugin targets multiplayer-ready combat simulation with server authoritative physics.

### Key Architecture
- **Modular Plugin Structure**: Loads as `PreLoadingScreen` runtime module
- **Chaos Physics Integration**: Custom `FPhysicsJetAsync` callback for aerodynamic simulation (lift, drag, torque)
- **Server-Authoritative Design**: Physics simulates on server; clients receive replicated state at 400-500Hz
- **Blueprint-Extensible**: Core C++ logic with Blueprint binding points for animation, input, and configuration

---

## Critical Data Flows

### 1. Physics Simulation Pipeline
**Input Chain**: Player Input → Blueprints → `AJetMovementCore::SetPitchInput/Roll/Yaw/Throttle` → `FJetAsyncInput` struct → Chaos Physics Thread

**Output Chain**: Chaos Physics Solver (`FPhysicsJetAsync::OnPreSimulate_Internal`) → Aerodynamic calculations → `FJetAsyncOutput` → `AJetMovementCore::Tick` (receives via `ReceiveDataFromPhysicsThread`)

**Critical Files**:
- [JetMovementCore.h](Source/JetFlight/Public/JetMovementCore.h) - Main actor class + physics callback definition
- [JetMovementCore.cpp](Source/JetFlight/Private/JetMovementCore.cpp) - Async setup, velocity caching, wheel state management
- [JetInput.cpp](Source/JetFlight/Private/JetInput.cpp) - Input validation with curve-based throttle interpolation

### 2. Aerodynamic Physics Model
**Core Calculations in `FPhysicsJetAsync`**:
- **Angle of Attack (AOA)**: `CalculateAOA_Internal()` computes pitch relative to velocity
- **Lift Generation**: Uses configurable `FRichCurve` + stall detection (AOA > `StallAOA`)
- **Drag Coefficient**: Interpolates between `MinDragCoefficient` and `MaxDragCoefficient` based on flight state
- **Torque Control**: Two methods available (`SimpleTorque` vs `AdvancedTorque`) for pitch/roll/yaw rate limiting

**Key Data Structures**:
- [JetDataTypes.h](Source/JetFlight/Public/JetDataTypes.h) - Contains `FJetAnimData` (animation state), `EFlapMode`, `ERotInterpMethode`
- `FRotationDirectionsList` - Selective rotation axis control (affects Pitch/Roll/Yaw independently)

### 3. Replication & Multiplayer
**Replicated Properties** (from `GetLifetimeReplicatedProps`):
- `TargetThrottle`, `PitchInput`, `RollInput`, `YawInput`, `BrakeInput` - Control inputs
- `JetAnimData` - Animation state synchronized to all clients
- `bIsEngineOn`, `FlapMode`, `bAreWheelsRetracted` - State flags

**Network Frequency**: 400-500Hz update rate (see `AJetMovementCore::AJetMovementCore()` constructor)

---

## Project-Specific Conventions & Patterns

### Input Processing Pattern
```cpp
// All input functions follow this validation pattern:
1. Clamp input to [-1.0, 1.0] range
2. Apply optional rotation factor (curves) if AffectedRotations flag is enabled
3. Update internal state variable
4. Broadcast Blueprint event (e.g., OnPitchInputReceived)
```
**Location**: [JetInput.cpp](Source/JetFlight/Private/JetInput.cpp) - Use this as template for new input axes.

### Throttle Interpolation System
- **Optional Smoothing**: `bInterpolateThrottle` flag enables/disables curve-based acceleration
- **Acceleration Curve**: `AccelerationCurve` defines throttle gain when input > 0
- **Deceleration Curve**: `DecelerationCurve` defines throttle decay when input < 0 (or separate if `bUseOneThrottleCurve` is false)
- **Direct Transfer**: When interpolation disabled, `TargetThrottle` syncs directly to `Throttle`

### Wheel Retraction System
- **Dynamic Wheel Swapping**: `EnableFlightWheels()` swaps wheel classes between `UFlightWheel` (flight mode) and default wheels
- **Velocity Preservation**: Caches linear/angular velocities before `RecreatePhysicsState()` to prevent momentum loss
- **Physics Object Re-binding**: Must reassign `PhysicsJetAsync->PhysicsObject` after wheel swap to maintain callback integrity

---

## Integration Points & Dependencies

### Unreal Engine Dependencies
- **Core Modules**: `Core`, `CoreUObject`, `Engine`
- **Physics Modules**: `PhysicsCore`, `Chaos`, `ChaosCore`, `ChaosVehicles`
- **Why**: Chaos solver access via `FPhysScene::GetSolver()`, custom sim callback registration

### Key Classes to Know
- `AWheeledVehiclePawn` - Base class (inherited)
- `UChaosWheeledVehicleMovementComponent` - Wheel physics (stored in `ChaosWheeledVehicleComponent`)
- `UVehicleAnimationInstance` - Base for [JetAnimationInstance.h](Source/JetFlight/Public/JetAnimationInstance.h)
- `Chaos::TSimCallbackObject<>` - Base for `FPhysicsJetAsync` callback pattern

### Blueprint Integration Points
1. **Child Actor Implementation**: Blueprints inherit `AJetMovementCore`
2. **Animation Instance**: Must extend `UJetAnimationInstance` (validated in `BeginPlay()`)
3. **Input Binding**: Blueprint calls `SetThrottleInput()`, `SetPitchInput()` etc. (Server RPC)
4. **Configuration**: All aerodynamic parameters exposed via `UPROPERTY(EditAnywhere, BlueprintReadWrite)`

---

## Build & Development Setup

### Compilation Prerequisites
- Unreal Engine 5.x (Chaos Physics requirement)
- Generated code: Place all new UClasses/UStructs in `.generated.h` files
- Module Rules: Defined in [JetFlight.Build.cs](Source/JetFlight/JetFlight.Build.cs)

### Common Tasks
1. **Add New Input Axis**: Duplicate input function in [JetInput.cpp](Source/JetFlight/Private/JetInput.cpp) → add to `DOREPLIFETIME()` in header
2. **Modify Physics Callback**: Edit `FPhysicsJetAsync::OnPreSimulate_Internal()` → recompile → test in editor with gameplay
3. **Add Animation Parameter**: Add field to `FJetAnimData` struct → sync in [JetAnimationInstance.cpp](Source/JetFlight/Private/JetAnimationInstance.cpp) → update Blueprints

### Testing Considerations
- **Physics Simulation**: Only runs on server authority (see `Tick()` auth check)
- **Replication Test**: Use multiple clients + 1 server to verify input/state synchronization
- **Callback Lifecycle**: `PhysicsJetAsync` registered in `PostInitializeComponents()`, unregistered in `EndPlay()` - validate cleanup

---

## Critical Implementation Details

### Physics Callback Lifecycle
1. **Registration**: `Solver->CreateAndRegisterSimCallbackObject_External<FPhysicsJetAsync>()`
2. **Binding**: `PhysicsJetAsync->PhysicsObject = JetMesh->GetPhysicsObjectByName(NAME_None)`
3. **Callback**: `OnPreSimulate_Internal()` receives `FJetAsyncInput`, applies forces/torques
4. **Retrieval**: `Tick()` reads `FJetAsyncOutput` (AOA, lift, stall state, turn rate)
5. **Cleanup**: `EndPlay()` unregisters to prevent dangling pointers

### Stall System
- Triggered when `AOA > StallAOA` (typically 15-20°)
- Reduces lift dramatically; outputs `bIsStalling` flag for animation feedback
- Recovery requires reducing AOA back below threshold

### Input Authority Pattern
```cpp
// Server-only processing in Tick():
if (HasAuthority()) {
    SendDataToPhysicsThread();  // FJetAsyncInput population
    ReceiveDataFromPhysicsThread();  // FJetAsyncOutput consumption
}
// Replicated variables handled by engine automatically
```

---

## Known Limitations & Workarounds

- **Wheel Swap Complexity**: Velocity preservation during `RecreatePhysicsState()` is fragile - only call during non-critical flight phases
- **Animation Instance Validation**: Prints error if animation instance not derived from `UJetAnimationInstance` - ensure Blueprint setup matches
- **Stall Behavior**: Currently binary (stalling/not stalling) - smooth stall recovery curve not implemented
- **Drag Model**: Simple quadratic (no Reynolds number effects) - suitable for arcade gameplay

---

## Quick Reference: File Organization

| File | Purpose |
|------|---------|
| [JetMovementCore.h/cpp](Source/JetFlight/Public/JetMovementCore.h) | Main actor + physics callback definition |
| [JetInput.cpp](Source/JetFlight/Private/JetInput.cpp) | Input processing with curve interpolation |
| [JetDataTypes.h](Source/JetFlight/Public/JetDataTypes.h) | Configuration structs, enums (FlapMode, AnimData) |
| [JetAnimationInstance.h/cpp](Source/JetFlight/Public/JetAnimationInstance.h) | Animation state synchronization |
| [FlightWheel.h/cpp](Source/JetFlight/Public/FlightWheel.h) | Specialized wheel class for retraction |
| [JetLibrary.cpp](Source/JetFlight/Private/JetLibrary.cpp) | Utility functions (assumed) |
| [JetFlight.h/cpp](Source/JetFlight/Public/JetFlight.h) | Module startup/shutdown |
