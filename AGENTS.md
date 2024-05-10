# AGENTS.md

## Purpose

This plugin is an Unreal Engine 5.4+ flight/aircraft plugin built around a custom Chaos async-flight simulation, animation integration, authorable data assets, and editor tooling.

Primary goals for future agents:

- Preserve editor stability and runtime safety.
- Prefer extending existing systems over adding parallel ones.
- Keep all edits inside this plugin directory unless the user explicitly approves otherwise.
- Treat this as a production Unreal plugin, not a prototype sandbox.
- Preserve Windows line endings in source and config files. Prefer `CRLF` to avoid Visual Studio inconsistent line-ending prompts.

## Plugin At A Glance

- Plugin descriptor: `JetFlight.uplugin`
- Runtime module: `JetFlight`
- Editor module: `JetFlightEditor`
- Uncooked/editor AnimGraph module: `JetFlightUncooked`
- Can contain content: yes
- Main dependency: `ChaosVehiclesPlugin`
- Preferred engine for build validation: Unreal Engine 5.5

## What The Plugin Provides

- A base aircraft pawn class: `AJetAircraftPawn`
- A custom Chaos wheeled movement-derived config component: `UJetAircraftConfigComponent`
- A custom async physics callback that applies aerodynamic forces and torques on the physics thread
- A primary data asset for flight tuning: `UJetFlightConfig`
- A primary data asset for skeletal animation bindings: `UJetAnimConfig`
- A runtime animation instance: `UJetAnimationInstance`
- A custom skeletal control anim node: `FAnimNode_JetController`
- Editor asset registration and factory support for animation config assets
- Demo aircraft/content packs under `Content/`

## High-Level Architecture

The plugin is centered on `AJetAircraftPawn`.

- The pawn owns the main skeletal mesh and the aircraft config/movement component.
- The pawn registers `FPhysicsJetAsync` against the Chaos solver in `PostInitializeComponents()`.
- The game thread sends `FJetPlayerInput` and `FJetDynamics` into the async callback.
- The physics thread computes `FFlightOutput` and sends it back to the pawn.
- The animation instance reads rates/state from the pawn.
- The custom anim node applies bone transforms from `UJetAnimConfig`.

This means most behavioral work starts in the pawn, then fans out into:

- `PhysicsThread.cpp` for flight physics
- `JetInput.cpp` for control input and RPCs
- `JetLibrary.cpp` for config swaps, helpers, debug UI, and wheel toggling
- `JetReplication.cpp` for replication helpers
- `JetAnimationInstance.cpp` for runtime animation reads and bone application

## Module Map

### `Source/JetFlight`

Runtime code. This is the main module and where nearly all feature work belongs.

Important public types:

- `Public/JetAircraftPawn.h`
  - Defines `AJetAircraftPawn`
  - Defines `UJetAircraftConfigComponent`
  - Declares `FPhysicsJetAsync`, `FJetAsyncInput`, `FJetAsyncOutput`
- `Public/JetFlightConfig.h`
  - Defines `FJetFlightConfiguration`
  - Defines `UJetFlightConfig`
  - Flight model presets and all aircraft tuning live here
- `Public/JetDataTypes.h`
  - Shared structs/enums for player input, dynamics, output, animation bindings, replication state
- `Public/JetAnimConfig.h`
  - Defines `UJetAnimConfig`
  - Animation surface/turbofan binding asset
- `Public/JetAnimationInstance.h`
  - Defines `UJetAnimationInstance`
  - Defines runtime anim node struct `FAnimNode_JetController`
- `Public/FlightWheel.h`
  - Custom wheel class used when flight wheels are enabled

Important private files:

- `Private/JetAircraftPawn.cpp`
  - Pawn constructor, component setup, solver registration, lifecycle, wheel swapping
- `Private/PhysicsThread.cpp`
  - Main custom flight simulation on the Chaos physics thread
- `Private/JetInput.cpp`
  - Input setters and server RPC forwarding
- `Private/JetLibrary.cpp`
  - Getters, debug drawing, flight config application, physics recreation, helpers
- `Private/JetReplication.cpp`
  - Replicated properties and state application helpers
- `Private/JetFlightConfig.cpp`
  - Default F-16-like curve setup and flight model preset application hook
- `Private/JetAnimationInstance.cpp`
  - Anim instance updates and custom anim node bone transform logic

Notes:

- `Private/JetAnimation.cpp` currently exists but is empty.
- `Private/JetFlight.cpp` is only the module bootstrap.

### `Source/JetFlightEditor`

Editor-only support for custom asset registration.

- `Public/JetFlightAssetTool.h`
  - Asset type actions
  - `UJetAnimConfigFactory`
- `Private/JetFlightAssetTool.cpp`
  - Factory creation for `UJetAnimConfig`
- `Private/JetFlightEditorModule.cpp`
  - Registers the asset type and custom icons

### `Source/JetFlightUncooked`

Editor/uncooked AnimGraph integration.

- `Public/AnimGraphNode_JetController.h`
  - Graph node wrapper for `FAnimNode_JetController`
- `Private/AnimGraphNode_JetController.cpp`
  - Node title, tooltip, color

The runtime anim node struct lives in `JetFlight`. The editor graph node wrapper lives here.

## Runtime Flow

Typical lifecycle:

1. `AJetAircraftPawn` constructor creates the mesh and movement/config component.
2. `PostInitializeComponents()` registers the Chaos sim callback and pushes the initial flight configuration.
3. `BeginPlay()` caches the animation instance and applies brake defaults.
4. `AsyncPhysicsTickActor()` sends current input/dynamic data and receives flight output.
5. `UJetAnimationInstance::NativeUpdateAnimation()` pulls animation rates from the pawn.
6. `FAnimNode_JetController::EvaluateSkeletalControl_AnyThread()` applies bone transforms from `UJetAnimConfig`.

## Authoring Model

The intended extension path is:

- Subclass `AJetAircraftPawn` in C++ or Blueprint
- Assign a skeletal mesh + physics asset
- Configure wheel setups on `UJetAircraftConfigComponent`
- Assign a `UJetFlightConfig` asset
- Optionally assign a `UJetAnimConfig` asset
- Use an AnimBP based on `UJetAnimationInstance`
- Use the custom Jet Controller anim node to drive bones

Important detail:

- The plugin does not define `SetupPlayerInputComponent()`.
- Input binding is expected to happen in the consuming pawn/Blueprint/project layer.
- The protected `SetThrottleInput`, `SetPitchInput`, `SetRollInput`, `SetYawInput`, `SetBrakeInput`, `SetFlapInput`, `SetAirBrakeInput`, `SetEngineToggleInput`, `SetGearRetractionInput`, and `SetAfterburnerInput` functions are the control entry points.

## Key Data Assets

### `UJetFlightConfig`

This is the main aircraft tuning asset.

- Stores one `FJetFlightConfiguration`
- Contains default F-16-style lift/thrust/authority curves in the constructor
- Applies presets through `FJetFlightConfiguration::ApplyFlightModelPreset()`

Use `AJetAircraftPawn::SetFlightConfiguration()` when changing configs at runtime. Do not just swap pointers manually.

### `UJetAnimConfig`

This drives animation bindings.

- Organizes control surfaces by behavior group
- Supports bone rotation, translation, and scale bindings
- Supports turbofan/propeller continuous spin bindings

This is a data-driven bone mapping system, not a sequence-driven animation system.

## Current Invariants You Should Not Break

- The plugin owns aircraft gravity, drag, and angular damping.
- The mesh is expected to simulate physics, with gravity disabled and damping set to zero.
- The movement component has Chaos aero/mechanical behavior intentionally disabled because custom flight physics replaces it.
- `FPhysicsJetAsync` is the authoritative flight simulation path for the server/authority path.
- Runtime config changes must flow through `SetFlightConfiguration()` so inertia and speed caps are pushed to the physics thread too.
- Wheel-class swaps use `EnableFlightWheels()` plus `RecreateJetPhysics()` to preserve momentum and refresh Chaos handles.
- The physics callback stores only plain structs across the thread boundary. Keep UObject access on the game/editor side.

## Important Threading Notes

- The game thread writes `FJetPlayerInput`, `FJetDynamics`, and config into the callback buffers.
- The physics thread computes forces and outputs `FFlightOutput`.
- Do not add direct UObject access inside `FPhysicsJetAsync::OnPreSimulate_Internal()`.
- Do not mutate config curve data live during simulation. The current implementation reads `FRuntimeFloatCurve` data from the copied config used by the physics callback, so runtime edits should go through a full config refresh path.

## Networking State

There is networking scaffolding, but it is not fully active end-to-end.

- Replicated properties exist in `JetReplication.cpp`
- Helper methods exist to snapshot/apply simulated state
- The replication branch in `AJetAircraftPawn::Tick()` is currently commented out

If a task is about multiplayer correctness, treat replication as partial/in-progress rather than finished.

## Content Layout

Main content folders:

- `Content/Blueprints`
  - Example pawn/wheel/support Blueprints
- `Content/Aircraft_Demo`
  - Demo assets, input assets, cockpit/gauge meshes/materials
- `Content/F15E_Demo`
  - F-15E showcase content and FX
- `Content/Sukhoi_30`
  - SU-30 content and animations
- `Content/NewFolder`
  - Appears to contain duplicate or staging content; inspect before deleting or reorganizing

Resources/icons:

- `Resources/JetAnimConfig16.svg`
- `Resources/JetAnimConfig64.svg`

## Safe Change Strategy

When modifying this plugin, prefer this order:

1. Identify which module owns the behavior.
2. Check whether the behavior already exists in the pawn/config/physics pipeline.
3. Extend the existing structs/assets first.
4. Only add new modules or systems if the current architecture clearly cannot support the feature.

For feature work:

- Flight tuning changes usually belong in `JetFlightConfig.h/.cpp`
- Physics behavior changes usually belong in `PhysicsThread.cpp`
- Runtime integration changes usually belong in `JetAircraftPawn.h/.cpp` or `JetLibrary.cpp`
- Input/control changes usually belong in `JetInput.cpp`
- Animation binding behavior usually belongs in `JetAnimationInstance.cpp` or `JetAnimConfig.h`
- Asset/editor integration belongs in `JetFlightEditor` or `JetFlightUncooked`

## Validation Notes

- Prefer build validation against UE 5.5 when available.
- Validate compile risk separately for `JetFlight`, `JetFlightEditor`, and `JetFlightUncooked` when touching shared headers.
- When changing physics-thread code, review for thread safety, unit conversions, and authority-only behavior.
- When changing animation code, review both runtime anim instance behavior and editor graph node exposure.
- When changing anything in `JetAircraftPawn.h`, assume broad rebuild impact because many systems include it.

## Known Project-Specific Nuances

- `AJetAircraftPawn` sets `UJetAnimationInstance` directly on the mesh in the constructor.
- `UJetAircraftConfigComponent` inherits from `UChaosWheeledVehicleMovementComponent`, but the plugin intentionally overrides most actual flight behavior with custom simulation.
- `IsJetFlying()` currently infers airborne state from Chaos wheel air-contact state.
- `DynamicData` is currently minimal; ground-contact state is especially important to the physics model.
- Debug UI is still present and useful for runtime inspection when `bEnableDebugMode` is enabled.

## If You Need A Fast Starting Point

Start with these files in this order:

1. `Source/JetFlight/Public/JetAircraftPawn.h`
2. `Source/JetFlight/Private/JetAircraftPawn.cpp`
3. `Source/JetFlight/Private/PhysicsThread.cpp`
4. `Source/JetFlight/Public/JetFlightConfig.h`
5. `Source/JetFlight/Private/JetAnimationInstance.cpp`
6. `Source/JetFlight/Private/JetLibrary.cpp`

That sequence gives the fastest accurate understanding of how the plugin actually works.
