# AGENTS.md

# Orchestration Rules

- **Trigger Condition:**
  - Activate this multi-agent delegation workflow for **heavy, multi-file, or architectural features**.
  - For quick, trivial, or single-file tweaks (e.g., adding a simple property, fixing a typo, or minor parameter adjustments), handle them directly without the overhead of spawning subagents.
- **Role Separation & Authority:**
  - **Lead Engineer & Decision Maker (Parent Agent):** Act as the lead engineer, architect, and primary decision maker. Orchestrate the workflow, plan solutions, review all code changes, and verify results. Do NOT touch code while the coder is actively working. The Lead Engineer may only touch code directly once the coder is completely done and not busy (e.g., for final minor polish, verification fixes, or small syntax corrections).
  - **Researcher Subagent (`research`, Model: `flash` / Gemini 3.8 Flash):** Assign exactly one dedicated researcher for codebase searches, dependency lookups, symbol exploration, and documentation. Strictly read-only; the researcher must NEVER write code, create files, or apply edits.
  - **Coder Subagent (`coder`, Model: `pro` / Gemini 3.1 Pro):** Assign exactly one dedicated coder to write code, implement features, apply diffs, and perform refactoring.
- **Strict Anti-Conflict Guidelines:**
  - Never spawn multiple conflicting or overlapping subagents (e.g., never launch multiple coders concurrently or let agents modify the same files).
  - Enforce strict single-responsibility boundaries: only the coder writes code while delegated, only the researcher gathers information, and the engineer makes decisions.
- **Review & Iteration Loop:**
  - The Lead Engineer must review the coder's code, diffs, and test outputs.
  - For substantial fixes or rework, ask the coder subagent for modifications rather than spawning another agent.
  - Minor polish or single-line fixes during build verification may be handled directly by the Lead Engineer once the coder is done and idle.
- **Task Completion & Progress Tracking:**
  - Review diffs, verify outputs, and run tests before finishing any task.
  - If tasked with a large feature and work is not 100% complete, explicitly inform the user and write a progress markdown file detailing remaining tasks. Never mark an incomplete task as complete.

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
- Runtime module: `AircraftFlightRuntime`
- Editor module: `AircraftFlightEditor`
- Uncooked/editor AnimGraph module: `AircraftFlightUncooked`
- Can contain content: yes
- Main dependency: `ChaosVehiclesPlugin`
- Preferred engine for build validation: Unreal Engine 5.5

## What The Plugin Provides

- A custom Chaos aircraft movement component: `UAircraftComponent`
- A custom async physics callback that applies aerodynamic forces and torques on the physics thread: `FPhysicsJetAsync`
- A primary data asset for flight tuning: `UFixedWingFlightConfig`
- A primary data asset for skeletal animation bindings: `UJetAnimConfig` (via `AnimationConfiguration.h`)
- A runtime animation instance: `UAircraftAnimationInstance`
- A custom skeletal control anim node for aircraft: `FAnimNode_JetController`
- Editor asset registration and factory support for animation config assets
- Demo aircraft/content packs under `Content/`

## High-Level Architecture

The plugin is strictly component-based, centered around `UAircraftComponent`. 
*(Note: The old `AJetAircraftPawn` is deprecated; do not use it.)*

- The component (`UAircraftComponent`) manages the active Skeletal Mesh, handles player input, and oversees network replication.
- The component registers `FPhysicsJetAsync` against the Chaos solver during initialization (`OnCreatePhysicsState`).
- The game thread sends `FJetPlayerInput` (throttle, pitch, roll, yaw, flaps) and `FJetDynamics` into the async callback via `FJetAsyncInput`.
- The physics thread computes aerodynamics, thrust, and limits, sending `FFlightOutput` back to the game thread via `FJetAsyncOutput`.
- The animation instance (`UAircraftAnimationInstance`) reads flight dynamics and outputs from the component.
- The custom anim node applies bone transforms from the animation configuration (`UJetAnimConfig` or `FJetSurfaceConfig`/`FJetTurbofanConfig`).

## Module Map

### `Source/AircraftFlightRuntime`

Runtime code. This is the main module and where nearly all feature work belongs.

Important public types:

- `Public/AircraftComponent.h`
  - Defines `UAircraftComponent` (the core orchestrator).
  - Defines `FPhysicsJetAsync`, `FJetAsyncInput`, `FJetAsyncOutput` for the Chaos Physics Thread callback.
- `Public/FlightConfiguration.h`
  - Defines `UFixedWingFlightConfig`.
  - Defines flight models, curve setup, thrust, and authority.
- `Public/AircraftDataTypes.h`
  - Defines `FJetPlayerInput`, `FJetDynamics`, `FFlightOutput`, and `FAircraftPhysicsProperties`.
  - Defines animation settings such as `FJetAnimRates`, `FJetTurbofanConfig`, and `FJetSurfaceConfig`.
- `Public/AnimationConfiguration.h`
  - Defines `UJetAnimConfig` (animation surface/turbofan binding asset).
- `Public/AircraftAnimationInstance.h`
  - Defines `UAircraftAnimationInstance`.
- `Public/RetractedWheel.h`
  - Custom wheel class used when flight wheels are enabled.

Important private files:

- `Private/AircraftComponent.cpp`
  - Component constructor, solver registration, lifecycle, state syncing, and player input RPCs.
- `Private/PhysicsThread.cpp`
  - Main custom flight simulation on the Chaos physics thread (`FPhysicsJetAsync::OnPreSimulate_Internal`).
- `Private/AircraftInput.cpp`
  - Input helpers and logic.
- `Private/FlightConfiguration.cpp`
  - Flight model preset definitions and curve setups.
- `Private/AircraftAnimationInstance.cpp`
  - Anim instance proxy updates and variables pushing.

### `Source/AircraftFlightEditor`

Editor-only support for custom asset registration.

- Used for factory creation and UI integration for the custom data assets like `UJetAnimConfig` and `UFixedWingFlightConfig`.

### `Source/AircraftFlightUncooked`

Editor/uncooked AnimGraph integration.

- `AnimGraphNode_JetController`
  - Graph node wrapper for the runtime skeletal control node.

## Runtime Flow

Typical lifecycle:

1. `UAircraftComponent` is attached to a pawn containing a physics-simulating Skeletal Mesh (Gravity disabled, Linear/Angular damping zeroed).
2. `OnCreatePhysicsState()` registers the Chaos sim callback (`FPhysicsJetAsync`) and pushes the initial `UFixedWingFlightConfig` data.
3. The player provides input which calls the `SetThrottleInput`, `SetPitchInput`, etc. functions on `UAircraftComponent`.
4. `AsyncPhysicsTickComponent()` packages the inputs (`FJetPlayerInput` & `FJetDynamics`) and sends them to the physics thread.
5. `FPhysicsJetAsync::OnPreSimulate_Internal()` calculates G-forces, slip, lift, drag, and thrust, applying impulses directly to the Chaos Particle.
6. The physics thread outputs `FFlightOutput` back to the game thread.
7. `UAircraftAnimationInstance` interpolates the flight output to generate visual bone rotations/translations (like flaps, elevators, engine fans).

## Authoring Model

The intended extension path is:

- Attach a `UAircraftComponent` to any Actor or Pawn.
- Configure `FAircraftPhysicsProperties` directly on the component (Mass, COM override, Inertia).
- Assign a `UFixedWingFlightConfig` asset for aerodynamic performance.
- Optionally assign a `UJetAnimConfig` asset and check `bSendAnimationRatesToInstance`.
- Use an AnimBP based on `UAircraftAnimationInstance`.
- Use the custom Jet Controller anim node to drive bones.

Important detail:

- The component exposes inputs via `SetThrottleInput`, `SetPitchInput`, `SetRollInput`, `SetYawInput`, `SetBrakeInput`, etc.
- Input binding happens outside the plugin, typically in the project's custom Pawn or PlayerController.

## Current Invariants You Should Not Break

- The plugin completely owns aircraft gravity, drag, and angular damping.
- The Skeletal Mesh must simulate physics.
- `FPhysicsJetAsync` is the authoritative flight simulation path.
- Physics thread logic (in `PhysicsThread.cpp`) must ONLY access plain structs (`FJetAsyncInput`, `FJetAsyncOutput`). Never pass `UObject` pointers to the physics thread.

## Networking State

There is networking scaffolding via RPCs (e.g., `Server_SetThrottleInput`) inside `AircraftComponent.cpp`. Input is fully replicated.
Treat state prediction/correction as in-progress unless specified otherwise.

## Content Layout

Main content folders:
- `Content/Blueprints` (Example pawn/support Blueprints)
- `Content/Aircraft_Demo` (Demo assets, cockpits)
- `Content/F15E_Demo`
- `Content/Sukhoi_30`

## Safe Change Strategy

When modifying this plugin, prefer this order:

1. Identify which module owns the behavior.
2. Check whether the behavior already exists in the Component pipeline or the Physics Thread callback.
3. Extend the existing structs (`AircraftDataTypes.h`) first.
4. Only add new modules or systems if the current architecture clearly cannot support the feature.

For feature work:
- Flight tuning changes usually belong in `FlightConfiguration.h/.cpp`
- Physics behavior changes usually belong in `PhysicsThread.cpp`
- Runtime integration and inputs belong in `AircraftComponent.h/.cpp`
- Animation binding behavior belongs in `AircraftAnimationInstance.cpp` or `AircraftDataTypes.h`
- Asset/editor integration belongs in `AircraftFlightEditor` or `AircraftFlightUncooked`

## Validation Notes

- Prefer build validation against UE 5.5 when available.
- When changing physics-thread code, review for thread safety and authority-only behavior.
- When changing anything in `AircraftDataTypes.h`, assume broad rebuild impact because many systems include it.
