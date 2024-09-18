# AircraftFlight Study-Level Flight Simulation Implementation Plan

**Target:** Unreal Engine 5.8, Windows x64, `AircraftFlightRuntime` and its existing editor/animation integration modules.  
**Prepared:** 2026-09-18, against the current working tree, including its existing uncommitted changes.  
**Deliverable status:** Design and execution roadmap only. No implementation, build, automation run, asset generation, or aircraft validation has been performed by this planning task.

## 1. Outcome, scope, and execution contract

Transform the existing aircraft plugin into one data-driven fixed-wing simulation with selectable domain fidelity. Preserve `UAircraftComponent` as the integration point, `AAircraftPawn` as its optional wrapper, and `FAircraftPhysicsAsync::OnPreSimulate_Internal()` as the sole authoritative flight callback. Aircraft geometry, engines, controls, fuel systems, and fidelity choices belong in assets; neither aircraft names nor engine counts may select hardcoded physics behavior.

The completed default is an F-16C Block 50 reference configuration with one **GE F110-GE-129**, functional afterburner, physical control surfaces, and a tuned protected flight-control law. GE is the explicitly permitted alternative in the request and avoids mixing the Block 50 baseline with a different engine installation. A Pratt & Whitney configuration can use the same engine asset class without a new code path.

“Study-level” is an acceptance target requiring validated data and handling behavior, not a label earned by adding equations. The six research dossiers supply the design topics; their example values and pseudocode are not automatically validated aircraft data or UE 5.8 APIs. Every estimated parameter must have provenance and an uncertainty flag. The initial reference asset must be usable immediately, while documentation distinguishes calibrated approximation from independently validated performance.

### 1.1 Non-negotiable boundaries

- Implement only inside this plugin. Read installed engine headers and `ChaosVehiclesPlugin/` as references; do not modify them. Do not edit `ProjectX.uproject`, project settings, or the project build script without expanded scope.
- Keep the skeletal mesh simulating physics. Preserve custom gravity ownership, zero native linear/angular ether drag, and the existing body lifecycle protections.
- All configuration reaching the physics thread must be value-owned, bounded, and free of `UObject`, asset, component, world, rich-curve, string, and game-thread storage references. Native Chaos handles are permitted only in the callback's solver-owned integration layer, never as asset configuration.
- Mutable engine, stall, turbulence, fuel, and controller states belong to the physics callback. The game thread submits commands and consumes results; it does not separately integrate those states.
- Extend the existing systems. Extract and replace their implementation rather than keeping a second flight engine or deprecated runtime pathways.
- Preserve the authoritative public getter names and gear command terminology from `AGENTS.md`. Do not resurrect retired types or helpers. Existing function redirects may remain; do not use redirects as a substitute for updating plugin consumers.
- Update `FLIGHT_SYSTEM.md` at **every stage** that changes flight behavior, schema, diagnostics, or tests. Update `LANDING_GEAR_SYSTEM.md` in stages that touch queries, gear buffers, mass coupling, ground control, or gear diagnostics. Stage 7 is a final reconciliation, not the first documentation update.
- Preserve Windows CRLF line endings. Do not stage, revert, or overwrite unrelated work.

This document constitutes the proposed architectural discussion. A later instruction to implement it authorizes the described flight-system work; this planning request alone does not authorize source changes. Revisit only materially new architecture or scope discovered during execution, rather than repeatedly asking to approve already accepted work.

### 1.2 Required aircraft coverage

| Configuration fixture | Required distinction, supplied entirely as data |
| --- | --- |
| F-16C Block 50 | One afterburning turbofan; relaxed stability; flaperon/stabilator mixing; no default thrust vectoring |
| F-15-class twin fighter | Two independent afterburning engines, lateral mount offsets, engine failures, twin-fin geometry/mixing |
| B777-class transport | Two under-wing high-bypass turbofans, pitch-thrust coupling, C*U option, reverse availability and ground interlocks |
| Quad transport | Four independently addressed engines, shared and split channels, independent fuel feeds |
| Cessna 172S-class | Piston engine, MAP and mixture, fixed-pitch propeller, direct reversible control system; no CSU artificially imposed |
| MQ-9-class | Turboprop pusher, configurable shaft coupling, propeller governor, canted-tail control allocation |

Engine and surface capacity limits are documented implementation bounds, not aircraft assumptions. Eight engines, sixteen tanks, twenty-four actuators, twelve aerodynamic stations, and sixteen gear wheels cover this roadmap. Invalid excess counts fail authoring validation rather than silently truncating. Raising a bound later is a deliberate schema and memory-budget change.

## 2. Verified baseline and prerequisite corrections

Read the following before each implementation stage: `AGENTS.md`, `FLIGHT_SYSTEM.md`, the relevant `FlightResearch/0N_*.md`, and `LANDING_GEAR_SYSTEM.md` when gear coupling is involved. The source takes precedence when current documentation describes something that has not been implemented.

### 2.1 Current working-tree findings

| Observed implementation | Consequence for the plan |
| --- | --- |
| `Public/AircraftComponent.h` declares the callback and buffers; `FAircraftAsyncInput::FlightConfiguration_Internal` is `FFlightConfiguration` | Extract private callback/buffer definitions; separate reflected authoring configuration from its plain physics snapshot |
| `FFlightConfiguration` contains `FRuntimeFloatCurve`; installed UE `CurveFloat.h` defines `ExternalCurve` as `TObjectPtr<UCurveFloat>` | Copying the struct does not eliminate asset access. Bake external and inline curves on the game thread before publication |
| `PhysicsThread.cpp` calls `GetRichCurveConst()`/`Eval()` on those curves | Remove these accesses from the complete physics call graph, including gear curves |
| `SetFlightConfiguration()` copies configuration into one producer buffer and enqueues a lambda with a captured particle pointer | Replace with revisioned snapshot installation on the authoritative callback; remove unsynchronized pointer capture and particle getter use |
| Input submission/output ingestion currently live in `AsyncPhysicsTickComponent()` in `PhysicsThread.cpp` | Move UObject interaction to an explicitly game-thread tick; assert ownership rather than assuming an “Async” component tick is the game thread |
| `ReceiveDataFromPhysicsThread()` pops one output handle per call | Drain all eligible output handles and retain the latest complete timestamped state; avoid backlog at 1,000 Hz |
| Callback stores `TWeakObjectPtr<UWorld>`; gear calls world traces and reads `TraceResult.PhysMaterial->Friction` | Strict no-UObject physics requires a native query/material adapter, not simply new plain flight structs |
| `FAircraftSystemsOutput` and `FGearResultOutput` contain `TArray` output storage | Split fixed-capacity physics packets from reflected game-thread arrays; prevent per-substep resizing/copy allocation |
| Airspeed is ground velocity magnitude; density is exponential; sound speed uses one lapse formula at all heights | Stage 2 provides consistent air data and a piecewise atmosphere |
| Single `CurrentThrottle`, scalar dry thrust, immediate afterburner multiplier, thrust along body forward | Stage 4 replaces these with independent engine state and mounted loads |
| Ground effect currently uses altitude relative to sea level | Replace with valid local terrain/support-plane clearance, distinct from MSL altitude |
| Static mass lives in `FAircraftPhysicsProperties` with default `1500 kg`; flight inertia lives in a separate config | Eliminate conflicting mass authorities. The current component default is not an F-16 loaded mass |
| Particle telemetry assigns `Particle->I()` directly although its property comment says kg*m^2 | Correct the cm-squared to m-squared conversion during packet migration; later expose principal-frame orientation and full tensor explicitly |
| Gear sprung masses/damping are initialized once | Stage 5 must refresh dependent gear values when applied mass/COM changes |
| Surface/fan animation is based on interpolated control rates | Physical deflections and per-engine spool/propeller state must drive final animation |
| Component outputs and animation rates are replicated, but this is networking scaffolding | Preserve server authority; budget cockpit telemetry separately from detailed debug output. Do not claim client prediction or complete state synchronization |

### 2.2 Installed engine API evidence and limitations

Read-only inspection verified these headers under `C:/Program Files/Epic Games/UE_5.8/Engine/Source/`:

| Header | Verified contract |
| --- | --- |
| `Runtime/Experimental/Chaos/Public/Chaos/SimCallbackObject.h` | `TSimCallbackObject` uses lock-free queues and pooled inputs/outputs; `GetConsumerInput_Internal()` can return an older input; `PopOutputData_External()` supports draining outputs up to results time |
| `Runtime/Experimental/Chaos/Public/Chaos/ParticleHandle.h` | Internal rigid handle has `SetM`, `SetInvM`, `SetCenterOfMass`, `SetRotationOfMass`; `SetI`/`SetInvI` take `TVec3<FRealSingle>` principal values, not a full 3x3 tensor |
| `Runtime/Experimental/Chaos/Public/Chaos/MassProperties.h` | Full inertia exists in `Chaos::FMassProperties`; `TransformToLocalSpace` is available for principal-axis decomposition |
| `Runtime/Experimental/Chaos/Public/PBDRigidsSolver.h` | `GetInternalAccelerationStructure_Internal()` and `GetSimMaterials()` expose native simulation-side facilities |
| `Runtime/PhysicsCore/Public/SQAccelerator.h` | `FChaosSQAccelerator` has PT raycast/sweep hits and UE 5.8 `FSceneQueryCommonParams` overloads; older overloads are deprecated |

The dossier's “double buffering” describes the ownership intent, not the literal implementation of this installed callback. Retain Chaos's existing handoff; do not copy the dossier's custom two-slot atomic example, which lacks a proven reader lifetime protocol. Engine-private implementation files were not present for all inspected classes in this installation. Native query filtering, mass-cache invalidation, and callback lifecycle behavior still require the compile and integration gates below. Do not represent header availability as a runtime test.

## 3. Physics conventions and ownership

### 3.1 Units, frames, and datum

Use SI inside all domain calculations: metres, seconds, kilograms, newtons, newton-metres, radians, kelvin, pascals. Authoring UPROPERTY names carry units; Blueprint presentation can expose degrees, percent, Celsius, RPM, or inHg with explicit conversion.

Keep authoring geometry in UE local body coordinates: **X forward, Y right, Z up**, measured from one fixed structural datum. Configure `DatumInBodyCm` to align that datum to the mesh's actual chassis body. Engine mounts, tank centroids, station positions, and neutral-point locations remain fixed to this datum as fuel burns. Never permanently bake them relative to initial COM.

For aerodynamic equations and conventional derivative tables, use a **right-handed forward/right/down (FRD) body frame**. Centralize frame conversion in `AircraftPhysicsMath.h`:

```text
D = diag(1, 1, -1)
polar vector:  v_FRD = D v_UEbody              (positions, forces, linear velocities)
axial vector:  w_FRD = det(D) D w_UEbody       (angular velocities, moments)
tensor:       I_FRD = D I_UEbody D^T

UE force application:  F_worldUE = Q_body.RotateVector(D F_FRD) * 100
UE moment application:M_worldUE = Q_body.RotateVector(-D M_FRD) * 10000
```

The axial-vector transformation is essential; simply flipping angular Z like a position gives wrong torque signs. Validate the adapter with actual Chaos rotation tests before enabling the new controller. Pilot API meaning remains positive pitch = nose up, positive roll = right wing down, positive yaw = nose right.

Use `V_rel` to mean **aircraft velocity relative to the airmass**. Incoming airflow points opposite this vector. In FRD, `alpha = atan2(w,u)`, `beta = atan2(v,sqrt(u*u+w*w))`; guard the zero-speed case and support reversed flight with bounded coefficient data. Positive beta denotes positive rightward relative-velocity component, not a verbal “nose-right slip.”

| Boundary conversion | Factor |
| --- | --- |
| cm to m; cm/s to m/s | 0.01 |
| N to Chaos force | 100 |
| N*m to Chaos torque | 10,000 |
| kg*m^2 to Chaos inertia | 10,000 |
| rad/s to RPM | 60/(2*pi) |
| K to deg C | subtract 273.15 |
| Pa to inHg | divide by 3386.389 |

`GetX()/GetR()` describe the particle/body pose; derive world COM from body pose and `CenterOfMass()`. Confirm solver velocity semantics in Stage 1's offset-COM test before using `GetV()` as COM velocity. Do not confuse body orientation with `RotationOfMass()`.

### 3.2 One owner for each load

| Contribution | Owner | Duplicate behavior to remove or gate |
| --- | --- | --- |
| Gravity | Callback integration adapter using applied mass | Native Chaos gravity stays off |
| Aerodynamic station forces and offset moments | Aerodynamics domain | Full-aircraft stability/control derivatives cannot also include the same station effects |
| Explicit aerodynamic residual moments | Aerodynamics domain, calibrated residual data | No second complete `Clp/Cmq/Cnr`, tail static moment, or rudder moment on top of emergent station moments |
| Engine force, mount moment, rotor reaction | Propulsion domain | Remove old scalar thrust, afterburner multiplier, separate thrust-vector tail-arm torque |
| Surface command generation | Control domain | Physical mode never injects an additional direct rate-control torque |
| Arcade rate-assist moment | Control domain, exclusive simple-controller branch | Skip physical actuator/derivative calculations for its driven axes |
| Wheel contact, suspension, braking | Existing gear simulation | Flight drag does not substitute for tire friction; wind never becomes tire ground speed |
| Mass, COM, inertia | Mass-balance domain applied by Chaos adapter | No live `FBodyInstance::UpdateMassProperties()` competing with callback state |

Structural protections act on commands; realistic mode does not erase actual force above a G limit. Optional arcade force limiting remains explicitly separate and reports both calculated and applied loads. Uniform gravity applied at COM produces no additional “fuel asymmetry gravity torque.” Recomputed force moment arms already produce the appropriate balance change.

### 3.3 Data flow

```mermaid
flowchart TD
    A[GT: UFixedWingFlightConfig] --> S[GT: validate and bake immutable value snapshot]
    E[GT: UAircraftEngineConfig assets in FAircraftEngineSlot array] --> S
    W[GT: copied weather settings and commands] --> I[FAircraftAsyncInput]
    S --> I
    P[GT: player / AI / server input] --> I
    I --> C[PT: FAircraftPhysicsAsync]
    C --> M[PT-owned fuel / mass state]
    C --> AT[Atmosphere and air data]
    AT --> F[FBW / direct or arcade controls]
    F --> AC[Actuators]
    AT --> EN[Engine request / fuel allocation / engine integration]
    M --> EN
    AC --> AE[Station or lumped aerodynamics]
    AT --> AE
    EN --> AE
    C --> G[Existing gear via native Chaos query adapter]
    AE --> L[Accumulate SI forces and moments]
    EN --> L
    L --> CH[Apply to Chaos body once]
    G --> CH
    CH --> O[FAircraftAsyncOutput: bounded value packets]
    O --> GT[GT: drain outputs; prepare AircraftSystemsOutput]
    GT --> V[Avionics / HUD / audio / VFX / animation / replication / debugger]
```

All `_Internal` functions below are proposed plugin APIs unless explicitly identified as existing engine calls. Internal helper functions, including file-local helpers, use the `_Internal` suffix. UObject overrides retain their required Unreal names; game-thread functions may use `_GameThread`. Do not change the callback's override to a fabricated `(Dt, AsyncInput)` signature.

## 4. Target data model and file boundaries

Paths below are relative to this plugin. `Runtime/` in this document abbreviates `Source/AircraftFlightRuntime/`; `Editor/` abbreviates `Source/AircraftFlightEditor/`. These abbreviations are documentation conveniences, not proposed directories.

### 4.1 Authoring schemas (game thread only)

Retain the existing `UFixedWingFlightConfig : UPrimaryDataAsset` and its `FFlightConfiguration` property as the authoring aggregate. Refactor that aggregate into domain settings; it is no longer the PT snapshot. Do not add a second airframe asset with overlapping responsibility.

| Type and owning header | Principal fields |
| --- | --- |
| `FFlightConfiguration`, `Public/FlightConfiguration.h` | `Fidelity`, `Geometry`, `Aerodynamics`, `Atmosphere`, `Controls`, `MassBalance`, `TArray<FAircraftEngineSlot> Engines`, datum transform, safety envelope |
| `FAircraftFidelitySettings`, same | Independent wind, station, spool, propulsion-torque, fuel, mass, controller, diagnostics choices; preset resolves these once on GT |
| `FAircraftGeometrySettings`, same | Wing area/span/root geometry/taper/sweep type; horizontal/vertical tail areas, positions/orientations; optional analytical station overrides |
| `FAircraftAeroSettings`, same | Lift/drag/moment tables; coefficient reference areas and moment origins; residual derivatives; dynamic-stall, wake, ground-effect settings |
| `UAircraftEngineConfig : UPrimaryDataAsset`, `Public/AircraftEngineConfig.h` | `EAircraftEngineArchetype`, spool/torque maps, dry/augmented thrust, inlet model, SFC maps, thermals, afterburner, nozzle, piston and propeller settings |
| `FAircraftEngineSlot`, same | Engine asset reference; unique `SlotId`; datum mount position/orientation; throttle channel; fuel-feed group; start condition; rotor sense; GT-only visual binding name |
| `FAircraftAtmosphereSettings`, `Public/AircraftAtmosphereTypes.h` | ISA/simple model, sea-level datum, temperature offset policy, mean wind, shear, Dryden intensity/scale profiles, seed, deterministic gusts |
| `FAircraftControlSettings`, `Public/AircraftControlTypes.h` | `EAircraftControlLaw { Direct, CStar, CStarU, SimpleRateDemand }`; gain schedules; trims; limiters; actuator definitions and allocation matrix |
| `FAircraftActuatorConfig`, same | Surface ID, station influence indices, deflection stops, lag, slew rates, hinge derivatives/geometry, torque capability, trim-tab influence |
| `FAircraftMassBalanceSettings`, `Public/AircraftMassBalanceTypes.h` | Dry-aircraft mass/COM/full symmetric inertia; fixed payloads; fuel tanks; feed/transfer edges; initialization and arcade mass policy |
| `FAircraftFuelTankConfig`, same | Tank ID, capacity/initial usable and unusable fuel, datum centroid versus fill, local inertia versus fill, feed priority, maximum flow |

`EAircraftEngineArchetype` selects physical machinery (`Turbofan`, `Turbojet`, `Turboprop`, `PistonProp`), not aircraft identity. High/low bypass is engine data, not a separate aircraft branch. Propeller installation and shaft coupling are configurable, including fixed shaft versus free turbine. Do not model every turboprop as a free turbine.

`FAircraftEngineSlot::EngineAsset` is allowed to be a `TObjectPtr<UAircraftEngineConfig>` because slots are authoring data. That member and visual binding names must never appear in the plain snapshot. Use integer indices for resolved cross-references; ID/name lookup happens on GT.

### 4.2 Plain physics schemas

Create `Runtime/Private/AircraftPhysicsTypes.h`. Use fixed inline C++ arrays with counts, scalar enums, value math types, and value-only aggregates. No `TArray`, `TMap`, smart pointer, callback closure, `FName` lookup, or rich curve in these packets. Reflection by itself is not the test for plainness; recursively audit every member.

```cpp
namespace AircraftLimits
{
    inline constexpr uint32 MaxEngines = 8;
    inline constexpr uint32 MaxTanks = 16;
    inline constexpr uint32 MaxActuators = 24;
    inline constexpr uint32 MaxAeroStations = 12;
    inline constexpr uint32 MaxGearWheels = 16;
    inline constexpr uint32 MaxCurves = 128;
    inline constexpr uint32 MaxTables = 32;
    inline constexpr uint32 MaxTableSamples = 32768;
}

struct FAircraftCurveHandle { uint16 Index; }; // invalid sentinel is explicit
struct FAircraftTableHandle { uint16 Index; };
struct FAircraftCurvePhysics
{
    uint32 SampleOffset;
    uint16 SampleCount;
    float XMin;
    float InvXStep;
    EAircraftExtrapolation Extrapolation;
};

struct FAircraftPhysicsConfig
{
    uint64 Revision;
    uint32 SchemaVersion;
    uint32 TopologyHash;
    FAircraftExecutionPlan Execution;
    FAircraftGeometryPhysics Geometry;
    FAircraftAeroPhysicsConfig Aero;
    FAircraftAtmospherePhysicsConfig Atmosphere;
    FAircraftControlPhysicsConfig Controls;
    FAircraftMassBalancePhysicsConfig MassBalance;
    uint8 EngineCount;
    FAircraftEngineSlotPhysics Engines[AircraftLimits::MaxEngines];
    FAircraftCurveTablePoolPhysics Tables;
};
```

The table pool contains bounded sample storage and descriptors for 1D curves and 2D/3D regular grids (axis offsets/counts, units, interpolation and extrapolation policy). Engine slots hold baked scalar parameters and table handles. Shared engine assets may share baked tables within this **single value-owned snapshot**, but never shared mutable engine state or external memory. Validate sample-pool overflow on GT. Measure and cap snapshot size; start with a 256 KiB budget and reduce or revise it explicitly if measured layouts exceed it.

`FAircraftPhysicsState` owns bounded arrays of `FAircraftEngineState`, `FAircraftFuelTankState`, `FAircraftActuatorState`, `FAircraftAeroStationState`, `FAircraftDrydenState`, controller integrators, scheduling accumulators, and last-applied mass properties. It is private callback state, never recreated from input every frame. Separate configuration, state, and scratch types.

Other named value types:

| Type | Purpose |
| --- | --- |
| `FAircraftStepContext` | Exact solver `DtSeconds`, simulation time/step, active revision and diagnostic mask |
| `FAircraftBodyState` | Body pose, datum pose, COM, SI world velocity, FRD angular velocity, applied mass/inertia |
| `FAircraftAirData` | MSL/geopotential altitude, TAS/EAS/CAS, ground speed, rho/P/T/a/Mach/q/alpha/beta and validity |
| `FAircraftAtmosphereField` | Value-only mean wind, shear, gust state and spatial gradient for the current step |
| `FAircraftForceMoment` | `FVector3d ForceBodyN`, `FVector3d MomentBodyNm` in FRD |
| `FAircraftGroundSample` | Valid plane point/normal, surface velocity, sample time and supported footprint; no UObject hit result |
| `FAircraftEngineCommand` | Resolved throttle, starter, ignition, cutoff, AB, reverse, mixture, prop RPM/pitch and failure command |
| `FAircraftFuelDemand` / `FAircraftFuelAllocation` | Requested and delivered kg/s per engine, totals and starvation state |
| `FAircraftMassProperties` | Total kg, datum-relative COM m, six independent tensor entries kg*m^2, principal values/orientation |
| `FAircraftSensorState` | Air data, body rates, specific force, supporting contact and previous actuator feedback |
| `FAircraftSurfaceCommands` / `FAircraftSurfaceState` | Bounded desired and achieved angles in radians with saturation/failure bits |

Define `FAircraftTelemetryPolicy` in the plain schema with `FlightPeriodSeconds`, `EngineSurfacePeriodSeconds`, `DiagnosticPeriodSeconds`, and enabled field masks; GT-facing authoring values live in `FAircraftFidelitySettings`. The callback owns the elapsed publication timers. Define `FAircraftGearPhysicsConfig` with fixed wheel/anti-roll arrays and baked steering/slip-table handles; do not retain the existing authoring `FAircraftWheelSetup`/`FRuntimeFloatCurve` arrays as PT configuration. Native suspension handles remain in the callback/gear integration object under the established solver lifetime protocol.

### 4.3 Async and public output contracts

Move `FAircraftAsyncInput`, `FAircraftAsyncOutput`, and `FAircraftPhysicsAsync` definitions to `Runtime/Private/AircraftPhysicsAsync.h`. Forward-declare the callback in `AircraftComponent.h`; keep public reflected outputs accessible without exposing solver internals. Update all includes and tests that currently depend on its public definition.

```cpp
struct FAircraftAsyncInput : Chaos::FSimCallbackInput
{
    uint64 InputSequence;
    uint64 SimulationEpoch;
    FFlightControlInput FlightControl_Internal; // retained raw intent; plain bounded members
    FAircraftEnvironmentInput Environment_Internal;
    bool bHasConfiguration;
    FAircraftPhysicsConfig FlightConfiguration_Internal;
    FGearControlSettings GearControlSettings_Internal;
    bool bGearSystemEnabled;
    bool bExternalGroundContact;
    FGearFBWCommand GearFBWCommand;
    FAircraftEventCommands Events_Internal;
    uint32 RequestedTelemetryMask;
    void Reset(); // reset validity/counts/commands, not a 256 KiB clear every reuse
};

struct FAircraftAsyncOutput : Chaos::FSimCallbackOutput
{
    uint64 SimulationEpoch;
    uint64 SimulationStep;
    uint64 AppliedConfigurationRevision;
    uint64 AcknowledgedEventSequence;
    double SimulationTimeSeconds;
    FAircraftSystemsPhysicsOutput AircraftSystemsOutput_Internal;
    FGearPhysicsOutputPacket GearResultOutput_Internal;
    void Reset(); // zero counts/validity/status; initialize only emitted records
};
```

`FAircraftSystemsPhysicsOutput` contains scalar `FFlightAeroOutput`, applied `FFlightControlInput`, `FAircraftPhysicsOutput`, bounded engine/surface records and optional mass/atmosphere/station diagnostics. `FGearPhysicsOutputPacket` is a new plain counterpart converted to existing public `FGearResultOutput` on GT. Audit `FHitResult`, material pointers, and dynamic arrays out of **all** PT output/state, not only flight payloads.

`FAircraftSystemsOutput` remains the component's reflected replicated aggregate. Extend it with `TArray<FAircraftEngineOutput> EngineOutputs`, `TArray<FAircraftSurfaceOutput> SurfaceOutputs`, and compact `FAircraftMassBalanceOutput`. Optional station diagnostics stay in a local, nonreplicated debug snapshot. Preserve `AircraftSystemsOutput.GearWheelsOutput = CalculateGearWheelsOutput()` and the animation proxy's direct access to that array.

Create `Runtime/Public/AircraftTelemetry.h`. The following `FAircraftEngineOutput` is a plain, reflected, scalar-only record, usable both in a fixed PT packet and in a GT `TArray`. Add UPROPERTY declarations in implementation.

```cpp
struct FAircraftEngineOutput
{
    uint32 SlotId;
    uint32 ValidFields; // explicit EAircraftEngineTelemetryField bit mask
    EAircraftEngineArchetype EngineType;
    EAircraftEngineOperatingState OperatingState;
    EAircraftAfterburnerState AfterburnerState;
    float N1Percent;
    float N2Percent;
    float NetThrustN;                   // signed, installation-axis force
    float FuelFlowKgPerSecond;         // actual fuel admitted to combustion
    float ExhaustGasTemperatureC;      // separate sensor station from TIT
    float TurbineInletTemperatureC;
    float NozzleAreaM2;
    float NozzleAreaPercent;            // 100 * (A8 - A8Min)/(A8Max - A8Min)
    float ManifoldAbsolutePressurePa;
    float PropellerRPM;
    float PropellerBladePitchDegrees;
    float ShaftPowerW;
    float ShaftTorqueNm;
    float AppliedThrottle;
    float AfterburnerFuelFlowKgPerSecond;
    uint32 StatusFlags;                // running, spooling up/down, reverse, flameout,
                                       // starved, feathered, starter, overtemperature
    uint32 StateTransitionCounter;     // permits GT consumers to detect transitions
};
```

Define `EAircraftEngineOperatingState { Off, Starting, Running, Windmilling, Flameout, Failed }` and `EAircraftAfterburnerState { Unavailable, Off, Priming, Lighting, Active, Failed }`. Status is orthogonal: spooling or AB can coexist with Running. `bAfterburnerActive` derives from combustion state, never directly from the raw switch. A separate latched event bitset/acknowledgement preserves significant transitions between display samples. Zero is not a substitute for “unsupported”: use `ValidFields` for piston N1/N2, jet MAP, fixed nozzles, and unavailable thermal data. Clear valid masks on mode or slot changes.

Proposed component APIs (defined/declared in `AircraftComponent.h`, `AircraftInput.cpp`, `AircraftState.cpp`, and `AircraftComponent.cpp` as appropriate):

```cpp
bool RebuildPhysicsConfiguration_GameThread(FText& OutError);
void SetFlightConfiguration(UFixedWingFlightConfig* NewConfiguration);
const TArray<FAircraftEngineOutput>& GetEngineOutputs() const;
bool GetEngineOutput(int32 EngineSlot, FAircraftEngineOutput& OutEngine) const;
const TArray<FAircraftSurfaceOutput>& GetSurfaceOutputs() const;
const FAircraftMassBalanceOutput& GetMassBalanceOutput() const;
void SetThrottleChannelInput(int32 ChannelIndex, float Value);
void SetEngineControlInput(int32 EngineSlot, const FAircraftEngineControlInput& Input);
void SetFuelTransferCommand(int32 TransferEdge, bool bEnabled);
void SetControlLaw(EAircraftControlLaw NewLaw);
```

Keep existing master throttle/engine/afterburner setters as genuine master controls of the new routing system, not compatibility shims. Retain `GetRawFlightControlInput`, `GetFlightAeroOutput`, `GetFlightControlOutput`, `GetGearOutput`, and `GetGearWheelsOutput`. `FlightControlOutput` remains the sanitized/processed applied command snapshot, with processed gear steering/brakes; achieved physical surface angles live in `SurfaceOutputs`. Rename/remove the ambiguous single-spool `FFlightAeroOutput::CurrentThrottle` and update every consumer to per-engine telemetry or an explicitly named master-command indicator.

## 5. Runtime execution, numerical policy, and fast paths

### 5.1 Configuration publication and lifecycle

1. On GT, load all referenced assets before enabling physics, resolve defaults/presets, validate capacities/units/topology, and bake all curves. Keep a complete validated cached snapshot and monotonically increasing revision. Baking failure retains the previous active configuration; startup failure prevents custom flight activation and emits one useful GT error.
2. Publish the complete snapshot in each producer input while its revision is pending acknowledgement. Set `bHasConfiguration` explicitly every publication. An input reused by Chaos may carry an old snapshot; the PT installs only a newer revision within the same simulation epoch.
3. Copy accepted data into callback-owned `FAircraftPhysicsConfig` once. Output its applied revision. On receipt, GT stops sending the large payload and continues publishing only controls/environment/events. Never rely on a pooled input buffer retaining the latest config after `Reset()`.
4. Same-topology parameter edits install atomically at the start of a substep, retaining engine RPM, fuel inventory, actuator positions, and filter/controller state where physically meaningful. Reconcile changed limits with explicit state-transition rules. Topology/asset-slot changes require controlled callback teardown/recreation and a new epoch; do not map states by incidental array order.
5. Event commands use monotonic sequence IDs with acknowledgement. Repeated input consumption must not repeat fuel transfer toggles, restart commands, failure resets, or store-release impulses. Persistent axes are levels, not events. On missing new input, retain the last valid levels; expose command age and apply any authored timeout/fail-safe at an explicit threshold.
6. Resolve/clear the native body handle only through the callback lifecycle. Remove `GetRigidParticle_External()` from public use. Initialize the solver-safe handle before applying overrides; invalid/unregistered handles stop force application and emit invalid output.
7. GT output reception drains eligible `PopOutputData_External()` handles, processes latched events and acknowledgements, and publishes the newest complete sample for visuals. Do not use `PopFutureOutputData_External()` to make HUD state lead the presented physics time.
8. Mesh recreation, actor destruction, PIE stop/start, world teardown, hot reload, and GC must retire handles/snapshots safely. Preserve the existing constraint-release ordering; do not introduce a wait or lock into the steady physics callback.

Use `TickComponent` with an explicit game-thread tick group for UObject submission and reception. Prefer one GT tick that receives the latest completed results before animation preparation and submits the next command packet; do not reintroduce UObject calls from async component tick. Add `check(IsInGameThread())` to configuration baking and boundary functions in development builds. Verify tick ordering with animation proxy `PreUpdate` during Stage 1.

### 5.2 Ordered final substep

```text
1  Acquire immutable input and validate exact solver Dt; install pending revision/events.
2  Apply mass properties committed by the preceding fuel step (initial values at startup).
3  Capture body pose, true COM kinematics, mass and full inertia.
4  Resolve gear commands/contact/support and native ground samples.
5  Evaluate atmosphere and relative wind; generate the current air-data/sensor snapshot.
6  At configured FCS ticks: compute FBW/direct/arcade demand using current air data
   and last completed specific-force/actuator feedback; integrate actuators this substep.
7  Prepare per-engine fuel requests; allocate fuel once; integrate propulsion from
   delivered fuel; compute propwash, thrust and intrinsic rotor loads.
8  Evaluate station/lumped aerodynamics with achieved surfaces and enabled propwash.
9  Accumulate aerodynamic/propulsion/optional arcade loads, add gravity once,
   transform units/frames once, and apply to Chaos. Gear owns its contact loads.
10 Commit tank burn/transfers and calculate pending next-step mass properties.
11 Save causal feedback; emit required outputs and only requested diagnostic records.
```

This ordering avoids an algebraic loop between G measurement, control command, and same-step aerodynamic force. Engine fuel requests are computed without advancing spool state, and each spool/fuel tank advances exactly once. The previous-step mass used for a force step is deliberate first-order coupling; quantify convergence when reducing Dt. Midpoint coupling may be added only if its measured benefit warrants the extra work.

Do not silently discard elapsed time with `min(Dt,0.05)`. Integrate first-order lags analytically; use bounded semi-implicit or smaller internal steps for nonlinear spool/controller states. If a large Chaos step exceeds the validated envelope, flag it, clamp only demonstrably unsafe force/control magnitudes, and document that internal state subdivision cannot repair coarse rigid-body integration. Compare 60/120/240/1,000 Hz; 1,000 Hz is a performance target, not a universal requirement or a plugin-controlled solver setting.

### 5.3 Early-exit matrix

Resolve an `FAircraftExecutionPlan` once per config revision. Flags below must dispatch **before** building unused intermediates or telemetry.

| Setting | Required executed path | Work skipped completely |
| --- | --- | --- |
| `bEnableMultiStationAero = false` | One lumped air-data evaluation and coefficient/load evaluation | Station loops, station transforms/flow/stall state, wake delay, per-wing ground samples and station output |
| `bUseSimpleArcadeSpool = true` | Bounded scalar ramp per active engine plus simple signed thrust and optional basic RPM display | Rotor torque/thermodynamic maps, inlet recovery, detailed nozzle/thermal integration, physical prop gyros/windmilling |
| `bIgnoreAsymmetricThrustTorque = true` | Sum already oriented engine forces at COM | Mount cross products and intrinsic propulsion torques; do not erase requested split-throttle control |
| `bAlignArcadeThrustWithBodyForward = true` | Sum signed thrust along forward | Per-slot thrust-direction transforms; reject incompatible vectoring requests |
| `bEnableAtmosphericWind = false` | Still-air vector zero; relative speed equals ground-relative aircraft speed | Shear/gust/Dryden/RNG/gradient work. ISA may remain enabled independently |
| `AtmosphereModel = Simple` | Documented constant/exponential density and defined P/T/a policy | Layered atmosphere branch; do not mix inconsistent density and temperature silently |
| `bInfiniteFuel = true` | Virtual fuel supply; engine fuel-flow telemetry still represents modeled consumption | Tank depletion/feed-network/transfer work; fixed inventory stays unchanged |
| `MassMode = Fixed` | Cached initial mass/COM/inertia | Summation, centroid updates, eigendecomposition, mass writes and gear redistribution |
| `MassMode = VariableMassFixedDistribution` | Total mass changes; initial COM and normalized inertia distribution retained | Tank-geometry centroid shifts; clearly an arcade approximation |
| `ControlLaw = SimpleRateDemand` | Existing-style stable rate torque via current inertia | Physical derivative control contribution, actuator lag/blowback, C*/C*U integrators/allocation |
| No afterburner/propeller/tanks/stations | Relevant count/capability branch exits | Unavailable subsystem state and unavailable telemetry fields |
| `RequestedTelemetryMask = Basic` | Required flight/engine state only at publication cadence | Per-station diagnostics, force vectors, formatting, debug summaries |

Do not change unrelated choices as a side effect: no-wind does not imply no-ISA, torque suppression does not merge throttles, fixed COM does not secretly grant infinite fuel. Presets explicitly set combinations. These are deliberate corrections to coupled fallback examples in the dossiers.

“Zero CPU waste” is enforced as **zero disabled-domain evaluation and no steady-state plugin heap allocation**, not literally zero instructions. A branch and required core outputs have unavoidable cost. Detailed fields whose generating model is disabled are invalid, not fabricated at 1,000 Hz. Optional display approximations can run at GT publication rate and must be labelled estimated.

No strings, logging, delegates, asset loads, scene UObject access, `Pow/Exp` for disabled features, variable-length clearing, or global RNG in the PT hot path. Native Chaos query traversal may have its own cost; measure it separately. Chaos's pooled callback machinery can allocate on pool growth: prewarm/measure and report engine allocations separately rather than claiming the whole engine is allocation-free.

## 6. Stage 1: Data Assets, Plain Physics Structs & Game-Thread Snapshotting

**Exit result:** Existing flight behavior uses the new thread-safe ownership boundary and private domain interfaces; schemas support subsequent stages without a second callback or incompatible temporary API.

### Files

| Action | Exact paths |
| --- | --- |
| Modify | `Runtime/Public/FlightConfiguration.h`, `Runtime/Private/FlightConfiguration.cpp` |
| Modify | `Runtime/Public/AircraftComponent.h`, `Runtime/Private/AircraftComponent.cpp`, `Runtime/Private/PhysicsThread.cpp` |
| Modify | `Runtime/Public/AircraftDataTypes.h`, `Runtime/Private/AircraftInput.cpp`, `Runtime/Private/AircraftReplication.cpp`, `Runtime/Private/AircraftState.cpp` |
| Modify | `Runtime/Public/AircraftGearSystem.h`, `Runtime/Private/AircraftGearSystem.cpp`, `Runtime/Private/Tests/AircraftGearTests.cpp` |
| Modify | `Runtime/Private/AircraftDebugger.cpp`, `Runtime/Public/AircraftDiagnosticTypes.h` for corrected inertia units and output adapters |
| Modify | `Editor/Public/AircraftAssetTools.h`, `Editor/Private/AircraftAssetTools.cpp`, `Editor/Private/AircraftFlightEditorModule.cpp` |
| Review/modify only if needed | `Runtime/AircraftFlightRuntime.Build.cs`, `Editor/AircraftFlightEditor.Build.cs` |
| Create | `Runtime/Public/AircraftEngineConfig.h`, `Runtime/Private/AircraftEngineConfig.cpp` |
| Create | `Runtime/Public/AircraftAtmosphereTypes.h`, `Runtime/Public/AircraftControlTypes.h`, `Runtime/Public/AircraftMassBalanceTypes.h`, `Runtime/Public/AircraftTelemetry.h` |
| Create | `Runtime/Private/AircraftPhysicsAsync.h`, `Runtime/Private/AircraftPhysicsTypes.h`, `Runtime/Private/AircraftPhysicsMath.h` |
| Create | `Runtime/Private/AircraftConfigSnapshot.h`, `Runtime/Private/AircraftConfigSnapshot.cpp` |
| Create | `Runtime/Private/PhysicsSceneQueries.h`, `Runtime/Private/PhysicsSceneQueries.cpp` |
| Create/extract | `Runtime/Private/PhysicsAerodynamics.h/.cpp`, `Runtime/Private/PhysicsAtmosphere.h/.cpp`, `Runtime/Private/PhysicsPropulsion.h/.cpp`, `Runtime/Private/PhysicsMassBalance.h/.cpp`, `Runtime/Private/PhysicsControls.h/.cpp` |
| Create tests | `Runtime/Private/Tests/AircraftSnapshotTests.cpp`, `Runtime/Private/Tests/AircraftFrameTests.cpp`, `Runtime/Private/Tests/AircraftLifecycleTests.cpp` |
| Update | `FLIGHT_SYSTEM.md`, `LANDING_GEAR_SYSTEM.md` |

### Implementation sequence

1. Inventory all producers/consumers with the search commands in Section 14. Move private callback/buffer declarations without changing behavior, compile, then introduce value snapshot types. Do not edit the empty `AircraftPawn.h/.cpp` placeholders.
2. Refactor authoring settings and introduce independent engine assets/slots. Define all planned domain schemas now, but do not advertise unimplemented fidelity modes as active. Unsupported modes produce a validation message; intermediate builds retain working, explicit simple branches.
3. Bake rich curves into LUTs on GT. Default 257 samples for a 1D domain, with per-curve domains and adaptive resolution chosen at bake time. Sample authored cubic curves via GT evaluation; use piecewise linear PT interpolation and report approximation error. Increase resolution or reject a curve when tolerance cannot fit the pool; never silently flatten a steep stall break.
4. Store table axes, interpolation policy, units and out-of-range behavior explicitly. Use bounded linear/bilinear/trilinear interpolation; preserve discontinuities as explicit piecewise regions. Scalar fallback coefficients remain available for intentionally empty curves.
5. Validate finite values, positive geometry/mass/inertia, SPD tensors, coherent moment reference origins, normalized mounts, surface stops, tank capacities, unique IDs, feed connectivity, table bounds, and feature prerequisites. UPROPERTY clamps alone are insufficient. No partially installed configuration on failure.
6. Move GT submission/reception to `AircraftComponent.cpp`; implement revisions/epochs/acknowledgements from Section 5. Remove capture of live particle pointers and asset-bearing configuration in queued lambdas. Change `SetFlightConfiguration` to the clean single-argument API and update all callers.
7. Replace PT UWorld/material trace access with the native query adapter. Use `GetSolver()` only in the callback, the solver's internal acceleration structure, `FChaosSQAccelerator` PT-hit overloads, and native simulation material data. Copy query channel masks/ignored body identifiers at initialization. Do not call the UWorld wrapper indirectly through another helper.
8. Preserve ray versus sphere cast extents, simple/complex filtering, ignored chassis and wheel bodies, penetration recovery, moving-platform relative velocity, material friction, and equal/opposite support forces. Replace PT `FHitResult` storage with a plain native hit record plus solver-scoped support handle. No UObject extraction from Chaos user data. Native material masks need an explicit supported lookup or a documented numeric fallback.

   Convert the gear simulation's existing `WheelSetups`, `SteeringCurves`, `LateralSlipCurves`, wheel output and scratch storage to the plain gear configuration/state boundary. Its currently copied `FRichCurve` data avoids some external references, but the authoring setup still contains curve wrappers. No array growth or rich-curve evaluation remains in the steady PT path; GT gear initialization and public reflected result arrays may retain ordinary Unreal containers.
9. Move existing formulas into the five domain files with their simple-model behavior preserved as the real arcade branch. `PhysicsThread.cpp` becomes lifecycle, sequencing, safety checks, ground handoff, and final accumulation/application. Correct confirmed unit/frame defects behind focused tests rather than hiding them in the extraction.
10. Add `UAircraftEngineConfigFactory` and `UFixedWingFlightConfigFactory` using the existing editor asset registration mechanism. Verify create/save/reload/cook references. Use existing resource icons or omit custom icons; do not reference missing files.

Proposed helper interfaces:

```cpp
// GT-only API; UObject inputs never cross into physics.
bool BuildAircraftPhysicsSnapshot_GameThread(
    const UFixedWingFlightConfig& Asset, uint64 Revision,
    FAircraftPhysicsConfig& OutConfig, TArray<FText>& OutErrors);

float EvaluateCurve_Internal(const FAircraftCurveTablePoolPhysics& Pool,
    FAircraftCurveHandle Curve, float X, float Fallback);

void FAircraftPhysicsAsync::InstallConfiguration_Internal(
    const FAircraftPhysicsConfig& Config, uint64 Epoch);
void FAircraftPhysicsAsync::CaptureBodyState_Internal(FAircraftBodyState& OutBody) const;

bool QueryGround_Internal(const FAircraftSceneQueryContext& Context,
    const FAircraftGroundQuery& Query, FAircraftGroundSample& OutGround);

void FAircraftGearSimulation::Simulate(float Dt,
    const FGearFBWCommand& Command, Chaos::FPBDRigidParticleHandle* Handle,
    const FAircraftSceneQueryContext& Queries);
```

`FAircraftSceneQueryContext` is a short-lived adapter over native solver facilities; it is not serialized input configuration. Domain math helpers do not receive it unless they genuinely require a query. Ground query count must be bounded.

### Compile and verification checkpoints

- **1A:** Clean private-declaration extraction and all consumers compile with the existing equations.
- **1B:** Build snapshot migration; assert trivially copyable payloads where supported and add a recursive/manual schema audit because a raw pointer is itself trivially copyable. Test inline/external curve equivalence and source-asset mutation after baking.
- **1C:** Native PT queries compile against installed 5.8 public APIs, pass real scene-query tests, and preserve filtering/penetration/moving-support behavior. If an API is not linkable from the installed build, stop this gate and resolve the adapter design; do not leave a concealed UObject fallback.
- Run `AircraftFlight.Snapshot`, `AircraftFlight.Frames`, `AircraftFlight.Lifecycle`, and existing `AircraftFlight.Gear` tests via Section 14. Include many PT steps per GT frame, revision retransmission, stale input reuse, epoch restart, array/count resets, GC, mesh recreation and output backlog tests.
- Assert one newton creates the expected acceleration, one N*m the expected angular acceleration, and offset-COM point velocity is correct. Verify output inertia is SI.
- Request a focused PIE smoke check of the user's existing aircraft: spawn, idle, taxi/steer/brake, gear transition, takeoff, stop PIE, restart. Record mesh/Physics Asset, solver Hz, render Hz, gear mode and any change. This verifies the extraction; it is not yet a study-level performance test.

## 7. Stage 2: Atmosphere & Relative Wind Subsystem

**Exit result:** Aerodynamics and engines receive one consistent atmosphere/air-data model; all ground mechanics continue using velocity relative to the supporting surface.

**Modify:** `Runtime/Private/PhysicsAtmosphere.h/.cpp`, `Runtime/Private/AircraftPhysicsTypes.h`, `Runtime/Private/AircraftConfigSnapshot.cpp`, `Runtime/Public/AircraftAtmosphereTypes.h`, `Runtime/Public/AircraftDataTypes.h`, `Runtime/Private/PhysicsThread.cpp`, `Runtime/Private/PhysicsAerodynamics.cpp`, `Runtime/Private/PhysicsPropulsion.cpp`, `Runtime/Private/AircraftComponent.cpp`, `Runtime/Private/AircraftAIController.cpp`, `Runtime/Private/AircraftDebugger.cpp`, `FLIGHT_SYSTEM.md`. Update `LANDING_GEAR_SYSTEM.md` if ground-query integration changes.  
**Create:** `Runtime/Private/Tests/AircraftAtmosphereTests.cpp`.

### Equations and implementation

Use Dossier 05 Sections 2-4, with unit/noise corrections in Section 13 of this plan.

```text
V_rel_world = V_com_world - V_atmosphere_world
V_rel_body  = WorldToFRD(V_rel_world)
TAS = |V_rel_body|; qbar = 0.5 rho TAS^2; Mach = TAS/a
EAS = TAS sqrt(rho/rho0)
alpha = atan2(w,u); beta = atan2(v,sqrt(u^2+w^2))
```

Implement geopotential ISA layers through **30 km**, retaining the third layer's standard 20-32 km definition:

| Layer base / range | Base T | Base P | Lapse L |
| --- | --- | --- | --- |
| 0 to 11,000 m | 288.15 K | 101325 Pa | -0.0065 K/m |
| 11,000 to 20,000 m | 216.65 K | propagate continuously from first layer | 0 |
| 20,000 to 30,000 m | 216.65 K | propagate continuously from second layer | +0.001 K/m |

For a layer with base `(hb,Tb,Pb)`, `T=Tb+L(h-hb)`, `P=Pb*(T/Tb)^(-g0/(L*R))` when `L!=0`; otherwise `P=Pb*exp(-g0*(h-hb)/(R*Tb))`. Then `rho=P/(R*T)`, `a=sqrt(gamma*R*T)` with `R=287.0528`, `gamma=1.4`, `g0=9.80665`. Convert geometric altitude to geopotential altitude consistently, `h=Re*z/(Re+z)`, using the model's standard Earth radius. Below sea level extend the lowest layer only to a documented bound; outside the supported envelope clamp the model input and flag out-of-range. Weather temperature offsets require a defined pressure policy, not an arbitrary independent density multiplier.

CAS for C*U must not be approximated as TAS or EAS in compressible flow. For subsonic flow, derive pitot impact pressure `qc=P*((1+(gamma-1)*M^2/2)^(gamma/(gamma-1))-1)` and invert the standard sea-level relation for CAS. Use a verified Rayleigh-pitot relation and bounded inversion above Mach 1; validate continuity and supported bounds. IAS requires instrument error modelling and is not claimed by the initial output. Fix the AI debugger's current IAS label when showing TAS; retain ground speed for navigation/terrain interception and airspeed for energy/control authority.

For wind shear choose either bounded power law `U(z)=Uref*(max(z,zmin)/zref)^p` or normalized log law, never both for the same contribution. Here `z` is **AGL**, from valid local terrain data, not MSL. Clamp below-ground inputs and cap extrapolation above the authored boundary layer. Weather velocity is “toward” in UE world coordinates; any meteorological “from” bearing conversion belongs on GT.

Dryden uses per-aircraft seeded state and continuous state-space dynamics with `a=V/L`. Use a selected, documented spectral convention and exact discrete covariance:

```text
dx = A x dt + B dW
x_next = Phi x + chol(Qd) xi,  xi ~ N(0, I)
Phi = exp(A Dt)
Qd  = integral_0^Dt exp(A t) B B^T exp(A^T t) dt
```

For the longitudinal component an exact stationary-variance realization is `u_next=exp(-a*Dt)*u + sigma_u*sqrt(1-exp(-2*a*Dt))*xi`. For lateral/vertical second-order filters, derive the two-state realization from the chosen Dryden spectrum and its covariance, with tests proving variance and PSD. Use closed-form 1x1/2x2 coefficient updates; do not run a generic matrix exponential per station. Cache coefficients until Dt, length scale, or scheduling airspeed changes enough to exceed a specified error bound.

Use the MIL low-altitude expressions in their **original feet units** before conversion, including the `0.000823*h_ft` term. Blend continuously between the 1,000 and 2,000 ft regimes. At vanishing airspeed, freeze/decay the convected turbulence model according to a documented stationary-wind policy; do not divide by zero or secretly inject a minimum flying speed into aerodynamics.

Spatial coherence matters: use one coherent gust realization plus a calibrated gradient field/angular-gust model over the aircraft, not independent random gusts at every station. If a gradient already changes station velocities, do not subtract an equivalent angular gust a second time. Deterministic 1-minus-cosine gusts use `w=Uds/2*(1-cos(pi*x/H))` for `0<=x<=2H`, zero outside, with distance/phase state independent of render rate. Microburst and carrier-specific fields may be future data providers; they are not required to pretend the basic Dryden implementation models those phenomena.

```cpp
void StepAtmosphere_Internal(const FAircraftStepContext& Step,
    const FAircraftAtmospherePhysicsConfig& Config,
    const FAircraftEnvironmentInput& Environment, const FAircraftBodyState& Body,
    const FAircraftGroundSample& Ground, FAircraftDrydenState& State,
    FAircraftAtmosphereField& OutField, FAircraftAirData& OutAirData);

FVector3d SampleAtmosphericVelocity_Internal(
    const FAircraftAtmosphereField& Field, const FVector3d& PositionWorldM);
```

### Verification gate

Build and run `AircraftFlight.Atmosphere` plus snapshot/frame regressions. Test ISA reference values and continuity around 11/20 km (roughly 22632 Pa and 5474.9 Pa), and 30 km (T about 226.65 K, P about 1171.9 Pa). Use reference-table tolerances, initially 0.2%, with precise constants recorded in tests. Check zero wind equivalence, parked aircraft in headwind, 90-degree crosswind, tailwind, pure vertical wind, reversed flight and world-origin/sea-level datum changes.

For seeded turbulence validate reproducibility at a fixed Dt, mean near zero, stationary variance and PSD across multiple sample rates. Statistical tests use multiple seeds, a burn-in and confidence intervals; do not assert bitwise identical samples after changing Dt. Separate fast smoke tests from long spectral checks. NASA's verification criteria are mean, variance, and spectrum, not visual “randomness.” [NASA Dryden verification paper](https://ntrs.nasa.gov/api/citations/20190000875/downloads/20190000875.pdf?attachment=true)

With wind disabled, instrument zero RNG/filter/shear calls. Request PIE headwind/crosswind runs at specified steady wind, terrain elevation, speed and solver rate; inspect both ground speed and TAS and confirm wheel slip still follows the ground.

## 8. Stage 3: Multi-Station Aerodynamics & Station Kinematics

**Exit result:** Bone-free station loads, asymmetric separation, wake lag and differential ground effect replace prescribed spin torques in physical mode. The lumped mode remains a single cheap evaluation.

**Modify:** `Runtime/Public/FlightConfiguration.h`, `Runtime/Private/FlightConfiguration.cpp`, `Runtime/Private/AircraftConfigSnapshot.cpp`, `Runtime/Private/AircraftPhysicsTypes.h`, `Runtime/Private/PhysicsAerodynamics.h/.cpp`, `Runtime/Private/PhysicsAtmosphere.h/.cpp`, `Runtime/Private/PhysicsSceneQueries.h/.cpp`, `Runtime/Private/PhysicsThread.cpp`, `Runtime/Public/AircraftDataTypes.h`, `FLIGHT_SYSTEM.md`. Update `LANDING_GEAR_SYSTEM.md` if shared ground-query behavior changes.  
**Create:** `Runtime/Private/Tests/AircraftAerodynamicsTests.cpp`.

### Geometry and data

The optimized conventional layout has exactly four macroscopic stations: left semi-wing, right semi-wing, horizontal tail, vertical tail. Define `FAircraftAeroStationPhysics` with station ID/role, datum position, local orthonormal chord/span/normal basis, area, chord, control influence indices, coefficient/table handles, and wake relationships. It contains no bone/socket references.

The conventional four-station layout is a default, not a universal topology requirement. Permit additional analytical stations or differently oriented tail stations within the bound for twin fins, canted tails, differential stabilators and canards. A V-tail can use two canted surfaces; a twin fin can use two fin stations. A four-station aggregate tail requires explicit residual differential-stabilator roll data if left/right tail deflections are collapsed. Do not claim four points resolve all local flow of every planform.

Dossier 01's trapezoidal planform equations supply the initial geometry:

```text
c_root = 2*S / (b*(1+lambda))
c_MAC  = (2/3)*c_root*(1+lambda+lambda^2)/(1+lambda)
y_MAC  = (b/6)*(1+2*lambda)/(1+lambda)
```

For a leading-edge sweep definition with X forward, `x_AC = x_rootLE - |y_MAC|*tan(sweep_LE) - 0.25*c_MAC`. For quarter-chord sweep, use `x_AC = x_rootQuarterChord - |y_MAC|*tan(sweep_c4)`; do not combine a quarter-chord angle with the leading-edge equation. The rectangular-wing result `y_MAC=b/4` is half the semi-span, not a quarter of the semi-span. Derive positions on GT and validate area conservation `S_left+S_right=S_wing`. For nontrapezoidal wings, explicit equivalent geometry/AC overrides are legitimate data, labelled with their reference basis.

Reference area/chord used to nondimensionalize published whole-aircraft coefficients need not equal geometric local chord. Store them separately. An F-16's wing area divided by span is not a validated mean aerodynamic chord. Mach AC shift is an authored correction measured from the datum; if a moment table already contains the shift, do not add it again.

### Station flow and loads

```text
r_i = station_datum_i - current_COM_datum
V_i = V_com + omega_body cross r_i - V_atmosphere_i + V_induced_relative_i
qbar_i = 0.5*rho*|V_i|^2
F_i = qbar_i*S_i*(CL_i*lift_direction_i - CD_i*Vhat_i + CY_i*side_direction_i)
M_i = r_i cross F_i + intrinsic_AC_moment_i
F_aero = sum(F_i) + fuselage/nacelle residual forces
M_aero = sum(M_i) + calibrated residual moments
```

All vectors in these equations use the same FRD frame. Use each station basis to derive flow angles; a vertical fin is not a horizontal wing with a renamed alpha. Construct force directions perpendicular to relative flow using projection and an orthonormal wind basis, with finite degeneracy behavior. A lift force should do approximately zero work on local flow; drag should oppose it.

Account for **all** damping/stability/control effects once. Station kinematics naturally generate some damping, but four stations will not automatically reproduce every measured derivative. Fit residual `Clp/Cmq/Cnr/Cm_alpha/Cn_beta/...` to the difference between desired whole-aircraft behavior and computed station behavior. Zero the old complete derivatives by default in station mode. Keep explicit whole-aircraft derivative data for lumped mode. Remove the old artificial Dutch-roll q-cap from physical mode; analyze and tune the actual coupled dynamics/FBW damping instead of promising critical damping from a scalar formula.

Use full-domain bounded post-stall coefficient tables, with documented negative-alpha/reverse-flow behavior. Attached lift, separation-induced lift, drag and intrinsic pitching moment must all be defined; alpha flags alone do not create a credible spin model. Include transonic/supersonic data with known applicability; do not use an unbounded Prandtl-Glauert correction at Mach 1.

For a reduced-order dynamic-stall model maintain per-station lagged effective angle and separation fraction:

```text
tau_a = max(k_a*c/(2*max(V,Vmin)), tau_min)
alpha_lag_next = alpha_target + (alpha_lag-alpha_target)*exp(-Dt/tau_a)
f_sep_next    = f_eq(alpha_lag) + (f_sep-f_eq(alpha_lag))*exp(-Dt/tau_sep)
CL = blend(CL_attached, CL_separated, f_sep) + optional calibrated vortex state
```

Choose one model contract: if the steady lookup already includes separation, the dynamic model relaxes toward that steady curve; it must not apply a second unrelated stall multiplier. A few lag states are a **reduced-order dynamic-stall approximation**, not the full Leishman-Beddoes model. Specify onset/recovery hysteresis and low-speed reset policy. Asymmetric stall and autorotation can emerge with suitable data; sustained spins and recovery must be validated, not guaranteed by the layout.

Downwash follows `epsilon_steady=epsilon0+dEpsilonDAlpha*alpha_wing` with area/load-weighted wing contribution and `tau_wake=downstream_distance/max(Vwake,Vmin)`. Use exact first-order lag. It approximates transport delay; it is not an exact pure delay. Tail flow already contains `omega cross r`; **do not add the dossier's separate pitch-rate/tail-arm term again**. Apply wake direction and pressure deficit to local flow consistently. Expose tail wake immersion as alpha/flap-dependent data for low-tail/T-tail/canted-tail configurations.

Ground effect uses `h_i=dot(station_world-plane_point,plane_normal)` from valid native terrain samples. It is separate from MSL altitude and suspension compression. One shared plane may cover a demonstrably planar footprint; otherwise sample each wing position with bounded queries. Include no-hit, sloped terrain, bank, high runway elevation and moving support. A stale/out-of-footprint sample fades to free air, never an invented ground plane at sea level.

Use the dossier's bounded induced-drag reduction `CDi_GE=CDi_free*(1-exp(-2.48*(2*h/b)^0.768))` for nonnegative h with calibrated lift-slope augmentation; constrain extremes near penetration. Apply the whole-wing span consistently rather than treating each half-wing as an isolated complete wing. Uniform free-air ground-effect factors must converge to one far from the surface.

Revise the current flap drag convention explicitly: physical mode uses induced drag based on total lifting circulation and a separately defined **incremental profile** flap drag. This is not inherently double counting. If an imported flap drag table already includes induced drag, mark it as total and do not add induced drag again. The old clean-CL convention may remain in the documented lumped arcade model, but must not be called a universal aerodynamic law.

```cpp
void EvaluateAerodynamics_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftBodyState& Body,
    const FAircraftAtmosphereField& Atmosphere, const FAircraftAirData& AirData,
    const FAircraftSurfaceState& Surfaces, const FAircraftPropwashField& Propwash,
    const FAircraftGroundSamples& Ground, FAircraftAeroState& State,
    FAircraftForceMoment& OutLoads, FAircraftAeroDiagnostics* OptionalDiagnostics);

void EvaluateLumpedAerodynamics_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftBodyState& Body,
    const FAircraftAirData& AirData, const FAircraftSurfaceState& Surfaces,
    FAircraftForceMoment& OutLoads);
```

The lumped path never constructs station arrays. Its control derivative data follow the same achieved-surface convention; its whole-aircraft coefficients explicitly replace the station/residual combination.

### Verification gate

Build and run `AircraftFlight.Aerodynamics`, frame and atmosphere tests. Required analytic checks: zero net roll/yaw for symmetric uniform flow; pure body roll produces opposing incremental aerodynamic moment in attached flow; area/reference scaling; zero-speed finite output; force work/dissipation signs; datum translation invariance; correct fin sideforce direction; no doubled pitch-rate downwash term.

Test stall sweep up/down for hysteresis and convergence, one-wing separation, high alpha/reverse flow, differential ground clearance in both bank directions, and flat-ground free-air limit. Compare simple/station cost with detailed diagnostics off and prove the disabled station path does no station evaluations.

Intermediate playability: physical surfaces remain directly commanded until Stage 6, while the explicit simple-controller option remains available for the relaxed-stability default airframe. Do not enable a half-built C* law. Request PIE trim, steady turns, stall/recovery and banked near-ground runs; collect alpha/beta, station CL/CD, rates, loads, control mode, wind and COM. Treat aircraft-specific spin behavior as unconfirmed until those results are available.

## 9. Stage 4: Modular Propulsion, Spool Dynamics & Multi-Engine Torques

**Exit result:** Every engine slot runs an independent configured powerplant; turbofan/jet, piston and turboprop fixtures work through the same command and output interfaces.

**Modify:** `Runtime/Public/AircraftEngineConfig.h`, `Runtime/Private/AircraftEngineConfig.cpp`, `Runtime/Public/FlightConfiguration.h`, `Runtime/Private/FlightConfiguration.cpp`, `Runtime/Private/AircraftConfigSnapshot.cpp`, `Runtime/Private/AircraftPhysicsTypes.h`, `Runtime/Private/PhysicsPropulsion.h/.cpp`, `Runtime/Private/PhysicsAerodynamics.h/.cpp`, `Runtime/Private/PhysicsThread.cpp`, `Runtime/Public/AircraftDataTypes.h`, `Runtime/Public/AircraftTelemetry.h`, `Runtime/Public/AircraftComponent.h`, `Runtime/Private/AircraftInput.cpp`, `Runtime/Private/AircraftState.cpp`, `Runtime/Private/AircraftComponent.cpp`, `Runtime/Private/AircraftReplication.cpp`, `Runtime/Private/AircraftDebugger.cpp`, `FLIGHT_SYSTEM.md`.  
**Create:** `Runtime/Private/Tests/AircraftPropulsionTests.cpp`.  
**Create/update assets using the editor, inside plugin Content:** `Content/Defaults/Engines/DA_F110_GE_129.uasset`, `Content/Defaults/Airframes/DA_F16C_Block50.uasset`; controlled data-only regression fixtures under `Content/Tests/Configurations/`.

### Commands and state

Expand raw `FFlightControlInput` with bounded `FAircraftEngineControlInput` channel/per-slot data and explicit presence masks. Preserve current master fields as real controls. Resolve in one place with deterministic precedence: valid per-slot override, assigned channel, then master. Left/right are named authoring groups, not a runtime test of mount Y; this supports centerline, canted and asymmetric installations. Master cutoff/failure commands have explicit priority over throttle. Preserve per-slot AB/reverse capability checks.

Server RPCs sanitize finite values, slot/channel ranges, enum values and ownership; continuous axes use the existing appropriate unreliable pattern, discrete events use acknowledged sequence semantics. Do not transmit assets or LUTs in per-frame control RPCs. Single- and multiplayer control tests must exercise master, split and per-slot input transitions.

Define `FAircraftEngineState`: N1/N2 angular speeds, optional power-shaft/prop speed, combustor/EGT thermal states, fuel metering state, AB priming timer/stage, nozzle position, MAP, governor integral, operational state and last transition. No engine mutable state belongs in `UAircraftEngineConfig`.

### Turbine model

Dossier 03 Section 2 supplies the core balance, applied independently to each physical shaft:

```text
J_j * dOmega_j/dt = Q_turbine_j - Q_compressor_j - Q_accessory_j
                     + Q_starter_j - Q_prop_load_j
N_j_percent = 100 * Omega_j/Omega_j_rated
```

Use bounded torque/power maps versus corrected speed, fuel flow and inlet conditions. Two spools need two inertias/maps; N2 cannot be a cosmetic copy of N1. A power-to-torque conversion `Q=P/Omega` requires a separate finite low-speed starter/windmill model, not an epsilon denominator producing huge launch torque. Integrate semi-implicitly or with a bounded energy update; verify idle equilibrium, shutdown coastdown, overspeed and thermal/fuel limiter behavior. Start-state data choose cold, warm, running idle or airborne; startup cannot rely on a hidden residual throttle.

For a calibrated reduced-order thrust model use `T_ref=Tmax*(N1/100)^p` only within its fitted operating region, including separate idle and off/windmill schedules. Implement **one explicit engine thrust contract**:

- Preferred high-fidelity mode: mapped mass flow/exit state and momentum balance. For separate exhaust streams, `Fnet=(mdot_core_air+mdot_core_fuel)*V9 + mdot_bypass_air*V19 - (mdot_core_air+mdot_bypass_air)*Vflight + (P9-P0)*A9 + (P19-P0)*A19`. A mixed-flow afterburning nozzle instead uses its single combined exit stream and total admitted fuel. Match the map's station/stream definition; do not count bypass airflow or pressure thrust twice.
- Supported reduced-order mode: a net-thrust map/power-law calibrated at Mach/altitude and spool state. If it already represents **net thrust**, do not subtract ram drag again. Inlet recovery/lapse corrections are used only where not already contained in the map.

At the intake, `Tt0=T0*(1+(gamma-1)*M^2/2)`, `Pt0=P0*(1+(gamma-1)*M^2/2)^(gamma/(gamma-1))`, and `Pt2=Pt0*pi_d`. The MIL-E-5007D approximation is `pi_d=1` for M<=1 and `1-0.075*(M-1)^1.35` for 1<M<5, multiplied by any separately calibrated subsonic installation loss. Enforce its domain and [0,1] bounds. Pressure recovery is not directly a thrust multiplier; schedule corrected spool speed/mass flow/engine maps from inlet conditions. Do not multiply thrust by both full density lapse and an already altitude-corrected engine deck.

### Afterburner and nozzle

Implement `Off -> Priming -> Lighting -> Active`, with explicit unavailable/failed states and cancellation. Require running core, configured N2 threshold, accepted fuel supply, throttle detent/request and nozzle availability. Timer advances only while prerequisites remain satisfied. Flameout/cutoff/fuel starvation cancels AB and resets priming; relight follows the configured recovery policy. AB stages meter additional fuel and thrust, not only a boolean multiplier.

Represent `A8MinM2`, `A8MaxM2`, nozzle slew rate, dry/AB scheduling maps and nozzle feedback. If using a choked-flow approximation:

```text
A8 = mdot*sqrt(R*Tt7) /
     [Pt7*sqrt(gamma)*(2/(gamma+1))^((gamma+1)/(2*(gamma-1)))]
```

Apply it only when the pressure ratio implies choking and units/composition are consistent. Otherwise use an unchoked relation or a validated scheduled-area map. Coordinate AB fuel with nozzle opening; a finite actuator cannot “instantly” open. Failed/stuck nozzle limits AB fuel or causes a configured fault; it must not silently receive full thrust. `NozzleAreaPercent` is normalized physical throat area, not a bone angle.

EGT and TIT are different stations. Use separate thermal estimates/sensor response and validity flags. Manufacturer thermal limits and detailed schedules require sourced calibration; do not infer absolute temperature from the afterburner switch.

### Piston and propeller machinery

Piston torque/power is a map of RPM, **absolute** manifold pressure, mixture and ambient state. Add bounded MAP lag, ignition/cutoff, idle friction, altitude and starter behavior. In SI, `P=Q*Omega`; the dossier's `HP=torque*RPM/5252` applies only to imperial torque. The C172 fixture uses fixed blade pitch; constant-speed control is enabled only on a configured CSU propeller.

Use propeller maps with advance ratio and blade pitch:

```text
n = RPM/60; J_advance = V_axial/(n*D)
T = CT(J_advance,beta)*rho*n^2*D^4
Q_prop = CQ(J_advance,beta)*rho*n^2*D^5
I_prop*dOmega_prop/dt = Q_shaft - Q_prop - Q_friction
```

Maps must include static operation, windmilling, feathering and reverse regions where those modes are supported. Near zero RPM use a bounded stopped/windmill model rather than extrapolating J to infinity. Rotor direction and tractor/pusher placement are independent data. A turboprop may have a reduction gearbox and fixed-shaft or free-turbine coupling; reflect load back through gear ratio with consistent power/torque and efficiency.

CSU compares desired and actual RPM and changes beta with pitch stops, slew limits and anti-windup; feather and ground beta/reverse bypass normal governor demand by explicit state. Reverse availability and air/ground interlocks are engine/installation settings. A failed nonfeathered prop produces drag; a feathered prop reduces it without inventing zero drag at all conditions.

A fallback actuator-disk estimate may use `T_static=(FM*P_shaft*sqrt(2*rho*A))^(2/3)`, where FM is the ideal induced power divided by shaft power. This follows `T=2*rho*A*vi^2`, `P_ideal=T*vi` and corrects the dossier's extra pi/2 factor. Prefer calibrated CT/CQ maps for the released prop fixtures. [NASA momentum-theory basis](https://www.grc.nasa.gov/www/k-12/airplane/propth.html)

Model enabled P-factor as an authored/calibrated thrust-line displacement, then use that displaced point once in mount torque. Rotor angular momentum `H=Irotor*Omega*axis` produces airframe reaction `Mgyro=-omega_body cross H`; include spin-up/shaft reaction with a consistent rotor angular momentum balance. Do not add both the same prop reaction torque and an additional duplicate `-dH/dt` term. Propwash and swirl modify only configured downstream stations; no global extra lift multiplier.

### Mounted engines and fuel interface

```text
F_i_body = R_mount_i * (T_i, 0, 0)
M_i_body = (P_mount_i - COM) cross F_i_body + intrinsic_rotor_moments_i
F_total  = sum(F_i_body); M_total = sum(M_i_body)
```

Vectoring rotates the actual force direction; offset torque emerges from the same force. Delete the separate legacy thrust-vector tail-arm calculation. Under-wing forward thrust produces the expected nose-up moment, and loss of a left engine causes yaw toward the failed side, subject to the documented FRD conventions. Test these signs numerically and in Chaos.

Stage 4 introduces the final request/delivery interface with virtual unlimited fuel until Stage 5 enables tank depletion. This is an explicit supported supply policy, not temporary duplicated engine logic:

```cpp
void PreparePropulsionFuelDemand_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftAirData& AirData,
    const FAircraftEngineCommands& Commands, const FAircraftPropulsionState& State,
    FAircraftFuelDemand& OutDemand);

void StepPropulsion_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftBodyState& Body,
    const FAircraftAirData& AirData, const FAircraftEngineCommands& Commands,
    const FAircraftFuelAllocation& Fuel, FAircraftPropulsionState& State,
    FAircraftForceMoment& OutLoads, FAircraftPropwashField& OutPropwash);

void WriteEngineTelemetry_Internal(const FAircraftStepContext& Step,
    const FAircraftPhysicsConfig& Config, const FAircraftPropulsionState& State,
    FAircraftSystemsPhysicsOutput& OutPacket);
```

Use the defined `FAircraftTelemetryPolicy` to emit only due/required fields; unavailable fields have invalid bits. Core thrust/fuel/RPM are already needed for physics; formatting, detailed EGT/nozzle displays and vectors must not trigger a disabled engine model. If detailed thermals are required for engine limiters, they are physics state and cannot be skipped just because the HUD is hidden.

### Verification gate

Build; run `AircraftFlight.Propulsion`, snapshot/frame regressions, and input/replication tests. Check isolated N1/N2 torque equilibrium and acceleration, finite cold start, idle fuel/thrust, MIL/AB transitions, delayed AB cancellation, temperature/nozzle bounds, reverse capability, engine failure and restart, and time-step convergence.

Use analytical fixtures for one, two, four and eight engines. Compare total force to sum of engines; symmetric mounts cancel yaw; vertical mounts create the correct pitch; a canted engine preserves force orientation; disabling torque skips all torque calculations without merging inputs. Require correct single-engine failure telemetry and stable slot order on clients.

Prop tests cover zero speed, increasing advance ratio, static thrust trend, propeller power balance, governed RPM, fixed-pitch RPM change, feather/windmill drag, pusher geometry and opposite rotor senses. Make gas-turbine and piston tests share the same command/telemetry API.

Request PIE spool and AB recordings at sea-level static, takeoff and altitude/Mach test points, with per-engine commands/N1/N2/thrust/fuel/EGT/A8 logged. Request twin/quad OEI runs with TAC and other assist features explicitly reported. Minimum-control-speed acceptance is deferred until fuel/mass/controls and gear are integrated; do not hardcode dossier Vmc estimates into the solver.

## 10. Stage 5: Dynamic Fuel Burn, COM Migration & Inertia Tensor Updates

**Exit result:** Tank inventories, engine fuel delivery, total mass, COM and full inertia evolve coherently on PT; gear and flight use the same applied mass properties.

**Modify:** `Runtime/Public/AircraftMassBalanceTypes.h`, `Runtime/Private/AircraftPhysicsTypes.h`, `Runtime/Private/AircraftConfigSnapshot.cpp`, `Runtime/Private/PhysicsMassBalance.h/.cpp`, `Runtime/Private/PhysicsPropulsion.h/.cpp`, `Runtime/Private/PhysicsThread.cpp`, `Runtime/Public/AircraftComponent.h`, `Runtime/Private/AircraftComponent.cpp`, `Runtime/Private/AircraftInput.cpp`, `Runtime/Public/AircraftDataTypes.h`, `Runtime/Public/AircraftTelemetry.h`, `Runtime/Public/AircraftGearSystem.h`, `Runtime/Private/AircraftGearSystem.cpp`, `Runtime/Private/AircraftGearMath.h`, `Runtime/Private/Tests/AircraftGearTests.cpp`, `Runtime/Private/AircraftDebugger.cpp`, `FLIGHT_SYSTEM.md`, `LANDING_GEAR_SYSTEM.md`.  
**Create:** `Runtime/Private/Tests/AircraftMassBalanceTests.cpp`.

### Fuel flow and network

Keep tank mass state in PT double precision. GT may issue acknowledged initialization/refuel/transfer commands, never per-frame replacement of “current fuel.” Fixed dry-aircraft mass includes installed engines and fixed equipment; adding engine slot mass again would double-count it. Optional payload items explicitly state whether they are included in dry mass.

Use the engine's metered fuel demand where available. For reduced engine decks:

```text
mdot_fuel = max(running_idle_flow, TSFC * positive_rated_thrust_basis) + AB_flow
mdot_fuel = max(running_idle_flow, BSFC * positive_shaft_power_basis)  (shaft engines)
TSFC [lb/(lbf*h)] -> [kg/(N*s)] = value * 0.45359237/(4.4482216152605*3600)
BSFC [g/(kW*h)] -> [kg/J] = value / 3.6e9
BSFC [lb/(hp*h)] -> [kg/J] = value * 0.45359237/(745.699872*3600)
```

SFC schedules are valid over stated powered operating conditions. Never multiply negative net thrust by TSFC to add fuel to a tank, or infer zero idle consumption from zero useful thrust. AB has its own incremental fuel schedule. The engine reports **delivered/combusted** flow; requested flow and feed shortfall are separate diagnostics. No-fuel/cutoff transitions set actual combustion flow to zero while spool windmilling may continue.

The fuel network is a bounded graph of tanks, feed groups, selectors/valves, pumps, transfer edges and configured priorities. Resolve demands simultaneously so iterating engine 0 first does not arbitrarily starve engine 1. Define proportional sharing or priority explicitly. Crossfeed permits an engine to draw from another feed; transfer moves fuel between tanks. These are different operations, correcting the dossier's combined terminology.

For each step, available deliverable mass is `max(0,mass-unusable)` with pump/feed limits. Allocate no more than demand*Dt, then update `m_next=m+transfer_in-transfer_out-burn`. Transfer conserves total mass and respects receiving capacity. Starvation feeds back into the same engine step via `FAircraftFuelAllocation`; do not grant one extra full-thrust step on an empty tank. Exact partial-step exhaustion uses delivered average flow or a bounded event split. Each tank/engine advances once.

Variable centroid and local tank inertia can be authored versus fill. Quasi-static fuel distribution is in scope; fluid slosh, negative-G pickup unporting, thermal expansion and full hydraulic failures require their own validated data/state if enabled. Do not add guessed slosh dynamics to satisfy a “study-level” label. Explicitly mark the first release's unsupported options rather than presenting them as simulated.

### Mass, COM and tensor equations

Using all nonnegative included masses `m_k`, datum positions `r_k`, and local centroidal inertia tensors `I_k` rotated into one common body frame:

```text
M = sum(m_k)
r_CG = sum(m_k*r_k)/M
d_k = r_k-r_CG
I_CG = sum[ R_k*I_k*R_k^T + m_k*((d_k dot d_k)*Identity - d_k*d_k^T) ]
```

Include the dry airframe's parallel-axis shift as well as tanks/payload. Store the six entries of the **actual matrix** (`Ixx,Iyy,Izz,Ixy,Ixz,Iyz`); do not confuse signed matrix off-diagonals with engineering “products of inertia,” whose convention often has a preceding minus sign. Test both conventions at import. Fuel tank local inertia is not automatically a point mass unless the author explicitly selects that approximation.

Cache fixed mass first/second moments. Recompute totals from changed fuel masses; defer expensive principal decomposition using configurable relative mass/COM/tensor error thresholds and a maximum update interval (initial target 20 Hz, immediately for discrete events). Tiny fuel steps still update exact inventory. Forces/gravity/gear must use the **same last applied** mass/COM until the next atomic installation; output both current inventory-derived mass and applied solver mass if they temporarily differ. Validate the permitted discrepancy, initially <=0.05% mass and <=1 mm COM during ordinary burn, and tighten if handling tests require it.

For the FRD forward-positive datum, `static_margin=(x_CG-x_NP)/c_ref`; positive means CG forward of neutral point. `Cm_alpha=-CL_alpha*static_margin` is an illustrative linear relationship, not an extra moment to add to a station model already expressing this geometry.

### Chaos application

Transform the full tensor back into UE body coordinates and diagonalize it:

```text
I_UEbody = Q_mass * diag(I_principal) * Q_mass^T
SetM(M); SetInvM(1/M)
SetCenterOfMass(COM_body_cm)
SetRotationOfMass(Q_mass)
SetI(I_principal * 10000)
SetInvI(componentwise 1 / (I_principal * 10000))
```

Use `Chaos::TransformToLocalSpace` if verified suitable and allocation-free, or a bounded symmetric 3x3 eigensolver. Enforce positive definiteness, positive principal values and finite reciprocals; invalid candidate data retains the previous mass state and sets a fault. Test near-degenerate eigenvalues: maintain an orthonormal right-handed basis and avoid unstable axis permutations/quaternion flips. Compare reconstruction, not raw eigenvector equality.

Do **not** pass a 3x3 matrix to `SetI`. All six setters are applied atomically within the authoritative callback. Inspect how UE 5.8 derives predicted COM position/orientation and inverse world inertia; refresh the actual required native caches before constraints run. Do not guess an engine invalidation method. Compile-test this adapter in isolation before connecting fuel burn.

Preserve the body/mesh datum pose when changing internal mass-frame representation. For simple slowly expelled fuel that departs with the local body velocity, preserve the retained body's angular velocity and physical velocity field; COM velocity adjustment is `Vnew_COM=Vold_COM+omega cross (COMnew_world-COMold_world)`. Verify the solver's pose/velocity conventions before applying this expression. Do not preserve angular momentum of the remaining airframe by arbitrarily scaling omega when the removed fuel carried away its own momentum.

`I_dot*omega` is not automatically an extra torque: variable-mass momentum flux must be treated consistently with exhaust thrust and released mass. Do not double-count exhaust reaction. Optional discrete store release needs explicit removed mass/inertia, departing linear/angular momentum and an ejection impulse applied once by event ID. The first implementation may support non-ejecting payload removal as a documented case; physical ejection requires a matching separated-body test, not an arbitrary roll kick. Fixed-mass arcade mode deliberately suppresses mass changes while fuel economy policy remains independent.

Retire live mass/COM/inertia override authority from `FAircraftPhysicsProperties`/`SetPhysicsProperties`. Move authored mass into `FFlightConfiguration::MassBalance`; initialization sets up the mesh once, then PT owns updates. Update any Blueprints/config consumers explicitly. Do not leave competing settings with ambiguous precedence.

### Landing-gear coupling

Recompute sprung load distribution about the **new applied COM** using existing `AircraftGearMath` equilibrium equations. Reuse bounded scratch storage. Preserve authored spring stiffness/travel; update derived damping, resting force, gravity normalization, support ratios and native constraint settings through PT-safe handles. Recompute moment arms and contact-point velocities from current COM. For native constraints, verify whether solver-owned suspension settings can change before constraint solve; do not recreate GT constraint objects from PT.

A COM outside the wheel support polygon is a real tipping case: report that the nonnegative equilibrium is unavailable, use a bounded documented load distribution for numerical safety, and allow physical dynamics to determine support. Do not silently move COM or force equal wheel loads. Update `LANDING_GEAR_SYSTEM.md` and both direct-force/native-suspension tests in the same stage.

```cpp
void AllocateFuel_Internal(const FAircraftStepContext& Step,
    const FAircraftMassBalancePhysicsConfig& Config,
    const FAircraftFuelCommands& Commands, const FAircraftFuelDemand& Demand,
    FAircraftFuelState& State, FAircraftFuelAllocation& OutAllocation);

void ComputeMassProperties_Internal(const FAircraftMassBalancePhysicsConfig& Config,
    const FAircraftFuelState& Fuel, const FAircraftPayloadState& Payload,
    FAircraftMassProperties& OutMass);

bool ApplyMassProperties_Internal(Chaos::FPBDRigidParticleHandle& Particle,
    const FAircraftMassProperties& NewMass, FAircraftMassApplicationState& State);

void FAircraftGearSimulation::UpdateMassProperties_Internal(
    float TotalMassKg, const FVector& LocalCOMCm, float EffectiveGravityMps2);
```

`AllocateFuel_Internal` reserves/records the allocation; tank burn is committed once after propulsion has consumed it. Its state API must distinguish reservation from depletion, with no second subtraction during mass aggregation. If ignition/nozzle/thermal protection admits less fuel than reserved, return the unused amount to the reservation budget and commit only actual admitted consumption. Record source-tank shares so fuel conservation remains exact across simultaneous engines and transfers.

### Verification gate

Build; run `AircraftFlight.MassBalance`, `AircraftFlight.Propulsion`, `AircraftFlight.Gear` and lifecycle tests. Use independently calculated two-point and asymmetric three-point tensors, off-diagonal entries, and a dry-body-offset case. Verify sum of tank burn equals integrated engine delivered fuel flow, transfers conserve mass, inventories never go negative/over-capacity, infinite fuel freezes inventory, and fixed distribution policy does exactly what its name states.

Test torque-free motion while changing only principal-frame representation, slow symmetric/asymmetric burn, COM-shift point velocity, gravity acceleration independent of total mass, and finite zero-fuel operation. Test equal expected static gear loads before/after mass changes, COM changes near support boundaries, landing while fuel burns and moving support.

Request PIE full/half/near-empty fuel trials with the same aircraft, loadout, gear mode, gravity and solver rate. Capture tank kg, total/applied mass, COM, tensor/principal orientation, trim and per-wheel loads. A changed handling result is not attributed to fuel migration until these values and the asset loadout are confirmed.

## 11. Stage 6: FBW Control Laws, Actuator Blowback & Envelope Protections

**Exit result:** One control domain supports direct manual surfaces, C*, C*U and explicit arcade rate demand; physical actuators and actual aerodynamic effectiveness govern physical authority.

**Modify:** `Runtime/Public/AircraftControlTypes.h`, `Runtime/Public/FlightConfiguration.h`, `Runtime/Private/FlightConfiguration.cpp`, `Runtime/Private/AircraftConfigSnapshot.cpp`, `Runtime/Private/AircraftPhysicsTypes.h`, `Runtime/Private/PhysicsControls.h/.cpp`, `Runtime/Private/PhysicsAerodynamics.h/.cpp`, `Runtime/Private/PhysicsPropulsion.cpp`, `Runtime/Private/PhysicsThread.cpp`, `Runtime/Public/AircraftDataTypes.h`, `Runtime/Public/AircraftTelemetry.h`, `Runtime/Public/AircraftComponent.h`, `Runtime/Private/AircraftInput.cpp`, `Runtime/Private/AircraftAIController.cpp`, `Runtime/Private/AircraftComponent.cpp`, `FLIGHT_SYSTEM.md`, `LANDING_GEAR_SYSTEM.md` for control handoff.  
**Create:** `Runtime/Private/Tests/AircraftControlTests.cpp`.

### Physical control effectiveness

Use Dossier 02's derivative framework with explicit per-radian units and coefficient reference conventions:

```text
Delta M_pitch = qbar*S*c_ref*Cm_delta_e*delta_e
Delta L_roll  = qbar*S*b_ref*Cl_delta_a*delta_a
Delta N_yaw   = qbar*S*b_ref*Cn_delta_r*delta_r
rate terms use p*b/(2*V), q_pitch*c/(2*V), r*b/(2*V)
```

In station mode, deflections primarily change local station coefficients; only identified residual whole-aircraft moments use these direct derivative terms. In lumped physical mode, derivatives supply the complete selected control moments. Both use achieved surface angles, not raw stick. Keep airbrake/flap lift/drag/moment effects with the aerodynamics domain. Optional aeroelastic control reversal is bounded data with a validated applicability domain, disabled in reference assets until calibrated.

### Actuators and hinge moments

Each surface integrates an angle with asymmetric position/rate stops, lag and torque capability. Compute hinge torque from **local** flow:

```text
H(delta) = qbar_local*S_surface*c_surface *
           (Ch0 + Ch_alpha*alpha_local + Ch_delta*delta + Ch_tab*delta_tab)
delta_lag = target + (delta-target)*exp(-Dt/tau)
delta_next = delta + clamp(delta_lag-delta, -rate_down*Dt, rate_up*Dt)
```

Solve `-Hmax <= H(delta) <= Hmax` as a signed feasible interval, intersected with mechanical stops. Sort interval endpoints when the derivative is negative; handle zero q/zero hinge derivative without dividing by zero. Do not use absolute value algebra that prevents the surface floating through neutral. If a loaded surface is outside the feasible interval, return toward equilibrium with a bounded physical/passive rate or a configured surface-inertia/damping equation; never teleport a surface angle. A failed powered actuator may be stuck or free-floating according to data.

Direct manual mode maps stick and trim into commanded angle with reversible-linkage torque limits and trim-tab hinge contributions. C172 direct controls should have neither a hidden G limiter nor fighter-style auto-trim. Hydraulic pressure is initially a configured available-torque factor; do not claim a complete hydraulic network without implementing one.

### C*, C*U and control allocation

Run the FCS at an authored deterministic period (initial 100 Hz), with an elapsed-time accumulator independent of GT/render rate. Use sample-and-hold commands between FCS ticks, while actuators integrate each Chaos step. Handle fractional/multiple FCS ticks without losing elapsed time. Record sampling delay in closed-loop tests.

Use specific force in FRD: `nz=-f_body.Z/g0`; `g0` remains the conventional G reference even with custom gravity. Use a causal last-completed force estimate in flight; contact/constraint accelerations require measured solver velocity change or explicit contact feedback if included. Never derive G from velocity differences without subtracting gravity and accounting for changing frames. Grounded mode holds/reset controller integrators as configured rather than treating missing contact force telemetry as a sustained 0G flight command.

```text
Cstar_measured = nz + (Vco/g0)*q_pitch
Cstar_demand   = n_trim + shaped_stick * scheduled_G_range
error         = Cstar_demand - Cstar_measured

CstarU_demand  = Cstar_pilot_demand + Ku*(V_CAS - V_trim)
```

The C*U convention above makes underspeed reduce pull-up demand for positive Ku. If speed feedback is instead included in the measured variable, reverse its algebraic sign accordingly. Test underspeed nose-down and overspeed nose-up response explicitly; copying the dossier's `+Ku*(Vcas-Vref)` into the feedback side without checking error sign can reverse speed stability. `Vco` and all gains are scheduled data, not universal constants.

The initial F-16 control profile is a tuned **F-16-like** normal-acceleration/pitch-rate blend, not a claim to reproduce a proprietary flight-control law from the generic C* equation. Separate 1G trim/reference logic, takeoff/landing schedules, roll-rate demand, yaw damping, alpha protection and stability augmentation. C*U is selectable for the transport fixture; it is not automatically enabled for every aircraft with multiple engines.

Control allocation uses an authored mixer for standard three-axis layouts and a bounded damped weighted least-squares option for canted/overactuated surfaces. Specify virtual demands consistently as moments or angular accelerations and convert with current full inertia. Solve `(B^T*Wv^T*Wv*B + lambda*Wu^T*Wu)u = B^T*Wv^T*Wv*v` with bounded active-set iterations and rate/position limits. Check rank and conditioning; failed allocation returns a bounded direct/reduced-authority command and fault bit. No unbounded optimizer in PT. INDI is a later optional law, not a prerequisite to the requested C*/C*U implementation.

Use tracking anti-windup with achieved authority:

```text
v = Kp*e + z + Kd*filtered_measurement_rate
z_dot = Ki*e + Kaw*(u_achieved_equivalent - v)
```

Track actuator rate/position/blowback saturation and allocation loss, not only a software output clamp. Schedule gains with qbar/Mach/aircraft data. Filter sensor/derivative signals with known delay; do not differentiate raw noisy command steps. Law changes and failure/recovery seed integrators to existing achieved commands for bumpless transfer.

### Envelope protections and ground handoff

Define explicit priority: hardware/cutoff failures and surface bounds, selected law and ground mode, alpha/G protections, pilot demand, optional auto-trim/coordination/thrust-asymmetry compensation. Actual available surfaces and fuel still constrain all commands.

- G limiters bound demanded load, with positive/negative limits scheduled by airframe/loadout; actual transient exceedance remains visible.
- Alpha protection uses hysteresis and a recovery schedule, not a discontinuous sign flip at one threshold. Protect within the validated aerodynamic domain; it cannot guarantee recovery from every deep stall.
- Alpha-floor/autothrottle is an independent authored capability, **off for the F-16 default**. It must not silently invoke afterburner on aircraft that lack that behavior.
- Optional TAC uses measured engine loads and the same rudder allocator; it does not cancel yaw by applying an invisible torque. OEI validation runs both with and without TAC.
- Preserve `GroundSupportRatio`/`GroundYawDamperScale` so automatic yaw-rate feedback yields to nosewheel steering. Keep pilot aerodynamic rudder active during takeoff; do not disable physical fin/rudder forces when weight is on wheels. Retain existing processed `FGearFBWCommand` semantics.
- Simple rate-demand mode uses full current inertia (`I*angular_acceleration_demand`, with any required rigid-body gyroscopic treatment consistent with Chaos), finite gains and declared assists. It skips actuator/blowback physics. It does not inherently remove aerodynamic stall unless the chosen preset separately changes the aero model.

```cpp
void StepFlightControls_Internal(const FAircraftStepContext& Step,
    const FAircraftControlPhysicsConfig& Config, const FFlightControlInput& Pilot,
    const FAircraftSensorState& Sensors, const FAircraftSurfaceState& ActualSurfaces,
    FAircraftControlState& State, FAircraftSurfaceCommands& OutCommands,
    FAircraftForceMoment& OutArcadeLoads);

void StepActuators_Internal(const FAircraftStepContext& Step,
    const FAircraftControlPhysicsConfig& Config,
    const FAircraftStationFlowSamples& LocalFlow,
    const FAircraftSurfaceCommands& Commands, FAircraftSurfaceState& State);
```

Use current pre-load station flow for hinge loads without reevaluating complete forces twice. Where propwash depends on the later engine step, use the previous completed propwash state for actuator hinge feedback and current propwash for aerodynamic forces; quantify this one-substep delay.

### Verification gate

Build; run `AircraftFlight.Controls`, aero/propulsion/mass regressions, `AircraftFlight.Gear.GroundControlInputs` and `AircraftFlight.Gear.FallbackGroundContact`. Verify derivative signs, low-q loss of physical authority, positive/negative stops, finite blowback at zero q, trim equilibrium, actuator slew independent of render rate, recovery from prolonged saturation, C*U speed-feedback sign, ground/air transition and no simultaneous direct torque plus physical moment.

Use closed-loop pitch/roll step, doublet and gust tests at multiple speeds, masses and COMs; measure overshoot, settling time, damping and limit cycles. Initial targets for calibrated nominal points: no growing oscillation, <=20% command overshoot, no sustained actuator-limit cycle, and <=5% response change when moving from 240 to 1,000 Hz. Targets are engineering gates, not claimed certification. Relaxed-stability F-16 mode is enabled by default only after trim and these closed-loop gates pass.

Request pilot-in-the-loop PIE checks with exact sensitivity settings, sample rates, speeds, mass/COM and protection mode. Capture desired/actual angles, hinge torque, saturated flags, integrators, nz/alpha/q and engine state. Diagnose PIO or aircraft-specific recovery only from those results.

## 12. Stage 7: Telemetry, Debug Drawing & Documentation Synchronization

**Exit result:** Cockpit consumers, sound, visuals, AI and diagnostics read consistent applied physics state; sample assets and documentation accurately describe the delivered implementation and its measured limits.

**Modify:** `Runtime/Public/AircraftTelemetry.h`, `Runtime/Public/AircraftDataTypes.h`, `Runtime/Public/AircraftComponent.h`, `Runtime/Private/AircraftComponent.cpp`, `Runtime/Private/AircraftState.cpp`, `Runtime/Private/AircraftReplication.cpp`, `Runtime/Private/AircraftDebugger.cpp`, `Runtime/Public/AircraftDiagnosticTypes.h`, `Runtime/Private/AircraftAIController.cpp`, `Runtime/Public/AnimationConfiguration.h`, `Runtime/Private/AnimationConfiguration.cpp`, `Runtime/Public/AircraftAnimationInstance.h`, `Runtime/Private/AircraftAnimationInstance.cpp`, `Runtime/Private/PhysicsThread.cpp`, `Runtime/Private/PhysicsPropulsion.cpp`, `Runtime/Private/PhysicsAerodynamics.cpp`, `Runtime/Private/PhysicsControls.cpp`, `Runtime/Private/PhysicsMassBalance.cpp`, `FLIGHT_SYSTEM.md`, `LANDING_GEAR_SYSTEM.md`.  
**Modify only if AnimGraph public schema requires it:** `Source/AircraftFlightUncooked/Public/AircraftAnimationController.h`, `Source/AircraftFlightUncooked/Private/AircraftAnimationController.cpp`.  
**Create:** `Runtime/Private/Tests/AircraftTelemetryTests.cpp`, `Runtime/Private/Tests/AircraftPerformanceTests.cpp`, `Runtime/Private/Tests/AircraftReferenceProfileTests.cpp`; `FlightResearch/REFERENCE_CALIBRATION.md`.  
**Finalize plugin assets:** default F-16/F110 assets, data-only multi-aircraft fixtures, and any test map/rig under `Content/Tests/` needed for repeatable integration runs.

### Telemetry contract and cost

Introduce `FAircraftTelemetryPolicy` with separate publication rates for flight state, engine/surface cockpit state, detailed diagnostics and network display. Suggested starting cadences: 100 Hz local compact flight/control, 50 Hz local engine/surface, 10 Hz diagnostics, 20 Hz network cockpit state. Consumers can interpolate, but engine events/fault changes are latched immediately for the next publication. Physics-required state still evolves at its domain rate. Verify aliasing for fast actuators and prop RPM displays; never use publication cadence as integration Dt.

Basic output must expose actual N1/N2, signed net thrust, admitted fuel flow, EGT/TIT validity, actual A8 area/percentage, piston MAP, prop RPM/pitch, operating state and independent flags. Cockpit/audio consumers receive output time, epoch, revision, slot ID and valid-field mask. A missing engine is unavailable, not “running at zero RPM.” Separate demanded AB/reverse from achieved AB/reverse.

The fixed physics output packet may remain allocated per emitted callback output, but optional arrays are count-zero and not filled when disabled. Do not call `GetProducerOutputData_Internal()` unconditionally at 1,000 Hz if publication is not due; verify this against callback output behavior during Stage 1. Configuration/event acknowledgements can force an early compact output. A slow consumer must not cause an unbounded retained history; drain handles and use explicit latency/queue-age diagnostics.

Keep `AircraftSystemsOutput` as the public current state. Because it is currently replicated as a whole, implement a reviewed serializer/replication design that sends only bounded compact network fields and active engine/surface records; exclude debug arrays and baked configuration. Alternatively separate local diagnostic storage from the already compact replicated aggregate. Do not add raw diagnostic arrays to unconditional `DOREPLIFETIME` transmission. Initial target: <=16 KiB/s of cockpit/state payload per relevant aircraft at 20 Hz, measured with one/two/four/eight engines; transport overhead is reported separately. Quantize only after recording acceptable cockpit precision.

Server state is authoritative. Simulated proxies consume/interpolate outputs and do not burn fuel or independently roll RNG state. Rewind/client prediction is out of scope for this roadmap unless explicitly added: enabling it later requires restoring all PT state, commands, RNG, integrators and config revision by solver frame. Same seed alone is not a network determinism solution. Existing movement/network scaffolding must not be described as a completed aircraft networking stack.

### Visual and debugger integration

- Extend `UAircraftAnimConfig` with engine/surface slot bindings on GT. Bind fan/prop rotation to each engine's actual RPM, nozzle animation to actual area, and control bones to achieved surface deflections. Mechanical visual limits belong in animation bindings, not force calculations.
- Copy bindings and applied numeric results into the animation proxy during `PreUpdate`; worker evaluation must not fetch live component/engine assets. Audit current direct animation-config reads when extending this path.
- Surface interpolation is cosmetic; it does not feed back into physics. Physical actuator lag must not be applied a second time in animation. Prop rotation may integrate published RPM using render Dt only for visual phase, with clear ownership.
- Preserve wheel animation preparation and `Component->AircraftSystemsOutput.GearWheelsOutput` access. Audit existing animation tests after any output schema change.
- Reuse `BuildDiagnosticModel()`/`BuildDiagnosticSnapshot()` and existing canvas panels. Add engine rows (one per active slot), atmosphere/TAS/CAS/ground speed, station alpha/q/CL/CD/separation, controls/limiter/saturation, tank quantities, COM/full/principal inertia, applied revision, output age and disabled-feature counters.
- Debug draw on GT from bounded PT results: station forces, engine force/moment, current COM versus datum, terrain planes and wind. Never query a live particle or format strings from debug drawing on PT.
- Show unavailable/out-of-range/estimated fields distinctly. Include units in column labels, not ambiguous “power” or “RPM percent” values. Correct remaining AI/debugger IAS/TAS and principal-inertia labels.

### Documentation and release gate

Rewrite stale sections of `FLIGHT_SYSTEM.md`: remove the obsolete 22-step description, claimed rich-curve safety, old one-spool engine, single-layer ISA description, synthetic-spin claims, duplicate mass settings, incorrect frame signs and false guaranteed critical damping. Replace them with the final file map, schema, snapshot/revision lifecycle, actual pipeline, units, defaults, fast-path matrix, flight/ground handoff, valid telemetry and measured validation status.

Reconcile `LANDING_GEAR_SYSTEM.md` with the native query adapter, plain gear packet conversion, dynamic mass/sprung-load refresh and control handoff. Remove diagrams that still show `Simulate(..., UWorld*)` after that API is replaced. Dossier corrections may be recorded in `FlightResearch/REFERENCE_CALIBRATION.md` with links; research history can remain, but it must not contradict the authoritative implementation guide without an explicit correction notice.

Build all affected modules; run `AircraftFlight.Telemetry`, `AircraftFlight.ReferenceProfiles`, all `AircraftFlight.Gear`, and full `AircraftFlight` regression suites. Verify editor loading, creation/save/reload of assets, Blueprint recompilation, animation proxy threading, dedicated-server/no-animation use, cooked reference-asset loading, and client output behavior. A packaged smoke check must confirm the engine asset hard reference is cooked and that no editor module is required at runtime.

Request final focused PIE runs of the default F-16 and representative twin/quad/prop fixtures. Record measured results in `REFERENCE_CALIBRATION.md` with raw settings and uncertainty. A feature is not “validated” solely because its test compiles or its HUD looks plausible.

## 13. Reference profile, research corrections, and calibration policy

### 13.1 Default assets and usable startup

Create default assets using editor APIs, then save them under plugin Content and review their serialized references. Determine the real content mount from the plugin descriptor name (`AircraftFlight.uplugin`), not the folder name `JetFlight`; verify the `/AircraftFlight/...` package path using `IPluginManager`/Asset Registry before hardcoding a default reference. Keep an explicit hard reference from default airframe to default engine so cooking retains it. Load synchronously during GT initialization or finish asynchronous load before simulation begins; never load assets inside the solver.

`UFixedWingFlightConfig` constructor/domain defaults and the shipped F-16 asset should agree. Use a single **GT authoring default builder** such as `InitializeF16CBlock50Defaults_GameThread(FFlightConfiguration&)` and `InitializeF110GE129Defaults_GameThread(UAircraftEngineConfig&)`; do not put aircraft-named branches into domain evaluators. Generic engine-asset constructors must not silently give every new piston engine F110 maps after its archetype changes. Factories/presets initialize coherent model-specific authoring data, which users can replace.

At final release, an `AAircraftPawn`/`UAircraftComponent` with a valid physics mesh but no custom flight asset resolves the shipped F-16 reference asset on GT. If that required asset cannot load, fail clearly; do not silently fly a 1500 kg generic aircraft. This provides default simulation configuration, not a universal mesh/Physics Asset rig: datum alignment, wheel bones and collision remain installation-specific and must be validated for the supplied F-16 mesh.

### 13.2 Proposed default data and evidence status

The following are **starting values/targets**, not a newly certified F-16 engine deck. Store source URL/document revision, operating condition, unit conversion, uncertainty, and calibration status alongside each group in `REFERENCE_CALIBRATION.md`. Do not use rounded manufacturer thrust-class data as a precise installed flight-performance chart.

| Parameter | Proposed reference value/policy | Evidence and calibration status |
| --- | --- | --- |
| Aircraft/engine | F-16C Block 50, one GE F110-GE-129 | Selected permitted baseline; GE identifies F110 applications and Block 50 installations |
| Wing reference area | 27.87 m^2 | Existing config/Dossier 01; verify the exact reference-area convention |
| Span | 9.45 m | Existing config and approximately 32 ft 8 in overall USAF span differ by geometry/store convention; verify aerodynamic span versus overall span before release |
| Aerodynamic reference chord | 3.45 m provisional | Engineering seed; replace current misleading “average chord = 3.0” assumption with sourced reference chord and separate geometric MAC |
| Taper/sweep | 0.227; 40 degrees with explicit LE versus quarter-chord definition | Dossier-derived starting points, not release-verified geometry; analytical AC rebuilt only after sweep basis is confirmed |
| Nonfuel reference mass | 8936 kg starting datum mass | USAF general F-16C/D fact-sheet value; not a block/loadout-specific weighing. Specify included pilot/equipment before adding payload |
| Initial internal fuel | 3175 kg full-fuel reference | USAF generic internal capacity; usable/unusable split and actual tank distribution require calibration |
| Initial total mass | 12111 kg with the above convention and no added payload | Arithmetic consistency target; do not add engine mass or duplicate crew to this baseline |
| Dry-body inertia | Initial diagonal (9400, 65000, 74000) kg*m^2; zero products | Explicit provisional engineering seed. Recompute loaded tensor from tank geometry; existing (12700,75700,85500) is not a verified empty tensor |
| Fuel geometry | Forward/aft fuselage plus left/right wing and reservoir nodes; capacity sum exactly 3175 kg | Seed centroids/volumes must be explicitly marked estimated until aircraft geometry is established; do not copy Dossier 06's unrelated transport-like sample tank table |
| Dry thrust | 76300 N seed at sea-level static, declared installation assumption | Existing plugin value; needs a matching verified engine deck/test reference |
| Augmented thrust | 129000 N reference thrust-class target | GE publishes 129 kN / 29,000 lb class. Existing 131600 N and dossier 131200 N are different estimates; do not merge them silently |
| Bypass ratio / rated flow | 0.76 / 122.4 kg/s reference | GE F110-129 product sheet; clarify core versus total flow when fitting maps |
| Rotor inertias / rated N1,N2 RPM | Finite positive fitted values, stored with the engine asset | No verified values supplied. Fit response targets with a sensitivity study; never treat the dossier's generic 2.5 kg*m^2 as a measured F110 inertia |
| N1 power exponent | 2.2 reduced-order seed | Dossier 03 approximation, not a substitute for full idle/Mach/altitude maps |
| AB prerequisites | 85% N2, 1.5 s priming seed, finite nozzle actuation | Dossier 03 engineering seeds; tune against reference response, including cancellation and relight |
| Dry TSFC | 0.75 lb/(lbf*h) seed, about 2.12e-5 kg/(N*s) | Dossier example; condition-specific and provisional. Separate idle and AB fuel schedules are required |
| Nozzle range/thermal maps | Authored physical range and qualified EGT/TIT estimates | No precise F110 schedule supplied; never present an arbitrary maximum temperature as manufacturer data |
| Normal control | C* family G/pitch-rate blend, no default alpha-floor, no vectoring | Implementation choice; tune to F-16-like handling with disclosed limitations |
| G/alpha limits | +9/-3G and 25.2 degrees alpha as initial clean-airframe targets | Dossier approximation; schedule by applicable aircraft/loadout data rather than universal structural limits |
| Atmosphere | ISA, earth gravity, wind capability enabled with zero mean/intensity by default | Calm reproducible startup; configuring wind requires no source changes |
| Default fidelity | Multi-station aero, rotor-dynamics engine, torque effects, finite fuel/dynamic mass, physical control surfaces | Enable the complete combination only after Stage 6's integrated validation |

The USAF fact sheet is generic rather than Block 50-specific, and GE supplies a thrust **class**, not a complete installed engine deck. These sources support baseline selection and selected dimensions/capacities, while the detailed aero/engine/control parameters remain calibration work. [USAF F-16 fact sheet](https://www.af.mil/About-Us/Fact-Sheets/Display/Article/104505/f-16-fighting-falcon/), [GE F110 data sheet](https://www.geaerospace.com/sites/default/files/2023_ge_aero_f110_datasheet_digital.pdf), [GE Block 50 engine reference](https://www.geaerospace.com/news/press-releases/defense-engines/development-ge-f110-growth-engine-enhances-market-position)

A task implementing these defaults must populate every required field with a bounded, physically consistent seed even where exact data are unavailable, then mark that field's calibration status. Do not leave a required rotor/nozzle/fuel map null and call the asset usable. Conversely, do not invent “verified” values to eliminate a calibration gate. Record unresolved performance uncertainty as a release limitation.

### 13.3 Corrections to apply when using the dossiers

| Research topic | Required interpretation/correction |
| --- | --- |
| Dossier 01 coordinate signs and ground-bank formulas | Use one frame adapter and world plane geometry. Its mixed Z conventions and illustrated height signs must not be copied literally |
| Dossier 01 wing fallback | Execute one lumped calculation; four stations with zero offsets still waste CPU and can mishandle area/moment accounting |
| Dossier 01 stall/spin claims | Four stations permit asymmetry; they do not guarantee a quantitatively correct spin or prohibit every possible lateral instability in a lumped model |
| Dossier 01 delayed downwash | A first-order lag approximates wake transit; it is not exact transport delay. Avoid repeating local pitch-rate kinematics |
| Dossier 02 derivatives | Conventional FRD signs and per-radian units require deliberate conversion; station and full-aircraft derivatives cannot be summed indiscriminately |
| Dossier 02 C*/C*U descriptions | These are generic control-law families; not exact F-16/B777 production code. Check feedback sign, trim reference and actual actuator dynamics |
| Dossier 02 blowback | Solve signed hinge equilibrium and apply dynamics, rather than proportionally shrinking the commanded angle from one precomputed torque |
| Dossier 03 static prop thrust | Correct via actuator-disk power balance or CT/CQ maps; the supplied formula's extra pi and scaling are not adopted |
| Dossier 03 turbine estimates | Pressure recovery is not net thrust; density lapse plus net-thrust map plus ram subtraction can triple-count effects |
| Dossiers 03/04 gyro signs | Airframe reaction is opposite the torque used to precess the rotor. Validate `-omega cross H` in the common frame |
| Dossier 04 bank/Vmc | Bank is at most 5 degrees for the cited transport test condition; it is not an automatic 5-degree law or a guarantee of zero sideslip. Weight has no horizontal world component; banking changes the lift/sideforce balance |
| Dossier 05 Dryden | White-noise normalization and discretization determine variance; Tustin alone does not ensure exact PSD at arbitrary Dt. Feet-based empirical coefficients must not receive metres |
| Dossier 05 no-wind fallback | Wind selection is independent from ISA selection; calm standard atmosphere should still have correct pressure/temperature |
| Dossier 06 PT API example | Keep the actual no-argument override; full inertia must become principal values plus `RotationOfMass`, with both inverses set |
| Dossier 06 GT fuel integration | Conflicts with authoritative PT simulation; all burn and transfer integration belongs on PT in this design |
| Dossier 06 inertia sum | Shift the empty-airframe tensor as well as all variable masses to the new COM |
| Dossier 06 variable-mass torque | Include momentum flux consistently; do not blindly add `-I_dot*omega` or a COM-offset gravity torque to existing thrust/station dynamics |
| Dossier benchmark tables | Treat them as starting estimates with aircraft/variant/condition labels; do not use their MTOW, fuel fraction, Vmc or inertia numbers as measured acceptance values |

The minimum-control-speed fixture may reproduce transport-category conditions: most unfavorable configured CG, takeoff power, stated failure mode, <=5-degree bank in the air; on-ground tests use rudder without nosewheel steering and assess lateral deviation. The cited standard's 150 lb pedal-force condition requires an actual force/control-system model before claiming that aspect. These are test scenarios, not a certification claim, and do not automatically apply to military fighters or every GA aircraft. [14 CFR 25.149, official CFR text](https://www.govinfo.gov/content/pkg/CFR-2025-title14-vol1/pdf/CFR-2025-title14-vol1.pdf)

### 13.4 Data validation ladder

1. **Mathematical verification:** dimensions, signs, invariants, limiting cases and independent analytic fixtures.
2. **Model validation:** compare curves/decks with primary published data in their stated units, axes, Mach/altitude/control/loadout domain. Use NASA/public flight-test datasets where applicable without claiming they exactly match the Block 50 installation.
3. **Integrated reference handling:** trim/acceleration/climb/glide/turn/transient tests at explicit mass/COM and atmosphere. Set tolerances from reference uncertainty; an example initial thrust target tolerance is 5% at a matching documented test condition, not across an unknown entire envelope.
4. **Cross-aircraft validation:** build each required class from assets and show the simulator contains no aircraft-name branches. Use independently chosen test geometry so passing tests cannot simply echo the default constants.
5. **PIE confirmation:** user supplies aircraft/Blueprint/Physics Asset/map/solver observations for behavior that depends on their scene. Keep failed or missing runs visible in the status record.

## 14. Build, automation and review commands

**All commands in this section are for the later implementation task. They were not executed for this plan.** Commands assume PowerShell launched from the plugin root. Unreal-generated build artifacts may appear in the normal project/engine build directories; authored implementation changes remain inside the plugin.

### 14.1 Inventory before changing shared schemas

```powershell
git status --short
rg -n 'FAircraftAsyncInput|FAircraftAsyncOutput|FFlightConfiguration|FAircraftSystemsOutput' Source
rg -n 'SetPhysicsProperties|SetFlightConfiguration|GetRigidParticle_External|CurrentThrottle' Source
rg -n 'FlightControlInput|FlightControlOutput|GearFBWCommand|GearResultOutput_Internal' Source
rg -n 'FRuntimeFloatCurve|GetRichCurve|ExternalCurve|UWorld|PhysMaterial|GetWorld\(' Source/AircraftFlightRuntime
rg -n 'GetFlightAeroOutput|GetFlightControlOutput|GearWheelsOutput|AnimationRates' Source
```

Classify each hit by thread and consumer rather than demanding every GT asset reference disappear. Include public headers, AI, animation, editor factories, tests and `Config/DefaultAircraftFlight.ini` in the audit. Do not remove existing function redirects or update binary assets blindly without checking callsites.

### 14.2 Compile checkpoint after every C++/schema/module change

```powershell
& ..\..\build.bat
if ($LASTEXITCODE -ne 0) { throw 'ProjectXEditor Win64 Development build failed.' }
```

The current script calls `C:/Program Files/Epic Games/UE_5.8/Engine/Build/BatchFiles/Build.bat` with `ProjectXEditor Win64 Development`. Close the editor or disable Live Coding for reflected/schema changes; do not rely on hot reload as UHT/API validation. Repair compile/UHT failures within the same stage before adding another subsystem.

### 14.3 Focused automation harness

```powershell
$AircraftPluginRoot = (Get-Location).Path
$AircraftEditorCmd = 'C:\Program Files\Epic Games\UE_5.8\Engine\Binaries\Win64\UnrealEditor-Cmd.exe'
$AircraftProject = (Resolve-Path -LiteralPath '..\..\ProjectX.uproject').Path
$AircraftTestGroup = 'AircraftFlight.Snapshot'
$AircraftReportPath = Join-Path $AircraftPluginRoot 'Saved\Automation\Stage1'

& $AircraftEditorCmd $AircraftProject '-unattended' '-nop4' '-nosplash' '-NullRHI' `
    '-stdout' '-FullStdOutLogOutput' `
    "-ExecCmds=Automation RunTests $AircraftTestGroup" `
    '-TestExit=Automation Test Queue Empty' `
    "-ReportExportPath=$AircraftReportPath" `
    "-abslog=$AircraftReportPath.log"
if ($LASTEXITCODE -ne 0) { throw 'Aircraft automation process failed.' }
```

Create the report parent directory if the engine requires it. Inspect the exported report and log for actual test discovery/counts, failures and completion, even with exit code zero. A zero-test run is a failure of the gate. These new groups are **planned tests**, not existing tests claimed to pass. Only the existing `AircraftFlight.Gear` group is present in the inspected baseline. Test implementations that require rendering, a saved map, or PIE must run in the editor without `-NullRHI`; explicitly separate them from headless math/world-query tests.

| Stage | Test groups to select sequentially with the harness |
| --- | --- |
| 1 | `AircraftFlight.Snapshot`, `AircraftFlight.Frames`, `AircraftFlight.Lifecycle`, `AircraftFlight.Gear` |
| 2 | `AircraftFlight.Atmosphere`, impacted Stage 1 tests |
| 3 | `AircraftFlight.Aerodynamics`, frame/atmosphere integration |
| 4 | `AircraftFlight.Propulsion`, command/replication and snapshot integration |
| 5 | `AircraftFlight.MassBalance`, `AircraftFlight.Propulsion`, `AircraftFlight.Gear`, lifecycle |
| 6 | `AircraftFlight.Controls`, aero/propulsion/mass integration, affected ground tests |
| 7 | `AircraftFlight.Telemetry`, `AircraftFlight.ReferenceProfiles`, `AircraftFlight.Performance`, then `AircraftFlight` |

Register tests with matching names in the listed files and standard Unreal automation flags. Use small deterministic native/math fixtures for equations; real-world/Chaos fixtures for handle lifetime, mass changes, contacts and animation. Do not write only tests that call the implementation and compare against the same implementation formula. Long stochastic/performance tests should be opt-in groups with fixed input conditions and reproducible seeds, separate from fast per-stage tests.

### 14.4 Profiling and packaged/editor validation

Capture a representative map with Unreal Insights after the profiling fixture exists:

```powershell
$AircraftTraceFile = Join-Path $AircraftPluginRoot 'Saved\Traces\AircraftFlight.utrace'
& $AircraftEditorCmd $AircraftProject '-game' '-unattended' '-nosplash' `
    '-trace=cpu,frame,bookmark' "-tracefile=$AircraftTraceFile"
```

Supply the actual saved test map and finite scenario/exit driver when implementing the fixture; the command above only selects trace channels and destination. Do not claim it automatically configures a benchmark or 1,000 Hz physics. Use the project's current solver settings read-only for baseline runs; request scoped permission if persistent project settings need changing. Prefer test-world or temporary runtime settings restored after each scenario.

Run a second allocation trace with the supported Insights memory channels when profiling allocations; memory tracing itself perturbs timing. Record CPU model, build configuration, engine revision, gear mode, aircraft count, model toggles, engine/station/tank counts, solver Hz and render Hz. Use the same machine/build for comparisons.

Initial performance targets, to confirm with measurement:

- At 1,000 Hz, active physics step budget is 1 ms for the tested solver workload. Target <=100 microseconds p99 for one four-station, single-engine aircraft's **flight domains**, leaving headroom for Chaos/contact/render work. This is an engineering target, not a promised result.
- Report gear/native query, flight math, telemetry packing, GT consumption and engine queue overhead separately. Test one/four/sixteen aircraft and 1/2/4/8 engines; do not extrapolate single-aircraft timings to unlimited fleets.
- No plugin-owned steady-state heap allocations in domain stepping after initialization; no new locks or GT waits in the callback.
- Disabled subsystems have zero domain calls/counter increments; simple-mode work scales with the active simple model, not hidden full-model loops.
- Relative cost regression >10% at the same workload requires explanation, optimization or explicit accepted tradeoff. Record median/p95/p99/max and warmup; avoid nanosecond claims below measurement noise.

Open/save/reload assets, compile all affected Blueprints and AnimGraphs, verify factory registration/unregistration, and test a cooked build using existing project packaging procedures. Do not invent a new project target or change packaging configuration outside the plugin as part of this plan. The packaged asset check must prove the default airframe and engine are present and loadable from the plugin's real mount path.

### 14.5 Final review and text integrity

```powershell
git diff --check
git status --short
rg -n 'CurrentThrottle|UWorld\* World|GetRigidParticle_External|GetRichCurveConst' Source/AircraftFlightRuntime
rg -n '22-step|SetI\(InertiaMatrix|Simulate.*World|single.*throttle' FLIGHT_SYSTEM.md LANDING_GEAR_SYSTEM.md
```

Review remaining matches in context; historical notes or GT-only baking are not automatically defects. Verify changed text files retain CRLF, compare the final changed-file list against this task, and leave unrelated pre-existing edits intact. Update this plan's execution status only with work actually completed.

## 15. Stage completion checklist and remaining decision gates

| Gate | Evidence required before marking complete |
| --- | --- |
| Snapshot boundary | No asset/world/material UObject access in the PT call graph; revision/epoch and reuse tests pass |
| Atmosphere | ISA/air-data tests, reproducible/statistically valid turbulence, wind-disabled fast path |
| Aero | Force/moment signs and invariants; residual-vs-station accounting; stall/ground-effect validation |
| Propulsion | All engine archetypes, independent slots, real AB/nozzle state, valid cockpit output, mounted-load tests |
| Mass/fuel | Fuel conservation, correct full tensor/principal frame, solver/gear consistency and no pose/velocity jump |
| Controls | Direct/C*/C*U/simple laws, finite actuator limits, correct feedback signs, no double control torque, stable transitions |
| Integration | Default asset loads/cooks, editor/Blueprint/animation checks, measured performance, user PIE findings and current system docs |

Before implementing native query and mass adapters, resolve any installed-engine API/lifetime uncertainty with focused compile and integration experiments **inside this plugin**. Before claiming Block 50 accuracy, resolve the reference geometry, dry-mass/loadout convention, inertia, engine deck and controller tuning data. Before claiming Vmc/crosswind/landing behavior, obtain the required in-engine conditions and measurements. None of these prerequisites permits silently substituting a monolithic solver, UObject dereferences, invented exact aircraft data, or duplicate legacy pathways.

The finished implementation should be reviewable stage by stage: one authoritative callback, self-contained snapshots, bounded domain state, explicit physical versus arcade semantics, complete engine telemetry, and documented evidence for every released behavior.
