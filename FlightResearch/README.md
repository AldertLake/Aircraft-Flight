# AircraftFlight: Study-Level Aerospace Research & Architecture

## Overview & Vision
The goal of this research initiative is to transition `AircraftFlight` from a lumped-parameter flight model into a **first-principles, study-level aerospace simulation** capable of matching high-fidelity simulators (such as DCS World, MSFS, or X-Plane), while simultaneously retaining **arcade-accessible gameplay** purely through data configuration and modular fallback toggles.

### Core Philosophy: "Study-Level Physics, Data-Driven Arcade Fallbacks"
- **Unified Physics Engine**: We do not write two separate physics engines. The simulation core is engineered to first-principles aerospace equations (wing split stations, aerodynamic control derivatives, thermodynamic engine spools, dynamic center of mass, and atmospheric turbulence).
- **Arcade via Data & Toggles**: When an aircraft uses an arcade configuration, it utilizes high control authority gains, auto-trim, rate assists, and clean fallback toggles (`bUseSimpleRateDemandController`, `bUseSimpleArcadeSpool`, `bIgnoreAsymmetricThrustTorque`, `bEnableAtmosphericWind = false`).
- **No Skeletal Bone Arrays Required for Aero**: Aircraft aerodynamics do **not** require individual skeletal mesh bones or artist-rigged bone arrays for physics. The aerodynamic center, lift, drag, and downwash of wings, horizontal stabilators, and vertical fins are computed analytically from standard bulk parameters ($b, S, \lambda, \Lambda, l_t$).
- **Visuals Follow Physics**: Physics runs authoritatively on the Chaos Physics Thread (`FAircraftPhysicsAsync`). Visual skeletal mesh bones (control surfaces, wheels, fans, nozzles) are animated downstream in `UAircraftAnimConfig` driven directly by the physics state.
- **Universal Fixed-Wing Scope**: This plugin is built for **all aircraft types** (fighters, commercial airliners, general aviation props, multi-engine turboprops, and unmanned aerial vehicles), not only jets. The term "aircraft" is used exclusively throughout all architecture and documentation.

---

## Research Dossiers Index

| Dossier | Title | Primary Physics Scope | Key Benchmark Aircraft |
|---|---|---|---|
| [**01**](01_analytical_aerodynamics_wing_split.md) | **Analytical Multi-Station Aerodynamics** | Bone-free 4-station wing split, natural asymmetric stall & spin entry, differential ground effect, downwash | F-16C, B777-200ER, C172S, MQ-9 |
| [**02**](02_control_surfaces_and_fbw.md) | **Control Surfaces, Derivatives & FBW** | Aerodynamic derivatives ($C_{m\delta}, C_{l\delta}, C_{n\delta}$), actuator slew rates, blowback, $C^*$ FBW law, G/Alpha limiters | F-16C, B777-200ER, C172S, MQ-9 |
| [**03**](03_propulsion_and_engine_physics.md) | **Propulsion & Engine Physics** | Reusable `UAircraftEngineConfig`, non-linear rotor inertia spool, ram drag, turboprop disk theory, piston MAP, P-Factor & gyro | F110-GE-129, GE90, Lycoming IO-360, TPE331 |
| [**04**](04_multi_engine_and_asymmetric_thrust.md) | **Multi-Engine & Asymmetric Thrust** | 3D mount offsets ($\mathbf{r} \times \mathbf{F}$), pitch-thrust coupling, single-engine out (OEI), $V_{\text{mcg}} / V_{\text{mca}}$, differential throttle | F-16C (1), B777 (2), C172S (1), MQ-9 (1) |
| [**05**](05_atmosphere_wind_and_turbulence.md) | **Atmosphere, Relative Wind & Turbulence** | Relative wind vector ($\mathbf{V}_{\text{rel}}$), ISA lapse (0–20 km), wind shear, Dryden stochastic gust filters, crosswind crab | F-16C, B777-200ER, C172S, MQ-9 |
| [**06**](06_weight_balance_and_fuel_burn.md) | **Weight, Dynamic Balance & Fuel Burn** | Multi-tank fuel system, TSFC/BSFC burn rates, dynamic COM migration, Parallel Axis Theorem inertia tensor updates, static margin | F-16C, B777-200ER, C172S, MQ-9 |

---

## Instructions for Deep Search Agent & Researchers

When conducting research to fill out each dossier:
1. **Provide Exact Mathematical Formulations**: Prefer aerospace standard closed-form equations (USAF DATCOM, Roskam, Stevens & Lewis, Nelson). Avoid ambiguous prose where a differential equation or vector cross product is required.
2. **Prioritize Physics-Thread Efficiency**: All equations must be solvable numerically inside Chaos `OnPreSimulate_Internal` at variable substeps ($60\text{ Hz}$ to $240\text{ Hz}$) with zero heap allocations (`no new/malloc`) and zero `UObject` dereferencing.
3. **Populate Real-World Benchmark Tables**: Provide concrete real-world numerical values for the four benchmark aircraft:
   - **F-16C Block 50**: High-performance, fly-by-wire, single-engine, relaxed static stability fighter.
   - **Boeing 777-200ER**: Heavy transport category, dual under-wing turbofans, envelope-protected FBW.
   - **Cessna 172S Skyhawk**: Light general aviation, single piston propeller, reversible cable controls, positive static stability.
   - **MQ-9 Reaper**: Medium-altitude long-endurance turboprop pusher UAV.
4. **Preserve the Arcade Fallback Specification**: Each dossier must maintain its designated fallback toggle and explain the fallback branch behavior for casual players.
