# AircraftFlight: Landing Gear System Architecture & Engineering Guide

## 1. System Overview & Architectural Philosophy

The `AircraftFlight` landing gear system is a high-performance, physically authoritative aircraft ground-mechanics simulation adapted from Epic Games' `ChaosVehiclesPlugin`. It is engineered specifically for fixed-wing aircraft operating across extreme performance envelopes—from slow-speed ramp taxiing to violent carrier arrested landings and high-speed runway rollouts at 150–220+ knots.

```
+-----------------------------------------------------------------------------------+
|                                   GAME THREAD                                     |
|                                                                                   |
|  UAircraftComponent                                                               |
|    * Owns FAircraftWheelSetup[] & FAircraftAntiRollPair[] configs                 |
|    * Manages PhysicsAsset lifecycle & mesh fixup (FixupSkeletalMesh)              |
|    * Replicates AircraftSystemsOutput (containing GearWheelsOutput[])             |
|    * Produces FAircraftAsyncInput every game frame                                |
|    * Consumes FAircraftAsyncOutput every game frame                               |
+----------------------------------------+------------------------------------------+
                                         |
                       Async Input / Output Buffers (Chaos)
                                         |
+----------------------------------------v------------------------------------------+
|                              CHAOS PHYSICS THREAD                                 |
|                                                                                   |
|  FAircraftPhysicsAsync (TSimCallbackObject)                                       |
|    * Runs inside Chaos solver substeps (OnPreSimulate_Internal)                   |
|    * Filters & shapes ground steering & hydraulic toe/parking brakes              |
|    * Resolves ground support ratio & dynamically scales flight yaw damping        |
|    |                                                                              |
|    +---> FAircraftGearSimulation                                                  |
|            1. CaptureWheelState()         (RigidParticle kinematics & velocities) |
|            2. PerformSuspensionTraces()   (Raycast / Spherecast scene queries)    |
|            3. ApplySuspensionForces()     (Native Chaos Constraints / Direct)     |
|            4. ProcessSteering()           (Speed-attenuated ground steering)      |
|            5. ApplyWheelFrictionForces()  (Longitudinal, lateral, anti-skid, spin)|
|            6. FillOutput()                (Copies transient state to GT buffer)   |
+-----------------------------------------------------------------------------------+
```

### Why a Dedicated Aircraft Ground System?
Standard vehicle physics models designed for automobiles fail when applied to aviation:
1. **Separation of Flight and Ground Yaw Authority**: In cars, steering is always active. On an aircraft, aerodynamic rudder forces and mechanical nosewheel steering operate simultaneously during takeoff and landing. Without a dynamic load-bearing handoff (`GroundSupportRatio`), the flight controller's yaw damping fights mechanical steering, inducing violent ground loops or oscillation.
2. **Extreme Touchdown Velocities**: Aircraft touch down with high vertical sink rates ($>3\text{ m/s}$) combined with high forward ground speeds ($>75\text{ m/s}$). Explicit spring-damper integrations without native solver constraints or progressive hard stops either explode ($>40\text{G}$ spring spikes) or tunnel through runway geometry.
3. **Differential Braking & Independent Toe Circuits**: Aircraft use left and right toe brakes for directional control, steering, and stopping, in addition to a separate latched parking brake.
4. **Moving Platform Kinematics**: Aircraft frequently operate from dynamic aircraft carriers or moving elevators. Wheel velocity calculations must sample relative motion at the contact patch against dynamic support bodies (`Chaos::FKinematicGeometryParticleHandle` and `Chaos::FPBDRigidParticleHandle`).
5. **Thread Safety & Zero Garbage Collection**: The entire simulation runs on the Chaos Physics Thread inside `FAircraftPhysicsAsync`. All data structures are plain `USTRUCT`s or raw C++ structs. No `UObject` dereferencing, asset lookups, or memory allocations occur during the physics tick.

---

## 2. Core Architecture & Module Data Flow

### Class Hierarchy and Ownership

| Class / Structure | Thread Ownership | Location | Role & Responsibility |
|---|---|---|---|
| `UAircraftComponent` | Game Thread | `Public/AircraftComponent.h` | Configuration holder, component lifecycle (`OnCreatePhysicsState`), Physics Asset repair, mesh body configuration, and animation output preparation (`CalculateGearWheelsOutput()`). |
| `FAircraftPhysicsAsync` | Physics Thread | `Public/AircraftComponent.h`<br>`Private/PhysicsThread.cpp` | Authoritative Chaos async simulation callback (`Chaos::TSimCallbackObject`). Owns flight aerodynamics, gravity, input rate limiting, and simulation dispatch. |
| `FAircraftGearSimulation` | Physics Thread | `Public/AircraftGearSystem.h`<br>`Private/AircraftGearSystem.cpp` | The core landing gear simulation engine. Created on Game Thread, moved to and executed exclusively on the Physics Thread. |
| `FAnimNode_GearController` | Anim / Worker | `Public/AircraftAnimationInstance.h`<br>`Private/AircraftAnimationInstance.cpp` | Evaluates skeletal bone transforms (Pitch for roll, Yaw for steering, Local Z/Axis for suspension translation) inside the Animation Blueprint pipeline. |
| `FAircraftWheelConfig` | Shared (Data) | `Public/AircraftGearSystem.h` | Plain configuration struct containing physical dimensions, friction coefficients, steering limits, brake torques, and suspension rates. |
| `FAircraftWheelSetup` | Shared (Data) | `Public/AircraftGearSystem.h` | Maps a `FAircraftWheelConfig` to a specific skeletal mesh bone (`FName BoneName`) with an optional positional offset. |
| `FGearWheelRuntimeState` | Physics Thread | `Public/AircraftGearSystem.h` | Transient per-wheel simulation state (angular velocity, contact hits, compression, friction output, trace data). |
| `FWheelResultOutput` | PT $\rightarrow$ GT Buffer | `Public/AircraftGearSystem.h` | Thread-safe per-wheel output payload copied to `FGearResultOutput`. |
| `FGearWheelOutput` | Game / Anim Thread | `Public/AircraftGearSystem.h` | Final consolidated, animation-ready struct exposed to Blueprints and the animation proxy. Replicated to network clients. |

---

## 3. Chaos Vehicles Source Mapping

The gear system directly adapts and streamlines the battle-tested mechanics from Epic's `ChaosVehiclesPlugin`. Below is the architectural and source-level cross-reference:

| Epic Chaos Vehicles Source | AircraftFlight Implementation | Adaptation & Differences |
|---|---|---|
| `ChaosWheeledVehicleMovementComponent.cpp` (lines 1218–1244) | `FAircraftGearSimulation::FixupSkeletalMesh` | **Physics Body Isolation**: Queries each wheel bone in `UPhysicsAsset`, disables physics simulation, ignores all collision channels, and terminates existing PhysX/Chaos joints so wheel bodies cannot pull the fuselage. |
| `ChaosWheeledVehicleMovementComponent.cpp` (lines 1249–1277) | `FAircraftGearSimulation::FixupSkeletalMesh` | **Native Constraint Creation**: Creates `FPhysicsConstraintHandle` via `FPhysicsInterface::CreateSuspension(Chassis, LocalWheel)` and initializes `Chaos::FSuspensionConstraint` parameters (stiffness, damping, min/max limits). |
| `ChaosWheeledVehicleMovementComponent.cpp` (lines 791, 1284) | `FAircraftGearSimulation::FixupSkeletalMesh` & `UAircraftComponent::SetMesh` | **Local Space Kinematics**: Sets `Mesh->bLocalSpaceKinematics = true` and `KinematicBonesUpdateType = SkipSimulatingBones` to prevent 1-frame velocity lag detachment of wheel bones. |
| `ChaosWheeledVehicleMovementComponent.cpp` (lines 605–640) | `FAircraftGearSimulation::ApplySuspensionForces` | **Constraint Target Updates**: In `NativeChaosConstraint` mode, passes target contact position and normal to `Solver->SetSuspensionTarget(Constraint, TargetPos, Normal, bInContact, HitProxy)`. |
| `ChaosWheeledVehicleMovementComponent.cpp` (line 688) | `FAircraftGearSimulation::ApplySuspensionForces` | **In-Air Target**: When airborne (`!bInContact`), sets suspension constraint target to full droop (`LocalRestPosition + SuspensionAxis * SuspensionMaxDrop`). |
| `ChaosWheeledVehicleMovementComponent.cpp` (lines 705–715) | `FAircraftGearSimulation::ApplySuspensionForces` | **Anti-Roll Bar Formulation**: Calculates load differential between paired wheels: `(LoadA - LoadB) * RollbarScaling` and applies equal and opposite vertical forces at wheel positions. |
| `ChaosWheeledVehicleMovementComponent.cpp` (lines 733–741) | `AircraftGearMath::DefaultSteeringScale` & `FAircraftGearSimulation::ProcessSteering` | **Speed-Dependent Steering**: Attenuates maximum nosewheel steering angle as forward ground speed increases (100% at rest, 80% at 20 mph, 40% at 60 mph, 30% at 120+ mph). |
| `FVehicleInputRateConfig` (RiseRate / FallRate) | `AircraftGearMath::RateLimitInput` & `FAircraftGearSimulation::ProcessSteering` | **Actuator Smoothing**: Limits rate of change of steering and hydraulic braking commands with asymmetric rise and fall rates. |
| `VehicleUtility::CalculateSlipAngle` | `AircraftGearMath.h` & `FAircraftGearSimulation::ApplyWheelFrictionForces` | **Tire Slip Angle**: Computes $\alpha = \text{atan2}(v_{\text{lateral}}, v_{\text{longitudinal}})$ in the contact plane. |
| `WheelSystem.cpp` (lines 150, 164) | `AircraftGearMath::StoppingForceMagnitude` & `FAircraftGearSimulation::ApplyWheelFrictionForces` | **Low-Speed Stopping Clamp**: Prevents numerical jitter/chatter during taxi stops by capping friction forces to the exact momentum-stopping threshold ($F_{\text{stop}} = M_{\text{wheel}} \cdot 0.4 \cdot v / \Delta t$). |
| `WheelSystem.cpp` (lines 157, 161) | `FAircraftGearSimulation::ApplyWheelFrictionForces` | **Cornering Force Calculation**: Evaluates linear cornering stiffness ($F_{\text{lat}} = \alpha \cdot K_{\text{cornering}}$) or samples `LateralSlipGraph` curve. |
| `ChaosWheeledVehicleMovementComponent.cpp` (lines 2874–2878) | `FAircraftGearSimulation::ApplySuspensionForces` | **Visual Suspension Smoothing**: Applies low-pass filter to `SmoothedSuspensionOffset` for animation rendering without adding physics lag. |
| `AnimNode_WheelController.cpp` | `FAnimNode_GearController::EvaluateSkeletalControl_AnyThread` | **Bone Evaluation**: Reads `FGearWheelOutput` from the animation proxy, converting component space to bone space, adding Pitch (spin), Yaw (steer), and LocationOffset (suspension stroke). |

---

## 4. Execution Lifecycle & Thread Boundaries

The lifecycle is divided into four distinct phases across threads:

```mermaid
sequenceDiagram
    autonumber
    participant GT as Game Thread (UAircraftComponent)
    participant Solver as Chaos Physics Solver
    participant PT as Physics Thread (FAircraftPhysicsAsync)
    participant Sim as FAircraftGearSimulation
    participant Anim as Worker / Anim Thread (FAnimNode_GearController)

    Note over GT,Sim: Initialization Phase (BeginPlay / OnCreatePhysicsState)
    GT->>Sim: Initialize(Setups, AntiRollPairs, Mesh)
    GT->>Sim: FixupSkeletalMesh(Mesh)
    Note over Sim: Disables wheel collision, tears joint constraints, creates Chaos FSuspensionConstraint handles

    Note over GT,Anim: Simulation Frame Loop
    GT->>PT: SendDataToPhysicsThread() [AsyncInput]
    Note over PT: OnPreSimulate_Internal(Substep Dt)
    PT->>PT: RateLimitInput (Steering & Hydraulic Toe Brakes)
    PT->>Sim: Simulate(Dt, GearFBWCommand, RigidParticle, World)
    Sim->>Sim: CaptureWheelState (World/Local velocity + COM angular rate)
    Sim->>Sim: PerformSuspensionTraces (Ray/Spherecast + Overlap recovery)
    Sim->>Sim: ApplySuspensionForces (Native Constraint target / Direct force + Anti-roll)
    Sim->>Sim: ProcessSteering (Speed attenuation + Actuator rate)
    Sim->>Sim: ApplyWheelFrictionForces (Long/Lat slip, Anti-skid limit, Friction circle, Spin)
    Sim->>PT: FillOutput(GearResultOutput)
    PT->>PT: Compute GroundSupportRatio & Scale GroundYawDamper
    PT-->>GT: PopOutputData_External() [AsyncOutput]
    GT->>GT: CalculateGearWheelsOutput() -> AircraftSystemsOutput.GearWheelsOutput
    GT-->>Anim: Copied to FAircraftAnimationInstanceProxy via PreUpdate()
    Anim->>Anim: FAnimNode_GearController::EvaluateSkeletalControl_AnyThread()
    Note over Anim: Applies Pitch (spin), Yaw (steer), Translation (stroke)
```

---

## 5. Mathematical Formulations & Physical Equations

All core landing gear mathematics are implemented in header-only, unit-tested functions inside [`AircraftGearMath.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftGearMath.h).

### 5.1 Scene Query Trace Geometry
Suspension traces query ground geometry along the wheel's configured `SuspensionAxis` ($\mathbf{d}_{\text{down}}$). Raycasts and spherecasts share identical reachable ground extents:

$$\mathbf{p}_{\text{start}} = \mathbf{p}_{\text{rest}} - \mathbf{d}_{\text{down}} \cdot \left( \text{MaxRaise} + \text{SafetyMargin} + [\text{Radius if Spherecast else } 0] \right)$$

$$\mathbf{p}_{\text{end}} = \mathbf{p}_{\text{rest}} + \mathbf{d}_{\text{down}} \cdot \left( \text{MaxDrop} + [\text{Radius if Raycast else } 0] \right)$$

When using `DirectForce` suspension, the trace start is dynamically raised to at least the chassis Center of Mass projection to prevent thin collision tunneling:

$$\text{DirectRaise} = \max\left(\text{MaxRaise}, (\mathbf{p}_{\text{rest}} - \mathbf{p}_{\text{COM}}) \cdot \mathbf{d}_{\text{down}}\right)$$

If an initial sweep starts overlapped (`bStartPenetrating == true`), a recovery retry is executed from an offset position:

$$\mathbf{p}_{\text{retry}} = \mathbf{p}_{\text{start}} - \mathbf{d}_{\text{down}} \cdot \left( \text{PenetrationDepth} + \max(1.0\text{ cm}, \text{SafetyMargin}) \right)$$

### 5.2 Wheel Center & Suspension Displacement
The wheel center $\mathbf{p}_{\text{center}}$ is reconstructed from the trace hit:

$$\mathbf{p}_{\text{center}} = \begin{cases} \mathbf{p}_{\text{HitLocation}} & \text{if Spherecast} \\ \mathbf{p}_{\text{ImpactPoint}} - \mathbf{d}_{\text{down}} \cdot \text{Radius} & \text{if Raycast} \end{cases}$$

Suspension displacement from rest along the strut axis:

$$x_{\text{disp}} = (\mathbf{p}_{\text{rest}} - \mathbf{p}_{\text{center}}) \cdot \mathbf{d}_{\text{down}}$$

Normalized suspension compression ratio $C \in [0, 1]$ ($0 = \text{full droop}, 1 = \text{full bump}$):

$$C = \frac{x_{\text{disp}} + \text{MaxDrop}}{\text{MaxRaise} + \text{MaxDrop}}$$

### 5.3 Suspension Spring & Damping Forces
Spring force is evaluated along $-\mathbf{d}_{\text{down}}$:

$$F_{\text{spring}} = \max\left(0, (x_{\text{disp}} + \text{MaxDrop}) \cdot k_{\text{stiffness}} + v_{\text{comp}} \cdot c_{\text{damping}}\right)$$

Where the critical damping coefficient $c_{\text{damping}}$ is:

$$c_{\text{damping}} = 0.2 \cdot \zeta \cdot \sqrt{k_{\text{N/cm}} \cdot M_{\text{sprung}}}$$

*(Here $\zeta = \text{SuspensionDampingRatio}$, $k_{\text{N/cm}} = \text{SpringRate}$, and $M_{\text{sprung}}$ is the wheel's allocated sprung mass in kg).*

#### Contact Velocity Seeding
To eliminate catastrophic damping spikes upon initial wheel touchdown, compression velocity $v_{\text{comp}}$ is calculated directly from rigid body contact velocity rather than stale position derivatives:

$$v_{\text{comp}} = \frac{\mathbf{v}_{\text{rel}} \cdot \mathbf{n}_{\text{contact}}}{\mathbf{n}_{\text{contact}} \cdot \mathbf{d}_{\text{down}}}$$

On subsequent frames of continuous contact, the derivative $\frac{\Delta x}{\Delta t}$ is used.

#### Direct-Force Progressive Hard Stop
In fallback `DirectForce` mode (lacking native solver constraint boundaries), overtravel past $\text{MaxRaise}$ activates a load-bearing barrier:

$$k_{\text{stop}} = \max\left(k_{\text{stiffness}}, \frac{F_{\text{resting}}}{1.0\text{ cm}}\right)$$

$$F_{\text{hardstop}} = \max(F_{\text{spring}}, F_{\text{resting}}) + x_{\text{penetration}} \cdot k_{\text{stop}} + v_{\text{speed}} \cdot c_{\text{stop}}$$

This ensures heavy aircraft cannot sink through the runway even under extreme vertical landing impacts.

### 5.4 Sprung Mass Distribution Equilibrium
The system solves for static wheel loads by finding non-negative masses $m_i$ satisfying total mass conservation and dual-axis moment balance about the Center of Mass:

$$\sum_{i=1}^{N} m_i = M_{\text{total}}, \quad \sum_{i=1}^{N} m_i (\mathbf{p}_i - \mathbf{p}_{\text{COM}})_{XY} = \mathbf{0}$$

- **2 Wheels**: Exact 1D lever arm solution.
- **3 Wheels**: Exact 2D linear system inversion via barycentric equilibrium.
- **4+ Wheels**: Solved via minimum-variance optimization ($\min \sum m_i^2$). If the unconstrained solution yields negative loads near corners, it averages all feasible support triangles within the convex hull.

### 5.5 Anti-Roll Bar Coupling
For each configured pair of wheels $(A, B)$ linked across an axle:

$$F_{\text{antiroll}} = (F_{\text{load}, A} - F_{\text{load}, B}) \cdot \text{RollbarScaling}$$

$F_{\text{antiroll}}$ is added to Wheel $A$ along the vehicle up-axis and subtracted from Wheel $B$, producing pure roll-resisting torque without altering total vertical support.

### 5.6 Ground Frame Construction
To properly resolve longitudinal and lateral forces across sloped runways and carrier decks, an orthonormal ground contact frame is derived matching Chaos Vehicles:

$$\mathbf{f}_{\text{ground}} = \frac{\mathbf{r}_{\text{vehicle}} \times \mathbf{n}_{\text{contact}}}{\|\mathbf{r}_{\text{vehicle}} \times \mathbf{n}_{\text{contact}}\|}, \quad \mathbf{r}_{\text{ground}} = \mathbf{n}_{\text{contact}} \times \mathbf{f}_{\text{ground}}$$

### 5.7 Tire Friction, Braking & Anti-Skid Protection

#### Available Grip
Tire grip scales with dynamic suspension load and surface physical material friction:

$$F_{\text{grip}} = F_{\text{load}} \cdot \mu_{\text{friction}} \cdot \mu_{\text{material}}$$

Where $F_{\text{load}} = \text{Lerp}(F_{\text{resting}}, F_{\text{spring}}, \text{WheelLoadRatio})$.

#### Longitudinal Braking & Rolling Resistance
- **Rolling Resistance**: $F_{\text{roll}} = 0.015 \cdot F_{\text{load}}$
- **Commanded Brake Force**: $F_{\text{brake}} = \frac{P_{\text{brake}} \cdot \text{MaxBrakeTorque}}{R_{\text{wheel}}}$
- **Stopping Force Clamp**: $F_{\text{long}} = -\text{sgn}(v_x) \cdot \min(F_{\text{brake}}, F_{\text{stop}})$

#### Lateral Cornering Force
Side-slip angle $\alpha = \text{atan2}(v_y, |v_x|)$.
Linear cornering force:

$$F_{\text{lat}} = -\text{sgn}(v_y) \cdot \min(\alpha \cdot K_{\text{cornering}}, F_{\text{lat, stop}})$$

*(For unsteered main wheels at taxi speeds $< 30\text{ knots}$, cornering stiffness is automatically scaled down by up to 65% scrub compliance to allow the tail to swing smoothly during sharp turns).*

#### Anti-Skid System (Aircraft ABS)
Active when $v_x \ge \text{AntiSkidMinimumSpeedKnots}$ (default 10 knots). When combined demand exceeds available grip, anti-skid releases **longitudinal braking only**, preserving full lateral cornering authority for directional steering:

$$F_{\text{long, allowed}} = \sqrt{\max\left(0, (0.98 \cdot F_{\text{grip}})^2 - F_{\text{lat}}^2\right)}$$

$$F_{\text{long}} = \text{sgn}(F_{\text{long}}) \cdot \min(|F_{\text{long}}|, F_{\text{long, allowed}})$$

#### Friction Circle (Combined Slip)
Any remaining demand exceeding total tire grip applies the configured `SideSlipModifier` skid retention:

$$\text{Scale} = \frac{F_{\text{grip}}}{\sqrt{F_{\text{long}}^2 + F_{\text{lat}}^2}} \cdot \text{SideSlipModifier}$$

### 5.8 Wheel Kinematics & Animation Output
Physical angular velocity integrates freely or decays when locked:

$$\omega_{\text{free}} = \frac{v_x}{R_{\text{wheel}}}$$

$$\theta_{\text{pos}} = \text{WrapAngle}(\theta_{\text{pos}} + \omega \cdot \Delta t)$$

Animation outputs prepared for `FAnimNode_GearController`:
- **Wheel RPM**: $\text{RPM} = -\omega \cdot \frac{30}{\pi}$
- **Rotation Offset**: $\text{Pitch} = -\text{Degrees}(\theta_{\text{pos}})$, $\text{Yaw} = \text{SteeringAngle}$, $\text{Roll} = 0.0$
- **Location Offset**: $\Delta \mathbf{p} = -\mathbf{d}_{\text{down}} \cdot x_{\text{disp}}$

### 5.9 Ground Support Ratio & Flight Controller Handoff
To prevent the flight controller's yaw damping from resisting nosewheel ground steering, the fraction of expected static load supported by clean contacts is computed:

$$\text{GroundSupportRatio} = \frac{\sum_{\text{clean}} F_{\text{resting}, i}}{\sum_{\text{all}} F_{\text{resting}, i}}$$

$$\text{TargetYawDamperScale} = 1.0 - \text{GroundSupportRatio}$$

The flight yaw rate damper scales down smoothly as weight settles onto the gear ($1.0 \rightarrow 0.0$), restoring directional control entirely to the landing gear steering and toe brakes.

---

## 6. Units & Coordinate Systems

All internal physical equations strictly adhere to standard SI units before applying forces to Chaos rigid particles:

| Property | Interface Unit (Blueprint / Asset) | Internal Math Unit | Chaos / Engine Unit | Conversion Factor |
|---|---|---|---|---|
| Wheel Radius / Offsets | Centimeters ($\text{cm}$) | Centimeters ($\text{cm}$) | Centimeters ($\text{cm}$) | $1.0$ |
| Vehicle / Wheel Velocities | Knots or $\text{cm/s}$ | $\text{cm/s}$ and $\text{m/s}$ | $\text{cm/s}$ | $1\text{ knot} = 51.4444\text{ cm/s}$ |
| Angular Velocities | Degrees/s ($\text{deg/s}$) | Radians/s ($\text{rad/s}$) | Radians/s ($\text{rad/s}$) | $\text{rad} = \text{deg} \cdot \frac{\pi}{180}$ |
| Wheel Rotation (Visual) | RPM | Radians/s | Degrees (Rotator Pitch) | $\text{RPM} = -\omega \cdot \frac{30}{\pi}$ |
| Spring Rate / Stiffness | $\text{N/cm}$ (Authored) | $\text{N/cm}$ ($100\text{ N/m}$) | $\text{N/cm}$ | $\text{N/m} = \text{Rate} \times 100$ |
| Linear Forces | Newtons ($\text{N}$) | Newtons ($\text{N}$) | $\text{kg}\cdot\text{cm/s}^2$ | $\text{Chaos Force} = \text{N} \times 100$ |
| Applied Brake Torque | Newton-meters ($\text{N}\cdot\text{m}$) | $\text{N}\cdot\text{m}$ | $\text{kg}\cdot\text{cm}^2/\text{s}^2$ | $\text{Chaos Torque} = \text{N}\cdot\text{m} \times 10000$ |
| Gravity Acceleration | $\text{m/s}^2$ | $\text{m/s}^2$ | $\text{cm/s}^2$ | $\text{Chaos Gravity} = g \times 100$ |

### Coordinate Axes & Sign Conventions
- **Chassis Body Space**: $+X$ Forward, $+Y$ Right, $+Z$ Up.
- **Suspension Axis**: Default $(0, 0, -1)$ pointing downwards toward the ground.
- **Steering Angle**: $+1.0$ Command $\rightarrow$ Positive Yaw (steers nose right).
- **Toe Brakes**: Unsigned $[0.0, 1.0]$. $0.0 = \text{released}$, $1.0 = \text{maximum brake torque}$.
- **Wheel Spin Animation**: Negative pitch rotator represents forward roll, ensuring standard Unreal skeletal wheel bones rotate forward without inversion.

---

## 7. Complete Configuration Reference

### 7.1 `FAircraftWheelConfig`

Declared in [`AircraftGearSystem.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftGearSystem.h):

```cpp
struct FAircraftWheelConfig
{
    // Dimensions
    float WheelRadius = 32.0f;                       // cm

    // Friction & Grip
    float CorneringStiffness = 1000.0f;               // Scales lateral turning resistance
    float FrictionForceMultiplier = 2.0f;             // Multiplier on total tire grip
    float SideSlipModifier = 0.8f;                    // Grip retention [0..1] when skidding
    float SlipThreshold = 20.0f;                      // Longitudinal slip % for telemetry/VFX
    float SkidThreshold = 20.0f;                      // Lateral slip angle (deg) for telemetry/VFX
    FRuntimeFloatCurve LateralSlipGraph;              // Optional custom grip curve

    // Ground Steering
    float MaxSteeringAngleDegrees = 50.0f;            // Maximum deflection in degrees
    bool bAffectedBySteering = false;                 // True for nose/tail wheel only
    FRuntimeFloatCurve SteeringSpeedCurve;            // Forward speed (cm/s) vs authority fraction [0..1]
    float SteeringRateDegreesPerSecond = 120.0f;      // Actuator speed (0 = instantaneous)

    // Braking & Anti-Skid
    float MaxBrakeTorque = 1500.0f;                   // Maximum brake strength in Nm
    bool bAffectedByBrake = true;                     // Receives hydraulic/parking brake
    EGearBrakeSide BrakeSide = EGearBrakeSide::Both;  // Left, Right, or Both
    bool bAntiSkidEnabled = false;                    // Aircraft anti-skid protection (ABS)
    float AntiSkidMinimumSpeedKnots = 10.0f;          // Cutout speed below which wheels can lock

    // Suspension
    FVector SuspensionAxis = FVector(0.0f, 0.0f, -1.0f); // Extension direction
    FVector SuspensionForceOffset = FVector::ZeroVector;  // Force application offset
    float SuspensionMaxRaise = 10.0f;                 // Upward stroke limit (cm)
    float SuspensionMaxDrop = 10.0f;                  // Downward droop limit (cm)
    float SpringRate = 500.0f;                        // Stiffness in N/cm
    float SuspensionDampingRatio = 0.5f;              // Damping ratio [0..1] (0.5 = 50% critical)
    float WheelLoadRatio = 0.5f;                      // Grip load following factor [0..1]
    float RaycastSafetyMargin = 25.0f;                // Overhead query buffer (cm)
    EAircraftSuspensionMode SuspensionMode = EAircraftSuspensionMode::NativeChaosConstraint;
    EGearSweepShape SweepShape = EGearSweepShape::Spherecast;
    EGearSweepType SweepType = EGearSweepType::SimpleSweep;
    float SuspensionSmoothing = 0.0f;                 // Visual low-pass filter (0 = immediate)
};
```

### 7.2 `FAircraftWheelSetup`
Maps configuration data to a skeleton bone:
- `FAircraftWheelConfig WheelConfig`: Settings block described above.
- `FName BoneName`: Skeletal bone target. Must exist in skeleton and must **not** resolve to the dynamic root physics body.
- `FVector PositionOffset`: Slot-specific offset added to bone rest position.

### 7.3 `FAircraftAntiRollPair`
Couples two wheel bones across an axle:
- `FName PairName`: Debug / diagnostic identifier.
- `FName FirstWheelBone`: First wheel bone name.
- `FName SecondWheelBone`: Opposite wheel bone name.
- `float RollbarScaling`: Anti-roll stiffness factor $[0.0, 1.0]$ (default 0.15).

### 7.4 `FGearControlSettings`
Physics-thread input rate filtering:
- `float SteeringRiseRate`: Max steering input increase per second (default 2.5).
- `float SteeringFallRate`: Max steering input return per second (default 5.0).
- `float SteeringResponseExponent`: Signed power shaping exponent (default 2.0).
- `float WheelBrakeApplicationRate`: Brake pressure rise per second (default 6.0).
- `float WheelBrakeReleaseRate`: Brake pressure release per second (default 10.0).

---

## 8. Multi-Role & Heavy Aircraft Tuning Guide

### Common Aircraft Archetypes

| Parameter | Light / Trainer (1,500 kg) | High-Performance Aircraft (15,000–25,000 kg) | Heavy Transport / Bomber (75,000+ kg) |
|---|---|---|---|
| `WheelRadius` | $18–25\text{ cm}$ | $30–42\text{ cm}$ | $45–65\text{ cm}$ |
| `SuspensionMaxRaise` | $12–15\text{ cm}$ | $18–25\text{ cm}$ | $30–45\text{ cm}$ |
| `SuspensionMaxDrop` | $12–15\text{ cm}$ | $18–25\text{ cm}$ | $30–45\text{ cm}$ |
| `SpringRate` | $250–350\text{ N/cm}$ | $2,000–3,500\text{ N/cm}$ | $8,000–16,000\text{ N/cm}$ |
| `SuspensionDampingRatio` | $0.4–0.5$ | $0.55–0.70$ | $0.65–0.80$ |
| `MaxBrakeTorque` | $800–1,500\text{ Nm}$ | $6,000–12,000\text{ Nm}$ | $25,000–60,000\text{ Nm}$ |
| `CorneringStiffness` | $600–900$ | $1,200–2,000$ | $3,000–6,000$ |
| `RollbarScaling` | $0.10$ | $0.20–0.35$ | $0.40–0.60$ |
| `bAntiSkidEnabled` | Optional | **Enabled** | **Enabled** |
| `SuspensionMode` | `NativeChaosConstraint` | `NativeChaosConstraint` | `NativeChaosConstraint` |

### Tuning Rules for Heavy Touchdowns ($>150\text{ knots}$)
1. **Never Under-Spring High-Mass Aircraft**: Ensure resting compression does not exceed 30% of total travel ($x_{\text{rest}} \approx \frac{M_{\text{sprung}} \cdot g}{k_{\text{stiffness}} \cdot 100}$). If an aircraft bottoms out upon touchdown, increase `SpringRate` before touching damping.
2. **Spherecast vs Raycast**: Always use `EGearSweepShape::Spherecast` for main gear. Raycasts drop into polygon seams, causing 1-frame displacement spikes that trigger false bottoming-out.
3. **Preventing Bouncing (Porpoising)**: Increase `SuspensionDampingRatio` to $0.65–0.75$. Ensure `WheelLoadRatio` is set to $0.5–0.7$ so tire friction tracks dynamic compression rather than static weight.
4. **Tire Scrub on Landing**: If the nose violently jerks when the main gear touches down in a crosswind, verify `GroundSupportRatio` is working and check that `SteeringSpeedCurve` attenuates nosewheel steering to $\le 0.3$ at landing speeds.

---

## 9. Diagnostic Telemetry, Canvas HUD & Debugging

The landing gear system includes real-time telemetry rendering and headless diagnostic snapshot logging built into `AircraftDebugger.cpp`.

```
+-----------------------------------------------------------------------------------+
|                           LANDING GEAR TELEMETRY HUD                              |
+-----------------------------------------------------------------------------------+
| [ GEAR OVERVIEW ]                                                                 |
| Weight on Wheels:        ON GROUND (3 wheels)                                     |
| Gear Deployment:         DEPLOYED                                                 |
| Clean Ground Support:    100%                                                     |
| Suspension Load:         196,133 N (100% Weight)                                  |
| Tire Reference Load:     196,133 N                                                |
| Applied Steering:        +0.0%                                                    |
| Brake App L / R:         0.0% / 0.0% | Park: OFF                                  |
|                                                                                   |
| [ WHEEL 0: Nose_Wheel ]                                                           |
| Contact State:           CONTACT (Ground)                                         |
| Strut Offset:            -4.2 cm (Rate: 29%)                                      |
| Stroke Limits:           Drop: -15.0 | Raise: +15.0 cm                            |
| Spring / Tire Load:      39,226 / 39,226 N                                        |
| Steering Scale:          1.00                                                     |
| Steer / RPM:             +0.0 / +0.0 deg | 0 RPM                                  |
| Brake / Torque:          BOTH/MAX / 0.0% | 0 Nm                                   |
| Slip / Friction:         Slip: 0.0 deg                                            |
|                                                                                   |
| [ WHEEL 1: Main_Wheel_L ]                                                         |
| Contact State:           CONTACT (Ground)                                         |
| Strut Offset:            -5.8 cm (Rate: 35%)                                      |
| Spring / Tire Load:      78,453 / 78,453 N                                        |
| Brake / Torque:          LEFT / 0.0% | 0 Nm                                       |
+-----------------------------------------------------------------------------------+
```

### Activating Diagnostics
- **In-Game Canvas Debugger**: Set `bEnableDebugMode = true` on `UAircraftComponent`. The debugger renders three responsive panels: Flight Dynamics, Landing Gear Telemetry, and Simulated Body & Mass.
- **Log Periodic Snapshots**: Set `bLogDiagnosticSnapshots = true` and configure `DiagnosticSnapshotInterval` (seconds). Outputs complete telemetry dumps to `LogJetFlightDiagnostics`.
- **Headless Snapshots in Code**: Call `Component->BuildDiagnosticSnapshot()` or inspect `Component->BuildDiagnosticModel()`.

---

## 10. Automation Test Suite

The landing gear system is verified by a suite of automated unit and integration tests located in [`Source/AircraftFlightRuntime/Private/Tests/AircraftGearTests.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/Tests/AircraftGearTests.cpp):

| Test Command / Path | Verification Scope |
|---|---|
| `AircraftFlight.Gear.SceneQueries` | Real Chaos physics world scene queries, raycast/spherecast floor collision, penetration recovery retry, channel response filtering. |
| `AircraftFlight.Gear.TraceGeometry` | Raycast and spherecast start/end calculations, safety margins, strut rake invariance, direct trace COM elevation. |
| `AircraftFlight.Gear.SpringAndContactVelocity` | Spring force, critical damping coefficients, rebound upward pull prevention, direct hardstop barrier under heavy loads. |
| `AircraftFlight.Gear.SprungMassEquilibrium` | Dual-axis Center of Mass moment equilibrium, 2-wheel, 3-wheel, and 4-wheel asymmetric sprung mass distribution. |
| `AircraftFlight.Gear.AntiRollTopology` | Anti-roll pair resolution by bone name, duplicate bone rejection, self-coupling rejection, scaling clamping. |
| `AircraftFlight.Gear.BrakingAndSteeringMath` | Low-speed stopping force clamp, friction circle vector clipping, anti-skid directional preservation, speed curves. |
| `AircraftFlight.Gear.GroundControlInputs` | Component setters for combined/differential/parking brakes, rate limiters, signed response shaping. |
| `AircraftFlight.Gear.FallbackGroundContact` | Supporting contact normal validation, ground support ratio calculation, flight yaw damper scaling. |
| `AircraftFlight.Gear.WheelKinematicsAndAnimation` | Angular velocity rad/s to RPM conversion, wrapped rotation accumulation, rigid-body angular velocity at wheel centers. |
| `AircraftFlight.Gear.AnimationOutputPreparation` | `CalculateGearWheelsOutput()` ordering, missing wheel invalidation, non-finite physics value sanitization. |
| `AircraftFlight.Gear.DiagnosticModel` | Headless diagnostic model population, total spring load summation, stroke bottoming-out detection. |

### Running the Tests
In Unreal Editor:
1. Open **Tools** $\rightarrow$ **Session Frontend**.
2. Select the **Automation** tab.
3. Filter by `AircraftFlight.Gear`.
4. Click **Run Tests**.

---

## 11. Resolved Historical Defects & Architectural Pitfalls

When modifying or extending the gear system, be aware of these historical defects and their architectural solutions:

### 1. The ~41G "Sky Launch" Bug (Spring Explosion)
- **Symptom**: On initial ground contact, the aircraft launched hundreds of meters into the sky.
- **Root Cause**: Suspension pre-compression was calculated from full suspension droop rather than the authored rest stance, combined with calculating damping from stale frame position deltas ($v = \frac{\Delta x}{\Delta t}$ on the first frame of contact was huge).
- **Resolution**: Static equilibrium resting force ($F_{\text{resting}} = M_{\text{sprung}} \cdot g$) was established as the baseline. Contact compression velocity on initial touchdown is now derived directly from contact velocity ($\mathbf{v}_{\text{rel}} \cdot \mathbf{n}$), eliminating first-frame damping spikes.

### 2. Sinking Fuselage & Wheel Bone Detachment
- **Symptom**: Aircraft chassis sank through the runway or floated, and wheel bones detached from struts when moving.
- **Root Cause**: Scene queries and offsets were calculated in world space rather than chassis body space. Torque moment arms were calculated about the root bone instead of the true Center of Mass (`RigidParticle->CenterOfMass()`).
- **Resolution**: All rest positions, strut axes, and hit points are transformed to and from local chassis root space. All torques and surface velocities are referenced to the solver particle's Center of Mass.

### 3. Kinematic Particle Solver Crash / `RigidParticle is null`
- **Symptom**: Crash or slow-motion drift; output log reported `RigidParticle is null`.
- **Root Cause**: In `UAircraftComponent::OnCreatePhysicsState()`, the mesh's root body was retrieved via `GetPhysicsObjectByName(NAME_None)`. On skeletons with multiple bodies, index 0 was a kinematic wheel body rather than the dynamic fuselage root.
- **Resolution**: `FixupSkeletalMesh()` validates every wheel bone against `PhysicsAsset`, explicitly tearing wheel joint constraints, making wheel bodies kinematic, and ensuring the physics callback binds to the dynamic chassis root particle via `TargetMesh->GetPhysicsObjectByName(NAME_None)`.

### 4. Async Thread Proxy Dereference Crash (`EXCEPTION_ACCESS_VIOLATION`)
- **Symptom**: Random crashes on the physics solver thread.
- **Root Cause**: Passing raw `FSingleParticlePhysicsProxy*` pointers across thread boundaries and dereferencing them on the solver thread while Chaos was ticking.
- **Resolution**: All cross-thread communication uses `Chaos::FSimCallbackInput` and `Chaos::FSimCallbackOutput`. Particle handles are resolved on the physics thread via `Chaos::FPhysicsObjectInternalInterface::GetWrite().GetRigidParticle(PhysicsObject)`.

### 5. Flight Yaw Controller Fighting Ground Steering
- **Symptom**: Aircraft rolled violently or yawed unpredictably during takeoff and landing rollouts.
- **Root Cause**: The flight simulation's aerodynamic yaw controller (PID yaw rate damping) treated nosewheel ground steering as uncommanded yaw rate disturbance and applied full opposing rudder torque.
- **Resolution**: Introduced `GroundSupportRatio` and `GroundYawDamperScale`. As weight settles on the gear, the flight controller's yaw rate damping term is attenuated to zero, yielding full directional control to the landing gear.

---

## 12. Rules for Safe Modification

1. **Never Dereference `UObject`s on the Physics Thread**:
   - Do not access `USkeletalMeshComponent`, `UAircraftComponent`, `UWorld`, or curve assets inside `FAircraftGearSimulation::Simulate()`.
   - Snapshot all curve data (`FRuntimeFloatCurve::GetRichCurveConst()`) and configuration properties on the Game Thread during initialization.
2. **Preserve Chaos Unit Scaling**:
   - Linear forces applied to `RigidParticle->AddForce()` must be scaled by $100.0$ ($\text{N} \rightarrow \text{kg}\cdot\text{cm/s}^2$).
   - Torques applied to `RigidParticle->AddTorque()` must be scaled by $10,000.0$ ($\text{N}\cdot\text{m} \rightarrow \text{kg}\cdot\text{cm}^2/\text{s}^2$).
3. **Respect Replicated API Boundaries**:
   - Animation reads from `AircraftSystemsOutput.GearWheelsOutput` via `FAircraftAnimationInstanceProxy`.
   - Never reintroduce retired helper functions or deprecated type names (consult `DefaultAircraftFlight.ini` redirects).
4. **Mandatory Documentation Synchronization**:
   - Any modification to landing gear properties, default values, math equations, or data flow must be immediately updated in this document.
   - Run the automation tests (`AircraftFlight.Gear.*`) to validate changes before submitting code.
