# JetFlight — Core Flight System Architecture & Engineering Reference

## Overview

The **JetFlight Core Flight System** is an authoritative, physics-thread flight simulation engine designed specifically for fixed-wing aircraft in Unreal Engine 5.4+. It replaces Unreal's default rigid-body dynamics with a mathematically rigorous aerodynamic pipeline executed directly inside the Chaos physics solver callback (`FAircraftPhysicsAsync`).

The flight system completely owns and integrates:
1. **Gravitational Loads:** Custom gravity force vector supporting arbitrary gravity scale and celestial bodies.
2. **Propulsion & Spooling:** Turbofan thrust spooling, afterburner multiplier, altitude thrust lapse, Mach ram-drag corrections, and thrust vectoring.
3. **Aerodynamic Lift:** Camber lift, lift curve slope, high-AoA stall deterioration, flap lift bonuses, ground effect compression, and transonic Mach scaling.
4. **Aerodynamic Drag:** Zero-lift parasitic drag, induced drag ($C_{Di} = k \cdot C_L^2$), transonic wave drag spikes, flap drag, airbrake drag, and landing gear drag.
5. **Lateral Dynamics:** Sideslip lateral forces ($C_{Y\beta}$) and weathercock directional restoration.
6. **Angular Control & Rate Stability:** Proportional angular rate controllers with fly-by-wire G-limiting, numerical stability safeguards, thrust vectoring moments, and aerodynamic rate damping ($C_{mq}, C_{lp}, C_{nr}$).
7. **Aerodynamic Stability & Assists:** Longitudinal static stability ($C_{m\alpha}$), directional stability ($C_{n\beta}$), dihedral effect ($C_{l\beta}$), dynamic stability $q$-capping (Dutch-roll mitigation), auto-level roll/pitch, and coordinated turn assists.
8. **Stall & Buffet Physics:** Linear/nonlinear stall factor transitions, soft drop pitch-down moments, and harmonic roll/pitch spin-entry oscillations.

---

## 1. Core Architectural Principles & Engine Isolation

Unreal Engine's default Chaos physics assumes generalized game rigid bodies or automotive vehicles. When applied to aircraft, these defaults produce severe physics conflicts. The flight system strictly disables and replaces them:

1. **Complete Ownership of Gravity:**
   - Chaos native gravity applies acceleration every substep ($m \cdot g$).
   - `UAircraftComponent::OnCreatePhysicsState()` calls `TargetMesh->SetEnableGravity(false)`.
   - `FAircraftPhysicsAsync::OnPostInitialize_Internal()` calls `RigidParticle->SetGravityEnabled(false)`.
   - Gravity is applied explicitly by the flight system as a world-space force vector (`GravForce_UE`). This prevents duplicate gravity and allows arcade floating, Martian gravity, or zero-g space modes.
2. **Elimination of Native Ether Drag:**
   - Chaos linear and angular ether drag models atmospheric dampening as a simplistic velocity drop ($F = -c \cdot v$).
   - `TargetMesh->SetLinearDamping(0.0f)` and `TargetMesh->SetAngularDamping(0.0f)` are enforced on the skeletal mesh.
   - `RigidParticle->SetLinearEtherDrag(0.0f)` and `RigidParticle->SetAngularEtherDrag(0.0f)` are explicitly cleared on the solver thread.
   - All deceleration is produced by the aerodynamic equations ($q \cdot S \cdot C_D$) and angular damping derivatives ($C_{mq}, C_{lp}, C_{nr}$).
3. **NeverSleep Policy:**
   - Chaos puts low-velocity bodies to sleep to save CPU. An aircraft idling on a runway or trimmed in steady level flight would stop receiving applied flight forces.
   - `RigidParticle->SetSleepType(Chaos::ESleepType::NeverSleep)` guarantees that forces and torques are integrated every single substep.
4. **Authoritative Inertia & Speed Clamping:**
   - Physics assets often assign default inertia boxes and cap linear speeds to $30\text{ m/s}$ ($3000\text{ cm/s}$). An F-16 cruises at $200\text{ m/s}$ and exceeds $686\text{ m/s}$ (Mach 2+).
   - `FAircraftPhysicsAsync::SyncRigidParticleFlightConfiguration()` synchronizes the particle's principal inertia tensor ($I_{xx}, I_{yy}, I_{zz}$) directly from `FFlightConfiguration` and sets the Chaos max linear speed square to $(4 \times V_{NE})^2$.
5. **Local-Space Kinematics:**
   - `TargetMesh->bLocalSpaceKinematics = true` is enforced so that child bone animated surfaces and landing gear components do not disrupt the root rigid body solver state.

---

## 2. Multi-Threaded Execution Model & Data Flow

The flight system operates across three distinct execution domains: the **Game Thread**, the **Chaos Physics Substep Thread**, and the **Animation / Replication Pipeline**.

```
 ┌───────────────────────────────────────────────────────────────────────┐
 │                             GAME THREAD                               │
 │  UAircraftComponent::TickComponent()                                  │
 │  - Gather player input setters & execute Server RPCs                  │
 │  - Perform ground traces (when bEnableGearSystem = true)              │
 │  - Interpolate FAircraftAnimRate for control surfaces & engines       │
 │  - Log diagnostic snapshots & draw debug UI                           │
 └──────────────────────────────────┬────────────────────────────────────┘
                                    │
                       SendDataToPhysicsThread()
                         FAircraftAsyncInput
                                    │
                                    ▼
 ┌───────────────────────────────────────────────────────────────────────┐
 │                        CHAOS PHYSICS THREAD                           │
 │  FAircraftPhysicsAsync::OnPreSimulate_Internal() (per solver substep) │
 │  - Read RigidParticle state (Transform, Linear/Angular Velocity)      │
 │  - Compute atmosphere (ISA air density, Mach, dynamic pressure q)     │
 │  - Compute Angle of Attack (α) and Sideslip (β)                       │
 │  - Compute aerodynamic forces: Lift, Drag, Thrust, Sideslip, Gravity  │
 │  - Compute control torques, rate damping, stability moments & assists │
 │  - Step landing gear simulation (FAircraftGearSimulation::Simulate)   │
 │  - Apply total force & torque directly to Chaos rigid particle        │
 └──────────────────────────────────┬────────────────────────────────────┘
                                    │
                     ReceiveDataFromPhysicsThread()
                         FAircraftAsyncOutput
                                    │
                                    ▼
 ┌───────────────────────────────────────────────────────────────────────┐
 │                     GAME THREAD / CLIENT REPLICATION                  │
 │  UAircraftComponent::AircraftSystemsOutput (Replicated)               │
 │  - FlightAeroOutput: HUD telemetry, airspeed, Mach, AoA, G-load       │
 │  - FlightControlOutput: Sanitized applied control snapshot            │
 │  - PhysicsOutput: Authoritative mass, COM, inertia, effective gravity │
 │  - GearWheelsOutput: Prepared wheel animation transforms & metrics    │
 └──────────────────────────────────┬────────────────────────────────────┘
                                    │
                                    ▼
 ┌───────────────────────────────────────────────────────────────────────┐
 │                           ANIMATION PIPELINE                          │
 │  UAircraftAnimationInstance & FAircraftAnimationInstanceProxy         │
 │  - FAnimNode_AircraftAnimation: Deflects ailerons, elevators, rudders │
 │  - FAnimNode_GearController: Drives wheel spin, steering, strut stroke│
 └───────────────────────────────────────────────────────────────────────┘
```

### Game Thread Responsibilities
- **Input Gathering:** [`AircraftInput.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftInput.cpp) exposes blueprint-callable setters (`SetThrottleInput`, `SetPitchInput`, `SetRollInput`, `SetYawInput`, `SetFlapInput`, `SetAirBrakeInput`, `SetEngineToggleInput`, `SetAfterburnerInput`, `SetWheelBrakeInput`, `SetSteeringInput`).
- **Data Buffering (`SendDataToPhysicsThread`):** Copies raw inputs (`FlightControlInput`), ground control settings (`GearControlSettings`), and external contact state into the producer buffer `FAircraftAsyncInput`.
- **Telemetry Ingestion (`ReceiveDataFromPhysicsThread`):** Pops `FAircraftAsyncOutput` from the solver callback, copying `FlightAeroOutput`, `FlightControlOutput`, and `PhysicsOutput` into the replicated `AircraftSystemsOutput` struct.
- **Surface Rate Interpolation:** [`HandleAircraftAnimationRates`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftComponent.cpp#L638) calculates the animated progression ($0.0 \dots 1.0$) of control surfaces, engine blades, and gear linkages based on `UAircraftAnimConfig`.

### Physics Thread Responsibilities
- Executes inside [`FAircraftPhysicsAsync::OnPreSimulate_Internal()`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/PhysicsThread.cpp#L272) at the authoritative solver substep rate (typically $60\text{ Hz} \dots 120+\text{ Hz}$).
- Consumes `FAircraftAsyncInput` and writes to `FAircraftAsyncOutput`.
- Obtains true substep delta time via `GetDeltaTime_Internal()`, clamped to `kMaxSubstepDt = 0.05f`.
- Interacts directly with the rigid particle handle (`Chaos::FPBDRigidParticleHandle*`).
- Applies forces and torques using Chaos's additive API:
  ```cpp
  RigidParticle->AddForce(Chaos::FVec3(TotalForce_UE), false);
  RigidParticle->AddTorque(Chaos::FVec3(TotalTorque_World), false);
  ```

---

## 3. Mathematical Model & Physics Substep Pipeline

Every physics substep inside [`FAircraftPhysicsAsync::OnPreSimulate_Internal()`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/PhysicsThread.cpp#L272) follows an exact 22-step execution pipeline:

```
┌────────────────────────────────────────────────────────────────────────────────────────┐
│                              22-STEP PHYSICS PIPELINE                                  │
├────────────────────────────────────────────────────────────────────────────────────────┤
│  0. Acquire Buffers & DeltaTime   ──►  1. Sanitize & Shape Inputs                      │
│  2. Extract Rigid Body State      ──►  3. Atmosphere & Dynamic Pressure (q)            │
│  4. Compute AoA (α) & Sideslip (β)──►  5. Spool Throttle                               │
│  6. Evaluate Engine Thrust        ──►  7. Evaluate Aerodynamic Lift                    │
│  8. Evaluate Aerodynamic Drag     ──►  9. Evaluate Sideslip Side Force                 │
│ 10. Compute Gravity Force         ──► 11. Compute Accelerometer G-Forces               │
│ 12. Landing Gear Simulation       ──► 13. Dynamic Control Authority Scaling            │
│ 14. Compute Control Torques       ──► 15. Aerodynamic Rate Damping (Cmq, Clp, Cnr)     │
│ 16. Stability Torques & q-Cap     ──► 17. Stability Assists (Auto-level / Coordinated) │
│ 18. Secondary Pitch Moments       ──► 19. Stall Buffeting Moments                      │
│ 20. Total Force & G-Clamp         ──► 21. Apply Forces to Rigid Particle               │
│ 22. Populate Output Buffer                                                             │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

### Step 0: Acquisition & Timing
The callback retrieves the input buffer and calculates substep delta time:
$$\Delta t = \operatorname{clamp}\left(\text{float}(\operatorname{GetDeltaTime\_Internal}()), 0, 0.05\right)$$
Using `GetDeltaTime_Internal()` is mandatory. Game-thread delta time ($\sim 16.7\text{ ms}$) would cause engine spooling and angular controllers to advance $2\times$ too fast during multi-substepping.

### Step 1: Input Processing & Ground Control Conditioning
Inputs are clamped to standard ranges and shaped by exponential curves:
$$u_{\text{shaped}} = \operatorname{sgn}(u) \cdot |u|^{\gamma}$$
Where $\gamma$ is authored per axis (`PitchInputExponent = 1.5`, `RollInputExponent = 1.0`, `YawInputExponent = 1.5`).
Steering and brake requests are rate-limited via `AircraftGearMath::RateLimitInput` using `GearControlSettings`.

### Step 2: Rigid Body State Extraction
The solver extracts the particle's transform and velocities:
- Quaternion: $Q = \text{RigidParticle}->\operatorname{GetR}()$
- World Position: $P = \text{RigidParticle}->\operatorname{GetX}()$
- World Linear Velocity: $V = \text{RigidParticle}->\operatorname{GetV}()$
- World Angular Velocity: $\Omega = \text{RigidParticle}->\operatorname{GetW}()$
- Mass: $m = \text{RigidParticle}->M()$

Velocities are converted to SI units and local aircraft coordinates:
$$\vec{v}_{\text{m/s}} = \vec{V}_{\text{cm/s}} \times 0.01$$
$$\vec{v}_{\text{local}} = Q^{-1} \vec{v}_{\text{m/s}} = \begin{bmatrix} v_x \\ v_y \\ v_z \end{bmatrix}$$
$$\vec{\omega}_{\text{local}} = Q^{-1} \vec{\Omega}_{\text{rad/s}} = \begin{bmatrix} p \\ q \\ r \end{bmatrix}$$
Airspeed is the scalar Euclidean magnitude:
$$V_{\infty} = \|\vec{v}_{\text{m/s}}\|$$
Altitude is evaluated relative to `WorldSeaLevelZ_cm`:
$$h = (P_z - Z_{\text{sealevel}}) \times 0.01$$

### Step 3: Atmosphere & Dynamic Pressure
When `bAltitudeAffectsDensity = true`, density follows the exponential barometric formula ($h_{\text{scale}} = 8500\text{ m}$):
$$\rho(h) = \rho_0 \cdot \exp\left(-\frac{h}{8500}\right)$$
Speed of sound follows the International Standard Atmosphere (ISA) lapse rate ($\lambda = 0.000022557\text{ m}^{-1}$):
$$a(h) = a_0 \cdot \sqrt{\max(1.0 - \lambda \cdot h, 0.1)}$$
$$M = \frac{V_{\infty}}{a(h)}$$
Dynamic pressure ($q$) and dimensional reference products are evaluated:
$$q = \frac{1}{2} \rho V_{\infty}^2$$
$$qS = q \cdot S \quad (\text{Force reference})$$
$$qS\bar{c} = q \cdot S \cdot \bar{c} \quad (\text{Pitching moment reference})$$
$$qSb = q \cdot S \cdot b \quad (\text{Rolling / yawing moment reference})$$

### Step 4: Aerodynamic Angles ($\alpha$ & $\beta$)
When $V_{\infty} > 0.5\text{ m/s}$:
$$\alpha = \operatorname{atan2}(-v_z, v_x) \quad (\text{Angle of Attack})$$
$$\beta = \operatorname{atan2}(v_y, v_x) \quad (\text{Sideslip Angle})$$
If $V_{\infty} \le 0.5\text{ m/s}$, both $\alpha$ and $\beta$ collapse cleanly to zero to avoid mathematical singularities at rest.

### Step 5: Throttle Spooling & Engine Propulsion
Current throttle interpolates toward target throttle at `ThrottleSpoolRate` ($0.6\text{ s}^{-1}$ default):
$$T_{\text{throttle}} = \operatorname{FInterpConstantTo}(T_{\text{cur}}, T_{\text{target}}, \Delta t, R_{\text{spool}})$$
Thrust accounts for altitude falloff and Mach ram effects:
$$k_{\text{alt}} = \max\left(1.0 - k_{\text{falloff}} \cdot \frac{h}{1000}, 0.05\right)$$
$$k_{\text{Mach}} = \operatorname{Eval}(Curve_{\text{ThrustVsMach}}, M)$$
$$F_{\text{thrust}} = T_{\text{max}} \cdot T_{\text{throttle}} \cdot k_{\text{AB}} \cdot k_{\text{alt}} \cdot k_{\text{Mach}}$$
$$\vec{F}_{\text{thrust,UE}} = \hat{x}_{\text{world}} \cdot (F_{\text{thrust}} \times 100)$$

### Step 6: Aerodynamic Lift Model
The stall onset angle shifts downward with flap deployment:
$$\alpha_{\text{stall,eff}} = \max(\alpha_{\text{stall}} - \Delta\alpha_{\text{flap}} \cdot \delta_{\text{flap}}, 5^\circ)$$
Stall factor is calculated using a smooth Hermite cubic transition ($t \in [0, 1]$):
$$t = \operatorname{clamp}\left(\frac{|\alpha| - \alpha_{\text{stall,eff}}}{\alpha_{\text{full}} - \alpha_{\text{stall,eff}}}, 0, 1\right)$$
$$k_{\text{stall}} = \operatorname{lerp}(1.0, \text{RetainFraction}, t^2(3 - 2t))$$

**Lift Coefficient ($C_L$):**
- **Curve Mode (`LiftCurve_AoA` has keys):** The artist-authored curve already represents the post-stall curve shape. $k_{\text{stall}}$ is **not** multiplied in this mode to avoid double-dipping the stall penalty.
  $$C_L = \operatorname{Eval}(Curve_{\text{LiftAoA}}, \alpha^\circ)$$
- **Linear Mode (Curve empty):**
  $$C_L = (C_{L0} + C_{L\alpha} \cdot \alpha_{\text{rad}}) \cdot k_{\text{stall}}$$

Flap deployment adds lift ($\Delta C_{L,\text{flap}} = C_{L,\text{max,flap}} \cdot \delta_{\text{flap}}$) before Mach scaling.
Ground effect amplifies lift near the terrain surface ($h < h_{GE}$):
$$k_{GE} = \operatorname{lerp}\left(1.0, \text{MaxGEMultiplier}, 1.0 - \frac{\max(h, 0)}{h_{GE}}\right)$$
$$F_{\text{lift}} = qS \cdot C_L \cdot k_{GE} \cdot \text{GlobalAeroScale}$$

**Lift Vector Direction:**
- **Realistic Mode (`bLiftDependentTurnRate = true`):** Lift acts strictly perpendicular to the velocity vector in the aircraft symmetry plane:
  $$\hat{L}_{\text{dir}} = \frac{\hat{z}_{\text{body}} - (\hat{z}_{\text{body}} \cdot \hat{v})\hat{v}}{\|\dots\|}$$
- **Arcade Mode (`bLiftDependentTurnRate = false`):** Lift acts straight along world up ($\vec{F}_{\text{lift}} \parallel \hat{Z}_{\text{world}}$).

### Step 7: Aerodynamic Drag Model
Induced drag is computed strictly from the **clean** lift coefficient ($C_{L,\text{clean}} = C_L - \Delta C_{L,\text{flap}}$) to prevent double-counting flap drag:
$$C_{Di} = k_{\text{induced}} \cdot C_{L,\text{clean}}^2$$
Wave drag adds a Gaussian transonic spike near Mach 1.0:
$$C_{D,\text{wave}} = C_{D,\text{peak}} \cdot \exp\left(-\left(\frac{M - M_{\text{peak}}}{\Delta M}\right)^2\right)$$
Total drag coefficient incorporates all deployed aerodynamic surfaces:
$$C_D = C_{D0} + C_{Di} + C_{D,\text{wave}} + (C_{D,\text{flap}} \cdot \delta_{\text{flap}}) + (C_{D,\text{airbrake}} \cdot \delta_{\text{airbrake}}) + (C_{D,\text{gear}} \text{ if gear down})$$
$$F_{\text{drag}} = qS \cdot C_D \cdot \text{GlobalAeroScale}$$
$$\vec{F}_{\text{drag,UE}} = -\hat{v}_{\text{world}} \cdot (F_{\text{drag}} \times 100)$$

### Step 8: Sideslip Lateral Force
During uncoordinated flight ($\beta \neq 0$), a side force opposes the skid:
$$\vec{F}_{\text{side,UE}} = \hat{y}_{\text{body}} \cdot \left(qS \cdot (-\beta \cdot C_{Y\beta}) \times 100\right)$$

### Step 9: Gravity Application
Gravity is calculated as an explicit downward force vector:
$$\vec{F}_{\text{grav,UE}} = \begin{bmatrix} 0 \\ 0 \\ -m \cdot g \cdot \text{GravityScale} \times 100 \end{bmatrix}$$

### Step 10: Accelerometer & Load Factor Telemetry
The load factor (G-force) represents non-gravitational acceleration, precisely matching physical aircraft accelerometers:
$$\vec{F}_{\text{nongrav,N}} = (\vec{F}_{\text{thrust}} + \vec{F}_{\text{lift}} + \vec{F}_{\text{drag}} + \vec{F}_{\text{side}})$$
$$G_{\text{axial}} = \frac{\vec{F}_{\text{nongrav,N}} \cdot \hat{z}_{\text{body}}}{m \cdot g}$$
$$G_{\text{lateral}} = \frac{\vec{F}_{\text{nongrav,N}} \cdot \hat{y}_{\text{body}}}{m \cdot g}$$
$$G_{\text{longitudinal}} = \frac{\vec{F}_{\text{nongrav,N}} \cdot \hat{x}_{\text{body}}}{m \cdot g}$$
$$G_{\text{total}} = \frac{\|\vec{F}_{\text{nongrav,N}}\|}{m \cdot g}$$

### Step 11: Dynamic Control Authority & FBW G-Limiting
Control authority scales with dynamic pressure ($q / q_{\text{ref}}$) or user curves:
$$\text{Authority} = \operatorname{Eval}(Curve_{\text{Authority}}, V_{\infty}) \cdot \operatorname{clamp}\left(\frac{V_{\infty}}{V_{\text{min}}}, 0, 1\right)$$
When `bGLoadControlReduction = true`, pitch authority fades as axial G approaches the structural limit:
$$k_{\text{G,fade}} = \operatorname{lerp}\left(1.0, \text{MinAuthorityFraction}, \frac{|G_{\text{axial}}| - G_{\text{onset}}}{G_{\text{limit}} - G_{\text{onset}}}\right)$$
$$P_{\text{authority}} = P_{\text{authority}} \cdot k_{\text{G,fade}}$$

### Step 12: Control Torques & Numerical Stability Clamp
Desired rates are derived from pilot stick inputs:
$$\omega_{\text{des}} = \begin{bmatrix} \delta_{\text{roll}} \cdot \Omega_{\text{roll,max}} \cdot R_{\text{auth}} \\ \delta_{\text{pitch}} \cdot \Omega_{\text{pitch,max}} \cdot P_{\text{auth}} \\ \delta_{\text{yaw}} \cdot \Omega_{\text{yaw,max}} \cdot Y_{\text{auth}} \end{bmatrix}$$
To prevent numerical divergence when $\text{Gain} \times \Delta t > 1$, the effective gain is clamped to a mathematical upper bound:
$$Gain_{\text{safe}} = \min\left(Gain \cdot \text{MomentScale}, \frac{0.8}{\Delta t_{\text{max}}}\right) = \min(Gain \cdot \text{MomentScale}, 16.0\text{ s}^{-1})$$
Control torque produces proportional rate correction:
$$\vec{\tau}_{\text{ctrl}} = (\vec{\omega}_{\text{des}} - \vec{\omega}_{\text{local}}) \circ \vec{I}_{\text{UE}} \cdot Gain_{\text{safe}}$$

Thrust vectoring nozzle deflections ($\theta_{\text{nozzle}}$) generate additional angular moments:
$$\tau_{\text{TV}} = F_{\text{thrust}} \cdot \sin(\theta_{\text{nozzle}}) \cdot L_{\text{arm}}$$

### Step 13: Aerodynamic Rate Damping ($C_{mq}, C_{lp}, C_{nr}$)
Physical rate damping results from the aerodynamic surfaces sweeping through the relative wind. Unlike simple numerical friction, damping scales with $q / V_{\infty} \propto V_{\infty}$:
$$\tau_{\text{damp,roll}} = C_{lp} \cdot q \cdot S \cdot b^2 \cdot \frac{p}{2 V_{\infty}} \times 10^4$$
$$\tau_{\text{damp,pitch}} = C_{mq} \cdot q \cdot S \cdot \bar{c}^2 \cdot \frac{q_{\text{pitch}}}{2 V_{\infty}} \times 10^4$$
$$\tau_{\text{damp,yaw}} = C_{nr} \cdot q \cdot S \cdot b^2 \cdot \frac{r}{2 V_{\infty}} \times 10^4$$
- All coefficients ($C_{lp}, C_{mq}, C_{nr}$) **must be negative** to oppose rotation.
- At zero airspeed, damping torque drops to zero (eliminating sticky phantom friction on the ground).
- At high speed, damping grows proportionally to create heavy, realistic aerodynamic resistance.

### Step 14: Aerodynamic Stability & Dutch-Roll Mitigation ($q$-Cap)
Static stability moments restore the aircraft toward trim:
- Longitudinal Stability: $\tau_{\text{stab,pitch}} = -(\alpha - \alpha_{\text{trim}}) \cdot C_{m\alpha} \cdot qS\bar{c}_{\text{stab}}$
- Directional Stability: $\tau_{\text{stab,yaw}} = \beta \cdot C_{n\beta} \cdot qSb_{\text{stab}}$
- Dihedral Effect: $\tau_{\text{stab,roll}} = -\beta \cdot C_{l\beta} \cdot qSb_{\text{stab}}$

**The Dutch-Roll $q$-Cap:**
Directional restoring torque scales with $q \propto V^2$, while yaw damping scales with $V$. At high speeds, the restoring moment overcomes damping, causing a damping ratio $\zeta < 1.0$ and leading to violent yaw oscillation.
The flight system computes the maximum stable dynamic pressure where $\zeta = 1.0$ and caps $q_{\text{stab}}$:
$$q_{\text{stab,max}} = \frac{(TotalYawDamp)^2 \cdot I_{zz}}{4 \cdot C_{n\beta} \cdot S \cdot b}$$
$$q_{\text{stab}} = \min(q, q_{\text{stab,max}})$$
This guarantees critical damping at all flight speeds.

**Aerobatic Angle Clamping:**
Linear stability formulas become erratic beyond normal flight regimes. Stability angles are clamped to $\alpha \in [-45^\circ, +45^\circ]$ and $\beta \in [-30^\circ, +30^\circ]$ to prevent mathematical lockups during loops and extreme maneuvers.

### Step 15: Stability Assists
Arcade and assisted modes utilize auto-leveling moments with a fixed time constant ($k_{\text{assist}} = 2.0\text{ s}^{-1}$):
- Roll Auto-Level: Restores bank using $\sin(\phi) = \hat{y}_{\text{body}} \cdot \hat{Z}_{\text{world}}$.
- Pitch Auto-Level: Restores pitch using $\sin(\theta) = \hat{x}_{\text{body}} \cdot \hat{Z}_{\text{world}}$.
- Coordinated Turn Assist: Automatically applies yaw rate to drive $\beta \to 0$.

### Step 16: Auxiliary Pitch Moments & Stall Buffeting
- Airbrake deployment produces pitch-up: $+C_{m,\text{airbrake}} \cdot qS\bar{c}$.
- Flap deployment produces pitch-down: $-C_{m,\text{flap}} \cdot qS\bar{c}$.
- **Stall Buffeting:**
  - `SoftDrop`: Smooth pitch-down recovery torque: $-\tau_{\text{peak}} \cdot \text{Fraction}$.
  - `SpinEntry`: Asymmetric sinusoidal roll and pitch buffeting using continuous phase accumulators (`BuffetRollPhase`, `BuffetPitchPhase`).

### Step 17: Structural Clamping & Particle Force Application
If `bClampForcesAtStructuralLimit = true`, axial aerodynamic forces are clamped to $[-G_{\text{neg}}, +G_{\text{pos}}] \times m \cdot g$.
The accumulated world forces and torques are applied to Chaos:
```cpp
RigidParticle->AddForce(Chaos::FVec3(TotalForce_UE), false);
RigidParticle->AddTorque(Chaos::FVec3(TotalTorque_World), false);
```

---

## 4. Flight Model Presets & Configuration Asset

The flight configuration asset is [`UFixedWingFlightConfig`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/FlightConfiguration.h#L712), wrapping the plain struct [`FFlightConfiguration`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/FlightConfiguration.h#L33).

### Preset Comparison Matrix

| Setting | Arcade | Semi-Realistic (Default) | Realistic | Custom |
| :--- | :---: | :---: | :---: | :---: |
| `bLiftDependentTurnRate` | `false` (World Up) | `true` (Perpendicular) | `true` (Perpendicular) | User Defined |
| `bApplyGravity` | `true` | `true` | `true` | User Defined |
| `GravityScale` | `0.5` | `1.0` | `1.0` | User Defined |
| `bAltitudeAffectsDensity` | `false` | `true` | `true` | User Defined |
| `bEnableMachEffects` | `false` | `true` | `true` | User Defined |
| `bEnableSideslipForces` | `false` | `true` | `true` | User Defined |
| `bGLoadControlReduction` | `false` | `true` | `true` | User Defined |
| `AutoLevelRollStrength` | `0.6` | `0.0` | `0.0` | User Defined |
| `AutoLevelPitchStrength` | `0.4` | `0.0` | `0.0` | User Defined |
| `CoordinatedTurnAssist` | `0.2` | `0.0` | `0.0` | User Defined |
| `LongitudinalStaticStability` | `+0.3` (Stable) | `-0.1` (FBW Unstable) | `-0.1` (FBW Unstable) | User Defined |
| `DirectionalStability` | `+0.5` | `+0.1` | `+0.1` | User Defined |
| `StallBehavior` | `None` | `SoftDrop` | `SpinEntry` | User Defined |
| `ControlResponseGain` | `8.0` ($125\text{ ms}$) | `4.0` ($250\text{ ms}$) | `2.0` ($500\text{ ms}$) | User Defined |

---

## 5. Ground Interaction & Landing Gear Coupling

When the aircraft touches the runway, aerodynamics and ground contact interact:

1. **Yaw Damper Handoff:**
   - In flight, the flight controller yaw rate damper actively resists uncommanded yaw rotations.
   - On the ground, if the flight yaw damper remained active, it would fight nosewheel steering.
   - [`AircraftGearMath::FlightYawControllerScale`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftGearMath.h) computes a dynamic scale factor (`GroundYawDamperScale`) based on `GroundSupportRatio`:
     - Full ground contact $\implies GroundYawDamperScale = 0.0$ (flight yaw rate hold is suppressed; nosewheel steers cleanly).
     - Full airborne $\implies GroundYawDamperScale = 1.0$ (flight yaw rate hold is fully restored).
   - The transition uses asymmetrical interpolation rates: suppression is rapid ($10\text{ s}^{-1}$), while restoration is gradual ($4\text{ s}^{-1}$) to prevent wheel bounce kicks.
2. **Ground Contact Resolution:**
   - If landing gear is enabled, contact is resolved via `FAircraftGearSimulation::Simulate()`.
   - If landing gear is disabled, fallback contact is evaluated via `HasSupportingChaosContact()` or `SetExternalGroundContact()`.

---

## 6. Unit System & Coordinate Conventions

The flight system internally unifies Unreal Engine units, Chaos solver units, and Standard SI units:

| Physical Dimension | Flight Configuration (`FFlightConfiguration`) | Internal Solver Calculations | Chaos Particle API | Conversion Factor |
| :--- | :--- | :--- | :--- | :--- |
| **Distance / Length** | Meters ($\text{m}$) | Meters ($\text{m}$) | Centimeters ($\text{cm}$) | $\text{m} \times 100 = \text{cm}$ |
| **Velocity / Speed** | Meters / sec ($\text{m/s}$) | Meters / sec ($\text{m/s}$) | Centimeters / sec ($\text{cm/s}$) | $\text{m/s} \times 100 = \text{cm/s}$ |
| **Force** | Newtons ($\text{N}$) | Newtons ($\text{N}$) | $\text{kg}\cdot\text{cm/s}^2$ | $\text{N} \times 100 = \text{Chaos Force}$ |
| **Torque** | Newton-meters ($\text{N}\cdot\text{m}$) | Newton-meters ($\text{N}\cdot\text{m}$) | $\text{kg}\cdot\text{cm}^2/\text{s}^2$ | $\text{N}\cdot\text{m} \times 10^4 = \text{Chaos Torque}$ |
| **Moment of Inertia** | $\text{kg}\cdot\text{m}^2$ | $\text{kg}\cdot\text{m}^2$ | $\text{kg}\cdot\text{cm}^2$ | $\text{kg}\cdot\text{m}^2 \times 10^4 = \text{Chaos MoI}$ |
| **Angles** | Degrees ($^\circ$) | Radians ($\text{rad}$) | Radians ($\text{rad}$) | $\text{rad} = \text{deg} \times \frac{\pi}{180}$ |

### Aircraft Coordinate Frame
- **$+X$ (Forward):** Nose direction. Thrust acts along $+X$.
- **$+Y$ (Right):** Right wingtip. Positive roll drops the right wing.
- **$+Z$ (Up):** Canopy / dorsal spine. Positive lift acts along $+Z$.

---

## 7. Major Resolved Defects & Technical Discoveries

### Bug 1: Gear-Up High-Speed Yaw Vibration (Dutch-Roll Instability)
- **Symptom:** The aircraft flew stably at low speeds with gear down, but experienced severe yaw oscillations at high speeds with gear retracted.
- **Root Cause:** Directional stability torque ($C_{n\beta} \cdot q \cdot S \cdot b \cdot \beta$) grows quadratically with airspeed ($V^2$), while aerodynamic yaw damping ($C_{nr}$) grows linearly ($V$). At high speeds, the restoring force overwhelmed damping ($\zeta < 1.0$).
- **Fix:** Implemented the stability $q$-cap (`q_stab`), which dynamically restricts the dynamic pressure used for stability moments to the critically damped threshold:
  $$q_{\text{stab}} \le \frac{(TotalYawDamp)^2 \cdot I_{zz}}{4 \cdot C_{n\beta} \cdot S \cdot b}$$

### Bug 2: Arcade Pitch Loop Lockup at $90^\circ$ AoA
- **Symptom:** In Arcade mode, attempting a vertical loop caused the aircraft to get stuck pointing straight up at the apex.
- **Root Cause:** In Arcade mode, static pitch stability ($C_{m\alpha} = +0.3$) generated an artificial restoring moment. At the top of a loop, velocity was forward while the nose pointed up ($\text{AoA} \approx 90^\circ$), generating $\sim 826,000\text{ N}\cdot\text{m}$ opposing torque—overpowering the pilot's full pitch authority ($634,000\text{ N}\cdot\text{m}$).
- **Fix:** Clamped stability angle evaluation to $\alpha \in [-45^\circ, +45^\circ]$, ensuring pilot control authority always dominates over stability moments.

### Bug 3: Sign-Flipping Angular Rate Explosion (Gain Instability)
- **Symptom:** Setting high control gains or experiencing low physics framerates caused wild, divergent spinning.
- **Root Cause:** In explicit Euler integration, if $\text{Gain} \cdot \Delta t > 1.0$, the velocity update overshoots and reverses sign each step ($1 - \text{Gain} \cdot \Delta t < 0$).
- **Fix:** Auto-clamped the effective gain to a safe margin:
  $$\text{Gain}_{\text{safe}} = \min\left(\text{Gain} \cdot \text{MomentScale}, \frac{0.8}{\Delta t_{\text{max}}}\right) = 16.0\text{ s}^{-1}$$

### Bug 4: Double-Counting Flap Drag
- **Symptom:** Extending flaps caused massive, non-physical deceleration.
- **Root Cause:** Induced drag was calculated from total lift ($C_L + \Delta C_{L,\text{flap}}$):
  $$C_{Di} = k \cdot (C_L + \Delta C_{L,\text{flap}})^2$$
  Adding explicit flap drag ($C_{D,\text{flap}}$) on top double-counted the drag penalty.
- **Fix:** Standardized induced drag calculation to use clean lift ($C_{L,\text{clean}}$), leaving `FlapCD_Max` as the sole, explicit flap drag term.

### Bug 5: Stall Factor Double-Dipping on Custom Curves
- **Symptom:** Deep stall lift was excessively punished when using authored curves.
- **Root Cause:** Authored curves (`LiftCurve_AoA`) already encode post-stall lift drop. Multiplying the curve result by `StallFactor` reduced lift to $\sim 67\%$ of intended values.
- **Fix:** Bypassed `StallFactor` multiplication whenever `LiftCurve_AoA` contains authored keys.

### Bug 6: Preset-Coupled Stability Assist Gains
- **Symptom:** Auto-leveling felt $4\times$ stronger in Arcade mode than in Realistic mode despite identical slider settings.
- **Root Cause:** Assist torques used `ControlResponseGain` (which varies from $8.0$ in Arcade to $2.0$ in Realistic).
- **Fix:** Decoupled stability assists to use a fixed, preset-independent time constant ($k_{\text{assist}} = 2.0\text{ s}^{-1}$).

---

## 8. Summary of Flight System Files

| File | Purpose |
| :--- | :--- |
| [`Public/AircraftComponent.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftComponent.h) | `UAircraftComponent`, `FAircraftPhysicsAsync`, async buffers (`FAircraftAsyncInput`, `FAircraftAsyncOutput`), replicated outputs (`AircraftSystemsOutput`), and pawn declaration. |
| [`Private/AircraftComponent.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftComponent.cpp) | Physics lifecycle, Chaos callback registration, skeletal mesh setup, input buffering, and animation rate dispatch. |
| [`Private/PhysicsThread.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/PhysicsThread.cpp) | Complete 22-step flight physics simulation: lift, drag, thrust, torques, damping, stability, assists, and Chaos particle integration. |
| [`Public/FlightConfiguration.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/FlightConfiguration.h) | Plain struct `FFlightConfiguration`, preset enum `EFlightModel`, and data asset `UFixedWingFlightConfig`. |
| [`Private/FlightConfiguration.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/FlightConfiguration.cpp) | Default F-16 curve keys (Lift AoA, Thrust Mach, Authority) and editor property change propagation. |
| [`Public/AircraftDataTypes.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftDataTypes.h) | Shared flight structures: `FFlightControlInput`, `FAicraftGearInput`, `FFlightAeroOutput`, `FAircraftPhysicsOutput`, and `FAircraftAnimRate`. |
| [`Private/AircraftInput.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftInput.cpp) | Blueprint input setters and reliable/unreliable Server RPCs for multiplayer replication. |
| [`Private/AircraftDebugger.cpp`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Private/AircraftDebugger.cpp) | Canvas debug telemetry HUD, on-screen text, and periodic diagnostic snapshot logging. |
| [`Public/AircraftAIController.h`](file:///c:/Users/AldertLake/Documents/Unreal%20Projects/ProjectX/Plugins/JetFlight/Source/AircraftFlightRuntime/Public/AircraftAIController.h) | Autonomous combat AI, basic fighter maneuvers (BFM), GCAS terrain avoidance, and 3-axis rate control. |

---

## 9. Rules for Modifying the Flight System

Future AI agents modifying the flight system must follow these mandatory rules:

1. **Explicit Approval Requirement:**
   - The flight system owns gravity, drag, and angular control.
   - Before modifying any flight physics equations, async buffers, or configuration structs while working on another subsystem, you must explain the proposed change and obtain explicit user approval.
2. **Thread Safety & Data Boundaries:**
   - Never access `UObject*`, `UActorComponent*`, or external game-thread pointers from the physics thread.
   - Always copy configuration data through `FAircraftAsyncInput` before solver execution.
3. **Delta Time Discipline:**
   - Always use `GetDeltaTime_Internal()` on the physics thread. Never use game-thread frame times for physics integration.
4. **Preserve Unit Conventions:**
   - Store settings in SI units ($\text{m}, \text{m/s}, \text{N}, \text{N}\cdot\text{m}, \text{kg}\cdot\text{m}^2$). Convert to Chaos units ($\times 100$ or $\times 10^4$) only at the point of application.
5. **Mandatory Documentation Synchronization:**
   - Any modification to flight physics code, configuration properties, API, defaults, or equations must include the corresponding update to `FLIGHT_SYSTEM.md` within the same task.
