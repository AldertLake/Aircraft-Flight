# Research Dossier 06: Weight, Dynamic Balance & Fuel Burn Physics

**Subtitle:** Dynamic Mass Properties in High-Fidelity Flight Simulation: Fuel Migration, External Stores Separation, and Thread-Safe Asynchronous Physics Integration

---

## 1. Introduction to Variable-Mass Flight Dynamics

In the domain of high-fidelity flight simulation and computational flight dynamics, assuming that an aircraft operates as a rigid body with constant mass properties is a fundamental oversimplification. Real-world aircraft are highly dynamic, variable-mass systems:
* **Continuous Mass Depletion:** Fuel is continuously consumed by the propulsion system (accounting for $30\%$ to $50\%$ of gross takeoff weight in fighters and transport aircraft).
* **Discrete Mass Jettison:** External stores, drop tanks, ordnance, or cargo are released instantaneously.
* **Continuous Parameter Evolution:** Total mass, three-dimensional Center of Mass (COM), and rigid-body mass moments of inertia ($\mathbf{I}_{xx}, \mathbf{I}_{yy}, \mathbf{I}_{zz}, \mathbf{I}_{xz}$) evolve constantly throughout the mission profile.

Accurately simulating these shifting mass properties is critical for replicating real-world aerodynamic stability, trim requirements, control surface authority, and dynamic handling qualities.

### Variable-Mass Mechanics
Physical modeling of variable-mass systems extends classical Newtonian mechanics via the **Reynolds Transport Theorem** applied to a control volume encompassing the airframe:
1. **Momentum Flux:** The equations of motion must account for momentum exiting the system (continuous exhaust gases or instantaneously separated stores).
2. **Internal Mass Flow:** Fuel migration—including dynamic fluid sloshing during high-G maneuvers and active fuel transfer between tanks to maintain trim—generates internal reaction torques that directly influence rotational dynamics.
3. **Chaos Async Physics Integration:** In Unreal Engine 5's Chaos physics engine, rigid-body physics runs asynchronously on a dedicated, fixed-timestep Physics Thread (`FAircraftPhysicsAsync`), completely detached from the variable-framerate Game Thread. Updating fundamental mass and inertia properties mid-simulation requires strict lock-free double buffering (`TSimCallbackObject`) to prevent race conditions, physics solver explosions, or non-deterministic behavior.

---

## 2. Multi-Tank Fuel System Formulation

The fuel architecture of modern aircraft is a distributed network of interconnected tanks designed to optimize volumetric efficiency, manage structural loading, and provide wing bending relief.

### 2.1 Defining Fuel Tank Stations & Geometric Topology

Fuel tanks are distributed across longitudinal, lateral, and vertical axes (Forward Fuselage, Center Fuselage, Aft Fuselage, Left Wing, and Right Wing). Each tank is mathematically defined by:
* Stationary 3D spatial coordinate centroid relative to the aircraft structural datum: $\mathbf{r}_{\text{tank}} = (x_t, y_t, z_t)$.
* Maximum fuel capacity and instantaneous fluid mass ($m_{\text{fuel}}$ in $\text{kg}$).
* Fluid density modeled as a function of fuel type (e.g., Jet-A, JP-8, Avgas) and thermodynamic altitude/temperature lapse.

#### Table 1: Multi-Tank Network Topology Specification
| Tank Designation | Spatial Vector $(X, Y, Z)$ [meters] | Max Capacity [kg] | Priority Index | Flow Rate Limit [kg/s] | Thermal Area Factor |
|---|---|---|---|---|---|
| **Forward Fuselage** | $(+12.5, 0.0, -0.5)$ | $1,200$ | 2 | $15.0$ | $1.15$ |
| **Center Fuselage** | $(+8.0, 0.0, -1.0)$ | $3,500$ | 1 | $25.0$ | $0.85$ |
| **Aft Fuselage** | $(+3.5, 0.0, -0.2)$ | $1,100$ | 3 | $15.0$ | $1.15$ |
| **Left Wing** | $(+8.5, -4.5, -0.8)$ | $2,400$ | 4 | $20.0$ | $2.50$ |
| **Right Wing** | $(+8.5, +4.5, -0.8)$ | $2,400$ | 4 | $20.0$ | $2.50$ |

#### Priority Index & Burn Sequencing
Aircraft do not burn fuel uniformly across all tanks. Automated fuel management systems follow a strict priority sequence:
1. **Priority 1 (Center Fuselage):** Consumed first to bring the longitudinal COM into optimal cruise range.
2. **Priority 2 & 3 (Forward / Aft Fuselage):** Burned progressively to manage pitch trim.
3. **Priority 4 (Wing Tanks):** Kept full as long as possible to provide **wing bending relief**, where fuel weight counters aerodynamic wing lift to reduce root fatigue.
4. **Thermal Dissipation:** Fuel temperature is tracked using estimated surface area and heat capacity ($c_{\text{fuel}} \approx 900\text{ J/(kg}\cdot\text{K)}$).

---

### 2.2 Specific Fuel Consumption (SFC) & Mass Flow Integration

Mass depletion is directly coupled to engine power and throttle setting:

#### Turbofan & Turbojet Engines (TSFC)
Fuel mass flow rate ($\dot{m}_f$) is governed by Thrust Specific Fuel Consumption:
$$\dot{m}_f = \text{TSFC} \times T_{\text{net}}$$
* $\text{TSFC}$ is conventionally expressed in $\text{kg}/(\text{N}\cdot\text{s})$ or $\text{lb}/(\text{lbf}\cdot\text{hr})$.
* Because $\text{TSFC}$ varies with altitude, ambient temperature, Mach number, and turbine temperature, multidimensional lookup curves evaluate instantaneous $\text{TSFC}(M, h, T_{\text{core}})$.
* Integrated fuel mass depletion governs range and endurance via the classical Breguet range equation:
  $$R = \frac{V}{g \cdot \text{TSFC}} \cdot \frac{C_L}{C_D} \cdot \ln\left(\frac{m_{\text{initial}}}{m_{\text{final}}}\right)$$

#### Piston & Turboprop Engines (BSFC)
Shaft-driven propulsion uses Brake Specific Fuel Consumption:
$$\dot{m}_f = \text{BSFC} \times P_{\text{shaft}}$$
* $\text{BSFC}$ is conventionally expressed in $\text{g}/(\text{kW}\cdot\text{hr})$ or $\text{lb}/(\text{hp}\cdot\text{hr})$.
* Accessory loads (alternators, hydraulic pumps, bleed air) increase shaft power demand, dynamically scaling fuel flow.

---

### 2.3 Burn Sequencing, Crossfeed Balancing & Slosh Dynamics

1. **Asymmetric Consumption & Crossfeed:** If one engine fails or drains unevenly, a lateral fuel imbalance occurs. The simulation incorporates a differential crossfeed solver:
   $$\text{If } |m_{\text{left}} - m_{\text{right}}| > \Delta m_{\text{threshold}} \implies \frac{dm_{\text{heavy}}}{dt} = -Q_{\text{pump}}, \quad \frac{dm_{\text{light}}}{dt} = +Q_{\text{pump}}$$
2. **Longitudinal Center of Gravity Management:** On supersonic aircraft (e.g., Concorde), fuel is pumped actively between forward and aft trim tanks to shift the Center of Mass aft to match the supersonic aerodynamic center shift ($\Delta x_{\text{ac}} \approx 0.25\bar{c}$).
3. **Fluid Slosh Dynamics:** Free-surface fluid motion during high-G maneuvers shifts internal fluid centroids. High-fidelity simulation models fuel slosh as an equivalent damped spring-mass pendulum:
   $$m_s \ddot{\mathbf{x}}_s + c_s \dot{\mathbf{x}}_s + k_s \mathbf{x}_s = -m_s \mathbf{a}_{\text{aircraft}}$$
   Internal tank baffles are parameterized by adjusting damping coefficient $c_s$, dissipating energy at resonant oscillation modes.

---

## 3. Dynamic Center of Mass Migration

The Center of Mass (COM / CG) is the spatial pivot through which rigid-body translation occurs and about which all aerodynamic and propulsive moments are summed.

### 3.1 Real-Time Discrete Summation Formulation

As fuel burns and stores separate, the global COM position $\mathbf{R}_{\text{cg}} = (X_{\text{cg}}, Y_{\text{cg}}, Z_{\text{cg}})$ is recomputed continuously via weighted discrete summation:

$$X_{\text{cg}} = \frac{m_{\text{empty}} X_{\text{empty}} + \sum_{i=1}^n m_i x_i}{m_{\text{empty}} + \sum_{i=1}^n m_i}$$

$$Y_{\text{cg}} = \frac{m_{\text{empty}} Y_{\text{empty}} + \sum_{i=1}^n m_i y_i}{m_{\text{empty}} + \sum_{i=1}^n m_i}$$

$$Z_{\text{cg}} = \frac{m_{\text{empty}} Z_{\text{empty}} + \sum_{i=1}^n m_i z_i}{m_{\text{empty}} + \sum_{i=1}^n m_i}$$

where:
* $m_{\text{empty}}$ and $(X_{\text{empty}}, Y_{\text{empty}}, Z_{\text{empty}})$ represent the basic operating empty airframe.
* $m_i$ and $(x_i, y_i, z_i)$ represent variable mass nodes (fuel tanks, payload, pilots, weapons).

---

### 3.2 Impact on Static Margin and Longitudinal Trim

The longitudinal distance between the Center of Mass ($X_{\text{cg}}$) and the Aerodynamic Neutral Point ($X_{\text{np}}$) defines the **Longitudinal Static Margin (SM)**:

$$\text{SM} = \frac{X_{\text{np}} - X_{\text{cg}}}{\bar{c}}$$

where $\bar{c}$ is the Mean Aerodynamic Chord.

```
Nose <----------------------------------------------------> Tail
          [ COM: X_cg ]             [ Neutral Point: X_np ]
                |<------ Static Margin (SM) ------>|
```

* **Positive Static Margin ($\text{SM} > 0$):** $X_{\text{cg}}$ is forward of $X_{\text{np}}$. The aircraft is naturally pitch-stable. A positive AoA disturbance creates a restorative pitch-down moment ($C_{m\alpha} < 0$).
* **Negative Static Margin ($\text{SM} < 0$):** $X_{\text{cg}}$ is aft of $X_{\text{np}}$ (relaxed static stability, typical of modern fighters like the F-16). The aircraft is statically unstable and requires active Fly-by-Wire (FBW) augmentation.

#### Dynamic Pitching Moment Derivative ($C_{m\alpha}$)
$$C_{m\alpha} = C_{L\alpha} \cdot \left(\frac{X_{\text{cg}} - X_{\text{np}}}{\bar{c}}\right)$$

#### Equilibrium Trim Requirement
For steady level flight, pitching moments must sum to zero:
$$C_{m,\text{cg}} = C_{m0} + C_{m\alpha}\alpha + C_{m\delta e}\delta_e = 0$$

$$\delta_e = -\frac{C_{m0} + C_{m\alpha}\alpha}{C_{m\delta e}}$$

As fuel burns aft, $C_{m\alpha}$ decreases in magnitude, requiring continuous automated re-trimming ($\delta_e(t)$) by the FCS / Pitch Active Control System (PACS).

---

## 4. Rigid-Body Moment of Inertia Tensor Updates

Because aircraft mass is distributed across three dimensions, rotational resistance to angular acceleration cannot be represented by a scalar. It is governed by a symmetric $3 \times 3$ **Inertia Tensor Matrix** $\mathbf{I}$:

$$\mathbf{I} = \begin{bmatrix}
I_{xx} & -I_{xy} & -I_{xz} \\
-I_{yx} & I_{yy} & -I_{yz} \\
-I_{zx} & -I_{zy} & I_{zz}
\end{bmatrix}$$

* **Principal Moments ($I_{xx}, I_{yy}, I_{zz}$):** Resistance to roll, pitch, and yaw angular acceleration.
* **Products of Inertia ($I_{xy}, I_{xz}, I_{yz}$):** Cross-coupling moments caused by mass asymmetries.

---

### 4.1 Application of the Parallel Axis Theorem (Huygens-Steiner)

As the aircraft COM shifts, the inertia contribution of every component must be recalculated relative to the new migrating origin. In general tensor notation for a displacement vector $\mathbf{d} = (d_x, d_y, d_z)$:

$$J_{ij} = I_{ij} + m \left( \|\mathbf{d}\|^2 \delta_{ij} - d_i d_j \right)$$

For the roll moment of inertia $I_{xx}$, this simplifies to:
$$J_{xx} = I_{xx} + m \cdot (d_y^2 + d_z^2)$$

#### The "Postage Surcharge" on Inertia
Moving a mass away from the centroid imposes an $m \cdot d^2$ penalty that grows with the square of the distance:
* Heavy fuel in outboard wing tanks ($d_y \approx \pm 10\text{ m}$) adds a massive contribution to roll inertia $I_{xx}$ and yaw inertia $I_{zz}$.
* As wing fuel drains, $I_{xx}$ and $I_{zz}$ collapse rapidly, making the aircraft dramatically more agile and responsive to aileron/rudder inputs.

#### Composite Cross-Section Tensor Summation
$$\mathbf{I}_{\text{total}} = \mathbf{I}_{\text{empty\_cg}} + \sum_{k=1}^N \left( \mathbf{I}_{k\_\text{local}} + m_k \left[ (\mathbf{r}_k \cdot \mathbf{r}_k)\mathbf{E} - (\mathbf{r}_k \otimes \mathbf{r}_k) \right] \right)$$

where:
* $\mathbf{r}_k = \mathbf{r}_{\text{tank}, k} - \mathbf{R}_{\text{cg}}(t)$ is the dynamic offset vector from current global COM.
* $\mathbf{E}$ is the $3 \times 3$ identity matrix.
* $\otimes$ is the vector outer product ($\mathbf{r} \otimes \mathbf{r} = \mathbf{r} \mathbf{r}^T$).

---

### 4.2 Time Derivative of Inertia in the Equations of Motion

For a variable-mass system, the rotational equation of motion expands via the chain rule on angular momentum $\mathbf{H} = \mathbf{I}\boldsymbol{\omega}$:

$$\mathbf{M} = \frac{d}{dt}(\mathbf{I}\boldsymbol{\omega}) = \mathbf{I}\dot{\boldsymbol{\omega}} + \boldsymbol{\omega} \times (\mathbf{I}\boldsymbol{\omega}) + \dot{\mathbf{I}}\boldsymbol{\omega}$$

* **Slow Fuel Burn:** $\dot{\mathbf{I}}$ is small and negligible.
* **Rapid Jettison / Catastrophic Separation:** $\dot{\mathbf{I}}$ spikes abruptly. Retaining the $\dot{\mathbf{I}}\boldsymbol{\omega}$ term guarantees conservative rotational dynamics without artificial energy generation.

---

## 5. External Stores & Weapon Release Dynamics

While fuel burn is continuous, weapons employment and drop tank jettison introduce discrete step-change discontinuities.

### 5.1 MIL-STD-1760 & Ejection Dynamics

Carriage stores interface via **MIL-STD-1760** (using MIL-STD-1553 bus or HS1760 Fibre Channel):
1. **Separation Trigger:** The Stores Management System (SMS) sends the "Commit to Separate" command.
2. **Pyrotechnic Ejection:** Explosive cartridges fire, opening mechanical hooks and driving pneumatic ejection plungers downward.
3. **Step Removal:** The instant the mechanical interlock discrete opens, the store mass $m_k$, inertia $\mathbf{I}_k$, and station vector are stripped from global summation arrays.
4. **Reaction Impulse:** An equal and opposite vertical/rotational reaction impulse ($J_{\text{eject}} = \int F_{\text{plunger}} dt$) is injected onto the aircraft body.

---

### 5.2 Lateral Asymmetry & Roll Trim Coupling

Releasing an outboard store (e.g., $1,000\text{ kg}$ bomb on right wing) induces severe lateral asymmetry:
1. **Immediate COM Shift:** Global $Y_{\text{cg}}$ shifts left ($\Delta Y_{\text{cg}} < 0$).
2. **Induced Rolling Moment:** Under vertical load factor $n_z$, gravity and inertial acceleration generate a continuous roll torque:
   $$L_{\text{asym}} = \Delta Y_{\text{cg}} \cdot W \cdot n_z$$
   where $W = m_{\text{total}} \cdot g$.
3. **Induced Yawing Moment:** The retaining store on the opposite wing generates asymmetric parasite drag, creating yaw that couples into roll via the aerodynamic dihedral effect.

#### Safety Limits & Spin Susceptibility
Flight manuals define maximum allowable lateral asymmetry (in $\text{in}\cdot\text{lb}$ or $\text{N}\cdot\text{m}$). For example, flight test data on the AV-8B Harrier revealed that neutral-stick recoveries from spin were $100\%$ successful only up to $12,000\text{ in}\cdot\text{lb}$ of asymmetry; beyond that, uncompensated lateral COM migration causes immediate departure from controlled flight.

---

## 6. C++ Architecture for Chaos Async Physics Integration

In Unreal Engine 5, rigid-body physics runs on the dedicated Chaos Physics Thread (PT) via `FAircraftPhysicsAsync`. Mutating physics state from the Game Thread (GT) or Blueprints causes fatal race conditions and physics explosions.

### 6.1 Thread Synchronization via `TSimCallbackObject`

The Game Thread and Physics Thread communicate strictly through lock-free double buffering:
1. **GT Pre-Physics Tick:** Game logic integrates fuel burn rates, computes variable tank arrays, and populates `FAircraftAsyncInput`.
2. **PT Callback (`OnPreSimulate_Internal`):** Physics thread safely consumes the input buffer and mutates the Chaos rigid particle before integrating dynamics.
3. **PT Output Buffer (`FAircraftAsyncOutput`):** Physics results are returned to the Game Thread for visuals, animation, and HUD telemetry.

#### Table 2: Async Input Buffer Data Layout (`FAircraftAsyncInput`)
| Data Type | Variable Name | Description |
|---|---|---|
| `float` | `TotalMass` | Integrated mass ($m_{\text{empty}} + m_{\text{fuel}} + m_{\text{stores}}$) |
| `FVector` | `CenterOfMassOffset` | Computed $(X_{\text{cg}}, Y_{\text{cg}}, Z_{\text{cg}})$ relative to actor origin |
| `FVector` | `InertiaTensorDiagonal` | Computed principal moments $(I_{xx}, I_{yy}, I_{zz})$ |
| `FVector` | `ExternalForces` | Aerodynamic lift, drag, and thrust force vectors |

---

### 6.2 Safe Manipulation of Chaos Rigid Particle (`FPBDRigidParticleHandle`)

Direct mutations must occur strictly inside `FAircraftPhysicsAsync::OnPreSimulate_Internal`:

```cpp
void FAircraftPhysicsAsync::OnPreSimulate_Internal(
    Chaos::FReal Dt,
    const FAircraftAsyncInput& AsyncInput)
{
    Chaos::FPBDRigidParticleHandle* RigidParticle = GetRigidParticle();
    if (!RigidParticle)
    {
        return;
    }

    // 1. Thread-safe mass override
    RigidParticle->SetM(AsyncInput.TotalMass);

    // 2. Thread-safe Center of Mass offset
    RigidParticle->SetCenterOfMass(AsyncInput.CenterOfMassOffset);

    // 3. Thread-safe inertia tensor override
    Chaos::FMatrix33 InertiaMatrix = AsyncInput.ComputeFullInertiaMatrix();
    RigidParticle->SetI(InertiaMatrix);

    // 4. Forces and torques now naturally evaluate with accurate COM moment arms
}
```

---

## 7. Real-World Benchmark Aircraft Profiles

| Parameter | F-16C Block 50 | Boeing 777-200ER | Cessna 172S | MQ-9 Reaper |
|---|---|---|---|---|
| **Operating Empty Weight (OEW)** | $8,570\text{ kg}~(18,900\text{ lb})$ | $138,100\text{ kg}~(304,500\text{ lb})$ | $767\text{ kg}~(1,691\text{ lb})$ | $2,223\text{ kg}~(4,900\text{ lb})$ |
| **Max Takeoff Weight (MTOW)** | $19,200\text{ kg}~(42,300\text{ lb})$ | $297,550\text{ kg}~(656,000\text{ lb})$ | $1,157\text{ kg}~(2,550\text{ lb})$ | $4,763\text{ kg}~(10,500\text{ lb})$ |
| **Internal Fuel Capacity** | $3,175\text{ kg}~(7,000\text{ lb})$ | $117,340\text{ kg}~(258,700\text{ lb})$ | $144\text{ kg}~(318\text{ lb})$ | $1,814\text{ kg}~(4,000\text{ lb})$ |
| **Fuel Mass Fraction** ($m_{\text{fuel}} / \text{MTOW}$) | $\sim 35\%$ | $\sim 39\%$ | $\sim 12.5\%$ | $\sim 38\%$ |
| **COM Shift Range** ($\Delta X_{\text{cg}}$) | $\sim 0.15\text{ m}$ | $\sim 1.20\text{ m}$ | $\sim 0.08\text{ m}$ | $\sim 0.25\text{ m}$ |
| **Static Margin (Unaugmented)** | Relaxed ($-5\%$ to $-2\%$) | Positive ($+10\%$ to $+25\%$) | Positive ($+15\%$) | Positive ($+8\%$) |
| **Max Roll Inertia** ($I_{xx}$) | Full: $\sim 12,800\text{ kg}\cdot\text{m}^2$ | Full: $\sim 11,200,000\text{ kg}\cdot\text{m}^2$ | Full: $\sim 1,285\text{ kg}\cdot\text{m}^2$ | Full: $\sim 18,500\text{ kg}\cdot\text{m}^2$ |
| **Min Roll Inertia** ($I_{xx}$) | Empty: $\sim 9,400\text{ kg}\cdot\text{m}^2$ | Empty: $\sim 6,800,000\text{ kg}\cdot\text{m}^2$ | Empty: $\sim 1,120\text{ kg}\cdot\text{m}^2$ | Empty: $\sim 11,200\text{ kg}\cdot\text{m}^2$ |

---

## 8. Arcade Fallback Mode Specification

For arcade flight or casual gameplay, variable mass dynamics can be bypassed via modular boolean configuration flags:

* **`bool bInfiniteFuel = true`:**
  - Clamps $\dot{m}_f = 0$.
  - Disables fuel burn differential solvers, automated crossfeed logic, and slosh calculations.
  - Fuel tanks stay at initialized levels; no CPU overhead on every tick.
* **`bool bFreezeCenterOfMass = true`:**
  - Center of Mass and inertia tensor are cached once during aircraft initialization and never updated.
  - Stores/weapon release detaches visual meshes and collision profiles, but suppresses mass and COM updates to the physics solver.
  - No asymmetric trim drift, no roll trim requirements, and zero risk of departure from controlled flight due to store imbalances.

---

## 9. Authoritative References & Literature

* Roskam, Jan: *Airplane Design, Part V: Component Weight Estimation*, DARcorporation.
* Nelson, Robert C.: *Flight Stability and Automatic Control* (Second Edition), McGraw-Hill.
* Stevens, Brian L., and Frank L. Lewis: *Aircraft Control and Simulation: Dynamics, Controls Design, and Autonomous Systems*, John Wiley & Sons.
* MIL-STD-1760E: *Department of Defense Interface Standard for Aircraft/Store Electrical Interconnection System*.
* FAA-H-8083-1B: *Aircraft Weight and Balance Handbook*, Federal Aviation Administration.
* NASA TP-1981: *Flight Test Evaluation of an Aircraft Pitch Active Control System (PACS) at Negative Static Margins*.