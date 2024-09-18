# Research Dossier 04: Multi-Engine Configurations & Asymmetric Thrust

**Subtitle:** Multi-Engine 3D Mounting Dynamics, Throttle Channel Assignment, and Asymmetric Thrust Physics for Fixed-Wing Flight Simulators: Vector Cross Products, Pitch Coupling, and FAA $V_{\text{mcg}} / V_{\text{mca}}$ Standards

---

## 1. Introduction to Distributed Propulsion Dynamics

Authentic flight simulation requires a **distributed multi-engine architecture** where powerplants are evaluated as independent force-generating particles mounted at discrete three-dimensional coordinates relative to the airframe datum:
* **Centralized Thrust (Arcade/Legacy):** Simplifies propulsion to a single scalar force along the longitudinal axis through the Center of Mass (COM). This cannot simulate pitch-thrust coupling, differential taxi steering, or One-Engine-Inoperative (OEI) asymmetric yaw.
* **Distributed 3D Multi-Engine Architecture:** Engines are mounted at discrete 3D spatial offsets ($\mathbf{P}_{\text{mount}, i}$), with individual thrust orientations ($\mathbf{R}_{\text{eng}, i}$), spool dynamics, and control channels.

```
       [ Under-Wing / Podded Engines: z_mount > z_com ]  --> Nose-Up Pitch (+M) on Power Advance
       [ Centerline Thrust (F-16):   z_mount = z_com ]  --> Pure Longitudinal Acceleration
       [ High-Mounted / Pusher (MQ-9): z_mount < z_com ] --> Nose-Down Pitch (-M) on Power Advance
```

---

## 2. Three-Dimensional Thrust & Torque Integration

### 2.1 Spatial Definition & Vector Formulation

In the standard aerospace body frame (origin at COM, $+X$ forward, $+Y$ right wing, $+Z$ downward):
* **Mount Location:** $\mathbf{P}_{\text{mount}, i} = [x_i, y_i, z_i]^T$ relative to datum.
* **Orientation / Cant Matrix:** $\mathbf{R}_{\text{eng}, i}$ defines pitch incidence and toe-in/toe-out cant angles.
* **Individual Engine Thrust Vector:**
  $$\mathbf{F}_{\text{thrust}, i} = \mathbf{R}_{\text{eng}, i} \begin{bmatrix} T_i \\ 0 \\ 0 \end{bmatrix}$$

Total airframe force is the linear superposition of aerodynamic, gravitational, and distributed thrust vectors:

$$\mathbf{F}_{\text{total}} = \mathbf{F}_{\text{aero}} + \mathbf{F}_{\text{gravity}} + \sum_{i=1}^n \mathbf{F}_{\text{thrust}, i}$$

---

### 2.2 Cross-Product Torque & Dynamic Moment Arms

Propulsion torque ($\boldsymbol{\tau}_{\text{prop}}$) is evaluated via the vector cross-product of the dynamic moment arm and the thrust vector:

$$\boldsymbol{\tau}_i = (\mathbf{P}_{\text{mount}, i} - \mathbf{P}_{\text{com}}) \times \mathbf{F}_{\text{thrust}, i}$$

Expanding into body-axis moments $[L_i, M_i, N_i]^T$:

$$\boldsymbol{\tau}_i = \begin{bmatrix}
(y_i - y_{\text{com}}) F_{z, i} - (z_i - z_{\text{com}}) F_{y, i} \\
(z_i - z_{\text{com}}) F_{x, i} - (x_i - x_{\text{com}}) F_{z, i} \\
(x_i - x_{\text{com}}) F_{y, i} - (y_i - y_{\text{com}}) F_{x, i}
\end{bmatrix} = \begin{bmatrix} L_i \\ M_i \\ N_i \end{bmatrix}$$

* $L_i$: Rolling moment (induced by vertical thrust components or cant angles).
* $M_i$: Pitching moment (**pitch-thrust coupling**).
* $N_i$: Yawing moment (**asymmetric thrust divergence**).

---

### 2.3 Gyroscopic Precession of Engine Rotor Mass

High-speed rotating turbomachinery ($N_1, N_2$ spools) possesses angular momentum $\mathbf{L} = I_{\text{rotor}} \boldsymbol{\omega}_{\text{rotor}}$. Airframe angular pitch or yaw rates ($\boldsymbol{\omega}_{\text{body}}$) induce an orthogonal gyroscopic precession moment:

$$\boldsymbol{\tau}_{\text{gyro}} = \sum_{i=1}^n I_{\text{rotor}, i} (\boldsymbol{\omega}_{\text{rotor}, i} \times \boldsymbol{\omega}_{\text{body}})$$

* **Physical Effect:** Pitching up rapidly in a single-engine aircraft with clockwise rotation induces an unintended rightward yaw torque, requiring pilot/autopilot rudder coordination.

---

## 3. Longitudinal Dynamics: Pitch Coupling Induced by Engine Placement

### 3.1 Under-Wing Podded Engines (e.g., Boeing 777, A320)
* **Geometry:** Nacelles suspended below the wing ($z_i > z_{\text{com}}$, so $\Delta z = z_i - z_{\text{com}} > 0$).
* **Thrust Torque:** Assuming thrust aligns with $+X$:
  $$M = \Delta z \cdot F_x > 0 \quad \implies \text{Nose-Up Pitching Moment}$$
* **Flight Impact:** Advancing power rapidly to Takeoff/Go-Around (TOGA) induces an abrupt, uncommanded pitch-up. If unchecked, the aircraft can pitch into an aerodynamic stall.

### 3.2 High-Mounted & Aft-Pusher Engines (e.g., A-10, MQ-9 Reaper)
* **Geometry:** Engines mounted above the wing/fuselage ($z_i < z_{\text{com}}$, so $\Delta z < 0$).
* **Thrust Torque:**
  $$M = \Delta z \cdot F_x < 0 \quad \implies \text{Nose-Down Pitching Moment}$$
* **Flight Impact:** Advancing power pushes the nose down, requiring proactive aft stick pressure.

### 3.3 Nacelle Aerodynamics Case Study: Boeing 737 MAX & MCAS
* Larger CFM LEAP-1B engines required higher, more forward placement.
* At elevated Angles of Attack, the physical bulk of the forward nacelles creates localized vortex lift ahead of the Center of Mass, inducing an uncommanded pitch-up near stall and violating 14 CFR §25.203(a) stick force gradient requirements.
* Boeing integrated the **Maneuvering Characteristics Augmentation System (MCAS)** to command automated nose-down stabilizer trim ($0.27^\circ/\text{s}$, up to $2.5^\circ$ per cycle) to restore linear stick force gradients.

---

## 4. Asymmetric Thrust & Engine-Out Dynamics (OEI)

During a One-Engine-Inoperative (OEI) failure, thrust asymmetry creates severe lateral-directional divergence:

```
[ Left Engine Failed (Idle/Drag) ] <==================== [ Right Engine Operating (Full Thrust) ]
                                            |
                                            v
               [ Violent Asymmetric Yaw Toward Dead Engine: N_T = F_thrust * y_offset ]
                                            |
                                            v
             [ Induced Sideslip (beta) + Dihedral Roll Into Dead Engine ]
                                            |
             +------------------------------+------------------------------+
             |                                                             |
             v                                                             v
    [ On Ground: V_mcg Limit ]                                    [ Airborne: V_mca Limit ]
    Rudder authority to maintain                                  5 deg bank into live engine
    runway centerline within 30 ft.                               to zero out sideslip drag.
```

### 4.1 Asymmetric Yawing Moment & Sideslip Coupling
$$N_T = F_{\text{thrust, oper}} \cdot (y_{\text{oper}} - y_{\text{com}})$$

1. **Sideslip Generation ($\beta$):** The yawing moment kicks the nose toward the dead engine.
2. **Restoring Rudder Torque:**
   $$N_{\delta r} = q_\infty S b C_{n\delta r} \delta_r$$
   Because dynamic pressure $q_\infty \propto V^2$, rudder control authority decays quadratically as airspeed drops.

---

### 4.2 FAA / EASA Certification Standards: $V_{\text{mcg}}$ and $V_{\text{mca}}$

#### Table 1: Minimum Control Speed on the Ground ($V_{\text{mcg}}$) Certification Parameters (14 CFR §25.149)
| Parameter | Certification Requirement | Physical Rationale |
|---|---|---|
| **Thrust Setting** | Maximum available takeoff thrust | Generates worst-case asymmetric yaw torque ($N_T$). |
| **Nosewheel Steering** | Disengaged / Inactive | Directional control relies purely on aerodynamic rudder ($N_{\delta r}$) and main gear tire forces. |
| **Pedal Force Limit** | $\le 150\text{ lb}~(667\text{ N})$ | Human physical fatigue threshold without hydraulic boost failure. |
| **Lateral Deviation** | $\le 30\text{ ft}~(9.1\text{ m})$ from centerline | Prevents runway excursion during takeoff ground roll. |
| **Center of Gravity** | Most unfavorable aft limit | Shortens the rudder moment arm to the COM, minimizing control authority. |
| **Runway Surface** | Dry pavement | Contaminated runways reduce tire cornering force, drastically increasing $V_{\text{mcg}}$. |

#### Minimum Control Speed in the Air ($V_{\text{mca}}$) & The 5-Degree Bank Rule
In flight, directional control requires banking up to $5^\circ$ toward the operating ("live") engine:
* **Gravitational Side-Force Assist ($W \sin \phi$):**
  $$F_{\text{side}} = W \sin \phi \approx m \cdot g \cdot \sin(5^\circ)$$
  This horizontal component of aircraft weight pulls the airframe sideways against the asymmetric thrust, unloading the vertical stabilizer.
* **Sideslip Reduction:** Banking into the live engine drives aerodynamic sideslip to zero ($\beta \to 0$), eliminating fuselage profile drag and preserving single-engine climb gradient.
* **Wings-Level Danger:** Flying wings-level ($\phi = 0^\circ$) eliminates $W \sin \phi$, forcing total reliance on rudder deflection and causing massive sideslip. For large aircraft, this increases $V_{\text{mca}}$ by up to $30\text{ knots}$, risking sudden vertical fin stall and fatal roll-over.

---

### 4.3 Extreme Multi-Engine Asymmetry: The B-52 Stratofortress Case Study
* The Boeing B-52 utilizes eight engines in four conjoined under-wing twin pods.
* Due to high-speed mach limits on the tail, engineers equipped the B-52 with a narrow rudder of only $10\%$ chord width (compared to $25\%$ on standard transports).
* **The Four-Engine Retransformation Dilemma:** Replacing the eight engines with four modern high-bypass turbofans would mean losing one engine creates an asymmetric yaw torque far exceeding the aerodynamic authority of the narrow $10\%$ rudder. Thus, the B-52J modernization retains the eight-engine configuration (Rolls-Royce F130) to preserve OEI controllability.

---

## 5. Modern Fly-by-Wire Thrust Asymmetry Augmentation

### 5.1 Boeing 777 Thrust Asymmetry Compensation (TAC)
* Monitors differential thrust reported by FADEC.
* When differential thrust exceeds $10\%$, TAC automatically applies hydraulic rudder trim, providing $\approx 95\%$ of the required counter-yaw moment.
* **Degradation / Secondary Mode Risk:** During extreme steady-heading sideslips (e.g., flight testing at Edwards AFB), pitot blanking on the leeward side can latch off ADIRUs, dropping the FBW system into Secondary Flight Control Mode and altering rudder scheduling.

### 5.2 Airbus A320/A330 Beta Target
* Upon engine failure, the Primary Flight Display (PFD) slip indicator changes to a blue **Beta Target** trapezoid.
* Rather than demanding $\beta = 0$, the Flight Augmentation Computer (FAC) computes the optimum **residual slip angle** that minimizes total drag (balancing rudder deflection drag against spoiler/aileron trim drag) to maximize single-engine climb performance.

---

## 6. Throttle Control Channel Mapping

Hardware axis input is decoupled from engine slots via a flexible routing matrix:

#### Table 2: Dynamic Throttle Channel Mapping
| Mapping Mode | Hardware Binding Logic | Operational Use Case |
|---|---|---|
| **Master Throttle** | Single axis broadcasts uniformly to all active engine slots $[0.0\text{--}1.0]$. | Single-engine fighters (F-16) or simplified controls. |
| **Split Left / Right** | Left axis routes to $-Y$ engine slots; Right axis routes to $+Y$ engine slots. | Twin-engine airliners (B777) or differential taxi steering. |
| **Discrete Per-Slot** | Dedicated physical hardware levers map $1:1$ to specific engine slots. | Four-engine transports (C-17, B747) or multi-prop setups. |

#### First-Order Spool Lag Transfer Function (NACA Lewis Laboratory)
$$\frac{N(s)}{WF(s)} = \frac{K}{a(N) s + 1}$$

where time constant $a(N)$ is a non-linear function of current spool speed (large and sluggish at low idle, small and responsive at high power).

---

## 7. Real-World Benchmark Aircraft Profiles

| Parameter | F-16C Block 50 | Boeing 777-200ER | Cessna 172S | MQ-9 Reaper |
|---|---|---|---|---|
| **Engine Configuration** | 1 (Fuselage Centerline) | 2 (Under-Wing Pods) | 1 (Nose Tractor) | 1 (Tail Pusher) |
| **Lateral Mount Offset ($y_i$)** | $0.0\text{ m}$ | $\pm 9.80\text{ m}$ | $0.0\text{ m}$ | $0.0\text{ m}$ |
| **Vertical Offset ($\Delta z$)** | $\sim 0.0\text{ m}$ | $+2.10\text{ m}$ (Below COM) | $+0.20\text{ m}$ | $-0.40\text{ m}$ (Above COM) |
| **Pitch-Thrust Coupling** | Negligible | Strong Nose-Up on TOGA | Mild Nose-Up | Distinct Nose-Down |
| **Thrust Cant Angles** | $0.0^\circ$ Pitch / $0.0^\circ$ Yaw | $+2.5^\circ$ Pitch Up / $0.0^\circ$ | Right & Down Cant | Downward Cant |
| **$V_{\text{mcg}}$ (Ground)** | N/A (Single engine) | $\sim 115\text{ kts}$ | N/A | N/A |
| **$V_{\text{mca}}$ (Air, 5° Bank)** | N/A (Single engine) | $\sim 125\text{ kts}$ | N/A | N/A |

---

## 8. Data-Driven C++ Engine Slot Architecture

```cpp
#pragma once

#include "CoreMinimal.h"
#include "AircraftEngineConfig.h"
#include "AircraftEngineSlot.generated.h"

UENUM(BlueprintType)
enum class EThrottleChannel : uint8
{
    Master,
    Left,
    Right,
    Individual
};

USTRUCT(BlueprintType)
struct FAircraftEngineSlot
{
    GENERATED_BODY()

    // Configuration data asset defining powerplant physical characteristics
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine")
    TObjectPtr<UAircraftEngineConfig> EngineAsset = nullptr;

    // 3D mount offset relative to aircraft reference datum (meters)
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Geometry")
    FVector MountOffsetMeters = FVector::ZeroVector;

    // Local thrust orientation angles (Pitch, Yaw, Roll cant)
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Geometry")
    FRotator MountOrientation = FRotator::ZeroRotator;

    // Throttle input channel routing
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Control Mapping")
    EThrottleChannel AssignedChannel = EThrottleChannel::Master;

    // Engine slot index (0 = Left/Engine 1, 1 = Right/Engine 2, etc.)
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Control Mapping")
    int32 SlotIndex = 0;

    // Visual exhaust socket name on skeletal mesh
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Visuals")
    FName ExhaustSocketName = NAME_None;
};
```

---

## 9. Arcade Fallback Mode Specification

* **Toggle:** `bool bIgnoreAsymmetricThrustTorque = true`
* **Fallback Behavior:**
  - Individual 3D moment arm cross products ($\mathbf{r} \times \mathbf{F}$) and gyroscopic precession ($\boldsymbol{\tau}_{\text{gyro}}$) are completely bypassed.
  - Scalar thrust outputs from all active engines are summed:
    $$T_{\text{total}} = \sum_{i=1}^n T_i$$
  - Total thrust applies as a single force vector along the aircraft forward axis directly through the Center of Mass:
    $$\mathbf{F}_{\text{prop}} = T_{\text{total}} \cdot \mathbf{x}_{\text{body}}, \quad \boldsymbol{\tau}_{\text{prop}} = \mathbf{0}$$
  - No pitch coupling occurs on power advancement.
  - One-Engine-Inoperative (OEI) events cause only loss of forward acceleration; no asymmetric yawing, roll divergence, or rudder trim requirements occur.
  - All throttle channels collapse to a single master throttle axis.

---

## 10. Authoritative References & Literature

* Federal Aviation Administration (FAA): *14 CFR Part 25 — Airworthiness Standards: Transport Category Airplanes* (§25.149: Minimum Control Airspeed).
* FAA Advisory Circular AC 25-7D: *Flight Test Guide for Certification of Transport Category Airplanes*.
* European Union Aviation Safety Agency (EASA): *CS-25 Certification Specifications for Large Aeroplanes*.
* Raymer, Daniel P.: *Aircraft Design: A Conceptual Approach*, AIAA Education Series.
* Nelson, Robert C.: *Flight Stability and Automatic Control*, McGraw-Hill.
* NACA Lewis Laboratory (1948): *Dynamic Response of Gas Turbine Engine Parameters to Fuel Flow Modulation*.