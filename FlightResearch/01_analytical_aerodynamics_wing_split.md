# Research Dossier 01: Analytical Multi-Station Aerodynamics (Bone-Free Wing Split)

**Subtitle:** Analytical Multi-Station Aerodynamics for Fixed-Wing Flight Simulation without Skeletal Bone Arrays: Mathematical Formulations, Emergent Spin Dynamics, and Cache-Aligned Asynchronous Architecture

---

## 1. Introduction to the Multi-Station Paradigm

High-fidelity fixed-wing flight simulation requires balancing computational fluid dynamics (CFD) accuracy with the microsecond time budget of an asynchronous, high-frequency physics thread ($400\text{ Hz}$ to $1000\text{ Hz}$). 

Historically, flight dynamics engines have bifurcated into two extremes:
* **Lumped Point-Mass Models:** The aircraft is abstracted as a single infinitesimal node at its Center of Mass (COM). This approach relies on global stability derivatives to prescribe motion, heavily scripting complex flight regimes such as autorotation, asymmetric stalls, and crosswind ground effect.
* **Vortex Lattice (VLM) & Finite-Element Strip Theory:** The airframe is discretized into dense arrays of panels or spanwise strips. While accurate, the computational overhead introduces severe bottlenecks incompatible with high-frequency physics tick budgets.

### The Analytical Four-Station Solution
The **analytical four-station decomposition model** synthesizes the physical richness of strip theory with the microsecond performance of a lumped-mass solver by resolving the airframe into exactly four macroscopic aerodynamic stations:
1. **Left Semi-Wing**
2. **Right Semi-Wing**
3. **Horizontal Stabilator / Elevator**
4. **Vertical Fin / Rudder**

```
                       [ Vertical Fin / Rudder ]
                                  |
   [ Left Semi-Wing ] --- [ Center of Mass ] --- [ Right Semi-Wing ]
                                  |
                     [ Horizontal Stabilator ]
```

### Elimination of Skeletal Bone Arrays
Crucially, this model **does not require skeletal bones or bone arrays** for aerodynamic physics. In modern Data-Oriented Design (DOD), traversing skeletal hierarchies and pointer-chasing through scene graphs destroys CPU cache locality and defeats SIMD vectorization pipelines. 

Instead, all four aerodynamic centers are derived analytically from bulk geometric parameters ($b, S, \lambda, \Lambda, l_t$) and stored in a flattened, cache-aligned data structure relative to the aircraft Center of Mass.

---

## 2. Geometric Station Positioning & Morphological Decomposition

The fundamental prerequisite for resolving multi-station aerodynamics is the spatial positioning of the aerodynamic center (AC) for each station. The aerodynamic center is the chordwise point where the pitching moment coefficient ($C_m$) remains invariant with respect to angle of attack ($\frac{\partial C_m}{\partial \alpha} = 0$).

### 2.1 Semi-Wing Aerodynamic Center Derivations

The analytical derivations leverage bulk design parameters:
* Total wingspan: $b$
* Reference wing area: $S$
* Root chord: $c_{\text{root}}$
* Taper ratio: $\lambda = c_{\text{tip}} / c_{\text{root}}$
* Quarter-chord sweep angle: $\Lambda_{c/4}$

#### Mean Aerodynamic Chord (MAC)
For a straight-tapered or trapezoidal planform, the length of the Mean Aerodynamic Chord ($\bar{c}$) is defined through integral geometry:

$$\bar{c} = \frac{2}{3} c_{\text{root}} \left( \frac{1 + \lambda + \lambda^2}{1 + \lambda} \right)$$

#### Lateral Aerodynamic Center Coordinate ($y_{\text{ac}}$)
Integrating the chord distribution across the semi-span yields the lateral coordinate of the aerodynamic center:

$$y_{\text{ac}} = \frac{b}{6} \left( \frac{1 + 2\lambda}{1 + \lambda} \right)$$

* **High Taper ($\lambda \to 0$):** Shifts $y_{\text{ac}}$ inboard toward the root, decreasing structural wing-root bending moments but reducing roll inertia sensitivity.
* **Rectangular Wing ($\lambda = 1$):** Isolates the aerodynamic center at one-quarter of the semi-span:
  $$y_{\text{ac}} = \frac{b}{4}$$

#### Longitudinal Aerodynamic Center Coordinate ($x_{\text{ac}}$)
Accounting for wing sweep via USAF DATCOM Section 4.1.3, the longitudinal position relative to the wing root leading-edge apex is:

$$x_{\text{ac, apex}} = y_{\text{ac}} \tan(\Lambda_{\text{LE}}) + 0.25\bar{c}$$

* **Compressible / Supersonic Shift:** At subsonic speeds ($M < M_{\text{crit}}$), the AC resides at the quarter-chord ($0.25\bar{c}$). In supersonic flow, shock wave formation redistributes the pressure envelope aft toward the half-chord ($0.50\bar{c}$). A Mach-dependent dynamic scalar shifts $x_{\text{ac}}$ accordingly.

---

### 2.2 Translation to Aircraft Body Reference Frame

Station coordinates are expressed in the aircraft body-fixed reference frame relative to the Center of Mass $(x_{\text{com}}, y_{\text{com}}, z_{\text{com}})$:

$$\mathbf{r}_{\text{right\_wing}} = \begin{bmatrix} x_{\text{com}} - x_{\text{ac}} \\ +y_{\text{ac}} \\ z_{\text{ac}} - z_{\text{com}} \end{bmatrix}, \quad \mathbf{r}_{\text{left\_wing}} = \begin{bmatrix} x_{\text{com}} - x_{\text{ac}} \\ -y_{\text{ac}} \\ z_{\text{ac}} - z_{\text{com}} \end{bmatrix}$$

#### Table 1: Aerodynamic Station Geometric Coordinate Layout
| Station Designation | Longitudinal Coordinate ($X$) | Lateral Coordinate ($Y$) | Vertical Coordinate ($Z$) |
|---|---|---|---|
| **Right Semi-Wing** | $x_{\text{com}} - x_{\text{ac}}$ | $+y_{\text{ac}}$ | $z_{\text{ac}} - z_{\text{com}}$ |
| **Left Semi-Wing** | $x_{\text{com}} - x_{\text{ac}}$ | $-y_{\text{ac}}$ | $z_{\text{ac}} - z_{\text{com}}$ |
| **Horizontal Tail** | $x_{\text{com}} - x_{\text{ht\_ac}}$ | $0$ (Centerline) | $z_{\text{ht}} - z_{\text{com}}$ |
| **Vertical Fin** | $x_{\text{com}} - x_{\text{vt\_ac}}$ | $0$ (Centerline) | $z_{\text{vt}} - z_{\text{com}}$ |

> [!NOTE]
> The vertical offset ($z_{\text{vt}}$) of the vertical fin is essential: sideforce generated on the rudder acts above the Center of Mass, creating natural aerodynamic roll-yaw coupling (dihedral effect) from first principles.

---

## 3. Local Flow Kinematics & Velocity Vector Resolution

In a lumped point-mass model, dynamic stability derivatives like roll damping ($C_{l_p}$) and yaw damping ($C_{n_r}$) must be evaluated via lookup tables and injected as synthetic torques. In this multi-station model, **damping moments emerge naturally from localized kinematics**.

### 3.1 Velocity Kinematics at Each Station

The incident relative velocity vector at any station $i$ superimposes translational velocity, rigid-body angular rotation, and ambient atmospheric wind:

$$\mathbf{V}_i = \mathbf{V}_{\text{com}} + (\boldsymbol{\omega} \times \mathbf{r}_i) - \mathbf{V}_{\text{wind\_local}}$$

where $\mathbf{V}_{\text{com}} = [u, v, w]^T$ and $\boldsymbol{\omega} = [p, q, r]^T$.

Expanding the cross-product yields scalar velocity components $[u_i, v_i, w_i]^T$:

$$u_i = u + (q z_i - r y_i)$$

$$v_i = v + (r x_i - p z_i)$$

$$w_i = w + (p y_i - q x_i)$$

### 3.2 Local Flow Angles & Dynamic Pressure

From these components, local Angle of Attack ($\alpha_i$), Sideslip ($\beta_i$), and Dynamic Pressure ($q_i$) are calculated independently per station:

$$\alpha_i = \arctan\left(\frac{w_i}{u_i}\right)$$

$$\beta_i = \arcsin\left(\frac{v_i}{\|\mathbf{V}_i\|}\right)$$

$$V_{\infty, i} = \sqrt{u_i^2 + v_i^2 + w_i^2}, \quad q_i = \frac{1}{2} \rho V_{\infty, i}^2$$

#### Table 2: Kinematic Variables & Physical Impact on Stability
| Kinematic Variable | Mathematical Formulation | Physical Impact on Aircraft Stability |
|---|---|---|
| **Local Normal Velocity ($w_i$)** | $w + (p y_i - q x_i)$ | Modulates local AoA; source of **organic roll damping** ($C_{l_p}$) and **pitch damping** ($C_{m_q}$). |
| **Local Axial Velocity ($u_i$)** | $u + (q z_i - r y_i)$ | Modulates dynamic pressure; source of asymmetric wing drag during yaw. |
| **Local Lateral Velocity ($v_i$)** | $v + (r x_i - p z_i)$ | Modulates local sideslip; source of **organic yaw damping** ($C_{n_r}$) and dihedral effect. |

### 3.3 The Emergence of Organic Roll Damping
During a right roll rate ($p > 0$):
* **Right Wing ($y_R > 0$):** $w_R = w + p y_R \implies \alpha_R$ increases $\implies$ Lift increases.
* **Left Wing ($y_L < 0$):** $w_L = w - p |y_L| \implies \alpha_L$ decreases $\implies$ Lift decreases.
* **Resultant Torque:** Differential lift creates a restoring counter-rolling moment ($-\Delta L_{\text{roll}}$) directly proportional to roll rate $p$. **Roll damping emerges from pure geometry without empirical $C_{l_p}$ lookups.**

---

## 4. Non-Linear Post-Stall Regimes: Asymmetric Stall & Natural Spin Entry

Lumped-mass flight models cannot simulate departures from controlled flight, forcing developers to use scripted "spin modes." The analytical multi-station model produces **natural, unscripted spins and autorotation** via non-linear post-stall aerodynamics.

```
       [ Uncoordinated Yaw (r > 0) + High AoA ]
                          |
   +----------------------+----------------------+
   |                                             |
[ Advancing Left Wing ]               [ Retreating Right Wing ]
- Higher local airspeed (u_L)         - Decreased local airspeed
- Attached boundary layer             - Exceeds alpha_crit (Dynamic Stall)
- High lift, low form drag            - Massive lift loss, drag spike
   |                                             |
   +----------------------+----------------------+
                          |
            [ Severe Roll + Yaw Divergence ]
                          |
             [ Self-Sustaining Autorotation (Spin) ]
```

### 4.1 Asymmetric Stall Dynamics
1. **Critical Angle of Attack ($\alpha_{\text{crit}}$):** Beyond $\alpha_{\text{crit}}$, boundary layer separation causes a sudden drop in lift ($C_L$) and an exponential surge in form drag ($C_D$) (NACA Report 824).
2. **Dynamic Stall Lag (Leishman-Beddoes Model):** Under rapid pitch/roll rates, vortex shedding temporarily delays stall, creating hysteresis loops modeled via first-order lag states.
3. **Cross-Coupled Instability:**
   - **Asymmetric Lift Loss:** The stalled wing suffers drastic lift loss while the opposite wing remains flying, creating a violent rolling moment toward the stalled wing.
   - **Induced & Form Drag Disparity:** The stalled wing experiences massive separated pressure drag, while the flying wing has low drag. This creates an intense adverse yawing moment toward the stalled wing.
   - **Coupled Autorotation:** The induced roll and yaw moments feed into each other, locking the aircraft into a sustained spin (matching NASA Langley 20-Foot Vertical Spin Tunnel research, NASA TP-1076). Recovery occurs organically only when the pilot deflects controls to restore attached flow.

---

## 5. Wake Interference: Downwash Gradients & Tail Dynamic Pressure

### 5.1 Downwash Angle ($\epsilon$) & Transport Delay

The lifting semi-wings deflect freestream airflow downward, creating downwash at the horizontal tail:

$$\epsilon = \epsilon_0 + \frac{\partial \epsilon}{\partial \alpha} \alpha_{\text{wing}}$$

Because vortex structures take finite time to travel from wing to tail, a physical **transport delay** ($\tau$) occurs:

$$\tau = \frac{x_{\text{ht}} - x_{\text{wing}}}{V_\infty}$$

Rather than maintaining a heavy ring buffer of historical angles, this is integrated on the physics thread as a continuous first-order state-space lag ODE:

$$\dot{\epsilon}_{\text{delayed}} = \frac{1}{\tau} (\epsilon_{\text{steady}} - \epsilon_{\text{delayed}})$$

The effective Angle of Attack at the horizontal tail station is:

$$\alpha_{\text{ht}} = \alpha_{\text{com}} - \epsilon_{\text{delayed}} + i_t + \frac{q (x_{\text{ht}} - x_{\text{com}})}{V_\infty}$$

where $i_t$ is the tailplane incidence angle.

---

### 5.2 Tail Dynamic Pressure Deficit ($\eta_t$)

The horizontal tail operates partially within the momentum deficit of the wing/fuselage wake:

$$\eta_t = \frac{q_{\text{tail}}}{q_\infty}$$

#### Table 3: Tail Configuration Wake Immersion & Deep Stall Susceptibility
| Tail Configuration | Typical Cruise $\eta_t$ | High AoA / Stall $\eta_t$ | Physical Wake Implication |
|---|---|---|---|
| **Conventional Low Tail** | $0.85 - 0.95$ | $0.95 - 1.00$ | Wing wake passes entirely above the tail during high AoA; maintains elevator authority. |
| **T-Tail Configuration** | $0.95 - 1.00$ | $0.20 - 0.40$ | Wing turbulent wake engulfs tail during deep stall; causes near-total loss of elevator authority. |
| **Cruciform Mid-Tail** | $0.90 - 0.95$ | $0.60 - 0.80$ | Partial wake immersion depending on wing flap and angle of attack settings. |

---

## 6. Proximity Aerodynamics: Differential Ground Effect in Banked Flight

Within one wingspan of the runway ($h \le b$), ground proximity suppresses wingtip vortex development and flattens downwash, increasing lift slope and reducing induced drag.

### 6.1 Induced Drag & Lift Modifications
* **Wieselsberger Induced Drag Reduction:**
  $$C_{D_i, \text{ge}} = C_{D_i, \infty} (1 - \sigma), \quad \text{where } \sigma = e^{-2.48(2h/b)^{0.768}}$$
* **Torenbeek Lift-Slope Augmentation:** Lift curve slope $C_{L\alpha}$ steepens near the ground, generating more lift per degree of AoA.

### 6.2 Lateral Ground Cushioning in Banked Flight
During a crosswind de-crab or banked landing, each semi-wing operates at a distinct physical altitude:

$$h_{\text{right}} = h_{\text{com}} - z_{\text{ac}} \cos(\phi) + y_{\text{ac}} \sin(\phi)$$

$$h_{\text{left}} = h_{\text{com}} - z_{\text{ac}} \cos(\phi) - y_{\text{ac}} \sin(\phi)$$

```
                     \   (Left Wing: Higher altitude, lower ground effect)
                      \
                       \--- [ Aircraft COM ]
                             \
                              \  (Right Wing: Lower altitude, intense ground cushion)
======================================= Runway =======================================
```

If banked right ($\phi > 0$), $h_{\text{right}} < h_{\text{left}}$:
* The right wing experiences a much stronger induced drag reduction and lift boost than the left wing.
* This lift disparity generates an organic **restoring counter-roll moment** ("ground cushion") that naturally resists ground strikes.

---

## 7. High-Performance Software Architecture: Lock-Free C++

To ensure numerical stability during violent spin entries, rigid-body aerodynamic ODEs execute at $400\text{ Hz}$ to $1000\text{ Hz}$ on the Physics Thread, while rendering occurs asynchronously at $60\text{ Hz}$ to $144\text{ Hz}$ on the Game Thread. 

Using traditional mutexes introduces priority inversions and physics jitter. Instead, a **cache-aligned, lock-free double-buffered architecture** with explicit memory barriers guarantees maximum performance.

```cpp
#include <atomic>
#include <new>

// Cache line alignment to prevent false sharing under the MESI cache coherence protocol
#ifdef __cpp_lib_hardware_interference_size
    constexpr std::size_t CACHE_LINE_SIZE = std::hardware_destructive_interference_size;
#else
    constexpr std::size_t CACHE_LINE_SIZE = 64;
#endif

// Plain Old Data (POD) structure, strictly allocation-free.
// Represents the macroscopic aerodynamic state at a given physics tick.
struct alignas(CACHE_LINE_SIZE) FAircraftAeroPhysicsState
{
    // Rigid body kinematics
    double Position[3];
    double Quaternion[4];
    double LinearVelocity[3];
    double AngularVelocity[3];
    
    // Aerodynamic station states for telemetry, animation & audio
    double LocalAoALeftWing;
    double LocalAoARightWing;
    double TailDynamicPressureRatio;
    bool bLeftWingStalled;
    bool bRightWingStalled;
    
    // Memory validation flag
    bool bIsValid;
};

// Lock-free double-buffer container utilizing atomic Acquire-Release semantics
class FAsyncPhysicsStateBuffer
{
private:
    FAircraftAeroPhysicsState States[2];
    alignas(CACHE_LINE_SIZE) std::atomic<int32> ReadIndex{0};
    alignas(CACHE_LINE_SIZE) std::atomic<int32> LatestCompleteIndex{0};

public:
    FAsyncPhysicsStateBuffer()
    {
        States[0].bIsValid = false;
        States[1].bIsValid = false;
    }

    // Executed EXCLUSIVELY by the high-frequency Physics Thread
    void WriteNewState(const FAircraftAeroPhysicsState& NewState)
    {
        int32 CurrentRead = ReadIndex.load(std::memory_order_acquire);
        int32 WriteIndex = 1 - CurrentRead;
        
        States[WriteIndex] = NewState;
        States[WriteIndex].bIsValid = true;
        
        LatestCompleteIndex.store(WriteIndex, std::memory_order_release);
    }

    // Executed EXCLUSIVELY by the Render / Game Thread
    FAircraftAeroPhysicsState ReadLatestState()
    {
        int32 Latest = LatestCompleteIndex.load(std::memory_order_acquire);
        
        int32 CurrentRead = ReadIndex.load(std::memory_order_relaxed);
        while (CurrentRead != Latest && 
               !ReadIndex.compare_exchange_weak(CurrentRead, Latest, 
                                                std::memory_order_release, 
                                                std::memory_order_relaxed))
        {
            // Lock-free CAS resolves race without thread preemption
        }
        
        return States[Latest];
    }
};
```

---

## 8. Real-World Benchmark Aircraft Profiles

Empirical validation using real-world geometric parameters across representative aircraft classes:

| Parameter | F-16C Block 50 | Boeing 777-200ER | Cessna 172S | MQ-9 Reaper |
|---|---|---|---|---|
| **Class** | Supersonic Fighter | Widebody Airliner | General Aviation | MALE Turboprop UAV |
| **Wing Area ($S$)** | $27.87\text{ m}^2$ | $427.8\text{ m}^2$ | $16.16\text{ m}^2$ | $11.50\text{ m}^2$ |
| **Wingspan ($b$)** | $9.45\text{ m}$ | $60.90\text{ m}$ | $11.00\text{ m}$ | $20.00\text{ m}$ |
| **Mean Chord ($\bar{c}$)** | $3.00\text{ m}$ | $7.02\text{ m}$ | $1.49\text{ m}$ | $0.65\text{ m}$ |
| **Taper Ratio ($\lambda$)** | $0.227$ | $0.285$ | $0.670$ | $0.450$ |
| **Sweep ($\Lambda_{c/4}$)** | $40.0^\circ$ | $31.6^\circ$ | $0.0^\circ$ | $0.0^\circ$ |
| **Lateral AC ($y_{\text{ac}}$)** | $1.87\text{ m}$ | $12.42\text{ m}$ | $2.57\text{ m}$ | $4.37\text{ m}$ |
| **Tail Arm ($l_t$)** | $4.85\text{ m}$ | $28.50\text{ m}$ | $4.80\text{ m}$ | $5.20\text{ m}$ |
| **Tail Type** | Low All-Moving Stab | Low Conventional Tail | High-Mounted Stab | V-Tail Configuration |

---

## 9. Arcade Fallback Mode Specification

* **Toggle:** `bool bEnableMultiStationAero = false`
* **Fallback Behavior:**
  - Station offsets ($x_i, y_i, z_i$) are overridden to $(0, 0, 0)$.
  - The local kinematics cross-product collapses to uniform translational velocity:
    $$\mathbf{V}_i = \mathbf{V}_{\text{com}} + (\boldsymbol{\omega} \times \mathbf{0}) = \mathbf{V}_{\text{com}}$$
  - Local flow angles ($\alpha, \beta$) and dynamic pressure ($q$) are identical across all surfaces.
  - Asymmetric stalling, autorotation, and spin entry are impossible; stalls are symmetric and benign.
  - Differential ground effect is disabled; ground effect applies as a uniform scalar.
  - Aerodynamic damping is reinjected via linearized Taylor-series stability derivatives ($C_{l_p}, C_{n_r}, C_{m_q}$).

#### Table 4: Multi-Station vs. Arcade Fallback Execution Comparison
| Aerodynamic Phenomenon | Multi-Station (Realistic) Execution | Arcade Fallback (Lumped) Execution |
|---|---|---|
| **Roll Damping ($C_{l_p}$)** | Emerges physically from $\Delta \alpha$ caused by $p \cdot y_{\text{ac}}$ velocity | Scripted via artificial torque: $C_l = C_{l_p} \left(\frac{p b}{2V}\right)$ |
| **Yaw Damping ($C_{n_r}$)** | Emerges physically from $\Delta \beta$ and fin form drag | Scripted via artificial torque: $C_n = C_{n_r} \left(\frac{r b}{2V}\right)$ |
| **Spin Dynamics / Autorotation** | Emerges naturally from post-stall asymmetric lift/drag hysteresis | Mathematically eliminated; requires synthetic override torques |
| **Ground Effect Proximity** | Differential cushion creates organic restoring roll moments | Symmetrical scalar applied uniformly; bank angle ignored |

---

## 10. Authoritative References & Literature

* USAF Stability and Control DATCOM: *Design Air Force Flight Dynamics Laboratory*, AFFDL-TR-70-164.
* Roskam, Jan: *Airplane Flight Dynamics and Automatic Flight Controls*, Vol I & II, DARcorporation.
* Leishman, J. Gordon, and T.S. Beddoes: *A Semi-Empirical Model for Dynamic Stall*, Journal of the American Helicopter Society.
* Abbott, Ira H., and Albert E. von Doenhoff: *Theory of Wing Sections: Including a Summary of Airfoil Data*, NACA Report 824 / Dover.
* Chambers, Joseph R., and Ernie L. Bowman: *Stall/Spin Characteristics of Fighter Aircraft*, NASA TP-1076.
* Wieselsberger, C.: *Wing Resistance near the Ground*, ZFM (Zeitschrift für Flugtechnik und Motorluftschiffahrt).
* Torenbeek, Egbert: *Synthesis of Subsonic Airplane Design*, Delft University Press / Springer.