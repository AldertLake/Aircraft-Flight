# Research Dossier 02: Control Surfaces, Aerodynamic Derivatives & Fly-by-Wire (FBW)

**Subtitle:** Aerodynamic Control Surface Derivatives, Actuator Blowback Dynamics, and Hybrid Fly-By-Wire Control Architecture for Fixed-Wing Flight Simulators

---

## 1. Introduction to Hybrid Flight Control Systems

The architectural design of high-fidelity flight simulators requires a synthesized framework unifiying classical aerodynamic principles with modern digital control theory:
* **Direct-Linkage Systems:** Mechanical cable-and-pulley platforms (e.g., Cessna 172, P-51 Mustang) where stick displacement physically articulates control surfaces and transmits aerodynamic hinge moments directly back to the pilot.
* **Fly-By-Wire (FBW) Platforms:** Deeply augmented, computerized flight control systems (e.g., F-16, Boeing 777) where pilot inputs represent maneuvering demands ($C^*$ pitch rate / normal acceleration, roll rate) and digital computers command surface deflections through closed-loop feedback, control allocation, and envelope protection.

A unified simulation architecture must seamlessly resolve exact aerodynamic torque equations, model non-linear actuator dynamics (slew rates, hydraulic torque limits, surface blowback), and execute sophisticated control laws ($C^*$ and $C^*U$) without introducing artificial phase lag or transport delays.

---

## 2. Classical Aerodynamic Control Derivatives & Torque Formulations

In classical flight dynamics, articulating the primary control surfaces—**Elevator** ($\delta_e$), **Ailerons** ($\delta_a$), and **Rudder** ($\delta_r$)—modifies the aerodynamic forces and moments acting on the rigid airframe.

### 2.1 Dynamic Pressure Scaling
Dynamic pressure ($q_\infty$) serves as the fundamental scaling metric for all aerodynamic forces:

$$q_\infty = \frac{1}{2} \rho V^2$$

where $\rho$ is local air density and $V$ is True Airspeed (TAS). Aerodynamic moments scale with wing area ($S$) and characteristic lengths: the Mean Aerodynamic Chord ($\bar{c}$) for pitch, and the wingspan ($b$) for roll and yaw.

---

### 2.2 Dimensionless Stability & Control Derivatives

The total aerodynamic moment vector is expanded via a first-order Taylor series around a trimmed flight condition:

#### Pitching Moment ($M$)
Longitudinal control is governed by elevator deflection ($\delta_e$), static stability ($C_{m\alpha}$), and pitch damping ($C_{mq}$):

$$M = q_\infty S \bar{c} \left( C_{m0} + C_{m\alpha}\alpha + C_{mq}\frac{q \bar{c}}{2V} + C_{m\delta e}\delta_e + C_{m\dot{\alpha}}\frac{\dot{\alpha}\bar{c}}{2V} \right)$$

* $C_{m\delta e}$: Elevator control effectiveness derivative ($\text{rad}^{-1}$).
* $C_{mq}$: Pitch rate damping derivative.

#### Rolling Moment ($L$)
Lateral control is governed by aileron deflection ($\delta_a$), dihedral effect ($C_{l\beta}$), roll damping ($C_{lp}$), and yaw-roll coupling ($C_{lr}, C_{l\delta r}$):

$$L = q_\infty S b \left( C_{l0} + C_{l\beta}\beta + C_{lp}\frac{pb}{2V} + C_{lr}\frac{rb}{2V} + C_{l\delta a}\delta_a + C_{l\delta r}\delta_r \right)$$

* $C_{l\delta a}$: Primary aileron roll derivative.
* $C_{l\delta r}$: Roll moment induced by rudder deflection (rudder sideforce acting above COM).

#### Yawing Moment ($N$)
Directional control is governed by rudder deflection ($\delta_r$), directional stability ($C_{n\beta}$), yaw damping ($C_{nr}$), and aileron adverse yaw ($C_{n\delta a}$):

$$N = q_\infty S b \left( C_{n0} + C_{n\beta}\beta + C_{np}\frac{pb}{2V} + C_{nr}\frac{rb}{2V} + C_{n\delta a}\delta_a + C_{n\delta r}\delta_r \right)$$

* $C_{n\delta r}$: Primary rudder yaw derivative.
* $C_{n\delta a}$: **Adverse yaw derivative** (downward-deflecting aileron generates higher induced drag than upward-deflecting one, yawing the nose opposite to the roll).

#### Side Force ($Y$)
Rudder deflection generates direct lateral sideforce:

$$Y = q_\infty S \left( C_{y0} + C_{y\beta}\beta + C_{yp}\frac{pb}{2V} + C_{yr}\frac{rb}{2V} + C_{y\delta r}\delta_r \right)$$

---

### 2.3 Aeroelasticity & High-Speed Control Reversal

At extreme dynamic pressures ($q_\infty$), aerodynamic loads induce structural torsional deflection in the wing structure:
* Downward aileron deflection increases local lift but twists the wing leading edge downward.
* If dynamic pressure exceeds the **critical reversal pressure** ($q_{\text{reversal}}$), structural twist overpowers aileron camber lift, causing **control reversal** (commanding right roll physically causes left roll).

$$\left(C_{l\delta a}\right)_{\text{effective}} = C_{l\delta a, \text{rigid}} \left( 1 - \frac{q_\infty}{q_{\text{reversal}}} \right)$$

---

## 3. Actuator Dynamics, Hinge Moments & Surface Blowback

Control surfaces are driven by mechanical linkages, hydraulic actuators, or electromechanical servos subject to intense aerodynamic resistive moments.

### 3.1 Aerodynamic Hinge Moment Expansion

The aerodynamic torque generated about a control surface hinge line ($H_s$) is formulated as:

$$H_s = C_{hs} \cdot q_\infty \cdot S_s \cdot \bar{c}_s$$

where $S_s$ is the surface area, $\bar{c}_s$ is the surface mean chord, and the dimensionless hinge moment coefficient $C_{hs}$ expands linearly:

$$C_h = C_{h0} + C_{h\alpha}\alpha + C_{h\delta}\delta + C_{h\delta t}\delta_t$$

* $C_{h\alpha}$: Hinge moment due to angle of attack (aerodynamic floating tendency).
* $C_{h\delta}$: Hinge moment due to surface deflection (restoring tendency).
* $C_{h\delta t}$: Hinge moment generated by aerodynamic trim tabs.

---

### 3.2 Actuator Torque Limits & Aerodynamic Blowback

Every hydraulic or electric actuator has a maximum design stall torque ($H_{\max}$). When dynamic pressure is high enough that $H_s > H_{\max}$, the actuator cannot achieve the commanded deflection angle:

$$\delta_{\text{effective}} = \operatorname{sgn}(\delta_{\text{cmd}}) \cdot \min\left( |\delta_{\text{cmd}}|, \, \left| \frac{H_{\max}}{q_\infty S_s \bar{c}_s C_{h\delta}} - \frac{C_{h0} + C_{h\alpha}\alpha}{C_{h\delta}} \right| \right)$$

* **Physical Result:** During high-speed dives, control surface deflection is restricted ("surface blowback"), limiting pull-up G authority and enforcing realistic structural recovery envelopes.

---

### 3.3 Slew Rate Limits & Category II Pilot-Induced Oscillations (PIO)

Actuators exhibit finite velocity, modeled as a first-order lag with rate clamping:

$$\dot{\delta} = \frac{1}{\tau_{\text{act}}} (\delta_{\text{cmd}} - \delta), \quad \text{subject to } |\dot{\delta}| \le \dot{\delta}_{\max}$$

```
[ Commanded Deflection delta_cmd ]
              |
              v
[ Software Rate Limiter (SWRL) ] ---> Clamps rate to +/- delta_dot_max
              |
              v
  [ Actuator First-Order Lag ]   ---> tau_act (Hydraulic / Electric time constant)
              |
              v
 [ Hinge Moment Blowback Clamp ] ---> Clamps deflection if H_s > H_max
              |
              v
[ Physical Surface Deflection delta ]
```

> [!WARNING]
> Actuator rate saturation introduces severe phase lag ($\sim 90^\circ$ to $180^\circ$) into the closed-loop flight control system. If uncompensated, this triggers **Category II Pilot-Induced Oscillations (PIO)** where pilot corrections amplify divergent structural oscillations (the root cause of the early YF-22 and JAS 39 Gripen flight test accidents).

---

## 4. Modern Fly-By-Wire (FBW) Control Laws

In modern FBW architectures, stick displacement does not demand surface angles; it demands aircraft maneuvering states ($C^*$ pitch parameter, roll rate $p$).

### 4.1 The $C^*$ Pitch Control Law & MIL-STD-1797A CAP Criterion

The aerospace-standard $C^*$ control law linearly blends pitch rate ($q$) at low airspeeds with normal acceleration ($n_z$, G-load) at high airspeeds:

$$C^* = n_z + \frac{V_{\text{co}}}{g} q$$

where $V_{\text{co}}$ is the design crossover velocity (typically $120\text{ m/s} \approx 230\text{ knots}$):
* **Low Speed ($V < V_{\text{co}}$):** Pitch rate ($q$) dominates. The aircraft handles like a rate-command platform (ideal for flare and touchdown).
* **High Speed ($V > V_{\text{co}}$):** Normal acceleration ($n_z$) dominates. The aircraft handles like a G-command platform (ideal for maneuvering and tracking).

#### Control Anticipation Parameter (CAP)
Longitudinal handling qualities are certified against the CAP criterion (MIL-STD-1797A):

$$\text{CAP} = \frac{\ddot{\theta}_0}{n_{z,\text{ss}}} = \frac{\omega_{\text{sp}}^2}{n_z / \alpha}$$

Tuning must ensure the short-period natural frequency ($\omega_{\text{sp}}$) satisfies Level 1 flying qualities, giving the pilot crisp predictive acceleration cues.

---

### 4.2 The $C^*U$ Variant (Boeing Speed Stability)

Pure $C^*$ has neutral speed stability: releasing the stick at 1G maintains 1G, allowing airspeed to bleed off into a stall without pilot intervention (Airbus philosophy).

Boeing platforms (Boeing 777 / 787) augment $C^*$ with calibrated airspeed feedback ($C^*U$):

$$C^*U = n_z + \frac{V_{\text{co}}}{g} q + K_u (V_{\text{CAS}} - V_{\text{ref}})$$

If airspeed drops below trim reference $V_{\text{ref}}$, a negative error commands nose-down pitch to restore speed, replicating classical phugoid speed stability.

---

### 4.3 Tracking Anti-Windup (Back-Calculation)

When an actuator rate-saturates or hits blowback limits, the PID integrator will wind up, causing massive control overshoot upon stick reversal. The simulation utilizes back-calculation tracking:

#### Table 1: Back-Calculation Tracking Anti-Windup Variables
| Variable | Control System Context | Mathematical Formulation |
|---|---|---|
| **$e(t)$** | Tracking Error | $e(t) = r(t) - y(t)$ |
| **$v(t)$** | Unsaturated Controller Output | $v(t) = K_p e(t) + K_i \int e(t) dt + K_d \frac{de}{dt}$ |
| **$u(t)$** | Saturated Actuator State | $u(t) = \operatorname{clamp}(v(t), u_{\min}, u_{\max})$ |
| **$K_w$** | Tracking Feedback Gain | Integrator subtracts: $-K_w [v(t) - u(t)]$ |

---

## 5. Control Allocation & Dynamic Inversion

For overactuated airframes (flaperons, independent stabilators, canards, rudder-vators, thrust vectoring):

### 5.1 Weighted Least Squares (WLS) Allocation
Maps virtual spatial moment demands $\mathbf{v} = [L_{\text{cmd}}, M_{\text{cmd}}, N_{\text{cmd}}]^T$ into $n$ physical surface commands $\mathbf{u}$:

$$\min_{\mathbf{u}} J = \|\mathbf{W}_u \mathbf{u}\|^2 + \gamma \|\mathbf{W}_v (\mathbf{B}\mathbf{u} - \mathbf{v})\|^2$$

subject to $\mathbf{u}_{\min} \le \mathbf{u} \le \mathbf{u}_{\max}$ and $|\dot{\mathbf{u}}| \le \dot{\mathbf{u}}_{\max}$.

### 5.2 Incremental Nonlinear Dynamic Inversion (INDI)
Uses high-frequency IMU angular acceleration measurements to determine incremental control input without requiring complete aerodynamic model tables:

$$\Delta \mathbf{u} = \mathbf{B}^{-1} (\dot{\boldsymbol{\omega}}_{\text{cmd}} - \dot{\boldsymbol{\omega}}_{\text{measured}})$$

INDI instantly rejects external disturbances (wind gusts, wake turbulence, asymmetric thrust) within a single physics frame.

---

## 6. Flight Envelope Protection Algorithms

```
[ Pilot Stick Input ]
          |
          v
[ G-Limiter (+9G / -3G) ] ---> Clamps commanded normal acceleration
          |
          v
[ Alpha-Limiter (AoA) ]  ---> Overrides pitch demand if alpha > alpha_prot
          |
          v
[ Alpha-Floor Auto-Thrust ] -> Commands TOGA maximum thrust if descent critical
```

### Table 2: Flight Envelope Protection State Machine
| Aircraft State Condition | Active Control Law | Command Override Priority |
|---|---|---|
| **$\alpha < \alpha_{\text{prot}}$** | Normal Law ($C^*$ blend) | Pilot stick displacement directly commands $C^*$ |
| **$\alpha \ge \alpha_{\text{prot}}$** | Alpha Protection Law | Stick displacement maps directly to $\alpha_{\text{demand}}$ ($\alpha \le \alpha_{\max}$) |
| **$\alpha \ge \alpha_{\text{floor}}$** | Auto-Thrust TOGA Override | Alpha-Floor engages; engine spools to maximum military/reheat thrust |
| **Sensor / Computer Fail** | Direct / Alternate Law | Envelope protections bypassed; direct proportional kinematic mapping |

---

## 7. Classical Direct Manual Mode & Trim Tab Mechanics

For general aviation aircraft (Cessna 172) or degraded FBW Direct Law:
* Pilot stick commands surface angle $\delta$ directly without computer loops.
* Aerodynamic hinge moment equilibrium is maintained via mechanical **trim tabs** ($\delta_t$):

$$C_{h0} + C_{h\alpha}\alpha + C_{h\delta}\delta + C_{h\delta t}\delta_t = 0$$

$$\delta_t = -\frac{C_{h0} + C_{h\alpha}\alpha + C_{h\delta}\delta}{C_{h\delta t}}$$

Adjusting the cockpit trim wheel alters $\delta_t$, driving net control stick force to zero.

---

## 8. Real-World Benchmark Aircraft Profiles

| Parameter | F-16C Block 50 | Boeing 777-200ER | Cessna 172S | MQ-9 Reaper |
|---|---|---|---|---|
| **Control System** | Full Digital FBW ($C^*$) | Digital FBW ($C^*U$ + Prot) | Direct Reversible Cable | Digital Autopilot |
| **Elevator Max Deflection** | $+25.0^\circ / -25.0^\circ$ | $+23.0^\circ / -17.0^\circ$ | $+28.0^\circ / -26.0^\circ$ | $\pm 20.0^\circ$ (V-tail) |
| **Aileron Max Deflection** | $\pm 21.5^\circ$ (Flaperons) | $\pm 20.0^\circ$ (High/Low Spd) | $+20.0^\circ / -15.0^\circ$ | $\pm 25.0^\circ$ |
| **Rudder Max Deflection** | $\pm 30.0^\circ$ | $\pm 30.0^\circ$ | $\pm 16.0^\circ$ | $\pm 20.0^\circ$ |
| **Elevator Slew Rate** | $60.0^\circ/\text{s}$ | $40.0^\circ/\text{s}$ | Manual ($\sim 80^\circ/\text{s}$) | $45.0^\circ/\text{s}$ |
| **Pitch Derivative $C_{m\delta e}$** | $-1.150\text{ rad}^{-1}$ | $-1.450\text{ rad}^{-1}$ | $-1.280\text{ rad}^{-1}$ | $-0.950\text{ rad}^{-1}$ |
| **Roll Derivative $C_{l\delta a}$** | $+0.160\text{ rad}^{-1}$ | $+0.120\text{ rad}^{-1}$ | $+0.156\text{ rad}^{-1}$ | $+0.140\text{ rad}^{-1}$ |
| **Yaw Derivative $C_{n\delta r}$** | $-0.145\text{ rad}^{-1}$ | $-0.110\text{ rad}^{-1}$ | $-0.071\text{ rad}^{-1}$ | $-0.085\text{ rad}^{-1}$ |
| **Adverse Yaw $C_{n\delta a}$** | $-0.012\text{ rad}^{-1}$ | $-0.008\text{ rad}^{-1}$ | $-0.018\text{ rad}^{-1}$ | $-0.010\text{ rad}^{-1}$ |
| **Normal G Limits** | $+9.0\text{G} / -3.0\text{G}$ | $+2.5\text{G} / -1.0\text{G}$ | $+3.8\text{G} / -1.52\text{G}$ | $+2.0\text{G} / -0.5\text{G}$ |
| **AoA Protection Limit** | $25.2^\circ$ | Stick shaker / $\sim 16^\circ$ | Aerodynamic stall ($16^\circ$) | $\sim 14^\circ$ |

---

## 9. Thread-Safe C++ Architecture for Simulation

To prevent transport lag and Category II PIO, the Flight Control Computer (FCS, $100\text{ Hz}$) and the Rigid-Body Physics Integrator ($400\text{ Hz}$–$1000\text{ Hz}$) communicate via 64-byte cache-line aligned lock-free double buffering:

```cpp
#include <atomic>

// 64-byte aligned data structures to prevent CPU cache false sharing
struct alignas(64) FAircraftSensorState
{
    float DynamicPressure;     // q_infty (Pa)
    float TrueAirspeed;        // V_TAS (m/s)
    float CalibratedAirspeed;  // V_CAS (m/s)
    float Alpha;               // Angle of Attack (rad)
    float Beta;                // Sideslip Angle (rad)
    float RollRate;            // p (rad/s)
    float PitchRate;           // q (rad/s)
    float YawRate;             // r (rad/s)
    float NormalAccelerationG; // n_z (G)
};

struct alignas(64) FAircraftFcsCommand
{
    float ElevatorDeflectionRad;
    float AileronDeflectionRad;
    float RudderDeflectionRad;
    bool bAlphaFloorActive;
    bool bRateLimited;
    bool bBlowbackActive;
};

// Physics-Thread Actuator State with Hinge Moment Blowback
struct FAircraftActuatorState
{
    float CurrentAngleRad = 0.0f;
    float SlewRateRadPerSec = 1.05f;  // ~60 deg/s
    float MaxTorqueNm = 4500.0f;      // H_max
    
    float UpdateActuator(float CommandedAngleRad, float Dt, float AerodynamicHingeMomentNm)
    {
        // 1. Blowback torque limit
        float AchievableAngle = CommandedAngleRad;
        if (FMath::Abs(AerodynamicHingeMomentNm) > MaxTorqueNm)
        {
            float ReductionFactor = MaxTorqueNm / FMath::Abs(AerodynamicHingeMomentNm);
            AchievableAngle *= ReductionFactor;
        }

        // 2. Slew rate limit
        float DeltaAngle = AchievableAngle - CurrentAngleRad;
        float MaxStep = SlewRateRadPerSec * Dt;
        DeltaAngle = FMath::Clamp(DeltaAngle, -MaxStep, MaxStep);
        CurrentAngleRad += DeltaAngle;

        return CurrentAngleRad;
    }
};
```

---

## 10. Arcade Fallback Mode Specification

* **Toggle:** `bool bUseSimpleRateDemandController = true`
* **Fallback Behavior:**
  - Control derivatives ($C_{m\delta e}, C_{l\delta a}, C_{n\delta r}$) and aerodynamic hinge moment blowback are completely bypassed.
  - Pilot inputs map directly to body-axis rate commands via angular inertia damping:
    $$\boldsymbol{\tau}_{\text{ctrl}} = (\boldsymbol{\omega}_{\text{desired}} - \boldsymbol{\omega}_{\text{body}}) \odot \mathbf{I} \odot \mathbf{K}_{\text{rate}}$$
  - Actuators respond instantly with zero phase lag ($\dot{\delta}_{\max} = \infty$).
  - Auto-turn coordination automatically applies yaw rate:
    $$r_{\text{cmd}} = \frac{g}{V_{\text{TAS}}} \sin \phi$$
  - No stalls or loss of control authority occur regardless of airspeed or dynamic pressure.

---

## 11. Authoritative References & Literature

* MIL-STD-1797A: *Flying Qualities of Piloted Aircraft*, Department of Defense.
* Stevens, Brian L., and Frank L. Lewis: *Aircraft Control and Simulation: Dynamics, Controls Design, and Autonomous Systems*, John Wiley & Sons.
* Blakelock, John H.: *Automatic Control of Aircraft and Missiles*, John Wiley & Sons.
* Roskam, Jan: *Airplane Flight Dynamics and Automatic Flight Controls*, Vol I & II.
* Pratt, Roger: *Flight Control Systems: Practical Issues in Design and Implementation*, IEE Control Engineering Series.