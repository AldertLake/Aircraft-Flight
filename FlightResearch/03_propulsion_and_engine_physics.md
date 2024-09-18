# Research Dossier 03: Propulsion & Engine Physics (Turbofan, Turboprop, Piston)

**Subtitle:** First-Principles Aircraft Propulsion Models for Fixed-Wing Flight Simulators: Rotor Dynamics, Thermodynamic Station Cycles, Supersonic Ram Recovery, and Propeller Momentum Theory

---

## 1. Introduction to First-Principles Propulsion Modeling

In high-fidelity flight simulation, the propulsion model dictates kinetic energy management, dynamic thrust response, engine-out handling, and pilot-in-the-loop operational feel. 

Historically, arcade flight engines and basic flight models have relied upon simple linear spooling:
```
[ Pilot Throttle Input ] ---> [ Linear FInterpConstantTo ] ---> [ Scalar Thrust T = Throttle * T_max ]
```
While computationally trivial, linear approximations ignore fundamental propulsion physics:
* **Rotor Rotational Inertia:** Shaft angular acceleration is governed by physical torque balances ($J \dot{\omega} = \tau_{\text{turb}} - \tau_{\text{comp}}$).
* **Non-Linear Thrust-to-RPM Power Laws:** Thrust scales non-linearly with fan speed ($T \propto N_1^p$, where $p \approx 2.0$ to $3.5$).
* **Atmospheric Lapse & Supersonic Ram Recovery:** Mass flow scales with ambient air density ($\rho$) and Mach dynamic compression (MIL-E-5007D).
* **Augmentor (Afterburner) Dynamics:** Fuel manifold priming delays, core $N_2$ spool prerequisites, and variable-area $A_8$ nozzle dilation.
* **Propeller Physics:** Constant Speed Units (CSU), advance ratio efficiency ($\eta(J)$), P-Factor, gyroscopic precession, and windmilling drag.

This document establishes the first-principles mathematical and architectural blueprint for four distinct powerplant archetypes:
1. **High-Bypass Commercial Turbofans** (e.g., GE90 on Boeing 777)
2. **Low-Bypass Tactical Military Turbofans** (e.g., GE F110-GE-129 on F-16)
3. **Turboprops** (e.g., Honeywell TPE331 on MQ-9, Allison T56 on C-130)
4. **Piston Reciprocating Engines** (e.g., Lycoming IO-360 on Cessna 172)

---

## 2. Turbine Rotor Dynamics & Transient Response

Shaft rotational acceleration is governed by the conservation of angular momentum and transient torque imbalances between the thermodynamic stations:

### 2.1 The Shaft Angular Acceleration Differential Equation

For any rotating spool assembly (low-pressure fan spool $N_1$ or high-pressure core spool $N_2$):

$$J \frac{d\omega}{dt} = \tau_{\text{turbine}} - \tau_{\text{compressor}} - \tau_{\text{parasitic}}$$

where:
* $J$: Polar mass moment of inertia of the rotating spool ($\text{kg}\cdot\text{m}^2$).
* $\omega$: Shaft rotational angular velocity ($\text{rad/s}$).
* $\tau_{\text{turbine}}$: Driving aerodynamic torque produced by the expanding turbine stages ($\text{N}\cdot\text{m}$).
* $\tau_{\text{compressor}}$: Resisting aerodynamic torque absorbed by the compressor/fan stages ($\text{N}\cdot\text{m}$).
* $\tau_{\text{parasitic}}$: Bearing friction and accessory gearbox mechanical extraction (generators, hydraulic pumps).

From the steady-flow energy equation, aerodynamic driving and resisting torques expand as:

$$\tau_{\text{turbine}} = \frac{\dot{m}_t \cdot c_{p,t} \cdot (T_{t4} - T_{t5})}{\omega} \cdot \eta_m$$

$$\tau_{\text{compressor}} = \frac{\dot{m}_c \cdot c_{p,c} \cdot (T_{t3} - T_{t2})}{\omega}$$

---

### 2.2 Thermodynamic Station Numbering (SAE AS755 / C-MAPSS)

#### Table 1: Standard Thermodynamic Station Designations
| Station | Description | Primary Thermodynamic Variables |
|---|---|---|
| **Station 0** | Free-stream ambient atmosphere | Ambient pressure $P_0$, temperature $T_0$, Mach $M_0$ |
| **Station 2** | Compressor / Fan inlet face | Total pressure $P_{t2}$, total temperature $T_{t2}$ |
| **Station 3** | Compressor discharge / Combustor inlet | Total pressure $P_{t3}$, total temperature $T_{t3}$ |
| **Station 4** | Turbine inlet / Combustor exit | Turbine Inlet Temperature (TIT) $T_{t4}$ |
| **Station 5** | Low-pressure turbine exit | Total pressure $P_{t5}$, total temperature $T_{t5}$ |
| **Station 6** | Afterburner / Augmentor inlet duct | Total pressure $P_{t6}$, total temperature $T_{t6}$ |
| **Station 7** | Exhaust nozzle inlet | Total pressure $P_{t7}$, total temperature $T_{t7}$ |
| **Station 8** | Convergent nozzle throat (choked sonic plane) | Geometric area $A_8$, static pressure $P_8$, Mach $M_8 = 1$ |
| **Station 9** | Divergent nozzle exit plane | Geometric area $A_9$, exit pressure $P_9$, exit velocity $V_9$ |

---

### 2.3 Spooling Transients: Idle Sluggishness vs. High-RPM Responsiveness

A hallmark of realistic gas turbine engines is non-linear spool acceleration:
* **Ground Idle to 70% $N_1$:** Slow acceleration ($3.0\text{ to }5.0\text{ seconds}$).
* **70% to 100% $N_1$:** Rapid acceleration ($0.8\text{ to }1.2\text{ seconds}$).

```
[ Throttle Advance from Idle ]
              |
              v
[ FADEC Fuel Flow Schedule ] ---> Strictly limited by:
              |                   1. Compressor Surge Line (avoids back-pressure stall)
              |                   2. Turbine Thermal Limit (TIT metallurgical ceiling)
              v
[ Low Mass Flow at Low RPM ] ---> Small excess torque delta (Tt - Tc) ---> Sluggish initial spool-up
              |
              v (RPM reaches ~70%)
[ Massive Core Airflow Surge ] -> FADEC ramps fuel delivery aggressively -> Rapid spool to 100%
```

---

## 3. Non-Linear Thrust-to-RPM Power Laws

The net aerodynamic thrust produced by an air-breathing gas turbine is the sum of fluid momentum changes plus nozzle pressure thrust:

$$F_{\text{net}} = \dot{m}_{\text{core}} (V_{e,\text{core}} - V_0) + \dot{m}_{\text{bypass}} (V_{e,\text{bypass}} - V_0) + (P_e - P_0) A_e$$

Because mass flow scales with rotational speed ($\dot{m} \propto N_1$) and nozzle pressure ratio scales with $N_1^2$, steady-state thrust obeys a steep power-law curve:

$$T = T_{\max} \left( \frac{N_1}{100} \right)^p$$

where $p$ is the cycle-dependent **thrust exponent**.

#### Table 2: Engine Cycle Archetype Parameters & Thrust Exponents
| Engine Archetype | Representative Engine | Bypass Ratio (BPR) | Fan Pressure Ratio | Thrust Exponent ($p$) |
|---|---|---|---|---|
| **High-Bypass Commercial Turbofan** | GE90-94B (Boeing 777) | $8.0:1\text{ to }9.0:1$ | Low ($1.5:1\text{ to }1.7:1$) | $p \approx 3.0\text{ to }3.5$ (Cubic) |
| **Low-Bypass Tactical Turbofan** | F110-GE-129 (F-16C) | $0.4:1\text{ to }0.76:1$ | High ($3.0:1\text{ to }3.4:1$) | $p \approx 2.0\text{ to }2.5$ |
| **Pure Turbojet / Microjet** | J85 / DANTE | $0:1$ (Pure turbojet) | N/A | $p \approx 1.8\text{ to }2.0$ |

> [!IMPORTANT]
> Because high-bypass turbofans follow a cubic curve ($p \approx 3.0$), an engine at $50\%~N_1$ produces merely $(0.5)^3 = 12.5\%$ of its rated thrust! This explains why airline pilots must maintain elevated approach idle ($N_1 \approx 55\%\text{--}65\%$) to guarantee instant go-around thrust.

---

## 4. Atmospheric Density Lapse & Supersonic Ram Air Recovery

As altitude increases, static thrust decays with ambient air density ($\rho$). However, forward flight airspeed creates dynamic compression in the inlet diffuser.

### 4.1 Ambient Density Lapse Ratio
$$T_{\text{alt}} = T_{\text{SL}} \cdot \sigma = T_{\text{SL}} \left( \frac{\rho_{\text{alt}}}{\rho_{\text{SL}}} \right)$$

### 4.2 MIL-E-5007D Supersonic Ram Pressure Recovery Schedule

The ratio of total pressure delivered to the compressor face ($P_{t2}$) versus free-stream total pressure ($P_{t0}$) follows the U.S. Military Standard **MIL-E-5007D**:

$$\eta_{\text{ram}} = \frac{P_{t2}}{P_{t0}} = \begin{cases} 
1.0 & \text{for } M_0 \le 1.0 \quad \text{(Subsonic)} \\ 
1.0 - 0.075 (M_0 - 1)^{1.35} & \text{for } 1.0 < M_0 < 5.0 \quad \text{(Supersonic)} 
\end{cases}$$

Using this recovery factor, compressor face total pressure is resolved via isentropic stagnation:

$$P_{t2} = P_0 \left( 1 + \frac{\gamma - 1}{2} M_0^2 \right)^{\frac{\gamma}{\gamma - 1}} \times \eta_{\text{ram}}$$

* **Flight Envelope Impact:** At high Mach numbers ($M \ge 1.5$), dynamic ram compression raises $P_{t2}$ by several hundred percent, forcing massive air mass through the engine and generating a dramatic thrust surge that overcomes high-altitude density decay.

---

## 5. Staged Afterburner Dynamics & Nozzle Petaling

Tactical fighters (e.g., F-16) utilize afterburners to yield a $40\%$ to $70\%$ thrust boost.

### 5.1 Ignition Prerequisites & Manifold Priming
1. **Core State Requirement:** Core spool speed must satisfy $N_2 \ge 85\%\text{ to }90\%$ to guarantee flame stability and prevent back-pressure stall.
2. **Manifold Priming Delay:** Moving the throttle past the Military (MIL) detent into Maximum (MAX) initiates a $1.0\text{ to }2.5\text{ second}$ fuel line fill delay before augmentor light-off.

---

### 5.2 Variable-Area $A_8$ Convergent-Divergent Nozzle Scheduling

Igniting afterburner fuel drastically raises exhaust gas temperature ($T_{t7}$). To prevent back-pressuring the turbine and triggering catastrophic core compressor stall, the throat area ($A_8$) must instantly dilate:

$$A_8 = \frac{\dot{m} \sqrt{R \cdot T_{t7}}}{P_{t7} \sqrt{\gamma} \left( \frac{2}{\gamma + 1} \right)^{\frac{\gamma + 1}{2(\gamma - 1)}}}$$

Because $A_8 \propto \sqrt{T_{t7}}$, the nozzle petals open synchronously with augmentor fuel flow:
```
[ AB Throttle Engagement ] ---> [ 1.5s Priming Delay ] ---> [ Light-Off (T_t7 Spikes) ]
                                                                       |
                                                                       v
                                                        [ A8 Nozzle Petals Open Instantly ]
                                                        (Prevents turbine back-pressure stall)
```

---

## 6. Turboprop & Propeller Mechanics

Propeller-driven powerplants convert shaft mechanical power into thrust by accelerating a large air mass at lower exit velocity.

### 6.1 Actuator Disk & Momentum Conversion

Net thrust generated from Shaft Horsepower (SHP) at forward airspeed $V$ is defined as:

$$T = \frac{\text{SHP} \cdot 745.7 \cdot \eta_{\text{prop}}}{V}$$

#### Zero-Airspeed Static Singularity Resolution
At $V = 0$ (brake release), the equation has a division-by-zero singularity. The simulation smoothly transitions to **Actuator Disk Momentum Theory**:

$$T_{\text{static}} = \left( \frac{P^2 \cdot \rho \cdot A_{\text{disk}} \cdot \pi}{2} \right)^{1/3} \cdot (F.M.)$$

where $A_{\text{disk}} = \pi R_{\text{prop}}^2$ and $F.M.$ is the propeller Figure of Merit ($0.75\text{ to }0.85$).

---

### 6.2 Constant Speed Unit (CSU) Governor Dynamics

The propeller governor continuously adjusts blade pitch angle ($\beta$) to maintain constant RPM:

$$I_{\text{prop}} \frac{d\omega}{dt} = Q_{\text{engine}} - Q_{\text{prop}}(\omega, \beta, V)$$

#### Table 3: Turboprop Operational Regimes & Governor States
| Operational Regime | Pilot Control Mechanism | Governor / CSU State | Operational Use Case |
|---|---|---|---|
| **Alpha Range** | Power lever controls fuel flow | Active (adjusts $\beta$ to maintain RPM) | Takeoff, climb, cruise, descent |
| **Beta Range** | Power lever directly commands pitch $\beta$ | Bypassed / Inactive | Ground taxiing, zero-thrust approach |
| **Reverse Thrust** | Power lever commands negative $\beta$ | Bypassed / Reverse pitch stop | Aerodynamic wheel-braking relief on runway |
| **Feathering** | Emergency cutoff / Auto-feather | Blades driven to $\beta \approx 90^\circ$ | Engine failure; eliminates windmilling drag |

> [!CAUTION]
> **Windmilling Drag:** If an engine flames out in flight without feathering, the freestream air forcibly rotates the dead engine ($Q_{\text{prop}} < 0$). This creates massive, destabilizing drag that can exceed the available rudder trim authority.

---

### 6.3 Propeller Turning Tendencies (P-Factor, Gyro, Torque, Slipstream)
* **P-Factor (Asymmetric Blade Loading):** At high angle of attack, the descending blade has a higher relative velocity and AoA than the ascending blade, shifting the thrust line laterally and inducing yaw.
* **Gyroscopic Precession:** Rotating propeller angular momentum ($\mathbf{L} = I_{\text{prop}} \boldsymbol{\omega}_{\text{prop}}$) produces an orthogonal reaction torque during pitch or yaw rates:
  $$\boldsymbol{\tau}_{\text{gyro}} = \boldsymbol{\omega}_{\text{body}} \times \mathbf{L}$$
* **Engine Torque Roll:** Equal and opposite reaction torque on the airframe:
  $$Q = \frac{P}{\omega_{\text{prop}}}$$

---

## 7. Piston Engines: Manifold Absolute Pressure (MAP)

For reciprocating engines (e.g., Lycoming IO-360):
* Brake Horsepower is governed by RPM and Manifold Absolute Pressure (MAP):
  $$\text{BHP} = \frac{\tau \cdot \text{RPM}}{5252}$$
* Standard sea-level full throttle yields $\approx 29\text{ inHg}$ MAP at $2700\text{ RPM}$.
* Naturally aspirated engines suffer an altitude pressure lapse of $\approx 1.0\text{ inHg}$ per $1,000\text{ ft}$ climb.

---

## 8. Real-World Benchmark Aircraft Profiles

| Parameter | F-16C (GE F110-GE-129) | B777-200ER (GE90-94B) | Cessna 172S (IO-360-L2A) | MQ-9 (Honeywell TPE331) |
|---|---|---|---|---|
| **Engine Archetype** | Low-Bypass Tactical Turbofan | High-Bypass Commercial Turbofan | Naturally Aspirated Piston | Turboprop Pusher |
| **Max Dry Thrust / Power** | $75.6\text{ kN}~(17,000\text{ lbf})$ | $417.0\text{ kN}~(93,700\text{ lbf})$ ea | $180\text{ HP}~(134\text{ kW})$ | $900\text{ SHP}~(671\text{ kW})$ |
| **Max Wet (AB) Thrust** | $131.2\text{ kN}~(29,500\text{ lbf})$ | N/A | N/A | N/A |
| **Thrust Exponent ($p$)** | $2.20$ | $3.25$ | Linear torque curve | Propeller efficiency curve |
| **Idle Spool Time ($0 \to 70\%$)**| $\sim 3.8\text{ s}$ | $\sim 5.0\text{ s}$ | Instantaneous throttle | $\sim 3.0\text{ s}$ |
| **Mil Spool Time ($70 \to 100\%$)**| $\sim 1.1\text{ s}$ | $\sim 1.5\text{ s}$ | Instantaneous throttle | $\sim 1.2\text{ s}$ |
| **Fuel Burn (TSFC / BSFC)** | $0.75\text{ lb/(lbf}\cdot\text{h)}$ (Dry) | $0.35\text{ lb/(lbf}\cdot\text{h)}$ | $0.45\text{ lb/(hp}\cdot\text{h)}$ | $0.53\text{ lb/(shp}\cdot\text{h)}$ |
| **Propeller Diameter** | N/A | Fan: $3.12\text{ m}$ | $1.90\text{ m}$ (2 blades) | $2.79\text{ m}$ (4 blades) |

---

## 9. Data-Driven C++ Engine Architecture

Data structures cleanly separating asset configuration from runtime simulation state:

```cpp
#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "Curves/CurveFloat.h"
#include "AircraftEngineConfig.generated.h"

UENUM(BlueprintType)
enum class EAircraftEngineArchetype : uint8
{
    HighBypassTurbofan  UMETA(DisplayName = "High-Bypass Turbofan"),
    LowBypassTurbofan   UMETA(DisplayName = "Low-Bypass Tactical Turbofan"),
    Turboprop           UMETA(DisplayName = "Turboprop"),
    PistonProp          UMETA(DisplayName = "Piston / Propeller")
};

USTRUCT(BlueprintType)
struct FAircraftEngineThermoConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Inertia")
    float RotorMomentOfInertiaKgM2 = 2.5f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Thrust")
    float MaxStaticThrustSLNewtons = 79000.0f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Thrust")
    FRuntimeFloatCurve RPMToThrustCurve; // Power-law exponent p curve

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Ram Recovery")
    FRuntimeFloatCurve RamRecoverySchedule; // MIL-E-5007D Mach vs Pt2/Pt0
};

USTRUCT(BlueprintType)
struct FAircraftAfterburnerConfig
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Afterburner")
    bool bHasAfterburner = false;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Afterburner")
    float MinCoreN2Requirement = 85.0f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Afterburner")
    float ManifoldPrimingDelaySeconds = 1.5f;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Afterburner")
    FRuntimeFloatCurve NozzleAreaSchedule; // A8 Nozzle area vs fuel flow
};

UCLASS(BlueprintType)
class AIRCRAFTFLIGHTRUNTIME_API UAircraftEngineConfig : public UDataAsset
{
    GENERATED_BODY()

public:
    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Engine")
    EAircraftEngineArchetype EngineType = EAircraftEngineArchetype::LowBypassTurbofan;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Thermodynamics")
    FAircraftEngineThermoConfig ThermoConfig;

    UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Afterburner")
    FAircraftAfterburnerConfig AfterburnerConfig;
};
```

---

## 10. Arcade Fallback Mode Specification

* **Toggle:** `bool bUseSimpleArcadeSpool = true`
* **Fallback Behavior:**
  - Thermodynamic shaft torque integration ($J \dot{\omega} = \tau_{\text{turb}} - \tau_{\text{comp}}$) is completely bypassed.
  - Spool speed updates via standard linear interpolation:
    $$\text{RPM} = \operatorname{FInterpConstantTo}(\text{RPM}, \text{TargetRPM}, \Delta t, \text{SpoolRate})$$
  - Net thrust scales linearly with RPM percentage ($T = T_{\max} \cdot \frac{\text{RPM}}{\text{MaxRPM}}$).
  - Ram pressure recovery, compressor face stagnation, and momentum ram drag are disabled.
  - P-Factor, propeller torque roll, gyroscopic precession, and windmilling drag are set to zero.

---

## 11. Authoritative References & Literature

* Mattingly, Jack D.: *Elements of Gas Turbine Propulsion*, McGraw-Hill Aerospace Science Series.
* MIL-E-5007D: *General Specification for Engines, Aircraft, Turbojet and Turbofan*, U.S. Department of Defense.
* Glauert, Hermann: *The Elements of Aerofoil and Airscrew Theory*, Cambridge University Press.
* McCormick, Barnes W.: *Aerodynamics, Aeronautics, and Flight Mechanics*, John Wiley & Sons.
* FAA-H-8083-25B: *Pilot’s Handbook of Aeronautical Knowledge*, Federal Aviation Administration.