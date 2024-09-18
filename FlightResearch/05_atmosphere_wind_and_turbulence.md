# Research Dossier 05: Atmosphere, Relative Wind & Stochastic Turbulence

**Subtitle:** Atmospheric Flow Fields, Wind Vector Kinematics, and Dryden Stochastic Turbulence Models for Fixed-Wing Flight Simulators: MIL-F-8785C Shaping Filters, Microbursts, and Thread-Safe Async Integration

---

## 1. Introduction to Dynamic Airmass Integration

High-fidelity flight simulation requires evaluating aircraft aerodynamic forces not within a static coordinate vacuum, but immersed inside a dynamic, moving, and turbulent airmass:
* **Inertial vs. Relative Kinematics:** Aerodynamic lift, drag, and moment equations depend strictly on the relative velocity between the lifting surfaces and the local airmass ($\mathbf{V}_{\text{rel}}$), not inertial ground speed.
* **Atmospheric Stratification:** Air density ($\rho$), static pressure ($P$), temperature ($T$), and speed of sound ($a$) vary dynamically with geopotential altitude, governing dynamic pressure ($q_\infty$) and Mach number ($M$).
* **Stochastic Turbulence:** Wind is never a static vector; it contains continuous stochastic eddies (Dryden turbulence), boundary layer shear gradients, localized microburst downdrafts, and naval carrier burble wakes.

This document establishes the vector kinematics, thermodynamic profiles, spectral Dryden filtering, discrete state-space realizations, and thread-safe C++ architecture for the Chaos Physics Thread (`FAircraftPhysicsAsync`).

---

## 2. Relative Airspeed Vector Integration & Aerodynamic State Propagation

### 2.1 Vector Kinematic Subtraction & Frame Transformation

The total atmospheric flow field velocity vector in the Earth-fixed inertial frame (North-East-Down, NED) superimposes mean steady wind, boundary layer shear, deterministic discrete gusts, and stochastic turbulence:

$$\mathbf{V}_{\text{atm}}^{E} = \mathbf{V}_{\text{steady}}^{E} + \mathbf{V}_{\text{shear}}^{E} + \mathbf{V}_{\text{gust}}^{E} + \mathbf{V}_{\text{turb}}^{E}$$

The aircraft relative airspeed vector ($\mathbf{V}_{\text{rel}}$) is resolved into the aircraft Body-fixed frame ($B$) using the Direction Cosine Matrix ($\mathbf{C}_{BE}$):

$$\mathbf{V}_{\text{rel}}^{B} = \mathbf{C}_{BE} \left( \mathbf{V}_{\text{aircraft}}^{E} - \mathbf{V}_{\text{atm}}^{E} \right) = \begin{bmatrix} u \\ v \\ w \end{bmatrix}$$

where $u, v, w$ represent the longitudinal (forward), lateral (starboard), and normal (downward) relative velocity components.

```
       [ Inertial Ground Velocity V_aircraft ]
                          -
           [ Atmospheric Wind Vector V_atm ]
                          =
         [ Relative Airspeed Vector V_rel ]
                          |
                          v
         [ Transform to Body Frame via C_BE ] ---> [ u, v, w ]
```

---

### 2.2 Propagation into Aerodynamic State Variables

The resolved relative velocity components directly dictate the primary aerodynamic variables:

#### True Airspeed (TAS) Magnitude
$$V_T = \|\mathbf{V}_{\text{rel}}^{B}\| = \sqrt{u^2 + v^2 + w^2}$$

#### Dynamic Pressure ($q_\infty$)
$$q_\infty = \frac{1}{2} \rho V_T^2$$

#### Angle of Attack ($\alpha$) & Angle of Sideslip ($\beta$)
$$\alpha = \arctan\left(\frac{w}{u}\right), \quad \beta = \arcsin\left(\frac{v}{V_T}\right)$$

> [!NOTE]
> Under multi-station aerodynamics (Dossier 01), $\mathbf{V}_{\text{atm}}^{E}$ is sampled independently across each wing station ($i$), capturing asymmetric roll and yaw perturbations caused by localized gust gradients.

---

## 3. Deterministic Atmospheric Profiles & Boundary Layer Mechanics

### 3.1 International Standard Atmosphere (ISA) Thermodynamic Lapse

The atmosphere is vertically stratified into distinct thermodynamic layers based on geopotential altitude ($h$):

* **Sea Level Constants:**
  * Base Temperature ($T_0$): $288.15\text{ K}$ ($15^\circ\text{C}$)
  * Base Pressure ($P_0$): $101,325\text{ Pa}$
  * Base Density ($\rho_0$): $1.225\text{ kg/m}^3$
  * Specific Gas Constant ($R$): $287.0528\text{ J/(kg}\cdot\text{K)}$
  * Standard Gravity ($g_0$): $9.80665\text{ m/s}^2$
  * Adiabatic Index ($\gamma$): $1.4$

#### Table 1: ISA Stratification Layers
| Layer Name | Geopotential Altitude Range ($h$) | Temperature Lapse Rate ($L$) | Thermodynamic Type |
|---|---|---|---|
| **Troposphere** | $0 \le h < 11,000\text{ m}$ ($36,089\text{ ft}$) | $-0.0065\text{ K/m}$ | Linear Cooling |
| **Tropopause** | $11,000 \le h < 20,000\text{ m}$ ($65,617\text{ ft}$) | $0.0\text{ K/m}$ | Isothermal ($T = 216.65\text{ K}$) |
| **Stratosphere** | $20,000 \le h \le 32,000\text{ m}$ | $+0.0010\text{ K/m}$ | Inversion (Ozone Heating) |

#### Troposphere Evaluation ($0 \le h < 11,000\text{ m}$):
$$T(h) = T_0 + L \cdot h$$

$$P(h) = P_0 \left( \frac{T(h)}{T_0} \right)^{\frac{-g_0}{L \cdot R}}$$

#### Tropopause Evaluation ($11,000 \le h < 20,000\text{ m}$):
$$T(h) = T_{11} = 216.65\text{ K}$$

$$P(h) = P_{11} \exp\left( \frac{-g_0 (h - 11000)}{R \cdot T_{11}} \right)$$

#### Local Density & Speed of Sound:
$$\rho(h) = \frac{P(h)}{R \cdot T(h)}, \quad a(h) = \sqrt{\gamma \cdot R \cdot T(h)}$$

---

### 3.2 Ground Boundary Layer Wind Shear

Near the surface ($h < 1,000\text{ ft}$ AGL), surface friction slows the wind, creating a steep vertical shear gradient.

#### Logarithmic Wind Profile (Prandtl / von Kármán):
$$U(z) = \frac{u^*}{\kappa} \ln\left(\frac{z}{z_0}\right)$$

where $\kappa \approx 0.40$ is the von Kármán constant, $u^*$ is friction velocity, and $z_0$ is surface roughness length.

#### Table 2: Aerodynamic Roughness Lengths ($z_0$) by Surface Type
| Surface Terrain Type | Roughness Length $z_0$ [meters] | Operational Impact |
|---|---|---|
| **Open Water / Calm Sea** | $0.002\text{ m}$ | Minimal boundary layer deceleration |
| **Tarmac / Concrete Runways** | $0.010\text{ m}$ | Standard airport environment |
| **Short Grass / Agricultural** | $0.030\text{ m}$ | Moderate wind shear gradient |
| **Forested Areas** | $0.500\text{ m}$ | Deep shear layer; rapid loss of headwind |
| **Urban / City Environments** | $1.000\text{ to }2.000\text{ m}$ | Extreme mechanical turbulence and shear |

#### Power-Law Wind Profile (Aerospace Specification):
To avoid singularity at $z = 0$, aerospace simulations employ the power-law profile:

$$U(z) = U_{\text{ref}} \left( \frac{z}{z_{\text{ref}}} \right)^p$$

where $z_{\text{ref}} = 6\text{ m}$ ($20\text{ ft}$) and $p$ is the shear exponent ($0.11\text{ to }0.28$).

---

## 4. Mathematical Turbulence Modeling & Spectral Representations

The two primary stochastic turbulence paradigms in aerospace are:
* **von Kármán Model:** Accurate $-5/3$ Kolmogorov energy cascade, but utilizes fractional powers that cannot be factored into finite-order rational transfer functions.
* **Dryden Model (MIL-F-8785C / MIL-STD-1797A):** Features a $-2$ high-frequency roll-off, yielding **rational Power Spectral Densities (PSDs)** that factor into exact, finite continuous linear shaping filters.

### 4.1 Taylor's Frozen Field Hypothesis
Assuming the turbulent fluid field is stationary ("frozen") relative to the aircraft's forward speed, spatial frequency $\Omega$ ($\text{rad/m}$) maps to temporal circular frequency $\omega$ ($\text{rad/s}$):

$$\omega = \Omega \cdot V_T$$

---

### 4.2 Dryden Spectral Representation & Continuous Shaping Filters

Decomposes continuous turbulence into linear gust velocities ($u_g, v_g, w_g$) and angular gust rates ($p_g, q_g, r_g$):

#### Table 3: MIL-F-8785C Turbulence Altitude Regimes
| Parameter | Low-Altitude Regime ($h < 1,000\text{ ft}$) | Medium / High-Altitude ($h > 2,000\text{ ft}$) |
|---|---|---|
| **Scale Length $L_w$** | $L_w = h$ (Anisotropic) | $L_w = 1,750\text{ ft}~(533.4\text{ m})$ (Isotropic) |
| **Scale Length $L_u, L_v$**| $L_u = L_v = \frac{h}{(0.177 + 0.000823h)^{1.2}}$ | $L_u = L_v = 1,750\text{ ft}$ |
| **Intensity $\sigma_w$** | $\sigma_w = 0.1 \cdot W_{20}$ | $\sigma_u = \sigma_v = \sigma_w$ (Exceedance Curves) |
| **Intensity $\sigma_u, \sigma_v$**| $\sigma_u = \sigma_v = \frac{\sigma_w}{(0.177 + 0.000823h)^{0.4}}$ | Isotropic Gaussian |

#### Laplace-Domain Continuous Forming Filters $H(s)$:
Driven by independent, zero-mean, unit-variance Gaussian white noise ($\eta \sim \mathcal{N}(0, 1)$):

* **Longitudinal Gust Filter:**
  $$H_u(s) = \sigma_u \sqrt{\frac{2 L_u}{\pi V_T}} \frac{1}{1 + \frac{L_u}{V_T} s}$$

* **Lateral & Vertical Gust Filters:**
  $$H_{v, w}(s) = \sigma_{v, w} \sqrt{\frac{L_{v, w}}{\pi V_T}} \frac{1 + \frac{\sqrt{3} L_{v, w}}{V_T} s}{\left( 1 + \frac{L_{v, w}}{V_T} s \right)^2}$$

* **Rotational Angular Rate Filters (e.g., Pitch Gust $q_g$):**
  $$H_q(s) = \frac{\frac{s}{V_T}}{1 + \left(\frac{4b}{\pi V_T}\right) s} H_w(s)$$

---

### 4.3 State-Space Discretization via Bilinear Tustin Transform

To evaluate the continuous filters on a digital computer at a fixed timestep $\Delta t$, the second-order system for $H_w(s)$ is converted to continuous state-space:

$$\dot{\mathbf{x}}(t) = \mathbf{A} \mathbf{x}(t) + \mathbf{B} \eta(t), \quad y(t) = \mathbf{C} \mathbf{x}(t) + \mathbf{D} \eta(t)$$

$$\mathbf{A} = \begin{bmatrix} 0 & 1 \\ -\left(\frac{V_T}{L_w}\right)^2 & -2\frac{V_T}{L_w} \end{bmatrix}, \quad \mathbf{B} = \begin{bmatrix} 0 \\ 1 \end{bmatrix}$$

$$\mathbf{C} = \sigma_w \sqrt{\frac{L_w}{\pi V_T}} \begin{bmatrix} \left(\frac{V_T}{L_w}\right)^2 & \sqrt{3}\frac{V_T}{L_w} \end{bmatrix}, \quad \mathbf{D} = [0]$$

Applying the **Tustin (Bilinear) Transform** ($s = \frac{2}{\Delta t} \frac{1 - z^{-1}}{1 + z^{-1}}$) maps the continuous system to discrete recurrence equations:

$$\mathbf{x}_{k+1} = \boldsymbol{\Phi} \mathbf{x}_k + \boldsymbol{\Gamma} \eta_k$$

$$y_k = \mathbf{C}_d \mathbf{x}_k + \mathbf{D}_d \eta_k$$

This guarantees exact PSD fidelity and numerical stability across variable physics substep rates.

---

## 5. Macro-Disturbances: Discrete Gusts, Microbursts & Carrier Burble

### 5.1 Deterministic "1-Minus-Cosine" Discrete Gust (CS-25.341 / FAR-25.341)

$$w_g(x) = \frac{U_{\text{ds}}}{2} \left( 1 - \cos\left(\frac{\pi x}{H}\right) \right)$$

where $U_{\text{ds}}$ is design gust velocity, $H$ is gust gradient distance ($9\text{ m}$ to $107\text{ m}$), and $x = V_T t$ is penetration distance.

---

### 5.2 Microburst Ring-Vortex Model (Oseguera-Bowles / Vicroy)

Analytical formulations satisfying the fluid continuity equation ($\nabla \cdot \mathbf{V} = 0$):

$$u_r = \frac{\lambda R^2}{2r} \left[ 1 - \exp\left(-\left(\frac{r}{R}\right)^2\right) \right] p(z)$$

$$w_z = -\lambda \exp\left(-\left(\frac{r}{R}\right)^2\right) q(z)$$

where $R$ is the core downdraft radius, $\lambda$ is storm intensity, and $p(z), q(z)$ are altitude shaping functions.

#### The Bowles F-Factor Hazard Index
Quantifies the rate of aircraft specific kinetic energy depletion due to wind shear:

$$F = \frac{\dot{u}_{\text{wind}}}{g} - \frac{w_{\text{wind}}}{V_T}$$

#### Table 4: F-Factor Severity Classification
| F-Factor Range | Hazard Level | Operational Flight Impact |
|---|---|---|
| **$F < 0.0$** | Performance Increasing | Headwind surge / updraft; potential high approach overshoot |
| **$0.0 \le F \le 0.10$** | Mild to Moderate Shear | Manageable with standard throttle adjustments |
| **$F > 0.15$** | **Severe Wind Shear Hazard** | Energy loss rate exceeds transport aircraft thrust-to-weight ratio; mandates immediate escape maneuver |

---

### 5.3 Naval Aviation Carrier Burble (MIL-F-8785C)
* The aerodynamic wake of the carrier island creates a strong downdraft and headwind deficit directly over the landing ramp.
* Modeled via distance-to-ramp spatial gradient lookup tables scaling with Wind-Over-Deck (WOD).

---

## 6. Real-World Benchmark Aircraft Profiles

| Parameter | F-16C Block 50 | Boeing 777-200ER | Cessna 172S | MQ-9 Reaper |
|---|---|---|---|---|
| **Wing Loading ($W/S$)** | $\sim 430\text{ kg/m}^2$ | $\sim 680\text{ kg/m}^2$ | $\sim 68\text{ kg/m}^2$ | $\sim 410\text{ kg/m}^2$ |
| **Gust Sensitivity ($a_z / w_g$)**| Low (Heavy loading) | Very Low (High inertia) | Very High (Light chop) | Medium |
| **Max Demonstrated Crosswind**| $25\text{ kts}$ | $38\text{ kts}$ | $15\text{ kts}$ | $15\text{ kts}$ |
| **Max Operating Altitude** | $50,000+\text{ ft}$ | $43,100\text{ ft}$ | $14,000\text{ ft}$ | $50,000\text{ ft}$ |
| **Crosswind Technique** | Crab kick on touchdown | Crab / Decrab forward slip | Wing-low sideslip | Coordinated crab |

---

## 7. Physics-Thread Safety & Zero-Allocation C++ Architecture

Atmospheric synthesis runs inside Chaos `FAircraftPhysicsAsync::OnPreSimulate_Internal` without lock contention or dynamic allocations:

```cpp
#pragma once

#include "CoreMinimal.h"

// Plain, allocation-free atmospheric state evaluated on Chaos Physics Thread
struct FAircraftAtmosphereState
{
    float AltitudeMeters = 0.0f;
    float TemperatureKelvin = 288.15f;
    float PressurePascals = 101325.0f;
    float DensityKgPerM3 = 1.225f;
    float SpeedOfSoundMPerSec = 340.29f;

    // Vector flow velocities in Body coordinates (m/s)
    FVector RelativeAirspeedBody = FVector::ZeroVector;
    FVector SteadyWindBody = FVector::ZeroVector;
    FVector TurbulenceGustBody = FVector::ZeroVector;
    FVector TurbulenceAngularRateBody = FVector::ZeroVector;

    float TrueAirspeedMPerSec = 0.0f;
    float DynamicPressurePascals = 0.0f;
    float AlphaRad = 0.0f;
    float BetaRad = 0.0f;
};

// Discrete Tustin-discretized Dryden shaping filter state
struct FDrydenDiscreteFilter
{
    float StateU = 0.0f;
    float StateV[2] = {0.0f, 0.0f};
    float StateW[2] = {0.0f, 0.0f};

    // Update discrete filters using Gaussian white noise (Mu=0, Sigma=1)
    void Step(float Dt, float VTas, float AltAGL, float W20, FVector& OutGustLinear, FVector& OutGustAngular)
    {
        // 1. Evaluate scale lengths & intensities (MIL-F-8785C)
        // 2. Step discrete difference equations: x_k+1 = Phi * x_k + Gamma * eta
        // 3. Return correlated gust vectors without dynamic memory allocations
    }
};
```

---

## 8. Arcade Fallback Mode Specification

* **Toggle:** `bool bEnableAtmosphericWind = false` (or `bEnableArcadeAtmosphere = true`)
* **Fallback Behavior:**
  - Ambient wind vector, boundary layer wind shear, and stochastic gusts are forced to zero:
    $$\mathbf{V}_{\text{atm}}^{E} = \mathbf{0}, \quad \mathbf{V}_{\text{gust}} = \mathbf{0}$$
  - Relative airspeed matches inertial ground speed identically:
    $$\mathbf{V}_{\text{rel}}^{B} = \mathbf{C}_{BE} \mathbf{V}_{\text{aircraft}}^{E}$$
  - Dryden state-space filters are bypassed; random number generation and matrix updates are disabled.
  - No wind shear, crosswind drift, runway weathervaning, or microburst hazards occur.
  - Air density uses a simplified exponential altitude formula without temperature/pressure variations.

---

## 9. Authoritative References & Literature

* Military Specification MIL-F-8785C: *Flying Qualities of Piloted Airplanes* (Section 3.7: Atmospheric Disturbances).
* Department of Defense Interface Standard MIL-STD-1797A: *Flying Qualities of Piloted Aircraft*.
* International Civil Aviation Organization (ICAO): *Manual of the ICAO Standard Atmosphere* (Doc 7488).
* Bowles, Roland L.: *Windshear Detection and Avoidance: Airborne Systems Perspective*, NASA Langley Research Center.
* Oseguera, R.M., and R.L. Bowles: *A Simple, Analytical 3-Dimensional Downburst Model Based on Boundary Layer Terminal Velocity*, NASA TM-100632.
* Federal Aviation Regulations: *14 CFR Part 25 — Airworthiness Standards: Transport Category Airplanes* (§25.341: Gust and Turbulence Loads).