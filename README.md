# Apollo Guidance Computer

**An integrated aerospace engineering simulation environment for vehicle
design and mission analysis.**

![Language](https://img.shields.io/badge/language-C%2B%2B20-blue)
![Platforms](https://img.shields.io/badge/platforms-Linux%20%7C%20Windows%20(MSYS2)-lightgrey)
![Status](https://img.shields.io/badge/status-Phase%200%20%E2%80%94%20physics%20kernel-orange)
![License](https://img.shields.io/badge/license-MIT-green)

## Overview

Apollo Guidance Computer is a single environment for designing launch
vehicles, rocket engines and spacecraft, then simulating them through
complete missions in a high-fidelity model of the solar system.

The finished system is meant to cover the full path from concept to
flight:

- **Vehicle design.** Structures are built from parametric geometry and
  real material data rather than fixed components. Mass properties, inertia
  tensors, structural capacity and cost are computed from the geometry itself.
- **Propulsion design.** Engine performance comes from the design inputs:
  chamber conditions, propellant combination and mixture ratio, nozzle
  geometry, and injector limits. Thrust and specific impulse are outputs, not
  inputs.
- **Spacecraft systems.** Power, thermal control, structures, propulsion and
  guidance, navigation and control (GN&C) are modeled as coupled subsystems.
  Each one reports its operating margin continuously during flight.
- **Mission simulation.** Vehicles fly in a true N-body solar system with
  planetary oblateness, layered atmospheres, aerodynamic heating, solar
  radiation, eclipses and space weather. Trajectories are integrated
  directly, without patched-conic approximations.
- **Failure analysis.** Subsystems respond to the environment they actually
  experience. A failure happens because a physical margin was exceeded, and
  it can always be traced to a specific cause, time and value.
- **Historical reconstruction.** The J2000 reference frame and TDB timescale
  support start dates back to the 1950s, so historical vehicles and missions
  can be modeled and compared against the record.

It is intended for engineers, students and researchers who want to study how
design decisions propagate into mission performance and risk. It is a
general-purpose tool, not a fixed set of scenarios: users define their own
vehicles, missions and analysis questions.

## Engineering Principles

- **Validation first.** Every model is checked against conservation laws,
  analytic solutions or reference ephemerides before other work depends on it.
- **Reproducibility.** Integration is fixed-step and deterministic, in double
  precision. Builds never use `-ffast-math`.
- **SI internally.** Input data keeps its source units and is converted on
  load. Display units are handled only by the interface.
- **Data-driven.** Solar systems, materials and component definitions live in
  data files, not code.
- **Headless core.** The physics library is independent of any interface and
  is unit tested on its own.

---

## Current Status

Development is in **Phase 0, the physics kernel**. The N-body model and
planetary rails are complete and validated; reference frames and body rotation
are in progress.

**Solar system model.** The model has 19 bodies at J2000, in the ICRF frame
centered on the solar system barycenter:

- the Sun and the eight planets
- the Moon, Phobos, Deimos and the four Galilean moons
- Ceres, Pallas and Vesta

Gravity is pairwise Newtonian plus J2 about each parent's IAU pole. The J2
term has an equal reaction on the parent, so momentum is still conserved.
Integration uses a 4th-order Yoshida symplectic scheme at a 75 s step. Over a
60-day run, relative energy error stays below 1e-12 and angular momentum error
below 1e-10. The model has been validated against JPL Horizons.

**Planetary rails.** These precompute the solar system so that vehicle
simulations can query planetary states at any time without integrating the
planets themselves. Features:

- A rolling window covering 1 year behind and 2 years ahead of the current
  time
- A sampling stride for each body, chosen from its orbital dynamics against
  an error budget
- Cubic Hermite interpolation between samples, with error below 1.5 m and
  0.01 m/s compared with direct integration
- Body accelerations at any time, computed from gravity at the interpolated
  positions so they are continuous across samples and consistent with them
- Budgeted incremental advance
- State checkpoints every 32,768 steps
- Jumps to any epoch, forward or backward

A verification routine reports the interpolation error for every body.

**Time.** Calendar dates convert to and from TDB seconds since J2000 in both
directions, with input validation and leap-year handling, verified by round
trips over every day from 1900 to 2100.

**Reference frames.** A rotation-matrix type and a general frame transform
(origin state, orientation and angular velocity relative to ICRF) convert
positions, velocities and directions between frames, including the transport
term for rotating frames and frames rigidly attached to a parent.

The detailed Phase 0 checklist, including the remaining body-rotation and
geodesy work, is under [Phase Checklists](#phase-checklists).

## Roadmap

Each phase ends with a milestone that must work end to end before the next
phase begins. The visualization and design environment arrives early, in
Phase 2, and each later phase extends it to show and edit what that phase
adds.

| Phase | Scope | Milestone | Status |
|:---:|---|---|---|
| 0 | Physics kernel | Validated N-body solar system with planetary rails, time systems and body-fixed frames | 🟡 In progress |
| 1 | Rigid-body vehicle | A fixed two-stage vehicle flies from the pad to orbit under the N-body kernel, as a 6-DOF rigid body with an atmosphere and drag | ⚪ Planned |
| 2 | Visualization and design environment | The Phase 1 vehicle can be built in a designer, flown and watched in 3D, with its telemetry on screen | ⚪ Planned |
| 3 | Parametric design | Vehicles are defined by geometry and materials, and mass properties are integrated from that geometry | ⚪ Planned |
| 4 | Environment | Atmosphere, aeroheating, solar flux and eclipse produce physical loads on the vehicle | ⚪ Planned |
| 5 | Subsystem models | Propulsion, structures, thermal, power and GN&C each report live margins | ⚪ Planned |
| 6 | Failure modeling | Margin exhaustion produces deterministic, traceable failures with physical consequences | ⚪ Planned |
| 7 | Mission analysis | Multi-body transfer design and analysis, with numerically sound long-duration propagation | ⚪ Planned |

## Phase Checklists

Items are checked off as they are implemented and pass their validation
tests. Each phase's validation items are what decides that its milestone has
been reached.

### Phase 0 — Physics kernel

*Solar system and integration*
- [x] Vector math, physical constants and SI units throughout
- [x] Solar system definition files with Horizons states, converted to SI on load
- [x] 19-body model: Sun, planets, major moons, Ceres, Pallas, Vesta
- [x] Pairwise Newtonian gravity with J2 about each parent's IAU pole, with
      the reaction on the parent
- [x] Yoshida 4th-order symplectic integrator at a fixed 75 s step
- [x] Energy and momentum diagnostics
- [x] Validation against JPL Horizons

*Planetary rails*
- [x] Per-body sampling strides chosen against an error budget
- [x] Ring-buffer tracks over a rolling window (1 year back, 2 years ahead)
- [x] Cubic Hermite interpolation, verified against direct integration
- [x] Body accelerations at any time from gravity at interpolated positions
- [x] Budgeted incremental advance, checkpoints, and jumps to any epoch

*Time*
- [x] Calendar date ↔ TDB seconds since J2000, with input validation
- [ ] ΔT table and UT1 for Earth rotation
- [ ] UTC → TAI → TT → TDB chain with leap seconds, for historical launch dates

*Reference frames and rotation*
- [x] Rotation matrices (Mat3) in the frame convention
- [x] General frame transform: positions, velocities (with the ω × r term)
      and directions; frames rigidly attached to a parent
- [ ] IAU rotation models: pole and prime meridian (α₀, δ₀, W) for every body
- [ ] Periodic rotation terms where they matter (the Moon first)
- [ ] Earth rotation from the Earth Rotation Angle (UT1)
- [ ] Body-centered inertial, body-fixed and ENU frame builders on the rails
- [ ] Reference ellipsoids (WGS-84 for Earth); geodetic ↔ body-fixed conversion
- [ ] Launch-site data file

*Validation*
- [ ] Sidereal-day return of a surface point; 465.1 m/s equatorial speed
- [ ] Geodetic round trips within 1 mm, checked against MATLAB
- [ ] A launch pad's inertial track over one day matches the expected circle

**Milestone:** a validated N-body solar system on rails, with time systems
and body-fixed frames, ready for a vehicle.

### Phase 1 — Rigid-body vehicle

*Infrastructure*
- [ ] Scenario files and a headless scenario runner
- [ ] CSV telemetry logger with named channels and units, for MATLAB analysis

*Vehicle state and dynamics*
- [ ] Vehicle state: position, velocity, attitude quaternion, angular rate, mass
- [ ] Flight states: clamped on the pad, flying, landed, crashed
- [ ] Integration relative to the primary body, with the indirect term from
      the rails, and switching primaries at sphere-of-influence crossings
- [ ] Gravity from every rails body plus the primary's J2
- [ ] RK4 for powered flight, Dormand–Prince 5(4) for coasts, and
      time- and state-triggered events
- [ ] 6-DOF rotational dynamics (Euler's equations) with a fixed inertia per stage

*Passive vehicle validation*
- [ ] Two-body orbit against an independent Kepler propagation
- [ ] J2 nodal regression against the analytic rate
- [ ] Full-rails perturbations; RK4 convergence order

*Fixed propulsion and staging*
- [ ] Engines from tabulated thrust and Isp against ambient pressure
- [ ] Propellant flow, burnout, and staging events
- [ ] Thrust vector control through engine gimbal

*Atmosphere and aerodynamics*
- [ ] US Standard Atmosphere 1976, rotating with the planet
- [ ] Drag from C_D(Mach) tables; dynamic pressure, Mach and max-Q

*Guidance and control*
- [ ] Separate guidance, navigation and control loops at a fixed rate
- [ ] Vertical rise, pitch kick, gravity turn, closed-loop steering, cutoff
      and circularization
- [ ] Δv loss accounting: gravity, drag and steering

*Validation*
- [ ] Ascent compared against an independent MATLAB ascent simulation
- [ ] 200 km target orbit reached within ±5 km and 0.1° inclination
- [ ] Δv budget closes within 0.1%

**Milestone:** a fixed two-stage vehicle flies from the pad to orbit.

### Phase 2 — Visualization and design environment

*Application and rendering*
- [ ] raylib application (`apps/agc`) on top of `libsimcore`, with the
      simulation running at its fixed step independently of the frame rate
- [ ] Rendering interpolated between simulation steps, so motion is smooth at
      any frame rate without changing the physics
- [ ] Floating origin and multiple depth passes, so a launch pad and the whole
      solar system render without precision loss
- [ ] Bodies drawn as rotating ellipsoids, using the Phase 0 rotation models
- [ ] Vehicle meshes generated from the stage definitions

*Views and flight*
- [ ] Chase, free and orbit cameras
- [ ] Map view with orbits, the predicted trajectory, and apoapsis and
      periapsis markers
- [ ] Flight HUD: altitude, speed, dynamic pressure, Mach, attitude and
      propellant remaining
- [ ] Flight controls, staging, and time warp (physics warp in flight, rails
      warp on coasts)
- [ ] Live telemetry plots

*Designer*
- [ ] Form-based editing of stages, engines and tanks
- [ ] Live readouts: mass, Δv per stage and total, thrust-to-weight
- [ ] Versioned vehicle definition format, with save and load
- [ ] "Simulate ascent" from the designer, straight to the pad

*Validation*
- [ ] Results are identical with and without rendering, at any frame rate
- [ ] Trajectories drawn on screen match the logged telemetry
- [ ] Save and load reproduce a run exactly

**Milestone:** the Phase 1 vehicle can be built in the designer, flown and
watched in 3D, with its telemetry on screen. Later phases extend this
environment rather than adding a separate one.

### Phase 3 — Parametric design

*Data*
- [ ] Loader diagnostics: line-numbered errors, strict number parsing, exact
      value counts, required and paired fields, plausibility checks
- [ ] Table-driven key handling so new data fields are one entry each
- [ ] Material database: density, strength, stiffness and temperature limits
- [ ] Propellant database and offline-generated combustion (CEA) tables

*Structures and mass properties*
- [ ] Parametric tanks, interstages, fairings and adapters from geometry
- [ ] Wall thickness from pressure (hoop stress) and margin requirements
- [ ] Mass, center of gravity and inertia tensor integrated from geometry
- [ ] Mass properties that update as propellant drains
- [ ] Cost estimates from geometry, materials and manufacturing assumptions

*Engines*
- [ ] Ideal-nozzle performance from O/F, chamber pressure, area ratio and
      throat area
- [ ] Thrust and Isp against ambient pressure; nozzle flow-separation check

*Design environment*
- [ ] Geometry and material editing in the designer
- [ ] Engine design inputs with live thrust and Isp
- [ ] Mass-property readouts and center-of-gravity travel display

*Validation*
- [ ] Isp calibrated against historical engines
- [ ] Tank geometry and mass against reference designs
- [ ] Center-of-gravity travel during burns; Tsiolkovsky check to 1e-6

**Milestone:** vehicles are defined by geometry and materials, and their
mass properties come from that geometry.

### Phase 4 — Environment

- [ ] Atmosphere above 86 km and its response to solar and geomagnetic activity
- [ ] Aerodynamic coefficients from vehicle geometry
- [ ] Aerodynamic heating: stagnation-point and distributed heat flux
- [ ] Solar flux, planetary albedo and infrared
- [ ] Eclipse and shadow geometry (umbra and penumbra)
- [ ] Space weather inputs: solar activity indices and particle environment
- [ ] Structural loads from thrust, aerodynamics and inertia
- [ ] Design environment: lighting and eclipse from the solar model, and
      heating and load overlays on the vehicle
- [ ] Validation of heating and loads against reference flight data

**Milestone:** the environment produces physical loads on the vehicle.

### Phase 5 — Subsystem models

- [ ] Propulsion: feed system, tank pressurization and ullage
- [ ] Structures: load margins at each structural element
- [ ] Thermal: node model with conduction, radiation and heating inputs
- [ ] Power: solar arrays, batteries and loads
- [ ] GN&C: sensors with noise and bias, a navigation filter, actuator limits
- [ ] Every subsystem reports its live operating margins in telemetry
- [ ] Design environment: subsystem configuration in the designer, and live
      margin dashboards in flight

**Milestone:** propulsion, structures, thermal, power and GN&C each report
live margins.

### Phase 6 — Failure modeling

- [ ] Failure criteria tied to physical margins
- [ ] Deterministic, seeded stochastic effects so every run is reproducible
- [ ] Failure consequences that propagate through the vehicle
- [ ] A failure log tracing each failure to its cause, time and value
- [ ] Fault injection for test and analysis
- [ ] Exact replay of any run from its inputs
- [ ] Design environment: failure log, fault injection controls, and replay
      with a timeline

**Milestone:** margin exhaustion produces deterministic, traceable failures
with physical consequences.

### Phase 7 — Mission analysis

- [ ] Lambert solver and porkchop plots for transfer design
- [ ] Maneuver planning and optimization
- [ ] Higher-order gravity fields and solar radiation pressure
- [ ] Numerically sound long-duration propagation
- [ ] Optional JPL DE440 ephemeris alongside the integrated solar system
- [ ] Historical mission reconstruction compared against the flight record
- [ ] Design environment: maneuver nodes, transfer planning views and
      porkchop plots

**Milestone:** multi-body transfers can be designed and analyzed with
numerically sound long-duration propagation.

---

## Repository Layout

```
src/
  core/              constants, Vec3, Mat3, reference frames,
                     integer floor math, time systems
  env/               solar system model, loader, gravity (N-body + J2),
                     integrators, diagnostics, planetary rails
apps/
  scenario_runner/   headless command-line runner
  agc/               graphical interface (raylib, Phase 2)
tests/               test framework and test cases
data/systems/        solar system definition files (.sys)
```

The core compiles into a static library, `libsimcore.a`. Every executable
links against it.

## Building and Testing

You need a C++20 compiler (GCC or Clang) and GNU Make. It builds on Linux and
on Windows with MSYS2 / MinGW-w64 (UCRT64).

```sh
make                 # debug build
make test            # build and run the test suite
make run             # build and run the scenario runner
make BUILD=release   # optimized build in build/release/
make clean
make help            # list all options
```

Options:

| Option | Values | Default |
|---|---|---|
| `BUILD` | `debug`, `release` | `debug` |
| `SAN` | `0`, `1`: address and undefined-behavior sanitizers | `1` on Linux debug |
| `STATIC` | `0`, `1` | `1` on Windows |
| `CXX` | compiler | system default |
| `ARGS` | arguments for `make run` | — |
| `RAYLIB_PATH` | raylib location on Windows | — |

The rails tests propagate several simulated years, so use
`make test BUILD=release` for a fast run. Run executables from the repository
root so they can find `data/`.

## System Definition Format

Files use JPL Horizons units, which are converted to SI on load. `//` starts a
comment. A parent body must be defined before its children.

```
epoch0 YEAR MONTH DAY HOUR MIN SEC

{
    name     NAME
    naifId   NAIF_ID
    mu       GM              // km^3/s^2
    radius   R               // km, mean
    parent   PARENT_NAIF_ID  // -1 for none
    position X Y Z           // km
    velocity VX VY VZ        // km/s

    // optional oblateness
    j2       J2
    refrad   R_REF           // km, the radius J2 is defined against
    pole     RA DEC          // degrees, IAU pole direction
}
```

## Use of AI

Claude (Anthropic) has been used in a support role: for research, for
discussing design and implementation approaches, and for documentation such
as this README. The simulation source code in `src/` and `apps/` was written
by the author. Claude wrote the `Makefile` and some of the unit tests in
`tests/`, using the author's own test framework and style.

## License

MIT. See [LICENSE](LICENSE).
