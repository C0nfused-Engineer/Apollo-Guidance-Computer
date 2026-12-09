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

**Remaining Phase 0 work:**

- [x] TDB ↔ calendar date conversion, with input validation
- [x] Rotation matrices and general reference-frame transforms
- [ ] Body rotation: IAU pole and prime-meridian models, and Earth rotation
      from UT1
- [ ] Geodetic coordinates (WGS-84), local ENU frames and launch sites
- [ ] Loader diagnostics: line-numbered errors, strict parsing and
      required-field checks
- [ ] A scenario runner built on the rails system, with CSV telemetry

## Roadmap

Each phase ends with a milestone that must work end to end before the next
phase begins.

| Phase | Scope | Milestone | Status |
|:---:|---|---|---|
| 0 | Physics kernel | Validated N-body solar system with planetary rails | 🟡 In progress |
| 1 | Rigid-body vehicle | A fixed two-stage vehicle flies from the pad to orbit under the N-body kernel, as a 6-DOF rigid body with an atmosphere and drag | ⚪ Planned |
| 2 | Parametric design | Vehicles are defined by geometry and materials, and mass properties are integrated from that geometry | ⚪ Planned |
| 3 | Environment | Atmosphere, aeroheating, solar flux and eclipse produce physical loads on the vehicle | ⚪ Planned |
| 4 | Subsystem models | Propulsion, structures, thermal, power and GN&C each report live margins | ⚪ Planned |
| 5 | Failure modeling | Margin exhaustion produces deterministic, traceable failures with physical consequences | ⚪ Planned |
| 6 | Mission analysis | Multi-body transfer design and analysis, with numerically sound long-duration propagation | ⚪ Planned |
| 7 | Design environment | A graphical interface for building vehicles, running missions and reviewing margins and results | ⚪ Planned |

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
  agc/               graphical interface (raylib, Phase 7)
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
