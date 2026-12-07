# Apollo Guidance Computer

**A simulation-quality aerospace engineering sandbox.**

![Language](https://img.shields.io/badge/language-C%2B%2B20-blue)
![Platforms](https://img.shields.io/badge/platforms-Linux%20%7C%20Windows%20(MSYS2)-lightgrey)
![Status](https://img.shields.io/badge/status-Phase%200%20%E2%80%94%20physics%20kernel-orange)
![License](https://img.shields.io/badge/license-MIT-green)

Apollo Guidance Computer is a from-scratch engineering simulation for designing
launch vehicles, engines and spacecraft and flying them through a physically
faithful model of the solar system. It is a sandbox in the sense that the
player sets the goals. It aims for simulation quality in the sense that every
result should be explainable and traceable to real physics, and should be
validated against reference data wherever such data exists.

---

## Contents

- [Project Goals](#project-goals)
- [Engineering Principles](#engineering-principles)
- [Current Status](#current-status)
- [Roadmap](#roadmap)
- [Architecture](#architecture)
- [Building and Testing](#building-and-testing)
- [Data Formats](#data-formats)
- [Use of AI](#use-of-ai)
- [License](#license)

---

## Project Goals

| Area | Goal |
|---|---|
| **Vehicle design** | Fully parametric components instead of a fixed part catalog. Geometry, material and wall thickness determine mass, inertia, strength and cost. |
| **Propulsion** | Engine performance comes from the design itself: chamber conditions, mixture ratio, nozzle geometry and injector limits. |
| **Orbital mechanics** | A true N-body solar system with planetary oblateness. No patched conics, no sphere-of-influence handoffs. |
| **Environment** | Layered atmospheres, aerodynamic heating, solar flux and eclipses, and space weather. |
| **Subsystems and failures** | Structures, thermal, power, propulsion and avionics are modeled continuously. A failure happens because a margin reached zero, so it can always be explained. |
| **Historical fidelity** | J2000 reference frame and TDB timescale, with start dates back to the 1950s, so historical missions can be recreated. |

## Engineering Principles

- **SI units throughout the core.** Data files keep their source units, such
  as JPL Horizons km and km/s, and are converted on load. Display units belong
  to the UI only.
- **Double precision everywhere.**
- **Deterministic, fixed-step integration.** Builds never use `-ffast-math`,
  because it breaks bit-for-bit reproducibility.
- **Validation before features.** Each model is checked against conservation
  laws, analytic cases or reference ephemerides before anything is built on it.
- **Data-driven content.** Solar systems are defined in data files, and
  materials and part definitions will be too.
- **Headless core.** The physics library has no dependency on the renderer and
  is fully unit tested on its own.

---

## Current Status

**Phase 0 (physics kernel) is nearly complete.** The N-body model is
implemented, validated against JPL Horizons and covered by 97 unit tests, and
the planetary rails system is functional.

### Solar system model

- 19 bodies at the J2000 epoch (2000-01-01 12:00 TDB), in the ICRF frame
  centered on the solar system barycenter:
  - Sun and the eight planets
  - Moon, Phobos, Deimos, Io, Europa, Ganymede and Callisto
  - Ceres, Pallas and Vesta
- Pairwise Newtonian gravity, plus **J2 oblateness** taken about each parent
  body's IAU pole. Each J2 force has an equal and opposite reaction on the
  parent, so momentum is still conserved.
- **Yoshida 4th-order symplectic integrator**, built from leapfrog
  drift-kick-drift sub-steps. The default step is 75 s.
- **Validated against JPL Horizons** ephemerides.
- **Conservation:** over a 60-day full-system run, relative energy and linear
  momentum error stay below 1e-12 and angular momentum error stays below 1e-10.

### Planetary rails

Planetary rails precompute the planets' paths so that vehicles can query
planetary positions cheaply, at any time, without integrating the solar system
themselves.

- **Rolling window** covering 1 year behind and 2 years ahead of the current
  simulation time. Each body's samples are kept in a ring buffer.
- **Adaptive per-body sampling stride.** Each body's stride is a power of two,
  chosen from its orbit's periapsis dynamics against an interpolation error
  budget. Fast moons are sampled densely; slow outer planets sparsely.
- **Cubic Hermite interpolation** of position and velocity between samples.
  Measured interpolation error stays below 1.5 m in position and 0.01 m/s in
  velocity, compared with direct integration.
- **Queries** by step or by continuous time, for a single body or for the
  whole system.
- **Incremental advance** with a per-call step budget, so the window can be
  extended a little each frame.
- **Checkpoints and time jumps.** Full system state is checkpointed every
  32,768 steps. A jump to any time, forward or backward, rebuilds the window
  from the nearest checkpoint.
- A **verification tool** compares the rails against direct integration and
  reports the maximum and average position and velocity error for every body.

### Supporting modules

- Calendar date → TDB seconds since J2000, covering leap-year rules
- Floor division and modulo for negative step indices
- Conservation diagnostics: total energy, linear momentum and angular momentum
- Solar system loader for `.sys` definition files

### Test suite

97 unit tests, all passing, covering:

- Integer floor math
- Time conversion
- The system loader
- N-body conservation
- Rails verification
- Hermite interpolation
- Rails lookups by step and by time
- Window advancement
- Checkpoints and time jumps

### Remaining Phase 0 work

- [ ] TDB seconds → calendar date (`GregorianFromTDB` is declared but not yet
      implemented) and date-based run end times
- [ ] Loader hardening: line-numbered error messages and required-field checks
- [ ] Scenario runner rewritten around the rails system

---

## Roadmap

Each phase ends with a concrete milestone that has to work end to end before
the next phase begins.

| Phase | Title | Milestone | Status |
|:---:|---|---|---|
| 0 | **Physics kernel** | Headless N-body solar system, validated against Horizons, with planetary rails | 🟡 Nearly complete |
| 1 | **Rigid rocket, fixed parts** | Launch a hardcoded two-stage rocket from a pad to orbit under the N-body kernel | ⚪ Planned |
| 2 | **Procedural part system** | Build a vehicle from geometry parameters instead of catalog parts, then fly it | ⚪ Planned |
| 3 | **Environment model** | Surface temperature rises during ascent and reentry and falls in shadow | ⚪ Planned |
| 4 | **Subsystem simulation** | An under-margined design fails, and the failure traces back to a specific number | ⚪ Planned |
| 5 | **Failure model** | Two similar vehicles with different margins have different, explainable outcomes | ⚪ Planned |
| 6 | **Full N-body flight** | A transfer where patched conics would visibly give the wrong answer | ⚪ Planned |
| 7 | **Editor and UX** | Design, save, reload and fly a vehicle entirely through the raylib UI | ⚪ Planned |
| 8 | **Campaign layer** *(optional)* | Contracts, budget and a tech tree | ⚪ Optional |

<details>
<summary><b>Phase details</b></summary>

**Phase 1: Rigid rocket, fixed parts.** A 6-DOF rigid body with hardcoded
tank, engine and capsule; mass that falls as propellant burns; discrete
staging; an exponential atmosphere with drag; and a minimal launch / watch /
stage interface.

**Phase 2: Procedural part system.** A part is a geometry generator plus a
material plus derived properties. Primitives (cylinder, frustum, dome,
ellipsoid) are combined with stacking and wall-thickness operations. Materials
come from a data table. Mass and the inertia tensor are integrated over the
actual geometry. This phase adds procedural tanks, engine bells (expansion
ratio comes from the geometry) and structural pieces, with attach nodes derived
from the geometry.

**Phase 3: Environment model.** A layered atmosphere (density, temperature,
pressure); per-surface aerodynamic heating (e.g. Sutton-Graves); solar flux
versus distance; and eclipse detection.

**Phase 4: Subsystem simulation.** Each subsystem exposes a margin, its
distance from failure:

- Propulsion: chamber pressure, mixture ratio, combustion efficiency, throat
  erosion, injector-derived throttle limits
- Structures: beam-theory axial, bending and buckling loads
- Thermal: lumped-mass model per part
- Power: generation versus consumption through eclipses
- Avionics and guidance: noisy, delayed sensors and closed-loop control

**Phase 5: Failure model.** Deterministic failures happen when a margin
crosses zero. Probabilistic failures are optional and become less likely as
the design margin grows. Failures have physical consequences: parts separate
and become debris with their own physics.

**Phase 6: Full N-body flight.** Transfer planning tools that don't rely on
patched-conic assumptions, a time-warp strategy that stays numerically sound,
and multi-body missions.

**Phase 7: Editor and UX.** Live margin and Δv readouts while designing,
stress and thermal overlays on the vehicle, and vehicle designs saved and
loaded as data files.

</details>

---

## Architecture

```
apollo-guidance-computer/
├── src/                     Simulation core -> libsimcore.a
│   ├── core/                Constants, Vec3, integer floor math, time systems
│   └── env/                 Solar system model, system loader, gravity
│                            (N-body + J2), integrators, diagnostics,
│                            planetary rails
├── apps/
│   ├── scenario_runner/     Headless command-line runner
│   └── agc/                 raylib front end (Phase 7)
├── tests/                   Custom lightweight test framework and test cases
└── data/
    └── systems/             Solar system definition files (.sys)
```

The core builds as a static library, `libsimcore.a`. The scenario runner, the
test executable and the future graphical front end all link against it.

---

## Building and Testing

**Requirements:** a C++20 compiler (GCC or Clang) and GNU Make. It builds on
Linux and on Windows with MSYS2 / MinGW-w64 (UCRT64).

```sh
make                 # debug build of everything
make test            # build and run the test suite
make run             # build and run the scenario runner
make BUILD=release   # optimized -O3 build in build/release/
make clean           # delete build/
make help            # list all options
```

| Option | Values | Default |
|---|---|---|
| `BUILD` | `debug`, `release` | `debug` |
| `SAN` | `0`, `1` (address and undefined-behavior sanitizers) | `1` on Linux debug, `0` on Windows |
| `STATIC` | `0`, `1` | `1` on Windows, `0` on Linux |
| `CXX` | any C++20 compiler | system default |
| `ARGS` | extra arguments for `make run` | — |
| `RAYLIB_PATH` | raylib location (Windows) | — |

New `.cpp` files are picked up automatically. The rails tests integrate
several simulated years of the full solar system, so
`make test BUILD=release` is much faster than a debug run with sanitizers.

Run executables from the repository root so they can find `data/`.

---

## Data Formats

### Solar system definition (`.sys`)

Values use NASA JPL Horizons units and are converted to SI on load. Lines
beginning with `//` are comments. Parents must be defined before their
children.

```
epoch0 YEAR MONTH DAY HOUR MIN SEC

{
    name     NAME
    naifId   NAIF_ID
    mu       GM              // km^3/s^2
    radius   R               // km (mean)
    parent   PARENT_NAIF_ID  // -1 for none

    position X Y Z           // km
    velocity VX VY VZ        // km/s

    // Optional: oblateness
    j2       J2
    refrad   R_REF           // km, the radius J2 is defined against
    pole     RA DEC          // degrees, IAU pole direction
}
```

---

## Use of AI

Claude (Anthropic) has been used on this project in a support role: for
research, for discussing design and implementation approaches, and for
documentation such as this README. The simulation source code in `src/` and
`apps/` was written by the author. Claude wrote the build tooling (the
`Makefile`) and some of the unit tests in `tests/`, using the author's own
test framework and style.

---

## License

Released under the MIT License. See [LICENSE](LICENSE).
