# Apollo Guidance Computer

A from-scratch aerospace engineering simulation written in C++20. The goal is a
spaceflight sim in the spirit of Kerbal Space Program with more engineering
depth: rockets, engines and spacecraft are designed from procedural,
fully parametric components and then flown through an N-body model of the
solar system. Along the way they have to survive a real environment, and their
subsystems can fail for reasons you can trace back to the design.

No game engine is used. The simulation core is a headless library; the
front end will be built on [raylib](https://www.raylib.com/) with a lightweight
GUI library.

## Goals

- **Procedural parts, not a catalog.** A tank is a shape (cylinder, frustum,
  dome, …) with dimensions, wall thickness and a material. Mass, inertia,
  strength and cost are derived from those parameters, not looked up.
- **More design depth than KSP.** Structural margin, thermal margin and
  propulsion performance are numbers the designer has to manage, not a single
  "part health" value.
- **True N-body flight.** Every significant body pulls on every other one
  continuously. There are no patched conics and no sphere-of-influence handoffs.
- **Simulated subsystems with explainable failures.** Propulsion, structures,
  thermal, power and avionics react to the actual flight environment. A failure
  is the result of a margin reaching zero, never a random dice roll you can't
  explain.
- **Historically usable.** The sim uses the J2000 frame and TDB time, and
  is meant to be able to start anywhere from the 1950s onward so that
  historical missions can be recreated.

### Design rules

- SI units everywhere inside the core. Unit conversion happens only on load
  (data files) and in the UI.
- Double precision throughout.
- Fixed, deterministic timestep. Never build with `-ffast-math`; it breaks
  bit-for-bit determinism.
- Data-driven: solar systems, and later materials and part definitions, live
  in data files rather than code.

## Roadmap

Each phase ends with a concrete milestone that works end to end before the
next phase starts.

### Phase 0: Physics kernel (headless) — *in progress*

- [x] `Vec3` math type with tests
- [x] Physical constants header (SI)
- [x] Body state / body info model, stored as GM (μ) rather than mass
- [x] Pairwise Newtonian N-body acceleration
- [x] Conservation diagnostics: total energy, linear and angular momentum
- [x] Symplectic integrators: leapfrog (drift-kick-drift) and Yoshida 4th order
- [x] Solar system loader (`.sys` data file, NASA Horizons units converted to SI)
- [x] Calendar date → TDB seconds since J2000
- [x] J2 oblateness, with an equal and opposite reaction on the parent body
- [x] Validation against JPL Horizons
- [ ] Time system: inverse conversion (TDB seconds → date), date-based run end times
- [ ] Loader hardening: line-numbered errors, token-count and required-field checks
- [ ] Planetary rails: precomputed rolling window, 1 year behind and 2 years
      ahead of sim time, with Hermite interpolation between samples

**Milestone:** a command-line tool that loads the solar system from a file,
propagates it, and reports conservation error and position error against
Horizons.

### Phase 1: Rigid rocket, fixed parts

A single 6-DOF rigid body with hardcoded tank, engine and capsule; mass that
falls as propellant burns; simple staging; an exponential atmosphere with drag;
a minimal launch / watch / stage UI.

**Milestone:** launch a hardcoded two-stage rocket from a pad, reach orbit, and
coast under the Phase 0 N-body kernel.

### Phase 2: Procedural part system

A part is a geometry generator plus a material plus derived properties.
Geometry primitives are combined with a small set of operations. Materials
come from a data table. Mass and the inertia tensor are integrated over the
actual geometry. This phase adds procedural tanks, engine bells (expansion
ratio comes from the geometry) and structural pieces, with attach nodes
derived from the geometry.

**Milestone:** build a rocket by setting geometry parameters instead of picking
catalog parts, then fly it through the Phase 1 flight loop.

### Phase 3: Environment model

A layered atmosphere (density, temperature, pressure); per-surface
aerodynamic heating (e.g. Sutton-Graves); solar flux versus distance; and
eclipse detection.

**Milestone:** a vehicle's surface temperature rises during ascent and reentry
and falls in shadow.

### Phase 4: Subsystem simulation

Added one subsystem at a time, each exposing a *margin* (its distance from
failure):

- **Propulsion:** chamber pressure, mixture ratio, combustion efficiency,
  throat erosion, throttle limits that come from the injector design
- **Structures:** beam-theory axial, bending and buckling loads along the stack
- **Thermal:** lumped-mass model per part, checked against each material's
  limits
- **Power:** generation versus consumption through eclipses
- **Avionics and guidance:** noisy, delayed sensors and closed-loop control

**Milestone (per subsystem):** a deliberately under-margined design fails, and
the failure traces back to a specific number.

### Phase 5: Failure model

Deterministic failures happen when a margin crosses zero. Probabilistic
failures are optional and become less likely as the design margin grows.
A failure has physical consequences: parts separate and become debris with
their own physics.

**Milestone:** two identical-looking rockets with different margins fly the same
profile and produce different outcomes, each with a clear explanation.

### Phase 6: Full N-body flight

Transfer planning tools that work without patched-conic assumptions, a
time-warp strategy that stays numerically sound, and multi-body missions.

**Milestone:** fly a transfer, such as a lunar transfer perturbed by the Sun,
where a patched-conic model would visibly get the wrong answer.

### Phase 7: Editor and UX (raylib app)

Live margin and Δv readouts while designing, stress and thermal overlays on the
vehicle, and save/load of vehicle designs as data files.

**Milestone:** design, save, reload and fly a vehicle entirely through the UI.

### Phase 8: Campaign layer (optional)

Contracts, budget, and a tech tree that gates materials and geometry options.

## Current state

The project is in **Phase 0**. The N-body core works, is tested, and has been
validated against JPL Horizons. The remaining pieces are the time system,
loader hardening and planetary rails.

**Solar system.** `data/systems/j2000.sys` defines 19 bodies at the J2000 epoch
(2000-01-01 12:00 TDB), in the ICRF frame centered on the solar system
barycenter:

- Sun, Mercury, Venus, Earth, Mars, Jupiter, Saturn, Uranus, Neptune
- Moon, Phobos, Deimos, Io, Europa, Ganymede, Callisto
- Ceres, Pallas, Vesta

Each body has its GM, radius and parent. Bodies with a known J2 also carry a
reference radius and their IAU pole direction.

**Physics.** Pairwise Newtonian gravity, plus J2 acceleration from each body's
parent. Integration uses Yoshida 4th order, built from three leapfrog
sub-steps. The scenario runner uses a 75 s step.

**Tests.** 23 tests, all passing:

- Integer floor division and modulo
- Date → TDB conversion, including leap-year rules and dates in 1950 and 2100
- Loader correctness, checking body count, Earth, Moon and Phobos values
- Error checks: unknown NAIF IDs, and a rails window requested with no timestep
- A 60-day full-system run in which relative energy and linear momentum error
  stay below 1e-12 and angular momentum error stays below 1e-10
- Rails window sizing for several timesteps

**Rails.** Only the data structures (`Sample`, `Track`, `Rail`) and the window
sizing exist so far. Generation and interpolation are not written yet.

## Repository layout

```
src/
  core/        constants, Vec3, integer math, date -> TDB time
  env/         solar system model, loader, gravity (N-body + J2),
               integrators, conservation diagnostics, planetary rails
apps/
  scenario_runner/   headless runner: loads the system, integrates 60 days,
                     prints conservation error and Phobos/Io positions
  agc/               raylib front end (Phase 7, not started)
tests/         minimal self-contained test framework and test cases
data/
  systems/     solar system definition files (.sys)
```

## Building

Requires a C++20 compiler (g++ or clang++) and `make`. It builds on Linux and
on Windows with MSYS2 / MinGW (UCRT64).

```sh
make                 # debug build of everything
make test            # build and run the tests
make run             # build and run the scenario runner
make BUILD=release   # optimized -O3 build in build/release/
make clean           # delete build/
make help            # list all options
```

Options: `BUILD=debug|release`, `SAN=0|1` (sanitizers; on by default in Linux
debug builds), `STATIC=0|1`, `CXX=clang++`, `ARGS="..."`, `RAYLIB_PATH=...`.
New `.cpp` files are picked up automatically.

Run the scenario runner from the repository root so it can find
`data/systems/j2000.sys`. It waits for Enter after listing the bodies.

## System file format

Values use NASA Horizons units (km, km/s, km³/s², degrees) and are converted
to SI on load. Lines starting with `//` are comments.

```
epoch0 YEAR MONTH DAY HOUR MIN SEC
{
    name     NAME
    naifId   ID
    mu       GM            // km^3/s^2
    radius   R             // km, mean
    parent   PARENT_NAIF   // -1 for none; the parent must appear earlier
    position X Y Z         // km
    velocity VX VY VZ      // km/s

    // optional
    j2       J2
    refrad   R_REF         // km, the radius J2 is defined against
    pole     RA DEC        // degrees
}
```

## Use of AI

Claude (Anthropic) has been used on this project in a support role only: for
research, for discussing design and implementation approaches, and for
documentation such as this README. All simulation source code under `src/`,
`apps/` and `tests/` was written by the author. The one exception is the build
tooling: the `Makefile` was written by Claude.

## License

MIT. See [LICENSE](LICENSE).
