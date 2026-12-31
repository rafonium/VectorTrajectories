<div align="center">

<h1>VectorTrajectories</h1>

<p>Zero-GC, background-threaded atmospheric trajectory predictor, 3-DOF NASA FNPEG bank-angle energy guidance solver, and multi-orbit deorbit planner for Kerbal Space Program 1.12.5 supporting Stock Aero, FARRedux, and StarshipFlaps.</p>

<p>
  <img src="https://img.shields.io/badge/KSP-1.12.5-0f172a?style=flat-square" alt="KSP 1.12.5">
  <img src="https://img.shields.io/badge/version-0.1.0-0284c7?style=flat-square" alt="Version 0.1.0">
  <img src="https://img.shields.io/badge/.NET-4.7.2-1e293b?style=flat-square" alt=".NET 4.7.2">
  <img src="https://img.shields.io/badge/dependencies-none-15803d?style=flat-square" alt="Zero hard dependencies">
  <img src="https://img.shields.io/badge/aero-Stock%20%2B%20FARRedux%20%2B%20Flaps-0284c7?style=flat-square" alt="Stock, FARRedux, and StarshipFlaps">
  <img src="https://img.shields.io/badge/license-MIT-15803d?style=flat-square" alt="License MIT">
</p>

<p>
  <a href="#overview">Overview</a> |
  <a href="#aerodynamic-models">Aero models</a> |
  <a href="#fnpeg-energy-guidance-and-deorbit-planner">FNPEG and Deorbit</a> |
  <a href="#overlays-and-legacy-coexistence">Overlays</a> |
  <a href="#public-api-and-persistence">API and config</a> |
  <a href="#installation">Installation</a> |
  <a href="#building-from-source">Build</a>
</p>

</div>

## Overview

Classic KSP trajectory predictors evaluate aerodynamic drag on the Unity main thread and burn `2` to `4 ms` per frame during atmospheric reentry or maneuver dragging. VectorTrajectories moves all Universal Variables Kepler propagation, 3-DOF adaptive RK4 lifting entry integration, NASA FNPEG bank-angle shooting, and multi-orbit deorbit planning onto a dedicated `BelowNormal` worker thread (`VectorTrajectories_Solver`) with lock-free double-buffered `Interlocked.Exchange` handoff and preallocated buffers holding `1,024` trajectory points, `64` corridor samples, `8` roll reversals, and `32` terrain bracket samples.

The plugin compiles with zero hard third-party dependencies, binds via compiled reflection delegates to `FARRedux` and `StarshipFlaps` when installed, renders batched zero-GC Map View and Flight View overlays, and exposes `TrajectoriesAPI` for VectorHUD and external autopilots.

| Property | Value |
|---|---|
| Target game | Kerbal Space Program 1.12.5 on `.NET Framework 4.7.2` |
| Hard dependencies | None. Zero Harmony, KSPBurst, FAR, or UI toolbar dependencies |
| Soft-optional integrations | `FARRedux` / `FerramAerospaceResearch` `0.17+`, `StarshipFlaps`, `VectorHUD`, legacy `Trajectories.dll` silencer |
| Submission cadence | `10 Hz` in atmosphere or under thrust, `4 Hz` Map View coast, `2.86 Hz` Flight View coast, instant on node drag |
| Steady-state GC | `0 B/frame` via double-buffered structs and cached PQS terrain hits |
| Persisted settings | `PluginData/vector_trajectories.cfg` plus `VectorTrajectoriesScenario` per-vessel state |

## Architecture

```mermaid
flowchart TB
    Main[Main Thread: VectorTrajectoriesController\nSnapshots Stock/FAR/StarshipFlaps + OnlineAeroEstimator] --> Queue[Lock-Free SolveRequest]
    Queue --> Worker[Worker Thread: VectorTrajectories_Solver\nKeplerMath + EntryPropagator + AeroPolarSolver + DeorbitPlanner]
    Worker --> Swap[Interlocked.Exchange Double Buffer\nTrajectoryBuffer + DeorbitPlanResult]
    Swap --> PQS[Cached 5-Step PQS Terrain Bisection\n< 0.02 ms on impact shift > 0.004 deg]
    PQS --> Map[MapTrajectoryOverlay\nSingle 2048-vert ScaledSpace Mesh]
    PQS --> Flight[FlightTrajectoryOverlay\nGL.LINES trajectory + 3D Runway and HAC]
    PQS --> API[TrajectoriesAPI\nConsumed by VectorHUD and autopilots]
```

## Aerodynamic models

- **FARRedux and FAR cache mode (`UseCache = true`).** Populates a lazy `24 x 19 x 20` velocity by AoA by altitude table up to `10,000 m/s` indexed in `(sqrt(v / 10000), AoA, (alt / atmoDepth)^(2/3))` and normalized by `rho * v^2`. 3-DOF banked lift decomposes vertical and lateral forces with zero extra FAR calls. Uses `FARAPI.VesselAeroSnapshotVersion` for `O(1)` snapshot freshness checks and zero-boxing `SnapshotAdapter<TSnap>`.
- **FAR exact mode (`UseCache = false`).** Evaluates true rotating-body latitude, longitude, altitude, and UT directly via `FARAPI.CalculateSnapshotAeroForcesAt` on every RK4 substep.
- **Stock 1:1 aerodynamic model.** Captures a `256`-sample atmosphere density and sound-speed table, a `25 x 12` AoA-by-Mach table across `-180` to `+180 deg` and `Mach 0` to `25` directly from `Part.DragCubes`, `BodyLiftCurve`, `ModuleLiftingSurface`, and `ModuleControlSurface` including deployed airbrakes and cargo-bay shielding, plus a `128`-point log-spaced `DragCurvePseudoReynolds` table from `1e-5` to `1e4`.
- **Native `StarshipFlaps` off-thread evaluation.** Soft-reflects both `ModuleStarshipFlap` and `ModuleStarshipWingFlap` so articulated belly-flop blades and hybrid wing/elevon panels evaluate off-thread alongside both Stock and FAR voxel hulls without double-counting.

## FNPEG energy guidance and deorbit planner

### 3-DOF adaptive RK4 and NASA FNPEG predictor-corrector

`EntryPropagator` integrates lifting entry trajectories up to `7,200 s` over `5,500` full steps or `3,200` trial steps at configurable `IntegrationStepSize` from `0.25` to `5.0 s` with `1.5 s` default, tightening to `<= 0.55 s` below `MaxTerrainAlt + 500 m` and clamping `(a_aero / v) * dt <= 0.35`.

- **Warm-started FNPEG shooting.** `SolveFnpeg` runs up to `4` safeguarded secant and bisection refinements over `sigma0` from `0` to `MaxBank` with linear energy bank decay toward `sigmaF = min(MaxBank * 0.42, 26 deg)` to reach target tolerance `max(350 m, BodyRadius * 0.00018)`, equal to `1.1 km` on RSS Earth or `350 m` on Kerbin, plus secondary AoA trim of `±12 deg` for Starship or `±6 deg` for other classes if bank saturates.
- **Embedded S-turn roll reversals.** Tracks up to `8` `ReversalEvent`s with rate-limited `RollRateRadSec`, 3-regime Mach azimuth deadbands, and cooldowns of `45 s` above `Mach 8`, `24` to `42 s` from `Mach 3.5` to `8`, and `12` to `22 s` below `Mach 3.5`.
- **Corridor walls and online calibration.** `AeroPolarSolver` characterizes hypersonic and supersonic `L/D`, best-L/D AoA, ballistic coefficient, Loh/Sanger crossrange, and Sutton-Graves thermal heating `qDot = 1.7415e-7 * sqrt(rho) * v^3` against class limits of `1,350` for Spaceplane, `1,820` for Starship, and `2,565 kW/m^2` for Capsule, applying phugoid damping and thermal/G loft guards above `0.78 * MaxG` or `0.80` normalized heat. During unpowered flight above `0.35 kPa` and `Mach 0.80`, `OnlineAeroEstimator` measures inertial non-gravitational acceleration `d(obt_velocity)/dt - grav` with EMA `alpha = 0.085` to calibrate live `(dragBias, liftBias)` within `[0.65, 1.45]`.

### Multi-orbit targeted deorbit planner

`DeorbitPlanner` calibrates up to `6` monotonic zero-lateral retrograde reference profiles, scans `1` to `24` future orbits at `48` samples per orbit across both **1-Node 3D coupled burns** and **2-Node Antinode Plane-Align plus Retrograde burns**, refines the top `10` candidates via two-stage RK4 shooting and full 3-DOF FNPEG S-turn verification, and constructs a `24`-point reachable landing footprint polygon plus a `256`-point preview trajectory. Go and Marginal classifications use body-scaled miss thresholds `max(4 km, R * 0.0022)` and `max(15 km, R * 0.0080)`.

## Overlays and legacy coexistence

- **Map View (`MapTrajectoryOverlay`).** Renders a single batched `2,048`-vertex dynamic `Mesh` at `2.8 px` width in `ScaledSpace` with cyan vacuum arcs, amber-to-red atmospheric entry scaled by `GLoad / 6G`, red impact `X`, emerald target `X`, amber S-turn reversal diamonds, cyan TAEM gate diamond, deorbit footprint polygon, and a 32-segment TAEM Heading Alignment Cylinder with runway bar and glideslope centerline.
- **Flight View (`FlightTrajectoryOverlay`).** Optional `GL.LINES` overlay (`DisplayInFlight`) rendering live 3D trajectory, terrain-normal impact and target crosshairs, a `60 m`-wide 3D runway box, ILS glideslope chevrons, and a 36-segment HAC ring within `65 km` of threshold under Deferred rendering, Scatterer, and TUFX.
- **Cached PQS terrain refinement.** Caches the last impact when latitude and longitude move less than `0.004 deg` for `0` PQS calls; otherwise runs binary search over `TerrainTail` plus `5`-step `PQS.GetSurfaceHeight` bisection in under `0.02 ms`.
- **Legacy `Trajectories.dll` silencer.** With `OverrideLegacyTrajectories = True` by default, `LegacyTrajectoriesSilencer` disables legacy `Trajectories` scenario updates, UI popups, and Map/Flight/NavBall renderers for `0.00 ms` CPU while leaving `TrajectoriesVesselSettings` intact for existing saves. Setting `OverrideLegacyTrajectories = False` makes VectorTrajectories yield automatically.

## Public API and persistence

VectorTrajectories ships no standalone window and is controlled through `TrajectoriesAPI` by VectorHUD or third-party mods. Public endpoints include `TryGetTelemetry`, `TryGetAtmoEntryUT`, `SetBankGuidanceConfig`, `SetEnergyGuidanceConfig`, `ResetOnlineAeroBias`, `SetTerminalOverlay`, `RequestDeorbitPlan`, `RequestDeorbitPlanSmart`, `ClearDeorbitPlan`, `PlotDeorbitPlanNode`, `TryGetEnergyTelemetry`, `TryGetCorridorSample`, `TryGetReversalEvent`, `TryGetDeorbitPlanSummary`, `TryGetDeorbitPlanNodes`, `TryGetBankTelemetry`, `GetDescentBand`/`SetDescentBand`, and target setters for KSC, impact, vessel, waypoint, and latitude/longitude.

Global settings save to `<AssemblyDir>/PluginData/vector_trajectories.cfg` under `VECTOR_TRAJECTORIES`, storing `DisplayTrajectories`, `DisplayInFlight`, `BodyFixedMode`, `DisplayComplete`, `UseCache`, `AutoUpdateAero`, `DefaultRetrograde`, `IntegrationStepSize`, `MaxPatchCount` from `1` to `4`, and `OverrideLegacyTrajectories`. Per-vessel 4-band descent angles and targets persist in `VectorTrajectoriesScenario` inside `persistent.sfs` with zero `PartModule` patches.

## Known limitations

- Requires a UI frontend such as [VectorHUD](https://github.com/rafonium/VectorHUD) or a third-party `TrajectoriesAPI` caller to adjust settings, targets, or deorbit plans in-game.
- Deorbit Planner requires a closed orbit with `e < 0.98` and period at least `60 s` around a body with atmosphere depth at least `100 m`.

## Installation

1. Download the latest release archive from [GitHub Releases](https://github.com/rafonium/VectorTrajectories/releases).
2. Extract `VectorTrajectories` into `GameData/`.
3. Pair with [VectorHUD](https://github.com/rafonium/VectorHUD) (`Alt+T`) for interactive Reentry, FNPEG Energy Corridor, and Deorbit Planner controls.

```text
GameData/
└── VectorTrajectories/
    ├── Plugins/
    │   └── VectorTrajectories.dll
    └── VectorTrajectories.version
```

## Building from source

Targets `.NET Framework 4.7.2` against KSP 1.12.5 core assemblies with zero external DLL dependencies.

From the `ksp-mod-dev` workspace root:

```powershell
.\ksp-dev.cmd build VectorTrajectories -Configuration Release
```

## License

Released under the [MIT License](LICENSE). Copyright 2026 rafonium.
