# VectorTrajectories

Ultra-lightweight, zero-GC, background-threaded atmospheric & vacuum trajectory predictor for **Kerbal Space Program 1.12.5** — engineered from scratch for maximum frame rate alongside **FAR Redux** (`KSPBurst`) and native **VectorHUD** integration.

## Why VectorTrajectories?

Classic KSP trajectory predictors evaluate atmospheric drag on the Unity main thread (stealing 2–4 ms/frame), allocate boxed `MethodInfo.Invoke` arrays per force evaluation, poll reference drag every frame, and rebuild Map View ribbon meshes from scratch every frame.

**VectorTrajectories** eliminates every one of those bottlenecks:

- **Off-Main-Thread Adaptive RK4 Solver:** All orbital propagation, atmospheric integration, and aerodynamic force evaluation runs on a dedicated background worker thread (`~0.02 ms/frame` main-thread overhead).
- **Direct `FARRedux` Snapshot + `KSPBurst` Integration:** Captures an immutable `FARVesselSnapshot` via `FARAPI.CaptureVesselSnapshot` only when `FARAPI.VesselAeroSnapshotVersion` changes, then evaluates lock-free Burst-compiled aero forces on the worker thread via compiled delegates (zero boxing, zero per-frame reference-drag polling, zero `airVelocity` axis-zero drag bugs).
- **Background Force Cache + Exact Mode:** Builds a lazy `24 × 19 × 20` normalized force table on the worker thread (`< 0.2 ms` re-solves during maneuver node dragging) with a toggleable **Exact** mode that evaluates true latitude/longitude/UT atmospheric density directly at every RK4 substep.
- **Stock Aerodynamics Fallback:** Snapshots vessel drag-cube coefficients and body atmosphere tables for off-thread solving even when FAR is not installed.
- **Thread-Safe PQS Terrain Refinement:** Performs only an 8-step `PQS.GetSurfaceHeight` bisection on the main thread when swapping a completed atmospheric or vacuum impact buffer (`< 0.02 ms`).
- **Zero-GC Map View & Flight View Overlays:** Preallocated dynamic `Mesh` ribbons in `ScaledSpace` (vacuum cyan, atmospheric amber-to-red by G-load) + crisp surface Impact/Target crosshairs + optional live Flight View `GL` trajectory overlay.
- **Native `VectorHUD` UI:** Controlled natively from `VectorHUD`'s `ReentryPopup`, Vector NavBall planned/corrected entry markers, customizable Altimetry telemetry slots, and Command Palette shortcuts.

## Compatibility

- **KSP:** 1.12.5 (`.NET Framework 4.7.2`, Unity 2019.4.18f1)
- **Aerodynamics:** `FARRedux` (optimal, lock-free Burst snapshots), vanilla `FerramAerospaceResearch` v0.17+, and Stock KSP aerodynamics.
- **Coexistence:** Automatically yields if legacy `Trajectories.dll` is installed to prevent duplicate map lines. Remove `GameData/Trajectories/` to run exclusively on `VectorTrajectories`.

## License

MIT — see [LICENSE](LICENSE).
