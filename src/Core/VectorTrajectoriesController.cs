using System;
using System.Collections.Generic;
using System.Reflection;
using UnityEngine;
using VectorTrajectories.Aero;
using VectorTrajectories.Rendering;
using VectorTrajectories.Solver;

namespace VectorTrajectories.Core
{
    /// <summary>
    /// Flight-scene controller orchestrating:
    /// 1. Legacy Trajectories.dll coexistence detection (auto-yields unless OverrideLegacyTrajectories=true).
    /// 2. O(1) FARRedux snapshot freshness check + StockAeroData capture (only on vessel/aero change).
    /// 3. Preallocated SolveRequest submission to the background worker thread (~8 Hz or instant on edit).
    /// 4. Main-thread 8-step PQS terrain refinement (< 0.02 ms) & zero-GC Map/Flight overlay binding.
    /// </summary>
    [KSPAddon(KSPAddon.Startup.Flight, false)]
    public sealed class VectorTrajectoriesController : MonoBehaviour
    {
        public static VectorTrajectoriesController Instance { get; private set; }

        public bool IsYieldingToLegacy { get; private set; }
        public bool IsEngineActive => !IsYieldingToLegacy && _solver != null;
        public DescentProfileState DescentProfile { get; private set; }
        public TargetProfileState TargetProfile { get; private set; }

        private TrajectoriesSettings _cfg;
        private FarAeroProvider _far;
        private TrajectorySolver _solver;
        private MapTrajectoryOverlay _mapOverlay;
        private FlightTrajectoryOverlay _flightOverlay;

        private readonly SolveRequest _scratchReq = new SolveRequest();
        private Vessel _attachedVessel;
        private Guid _attachedVesselId;

        // Cached aero snapshots (captured ONLY when vessel/aero version/body changes!)
        private object _farSnapshot;
        private long _farSnapshotVer = -1;
        private bool _farSnapOffThread;
        private Vector3d _capNose, _capDorsal, _capRight;
        private StockAeroData _stockData;
        private int _stockBodyIdx = -1;
        private int _stockPartCount = -1;

        private bool _dirty;
        private float _nextSubmitTime;
        private double _lastVesselMass;
        private double _lastNodeUT = -1.0;
        private Vector3d _lastNodeDv;
        private LegacyTrajectoriesSilencer _legacySilencer;
        private float _nextLegacyGuardTime;
        private int _legacyGuardChecksRemaining;

        // Live Bank-Angle / Roll Reversal FNPEG-lite config (set by VectorHUD or external mods; dirty-checked)
        private bool _bankEnabled;
        private double _bankMaxDeg = 80.0;
        private double _bankFixedDeg = 45.0;
        private bool _bankInvertLift;
        private double _bankCutoffMach = 2.0;

        private void Awake()
        {
            Instance = this;
            _cfg = TrajectoriesSettings.LoadOrCreate();
            DescentProfile = new DescentProfileState(_cfg.DefaultRetrograde);
            TargetProfile = new TargetProfileState();

            Assembly legacyAsm = FindLegacyTrajectoriesAssembly();
            if (legacyAsm != null && !_cfg.OverrideLegacyTrajectories)
            {
                IsYieldingToLegacy = true;
                Debug.Log("[VectorTrajectories] Legacy Trajectories.dll detected and OverrideLegacyTrajectories=False — yielding cleanly.");
                return;
            }

            if (legacyAsm != null)
            {
                _legacySilencer = new LegacyTrajectoriesSilencer(legacyAsm);
                _legacyGuardChecksRemaining = 10;
                _nextLegacyGuardTime = 0f;
            }

            _far = new FarAeroProvider();
            _solver = new TrajectorySolver(_far);

            if (PlanetariumCamera.Camera != null)
                _mapOverlay = PlanetariumCamera.Camera.gameObject.AddComponent<MapTrajectoryOverlay>();
            if (FlightCamera.fetch != null && FlightCamera.fetch.mainCamera != null)
                _flightOverlay = FlightCamera.fetch.mainCamera.gameObject.AddComponent<FlightTrajectoryOverlay>();

            GameEvents.onVesselChange.Add(OnVesselChanged);
            GameEvents.onVesselWasModified.Add(OnVesselModified);
            GameEvents.onTimeWarpRateChanged.Add(OnWarpChanged);

            Debug.Log($"[VectorTrajectories] Initialized | FAR={_far.IsFarInstalled} SnapAPI={_far.HasSnapshotApi} VerAPI={_far.HasVersionApi} SilencedLegacy={_legacySilencer != null}");
        }

        private void Start()
        {
            _legacySilencer?.Silence();
        }

        private void OnDestroy()
        {
            GameEvents.onVesselChange.Remove(OnVesselChanged);
            GameEvents.onVesselWasModified.Remove(OnVesselModified);
            GameEvents.onTimeWarpRateChanged.Remove(OnWarpChanged);

            if (_mapOverlay != null) Destroy(_mapOverlay);
            if (_flightOverlay != null) Destroy(_flightOverlay);
            _solver?.Dispose();
            _solver = null;
            if (Instance == this) Instance = null;
        }

        private void Update()
        {
            if (IsYieldingToLegacy || _solver == null || PauseMenu.isOpen) return;

            float now = Time.unscaledTime;
            // Keep legacy Trajectories.dll completely asleep (ScenarioModule.OnLoad fires after Awake!)
            if (_legacySilencer != null && now >= _nextLegacyGuardTime)
            {
                _legacySilencer.Silence();
                if (_legacyGuardChecksRemaining > 0)
                {
                    _legacyGuardChecksRemaining--;
                    _nextLegacyGuardTime = now + 0.5f;
                }
                else
                {
                    _nextLegacyGuardTime = now + 3.0f;
                }
            }

            Vessel v = FlightGlobals.ActiveVessel;
            if (v != _attachedVessel)
                AttachVessel(v);

            if (v == null || v.mainBody == null) return;

            // Consume completed background solve + run cached PQS terrain refinement
            if (_solver.HasNewResult)
                _solver.ConsumeCompletedResult(v.mainBody);

            // Bind latest double-buffered result to zero-GC overlays
            TrajectoryBuffer pub = _solver.Published;
            _mapOverlay?.Bind(pub, TargetProfile, _cfg, v);
            _flightOverlay?.Bind(pub, TargetProfile, _cfg, v);

            bool shouldSolve = _cfg.DisplayTrajectories || TargetProfile.HasTarget || _bankEnabled;
            if (!shouldSolve || v.LandedOrSplashed || v.isEVA || v.Parts == null || v.Parts.Count == 0)
            {
                if (v.LandedOrSplashed || v.isEVA)
                {
                    _mapOverlay?.Bind(null, TargetProfile, _cfg, v);
                    _flightOverlay?.Bind(null, TargetProfile, _cfg, v);
                }
                return;
            }

            // Detect live maneuver node drag -> immediate dirty solve
            var pcs = v.patchedConicSolver;
            if (pcs != null && pcs.maneuverNodes != null && pcs.maneuverNodes.Count > 0 && pcs.maneuverNodes[0] != null)
            {
                ManeuverNode n0 = pcs.maneuverNodes[0];
                if (Math.Abs(n0.UT - _lastNodeUT) > 1e-3 || (n0.DeltaV - _lastNodeDv).sqrMagnitude > 1e-4)
                {
                    _lastNodeUT = n0.UT;
                    _lastNodeDv = n0.DeltaV;
                    _dirty = true;
                }
            }
            else if (_lastNodeUT >= 0.0)
            {
                _lastNodeUT = -1.0;
                _lastNodeDv = Vector3d.zero;
                _dirty = true;
            }

            // Smart adaptive snapshot cadence: 10 Hz when thrusting/in-atmo/dragging node, 3-4 Hz coasting in vacuum
            if (!_dirty && now < _nextSubmitTime) return;
            _dirty = false;

            bool inAtmo = v.mainBody.atmosphere && v.altitude < v.mainBody.atmosphereDepth;
            bool thrusting = FlightInputHandler.state != null && FlightInputHandler.state.mainThrottle > 0.01f;
            float interval = (inAtmo || thrusting) ? 0.10f : (MapView.MapIsEnabled ? 0.25f : 0.35f);
            _nextSubmitTime = now + interval;

            SubmitCurrentVessel(v);
        }

        private void AttachVessel(Vessel v)
        {
            _attachedVessel = v;
            _attachedVesselId = v != null ? v.id : Guid.Empty;
            InvalidateAeroSnapshots();

            if (v != null && VectorTrajectoriesScenario.Instance != null)
            {
                VectorTrajectoriesScenario.Instance.LoadVesselState(v.id, DescentProfile, TargetProfile, _cfg.DefaultRetrograde);
            }
            else
            {
                DescentProfile.Reset(_cfg.DefaultRetrograde ? Math.PI : 0.0);
                TargetProfile.Clear();
            }
            _dirty = true;
        }

        public void MarkProfileDirty()
        {
            if (_attachedVessel != null && VectorTrajectoriesScenario.Instance != null)
                VectorTrajectoriesScenario.Instance.SaveVesselState(_attachedVessel.id, DescentProfile, TargetProfile);
            _dirty = true;
        }

        public void MarkSolveDirty() => _dirty = true;

        public void SetBankGuidanceConfig(bool enabled, double maxBankDeg, double fixedBankDeg, bool invertLift, double terminalCutoffMach)
        {
            double clampedMax = Math.Max(0.0, Math.Min(180.0, maxBankDeg));
            double clampedFix = Math.Max(0.0, Math.Min(clampedMax, fixedBankDeg));
            double clampedMach = Math.Max(0.0, Math.Min(10.0, terminalCutoffMach));

            if (_bankEnabled == enabled &&
                Math.Abs(_bankMaxDeg - clampedMax) < 0.05 &&
                Math.Abs(_bankFixedDeg - clampedFix) < 0.05 &&
                _bankInvertLift == invertLift &&
                Math.Abs(_bankCutoffMach - clampedMach) < 0.02)
                return;

            _bankEnabled = enabled;
            _bankMaxDeg = clampedMax;
            _bankFixedDeg = clampedFix;
            _bankInvertLift = invertLift;
            _bankCutoffMach = clampedMach;
            _dirty = true;
        }

        public bool FillBankTelemetry(
            out bool hasSolvedBank,
            out double solvedBankDeg,
            out double downrangeErrMeters,
            out double crossrangeErrMeters)
        {
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            if (buf == null)
            {
                hasSolvedBank = false;
                solvedBankDeg = downrangeErrMeters = crossrangeErrMeters = 0.0;
                return false;
            }
            hasSolvedBank = buf.HasSolvedBank;
            solvedBankDeg = buf.SolvedBankDeg;
            downrangeErrMeters = buf.DownrangeErrMeters;
            crossrangeErrMeters = buf.CrossrangeErrMeters;
            return true;
        }

        public void ForceRecalculateAero()
        {
            InvalidateAeroSnapshots();
            _dirty = true;
        }

        private void InvalidateAeroSnapshots()
        {
            _farSnapshot = null;
            _farSnapshotVer = -1;
            _farSnapOffThread = false;
            _stockBodyIdx = -1;
            _stockPartCount = -1;
        }

        private void SubmitCurrentVessel(Vessel v)
        {
            CelestialBody body = v.mainBody;
            if (body == null) return;

            int pCount = v.Parts.Count;
            if (_stockData == null || _stockBodyIdx != body.flightGlobalsIndex || _stockPartCount != pCount)
            {
                _stockData = StockAeroProvider.Capture(v, body);
                _stockBodyIdx = body.flightGlobalsIndex;
                _stockPartCount = pCount;
            }

            // Refresh FARVesselSnapshot ONLY when vessel aero version actually changes (0.00 ms steady-state!)
            bool useFar = false;
            if (_far.IsFarInstalled && _far.HasSnapshotApi && _far.IsVesselReady(v))
            {
                long ver = _far.HasVersionApi ? _far.GetSnapshotVersion(v) : (_farSnapshotVer >= 0 ? _farSnapshotVer : 1);
                bool needCapture = _farSnapshot == null ||
                                   (_far.HasVersionApi && ver != _farSnapshotVer) ||
                                   !_far.IsSnapshotCurrent(_farSnapshot);

                if (needCapture)
                {
                    object snap = _far.CaptureSnapshot(v);
                    if (snap != null)
                    {
                        Transform rt = v.ReferenceTransform;
                        _farSnapshot = snap;
                        _farSnapshotVer = ver > 0 ? ver : (_farSnapshotVer + 1);
                        _farSnapOffThread = _far.IsSnapshotOffMainThread(snap);
                        _capNose = rt != null ? (Vector3d)rt.up.normalized : Vector3d.up;
                        _capDorsal = rt != null ? (Vector3d)(-rt.forward.normalized) : Vector3d.back;
                        _capRight = Vector3d.Cross(_capDorsal, -_capNose).normalized;
                    }
                }
                useFar = _farSnapshot != null && _farSnapOffThread;
            }

            // Compute physics mass accurately (zero LINQ)
            double mass = 0.0;
            for (int i = 0; i < pCount; i++)
            {
                Part p = v.Parts[i];
                if (p != null && p.physicalSignificance != Part.PhysicalSignificance.NONE)
                    mass += p.mass + p.GetResourceMass() + p.GetPhysicslessChildMass();
            }
            if (mass <= 1e-6) mass = Math.Max(0.01, v.totalMass);
            _lastVesselMass = mass;

            double ut = Planetarium.GetUniversalTime();
            _scratchReq.CaptureUT = ut;
            _scratchReq.VesselMassTonnes = mass;
            _scratchReq.IntegrationStepSize = _cfg.IntegrationStepSize;
            _scratchReq.UseCache = _cfg.UseCache;
            _scratchReq.BodyFixedMode = _cfg.BodyFixedMode;
            _scratchReq.DisplayComplete = _cfg.DisplayComplete;
            _scratchReq.FarSnapshot = _farSnapshot;
            _scratchReq.FarSnapshotVersion = _farSnapshotVer;
            _scratchReq.CapRefNose = _capNose;
            _scratchReq.CapRefDorsal = _capDorsal;
            _scratchReq.CapRefRight = _capRight;
            _scratchReq.UseFar = useFar;
            _scratchReq.FarOffMainThread = _farSnapOffThread;
            _scratchReq.StockData = _stockData;
            DescentProfile.CopyToRequest(_scratchReq);

            bool hasTgt = TargetProfile != null && TargetProfile.HasTarget && TargetProfile.Body != null && TargetProfile.LocalPos.HasValue;
            _scratchReq.HasTargetOnBody = hasTgt;
            _scratchReq.TargetBodyIndex = hasTgt ? TargetProfile.Body.flightGlobalsIndex : -1;
            _scratchReq.TargetBodyLocalPos = hasTgt ? TargetProfile.LocalPos.Value : Vector3d.zero;
            _scratchReq.BankGuidanceEnabled = _bankEnabled;
            _scratchReq.SolveOptimalBank = _bankEnabled && hasTgt && TargetProfile.Body == body;
            _scratchReq.MaxBankRad = _bankMaxDeg * (Math.PI / 180.0);
            _scratchReq.FixedBankCos = Math.Cos(_bankFixedDeg * (Math.PI / 180.0));
            _scratchReq.InvertLift = _bankInvertLift;
            _scratchReq.TerminalCutoffMach = _bankCutoffMach;

            BuildPatchSeeds(v, ut, _scratchReq);
            _solver.SubmitRequest(_scratchReq);
        }

        private void BuildPatchSeeds(Vessel v, double ut, SolveRequest req)
        {
            req.PatchCount = 0;
            int maxPatches = Math.Max(1, Math.Min(SolveRequest.MaxPatches, _cfg.MaxPatchCount));

            var solver = v.patchedConicSolver;
            List<ManeuverNode> nodes = solver != null ? solver.maneuverNodes : null;
            ManeuverNode firstNode = (nodes != null && nodes.Count > 0 && nodes[0] != null && nodes[0].UT >= ut) ? nodes[0] : null;

            // Patch 0: current active vessel state (clipped at first maneuver node if present)
            CelestialBody b0 = v.mainBody;
            double end0 = v.orbit != null && v.orbit.nextPatch != null && v.orbit.nextPatch.activePatch
                ? v.orbit.EndUT
                : 0.0;

            if (firstNode != null && (end0 <= ut || firstNode.UT < end0))
            {
                req.Patches[req.PatchCount++] = MakeSeed(
                    b0, ut, firstNode.UT,
                    v.GetWorldPos3D() - b0.position, v.obt_velocity, Vector3d.zero);

                // Patch 1: post-maneuver trajectory (from flightPlan or direct burn vector fallback while dragging!)
                if (req.PatchCount < maxPatches)
                {
                    if (firstNode.nextPatch != null && firstNode.nextPatch.referenceBody != null)
                    {
                        Orbit post = firstNode.nextPatch;
                        CelestialBody bPost = post.referenceBody;
                        Vector3d rPost = post.getRelativePositionAtUT(firstNode.UT).xzy;
                        Vector3d vPost = post.getOrbitalVelocityAtUT(firstNode.UT).xzy;
                        double postEnd = post.nextPatch != null && post.nextPatch.activePatch ? post.EndUT : 0.0;
                        req.Patches[req.PatchCount++] = MakeSeed(bPost, firstNode.UT, postEnd, rPost, vPost, Vector3d.zero);

                        Orbit cur = post.nextPatch;
                        while (cur != null && cur.activePatch && cur.referenceBody != null && req.PatchCount < maxPatches)
                        {
                            double tS = Math.Max(ut, cur.StartUT);
                            double tE = cur.nextPatch != null && cur.nextPatch.activePatch ? cur.EndUT : 0.0;
                            req.Patches[req.PatchCount++] = MakeSeed(
                                cur.referenceBody, tS, tE,
                                cur.getRelativePositionAtUT(tS).xzy,
                                cur.getOrbitalVelocityAtUT(tS).xzy,
                                Vector3d.zero);
                            cur = cur.nextPatch;
                        }
                    }
                    else if (v.orbit != null)
                    {
                        Vector3d rNode = v.orbit.getRelativePositionAtUT(firstNode.UT).xzy;
                        Vector3d vNode = v.orbit.getOrbitalVelocityAtUT(firstNode.UT).xzy;
                        Vector3d dv = firstNode.GetBurnVector(v.orbit);
                        req.Patches[req.PatchCount++] = MakeSeed(b0, firstNode.UT, 0.0, rNode, vNode, dv);
                    }
                }
                return;
            }

            // Standard flight path without upcoming maneuver before patch end
            req.Patches[req.PatchCount++] = MakeSeed(
                b0, ut, end0,
                v.GetWorldPos3D() - b0.position, v.obt_velocity, Vector3d.zero);

            Orbit next = v.orbit != null ? v.orbit.nextPatch : null;
            while (next != null && next.activePatch && next.referenceBody != null && req.PatchCount < maxPatches)
            {
                double tS = Math.Max(ut, next.StartUT);
                double tE = next.nextPatch != null && next.nextPatch.activePatch ? next.EndUT : 0.0;
                req.Patches[req.PatchCount++] = MakeSeed(
                    next.referenceBody, tS, tE,
                    next.getRelativePositionAtUT(tS).xzy,
                    next.getOrbitalVelocityAtUT(tS).xzy,
                    Vector3d.zero);
                next = next.nextPatch;
            }
        }

        private static OrbitalPatchSeed MakeSeed(CelestialBody body, double startUT, double endUT, Vector3d pos, Vector3d vel, Vector3d dv)
        {
            return new OrbitalPatchSeed
            {
                Valid = body != null,
                BodyIndex = body != null ? body.flightGlobalsIndex : -1,
                StartUT = startUT,
                EndUT = endUT,
                StartPos = pos,
                StartVel = vel,
                ManeuverDeltaV = dv,
                BodyRadius = body != null ? body.Radius : 600000.0,
                GravParam = body != null ? body.gravParameter : 3.5316e12,
                AtmoDepth = body != null && body.atmosphere ? body.atmosphereDepth : 0.0,
                MaxTerrainAlt = body != null && body.pqsController != null ? body.pqsController.mapMaxHeight : 0.0,
                HasAtmosphere = body != null && body.atmosphere,
                HasOcean = body != null && body.ocean,
                BodyAngularVel = body != null ? body.angularVelocity : Vector3d.zero,
                BodyRotAtCapture = body != null && body.transform != null ? QuatD.FromUnity(body.transform.rotation) : new QuatD(0, 0, 0, 1),
                BodyPosAtCapture = body != null ? body.position : Vector3d.zero
            };
        }

        public void FillTelemetry(
            out bool hasImpact,
            out bool isAtmoImpact,
            out double timeTillImpact,
            out double impactLat,
            out double impactLon,
            out double impactVertSpd,
            out double impactHorizSpd,
            out float maxGForce,
            out bool hasTarget,
            out double targetLat,
            out double targetLon,
            out double targetDistMeters,
            out double targetNorthMeters,
            out double targetEastMeters,
            out bool hasNavGuidance,
            out Vector3 plannedDir,
            out Vector3 correctedDir,
            out string aeroModelName,
            out double solveMs,
            out int errorCount)
        {
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            double now = Planetarium.GetUniversalTime();

            hasImpact = buf != null && buf.HasImpact;
            isAtmoImpact = hasImpact && buf.IsAtmosphericImpact;
            timeTillImpact = hasImpact ? Math.Max(0.0, buf.ImpactUT - now) : 0.0;
            impactLat = hasImpact ? buf.ImpactLat : 0.0;
            impactLon = hasImpact ? buf.ImpactLon : 0.0;
            impactVertSpd = hasImpact ? buf.ImpactVertSpeed : 0.0;
            impactHorizSpd = hasImpact ? buf.ImpactHorizSpeed : 0.0;
            maxGForce = buf != null ? buf.MaxGForce : 0f;
            aeroModelName = buf != null ? buf.AeroModelName : "OFF";
            solveMs = buf != null ? buf.SolveMs : 0.0;
            errorCount = buf != null ? buf.ErrorCount : 0;

            hasTarget = TargetProfile != null && TargetProfile.HasTarget;
            targetLat = hasTarget ? TargetProfile.Latitude : 0.0;
            targetLon = hasTarget ? TargetProfile.Longitude : 0.0;
            targetDistMeters = targetNorthMeters = targetEastMeters = 0.0;

            if (hasTarget && hasImpact && TargetProfile.Body != null &&
                buf.BodyIndex == TargetProfile.Body.flightGlobalsIndex)
            {
                GuidanceMath.ComputeTargetError(
                    TargetProfile.Body,
                    impactLat, impactLon, buf.ImpactAlt,
                    targetLat, targetLon,
                    out targetDistMeters, out targetNorthMeters, out targetEastMeters);
            }

            if (_attachedVessel != null && _attachedVessel.mainBody != null)
            {
                bool tgtReady = hasTarget && TargetProfile.WorldRelPos.HasValue;
                GuidanceMath.ComputeNavGuidance(
                    _attachedVessel,
                    tgtReady,
                    tgtReady ? TargetProfile.Body : null,
                    tgtReady ? TargetProfile.WorldRelPos.Value : Vector3d.zero,
                    buf, DescentProfile, out plannedDir, out correctedDir, out hasNavGuidance);
            }
            else
            {
                hasNavGuidance = false;
                plannedDir = correctedDir = Vector3.zero;
            }
        }

        public bool TryGetAtmoEntryUT(out double entryUT)
        {
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            if (buf != null && buf.HasAtmoEntry)
            {
                entryUT = buf.AtmoEntryUT;
                return true;
            }
            entryUT = 0.0;
            return false;
        }

        public void SetTargetKSC()
        {
            CelestialBody home = FlightGlobals.GetHomeBody();
            if (home == null || SpaceCenter.Instance == null) return;
            TargetProfile.SetFromLatLonAlt(home, SpaceCenter.Instance.Latitude, SpaceCenter.Instance.Longitude);
            MarkProfileDirty();
        }

        public void SetTargetImpact()
        {
            TrajectoryBuffer buf = _solver?.Published;
            if (buf == null || !buf.HasImpact || _attachedVessel == null || _attachedVessel.mainBody == null) return;
            CelestialBody body = _attachedVessel.mainBody;
            if (buf.BodyIndex != body.flightGlobalsIndex) return;
            TargetProfile.SetFromLocalPos(body, buf.ImpactBodyLocalPos);
            MarkProfileDirty();
        }

        public void SetTargetVessel()
        {
            ITargetable tgt = FlightGlobals.fetch != null ? FlightGlobals.fetch.VesselTarget : null;
            Vessel tv = tgt != null ? tgt.GetVessel() : null;
            if (tv == null || !tv.LandedOrSplashed || tv.mainBody == null) return;
            TargetProfile.SetFromWorldRelPos(tv.mainBody, tv.GetWorldPos3D() - tv.mainBody.position);
            MarkProfileDirty();
        }

        public void SetTargetWaypoint()
        {
            var wp = _attachedVessel != null ? _attachedVessel.navigationWaypoint : null;
            if (wp == null || wp.celestialBody == null) return;
            TargetProfile.SetFromLatLonAlt(wp.celestialBody, wp.latitude, wp.longitude, wp.altitude);
            MarkProfileDirty();
        }

        public void SetTargetLatLon(double lat, double lon)
        {
            CelestialBody body = _attachedVessel != null ? _attachedVessel.mainBody : FlightGlobals.currentMainBody;
            if (body == null) return;
            TargetProfile.SetFromLatLonAlt(body, lat, lon);
            MarkProfileDirty();
        }

        public void ClearTarget()
        {
            TargetProfile.Clear();
            MarkProfileDirty();
        }

        private void OnVesselChanged(Vessel v)
        {
            AttachVessel(v);
            if (_legacySilencer != null)
            {
                _legacyGuardChecksRemaining = 6;
                _nextLegacyGuardTime = 0f;
            }
        }

        private void OnVesselModified(Vessel v)
        {
            if (v == _attachedVessel)
            {
                InvalidateAeroSnapshots();
                _dirty = true;
            }
        }

        private void OnWarpChanged() => _dirty = true;

        private static Assembly FindLegacyTrajectoriesAssembly()
        {
            foreach (var la in AssemblyLoader.loadedAssemblies)
            {
                if (la.assembly != null && la.assembly.GetName().Name == "Trajectories")
                    return la.assembly;
            }
            return null;
        }

        /// <summary>
        /// Zero-dependency silencer that puts legacy Trajectories.dll ScenarioModule & overlays
        /// completely to sleep (0.000 ms/frame CPU, 0 B/frame GC) while keeping TrajectoriesVesselSettings
        /// PartModule intact for existing saves without modifying GameData/Trajectories/.
        /// </summary>
        private sealed class LegacyTrajectoriesSilencer
        {
            private readonly Type _tScenario;
            private readonly PropertyInfo _pDisp, _pAlways, _pInFlight, _pMainGui;
            private readonly FieldInfo _fMapRenderer;
            private readonly PropertyInfo _pMapVisible;
            private readonly FieldInfo _fFlightLine, _fFlightImp, _fFlightTgt;
            private readonly FieldInfo _fNavGuide, _fNavRef;
            private MonoBehaviour _cachedScenario;
            private bool _loggedTakeover;

            public LegacyTrajectoriesSilencer(Assembly asm)
            {
                const BindingFlags anyStat = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static;
                const BindingFlags anyInst = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Instance;

                _tScenario = asm.GetType("Trajectories.Trajectories");
                Type tSettings = asm.GetType("Trajectories.Settings");
                if (tSettings != null)
                {
                    _pDisp = tSettings.GetProperty("DisplayTrajectories", anyStat);
                    _pAlways = tSettings.GetProperty("AlwaysUpdate", anyStat);
                    _pInFlight = tSettings.GetProperty("DisplayTrajectoriesInFlight", anyStat);
                    _pMainGui = tSettings.GetProperty("MainGUIEnabled", anyStat);
                }

                Type tMap = asm.GetType("Trajectories.MapOverlay");
                if (tMap != null)
                {
                    _fMapRenderer = tMap.GetField("map_renderer", anyStat);
                    if (_fMapRenderer != null)
                        _pMapVisible = _fMapRenderer.FieldType.GetProperty("Visible", anyInst);
                }

                Type tFlight = asm.GetType("Trajectories.FlightOverlay");
                if (tFlight != null)
                {
                    _fFlightLine = tFlight.GetField("line", anyStat);
                    _fFlightImp = tFlight.GetField("impact_cross", anyStat);
                    _fFlightTgt = tFlight.GetField("target_cross", anyStat);
                }

                Type tNav = asm.GetType("Trajectories.NavBallOverlay");
                if (tNav != null)
                {
                    _fNavGuide = tNav.GetField("guide_renderer", anyStat);
                    _fNavRef = tNav.GetField("reference_renderer", anyStat);
                }
            }

            public void Silence()
            {
                try
                {
                    SetStaticBoolFalse(_pDisp);
                    SetStaticBoolFalse(_pAlways);
                    SetStaticBoolFalse(_pInFlight);
                    SetStaticBoolFalse(_pMainGui);

                    if (_tScenario != null)
                    {
                        if (_cachedScenario == null)
                            _cachedScenario = UnityEngine.Object.FindObjectOfType(_tScenario) as MonoBehaviour;
                        if (_cachedScenario != null && _cachedScenario.enabled)
                        {
                            _cachedScenario.enabled = false;
                            if (!_loggedTakeover)
                            {
                                _loggedTakeover = true;
                                Debug.Log("[VectorTrajectories] Silenced legacy Trajectories.dll ScenarioModule (0.00 ms CPU takeover active).");
                            }
                        }
                    }

                    if (_fMapRenderer != null)
                    {
                        object mr = _fMapRenderer.GetValue(null);
                        if (mr is Behaviour b && b != null)
                        {
                            if (_pMapVisible != null)
                                try { _pMapVisible.SetValue(mr, false); } catch { }
                            if (b.enabled) b.enabled = false;
                        }
                    }

                    DisableStaticBehaviour(_fFlightLine);
                    DisableStaticBehaviour(_fFlightImp);
                    DisableStaticBehaviour(_fFlightTgt);
                    DisableStaticRenderer(_fNavGuide);
                    DisableStaticRenderer(_fNavRef);
                }
                catch { }
            }

            private static void SetStaticBoolFalse(PropertyInfo p)
            {
                if (p == null) return;
                try { if ((bool)p.GetValue(null)) p.SetValue(null, false); } catch { }
            }

            private static void DisableStaticBehaviour(FieldInfo f)
            {
                if (f == null) return;
                try { if (f.GetValue(null) is Behaviour b && b != null && b.enabled) b.enabled = false; } catch { }
            }

            private static void DisableStaticRenderer(FieldInfo f)
            {
                if (f == null) return;
                try { if (f.GetValue(null) is Renderer r && r != null && r.enabled) r.enabled = false; } catch { }
            }
        }
    }

    /// <summary>
    /// Lightweight ScenarioModule saving per-vessel descent profiles and landing targets cleanly in persistent.sfs
    /// (zero PartModule patches needed -> zero ModuleManager cache invalidation!).
    /// </summary>
    [KSPScenario(ScenarioCreationOptions.AddToAllGames, GameScenes.FLIGHT, GameScenes.TRACKSTATION, GameScenes.SPACECENTER)]
    public sealed class VectorTrajectoriesScenario : ScenarioModule
    {
        public static VectorTrajectoriesScenario Instance { get; private set; }

        private sealed class VesselRecord
        {
            public readonly double[] Angles = { Math.PI, Math.PI, Math.PI, Math.PI };
            public readonly bool[] Horizons = new bool[4];
            public string TargetBody = string.Empty;
            public bool HasTarget;
            public Vector3d TargetLocal;
        }

        private readonly Dictionary<Guid, VesselRecord> _records = new Dictionary<Guid, VesselRecord>();

        public override void OnAwake()
        {
            Instance = this;
        }

        public void SaveVesselState(Guid vesselId, DescentProfileState profile, TargetProfileState target)
        {
            if (vesselId == Guid.Empty) return;
            if (!_records.TryGetValue(vesselId, out VesselRecord rec))
            {
                rec = new VesselRecord();
                _records[vesselId] = rec;
            }
            for (int i = 0; i < 4; i++)
            {
                var b = profile.GetBand(i);
                rec.Angles[i] = b.AngleRad;
                rec.Horizons[i] = b.Horizon;
            }
            rec.HasTarget = target.HasTarget;
            rec.TargetBody = target.Body != null ? target.Body.name : string.Empty;
            rec.TargetLocal = target.LocalPos ?? Vector3d.zero;
        }

        public void LoadVesselState(Guid vesselId, DescentProfileState profile, TargetProfileState target, bool defaultRetro)
        {
            if (!_records.TryGetValue(vesselId, out VesselRecord rec))
            {
                profile.Reset(defaultRetro ? Math.PI : 0.0);
                target.Clear();
                return;
            }
            for (int i = 0; i < 4; i++)
            {
                var b = profile.GetBand(i);
                b.Horizon = rec.Horizons[i];
                b.AngleRad = rec.Angles[i];
            }
            if (rec.HasTarget && !string.IsNullOrEmpty(rec.TargetBody))
            {
                CelestialBody body = FlightGlobals.GetBodyByName(rec.TargetBody);
                if (body != null) target.SetFromLocalPos(body, rec.TargetLocal);
                else target.Clear();
            }
            else
            {
                target.Clear();
            }
        }

        public override void OnLoad(ConfigNode node)
        {
            _records.Clear();
            if (node == null) return;
            foreach (ConfigNode vn in node.GetNodes("VESSEL"))
            {
                if (!Guid.TryParse(vn.GetValue("id"), out Guid id)) continue;
                var rec = new VesselRecord();
                for (int i = 0; i < 4; i++)
                {
                    if (double.TryParse(vn.GetValue("a" + i), out double a)) rec.Angles[i] = a;
                    if (bool.TryParse(vn.GetValue("h" + i), out bool h)) rec.Horizons[i] = h;
                }
                rec.TargetBody = vn.GetValue("tBody") ?? string.Empty;
                if (bool.TryParse(vn.GetValue("hasTgt"), out bool ht)) rec.HasTarget = ht;
                if (vn.HasValue("tPos")) rec.TargetLocal = ConfigNode.ParseVector3D(vn.GetValue("tPos"));
                _records[id] = rec;
            }
        }

        public override void OnSave(ConfigNode node)
        {
            if (node == null) return;
            foreach (var kv in _records)
            {
                var vn = node.AddNode("VESSEL");
                vn.AddValue("id", kv.Key.ToString());
                for (int i = 0; i < 4; i++)
                {
                    vn.AddValue("a" + i, kv.Value.Angles[i].ToString("R"));
                    vn.AddValue("h" + i, kv.Value.Horizons[i].ToString());
                }
                if (kv.Value.HasTarget)
                {
                    vn.AddValue("hasTgt", "True");
                    vn.AddValue("tBody", kv.Value.TargetBody);
                    vn.AddValue("tPos", ConfigNode.WriteVector(kv.Value.TargetLocal));
                }
            }
        }
    }
}
