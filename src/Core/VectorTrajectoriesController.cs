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
        private float _sharedWidthScale = 1.0f;

        private readonly SolveRequest _scratchReq = new SolveRequest();
        private readonly DeorbitPlanRequest _scratchPlanReq = new DeorbitPlanRequest();
        private readonly ManeuverNode[] _futureNodes = new ManeuverNode[SolveRequest.MaxPatches];
        private readonly OnlineAeroEstimator _aeroEstimator = new OnlineAeroEstimator();
        private TerminalOverlayData _termOverlay;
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
        private int _stockFlapSig;
        private int _stockDeploySig;
        private int _stockAeroSig;

        private bool _dirty;
        private float _nextSubmitTime;
        private double _lastVesselMass;
        private int _lastNodeCount;
        private double _lastNodeSig;
        private LegacyTrajectoriesSilencer _legacySilencer;
        private float _nextLegacyGuardTime;
        private int _legacyGuardChecksRemaining;
        private int _planReqCounter;

        // Live Bank-Angle / NASA FNPEG Energy Management config (set by VectorHUD or external mods; dirty-checked)
        private bool _bankEnabled;
        private double _bankMaxDeg = 80.0;
        private double _bankFixedDeg = 45.0;
        private bool _bankInvertLift;
        private double _bankCutoffMach = 2.0;

        private EnergyGuidanceConfig _energyCfg = new EnergyGuidanceConfig
        {
            Enabled = false,
            UseAutoAoASchedule = true,
            VehicleClass = EntryVehicleClass.Spaceplane,
            MaxAoADeg = 40.0,
            MaxBankRad = 80.0 * (Math.PI / 180.0),
            FixedBankCos = Math.Cos(45.0 * (Math.PI / 180.0)),
            CorridorDeg = 8.0,
            RollRateRadSec = 8.0 * (Math.PI / 180.0),
            MaxGForceLimit = 4.5,
            TaemDistanceMeters = 35000.0,
            TaemCutoffMach = 2.0,
            InvertLift = false,
            EnableOnlineAeroBias = true,
            EnableAoAModulation = true,
            ShowFootprint = true,
            InitialBankSign = 1
        };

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
                _legacyGuardChecksRemaining = 30;
                _nextLegacyGuardTime = 0f;
            }

            _far = new FarAeroProvider();
            _solver = new TrajectorySolver(_far);

            if (PlanetariumCamera.Camera != null)
            {
                _mapOverlay = PlanetariumCamera.Camera.gameObject.AddComponent<MapTrajectoryOverlay>();
                _mapOverlay.SetSharedWidthScale(_sharedWidthScale);
            }
            if (FlightCamera.fetch != null && FlightCamera.fetch.mainCamera != null)
                _flightOverlay = FlightCamera.fetch.mainCamera.gameObject.AddComponent<FlightTrajectoryOverlay>();

            GameEvents.onVesselChange.Add(OnVesselChanged);
            GameEvents.onVesselWasModified.Add(OnVesselModified);
            GameEvents.onTimeWarpRateChanged.Add(OnWarpChanged);
            GameEvents.onFlightReady.Add(OnFlightReady);

            Debug.Log($"[VectorTrajectories] Initialized | FAR={_far.IsFarInstalled} SnapAPI={_far.HasSnapshotApi} VerAPI={_far.HasVersionApi} SilencedLegacy={_legacySilencer != null}");
        }

        private void Start()
        {
            _legacySilencer?.Silence();
        }

        private void OnFlightReady()
        {
            _legacySilencer?.Silence();
        }

        private void OnDestroy()
        {
            GameEvents.onVesselChange.Remove(OnVesselChanged);
            GameEvents.onVesselWasModified.Remove(OnVesselModified);
            GameEvents.onTimeWarpRateChanged.Remove(OnWarpChanged);
            GameEvents.onFlightReady.Remove(OnFlightReady);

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
            // Keep legacy Trajectories.dll completely asleep (ScenarioModule.OnLoad fires after Awake
            // and spawns MainGUI.popup_dialog active by default until MainGUI.DeSpawn/Hide runs!)
            if (_legacySilencer != null && now >= _nextLegacyGuardTime)
            {
                _legacySilencer.Silence();
                if (_legacyGuardChecksRemaining > 0)
                {
                    _legacyGuardChecksRemaining--;
                    _nextLegacyGuardTime = now + 0.10f;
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

            // Bind latest double-buffered result + optional Deorbit Plan footprint & TAEM/HAC overlay to zero-GC overlays
            TrajectoryBuffer pub = _solver.Published;
            DeorbitPlanResult pubPlan = _solver.PublishedPlan;
            _mapOverlay?.Bind(pub, TargetProfile, _cfg, v, pubPlan, _energyCfg.ShowFootprint, in _termOverlay);
            _flightOverlay?.Bind(pub, TargetProfile, _cfg, v, in _termOverlay);

            // Capture lightweight inertial aero acceleration sample for online (kD, kL) bias calibration
            _aeroEstimator.CaptureSample(v, _energyCfg.EnableOnlineAeroBias);

            bool shouldSolve = _cfg.DisplayTrajectories || TargetProfile.HasTarget || _bankEnabled || _energyCfg.Enabled;
            if (!shouldSolve || v.LandedOrSplashed || v.isEVA || v.Parts == null || v.Parts.Count == 0)
            {
                if (v.LandedOrSplashed || v.isEVA)
                {
                    _mapOverlay?.Bind(null, TargetProfile, _cfg, v);
                    _flightOverlay?.Bind(null, TargetProfile, _cfg, v);
                }
                return;
            }

            // Detect live maneuver node drag across all upcoming nodes (1N or 2N!) -> immediate dirty solve
            var pcs = v.patchedConicSolver;
            List<ManeuverNode> mNodes = pcs != null ? pcs.maneuverNodes : null;
            int nCnt = mNodes != null ? mNodes.Count : 0;
            if (nCnt > 0)
            {
                double sig = 0.0;
                int checkMax = Math.Min(nCnt, SolveRequest.MaxPatches);
                for (int i = 0; i < checkMax; i++)
                {
                    ManeuverNode mn = mNodes[i];
                    if (mn == null) continue;
                    double w = 1.0 + i * 0.37;
                    sig += (mn.UT * 1e-3 + mn.DeltaV.x * 1.13 + mn.DeltaV.y * 1.71 + mn.DeltaV.z * 2.29) * w;
                }
                if (nCnt != _lastNodeCount || Math.Abs(sig - _lastNodeSig) > 1e-4)
                {
                    _lastNodeCount = nCnt;
                    _lastNodeSig = sig;
                    _dirty = true;
                }
            }
            else if (_lastNodeCount > 0)
            {
                _lastNodeCount = 0;
                _lastNodeSig = 0.0;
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
            _aeroEstimator.RequestReset();
            _solver?.ClearDeorbitPlan();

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

            _energyCfg.Enabled = enabled;
            _energyCfg.MaxBankRad = clampedMax * (Math.PI / 180.0);
            _energyCfg.FixedBankCos = Math.Cos(clampedFix * (Math.PI / 180.0));
            _energyCfg.InvertLift = invertLift;
            _energyCfg.TaemCutoffMach = clampedMach;
            _dirty = true;
        }

        public void SetEnergyGuidanceConfig(
            bool enabled,
            bool useAutoAoASchedule,
            int vehicleClass,
            double maxAoADeg,
            double maxBankDeg,
            double fixedBankDeg,
            double corridorDeg,
            double rollRateDegSec,
            double maxGLimit,
            double taemDistMeters,
            double taemCutoffMach,
            bool invertLift,
            bool enableOnlineBias,
            bool enableAoAMod,
            bool showFootprint,
            int initialBankSign)
        {
            EntryVehicleClass cls = (EntryVehicleClass)Math.Max(0, Math.Min(2, vehicleClass));
            double cAoA = Math.Max(4.0, Math.Min(85.0, maxAoADeg));
            double cMaxB = Math.Max(10.0, Math.Min(175.0, maxBankDeg));
            double cFixB = Math.Max(0.0, Math.Min(cMaxB, fixedBankDeg));
            double cCorr = Math.Max(1.0, Math.Min(25.0, corridorDeg));
            double cRate = Math.Max(2.0, Math.Min(35.0, rollRateDegSec));
            double cMaxG = Math.Max(1.8, Math.Min(15.0, maxGLimit));
            double cTaemD = Math.Max(0.0, Math.Min(250000.0, taemDistMeters));
            double cTaemM = Math.Max(0.0, Math.Min(8.0, taemCutoffMach));
            int cSign = initialBankSign < 0 ? -1 : (initialBankSign > 0 ? 1 : 0);

            double maxBRad = cMaxB * (Math.PI / 180.0);
            double fixBCos = Math.Cos(cFixB * (Math.PI / 180.0));
            double rateRad = cRate * (Math.PI / 180.0);

            bool changed =
                _energyCfg.Enabled != enabled ||
                _energyCfg.UseAutoAoASchedule != useAutoAoASchedule ||
                _energyCfg.VehicleClass != cls ||
                Math.Abs(_energyCfg.MaxAoADeg - cAoA) > 0.05 ||
                Math.Abs(_energyCfg.MaxBankRad - maxBRad) > 1e-3 ||
                Math.Abs(_energyCfg.FixedBankCos - fixBCos) > 1e-3 ||
                Math.Abs(_energyCfg.CorridorDeg - cCorr) > 0.05 ||
                Math.Abs(_energyCfg.RollRateRadSec - rateRad) > 1e-3 ||
                Math.Abs(_energyCfg.MaxGForceLimit - cMaxG) > 0.05 ||
                Math.Abs(_energyCfg.TaemDistanceMeters - cTaemD) > 10.0 ||
                Math.Abs(_energyCfg.TaemCutoffMach - cTaemM) > 0.02 ||
                _energyCfg.InvertLift != invertLift ||
                _energyCfg.EnableOnlineAeroBias != enableOnlineBias ||
                _energyCfg.EnableAoAModulation != enableAoAMod ||
                _energyCfg.ShowFootprint != showFootprint ||
                _energyCfg.InitialBankSign != cSign;

            if (!changed) return;

            _bankEnabled = enabled;
            _bankMaxDeg = cMaxB;
            _bankFixedDeg = cFixB;
            _bankInvertLift = invertLift;
            _bankCutoffMach = cTaemM;

            _energyCfg.Enabled = enabled;
            _energyCfg.UseAutoAoASchedule = useAutoAoASchedule;
            _energyCfg.VehicleClass = cls;
            _energyCfg.MaxAoADeg = cAoA;
            _energyCfg.MaxBankRad = maxBRad;
            _energyCfg.FixedBankCos = fixBCos;
            _energyCfg.CorridorDeg = cCorr;
            _energyCfg.RollRateRadSec = rateRad;
            _energyCfg.MaxGForceLimit = cMaxG;
            _energyCfg.TaemDistanceMeters = cTaemD;
            _energyCfg.TaemCutoffMach = cTaemM;
            _energyCfg.InvertLift = invertLift;
            _energyCfg.EnableOnlineAeroBias = enableOnlineBias;
            _energyCfg.EnableAoAModulation = enableAoAMod;
            _energyCfg.ShowFootprint = showFootprint;
            _energyCfg.InitialBankSign = cSign;
            _dirty = true;
        }

        public void ResetOnlineAeroBias()
        {
            _aeroEstimator.RequestReset();
            _dirty = true;
        }

        public void SetTerminalOverlay(
            bool active, int bodyIndex,
            double rwyStartLat, double rwyStartLon, double rwyStartAlt,
            double rwyEndLat, double rwyEndLon, double rwyEndAlt,
            double hacCenterLat, double hacCenterLon, double hacRadiusMeters,
            double fafLat, double fafLon, double fafAlt,
            double wp1Lat, double wp1Lon, double wp1Alt,
            double glideslopeDeg, bool activeEndB)
        {
            bool changed =
                _termOverlay.Active != active ||
                _termOverlay.BodyIndex != bodyIndex ||
                _termOverlay.ActiveEndB != activeEndB ||
                Math.Abs(_termOverlay.HacRadiusMeters - hacRadiusMeters) > 5.0 ||
                Math.Abs(_termOverlay.HacCenterLat - hacCenterLat) > 1e-4 ||
                Math.Abs(_termOverlay.HacCenterLon - hacCenterLon) > 1e-4 ||
                Math.Abs(_termOverlay.RwyStartLat - rwyStartLat) > 1e-5 ||
                Math.Abs(_termOverlay.RwyStartLon - rwyStartLon) > 1e-5 ||
                Math.Abs(_termOverlay.GlideslopeDeg - glideslopeDeg) > 0.05;

            if (!changed) return;

            _termOverlay.Active = active;
            _termOverlay.BodyIndex = bodyIndex;
            _termOverlay.Revision++;
            _termOverlay.RwyStartLat = rwyStartLat;
            _termOverlay.RwyStartLon = rwyStartLon;
            _termOverlay.RwyStartAlt = rwyStartAlt;
            _termOverlay.RwyEndLat = rwyEndLat;
            _termOverlay.RwyEndLon = rwyEndLon;
            _termOverlay.RwyEndAlt = rwyEndAlt;
            _termOverlay.HacCenterLat = hacCenterLat;
            _termOverlay.HacCenterLon = hacCenterLon;
            _termOverlay.HacRadiusMeters = hacRadiusMeters;
            _termOverlay.FafLat = fafLat;
            _termOverlay.FafLon = fafLon;
            _termOverlay.FafAlt = fafAlt;
            _termOverlay.Wp1Lat = wp1Lat;
            _termOverlay.Wp1Lon = wp1Lon;
            _termOverlay.Wp1Alt = wp1Alt;
            _termOverlay.GlideslopeDeg = glideslopeDeg;
            _termOverlay.ActiveEndB = activeEndB;
        }

        public bool RequestDeorbitPlan(double budgetDv, int dvMode, int maxOrbits, int forcedOrbitIndex, double activeStageIspVac, double availableDv)
            => RequestDeorbitPlanSmart(budgetDv, dvMode, 0, maxOrbits, forcedOrbitIndex, 2, activeStageIspVac, availableDv);

        public bool RequestDeorbitPlanSmart(
            double budgetDv,
            int dvMode,
            int searchMode,
            int maxOrbits,
            int forcedOrbitIndex,
            int maxNodes,
            double activeStageIspVac,
            double availableDv)
        {
            Vessel v = _attachedVessel ?? FlightGlobals.ActiveVessel;
            if (v == null || v.mainBody == null || v.orbit == null || _solver == null || v.LandedOrSplashed)
                return false;
            if (TargetProfile == null || !TargetProfile.HasTarget || TargetProfile.Body != v.mainBody || !TargetProfile.LocalPos.HasValue)
                return false;

            EnsureAeroSnapshotsFresh(v);
            double mass = ComputePhysicsMass(v);
            double ut = Planetarium.GetUniversalTime();
            CelestialBody body = v.mainBody;

            _scratchPlanReq.Valid = true;
            _scratchPlanReq.RequestId = ++_planReqCounter;
            _scratchPlanReq.OrbitPatch = MakeSeed(body, ut, 0.0, v.GetWorldPos3D() - body.position, v.obt_velocity, Vector3d.zero);
            _scratchPlanReq.CaptureUT = ut;
            _scratchPlanReq.VesselMassTonnes = mass;
            _scratchPlanReq.ActiveStageIspVac = activeStageIspVac > 50.0 ? activeStageIspVac : 315.0;
            _scratchPlanReq.AvailableDv = availableDv;
            _scratchPlanReq.BudgetDv = Math.Max(5.0, budgetDv);
            _scratchPlanReq.DvMode = dvMode == 1 ? DeorbitDvMode.ExactBudget : DeorbitDvMode.CorridorOptimal;
            _scratchPlanReq.SearchMode = searchMode == 1 ? DeorbitSearchMode.Earliest : DeorbitSearchMode.Cheapest;
            _scratchPlanReq.MaxOrbitsToScan = Math.Max(1, Math.Min(64, maxOrbits));
            _scratchPlanReq.ForcedOrbitIndex = forcedOrbitIndex;
            _scratchPlanReq.MaxNodes = Math.Max(1, Math.Min(2, maxNodes));
            _scratchPlanReq.Energy = _energyCfg;
            _scratchPlanReq.Energy.Enabled = true;
            PopulateSkyGateConfig(body, ref _scratchPlanReq.Energy);
            _scratchPlanReq.Entry = DescentProfile.Entry.Snapshot();
            _scratchPlanReq.High = DescentProfile.High.Snapshot();
            _scratchPlanReq.Low = DescentProfile.Low.Snapshot();
            _scratchPlanReq.Final = DescentProfile.Final.Snapshot();
            _scratchPlanReq.TargetBodyLocalPos = TargetProfile.LocalPos.Value;
            _scratchPlanReq.TargetLatDeg = TargetProfile.Latitude;
            _scratchPlanReq.TargetLonDeg = TargetProfile.Longitude;
            _scratchPlanReq.FarSnapshot = _farSnapshot;
            _scratchPlanReq.FarSnapshotVersion = _farSnapshotVer;
            _scratchPlanReq.CapRefNose = _capNose;
            _scratchPlanReq.CapRefDorsal = _capDorsal;
            _scratchPlanReq.CapRefRight = _capRight;
            _scratchPlanReq.UseFar = _farSnapshot != null && _farSnapOffThread;
            _scratchPlanReq.FarOffMainThread = _farSnapOffThread;
            _scratchPlanReq.StockData = _stockData;
            _scratchPlanReq.StockAeroSignature = _stockAeroSig;

            _solver.SubmitDeorbitPlanRequest(_scratchPlanReq);
            return true;
        }

        public void ClearDeorbitPlan()
        {
            _solver?.ClearDeorbitPlan();
            _dirty = true;
        }

        public bool PlotDeorbitPlanNode(bool clearExistingNodes)
        {
            Vessel v = _attachedVessel ?? FlightGlobals.ActiveVessel;
            DeorbitPlanResult plan = _solver != null ? _solver.PublishedPlan : null;
            double nowUT = Planetarium.GetUniversalTime();
            if (v == null || v.patchedConicSolver == null || plan == null || !plan.Valid || plan.Node1UT <= nowUT + 1.0)
                return false;
            if (plan.Status == DeorbitPlanStatus.Error || plan.Status == DeorbitPlanStatus.InsufficientDv)
                return false;

            var pcs = v.patchedConicSolver;
            if (clearExistingNodes && pcs.maneuverNodes != null)
            {
                while (pcs.maneuverNodes.Count > 0)
                    pcs.maneuverNodes[pcs.maneuverNodes.Count - 1].RemoveSelf();
            }

            ManeuverNode node1 = pcs.AddManeuverNode(plan.Node1UT);
            if (node1 == null) return false;
            node1.DeltaV = plan.Node1DeltaVNode;
            node1.OnGizmoUpdated(plan.Node1DeltaVNode, plan.Node1UT);
            pcs.UpdateFlightPlan();

            if (plan.NodeCount >= 2 && plan.Node2UT > plan.Node1UT + 10.0 && plan.Node2Dv > 0.1)
            {
                ManeuverNode node2 = pcs.AddManeuverNode(plan.Node2UT);
                if (node2 != null)
                {
                    node2.DeltaV = plan.Node2DeltaVNode;
                    node2.OnGizmoUpdated(plan.Node2DeltaVNode, plan.Node2UT);
                    pcs.UpdateFlightPlan();
                }
            }

            // Automatically ensure trajectory display & FNPEG mode are active so pilot sees live plotted S-turn!
            if (_cfg != null && !_cfg.DisplayTrajectories)
            {
                _cfg.DisplayTrajectories = true;
                _cfg.Save();
            }
            _dirty = true;
            return true;
        }

        public bool FillDeorbitPlanNodes(
            out int nodeCount,
            out double node1UT,
            out Vector3d node1Dv,
            out double node2UT,
            out Vector3d node2Dv,
            out double retroDv,
            out double normalDv)
        {
            DeorbitPlanResult p = _solver != null ? _solver.PublishedPlan : null;
            if (p == null || !p.Valid)
            {
                nodeCount = 0;
                node1UT = node2UT = retroDv = normalDv = 0.0;
                node1Dv = node2Dv = Vector3d.zero;
                return false;
            }
            nodeCount = Math.Max(1, p.NodeCount);
            node1UT = p.Node1UT;
            node1Dv = p.Node1DeltaVNode;
            node2UT = p.Node2UT;
            node2Dv = p.Node2DeltaVNode;
            retroDv = p.RetroDv;
            normalDv = p.NormalDv;
            return true;
        }

        public bool FillEnergyTelemetry(
            out bool hasSolvedBank,
            out double solvedBank0Deg,
            out double solvedBankFDeg,
            out double solvedAoATrimDeg,
            out double commandedAoADeg,
            out double downrangeErrMeters,
            out double crossrangeErrMeters,
            out double peakHeatNorm,
            out double corridorMarginPct,
            out bool pathConstraintActive,
            out double aeroDragBias,
            out double aeroLiftBias,
            out bool hasPolar,
            out double bestLdAoADeg,
            out double hypersonicLD,
            out double supersonicLD,
            out double ballisticCoeff,
            out double estMaxCrossrangeKm,
            out int naturalLiftSign,
            out int reversalCount,
            out double nextReversalUT,
            out double nextReversalMach,
            out int corridorSampleCount)
        {
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            if (buf == null)
            {
                hasSolvedBank = pathConstraintActive = hasPolar = false;
                solvedBank0Deg = solvedBankFDeg = solvedAoATrimDeg = commandedAoADeg = 0.0;
                downrangeErrMeters = crossrangeErrMeters = peakHeatNorm = 0.0;
                corridorMarginPct = 50.0;
                aeroDragBias = aeroLiftBias = 1.0;
                bestLdAoADeg = 15.0; hypersonicLD = supersonicLD = ballisticCoeff = estMaxCrossrangeKm = 0.0;
                naturalLiftSign = 1;
                reversalCount = corridorSampleCount = 0;
                nextReversalUT = nextReversalMach = 0.0;
                return false;
            }

            hasSolvedBank = buf.HasSolvedBank;
            solvedBank0Deg = buf.SolvedBankDeg;
            solvedBankFDeg = buf.SolvedBankFDeg;
            solvedAoATrimDeg = buf.SolvedAoATrimDeg;
            commandedAoADeg = buf.CommandedAoADeg;
            downrangeErrMeters = buf.DownrangeErrMeters;
            crossrangeErrMeters = buf.CrossrangeErrMeters;
            peakHeatNorm = buf.PeakHeatNorm;
            corridorMarginPct = buf.CorridorMarginPct;
            pathConstraintActive = buf.PathConstraintActive;
            aeroDragBias = buf.AeroDragBias;
            aeroLiftBias = buf.AeroLiftBias;

            hasPolar = buf.Polar.Valid;
            bestLdAoADeg = buf.Polar.BestLdAoADeg;
            hypersonicLD = buf.Polar.HypersonicLD;
            supersonicLD = buf.Polar.SupersonicLD;
            ballisticCoeff = buf.Polar.BallisticCoeffKgM2;
            estMaxCrossrangeKm = buf.Polar.EstMaxCrossrangeKm;
            naturalLiftSign = buf.Polar.NaturalLiftSign == 0 ? 1 : buf.Polar.NaturalLiftSign;

            reversalCount = buf.ReversalCount;
            nextReversalUT = buf.ReversalCount > 0 ? buf.Reversals[0].UT : 0.0;
            nextReversalMach = buf.ReversalCount > 0 ? buf.Reversals[0].Mach : 0.0;
            corridorSampleCount = buf.CorridorSampleCount;
            return true;
        }

        public bool TryGetCorridorSample(
            int index,
            out float velocity,
            out float altitude,
            out float dragG,
            out float heatNorm,
            out float bankDeg,
            out float aoaDeg,
            out float equilAlt,
            out float thermalFloorAlt)
        {
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            if (buf == null || index < 0 || index >= buf.CorridorSampleCount)
            {
                velocity = altitude = dragG = heatNorm = bankDeg = aoaDeg = equilAlt = thermalFloorAlt = 0f;
                return false;
            }
            ref readonly EnergyCorridorSample s = ref buf.CorridorSamples[index];
            velocity = s.Velocity;
            altitude = s.Altitude;
            dragG = s.DragAccelG;
            heatNorm = s.HeatRateNorm;
            bankDeg = s.BankMagDeg;
            aoaDeg = s.AoADeg;
            equilAlt = s.EquilGlideAlt;
            thermalFloorAlt = s.ThermalFloorAlt;
            return true;
        }

        public bool TryGetReversalEvent(int index, out double ut, out double mach, out double alt, out int newSign)
        {
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            if (buf == null || index < 0 || index >= buf.ReversalCount)
            {
                ut = mach = alt = 0.0; newSign = 1;
                return false;
            }
            ref readonly ReversalEvent ev = ref buf.Reversals[index];
            ut = ev.UT; mach = ev.Mach; alt = ev.Altitude; newSign = ev.NewBankSign;
            return true;
        }

        public bool FillDeorbitPlanSummary(
            out bool isComputing,
            out bool valid,
            out int statusCode,
            out string statusSummary,
            out int selectedPass,
            out int totalPasses,
            out double burnUT,
            out Vector3d burnDvNode,
            out double usedDv,
            out double minReqDv,
            out double postBurnMass,
            out double entryUT,
            out double impactUT,
            out double entryGammaDeg,
            out double nomBank0Deg,
            out double nomBankFDeg,
            out double corridorMarginPct,
            out double peakG,
            out double peakHeatNorm,
            out double missMeters,
            out double maxCrossrangeKm,
            out int reversalCount,
            out double solveMs)
        {
            isComputing = _solver != null && _solver.IsPlanningDeorbit;
            DeorbitPlanResult p = _solver != null ? _solver.PublishedPlan : null;
            if (p == null)
            {
                valid = false;
                statusCode = 0;
                statusSummary = "IDLE";
                selectedPass = totalPasses = reversalCount = 0;
                burnUT = usedDv = minReqDv = postBurnMass = entryUT = impactUT = entryGammaDeg = 0.0;
                burnDvNode = Vector3d.zero;
                nomBank0Deg = nomBankFDeg = corridorMarginPct = peakG = peakHeatNorm = missMeters = maxCrossrangeKm = solveMs = 0.0;
                return false;
            }
            valid = p.Valid;
            statusCode = (int)p.Status;
            statusSummary = p.StatusSummary ?? "IDLE";
            selectedPass = p.SelectedOrbitPass;
            totalPasses = p.TotalPassesScanned;
            burnUT = p.BurnUT;
            burnDvNode = p.BurnDeltaVNode;
            usedDv = p.UsedDv;
            minReqDv = p.MinRequiredDv;
            postBurnMass = p.PostBurnMassTonnes;
            entryUT = p.EntryInterfaceUT;
            impactUT = p.ImpactUT;
            entryGammaDeg = p.EntryGammaDeg;
            nomBank0Deg = p.NominalBank0Deg;
            nomBankFDeg = p.NominalBankFDeg;
            corridorMarginPct = p.CorridorMarginPct;
            peakG = p.PeakG;
            peakHeatNorm = p.PeakHeatNorm;
            missMeters = p.PredictedMissMeters;
            maxCrossrangeKm = p.MaxCrossrangeKm;
            reversalCount = p.ReversalCount;
            solveMs = p.SolveMs;
            return true;
        }

        public bool TryGetPlanReversal(int index, out double ut, out double mach, out double alt, out int newSign)
        {
            DeorbitPlanResult p = _solver != null ? _solver.PublishedPlan : null;
            if (p == null || !p.Valid || index < 0 || index >= p.ReversalCount)
            {
                ut = mach = alt = 0.0; newSign = 1;
                return false;
            }
            ref readonly ReversalEvent ev = ref p.Reversals[index];
            ut = ev.UT; mach = ev.Mach; alt = ev.Altitude; newSign = ev.NewBankSign;
            return true;
        }

        public bool TryEvaluateScheduledAoARad(Vessel v, out double aoaRad)
        {
            aoaRad = Math.PI;
            if (v == null || v.mainBody == null) return false;
            if (!_energyCfg.UseAutoAoASchedule) return false;
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            double defaultBestLd = _energyCfg.VehicleClass == EntryVehicleClass.Starship
                ? _energyCfg.MaxAoADeg
                : Math.Min(_energyCfg.MaxAoADeg, 15.0);
            double bestLd = (buf != null && buf.Polar.Valid) ? buf.Polar.BestLdAoADeg : defaultBestLd;
            double trim = buf != null ? buf.SolvedAoATrimDeg : 0.0;
            aoaRad = AeroPolarSolver.EvaluateScheduledAoARad(_energyCfg.VehicleClass, v.mach, _energyCfg.MaxAoADeg, bestLd, trim);
            return true;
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
            _stockFlapSig = 0;
            _stockDeploySig = 0;
        }

        private void EnsureAeroSnapshotsFresh(Vessel v)
        {
            CelestialBody body = v.mainBody;
            if (body == null) return;
            int pCount = v.Parts.Count;
            bool needExactStock = !_far.IsFarInstalled || !_far.HasSnapshotApi;
            bool needStockCapture = _stockData == null || _stockBodyIdx != body.flightGlobalsIndex || _stockPartCount != pCount;
            int flapSig = _stockFlapSig;
            int deploySig = _stockDeploySig;
            if (!needStockCapture && _stockData.VesselHasFlapModules)
            {
                flapSig = StockAeroProvider.ComputeFlapWingSignature(v);
                if (flapSig != _stockFlapSig)
                    needStockCapture = true;
            }
            if (!needStockCapture && needExactStock)
            {
                deploySig = StockAeroProvider.ComputeStockAeroStateSignature(v);
                if (deploySig != _stockDeploySig)
                    needStockCapture = true;
            }
            if (needStockCapture)
            {
                _stockData = StockAeroProvider.Capture(v, body, captureExactStockTable: needExactStock);
                _stockBodyIdx = body.flightGlobalsIndex;
                _stockPartCount = pCount;
                _stockFlapSig = _stockData.VesselHasFlapModules ? StockAeroProvider.ComputeFlapWingSignature(v) : 0;
                _stockDeploySig = needExactStock ? StockAeroProvider.ComputeStockAeroStateSignature(v) : 0;
                _stockAeroSig = unchecked((_stockBodyIdx * 397) ^ (_stockPartCount * 31) ^ _stockFlapSig ^ (_stockDeploySig * 17));
            }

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
            }
        }

        private static double ComputePhysicsMass(Vessel v)
        {
            int pCount = v.Parts != null ? v.Parts.Count : 0;
            double mass = 0.0;
            for (int i = 0; i < pCount; i++)
            {
                Part p = v.Parts[i];
                if (p != null && p.physicalSignificance != Part.PhysicalSignificance.NONE)
                    mass += p.mass + p.GetResourceMass() + p.GetPhysicslessChildMass();
            }
            return mass > 1e-6 ? mass : Math.Max(0.01, v.totalMass);
        }

        private void SubmitCurrentVessel(Vessel v)
        {
            CelestialBody body = v.mainBody;
            if (body == null) return;

            EnsureAeroSnapshotsFresh(v);
            bool useFar = _far.IsFarInstalled && _far.HasSnapshotApi && _farSnapshot != null && _farSnapOffThread;
            double mass = ComputePhysicsMass(v);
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
            _scratchReq.StockAeroSignature = _stockAeroSig;
            DescentProfile.CopyToRequest(_scratchReq);

            bool hasTgt = TargetProfile != null && TargetProfile.HasTarget && TargetProfile.Body != null && TargetProfile.LocalPos.HasValue;
            _scratchReq.HasTargetOnBody = hasTgt;
            _scratchReq.TargetBodyIndex = hasTgt ? TargetProfile.Body.flightGlobalsIndex : -1;
            _scratchReq.TargetBodyLocalPos = hasTgt ? TargetProfile.LocalPos.Value : Vector3d.zero;
            _scratchReq.BankGuidanceEnabled = _bankEnabled || _energyCfg.Enabled;
            _scratchReq.SolveOptimalBank = (_bankEnabled || _energyCfg.Enabled) && hasTgt && TargetProfile.Body == body;
            _scratchReq.MaxBankRad = _bankMaxDeg * (Math.PI / 180.0);
            _scratchReq.FixedBankCos = Math.Cos(_bankFixedDeg * (Math.PI / 180.0));
            _scratchReq.InvertLift = _bankInvertLift;
            _scratchReq.TerminalCutoffMach = _bankCutoffMach;
            _scratchReq.Energy = _energyCfg;
            PopulateSkyGateConfig(body, ref _scratchReq.Energy);

            _scratchReq.HasLiveAeroSample = _aeroEstimator.HasFreshSample;
            _scratchReq.ResetAeroBias = _aeroEstimator.ResetRequested;
            if (_aeroEstimator.ResetRequested) _aeroEstimator.ConsumeResetFlag();
            _scratchReq.LiveActualDragAcc = _aeroEstimator.MeasuredDragAcc;
            _scratchReq.LiveActualLiftAcc = _aeroEstimator.MeasuredLiftAcc;
            _scratchReq.LiveAirSpeed = _aeroEstimator.MeasuredAirSpeed;
            _scratchReq.LiveAltitude = _aeroEstimator.MeasuredAltitude;
            _scratchReq.LiveAoARad = _aeroEstimator.MeasuredAoARad;

            BuildPatchSeeds(v, ut, _scratchReq);
            _solver.SubmitRequest(_scratchReq);
        }

        private void PopulateSkyGateConfig(CelestialBody body, ref EnergyGuidanceConfig cfg)
        {
            if (body == null || !body.atmosphere || cfg.VehicleClass != EntryVehicleClass.Spaceplane)
            {
                cfg.SkyGateAltMeters = 0.0;
                cfg.HasSkyGatePos = false;
                cfg.SkyGateBodyLocalPos = Vector3d.zero;
                return;
            }

            cfg.SkyGateAltMeters = Math.Max(4200.0, Math.Min(10000.0, body.atmosphereDepth * 0.0715));

            // When TaemHacController has locked the active runway FAF on this body, aim FNPEG & DeorbitPlanner
            // straight at the 3D Imaginary-Line Sky Gate (FafLat, FafLon @ 10 km RSS / 5 km Kerbin)!
            if (_termOverlay.Active && _termOverlay.BodyIndex == body.flightGlobalsIndex && _termOverlay.HacRadiusMeters > 100.0)
            {
                double gateAlt = Math.Max(0.0, _termOverlay.RwyStartAlt) + cfg.SkyGateAltMeters;
                cfg.SkyGateBodyLocalPos = body.GetRelSurfacePosition(_termOverlay.FafLat, _termOverlay.FafLon, gateAlt);
                cfg.HasSkyGatePos = true;
            }
            else
            {
                cfg.HasSkyGatePos = false;
                cfg.SkyGateBodyLocalPos = Vector3d.zero;
            }
        }

        private void BuildPatchSeeds(Vessel v, double ut, SolveRequest req)
        {
            req.PatchCount = 0;
            int maxPatches = Math.Max(3, Math.Min(SolveRequest.MaxPatches, _cfg.MaxPatchCount + 2));

            var solver = v.patchedConicSolver;
            List<ManeuverNode> nodes = solver != null ? solver.maneuverNodes : null;

            // Collect upcoming maneuver nodes (zero-GC preallocated array, sorted by UT)
            int futureCount = 0;
            if (nodes != null && nodes.Count > 0)
            {
                for (int i = 0; i < nodes.Count && futureCount < maxPatches - 1; i++)
                {
                    ManeuverNode mn = nodes[i];
                    if (mn != null && mn.UT >= ut)
                        _futureNodes[futureCount++] = mn;
                }
                for (int i = 1; i < futureCount; i++)
                {
                    ManeuverNode key = _futureNodes[i];
                    int j = i - 1;
                    while (j >= 0 && _futureNodes[j].UT > key.UT)
                    {
                        _futureNodes[j + 1] = _futureNodes[j];
                        j--;
                    }
                    _futureNodes[j + 1] = key;
                }
            }

            CelestialBody b0 = v.mainBody;
            double end0 = v.orbit != null && v.orbit.nextPatch != null && v.orbit.nextPatch.activePatch
                ? v.orbit.EndUT
                : 0.0;

            if (futureCount > 0 && (end0 <= ut || _futureNodes[0].UT < end0))
            {
                // Patch 0: pre-maneuver parking coast (marked IsPreManeuverCoast so solver skips drawing multi-orbit spiderwebs!)
                OrbitalPatchSeed preSeed = MakeSeed(
                    b0, ut, _futureNodes[0].UT,
                    v.GetWorldPos3D() - b0.position, v.obt_velocity, Vector3d.zero);
                preSeed.IsPreManeuverCoast = true;
                preSeed.HasNextNode = true;
                req.Patches[req.PatchCount++] = preSeed;

                // Chain each upcoming maneuver node (1N, 2N Plane-Align + Deorbit, etc.)
                for (int ni = 0; ni < futureCount && req.PatchCount < maxPatches; ni++)
                {
                    ManeuverNode mn = _futureNodes[ni];
                    bool hasMoreNodes = (ni + 1 < futureCount);
                    double nextNodeUT = hasMoreNodes ? _futureNodes[ni + 1].UT : 0.0;

                    if (mn.nextPatch != null && mn.nextPatch.referenceBody != null)
                    {
                        Orbit post = mn.nextPatch;
                        CelestialBody bPost = post.referenceBody;
                        Vector3d rPost = post.getRelativePositionAtUT(mn.UT).xzy;
                        Vector3d vPost = post.getOrbitalVelocityAtUT(mn.UT).xzy;
                        double postEnd = (post.nextPatch != null && post.nextPatch.activePatch) ? post.EndUT : 0.0;
                        if (hasMoreNodes && (postEnd <= mn.UT || nextNodeUT < postEnd))
                            postEnd = nextNodeUT;

                        OrbitalPatchSeed postSeed = MakeSeed(bPost, mn.UT, postEnd, rPost, vPost, Vector3d.zero);
                        postSeed.HasNextNode = hasMoreNodes;
                        req.Patches[req.PatchCount++] = postSeed;

                        // Follow downstream SOI transitions after the LAST maneuver node
                        if (!hasMoreNodes)
                        {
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
                    }
                    else
                    {
                        Orbit baseOrb = mn.patch ?? v.orbit;
                        if (baseOrb != null && baseOrb.referenceBody != null)
                        {
                            Vector3d rNode = baseOrb.getRelativePositionAtUT(mn.UT).xzy;
                            Vector3d vNode = baseOrb.getOrbitalVelocityAtUT(mn.UT).xzy;
                            Vector3d dv = mn.GetBurnVector(baseOrb);
                            OrbitalPatchSeed fbSeed = MakeSeed(baseOrb.referenceBody, mn.UT, nextNodeUT, rNode, vNode, dv);
                            fbSeed.HasNextNode = hasMoreNodes;
                            req.Patches[req.PatchCount++] = fbSeed;
                        }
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

        public bool TryGetHandoffInfo(
            out bool active,
            out int bodyIndex,
            out bool hasAtmoEntry,
            out double atmoEntryUT,
            out bool hasImpact,
            out bool bodyFixed,
            out bool displayComplete,
            out int solveSeq)
        {
            TrajectoryBuffer buf = _solver != null ? _solver.Published : null;
            bool disp = _cfg != null && _cfg.DisplayTrajectories;
            active = IsEngineActive && disp && buf != null && buf.PointCount >= 2 && buf.BodyIndex >= 0;
            if (!active)
            {
                bodyIndex = -1;
                hasAtmoEntry = false;
                atmoEntryUT = 0.0;
                hasImpact = false;
                bodyFixed = _cfg != null && _cfg.BodyFixedMode;
                displayComplete = _cfg != null && _cfg.DisplayComplete;
                solveSeq = -1;
                return false;
            }

            bodyIndex = buf.BodyIndex;
            hasAtmoEntry = buf.HasAtmoEntry;
            atmoEntryUT = buf.AtmoEntryUT;
            hasImpact = buf.HasImpact;
            bodyFixed = _cfg.BodyFixedMode;
            displayComplete = _cfg.DisplayComplete;
            solveSeq = buf.SolveSeq;
            return true;
        }

        public void SetSharedRibbonWidthScale(float scale)
        {
            float clamped = Mathf.Clamp(scale, 0.70f, 1.60f);
            if (Mathf.Abs(_sharedWidthScale - clamped) < 0.005f) return;
            _sharedWidthScale = clamped;
            _mapOverlay?.SetSharedWidthScale(clamped);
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
            private readonly FieldInfo _fPopupDialog, _fMainGuiSpawned;
            private readonly MethodInfo _mMainGuiDeSpawn, _mMainGuiHide;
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

                Type tMainGui = asm.GetType("Trajectories.MainGUI");
                if (tMainGui != null)
                {
                    _fPopupDialog = tMainGui.GetField("popup_dialog", anyStat);
                    _fMainGuiSpawned = tMainGui.GetField("spawned", anyStat);
                    _mMainGuiDeSpawn = tMainGui.GetMethod("DeSpawn", anyStat, null, Type.EmptyTypes, null);
                    _mMainGuiHide = tMainGui.GetMethod("Hide", anyStat, null, Type.EmptyTypes, null);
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

                    // Dismiss legacy Trajectories MainGUI PopupDialog!
                    // Trajectories.OnLoad() calls MainGUI.Start() -> SpawnDialog() which spawns
                    // popup_dialog visible and relies on 2 frames of Trajectories.Update() to Hide() it.
                    // Because we disable Trajectories.Trajectories below, we MUST DeSpawn/Hide it explicitly!
                    if (_fPopupDialog != null)
                    {
                        if (_fPopupDialog.GetValue(null) is UnityEngine.Object pd && pd != null)
                        {
                            try { _mMainGuiDeSpawn?.Invoke(null, null); } catch { }
                            try { _mMainGuiHide?.Invoke(null, null); } catch { }
                            if (_fMainGuiSpawned != null)
                                try { _fMainGuiSpawned.SetValue(null, 2); } catch { }
                        }
                    }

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
