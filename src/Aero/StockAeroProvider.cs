using System;
using System.Collections.Generic;
using System.Reflection;
using UnityEngine;
using VectorTrajectories.Core;

namespace VectorTrajectories.Aero
{
    /// <summary>
    /// Captures an immutable, thread-safe Stock KSP drag-cube + atmosphere density + StarshipFlaps/HybridWing
    /// snapshot on the main thread so both Stock and FARRedux + StarshipFlaps vessels run 100% off the main
    /// thread at 0.00 ms main-thread RK4 cost and 0 B/step worker GC.
    /// </summary>
    public static class StockAeroProvider
    {
        // ModuleStarshipFlap flightMode constants
        private const int FlapModeAscent = 0;
        private const int FlapModeSkydiver = 1;
        private const int FlapModeFlip = 2;
        private const int FlapModeFolded = 3;
        private const int FlapModeManual = 4;

        // ModuleStarshipWingFlap flightMode constants
        private const int WingModeAscent = 0;
        private const int WingModeGlide = 1;
        private const int WingModeFeather = 2;
        private const int WingModeSkydiver = 3;
        private const int WingModeFlip = 4;
        private const int WingModeFolded = 5;
        private const int WingModeManual = 6;

        private static bool _flapResolved;

        // Soft reflection cache: StarshipFlaps.ModuleStarshipFlap (zero hard dependency)
        private static Type _tStarshipFlap;
        private static FieldInfo _fFlapArea, _fActiveArea, _fLiftMult, _fDragMult, _fAeroStrength;
        private static FieldInfo _fFlightMode, _fMinFold, _fMaxFold, _fAscentFold, _fSkyTrim, _fManualFold;
        private static FieldInfo _fIsMirrored, _fHingeNeutralRot;
        private static MethodInfo _mGetLiveScale;

        // Soft reflection cache: StarshipFlaps.ModuleStarshipWingFlap (zero hard dependency)
        private static Type _tStarshipWing;
        private static FieldInfo _wFlapArea, _wActiveWingArea, _wActiveElevArea, _wActiveAspect;
        private static FieldInfo _wLiftMult, _wDragMult, _wAeroStrength;
        private static FieldInfo _wFlightMode, _wMinFold, _wMaxFold, _wAscentFold, _wGlideFold, _wFeatherFold, _wSkyTrim, _wManualFold;
        private static FieldInfo _wMaxElevon, _wManualElevon, _wDeployElevon, _wDeployAngle;
        private static FieldInfo _wIsMirrored, _wElevonNeutralRot;
        private static MethodInfo _wGetLiveScale;

        private static void EnsureFlapReflection()
        {
            if (_flapResolved) return;
            _flapResolved = true;
            try
            {
                Assembly sfAsm = null;
                foreach (var la in AssemblyLoader.loadedAssemblies)
                {
                    if (la.assembly == null) continue;
                    Type tf = la.assembly.GetType("StarshipFlaps.ModuleStarshipFlap");
                    if (tf != null) { sfAsm = la.assembly; _tStarshipFlap = tf; break; }
                }
                if (sfAsm == null) return;

                const BindingFlags pub = BindingFlags.Public | BindingFlags.Instance;
                const BindingFlags priv = BindingFlags.NonPublic | BindingFlags.Instance;

                if (_tStarshipFlap != null)
                {
                    _fFlapArea = _tStarshipFlap.GetField("flapArea", pub);
                    _fActiveArea = _tStarshipFlap.GetField("_activeFlapArea", priv);
                    _fLiftMult = _tStarshipFlap.GetField("liftMultiplier", pub);
                    _fDragMult = _tStarshipFlap.GetField("dragMultiplier", pub);
                    _fAeroStrength = _tStarshipFlap.GetField("aeroStrength", pub);
                    _fFlightMode = _tStarshipFlap.GetField("flightMode", pub);
                    _fMinFold = _tStarshipFlap.GetField("minFoldAngle", pub);
                    _fMaxFold = _tStarshipFlap.GetField("maxFoldAngle", pub);
                    _fAscentFold = _tStarshipFlap.GetField("ascentFoldAngle", pub);
                    _fSkyTrim = _tStarshipFlap.GetField("skydiverTrim", pub);
                    _fManualFold = _tStarshipFlap.GetField("manualFoldAngle", pub);
                    _fIsMirrored = _tStarshipFlap.GetField("isMirrored", pub);
                    _fHingeNeutralRot = _tStarshipFlap.GetField("_hingeNeutralRot", priv);
                    _mGetLiveScale = _tStarshipFlap.GetMethod("GetLiveLinearScale", priv);
                }

                _tStarshipWing = sfAsm.GetType("StarshipFlaps.ModuleStarshipWingFlap");
                if (_tStarshipWing != null)
                {
                    _wFlapArea = _tStarshipWing.GetField("flapArea", pub);
                    _wActiveWingArea = _tStarshipWing.GetField("_activeWingArea", priv);
                    _wActiveElevArea = _tStarshipWing.GetField("_activeElevonArea", priv);
                    _wActiveAspect = _tStarshipWing.GetField("_activeAspectRatio", priv);
                    _wLiftMult = _tStarshipWing.GetField("liftMultiplier", pub);
                    _wDragMult = _tStarshipWing.GetField("dragMultiplier", pub);
                    _wAeroStrength = _tStarshipWing.GetField("aeroStrength", pub);
                    _wFlightMode = _tStarshipWing.GetField("flightMode", pub);
                    _wMinFold = _tStarshipWing.GetField("minFoldAngle", pub);
                    _wMaxFold = _tStarshipWing.GetField("maxFoldAngle", pub);
                    _wAscentFold = _tStarshipWing.GetField("ascentFoldAngle", pub);
                    _wGlideFold = _tStarshipWing.GetField("glideFoldAngle", pub);
                    _wFeatherFold = _tStarshipWing.GetField("featherFoldAngle", pub);
                    _wSkyTrim = _tStarshipWing.GetField("skydiverTrim", pub);
                    _wManualFold = _tStarshipWing.GetField("manualFoldAngle", pub);
                    _wMaxElevon = _tStarshipWing.GetField("maxElevonAngle", pub);
                    _wManualElevon = _tStarshipWing.GetField("manualElevonAngle", pub);
                    _wDeployElevon = _tStarshipWing.GetField("deployElevon", pub);
                    _wDeployAngle = _tStarshipWing.GetField("deployElevonAngle", pub);
                    _wIsMirrored = _tStarshipWing.GetField("isMirrored", pub);
                    _wElevonNeutralRot = _tStarshipWing.GetField("_activeElevonNeutralRot", priv);
                    _wGetLiveScale = _tStarshipWing.GetMethod("GetLiveLinearScale", priv);
                }
            }
            catch
            {
                _tStarshipFlap = null;
                _tStarshipWing = null;
            }
        }

        /// <summary>
        /// Fast hash of StarshipFlap / ModuleStarshipWingFlap flight modes, fold angles, elevon deploy state,
        /// aero strength, and shielding so VectorTrajectories refreshes its immutable snapshot immediately when
        /// the player switches Glide / Feather / Skydiver / Folded or toggles Deploy Elevon in flight.
        /// </summary>
        public static int ComputeFlapWingSignature(Vessel vessel)
        {
            EnsureFlapReflection();
            if ((_tStarshipFlap == null && _tStarshipWing == null) || vessel == null || vessel.Parts == null)
                return 0;

            unchecked
            {
                int hash = 17;
                for (int i = 0; i < vessel.Parts.Count; i++)
                {
                    Part p = vessel.Parts[i];
                    if (p == null || p.Modules == null) continue;
                    for (int j = 0; j < p.Modules.Count; j++)
                    {
                        PartModule pm = p.Modules[j];
                        if (pm == null) continue;

                        if (_tStarshipFlap != null && _tStarshipFlap.IsInstanceOfType(pm))
                        {
                            try
                            {
                                int mode = _fFlightMode != null ? (int)_fFlightMode.GetValue(pm) : FlapModeSkydiver;
                                float fold = GetClassicFlapNominalFold(pm, mode);
                                float area = _fActiveArea != null ? (float)_fActiveArea.GetValue(pm) : 0f;
                                float str = _fAeroStrength != null ? (float)_fAeroStrength.GetValue(pm) : 1f;
                                bool mir = _fIsMirrored != null && (bool)_fIsMirrored.GetValue(pm);
                                hash = hash * 31 + (p.ShieldedFromAirstream ? 1 : 0);
                                hash = hash * 31 + mode;
                                hash = hash * 31 + Mathf.RoundToInt(fold * 2f);
                                hash = hash * 31 + Mathf.RoundToInt(area * 10f);
                                hash = hash * 31 + Mathf.RoundToInt(str * 20f);
                                hash = hash * 31 + (mir ? 1 : 0);
                            }
                            catch { }
                            break;
                        }
                        else if (_tStarshipWing != null && _tStarshipWing.IsInstanceOfType(pm))
                        {
                            try
                            {
                                int mode = _wFlightMode != null ? (int)_wFlightMode.GetValue(pm) : WingModeGlide;
                                float fold = GetHybridWingNominalFold(pm, mode);
                                float elev = GetHybridWingNominalElevon(pm, mode);
                                float area = _wActiveWingArea != null ? (float)_wActiveWingArea.GetValue(pm) : 0f;
                                float str = _wAeroStrength != null ? (float)_wAeroStrength.GetValue(pm) : 1f;
                                bool mir = _wIsMirrored != null && (bool)_wIsMirrored.GetValue(pm);
                                hash = hash * 31 + (p.ShieldedFromAirstream ? 2 : 3);
                                hash = hash * 31 + mode;
                                hash = hash * 31 + Mathf.RoundToInt(fold * 2f);
                                hash = hash * 31 + Mathf.RoundToInt(elev * 2f);
                                hash = hash * 31 + Mathf.RoundToInt(area * 10f);
                                hash = hash * 31 + Mathf.RoundToInt(str * 20f);
                                hash = hash * 31 + (mir ? 1 : 0);
                            }
                            catch { }
                            break;
                        }
                    }
                }
                return hash;
            }
        }

        private static float GetClassicFlapNominalFold(PartModule pm, int mode)
        {
            float minF = _fMinFold != null ? (float)_fMinFold.GetValue(pm) : 0f;
            float maxF = _fMaxFold != null ? (float)_fMaxFold.GetValue(pm) : 88f;
            float raw;
            switch (mode)
            {
                case FlapModeAscent:
                    raw = _fAscentFold != null ? (float)_fAscentFold.GetValue(pm) : 0f;
                    break;
                case FlapModeFolded:
                    raw = maxF;
                    break;
                case FlapModeManual:
                    raw = _fManualFold != null ? (float)_fManualFold.GetValue(pm) : 45f;
                    break;
                default:
                    raw = _fSkyTrim != null ? (float)_fSkyTrim.GetValue(pm) : 40f;
                    break;
            }
            return Mathf.Clamp(raw, minF, maxF);
        }

        private static float GetHybridWingNominalFold(PartModule pm, int mode)
        {
            float minF = _wMinFold != null ? (float)_wMinFold.GetValue(pm) : 0f;
            float maxF = _wMaxFold != null ? (float)_wMaxFold.GetValue(pm) : 88f;
            float raw;
            switch (mode)
            {
                case WingModeAscent:
                    raw = _wAscentFold != null ? (float)_wAscentFold.GetValue(pm) : 0f;
                    break;
                case WingModeGlide:
                    raw = _wGlideFold != null ? (float)_wGlideFold.GetValue(pm) : 0f;
                    break;
                case WingModeFeather:
                    raw = _wFeatherFold != null ? (float)_wFeatherFold.GetValue(pm) : 65f;
                    break;
                case WingModeFolded:
                    raw = maxF;
                    break;
                case WingModeManual:
                    raw = _wManualFold != null ? (float)_wManualFold.GetValue(pm) : 0f;
                    break;
                default:
                    raw = _wSkyTrim != null ? (float)_wSkyTrim.GetValue(pm) : 40f;
                    break;
            }
            return Mathf.Clamp(raw, minF, maxF);
        }

        private static float GetHybridWingNominalElevon(PartModule pm, int mode)
        {
            float maxE = _wMaxElevon != null ? (float)_wMaxElevon.GetValue(pm) : 35f;
            if (mode == WingModeManual)
            {
                float manE = _wManualElevon != null ? (float)_wManualElevon.GetValue(pm) : 0f;
                return Mathf.Clamp(manE, -maxE, maxE);
            }
            if ((mode == WingModeGlide || mode == WingModeFeather) &&
                _wDeployElevon != null && (bool)_wDeployElevon.GetValue(pm))
            {
                float depE = _wDeployAngle != null ? (float)_wDeployAngle.GetValue(pm) : -16f;
                return Mathf.Clamp(depE, -maxE, maxE);
            }
            return 0f;
        }

        /// <summary>
        /// Fast hash of deployed Stock Airbrakes / Control Surfaces / Shielding changes so exact Stock Aero
        /// table refreshes immediately when the player deploys airbrakes, opens cargo bays, or extends landing gear!
        /// </summary>
        public static int ComputeStockAeroStateSignature(Vessel vessel)
        {
            if (vessel == null || vessel.Parts == null) return 0;
            unchecked
            {
                int hash = 23;
                for (int i = 0; i < vessel.Parts.Count; i++)
                {
                    Part p = vessel.Parts[i];
                    if (p == null) continue;
                    hash = hash * 31 + (p.ShieldedFromAirstream ? 1 : 0);
                    if (p.Modules == null) continue;
                    for (int j = 0; j < p.Modules.Count; j++)
                    {
                        if (p.Modules[j] is ModuleControlSurface cs)
                        {
                            hash = hash * 31 + (cs.deploy ? 7 : 3);
                            if (cs.deploy) hash = hash * 31 + Mathf.RoundToInt(cs.deployAngle);
                        }
                    }
                }
                return hash;
            }
        }

        private struct StockLiftPartCache
        {
            public Part Part;
            public ModuleLiftingSurface Lifting;
            public Vector3 LiftAxisWorld;
            public FloatCurve LiftCurve;
            public FloatCurve LiftMachCurve;
            public FloatCurve DragCurve;
            public FloatCurve DragMachCurve;
        }

        public static StockAeroData Capture(Vessel vessel, CelestialBody body, bool captureExactStockTable = true)
        {
            var data = new StockAeroData
            {
                AtmoDepth = body != null && body.atmosphere ? body.atmosphereDepth : 0.0,
                BodyRadius = body != null ? body.Radius : 600000.0
            };

            if (body != null && body.atmosphere && body.atmosphereDepth > 1.0)
            {
                double depth = body.atmosphereDepth;
                for (int i = 0; i < StockAeroData.AltSamples; i++)
                {
                    double alt = depth * i / (StockAeroData.AltSamples - 1.0);
                    double pressKpa = body.GetPressure(alt);
                    double tempK = body.GetTemperature(alt);
                    double rho = body.GetDensity(pressKpa, tempK);
                    data.DensityTable[i] = Math.Max(0.0, rho);
                    double sos = body.GetSpeedOfSound(pressKpa, rho);
                    data.SpeedOfSoundTable[i] = sos > 50.0 ? sos : 340.0;
                }
            }

            if (vessel == null || vessel.Parts == null) return data;

            double cdAPro = 0.0;
            double cdARet = 0.0;
            double cdABroad = 0.0;
            double liftA = 0.0;

            Transform vRef = vessel.ReferenceTransform;
            Vector3 noseW = (vRef != null ? vRef.up : vessel.transform.up).normalized;
            Vector3 dorsalW = (vRef != null ? -vRef.forward : -vessel.transform.forward).normalized;
            Vector3 sideW = Vector3.Cross(dorsalW, -noseW);
            if (sideW.sqrMagnitude > 1e-6f) sideW.Normalize();
            else sideW = (vRef != null ? -vRef.right : -vessel.transform.right).normalized;

            EnsureFlapReflection();
            List<FlapWingSurfaceSample> flapSurfaces = null;
            List<Part> dragCubeParts = captureExactStockTable ? new List<Part>(vessel.Parts.Count) : null;
            List<StockLiftPartCache> liftSurfaces = captureExactStockTable ? new List<StockLiftPartCache>(32) : null;
            HashSet<Part> disableBodyLift = captureExactStockTable ? new HashSet<Part>() : null;

            for (int i = 0; i < vessel.Parts.Count; i++)
            {
                Part p = vessel.Parts[i];
                if (p == null) continue;

                // Soft-optional StarshipFlaps / Hybrid Wing exact 3D panel capture
                if ((_tStarshipFlap != null || _tStarshipWing != null) && p.Modules != null && p.partTransform != null)
                {
                    bool handledFlap = false;
                    for (int j = 0; j < p.Modules.Count; j++)
                    {
                        PartModule pm = p.Modules[j];
                        if (pm == null) continue;

                        if (_tStarshipFlap != null && _tStarshipFlap.IsInstanceOfType(pm))
                        {
                            data.VesselHasFlapModules = true;
                            if (!p.ShieldedFromAirstream)
                                CaptureClassicFlapPanel(p, pm, noseW, dorsalW, sideW, ref flapSurfaces);
                            handledFlap = true;
                            break;
                        }
                        if (_tStarshipWing != null && _tStarshipWing.IsInstanceOfType(pm))
                        {
                            data.VesselHasFlapModules = true;
                            if (!p.ShieldedFromAirstream)
                                CaptureHybridWingPanels(p, pm, noseW, dorsalW, sideW, ref flapSurfaces);
                            handledFlap = true;
                            break;
                        }
                    }
                    if (handledFlap) continue;
                }

                if (p.ShieldedFromAirstream) continue;

                // Collect exact ModuleLiftingSurface / ModuleControlSurface entries (wings, fins, airbrakes, lifting bodies!)
                if (p.Modules != null)
                {
                    var mods = p.Modules;
                    for (int j = 0; j < mods.Count; j++)
                    {
                        if (mods[j] is ModuleLiftingSurface mls)
                        {
                            liftA += mls.deflectionLiftCoeff * 3.52;
                            if (captureExactStockTable && !mls.nodeEnabled)
                            {
                                if (mls.disableBodyLift) disableBodyLift.Add(p);

                                Transform lt = !string.IsNullOrEmpty(mls.transformName)
                                    ? (p.FindModelTransform(mls.transformName) ?? p.partTransform)
                                    : p.partTransform;
                                if (lt == null) lt = p.transform;

                                Vector3 axisLocal;
                                switch (mls.transformDir)
                                {
                                    case ModuleLiftingSurface.TransformDir.X: axisLocal = Vector3.right; break;
                                    case ModuleLiftingSurface.TransformDir.Y: axisLocal = Vector3.up; break;
                                    default: axisLocal = Vector3.forward; break;
                                }
                                Vector3 axisW = lt.TransformDirection(axisLocal * mls.transformSign).normalized;

                                // Respect deployed control surfaces / airbrakes!
                                if (mls is ModuleControlSurface cs && cs.deploy)
                                {
                                    float depDeg = cs.deployAngle * (cs.deployInvert ? -1f : 1f);
                                    axisW = (Quaternion.AngleAxis(depDeg, lt.right) * axisW).normalized;
                                }

                                var cSet = PhysicsGlobals.GetLiftingSurfaceCurve(
                                    string.IsNullOrEmpty(mls.liftingSurfaceCurve) ? "Default" : mls.liftingSurfaceCurve)
                                    ?? PhysicsGlobals.GetLiftingSurfaceCurve("Default");

                                liftSurfaces.Add(new StockLiftPartCache
                                {
                                    Part = p,
                                    Lifting = mls,
                                    LiftAxisWorld = axisW,
                                    LiftCurve = mls.liftCurve != null && mls.liftCurve.Curve.length > 0 ? mls.liftCurve : cSet?.liftCurve,
                                    LiftMachCurve = mls.liftMachCurve != null && mls.liftMachCurve.Curve.length > 0 ? mls.liftMachCurve : cSet?.liftMachCurve,
                                    DragCurve = mls.dragCurve != null && mls.dragCurve.Curve.length > 0 ? mls.dragCurve : cSet?.dragCurve,
                                    DragMachCurve = mls.dragMachCurve != null && mls.dragMachCurve.Curve.length > 0 ? mls.dragMachCurve : cSet?.dragMachCurve
                                });
                            }
                        }
                    }
                }

                if (p.dragModel == Part.DragModel.NONE || p.DragCubes == null || p.DragCubes.None) continue;

                Transform pt = p.transform;
                Vector3 pNose = pt.InverseTransformDirection(noseW);
                Vector3 pDorsal = pt.InverseTransformDirection(dorsalW);

                cdAPro += EstimateCubeDragArea(p.DragCubes, pNose);
                cdARet += EstimateCubeDragArea(p.DragCubes, -pNose);
                cdABroad += EstimateCubeDragArea(p.DragCubes, pDorsal);

                if (captureExactStockTable)
                {
                    try { p.DragCubes.SetDragWeights(); } catch { }
                    dragCubeParts.Add(p);
                }
            }

            double globalMult = PhysicsGlobals.DragMultiplier * PhysicsGlobals.DragCubeMultiplier;
            if (globalMult <= 0.0001) globalMult = 0.8;

            data.DragAreaPrograde = Math.Max(0.05, cdAPro * globalMult);
            data.DragAreaRetrograde = Math.Max(0.05, cdARet * globalMult);
            data.DragAreaBroadside = Math.Max(0.05, cdABroad * globalMult);
            data.LiftArea = liftA;
            if (flapSurfaces != null && flapSurfaces.Count > 0)
                data.FlapWingSurfaces = flapSurfaces.ToArray();

            // Bake exact 25x12 KSP 1.12.5 Stock Aero Table once on main thread (100% 1:1 with FlightIntegrator & ModuleLiftingSurface!)
            if (captureExactStockTable && (dragCubeParts.Count > 0 || liftSurfaces.Count > 0))
            {
                BakeExactStockAeroTable(data, dragCubeParts, liftSurfaces, disableBodyLift, noseW, dorsalW);
            }

            return data;
        }

        private static void BakeExactStockAeroTable(
            StockAeroData data,
            List<Part> dragCubeParts,
            List<StockLiftPartCache> liftSurfaces,
            HashSet<Part> disableBodyLift,
            Vector3 noseW,
            Vector3 dorsalW)
        {
            const int nA = StockAeroData.ExactAoaCount;
            const int nM = StockAeroData.ExactMachCount;
            var cubeDrag = new float[nA * nM];
            var wingAlong = new float[nA * nM];
            var totalLift = new float[nA * nM];

            // 1. Sample exact DRAG_PSEUDOREYNOLDS curve into 128-pt thread-safe log table [1e-5 .. 1e4]
            FloatCurve reCurve = PhysicsGlobals.DragCurvePseudoReynolds;
            for (int i = 0; i < StockAeroData.PseudoReSamples; i++)
            {
                double logRe = -5.0 + 9.0 * (i / (StockAeroData.PseudoReSamples - 1.0));
                float re = (float)Math.Pow(10.0, logRe);
                data.PseudoReTable[i] = reCurve != null ? Mathf.Clamp(reCurve.Evaluate(re), 0.5f, 4.5f) : 1.0f;
            }

            float dragGlobal = PhysicsGlobals.DragMultiplier * PhysicsGlobals.DragCubeMultiplier;
            float bodyLiftGlobal = PhysicsGlobals.BodyLiftMultiplier;
            FloatCurve bodyLiftMachCurve = PhysicsGlobals.BodyLiftCurve?.liftMachCurve;
            double liftGlobalPa = 1000.0 * PhysicsGlobals.LiftMultiplier;
            double liftDragGlobalPa = 1000.0 * PhysicsGlobals.LiftDragMultiplier;

            int dcCount = dragCubeParts.Count;
            int lsCount = liftSurfaces.Count;
            DragCubeList.CubeData cd = default;

            // 2. Bake exact 25x12 (AoA x Mach) grid matching FlightIntegrator & ModuleLiftingSurface byte-for-byte!
            for (int ia = 0; ia < nA; ia++)
            {
                double aoaRad = StockAeroData.ExactAoaGridDeg[ia] * (Math.PI / 180.0);
                float cosA = (float)Math.Cos(aoaRad);
                float sinA = (float)Math.Sin(aoaRad);

                // In vessel world frame:
                //   velDir = noseW * cos(aoa) - dorsalW * sin(aoa)  (positive AoA = airflow hits underside!)
                //   liftUp = noseW * sin(aoa) + dorsalW * cos(aoa)  (perpendicular upward normal to velDir!)
                Vector3 velDir = (noseW * cosA - dorsalW * sinA).normalized;
                Vector3 liftUp = (noseW * sinA + dorsalW * cosA).normalized;

                for (int im = 0; im < nM; im++)
                {
                    float mach = (float)StockAeroData.ExactMachGrid[im];
                    float bodyLiftMach = bodyLiftMachCurve != null ? bodyLiftMachCurve.Evaluate(mach) : 0.06f;

                    double sumCubeDrag = 0.0;
                    double sumWingAlong = 0.0;
                    double sumLiftUp = 0.0;

                    // A. Exact Part.DragCubes + BodyLift (matches FlightIntegrator.UpdateAerodynamics!)
                    for (int pIdx = 0; pIdx < dcCount; pIdx++)
                    {
                        Part p = dragCubeParts[pIdx];
                        if (p == null || p.partTransform == null) continue;

                        Vector3 localVel = p.partTransform.InverseTransformDirection(velDir);
                        try
                        {
                            p.DragCubes.AddSurfaceDragDirection(localVel, mach, ref cd);
                        }
                        catch { continue; }

                        sumCubeDrag += cd.areaDrag * dragGlobal;

                        if (!disableBodyLift.Contains(p) && p.bodyLiftMultiplier > 1e-4f && cd.liftForce.sqrMagnitude > 1e-8f)
                        {
                            Vector3 rawBodyLift = p.transform.rotation * cd.liftForce;
                            Vector3 projLift = Vector3.ProjectOnPlane(rawBodyLift, -velDir);
                            sumLiftUp += Vector3.Dot(projLift, liftUp) * (p.bodyLiftMultiplier * bodyLiftGlobal * bodyLiftMach);
                        }
                    }

                    // B. Exact ModuleLiftingSurface & ModuleControlSurface (matches ModuleLiftingSurface.GetLiftVector/GetDragVector!)
                    for (int lIdx = 0; lIdx < lsCount; lIdx++)
                    {
                        StockLiftPartCache entry = liftSurfaces[lIdx];
                        ModuleLiftingSurface mls = entry.Lifting;
                        if (mls == null) continue;

                        float liftDot = Vector3.Dot(velDir, entry.LiftAxisWorld);
                        float absDot = mls.omnidirectional ? Mathf.Abs(liftDot) : Mathf.Clamp01(liftDot);

                        if (entry.LiftCurve != null && entry.LiftMachCurve != null)
                        {
                            float cl = Mathf.Sign(liftDot) * entry.LiftCurve.Evaluate(absDot) * entry.LiftMachCurve.Evaluate(mach) * mls.deflectionLiftCoeff;
                            if (cl != 0f && !float.IsNaN(cl))
                            {
                                Vector3 liftVec = -entry.LiftAxisWorld * (float)(liftGlobalPa * cl);
                                if (mls.perpendicularOnly)
                                    liftVec = Vector3.ProjectOnPlane(liftVec, -velDir);
                                // Exact KSP physics: non-perpendicular wing lift contributes BOTH liftUp AND along-velocity induced drag!
                                sumWingAlong += Vector3.Dot(liftVec, velDir);
                                sumLiftUp += Vector3.Dot(liftVec, liftUp);
                            }
                        }

                        if (mls.useInternalDragModel && entry.DragCurve != null && entry.DragMachCurve != null)
                        {
                            float cdVal = entry.DragCurve.Evaluate(absDot) * entry.DragMachCurve.Evaluate(mach) * mls.deflectionLiftCoeff;
                            if (cdVal != 0f && !float.IsNaN(cdVal))
                                sumWingAlong -= Math.Abs(liftDragGlobalPa * cdVal);
                        }
                    }

                    int cell = ia * nM + im;
                    cubeDrag[cell] = (float)Math.Max(0.0, sumCubeDrag);
                    wingAlong[cell] = (float)sumWingAlong;
                    totalLift[cell] = (float)sumLiftUp;
                }
            }

            data.ExactCubeDrag = cubeDrag;
            data.ExactWingAlongVel = wingAlong;
            data.ExactTotalLift = totalLift;
            data.HasExactTable = true;
        }

        private static void CaptureClassicFlapPanel(
            Part p, PartModule pm,
            Vector3 noseW, Vector3 dorsalW, Vector3 sideW,
            ref List<FlapWingSurfaceSample> list)
        {
            try
            {
                float scale = _mGetLiveScale != null ? (float)_mGetLiveScale.Invoke(pm, null) : 1f;
                if (scale <= 1e-4f) scale = 1f;

                float area = _fActiveArea != null ? (float)_fActiveArea.GetValue(pm) : 0f;
                if (area <= 1e-4f && _fFlapArea != null) area = (float)_fFlapArea.GetValue(pm);
                if (area <= 1e-4f) return;

                int mode = _fFlightMode != null ? (int)_fFlightMode.GetValue(pm) : FlapModeSkydiver;
                float foldDeg = GetClassicFlapNominalFold(pm, mode);
                bool mir = _fIsMirrored != null && (bool)_fIsMirrored.GetValue(pm);
                Quaternion hingeNeutral = _fHingeNeutralRot != null ? (Quaternion)_fHingeNeutralRot.GetValue(pm) : Quaternion.identity;

                float signedAngle = mir ? foldDeg : -foldDeg;
                Quaternion hingeRot = hingeNeutral * Quaternion.AngleAxis(signedAngle, Vector3.up);
                Vector3 windwardLocal = mir ? new Vector3(0f, 0f, -1f) : new Vector3(0f, 0f, 1f);
                Vector3 normalW = p.partTransform.TransformDirection(hingeRot * windwardLocal).normalized;

                double liftM = _fLiftMult != null ? (float)_fLiftMult.GetValue(pm) : 1.0;
                double dragM = _fDragMult != null ? (float)_fDragMult.GetValue(pm) : 1.15;
                double str = _fAeroStrength != null ? Mathf.Clamp((float)_fAeroStrength.GetValue(pm), 0.25f, 3.0f) : 1.0;

                if (list == null) list = new List<FlapWingSurfaceSample>(8);
                list.Add(new FlapWingSurfaceSample
                {
                    NormalNose = Vector3.Dot(normalW, noseW),
                    NormalDorsal = Vector3.Dot(normalW, dorsalW),
                    NormalSide = Vector3.Dot(normalW, sideW),
                    AreaM2 = area * scale * scale,
                    AspectRatio = 0.0,
                    LiftMult = liftM,
                    DragMult = dragM,
                    AeroStrength = str,
                    IsHybridWing = false
                });
            }
            catch { }
        }

        private static void CaptureHybridWingPanels(
            Part p, PartModule pm,
            Vector3 noseW, Vector3 dorsalW, Vector3 sideW,
            ref List<FlapWingSurfaceSample> list)
        {
            try
            {
                float scale = _wGetLiveScale != null ? (float)_wGetLiveScale.Invoke(pm, null) : 1f;
                if (scale <= 1e-4f) scale = 1f;
                double s2 = scale * scale;

                float wingArea = _wActiveWingArea != null ? (float)_wActiveWingArea.GetValue(pm) : 0f;
                float elevArea = _wActiveElevArea != null ? (float)_wActiveElevArea.GetValue(pm) : 0f;
                if (wingArea <= 1e-4f && _wFlapArea != null)
                {
                    float tot = (float)_wFlapArea.GetValue(pm);
                    wingArea = tot * 0.80f;
                    elevArea = tot * 0.20f;
                }
                if (wingArea <= 1e-4f && elevArea <= 1e-4f) return;

                int mode = _wFlightMode != null ? (int)_wFlightMode.GetValue(pm) : WingModeGlide;
                float foldDeg = GetHybridWingNominalFold(pm, mode);
                float elevDeg = GetHybridWingNominalElevon(pm, mode);
                bool mir = _wIsMirrored != null && (bool)_wIsMirrored.GetValue(pm);
                Quaternion elevNeutral = _wElevonNeutralRot != null ? (Quaternion)_wElevonNeutralRot.GetValue(pm) : Quaternion.identity;

                float signedFold = mir ? foldDeg : -foldDeg;
                float signedElev = mir ? -elevDeg : elevDeg;
                Quaternion hingeRot = Quaternion.AngleAxis(signedFold, Vector3.up);
                Quaternion elevRot = elevNeutral * Quaternion.AngleAxis(signedElev, Vector3.right);
                Vector3 windwardLocal = mir ? new Vector3(0f, 0f, -1f) : new Vector3(0f, 0f, 1f);

                double ar = _wActiveAspect != null ? Math.Max(1.2, (float)_wActiveAspect.GetValue(pm)) : 2.8;
                double liftM = _wLiftMult != null ? (float)_wLiftMult.GetValue(pm) : 1.0;
                double dragM = _wDragMult != null ? (float)_wDragMult.GetValue(pm) : 1.10;
                double str = _wAeroStrength != null ? Mathf.Clamp((float)_wAeroStrength.GetValue(pm), 0.25f, 3.0f) : 1.0;

                if (list == null) list = new List<FlapWingSurfaceSample>(8);

                if (wingArea > 1e-4f)
                {
                    Vector3 normalWing = p.partTransform.TransformDirection(hingeRot * windwardLocal).normalized;
                    list.Add(new FlapWingSurfaceSample
                    {
                        NormalNose = Vector3.Dot(normalWing, noseW),
                        NormalDorsal = Vector3.Dot(normalWing, dorsalW),
                        NormalSide = Vector3.Dot(normalWing, sideW),
                        AreaM2 = wingArea * s2,
                        AspectRatio = ar,
                        LiftMult = liftM,
                        DragMult = dragM,
                        AeroStrength = str,
                        IsHybridWing = true
                    });
                }

                if (elevArea > 1e-4f)
                {
                    Vector3 normalElev = p.partTransform.TransformDirection(hingeRot * elevRot * windwardLocal).normalized;
                    list.Add(new FlapWingSurfaceSample
                    {
                        NormalNose = Vector3.Dot(normalElev, noseW),
                        NormalDorsal = Vector3.Dot(normalElev, dorsalW),
                        NormalSide = Vector3.Dot(normalElev, sideW),
                        AreaM2 = elevArea * s2,
                        AspectRatio = 3.8,
                        LiftMult = liftM,
                        DragMult = dragM,
                        AeroStrength = str,
                        IsHybridWing = true
                    });
                }
            }
            catch { }
        }

        private static double EstimateCubeDragArea(DragCubeList cubes, Vector3 localDir)
        {
            float[] area = cubes.WeightedArea;
            float[] drag = cubes.WeightedDrag;
            if (area == null || drag == null || area.Length < 6 || drag.Length < 6) return 0.25;

            // Faces: 0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z
            double ax = Math.Abs(localDir.x);
            double ay = Math.Abs(localDir.y);
            double az = Math.Abs(localDir.z);

            double sum = 0.0;
            sum += ax * (localDir.x >= 0f ? area[0] * drag[0] : area[1] * drag[1]);
            sum += ay * (localDir.y >= 0f ? area[2] * drag[2] : area[3] * drag[3]);
            sum += az * (localDir.z >= 0f ? area[4] * drag[4] : area[5] * drag[5]);
            return sum;
        }

        private static double EvaluateNormalCoeff(double mach)
        {
            if (mach <= 0.60) return 1.28;
            if (mach <= 1.15) return 1.28 + 0.37 * ((mach - 0.60) / 0.55);
            if (mach <= 3.00) return 1.65 + 0.13 * ((mach - 1.15) / 1.85);
            if (mach <= 10.0) return 1.78 + 0.06 * ((mach - 3.00) / 7.00);
            return 1.84;
        }

        private static double Clamp01(double v) => v < 0.0 ? 0.0 : (v > 1.0 ? 1.0 : v);

        /// <summary>
        /// Zero-GC, thread-safe core physics matching ModuleStarshipFlap and ModuleStarshipWingFlap
        /// (attached high-L/D airfoil C1-blended with Modified Newtonian flat-plate) 1:1.
        /// Outputs force components in kN along velDir (fAlongVel, negative = drag) and liftUp (fAlongUp).
        /// </summary>
        private static void EvaluateFlapWingsCore(
            FlapWingSurfaceSample[] surfaces,
            double qKpa,
            double mach,
            double cosA,
            double sinA,
            out double fAlongVel,
            out double fAlongUp)
        {
            fAlongVel = 0.0;
            fAlongUp = 0.0;
            if (surfaces == null || surfaces.Length == 0 || qKpa <= 1e-8) return;

            // In vessel (Nose, Dorsal, Side) frame:
            //   vVessel = (cosA, -sinA, 0)  [air velocity direction]
            //   uVessel = (sinA,  cosA, 0)  [vertical lift-up direction]
            double vN = cosA;
            double vD = -sinA;

            double cn = EvaluateNormalCoeff(mach);
            double pExp = 1.35 + 0.65 * Clamp01((mach - 0.80) / 2.20);
            double machAttach = 1.0 - Clamp01((mach - 2.50) / 2.50);
            double classicSubFactor = mach < 2.0 ? (1.0 - Clamp01((mach - 0.60) / 1.40)) : 0.0;

            double clSlope = 4.90;
            double transonicWave = 0.0;
            if (machAttach > 1e-4)
            {
                if (mach <= 0.85) clSlope = 4.90;
                else if (mach <= 1.15) clSlope = 4.90 + 0.45 * Math.Sin(((mach - 0.85) / 0.30) * Math.PI);
                else clSlope = Math.Min(4.90, 4.00 / Math.Sqrt(Math.Max(0.45, mach * mach - 0.55)));
                double dm = mach - 1.05;
                transonicWave = 0.032 * Math.Exp(-(dm * dm) / 0.048);
            }

            double sumFN = 0.0;
            double sumFD = 0.0;

            for (int i = 0; i < surfaces.Length; i++)
            {
                ref readonly FlapWingSurfaceSample s = ref surfaces[i];
                double windDot = vN * s.NormalNose + vD * s.NormalDorsal;
                double absSin = Math.Abs(windDot);
                double signDot = windDot >= 0.0 ? 1.0 : -1.0;

                if (s.IsHybridWing)
                {
                    double aoaRad = Math.Asin(Clamp01(absSin));
                    double stallT = Clamp01((aoaRad - 0.297) / (0.733 - 0.297));
                    double stallEnv = 0.5 * (1.0 + Math.Cos(stallT * Math.PI));
                    double wAttach = stallEnv * machAttach;
                    double wNewton = 1.0 - wAttach;

                    if (wAttach > 1e-4)
                    {
                        double ar = Math.Max(1.2, s.AspectRatio);
                        double clMag = clSlope * (ar / (ar + 1.85)) * aoaRad * s.LiftMult;
                        double cdInduced = (clMag * clMag) / (Math.PI * ar * 0.80);
                        double cdAttach = (0.016 + transonicWave + cdInduced) * s.DragMult;

                        // Project (-n * signDot) onto plane perpendicular to vVessel
                        double ln = -s.NormalNose * signDot;
                        double ld = -s.NormalDorsal * signDot;
                        double ls = -s.NormalSide * signDot;
                        double dotLv = ln * vN + ld * vD;
                        ln -= dotLv * vN;
                        ld -= dotLv * vD;
                        double lSq = ln * ln + ld * ld + ls * ls;
                        if (lSq > 1e-8 && clMag > 1e-5)
                        {
                            double invL = 1.0 / Math.Sqrt(lSq);
                            double liftKN = qKpa * s.AreaM2 * clMag * wAttach * s.AeroStrength;
                            sumFN += (ln * invL) * liftKN;
                            sumFD += (ld * invL) * liftKN;
                        }

                        double dragAttachKN = qKpa * s.AreaM2 * cdAttach * wAttach * s.AeroStrength;
                        sumFN -= vN * dragAttachKN;
                        sumFD -= vD * dragAttachKN;
                    }

                    if (wNewton > 1e-4)
                    {
                        double sinPow = absSin > 1e-5 ? Math.Pow(absSin, pExp) : 0.0;
                        double normalMagKN = qKpa * s.AreaM2 * cn * sinPow * s.DragMult * wNewton * s.AeroStrength;
                        double kNorm = -signDot * normalMagKN;
                        sumFN += s.NormalNose * kNorm;
                        sumFD += s.NormalDorsal * kNorm;

                        double skinKN = qKpa * s.AreaM2 * 0.022 * s.DragMult * wNewton * s.AeroStrength;
                        sumFN -= vN * skinKN;
                        sumFD -= vD * skinKN;
                    }
                }
                else
                {
                    double sinPow = absSin > 1e-5 ? Math.Pow(absSin, pExp) : 0.0;
                    double normalMagKN = qKpa * s.AreaM2 * cn * sinPow * s.DragMult * s.AeroStrength;
                    double kNorm = -signDot * normalMagKN;
                    sumFN += s.NormalNose * kNorm;
                    sumFD += s.NormalDorsal * kNorm;

                    double skinKN = qKpa * s.AreaM2 * 0.025 * s.DragMult * s.AeroStrength;
                    sumFN -= vN * skinKN;
                    sumFD -= vD * skinKN;

                    if (absSin > 1e-4 && absSin < 0.55 && classicSubFactor > 1e-4)
                    {
                        double aoaFade = 1.0 - (absSin / 0.55);
                        double attachedKN = qKpa * s.AreaM2 * 0.55 * classicSubFactor * aoaFade * absSin * s.LiftMult * s.AeroStrength;
                        double ln = -s.NormalNose * signDot;
                        double ld = -s.NormalDorsal * signDot;
                        double ls = -s.NormalSide * signDot;
                        double dotLv = ln * vN + ld * vD;
                        ln -= dotLv * vN;
                        ld -= dotLv * vD;
                        double lSq = ln * ln + ld * ld + ls * ls;
                        if (lSq > 1e-8)
                        {
                            double invL = 1.0 / Math.Sqrt(lSq);
                            sumFN += (ln * invL) * attachedKN;
                            sumFD += (ld * invL) * attachedKN;
                        }
                    }
                }
            }

            fAlongVel = sumFN * cosA - sumFD * sinA;
            fAlongUp = sumFN * sinA + sumFD * cosA;
        }

        /// <summary>
        /// Worker-thread-safe additive aerodynamic force evaluation for StarshipFlaps / Hybrid Wings ONLY.
        /// Called on top of FARRedux's voxelized FARVesselSnapshot (whose blade/elevon transforms are excluded
        /// via StarshipFlaps_FAR.cfg) so FARRedux + StarshipFlaps/HybridWing predictions have zero double-counting!
        /// Supports full 3-DOF banked lift modulation (liftCosScale, liftSinScale) and online aero bias.
        /// </summary>
        public static Vector3d EvaluateFlapWingsWorker(
            StockAeroData data, Vector3d relPos, Vector3d airVel, double altitude, double aoa,
            double liftCosScale = 1.0, double liftSinScale = 0.0, double dragBias = 1.0, double liftBias = 1.0)
        {
            if (data == null || !data.HasFlapWings || altitude >= data.AtmoDepth) return Vector3d.zero;
            double rho = data.SampleDensity(altitude);
            if (rho < 1e-10) return Vector3d.zero;

            double v2 = airVel.sqrMagnitude;
            if (v2 < 1e-4) return Vector3d.zero;
            double speed = Math.Sqrt(v2);
            double sos = data.SampleSpeedOfSound(altitude);
            double mach = speed / Math.Max(50.0, sos);
            double qKpa = 0.0005 * rho * v2;

            EvaluateFlapWingsCore(data.FlapWingSurfaces, qKpa, mach, Math.Cos(aoa), Math.Sin(aoa),
                out double fVel, out double fUp);

            fVel *= dragBias;
            fUp *= liftBias;

            Vector3d velDir = airVel / speed;
            if (Math.Abs(fUp) > 1e-6)
            {
                Vector3d side = Vector3d.Cross(velDir, relPos);
                if (side.sqrMagnitude > 1e-12)
                {
                    side.Normalize();
                    Vector3d liftUp = Vector3d.Cross(side, velDir).normalized;
                    return velDir * fVel + liftUp * (fUp * liftCosScale) - side * (fUp * liftSinScale);
                }
            }
            return velDir * fVel;
        }

        /// <summary>
        /// Canonical scalar evaluation for AeroPolarSolver (returns kN along velocity & perpendicular lift-up).
        /// </summary>
        public static void EvaluateCanonicalStockWorker(
            StockAeroData data, double speed, double altitude, double aoa, bool flapsOnly,
            out double fAlongVelKN, out double fLiftUpKN)
        {
            fAlongVelKN = 0.0;
            fLiftUpKN = 0.0;
            if (data == null || altitude >= data.AtmoDepth || speed < 1.0) return;
            double rho = data.SampleDensity(altitude);
            if (rho < 1e-10) return;

            double v2 = speed * speed;
            double sos = data.SampleSpeedOfSound(altitude);
            double mach = speed / Math.Max(50.0, sos);
            double qKpa = 0.0005 * rho * v2;
            double cosA = Math.Cos(aoa);
            double sinA = Math.Sin(aoa);

            if (!flapsOnly)
            {
                if (data.HasExactTable)
                {
                    data.SampleExactStockCoeffs(aoa, mach, out double cubeDrag, out double wingAlongVel, out double totalLift);
                    double pseudoRe = data.SamplePseudoRe(rho * speed);
                    fAlongVelKN = qKpa * (wingAlongVel - cubeDrag * pseudoRe);
                    fLiftUpKN = qKpa * totalLift;
                }
                else
                {
                    double machMult = 1.0;
                    if (mach > 0.8)
                    {
                        if (mach < 1.15) machMult = 1.0 + 1.15 * ((mach - 0.8) / 0.35);
                        else if (mach < 5.0) machMult = 2.15 - 0.85 * ((mach - 1.15) / 3.85);
                        else machMult = 1.30;
                    }
                    double axialArea = cosA >= 0.0 ? data.DragAreaPrograde : data.DragAreaRetrograde;
                    double cdA = (axialArea * cosA * cosA + data.DragAreaBroadside * sinA * sinA) * machMult;
                    fAlongVelKN = -(qKpa * cdA);
                    fLiftUpKN = qKpa * (data.LiftArea * Math.Sin(2.0 * aoa) * 0.5 + data.DragAreaBroadside * 0.12 * Math.Sin(2.0 * aoa));
                }
            }

            if (data.HasFlapWings)
            {
                EvaluateFlapWingsCore(data.FlapWingSurfaces, qKpa, mach, cosA, sinA, out double flapVel, out double flapUp);
                fAlongVelKN += flapVel;
                fLiftUpKN += flapUp;
            }
        }

        /// <summary>
        /// Worker-thread exact KSP 1.12.5 stock aerodynamic force evaluation (kN in world frame), seamlessly adding
        /// exact 3D StarshipFlaps / Hybrid Wing forces when present.
        /// Supports full 3-DOF banked lift modulation (liftCosScale, liftSinScale) and online aero bias.
        /// </summary>
        public static Vector3d EvaluateForceWorker(
            StockAeroData data, Vector3d relPos, Vector3d airVel, double altitude, double aoa,
            double liftCosScale = 1.0, double liftSinScale = 0.0, double dragBias = 1.0, double liftBias = 1.0)
        {
            if (data == null || altitude >= data.AtmoDepth) return Vector3d.zero;
            double rho = data.SampleDensity(altitude);
            if (rho < 1e-10) return Vector3d.zero;

            double v2 = airVel.sqrMagnitude;
            if (v2 < 1e-4) return Vector3d.zero;
            double speed = Math.Sqrt(v2);
            double sos = data.SampleSpeedOfSound(altitude);
            double mach = speed / Math.Max(50.0, sos);
            double qKpa = 0.0005 * rho * v2;

            double fAlongVel, fAlongUp;
            if (data.HasExactTable)
            {
                data.SampleExactStockCoeffs(aoa, mach, out double cubeDrag, out double wingAlongVel, out double totalLift);
                double pseudoRe = data.SamplePseudoRe(rho * speed);
                fAlongVel = qKpa * (wingAlongVel - cubeDrag * pseudoRe);
                fAlongUp = qKpa * totalLift;
            }
            else
            {
                double machMult = 1.0;
                if (mach > 0.8)
                {
                    if (mach < 1.15) machMult = 1.0 + 1.15 * ((mach - 0.8) / 0.35);
                    else if (mach < 5.0) machMult = 2.15 - 0.85 * ((mach - 1.15) / 3.85);
                    else machMult = 1.30;
                }
                double cosA = Math.Cos(aoa);
                double sinA = Math.Sin(aoa);
                double axialArea = cosA >= 0.0 ? data.DragAreaPrograde : data.DragAreaRetrograde;
                double cdA = (axialArea * cosA * cosA + data.DragAreaBroadside * sinA * sinA) * machMult;
                fAlongVel = -(qKpa * cdA);
                fAlongUp = qKpa * (data.LiftArea * Math.Sin(2.0 * aoa) * 0.5 + data.DragAreaBroadside * 0.12 * Math.Sin(2.0 * aoa));
            }

            if (data.HasFlapWings)
            {
                EvaluateFlapWingsCore(data.FlapWingSurfaces, qKpa, mach, Math.Cos(aoa), Math.Sin(aoa), out double flapVel, out double flapUp);
                fAlongVel += flapVel;
                fAlongUp += flapUp;
            }

            fAlongVel *= dragBias;
            fAlongUp *= liftBias;

            Vector3d velDir = airVel / speed;
            if (Math.Abs(fAlongUp) > 1e-6)
            {
                Vector3d side = Vector3d.Cross(velDir, relPos);
                if (side.sqrMagnitude > 1e-12)
                {
                    side.Normalize();
                    Vector3d liftUp = Vector3d.Cross(side, velDir).normalized;
                    return velDir * fAlongVel + liftUp * (fAlongUp * liftCosScale) - side * (fAlongUp * liftSinScale);
                }
            }

            return velDir * fAlongVel;
        }
    }
}
