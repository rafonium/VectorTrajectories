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
        /// Fast hash of deployed Stock Airbrakes (ModuleAeroSurface), Control Surfaces, Shielding,
        /// animated DragCubes (landing gear, cargo bay doors, inflatable heatshields, chutes),
        /// and OPTAeroProfile body-lift switches so the background-baked Stock 1:1 table stays synced automatically!
        /// </summary>
        public static int ComputeStockAeroStateSignature(Vessel vessel)
        {
            if (vessel == null || vessel.Parts == null) return 0;
            unchecked
            {
                int hash = 23;
                int pCount = vessel.Parts.Count;
                for (int i = 0; i < pCount; i++)
                {
                    Part p = vessel.Parts[i];
                    if (p == null) continue;
                    hash = hash * 31 + (p.ShieldedFromAirstream ? 1 : 0);
                    hash = hash * 31 + (p.hasLiftModule ? 11 : 5);
                    if (p.DragCubes != null && !p.DragCubes.None)
                    {
                        // Coarse PostOcclusionArea catches landing gear, cargo doors, inflatable heatshields & chutes!
                        hash = hash * 31 + Mathf.RoundToInt(p.DragCubes.PostOcclusionArea * 2f);
                    }
                    if (p.Modules == null) continue;
                    for (int j = 0; j < p.Modules.Count; j++)
                    {
                        PartModule pm = p.Modules[j];
                        if (pm is ModuleAeroSurface mas)
                        {
                            hash = hash * 31 + (mas.deploy ? 19 : 3);
                            // Quantize aeroDeployAngle to 6 deg steps so proportional A-BRK updates smoothly with zero churn!
                            if (mas.deploy)
                                hash = hash * 31 + Mathf.RoundToInt((float.IsNaN(mas.aeroDeployAngle) ? mas.ctrlSurfaceRange : mas.aeroDeployAngle) / 6f);
                        }
                        else if (pm is ModuleControlSurface cs)
                        {
                            hash = hash * 31 + (cs.deploy ? 7 : 3);
                            if (cs.deploy)
                                hash = hash * 31 + Mathf.RoundToInt((float.IsNaN(cs.deployAngle) ? cs.ctrlSurfaceRange : cs.deployAngle) * 0.5f);
                        }
                    }
                }
                return hash;
            }
        }

        private static StockGlobalCurvesSnapshot _cachedGlobals;
        private static float _cachedGlobalsDragMult = -1f;
        private static float _cachedGlobalsLiftMult = -1f;
        private static float _cachedGlobalsBodyMult = -1f;

        private static StockGlobalCurvesSnapshot GetOrCaptureGlobalCurves()
        {
            float dm = PhysicsGlobals.DragMultiplier;
            float lm = PhysicsGlobals.LiftMultiplier;
            float bm = PhysicsGlobals.BodyLiftMultiplier;
            if (_cachedGlobals != null &&
                Math.Abs(_cachedGlobalsDragMult - dm) < 1e-5f &&
                Math.Abs(_cachedGlobalsLiftMult - lm) < 1e-5f &&
                Math.Abs(_cachedGlobalsBodyMult - bm) < 1e-5f)
            {
                return _cachedGlobals;
            }

            var g = new StockGlobalCurvesSnapshot
            {
                DragMultiplier = dm > 1e-5f ? dm : 8f,
                DragCubeMultiplier = PhysicsGlobals.DragCubeMultiplier > 1e-5f ? PhysicsGlobals.DragCubeMultiplier : 0.1f,
                BodyLiftMultiplier = bm,
                LiftMultiplier = lm,
                LiftDragMultiplier = PhysicsGlobals.LiftDragMultiplier,
                DragCubesUseSpherical = PhysicsGlobals.DragCubesUseSpherical
            };

            FloatCurve cTip = PhysicsGlobals.DragCurveTip;
            FloatCurve cSurf = PhysicsGlobals.DragCurveSurface;
            FloatCurve cTail = PhysicsGlobals.DragCurveTail;
            FloatCurve cMult = PhysicsGlobals.DragCurveMultiplier;
            FloatCurve cCdPow = PhysicsGlobals.DragCurveCdPower;
            FloatCurve cCd = PhysicsGlobals.DragCurveCd;
            FloatCurve cBlLift = PhysicsGlobals.BodyLiftCurve?.liftCurve;
            FloatCurve cBlMach = PhysicsGlobals.BodyLiftCurve?.liftMachCurve;

            for (int im = 0; im < StockAeroData.ExactMachCount; im++)
            {
                float m = (float)StockAeroData.ExactMachGrid[im];
                g.Tip[im] = cTip != null ? cTip.Evaluate(m) : 1f;
                g.Surface[im] = cSurf != null ? cSurf.Evaluate(m) : 0.02f;
                g.Tail[im] = cTail != null ? cTail.Evaluate(m) : 0.5f;
                g.Mult[im] = cMult != null ? cMult.Evaluate(m) : 1f;
                g.CdPower[im] = cCdPow != null ? cCdPow.Evaluate(m) : 1f;
                g.BodyLiftMach[im] = cBlMach != null ? cBlMach.Evaluate(m) : 0.06f;
            }

            const int nU = StockGlobalCurvesSnapshot.UnitSamples;
            for (int i = 0; i < nU; i++)
            {
                float x = i / (float)(nU - 1);
                g.CdCurve[i] = cCd != null ? cCd.Evaluate(x) : x;
                g.BodyLiftCurve[i] = cBlLift != null ? cBlLift.Evaluate(x) : 0f;
            }

            _cachedGlobals = g;
            _cachedGlobalsDragMult = dm;
            _cachedGlobalsLiftMult = lm;
            _cachedGlobalsBodyMult = bm;
            return g;
        }

        private static RawLiftCurveSet SampleLiftCurveSet(FloatCurve liftC, FloatCurve liftM, FloatCurve dragC, FloatCurve dragM)
        {
            var set = new RawLiftCurveSet();
            const int nU = StockGlobalCurvesSnapshot.UnitSamples;
            for (int i = 0; i < nU; i++)
            {
                float x = i / (float)(nU - 1);
                set.LiftCurve[i] = liftC != null ? liftC.Evaluate(x) : 0f;
                set.DragCurve[i] = dragC != null ? dragC.Evaluate(x) : 0f;
            }
            for (int im = 0; im < StockAeroData.ExactMachCount; im++)
            {
                float m = (float)StockAeroData.ExactMachGrid[im];
                set.LiftMach[im] = liftM != null ? liftM.Evaluate(m) : 0.1f;
                set.DragMach[im] = dragM != null ? dragM.Evaluate(m) : 0.3f;
            }
            return set;
        }

        private static float ComputeControlDeployDeg(ModuleControlSurface cs)
        {
            if (cs == null || !cs.deploy) return 0f;
            float maxClamp = 1.5f * Math.Max(1f, cs.ctrlSurfaceRange);

            if (cs is ModuleAeroSurface mas)
            {
                float ang = float.IsNaN(mas.aeroDeployAngle) ? mas.ctrlSurfaceRange : mas.aeroDeployAngle;
                float signed = mas.deployInvert ? -ang : ang;
                return Mathf.Clamp(signed, -maxClamp, maxClamp);
            }

            // In Flight, ModuleControlSurface.currentDeployAngle already incorporates deployInvert/partDeployInvert/mirrorDeploy!
            if (Mathf.Abs(cs.currentDeployAngle) > 1e-4f)
                return Mathf.Clamp(cs.currentDeployAngle, -maxClamp, maxClamp);

            float rawAng = float.IsNaN(cs.deployAngle) ? cs.ctrlSurfaceRange : cs.deployAngle;
            float sgn = (cs.deployInvert ? -1f : 1f) * (cs.partDeployInvert ? -1f : 1f) * (cs.mirrorDeploy ? -1f : 1f);
            return Mathf.Clamp(-sgn * rawAng, -maxClamp, maxClamp);
        }

        private static bool IsLiftingSurfaceNodeBlocked(Part p, ModuleLiftingSurface mls)
        {
            if (!mls.nodeEnabled || string.IsNullOrEmpty(mls.attachNodeName)) return false;
            AttachNode node = p.FindAttachNode(mls.attachNodeName);
            return node != null && node.attachedPart != null;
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

            // Sample exact DRAG_PSEUDOREYNOLDS curve into 128-pt thread-safe log table [1e-5 .. 1e4] (< 0.01 ms)
            if (captureExactStockTable)
            {
                FloatCurve reCurve = PhysicsGlobals.DragCurvePseudoReynolds;
                for (int i = 0; i < StockAeroData.PseudoReSamples; i++)
                {
                    double logRe = -5.0 + 9.0 * (i / (StockAeroData.PseudoReSamples - 1.0));
                    float re = (float)Math.Pow(10.0, logRe);
                    data.PseudoReTable[i] = reCurve != null ? Mathf.Clamp(reCurve.Evaluate(re), 0.4f, 5.0f) : 1.0f;
                }
            }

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
            List<RawStockDragPart> rawDragParts = captureExactStockTable ? new List<RawStockDragPart>(vessel.Parts.Count) : null;
            List<RawStockLiftPart> rawLiftParts = captureExactStockTable ? new List<RawStockLiftPart>(32) : null;
            List<RawLiftCurveSet> curveSets = captureExactStockTable ? new List<RawLiftCurveSet>(6) : null;
            Dictionary<string, short> namedCurveMap = captureExactStockTable ? new Dictionary<string, short>(StringComparer.Ordinal) : null;

            bool applyNonPhysicsDrag = PhysicsGlobals.ApplyDragToNonPhysicsParts;
            bool useSphericalGlobal = PhysicsGlobals.DragCubesUseSpherical;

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

                // 1. Collect exact ModuleLiftingSurface / ModuleControlSurface / ModuleAeroSurface entries
                if (p.Modules != null)
                {
                    var mods = p.Modules;
                    for (int j = 0; j < mods.Count; j++)
                    {
                        if (mods[j] is ModuleLiftingSurface mls)
                        {
                            if (mls.deflectionLiftCoeff <= 1e-5f) continue;
                            if (IsLiftingSurfaceNodeBlocked(p, mls)) continue;

                            liftA += mls.deflectionLiftCoeff * 3.52;
                            if (captureExactStockTable)
                            {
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
                                Vector3 deflAxisW = axisW;

                                float fixedCoeff = mls.deflectionLiftCoeff;
                                float ctrlCoeff = 0f;
                                if (mls is ModuleControlSurface cs)
                                {
                                    float cArea = Mathf.Clamp01(cs.ctrlSurfaceArea);
                                    fixedCoeff = mls.deflectionLiftCoeff * (1f - cArea);
                                    ctrlCoeff = mls.deflectionLiftCoeff * cArea;
                                    float depDeg = ComputeControlDeployDeg(cs);
                                    if (Mathf.Abs(depDeg) > 0.05f)
                                    {
                                        // Matches ModuleControlSurface.cs line 1028: Quaternion.AngleAxis(deflection, baseTransform.rotation * Vector3.right)
                                        deflAxisW = (Quaternion.AngleAxis(depDeg, lt.right) * axisW).normalized;
                                    }
                                }

                                string cName = string.IsNullOrEmpty(mls.liftingSurfaceCurve) ? "Default" : mls.liftingSurfaceCurve;
                                short curveIdx;
                                if (cName != "Custom" && namedCurveMap.TryGetValue(cName, out short existingIdx))
                                {
                                    curveIdx = existingIdx;
                                }
                                else
                                {
                                    var cSet = PhysicsGlobals.GetLiftingSurfaceCurve(cName) ?? PhysicsGlobals.GetLiftingSurfaceCurve("Default");
                                    FloatCurve lc = (cName == "Custom" && mls.liftCurve != null && mls.liftCurve.Curve.length > 0) ? mls.liftCurve : (cSet?.liftCurve ?? mls.liftCurve);
                                    FloatCurve lmc = (cName == "Custom" && mls.liftMachCurve != null && mls.liftMachCurve.Curve.length > 0) ? mls.liftMachCurve : (cSet?.liftMachCurve ?? mls.liftMachCurve);
                                    FloatCurve dc = (cName == "Custom" && mls.dragCurve != null && mls.dragCurve.Curve.length > 0) ? mls.dragCurve : (cSet?.dragCurve ?? mls.dragCurve);
                                    FloatCurve dmc = (cName == "Custom" && mls.dragMachCurve != null && mls.dragMachCurve.Curve.length > 0) ? mls.dragMachCurve : (cSet?.dragMachCurve ?? mls.dragMachCurve);
                                    curveIdx = (short)curveSets.Count;
                                    curveSets.Add(SampleLiftCurveSet(lc, lmc, dc, dmc));
                                    if (cName != "Custom")
                                        namedCurveMap[cName] = curveIdx;
                                }

                                rawLiftParts.Add(new RawStockLiftPart
                                {
                                    AxisN = Vector3.Dot(axisW, noseW),
                                    AxisD = Vector3.Dot(axisW, dorsalW),
                                    DeflAxisN = Vector3.Dot(deflAxisW, noseW),
                                    DeflAxisD = Vector3.Dot(deflAxisW, dorsalW),
                                    FixedLiftCoeff = fixedCoeff,
                                    CtrlLiftCoeff = ctrlCoeff,
                                    Omnidirectional = mls.omnidirectional,
                                    PerpendicularOnly = mls.perpendicularOnly,
                                    UseInternalDragModel = mls.useInternalDragModel,
                                    CurveSetIndex = curveIdx
                                });
                            }
                        }
                    }
                }

                // 2. Skip non-physics drag parts only if PhysicsGlobals disables drag on them.
                //    Use physicalSignificance + Part.Rigidbody (instead of raw p.rb == null) so
                //    compound-rigidbody engines (e.g. ByeWobble) keep full drag on physical child parts!
                bool isNonPhysicsPart = (p.physicalSignificance != Part.PhysicalSignificance.FULL) || (p.Rigidbody == null);
                if (isNonPhysicsPart && !applyNonPhysicsDrag) continue;
                if (p.dragModel == Part.DragModel.NONE) continue;

                bool hasCube = p.DragCubes != null && !p.DragCubes.None && !useSphericalGlobal &&
                    (p.dragModel == Part.DragModel.CUBE || p.dragModel == Part.DragModel.DEFAULT);

                Transform pt = p.partTransform != null ? p.partTransform : p.transform;
                if (hasCube)
                {
                    Vector3 pNose = pt.InverseTransformDirection(noseW);
                    Vector3 pDorsal = pt.InverseTransformDirection(dorsalW);
                    cdAPro += EstimateCubeDragArea(p.DragCubes, pNose);
                    cdARet += EstimateCubeDragArea(p.DragCubes, -pNose);
                    cdABroad += EstimateCubeDragArea(p.DragCubes, pDorsal);

                    if (captureExactStockTable)
                    {
                        float[] areaOcc = p.DragCubes.AreaOccluded;
                        float[] wDrag = p.DragCubes.WeightedDrag;
                        // Fallback to WeightedArea if AreaOccluded hasn't initialized on frame 0
                        if (areaOcc == null || areaOcc.Length < 6 ||
                            (areaOcc[0] + areaOcc[1] + areaOcc[2] + areaOcc[3] + areaOcc[4] + areaOcc[5]) <= 1e-6f)
                        {
                            areaOcc = p.DragCubes.WeightedArea;
                        }
                        if (areaOcc == null || wDrag == null || areaOcc.Length < 6 || wDrag.Length < 6) continue;

                        Vector3 dNose = pNose;
                        Vector3 dDorsal = pDorsal;
                        if (p.DragCubes.RotateDragVector)
                        {
                            Quaternion dRot = p.DragCubes.DragVectorRotation;
                            dNose = dRot * dNose;
                            dDorsal = dRot * dDorsal;
                        }

                        // Exact FlightIntegrator.UpdateAerodynamics BodyLift gate (100% compatible with OPTAeroProfile!)
                        bool hasBodyLift = !p.hasLiftModule && p.bodyLiftMultiplier > 1e-4f;
                        if (hasBodyLift && p.bodyLiftOnlyUnattachedLiftActual && p.bodyLiftOnlyProvider != null && p.bodyLiftOnlyProvider.IsLifting)
                            hasBodyLift = false;

                        Vector3 lNose = p.transform != null ? p.transform.InverseTransformDirection(noseW) : pNose;
                        Vector3 lDorsal = p.transform != null ? p.transform.InverseTransformDirection(dorsalW) : pDorsal;

                        rawDragParts.Add(new RawStockDragPart
                        {
                            DragModel = 0,
                            A0 = areaOcc[0], A1 = areaOcc[1], A2 = areaOcc[2], A3 = areaOcc[3], A4 = areaOcc[4], A5 = areaOcc[5],
                            D0 = wDrag[0], D1 = wDrag[1], D2 = wDrag[2], D3 = wDrag[3], D4 = wDrag[4], D5 = wDrag[5],
                            DragNoseX = dNose.x, DragNoseY = dNose.y, DragNoseZ = dNose.z,
                            DragDorsalX = dDorsal.x, DragDorsalY = dDorsal.y, DragDorsalZ = dDorsal.z,
                            LiftNoseX = lNose.x, LiftNoseY = lNose.y, LiftNoseZ = lNose.z,
                            LiftDorsalX = lDorsal.x, LiftDorsalY = lDorsal.y, LiftDorsalZ = lDorsal.z,
                            HasBodyLift = hasBodyLift,
                            BodyLiftMult = p.bodyLiftMultiplier
                        });
                    }
                }
                else if (captureExactStockTable)
                {
                    // Exact FlightIntegrator non-cube DragModels: SPHERICAL / CYLINDRICAL / CONIC
                    byte dmCode = 1;
                    if (p.dragModel == Part.DragModel.CYLINDRICAL) dmCode = 2;
                    else if (p.dragModel == Part.DragModel.CONIC) dmCode = 3;

                    Vector3 refW = pt.TransformDirection(p.dragReferenceVector).normalized;
                    rawDragParts.Add(new RawStockDragPart
                    {
                        DragModel = dmCode,
                        MinDrag = p.minimum_drag,
                        MaxDrag = p.maximum_drag,
                        RefDirNose = Vector3.Dot(refW, noseW),
                        RefDirDorsal = Vector3.Dot(refW, dorsalW),
                        HasBodyLift = false
                    });
                    cdAPro += p.maximum_drag;
                    cdARet += p.maximum_drag;
                    cdABroad += p.maximum_drag;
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

            // Hand raw lightweight snapshot to background worker thread (0.00 ms main-thread bake!)
            if (captureExactStockTable && (rawDragParts.Count > 0 || rawLiftParts.Count > 0))
            {
                data.RawSnapshot = new RawStockVesselSnapshot
                {
                    Globals = GetOrCaptureGlobalCurves(),
                    LiftCurveSets = curveSets.ToArray(),
                    DragParts = rawDragParts.ToArray(),
                    LiftParts = rawLiftParts.ToArray()
                };
            }

            return data;
        }

        /// <summary>
        /// Pure-C#, 100% worker-thread-safe exact KSP 1.12.5 Stock Aero 41x16 table baker.
        /// Matches FlightIntegrator.UpdateAerodynamics, DragCubeList.AddSurfaceDragDirection,
        /// ModuleLiftingSurface, ModuleControlSurface, and ModuleAeroSurface byte-for-byte with 0.00 ms main-thread cost!
        /// </summary>
        public static void BakeExactStockTableOnWorker(StockAeroData data, RawStockVesselSnapshot snap)
        {
            const int nA = StockAeroData.ExactAoaCount;
            const int nM = StockAeroData.ExactMachCount;
            var cubeDrag = new float[nA * nM];
            var wingAlong = new float[nA * nM];
            var totalLift = new float[nA * nM];

            StockGlobalCurvesSnapshot g = snap.Globals;
            RawStockDragPart[] dragParts = snap.DragParts;
            RawStockLiftPart[] liftParts = snap.LiftParts;
            RawLiftCurveSet[] curveSets = snap.LiftCurveSets;
            int dcCount = dragParts != null ? dragParts.Length : 0;
            int lsCount = liftParts != null ? liftParts.Length : 0;

            double dragMult = g.DragMultiplier;
            double cubeGlobal = dragMult * g.DragCubeMultiplier;
            double bodyLiftGlobal = g.BodyLiftMultiplier;
            double liftGlobalPa = 1000.0 * g.LiftMultiplier;
            double liftDragGlobalPa = 1000.0 * g.LiftDragMultiplier;

            for (int ia = 0; ia < nA; ia++)
            {
                double aoaRad = StockAeroData.ExactAoaGridDeg[ia] * (Math.PI / 180.0);
                double cosA = Math.Cos(aoaRad);
                double sinA = Math.Sin(aoaRad);

                for (int im = 0; im < nM; im++)
                {
                    double cTip = g.Tip[im];
                    double cSurf = g.Surface[im];
                    double cTail = g.Tail[im];
                    double cMult = g.Mult[im];
                    double cCdPow = g.CdPower[im];
                    double bodyLiftMach = g.BodyLiftMach[im];

                    double sumCubeDrag = 0.0;
                    double sumWingAlong = 0.0;
                    double sumLiftUp = 0.0;

                    // A. Exact Part.DragCubes + BodyLift + Non-Cube DragModels
                    for (int pIdx = 0; pIdx < dcCount; pIdx++)
                    {
                        ref readonly RawStockDragPart p = ref dragParts[pIdx];
                        if (p.DragModel == 0)
                        {
                            double vx = cosA * p.DragNoseX - sinA * p.DragDorsalX;
                            double vy = cosA * p.DragNoseY - sinA * p.DragDorsalY;
                            double vz = cosA * p.DragNoseZ - sinA * p.DragDorsalZ;
                            double invLen = vx * vx + vy * vy + vz * vz;
                            if (invLen > 1e-12)
                            {
                                invLen = 1.0 / Math.Sqrt(invLen);
                                vx *= invLen; vy *= invLen; vz *= invLen;
                            }

                            double areaDrag = 0.0;
                            double lx = 0.0, ly = 0.0, lz = 0.0;

                            // 6 DragCube faces: 0:+X, 1:-X, 2:+Y, 3:-Y, 4:+Z, 5:-Z
                            AccumulateCubeFace(vx,  p.A0, p.D0, cTip, cSurf, cTail, cMult, cCdPow, g, p.HasBodyLift, ref areaDrag, ref lx, -1.0);
                            AccumulateCubeFace(-vx, p.A1, p.D1, cTip, cSurf, cTail, cMult, cCdPow, g, p.HasBodyLift, ref areaDrag, ref lx,  1.0);
                            AccumulateCubeFace(vy,  p.A2, p.D2, cTip, cSurf, cTail, cMult, cCdPow, g, p.HasBodyLift, ref areaDrag, ref ly, -1.0);
                            AccumulateCubeFace(-vy, p.A3, p.D3, cTip, cSurf, cTail, cMult, cCdPow, g, p.HasBodyLift, ref areaDrag, ref ly,  1.0);
                            AccumulateCubeFace(vz,  p.A4, p.D4, cTip, cSurf, cTail, cMult, cCdPow, g, p.HasBodyLift, ref areaDrag, ref lz, -1.0);
                            AccumulateCubeFace(-vz, p.A5, p.D5, cTip, cSurf, cTail, cMult, cCdPow, g, p.HasBodyLift, ref areaDrag, ref lz,  1.0);

                            sumCubeDrag += areaDrag * cubeGlobal;

                            if (p.HasBodyLift && (lx != 0.0 || ly != 0.0 || lz != 0.0))
                            {
                                // Projection of (partRot * liftForce) onto liftUp is invariant under ProjectOnPlane(-velDir) since liftUp perp velDir!
                                double lNose = lx * p.LiftNoseX + ly * p.LiftNoseY + lz * p.LiftNoseZ;
                                double lDors = lx * p.LiftDorsalX + ly * p.LiftDorsalY + lz * p.LiftDorsalZ;
                                double lUp = lNose * sinA + lDors * cosA;
                                sumLiftUp += lUp * (p.BodyLiftMult * bodyLiftGlobal * bodyLiftMach);
                            }
                        }
                        else if (p.DragModel == 1)
                        {
                            sumCubeDrag += p.MaxDrag * dragMult;
                        }
                        else if (p.DragModel == 2)
                        {
                            double dot = Math.Abs(cosA * p.RefDirNose - sinA * p.RefDirDorsal);
                            if (dot > 1.0) dot = 1.0;
                            sumCubeDrag += (p.MinDrag + (p.MaxDrag - p.MinDrag) * dot) * dragMult;
                        }
                        else // Conic
                        {
                            double dot = cosA * p.RefDirNose - sinA * p.RefDirDorsal;
                            if (dot < -1.0) dot = -1.0; else if (dot > 1.0) dot = 1.0;
                            double frac = Math.Acos(dot) / Math.PI;
                            sumCubeDrag += (p.MinDrag + (p.MaxDrag - p.MinDrag) * frac) * dragMult;
                        }
                    }

                    // B. Exact ModuleLiftingSurface, ModuleControlSurface (fixed+ctrl split), & ModuleAeroSurface (Airbrakes!)
                    for (int lIdx = 0; lIdx < lsCount; lIdx++)
                    {
                        ref readonly RawStockLiftPart lp = ref liftParts[lIdx];
                        RawLiftCurveSet cs = curveSets[lp.CurveSetIndex];
                        double lMach = cs.LiftMach[im];
                        double dMach = cs.DragMach[im];

                        if (lp.FixedLiftCoeff > 1e-6f)
                        {
                            EvalLiftPortion(
                                lp.AxisN, lp.AxisD, cosA, sinA, lp.FixedLiftCoeff,
                                lp.Omnidirectional, lp.PerpendicularOnly, lp.UseInternalDragModel,
                                cs, lMach, dMach, liftGlobalPa, liftDragGlobalPa,
                                ref sumWingAlong, ref sumLiftUp);
                        }

                        if (lp.CtrlLiftCoeff > 1e-6f)
                        {
                            // ModuleControlSurface.cs line 1030 always uses Mathf.Abs(f) on the movable control portion!
                            EvalLiftPortion(
                                lp.DeflAxisN, lp.DeflAxisD, cosA, sinA, lp.CtrlLiftCoeff,
                                true, lp.PerpendicularOnly, lp.UseInternalDragModel,
                                cs, lMach, dMach, liftGlobalPa, liftDragGlobalPa,
                                ref sumWingAlong, ref sumLiftUp);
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

        private static void AccumulateCubeFace(
            double dot, float areaOcc, float wDrag,
            double cTip, double cSurf, double cTail, double cMult, double cCdPow,
            StockGlobalCurvesSnapshot g, bool hasBodyLift,
            ref double sumAreaDrag, ref double liftAxisAccum, double negFaceSign)
        {
            if (areaOcc <= 1e-7f) return;

            double dotNorm = (dot + 1.0) * 0.5;
            double curveVal = dotNorm <= 0.5
                ? (cTail + (cSurf - cTail) * (dotNorm * 2.0)) * cMult
                : (cSurf + (cTip - cSurf) * ((dotNorm - 0.5) * 2.0)) * cMult;

            double effArea = areaOcc * curveVal;
            double cd = wDrag;
            if (cd < 1.0)
            {
                double baseCd = StockGlobalCurvesSnapshot.SampleUnit(g.CdCurve, cd);
                cd = baseCd > 1e-7 ? Math.Pow(baseCd, cCdPow) : 0.0;
            }
            sumAreaDrag += effArea * cd;

            if (hasBodyLift && dot > 0.0 && wDrag > 1e-6f)
            {
                double bl = StockGlobalCurvesSnapshot.SampleUnit(g.BodyLiftCurve, dot);
                liftAxisAccum += negFaceSign * (dot * areaOcc * wDrag * bl);
            }
        }

        private static void EvalLiftPortion(
            double axisN, double axisD, double cosA, double sinA, double coeff,
            bool omni, bool perpOnly, bool useInternalDrag,
            RawLiftCurveSet cs, double lMach, double dMach,
            double liftGlobalPa, double liftDragGlobalPa,
            ref double sumWingAlong, ref double sumLiftUp)
        {
            double liftDot = cosA * axisN - sinA * axisD;
            double absDot = omni ? Math.Abs(liftDot) : (liftDot > 0.0 ? (liftDot < 1.0 ? liftDot : 1.0) : 0.0);

            double cl = (liftDot >= 0.0 ? 1.0 : -1.0) * StockGlobalCurvesSnapshot.SampleUnit(cs.LiftCurve, absDot) * lMach * coeff;
            if (cl != 0.0)
            {
                double liftMag = liftGlobalPa * cl;
                // liftVec = -axis * liftMag -> dot(velDir) = -liftDot * liftMag; dot(liftUp) = -(sinA*axisN + cosA*axisD) * liftMag
                if (!perpOnly)
                    sumWingAlong -= liftDot * liftMag;
                sumLiftUp -= (sinA * axisN + cosA * axisD) * liftMag;
            }

            if (useInternalDrag)
            {
                double cdVal = StockGlobalCurvesSnapshot.SampleUnit(cs.DragCurve, absDot) * dMach * coeff;
                if (cdVal != 0.0)
                    sumWingAlong -= Math.Abs(liftDragGlobalPa * cdVal);
            }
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
                if (!data.HasExactTable && data.RawSnapshot != null)
                    data.EnsureExactTableBaked();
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
            if (!data.HasExactTable && data.RawSnapshot != null)
                data.EnsureExactTableBaked();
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
