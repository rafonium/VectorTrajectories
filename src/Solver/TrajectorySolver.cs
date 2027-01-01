using System;
using System.Diagnostics;
using System.Threading;
using UnityEngine;
using VectorTrajectories.Aero;
using VectorTrajectories.Core;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// Dedicated background-thread 3-DOF NASA FNPEG + Kepler trajectory solver & on-demand Multi-Orbit Deorbit Planner
    /// (0.00 ms main-thread physics!). Double-buffered swaps guarantee zero locks during rendering and 0 B/frame steady-state GC.
    /// </summary>
    public sealed class TrajectorySolver : IDisposable
    {
        private readonly FarAeroProvider _far;
        private readonly AeroPolarSolver _polarSolver = new AeroPolarSolver();
        private readonly DeorbitPlanner _deorbitPlanner = new DeorbitPlanner();

        private readonly TrajectoryBuffer _bufA = new TrajectoryBuffer();
        private readonly TrajectoryBuffer _bufB = new TrajectoryBuffer();
        private TrajectoryBuffer _published;
        private TrajectoryBuffer _working;

        private readonly DeorbitPlanResult _planA = new DeorbitPlanResult();
        private readonly DeorbitPlanResult _planB = new DeorbitPlanResult();
        private DeorbitPlanResult _publishedPlan;
        private DeorbitPlanResult _workingPlan;

        private readonly SolveRequest _pendingReq = new SolveRequest();
        private readonly SolveRequest _activeReq = new SolveRequest();
        private readonly DeorbitPlanRequest _pendingPlanReq = new DeorbitPlanRequest();
        private readonly DeorbitPlanRequest _activePlanReq = new DeorbitPlanRequest();

        private readonly object _reqLock = new object();
        private bool _hasPendingRequest;
        private bool _hasPendingPlanRequest;
        private volatile bool _isPlanningDeorbit;
        private volatile bool _hasNewResult;
        private volatile bool _stopRequested;

        private readonly AutoResetEvent _wakeEvent = new AutoResetEvent(false);
        private readonly Thread _workerThread;
        private readonly Stopwatch _sw = new Stopwatch();
        private int _totalErrors;
        private int _solveCounter;

        // Cached main-thread PQS terrain hit so steady impact coordinates require 0 PQS calls!
        private int _lastRefBodyIdx = -1;
        private double _lastRawImpLat;
        private double _lastRawImpLon;
        private double _lastRefGroundR;

        // Worker-thread warm start & online aero calibration bias (strictly worker-owned -> 0 locks, 0 GC!)
        private double _warmSigma0Rad = 0.78;
        private double _dragBias = 1.0;
        private double _liftBias = 1.0;

        public TrajectoryBuffer Published => _published;
        public DeorbitPlanResult PublishedPlan => _publishedPlan;
        public bool IsPlanningDeorbit => _isPlanningDeorbit;
        public bool HasNewResult => _hasNewResult;

        public TrajectorySolver(FarAeroProvider far)
        {
            _far = far;
            _published = _bufA;
            _working = _bufB;
            _publishedPlan = _planA;
            _workingPlan = _planB;
            _workerThread = new Thread(WorkerLoop)
            {
                Name = "VectorTrajectories_Solver",
                IsBackground = true,
                Priority = System.Threading.ThreadPriority.BelowNormal
            };
            _workerThread.Start();
        }

        /// <summary>
        /// Submits an updated main-thread solve snapshot without blocking (0 B GC).
        /// </summary>
        public void SubmitRequest(SolveRequest src)
        {
            lock (_reqLock)
            {
                CopyRequest(src, _pendingReq);
                _hasPendingRequest = true;
            }
            _wakeEvent.Set();
        }

        /// <summary>
        /// Submits an on-demand asynchronous Multi-Orbit Deorbit Plan computation (0.00 ms main-thread block!).
        /// </summary>
        public void SubmitDeorbitPlanRequest(DeorbitPlanRequest src)
        {
            lock (_reqLock)
            {
                CopyPlanRequest(src, _pendingPlanReq);
                _hasPendingPlanRequest = true;
                _isPlanningDeorbit = true;
            }
            _wakeEvent.Set();
        }

        public void ClearDeorbitPlan()
        {
            lock (_reqLock)
            {
                _hasPendingPlanRequest = false;
                _isPlanningDeorbit = false;
            }
            _workingPlan.Reset();
            DeorbitPlanResult prev = Interlocked.Exchange(ref _publishedPlan, _workingPlan);
            _workingPlan = prev;
        }

        /// <summary>
        /// Called on the main thread when HasNewResult is true to perform fast thread-safe PQS
        /// terrain bisection (< 0.02 ms) and atomically expose the finished buffer.
        /// </summary>
        public void ConsumeCompletedResult(CelestialBody activeBody)
        {
            if (!_hasNewResult) return;
            _hasNewResult = false;

            TrajectoryBuffer buf = _published;
            if (buf.NeedsTerrainRefine && !buf.TerrainRefined && activeBody != null &&
                buf.BodyIndex == activeBody.flightGlobalsIndex)
            {
                RefineTerrainImpactOnMainThread(buf, activeBody);
                buf.TerrainRefined = true;
            }
        }

        public void Dispose()
        {
            _stopRequested = true;
            _wakeEvent.Set();
            try
            {
                if (_workerThread != null && _workerThread.IsAlive)
                    _workerThread.Join(250);
            }
            catch { }
            _wakeEvent.Dispose();
        }

        private void WorkerLoop()
        {
            while (!_stopRequested)
            {
                _wakeEvent.WaitOne(200);
                if (_stopRequested) break;

                // Prioritize on-demand Deorbit Plan computation when user clicks COMPUTE PLAN!
                bool gotPlan = false;
                bool gotWork = false;
                lock (_reqLock)
                {
                    if (_hasPendingPlanRequest)
                    {
                        CopyPlanRequest(_pendingPlanReq, _activePlanReq);
                        _hasPendingPlanRequest = false;
                        gotPlan = true;
                    }
                    else if (_hasPendingRequest)
                    {
                        CopyRequest(_pendingReq, _activeReq);
                        _hasPendingRequest = false;
                        gotWork = true;
                    }
                }

                if (gotPlan)
                {
                    try
                    {
                        double db = _activePlanReq.Energy.EnableOnlineAeroBias ? _dragBias : 1.0;
                        double lb = _activePlanReq.Energy.EnableOnlineAeroBias ? _liftBias : 1.0;
                        _deorbitPlanner.Solve(_activePlanReq, _far, _polarSolver, db, lb, _workingPlan);
                        DeorbitPlanResult prevPlan = Interlocked.Exchange(ref _publishedPlan, _workingPlan);
                        _workingPlan = prevPlan;
                    }
                    catch
                    {
                        _totalErrors++;
                        _workingPlan.Reset();
                        _workingPlan.Status = DeorbitPlanStatus.Error;
                        _workingPlan.StatusSummary = "SOLVER EXCEPTION";
                        DeorbitPlanResult prevPlan = Interlocked.Exchange(ref _publishedPlan, _workingPlan);
                        _workingPlan = prevPlan;
                    }
                    finally
                    {
                        _isPlanningDeorbit = false;
                    }
                    continue;
                }

                if (!gotWork) continue;

                try
                {
                    _sw.Restart();
                    SolveInternal(_activeReq, _working);
                    _sw.Stop();
                    _working.SolveMs = _sw.Elapsed.TotalMilliseconds;
                    _working.ErrorCount = _totalErrors;

                    TrajectoryBuffer prevPublished = Interlocked.Exchange(ref _published, _working);
                    _working = prevPublished;
                    _hasNewResult = true;
                }
                catch
                {
                    _totalErrors++;
                }
            }
        }

        private void UpdateOnlineAeroBiasWorker(SolveRequest req, in OrbitalPatchSeed patch)
        {
            if (req.ResetAeroBias || !req.Energy.EnableOnlineAeroBias)
            {
                _dragBias = 1.0;
                _liftBias = 1.0;
                return;
            }

            if (!req.HasLiveAeroSample || req.StockData == null || req.VesselMassTonnes <= 1e-5)
                return;

            double fAlongVelKN, fLiftUpKN;
            if (req.UseFar && req.FarOffMainThread && req.FarSnapshot != null)
            {
                _far.EvaluateCanonicalDragLiftWorker(req, in patch, req.StockData, req.LiveAirSpeed, req.LiveAltitude, req.LiveAoARad, out fAlongVelKN, out fLiftUpKN);
                if (req.StockData.HasFlapWings)
                {
                    StockAeroProvider.EvaluateCanonicalStockWorker(req.StockData, req.LiveAirSpeed, req.LiveAltitude, req.LiveAoARad, flapsOnly: true, out double fv, out double fl);
                    fAlongVelKN += fv;
                    fLiftUpKN += fl;
                }
            }
            else
            {
                StockAeroProvider.EvaluateCanonicalStockWorker(req.StockData, req.LiveAirSpeed, req.LiveAltitude, req.LiveAoARad, flapsOnly: false, out fAlongVelKN, out fLiftUpKN);
            }

            double invMass = 1.0 / req.VesselMassTonnes;
            double modelDragAcc = -fAlongVelKN * invMass;
            double modelLiftAcc = Math.Abs(fLiftUpKN) * invMass;
            const double alpha = 0.085;

            if (modelDragAcc > 0.25)
            {
                double kD = Math.Max(0.55, Math.Min(1.65, req.LiveActualDragAcc / modelDragAcc));
                _dragBias = Math.Max(0.65, Math.Min(1.45, _dragBias + (kD - _dragBias) * alpha));
            }
            if (modelLiftAcc > 0.30 && req.LiveActualLiftAcc < 120.0)
            {
                double kL = Math.Max(0.55, Math.Min(1.65, req.LiveActualLiftAcc / modelLiftAcc));
                _liftBias = Math.Max(0.65, Math.Min(1.45, _liftBias + (kL - _liftBias) * alpha));
            }
        }

        private void SolveInternal(SolveRequest req, TrajectoryBuffer outBuf)
        {
            outBuf.Reset();
            outBuf.SolveSeq = ++_solveCounter;
            outBuf.CaptureUT = req.CaptureUT;
            req.StockData?.EnsureExactTableBaked();
            bool hasFlaps = req.StockData != null && req.StockData.HasFlapWings;
            bool exactStock = req.StockData != null && req.StockData.HasExactTable;
            outBuf.AeroModelName = req.UseFar
                ? (req.FarOffMainThread
                    ? (hasFlaps ? "FAR·Burst+Flaps" : "FAR·Burst")
                    : (hasFlaps ? "FAR+Flaps" : "FAR"))
                : (exactStock
                    ? (hasFlaps ? "Stock·1:1+Flaps" : "Stock·1:1")
                    : (hasFlaps ? "Stock+Flaps" : "Stock"));
            outBuf.IsFarBurst = req.UseFar && req.FarOffMainThread;

            if (req.PatchCount <= 0 || req.VesselMassTonnes <= 1e-6)
                return;

            // Update online aero calibration bias safely on worker thread (single-threaded FAR cache ownership!)
            UpdateOnlineAeroBiasWorker(req, in req.Patches[0]);
            double activeDragBias = req.Energy.EnableOnlineAeroBias ? _dragBias : 1.0;
            double activeLiftBias = req.Energy.EnableOnlineAeroBias ? _liftBias : 1.0;
            outBuf.AeroDragBias = activeDragBias;
            outBuf.AeroLiftBias = activeLiftBias;

            // Cached auto-polar characterization (0.000 ms on steady ticks!)
            if (req.Patches[0].Valid && req.Patches[0].HasAtmosphere)
            {
                outBuf.Polar = _polarSolver.GetOrCharacterize(
                    _far, req, in req.Patches[0], req.VesselMassTonnes,
                    req.Energy.VehicleClass, req.Energy.MaxAoADeg);
            }

            double invMass = 1.0 / req.VesselMassTonnes;
            bool hasCarryState = false;
            bool pendingRibbonBreak = false;
            Vector3d carryPos = Vector3d.zero;
            Vector3d carryVel = Vector3d.zero;
            double carryUT = req.CaptureUT;

            for (int pIdx = 0; pIdx < req.PatchCount; pIdx++)
            {
                OrbitalPatchSeed patch = req.Patches[pIdx];
                if (!patch.Valid) break;

                outBuf.BodyIndex = patch.BodyIndex;

                Vector3d curPos = hasCarryState ? carryPos : patch.StartPos;
                Vector3d curVel = hasCarryState ? carryVel : (patch.StartVel + patch.ManeuverDeltaV);
                double curUT = hasCarryState ? carryUT : patch.StartUT;
                hasCarryState = false;

                KeplerMath.Elements kep = KeplerMath.ComputeElements(curPos, curVel, curUT, patch.GravParam);
                if (!kep.Valid) break;

                double patchEndUT = patch.EndUT;
                if (patchEndUT <= curUT + 0.1)
                {
                    double horizon = !double.IsInfinity(kep.Period) ? kep.Period : 86400.0;
                    patchEndUT = curUT + Math.Min(horizon, 86400.0 * 7.0);
                }

                double atmoRadius = patch.HasAtmosphere
                    ? patch.BodyRadius + patch.AtmoDepth
                    : patch.BodyRadius + Math.Max(1000.0, patch.MaxTerrainAlt);

                double rStart = curPos.magnitude;
                bool startsInside = rStart <= atmoRadius;
                double entryUT = curUT;
                bool hitsLimit = startsInside;

                if (!startsInside && kep.PeriapsisRadius < atmoRadius)
                {
                    double searchEnd = patchEndUT;
                    if (kep.TimeToPeriapsis > 0.0)
                        searchEnd = Math.Min(patchEndUT, curUT + kep.TimeToPeriapsis + 1.0);
                    hitsLimit = KeplerMath.FindRadiusCrossingDown(in kep, curUT, searchEnd, atmoRadius, out entryUT);
                }

                // 1. Sample vacuum segment [curUT -> hitsLimit ? entryUT : patchEndUT]
                //    Skip multi-orbit pre-maneuver parking coast so distant nodes never produce spiderweb chords!
                double vacEnd = hitsLimit ? entryUT : patchEndUT;
                double vacSpan = vacEnd - curUT;
                bool hasFinitePeriod = !double.IsInfinity(kep.Period) && kep.Period > 10.0;
                bool skipPreCoast = patch.IsPreManeuverCoast && !hitsLimit;
                bool skipLongNodeCoast = patch.HasNextNode && !hitsLimit && hasFinitePeriod && vacSpan > kep.Period * 1.25;

                if (skipPreCoast || skipLongNodeCoast)
                {
                    if (outBuf.PointCount > 0) pendingRibbonBreak = true;
                }
                else if (vacSpan > 0.1)
                {
                    double drawEnd = vacEnd;
                    if (!hitsLimit && hasFinitePeriod && vacSpan > kep.Period * 1.15)
                        drawEnd = curUT + kep.Period * 1.05;
                    double drawSpan = drawEnd - curUT;
                    double orbFrac = hasFinitePeriod ? (drawSpan / kep.Period) : 1.0;
                    int segs = Math.Max(24, Math.Min(160, (int)Math.Ceiling(orbFrac * 64.0)));
                    SampleKeplerArc(in kep, in patch, curUT, drawEnd, req.CaptureUT, outBuf, segs, pendingRibbonBreak);
                    pendingRibbonBreak = false;
                }

                if (!hitsLimit)
                    continue;

                // 2. Airless body impact (vacuum descent to terrain)
                if (!patch.HasAtmosphere)
                {
                    double minRad = Math.Max(100.0, patch.BodyRadius - 2000.0);
                    double searchEnd = kep.TimeToPeriapsis > 0.0 ? Math.Min(patchEndUT, curUT + kep.TimeToPeriapsis + 1.0) : patchEndUT;
                    double surfaceEndUT = searchEnd;
                    KeplerMath.FindRadiusCrossingDown(in kep, entryUT, searchEnd, minRad, out surfaceEndUT);

                    RecordVacuumTerrainTail(in kep, in patch, entryUT, surfaceEndUT, req.CaptureUT, outBuf);
                    outBuf.IsAtmosphericImpact = false;
                    return;
                }

                // 3. Atmospheric entry: Auto-Polar + Full 3-DOF NASA FNPEG + S-turn Adaptive RK4!
                outBuf.HasAtmoEntry = true;
                outBuf.AtmoEntryUT = entryUT;
                if (!startsInside)
                {
                    if (!KeplerMath.Propagate(in kep, entryUT - curUT, out curPos, out curVel))
                        return;
                    curUT = entryUT;
                }

                AeroPolarSummary polar = _polarSolver.GetOrCharacterize(
                    _far, req, in patch, req.VesselMassTonnes,
                    req.Energy.VehicleClass, req.Energy.MaxAoADeg);
                outBuf.Polar = polar;

                bool hasTgtThisBody = req.HasTargetOnBody && req.TargetBodyIndex == patch.BodyIndex;
                QuatD invBodyRot = QuatD.Inverse(patch.BodyRotAtCapture);
                Vector3d refLocalPos = QuatD.Rotate(invBodyRot, RotateToBodyFixed(in patch, curPos, curUT, req.CaptureUT));
                Vector3d refAirVel = curVel - Vector3d.Cross(patch.BodyAngularVel, curPos);
                Vector3d refLocalVel = QuatD.Rotate(invBodyRot, RotateToBodyFixed(in patch, refAirVel, curUT, req.CaptureUT));

                double sigma0Rad = 0.0;
                double sigmaFRad = 0.0;
                double aoaTrimDeg = 0.0;
                double corrMarginPct = 50.0;
                bool enableSTurns = false;

                double atmoEndUT = patch.HasNextNode ? patchEndUT : Math.Max(patchEndUT, curUT + 7200.0);

                if (req.Energy.Enabled || req.BankGuidanceEnabled)
                {
                    double maxBankRad = Math.Max(0.0, Math.Min(Math.PI * 0.97, req.Energy.MaxBankRad > 0.01 ? req.Energy.MaxBankRad : req.MaxBankRad));
                    if (req.SolveOptimalBank && hasTgtThisBody)
                    {
                        EntryPropagator.FnpegSolution fnpeg = EntryPropagator.SolveFnpeg(
                            _far, req, in patch, in polar, curPos, curVel, curUT, atmoEndUT, invMass,
                            invBodyRot, refLocalPos, refLocalVel, activeDragBias, activeLiftBias, ref _warmSigma0Rad);
                        sigma0Rad = fnpeg.Sigma0Rad;
                        sigmaFRad = fnpeg.SigmaFRad;
                        aoaTrimDeg = fnpeg.AoATrimDeg;
                        corrMarginPct = fnpeg.CorridorMarginPct;
                        enableSTurns = true;
                    }
                    else
                    {
                        sigma0Rad = Math.Acos(Math.Max(-1.0, Math.Min(1.0, req.FixedBankCos)));
                        sigmaFRad = EntryPropagator.ComputeTerminalBankRad(maxBankRad);
                        enableSTurns = false;
                    }
                }

                EntryPropagator.TrialResult full = EntryPropagator.SimulateTrial(
                    _far, req, in patch, in polar, curPos, curVel, curUT, atmoEndUT, invMass,
                    invBodyRot, refLocalPos, refLocalVel, sigma0Rad, sigmaFRad, aoaTrimDeg,
                    enableSTurns: enableSTurns,
                    forcedSign: req.Energy.InitialBankSign,
                    dragBias: activeDragBias,
                    liftBias: activeLiftBias,
                    outBuf: outBuf,
                    previewPts: null, previewCap: 0, out _);

                outBuf.PeakHeatNorm = full.PeakHeatNorm;
                outBuf.PathConstraintActive = full.PathConstrained;
                outBuf.CorridorMarginPct = corrMarginPct;
                outBuf.SolvedAoATrimDeg = aoaTrimDeg;

                // Evaluate current/entry commanded AoA for HUD display
                double curAlt = Math.Max(0.0, curPos.magnitude - patch.BodyRadius);
                double curSos = req.StockData != null ? Math.Max(50.0, req.StockData.SampleSpeedOfSound(curAlt)) : 300.0;
                double curMach = refAirVel.magnitude / curSos;
                double cmdAoARad = req.Energy.UseAutoAoASchedule
                    ? AeroPolarSolver.EvaluateScheduledAoARad(req.Energy.VehicleClass, curMach, req.Energy.MaxAoADeg, polar.BestLdAoADeg, aoaTrimDeg)
                    : DescentProfileState.EvaluateAoA(curAlt, patch.AtmoDepth, curPos, refAirVel, in req.Entry, in req.High, in req.Low, in req.Final);
                outBuf.CommandedAoADeg = cmdAoARad * (180.0 / Math.PI);

                if (req.Energy.Enabled || req.BankGuidanceEnabled)
                {
                    outBuf.HasSolvedBank = true;
                    outBuf.SolvedBankDeg = sigma0Rad * (180.0 / Math.PI);
                    outBuf.SolvedBankFDeg = sigmaFRad * (180.0 / Math.PI);
                }

                if (full.Impacted)
                {
                    if (hasTgtThisBody)
                    {
                        outBuf.DownrangeErrMeters = full.DownrangeErrMeters;
                        outBuf.CrossrangeErrMeters = full.CrossrangeErrMeters;
                    }
                    return;
                }

                // ONLY propagate a post-aerobrake vacuum orbit if the vessel ACTUALLY skipped back above the atmosphere!
                // Never run Kepler on a slow in-atmosphere glider (ecc -> 1 singularity shoots cyan rays to infinity!).
                if (full.SkippedOut && full.EndAlt >= patch.AtmoDepth * 0.95)
                {
                    KeplerMath.Elements postKep = KeplerMath.ComputeElements(full.ExitPos, full.ExitVel, full.EndUT, patch.GravParam);
                    if (postKep.Valid && postKep.Eccentricity < 0.995 && postKep.ApoapsisRadius > atmoRadius + 1000.0)
                    {
                        double postSpan = !double.IsInfinity(postKep.Period)
                            ? Math.Min(postKep.Period, 86400.0 * 3.0)
                            : 7200.0;
                        SampleKeplerArc(in postKep, in patch, full.EndUT, full.EndUT + postSpan, req.CaptureUT, outBuf, 64, false);
                    }
                }
                return;
            }
        }

        public static void ComputeSphericalDownCross(
            double bodyRadius,
            Vector3d refLocalPos,
            Vector3d refLocalVel,
            Vector3d impLocalPos,
            Vector3d tgtLocalPos,
            out double downrangeErrMeters,
            out double crossrangeErrMeters)
        {
            downrangeErrMeters = 0.0;
            crossrangeErrMeters = 0.0;
            double rRef = refLocalPos.magnitude;
            double rImp = impLocalPos.magnitude;
            double rTgt = tgtLocalPos.magnitude;
            if (rRef < 1.0 || rImp < 1.0 || rTgt < 1.0) return;

            Vector3d p0 = refLocalPos / rRef;
            Vector3d pi = impLocalPos / rImp;
            Vector3d pt = tgtLocalPos / rTgt;

            Vector3d vh = refLocalVel - p0 * Vector3d.Dot(p0, refLocalVel);
            bool hasVel = vh.sqrMagnitude > 1.0;

            Vector3d fRaw = pt - p0 * Vector3d.Dot(p0, pt);
            double fSq = fRaw.sqrMagnitude;
            Vector3d fwd;
            if (fSq > 1e-10)
            {
                fwd = fRaw / Math.Sqrt(fSq);
                if (hasVel && Vector3d.Dot(fwd, vh) < 0.0)
                    fwd = vh.normalized;
            }
            else if (hasVel)
            {
                fwd = vh.normalized;
            }
            else return;

            // Unity left-handed: Cross(forward, up) = LEFT of track
            Vector3d left = Vector3d.Cross(fwd, p0);
            double lSq = left.sqrMagnitude;
            if (lSq < 1e-10) return;
            left /= Math.Sqrt(lSq);

            double thetaImp = Math.Atan2(Vector3d.Dot(pi, fwd), Vector3d.Dot(pi, p0));
            double thetaTgt = Math.Atan2(Vector3d.Dot(pt, fwd), Vector3d.Dot(pt, p0));
            double dTheta = thetaImp - thetaTgt;
            while (dTheta > Math.PI) dTheta -= 2.0 * Math.PI;
            while (dTheta < -Math.PI) dTheta += 2.0 * Math.PI;
            downrangeErrMeters = bodyRadius * dTheta;

            double sinCrossImp = Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(pi, left)));
            double sinCrossTgt = Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(pt, left)));
            crossrangeErrMeters = bodyRadius * (Math.Asin(sinCrossImp) - Math.Asin(sinCrossTgt));
        }

        private static void SampleKeplerArc(
            in KeplerMath.Elements kep,
            in OrbitalPatchSeed patch,
            double tStart,
            double tEnd,
            double captureUT,
            TrajectoryBuffer outBuf,
            int segments,
            bool breakBeforeFirst = false)
        {
            double span = tEnd - tStart;
            if (span <= 0.05) return;
            bool needBreak = breakBeforeFirst;
            for (int i = 0; i <= segments; i++)
            {
                double t = tStart + span * (i / (double)segments);
                if (!KeplerMath.Propagate(in kep, t - kep.T0, out Vector3d r, out Vector3d v))
                    continue;
                AppendPoint(outBuf, in patch, r, v, t, captureUT, 0f, false, needBreak);
                needBreak = false;
            }
        }

        private static void RecordVacuumTerrainTail(
            in KeplerMath.Elements kep,
            in OrbitalPatchSeed patch,
            double entryUT,
            double endUT,
            double captureUT,
            TrajectoryBuffer outBuf)
        {
            const int samples = 24;
            double span = Math.Max(0.1, endUT - entryUT);
            for (int i = 0; i <= samples; i++)
            {
                double t = entryUT + span * (i / (double)samples);
                if (!KeplerMath.Propagate(in kep, t - kep.T0, out Vector3d r, out Vector3d v))
                    continue;
                AppendTerrainTail(outBuf, in patch, r, v, t, captureUT, 0f, false);
                if (i == samples)
                {
                    AppendPoint(outBuf, in patch, r, v, t, captureUT, 0f, false);
                    RecordImpactFromState(in patch, r, v, t, captureUT, 0f, false, outBuf);
                }
            }
            outBuf.NeedsTerrainRefine = outBuf.TerrainTailCount >= 2;
        }

        private static void AppendPoint(
            TrajectoryBuffer buf, in OrbitalPatchSeed patch,
            Vector3d relPos, Vector3d orbVel, double ut, double captureUT, float gLoad, bool isAtmo, bool breakBefore = false)
        {
            if (buf.PointCount >= TrajectoryBuffer.MaxPoints) return;
            Vector3d bodyFixed = RotateToBodyFixed(in patch, relPos, ut, captureUT);
            buf.Points[buf.PointCount++] = new TrajectorySample
            {
                InertialRelPos = relPos,
                BodyFixedRelPos = bodyFixed,
                OrbitalVelocity = orbVel,
                UT = ut,
                GLoad = gLoad,
                IsAtmospheric = isAtmo,
                BreakRibbonBefore = breakBefore
            };
        }

        private static void AppendTerrainTail(
            TrajectoryBuffer buf, in OrbitalPatchSeed patch,
            Vector3d relPos, Vector3d orbVel, double ut, double captureUT, float gLoad, bool isAtmo)
        {
            if (buf.TerrainTailCount >= TrajectoryBuffer.MaxTerrainBracketPoints)
            {
                Array.Copy(buf.TerrainTail, 1, buf.TerrainTail, 0, TrajectoryBuffer.MaxTerrainBracketPoints - 1);
                buf.TerrainTailCount = TrajectoryBuffer.MaxTerrainBracketPoints - 1;
            }
            buf.TerrainTail[buf.TerrainTailCount++] = new TrajectorySample
            {
                InertialRelPos = relPos,
                BodyFixedRelPos = RotateToBodyFixed(in patch, relPos, ut, captureUT),
                OrbitalVelocity = orbVel,
                UT = ut,
                GLoad = gLoad,
                IsAtmospheric = isAtmo
            };
        }

        private static void RecordImpactFromState(
            in OrbitalPatchSeed patch, Vector3d rawRelPos, Vector3d orbVel, double ut, double captureUT,
            float maxG, bool isAtmo, TrajectoryBuffer outBuf)
        {
            Vector3d bodyFixed = RotateToBodyFixed(in patch, rawRelPos, ut, captureUT);
            Vector3d bodyLocal = QuatD.Rotate(QuatD.Inverse(patch.BodyRotAtCapture), bodyFixed);

            outBuf.HasImpact = true;
            outBuf.IsAtmosphericImpact = isAtmo;
            outBuf.ImpactUT = ut;
            outBuf.RawImpactRelPos = rawRelPos;
            outBuf.ImpactBodyFixedRelPos = bodyFixed;
            outBuf.ImpactBodyLocalPos = bodyLocal;
            outBuf.ImpactOrbitalVel = orbVel;
            outBuf.MaxGForce = maxG;

            double r = bodyLocal.magnitude;
            outBuf.ImpactAlt = r - patch.BodyRadius;
            if (r > 1e-3)
            {
                outBuf.ImpactLat = Math.Asin(Math.Max(-1.0, Math.Min(1.0, bodyLocal.y / r))) * (180.0 / Math.PI);
                outBuf.ImpactLon = Math.Atan2(bodyLocal.z, bodyLocal.x) * (180.0 / Math.PI);
            }

            Vector3d surfVel = orbVel - Vector3d.Cross(patch.BodyAngularVel, rawRelPos);
            Vector3d up = rawRelPos.normalized;
            double vDot = Vector3d.Dot(surfVel, up);
            outBuf.ImpactVertSpeed = -vDot;
            outBuf.ImpactHorizSpeed = (surfVel - up * vDot).magnitude;
        }

        private void RefineTerrainImpactOnMainThread(TrajectoryBuffer buf, CelestialBody body)
        {
            if (body.pqsController == null || buf.TerrainTailCount < 2)
                return;

            try
            {
                double rawLat = buf.ImpactLat;
                double rawLon = buf.ImpactLon;
                int n = buf.TerrainTailCount;

                if (buf.HasImpact && _lastRefBodyIdx == body.flightGlobalsIndex &&
                    Math.Abs(rawLat - _lastRawImpLat) < 0.004 &&
                    Math.Abs(rawLon - _lastRawImpLon) < 0.004 &&
                    _lastRefGroundR > 100.0)
                {
                    int cHit = -1;
                    for (int i = 1; i < n; i++)
                    {
                        if (buf.TerrainTail[i].BodyFixedRelPos.magnitude <= _lastRefGroundR)
                        {
                            cHit = i;
                            break;
                        }
                    }

                    if (cHit >= 1)
                    {
                        TrajectorySample cs0 = buf.TerrainTail[cHit - 1];
                        TrajectorySample cs1 = buf.TerrainTail[cHit];
                        double r0 = cs0.BodyFixedRelPos.magnitude;
                        double r1 = cs1.BodyFixedRelPos.magnitude;
                        double ct = Math.Max(0.0, Math.Min(1.0, (r0 - _lastRefGroundR) / Math.Max(1e-6, r0 - r1)));
                        CommitRefinedImpact(buf, body, cs0, cs1, ct);
                        return;
                    }
                    UpdateLatLonFromBody(buf, body);
                    return;
                }

                double lastGroundR = QuerySurfaceRadius(body, buf.TerrainTail[n - 1].BodyFixedRelPos);
                if (buf.TerrainTail[n - 1].BodyFixedRelPos.magnitude > lastGroundR)
                {
                    _lastRefBodyIdx = body.flightGlobalsIndex;
                    _lastRawImpLat = rawLat;
                    _lastRawImpLon = rawLon;
                    _lastRefGroundR = lastGroundR;
                    if (!buf.HasImpact) return;
                    UpdateLatLonFromBody(buf, body);
                    return;
                }

                int bLo = 0;
                int bHi = n - 1;
                double hiGroundR = lastGroundR;
                while (bHi - bLo > 1)
                {
                    int mid = (bLo + bHi) >> 1;
                    TrajectorySample sm = buf.TerrainTail[mid];
                    double gR = QuerySurfaceRadius(body, sm.BodyFixedRelPos);
                    if (sm.BodyFixedRelPos.magnitude <= gR)
                    {
                        bHi = mid;
                        hiGroundR = gR;
                    }
                    else
                    {
                        bLo = mid;
                    }
                }

                TrajectorySample s0 = buf.TerrainTail[bLo];
                TrajectorySample s1 = buf.TerrainTail[bHi];

                double lo = 0.0, hi = 1.0;
                double finalGroundR = hiGroundR;
                for (int iter = 0; iter < 5; iter++)
                {
                    double mid = (lo + hi) * 0.5;
                    Vector3d pMid = s0.BodyFixedRelPos + (s1.BodyFixedRelPos - s0.BodyFixedRelPos) * mid;
                    double groundR = QuerySurfaceRadius(body, pMid);
                    finalGroundR = groundR;
                    if (pMid.magnitude <= groundR) hi = mid;
                    else lo = mid;
                }

                double t = (lo + hi) * 0.5;
                CommitRefinedImpact(buf, body, s0, s1, t);

                _lastRefBodyIdx = body.flightGlobalsIndex;
                _lastRawImpLat = rawLat;
                _lastRawImpLon = rawLon;
                _lastRefGroundR = finalGroundR;
            }
            catch { }
        }

        private static void CommitRefinedImpact(TrajectoryBuffer buf, CelestialBody body, in TrajectorySample s0, in TrajectorySample s1, double t)
        {
            Vector3d impFixed = s0.BodyFixedRelPos + (s1.BodyFixedRelPos - s0.BodyFixedRelPos) * t;
            Vector3d impRaw = s0.InertialRelPos + (s1.InertialRelPos - s0.InertialRelPos) * t;
            Vector3d impVel = s0.OrbitalVelocity + (s1.OrbitalVelocity - s0.OrbitalVelocity) * t;
            double impUT = s0.UT + (s1.UT - s0.UT) * t;

            buf.HasImpact = true;
            buf.ImpactUT = impUT;
            buf.RawImpactRelPos = impRaw;
            buf.ImpactBodyFixedRelPos = impFixed;
            buf.ImpactBodyLocalPos = body.transform.InverseTransformDirection(impFixed);
            buf.ImpactOrbitalVel = impVel;

            while (buf.PointCount > 1 && buf.Points[buf.PointCount - 1].UT > impUT)
                buf.PointCount--;
            if (buf.PointCount < TrajectoryBuffer.MaxPoints)
            {
                buf.Points[buf.PointCount++] = new TrajectorySample
                {
                    InertialRelPos = impRaw,
                    BodyFixedRelPos = impFixed,
                    OrbitalVelocity = impVel,
                    UT = impUT,
                    GLoad = s1.GLoad,
                    IsAtmospheric = s1.IsAtmospheric
                };
            }

            UpdateLatLonFromBody(buf, body);

            Vector3d surfVel = impVel - body.getRFrmVel(body.position + impRaw);
            Vector3d up = impRaw.normalized;
            double vDot = Vector3d.Dot(surfVel, up);
            buf.ImpactVertSpeed = -vDot;
            buf.ImpactHorizSpeed = (surfVel - up * vDot).magnitude;
        }

        private static void UpdateLatLonFromBody(TrajectoryBuffer buf, CelestialBody body)
        {
            Vector3d worldPt = buf.ImpactBodyFixedRelPos + body.position;
            body.GetLatLonAlt(worldPt, out double lat, out double lon, out double alt);
            buf.ImpactLat = lat;
            buf.ImpactLon = lon;
            buf.ImpactAlt = alt;
        }

        public static double QuerySurfaceRadius(CelestialBody body, Vector3d bodyFixedRelPos)
        {
            if (body.pqsController == null) return body.Radius;
            Vector3d worldPt = bodyFixedRelPos + body.position;
            double lat = body.GetLatitude(worldPt, false) * (Math.PI / 180.0);
            double lon = body.GetLongitude(worldPt, false) * (Math.PI / 180.0);
            Vector3d radial = new Vector3d(Math.Cos(lat) * Math.Cos(lon), Math.Sin(lat), Math.Cos(lat) * Math.Sin(lon));
            double surfH = body.pqsController.GetSurfaceHeight(radial);
            return body.ocean ? Math.Max(surfH, body.Radius) : surfH;
        }

        public static Vector3d RotateToBodyFixed(in OrbitalPatchSeed patch, Vector3d inertialRelPos, double ut, double captureUT)
        {
            double omegaMag = patch.BodyAngularVel.magnitude;
            if (omegaMag < 1e-12) return inertialRelPos;
            double angle = -(ut - captureUT) * omegaMag;
            return QuatD.Rotate(QuatD.AngleAxis(angle, patch.BodyAngularVel / omegaMag), inertialRelPos);
        }

        private static void CopyRequest(SolveRequest src, SolveRequest dst)
        {
            dst.PatchCount = src.PatchCount;
            for (int i = 0; i < src.PatchCount; i++)
                dst.Patches[i] = src.Patches[i];
            dst.CaptureUT = src.CaptureUT;
            dst.VesselMassTonnes = src.VesselMassTonnes;
            dst.IntegrationStepSize = src.IntegrationStepSize;
            dst.UseCache = src.UseCache;
            dst.BodyFixedMode = src.BodyFixedMode;
            dst.DisplayComplete = src.DisplayComplete;
            dst.Entry = src.Entry;
            dst.High = src.High;
            dst.Low = src.Low;
            dst.Final = src.Final;
            dst.FarSnapshot = src.FarSnapshot;
            dst.FarSnapshotVersion = src.FarSnapshotVersion;
            dst.CapRefNose = src.CapRefNose;
            dst.CapRefDorsal = src.CapRefDorsal;
            dst.CapRefRight = src.CapRefRight;
            dst.UseFar = src.UseFar;
            dst.FarOffMainThread = src.FarOffMainThread;
            dst.StockData = src.StockData;
            dst.BankGuidanceEnabled = src.BankGuidanceEnabled;
            dst.SolveOptimalBank = src.SolveOptimalBank;
            dst.MaxBankRad = src.MaxBankRad;
            dst.FixedBankCos = src.FixedBankCos;
            dst.InvertLift = src.InvertLift;
            dst.TerminalCutoffMach = src.TerminalCutoffMach;
            dst.HasTargetOnBody = src.HasTargetOnBody;
            dst.TargetBodyIndex = src.TargetBodyIndex;
            dst.TargetBodyLocalPos = src.TargetBodyLocalPos;
            dst.Energy = src.Energy;
            dst.HasLiveAeroSample = src.HasLiveAeroSample;
            dst.ResetAeroBias = src.ResetAeroBias;
            dst.LiveActualDragAcc = src.LiveActualDragAcc;
            dst.LiveActualLiftAcc = src.LiveActualLiftAcc;
            dst.LiveAirSpeed = src.LiveAirSpeed;
            dst.LiveAltitude = src.LiveAltitude;
            dst.LiveAoARad = src.LiveAoARad;
            dst.StockAeroSignature = src.StockAeroSignature;
        }

        private static void CopyPlanRequest(DeorbitPlanRequest src, DeorbitPlanRequest dst)
        {
            dst.Valid = src.Valid;
            dst.RequestId = src.RequestId;
            dst.OrbitPatch = src.OrbitPatch;
            dst.CaptureUT = src.CaptureUT;
            dst.VesselMassTonnes = src.VesselMassTonnes;
            dst.ActiveStageIspVac = src.ActiveStageIspVac;
            dst.AvailableDv = src.AvailableDv;
            dst.BudgetDv = src.BudgetDv;
            dst.DvMode = src.DvMode;
            dst.SearchMode = src.SearchMode;
            dst.MaxOrbitsToScan = src.MaxOrbitsToScan;
            dst.ForcedOrbitIndex = src.ForcedOrbitIndex;
            dst.MaxNodes = src.MaxNodes;
            dst.Energy = src.Energy;
            dst.Entry = src.Entry;
            dst.High = src.High;
            dst.Low = src.Low;
            dst.Final = src.Final;
            dst.TargetBodyLocalPos = src.TargetBodyLocalPos;
            dst.TargetLatDeg = src.TargetLatDeg;
            dst.TargetLonDeg = src.TargetLonDeg;
            dst.FarSnapshot = src.FarSnapshot;
            dst.FarSnapshotVersion = src.FarSnapshotVersion;
            dst.CapRefNose = src.CapRefNose;
            dst.CapRefDorsal = src.CapRefDorsal;
            dst.CapRefRight = src.CapRefRight;
            dst.UseFar = src.UseFar;
            dst.FarOffMainThread = src.FarOffMainThread;
            dst.StockData = src.StockData;
            dst.StockAeroSignature = src.StockAeroSignature;
        }
    }
}
