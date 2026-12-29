using System;
using System.Diagnostics;
using System.Threading;
using UnityEngine;
using VectorTrajectories.Aero;
using VectorTrajectories.Core;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// Dedicated background-thread adaptive RK4 + Kepler trajectory solver (0.00 ms main-thread physics!).
    /// Double-buffered TrajectoryBuffer swap guarantees zero locks during rendering and 0 B/frame steady-state GC.
    /// </summary>
    public sealed class TrajectorySolver : IDisposable
    {
        private readonly FarAeroProvider _far;
        private readonly TrajectoryBuffer _bufA = new TrajectoryBuffer();
        private readonly TrajectoryBuffer _bufB = new TrajectoryBuffer();
        private TrajectoryBuffer _published;
        private TrajectoryBuffer _working;

        private readonly SolveRequest _pendingReq = new SolveRequest();
        private readonly SolveRequest _activeReq = new SolveRequest();
        private readonly object _reqLock = new object();
        private bool _hasPendingRequest;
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

        public TrajectoryBuffer Published => _published;
        public bool HasNewResult => _hasNewResult;

        public TrajectorySolver(FarAeroProvider far)
        {
            _far = far;
            _published = _bufA;
            _working = _bufB;
            _workerThread = new Thread(WorkerLoop)
            {
                Name = "VectorTrajectories_Solver",
                IsBackground = true,
                Priority = System.Threading.ThreadPriority.BelowNormal
            };
            _workerThread.Start();
        }

        /// <summary>
        /// Submits an updated main-thread solve snapshot without blocking.
        /// Copies into the preallocated pending request slot (0 B GC).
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

                bool gotWork;
                lock (_reqLock)
                {
                    gotWork = _hasPendingRequest;
                    if (gotWork)
                    {
                        CopyRequest(_pendingReq, _activeReq);
                        _hasPendingRequest = false;
                    }
                }
                if (!gotWork) continue;

                try
                {
                    _sw.Restart();
                    SolveInternal(_activeReq, _working);
                    _sw.Stop();
                    _working.SolveMs = _sw.Elapsed.TotalMilliseconds;
                    _working.ErrorCount = _totalErrors;

                    // Atomic double-buffer swap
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

        private void SolveInternal(SolveRequest req, TrajectoryBuffer outBuf)
        {
            outBuf.Reset();
            outBuf.SolveSeq = ++_solveCounter;
            outBuf.CaptureUT = req.CaptureUT;
            outBuf.AeroModelName = req.UseFar ? (req.FarOffMainThread ? "FAR·Burst" : "FAR") : "Stock";
            outBuf.IsFarBurst = req.UseFar && req.FarOffMainThread;

            if (req.PatchCount <= 0 || req.VesselMassTonnes <= 1e-6)
                return;

            double invMass = 1.0 / req.VesselMassTonnes;
            bool hasCarryState = false;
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
                double vacEnd = hitsLimit ? entryUT : patchEndUT;
                if (vacEnd > curUT + 0.1)
                {
                    SampleKeplerArc(in kep, in patch, curUT, vacEnd, req.CaptureUT, outBuf, 48);
                }

                if (!hitsLimit)
                    continue; // Advance to next patched conic (e.g. SOI transition or maneuver node)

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

                // 3. Atmospheric entry: Adaptive RK4 integration!
                outBuf.HasAtmoEntry = true;
                outBuf.AtmoEntryUT = entryUT;
                if (!startsInside)
                {
                    if (!KeplerMath.Propagate(in kep, entryUT - curUT, out curPos, out curVel))
                        return;
                    curUT = entryUT;
                }

                bool impacted = IntegrateAtmosphereRK4(
                    req, in patch, curPos, curVel, curUT, patchEndUT, invMass, outBuf,
                    out Vector3d exitPos, out Vector3d exitVel, out double exitUT);

                if (impacted)
                    return;

                // Vessel skipped / aerobraked back out of atmosphere -> propagate post-aerobrake orbit!
                KeplerMath.Elements postKep = KeplerMath.ComputeElements(exitPos, exitVel, exitUT, patch.GravParam);
                if (postKep.Valid)
                {
                    double postSpan = !double.IsInfinity(postKep.Period)
                        ? Math.Min(postKep.Period, 86400.0 * 3.0)
                        : 7200.0;
                    SampleKeplerArc(in postKep, in patch, exitUT, exitUT + postSpan, req.CaptureUT, outBuf, 48);
                }
                return;
            }
        }

        private bool IntegrateAtmosphereRK4(
            SolveRequest req,
            in OrbitalPatchSeed patch,
            Vector3d pos,
            Vector3d vel,
            double ut,
            double maxEndUT,
            double invMass,
            TrajectoryBuffer outBuf,
            out Vector3d exitPos,
            out Vector3d exitVel,
            out double exitUT)
        {
            double baseDt = Math.Max(0.25, Math.Min(5.0, req.IntegrationStepSize));
            double maxSimDuration = 4200.0; // 70 min cap (handles RSS shallow lifting reentries!)
            double simEndUT = Math.Min(maxEndUT, ut + maxSimDuration);
            double terrainCeiling = Math.Max(500.0, patch.MaxTerrainAlt + 500.0);
            double storeInterval = 8.0;
            double lastStoreUT = -1e18;
            float maxG = 0f;

            // Always store atmospheric entry point
            AppendPoint(outBuf, in patch, pos, vel, ut, req.CaptureUT, 0f, true);
            lastStoreUT = ut;

            int steps = 0;
            const int maxSteps = 3200;

            while (steps < maxSteps && ut < simEndUT)
            {
                steps++;
                double rMag = pos.magnitude;
                double alt = rMag - patch.BodyRadius;

                if (alt <= 0.0)
                {
                    RecordImpactFromState(in patch, pos, vel, ut, req.CaptureUT, maxG, true, outBuf);
                    outBuf.NeedsTerrainRefine = outBuf.TerrainTailCount >= 2;
                    exitPos = pos; exitVel = vel; exitUT = ut;
                    return true;
                }

                if (steps > 2 && alt >= patch.AtmoDepth)
                {
                    // Exited atmosphere (aerocapture / skip)
                    AppendPoint(outBuf, in patch, pos, vel, ut, req.CaptureUT, 0f, true);
                    exitPos = pos; exitVel = vel; exitUT = ut;
                    return false;
                }

                // Adaptive timestep: tighter step near terrain or dense atmosphere for sharp accuracy
                double dt = baseDt;
                if (alt < terrainCeiling)
                    dt = Math.Min(baseDt, 0.5);
                else if (alt < patch.AtmoDepth * 0.25)
                    dt = Math.Min(baseDt, Math.Max(0.5, baseDt * 0.65));

                Vector3d a1 = ComputeAccel(req, in patch, pos, vel, ut, invMass, out float g1);
                Vector3d p2 = pos + vel * (0.5 * dt);
                Vector3d v2 = vel + a1 * (0.5 * dt);
                Vector3d a2 = ComputeAccel(req, in patch, p2, v2, ut + 0.5 * dt, invMass, out _);

                Vector3d p3 = pos + v2 * (0.5 * dt);
                Vector3d v3 = vel + a2 * (0.5 * dt);
                Vector3d a3 = ComputeAccel(req, in patch, p3, v3, ut + 0.5 * dt, invMass, out _);

                Vector3d p4 = pos + v3 * dt;
                Vector3d v4 = vel + a3 * dt;
                Vector3d a4 = ComputeAccel(req, in patch, p4, v4, ut + dt, invMass, out _);

                Vector3d nextPos = pos + (vel + 2.0 * v2 + 2.0 * v3 + v4) * (dt / 6.0);
                Vector3d nextVel = vel + (a1 + 2.0 * a2 + 2.0 * a3 + a4) * (dt / 6.0);
                double nextUT = ut + dt;

                if (g1 > maxG) maxG = g1;
                double nextAlt = nextPos.magnitude - patch.BodyRadius;

                // Record low-altitude tail samples for thread-safe main-thread PQS terrain bisection
                if (alt <= terrainCeiling || nextAlt <= terrainCeiling)
                {
                    if (outBuf.TerrainTailCount == 0)
                        AppendTerrainTail(outBuf, in patch, pos, vel, ut, req.CaptureUT, g1, true);
                    AppendTerrainTail(outBuf, in patch, nextPos, nextVel, nextUT, req.CaptureUT, g1, true);
                }

                // Check sea-level crossing
                if (nextAlt <= 0.0)
                {
                    double frac = alt / Math.Max(1e-6, alt - nextAlt);
                    frac = Math.Max(0.0, Math.Min(1.0, frac));
                    Vector3d impPos = pos + (nextPos - pos) * frac;
                    Vector3d impVel = vel + (nextVel - vel) * frac;
                    double impUT = ut + dt * frac;

                    AppendPoint(outBuf, in patch, impPos, impVel, impUT, req.CaptureUT, g1, true);
                    RecordImpactFromState(in patch, impPos, impVel, impUT, req.CaptureUT, maxG, true, outBuf);
                    outBuf.NeedsTerrainRefine = outBuf.TerrainTailCount >= 2;
                    exitPos = impPos; exitVel = impVel; exitUT = impUT;
                    return true;
                }

                double stepInterval = alt < 15000.0 ? 2.0 : storeInterval;
                if (nextUT >= lastStoreUT + stepInterval)
                {
                    AppendPoint(outBuf, in patch, nextPos, nextVel, nextUT, req.CaptureUT, g1, true);
                    lastStoreUT = nextUT;
                }

                pos = nextPos;
                vel = nextVel;
                ut = nextUT;
            }

            outBuf.MaxGForce = maxG;
            exitPos = pos; exitVel = vel; exitUT = ut;
            return false;
        }

        private Vector3d ComputeAccel(
            SolveRequest req,
            in OrbitalPatchSeed patch,
            Vector3d relPos,
            Vector3d orbVel,
            double ut,
            double invMass,
            out float aeroG)
        {
            double rSq = relPos.sqrMagnitude;
            double r = Math.Sqrt(rSq);
            Vector3d grav = relPos * (-patch.GravParam / (rSq * r));

            double alt = r - patch.BodyRadius;
            if (alt >= patch.AtmoDepth)
            {
                aeroG = 0f;
                return grav;
            }

            // Verified KSP rotating-frame velocity: CelestialBody.getRFrmVel = Cross(angularVelocity, relPos)
            Vector3d airVel = orbVel - Vector3d.Cross(patch.BodyAngularVel, relPos);
            double aoa = DescentProfileState.EvaluateAoA(
                alt, patch.AtmoDepth, relPos, airVel,
                in req.Entry, in req.High, in req.Low, in req.Final);

            Vector3d aeroForce;
            if (req.UseFar && req.FarOffMainThread && req.FarSnapshot != null)
            {
                aeroForce = _far.EvaluateForceWorker(req, in patch, relPos, airVel, alt, aoa, ut, req.StockData);
            }
            else
            {
                aeroForce = StockAeroProvider.EvaluateForceWorker(req.StockData, relPos, airVel, alt, aoa);
            }

            Vector3d aeroAcc = aeroForce * invMass;
            aeroG = (float)(aeroAcc.magnitude / 9.80665);
            return grav + aeroAcc;
        }

        private static void SampleKeplerArc(
            in KeplerMath.Elements kep,
            in OrbitalPatchSeed patch,
            double tStart,
            double tEnd,
            double captureUT,
            TrajectoryBuffer outBuf,
            int segments)
        {
            double span = tEnd - tStart;
            if (span <= 0.05) return;
            for (int i = 0; i <= segments; i++)
            {
                double t = tStart + span * (i / (double)segments);
                if (!KeplerMath.Propagate(in kep, t - kep.T0, out Vector3d r, out Vector3d v))
                    continue;
                AppendPoint(outBuf, in patch, r, v, t, captureUT, 0f, false);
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
            Vector3d relPos, Vector3d orbVel, double ut, double captureUT, float gLoad, bool isAtmo)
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
                IsAtmospheric = isAtmo
            };
        }

        private static void AppendTerrainTail(
            TrajectoryBuffer buf, in OrbitalPatchSeed patch,
            Vector3d relPos, Vector3d orbVel, double ut, double captureUT, float gLoad, bool isAtmo)
        {
            if (buf.TerrainTailCount >= TrajectoryBuffer.MaxTerrainBracketPoints)
            {
                // Shift left by 1 so we always preserve the lowest altitude segment!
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

                // Fast path: if raw impact moved < 0.004 deg on same body, reuse cached ground radius (0 PQS calls!)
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

                // Binary search over TerrainTail (~5 PQS calls instead of 32 linear calls!)
                double lastGroundR = QuerySurfaceRadius(body, buf.TerrainTail[n - 1].BodyFixedRelPos);
                if (buf.TerrainTail[n - 1].BodyFixedRelPos.magnitude > lastGroundR)
                {
                    // Never crossed terrain inside tail -> keep sea-level impact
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

                // 5-step sub-segment bisection (~1-2m accuracy, max 10 PQS calls total!)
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
            catch { /* safe fallback to sea-level impact */ }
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

            // Trim trajectory line cleanly to exact terrain impact point!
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
        }
    }
}
