using System;
using System.Reflection;
using UnityEngine;
using VectorTrajectories.Core;

namespace VectorTrajectories.Aero
{
    /// <summary>
    /// Zero-boxing, compiled-delegate interface to FARRedux (or vanilla FAR v0.17+) off-thread
    /// FARVesselSnapshot API, backed by an optional worker-thread lazy 24x19x20 normalized force cache.
    /// </summary>
    public sealed class FarAeroProvider
    {
        public bool IsFarInstalled { get; private set; }
        public bool HasSnapshotApi { get; private set; }
        public bool HasVersionApi { get; private set; }

        // Compiled delegates (0 B GC per invocation — zero MethodInfo.Invoke boxing!)
        private Func<Vessel, object> _captureSnapshot;
        private Func<Vessel, bool> _hasValidVoxel;
        private Func<Vessel, long> _getSnapshotVersion;

        // Open/typed delegate to FARAPI.CalculateSnapshotAeroForcesAt(FARVesselSnapshot, out Vector3, out Vector3, Vector3, Vector3d, double)
        private delegate bool SnapshotForceInvoker(
            object snapshot,
            out Vector3 force,
            out Vector3 torque,
            Vector3 velocityWorld,
            Vector3d latLonAlt,
            double ut);

        private SnapshotForceInvoker _calcSnapshotForces;
        private PropertyInfo _pSnapIsCurrent;
        private PropertyInfo _pSnapOffMainThread;

        // Fallback main-thread FARAPI.CalculateVesselAeroForces if snapshot API missing
        private delegate void LiveForceInvoker(
            Vessel vessel,
            out Vector3 force,
            out Vector3 torque,
            Vector3 velocityWorld,
            double altitude);

        private LiveForceInvoker _calcLiveForces;

        // Background-thread-only lazy 3D aero force cache (invalidated whenever snapshotVersion/body changes)
        private const int VelRes = 24;
        private const int AoaRes = 19;
        private const int AltRes = 20;
        private const double MaxCacheVel = 10000.0;
        private readonly Vector2d[] _cache = new Vector2d[VelRes * AoaRes * AltRes];
        private long _cacheSnapshotVersion = -1;
        private int _cacheBodyIndex = -1;
        private double _cacheAtmoDepth = 1.0;

        public FarAeroProvider()
        {
            ResolveOnce();
            ClearCache(-1, -1, 1.0);
        }

        private void ResolveOnce()
        {
            try
            {
                Assembly farAsm = null;
                foreach (var la in AssemblyLoader.loadedAssemblies)
                {
                    if (la.assembly != null && la.assembly.GetName().Name == "FerramAerospaceResearch")
                    {
                        farAsm = la.assembly;
                        break;
                    }
                }
                if (farAsm == null) return;

                Type tApi = farAsm.GetType("FerramAerospaceResearch.FARAPI");
                if (tApi == null) return;

                const BindingFlags pubStat = BindingFlags.Public | BindingFlags.Static;

                MethodInfo mValid = tApi.GetMethod("VesselVoxelizationCompletedAndValid", pubStat, null, new[] { typeof(Vessel) }, null);
                if (mValid != null)
                    _hasValidVoxel = (Func<Vessel, bool>)Delegate.CreateDelegate(typeof(Func<Vessel, bool>), mValid);

                MethodInfo mVer = tApi.GetMethod("VesselAeroSnapshotVersion", pubStat, null, new[] { typeof(Vessel) }, null);
                if (mVer != null)
                {
                    _getSnapshotVersion = (Func<Vessel, long>)Delegate.CreateDelegate(typeof(Func<Vessel, long>), mVer);
                    HasVersionApi = true;
                }

                MethodInfo mLive = tApi.GetMethod("CalculateVesselAeroForces", pubStat, null,
                    new[] { typeof(Vessel), typeof(Vector3).MakeByRefType(), typeof(Vector3).MakeByRefType(), typeof(Vector3), typeof(double) }, null);
                if (mLive != null)
                    _calcLiveForces = (LiveForceInvoker)Delegate.CreateDelegate(typeof(LiveForceInvoker), mLive);

                Type tSnap = farAsm.GetType("FerramAerospaceResearch.FARVesselSnapshot");
                MethodInfo mCap = tApi.GetMethod("CaptureVesselSnapshot", pubStat, null, new[] { typeof(Vessel) }, null);
                MethodInfo mSnapCalc = tSnap != null
                    ? tApi.GetMethod("CalculateSnapshotAeroForcesAt", pubStat, null,
                        new[] { tSnap, typeof(Vector3).MakeByRefType(), typeof(Vector3).MakeByRefType(), typeof(Vector3), typeof(Vector3d), typeof(double) }, null)
                    : null;

                if (tSnap != null && mCap != null && mSnapCalc != null)
                {
                    _pSnapIsCurrent = tSnap.GetProperty("IsCurrent", BindingFlags.Public | BindingFlags.Instance);
                    _pSnapOffMainThread = tSnap.GetProperty("OffMainThread", BindingFlags.Public | BindingFlags.Instance);

                    // Build strongly-typed wrapper without boxing Vector3/double via generic adapter!
                    Type adapterOpen = typeof(SnapshotAdapter<>).MakeGenericType(tSnap);
                    object adapter = Activator.CreateInstance(adapterOpen, mCap, mSnapCalc);
                    var iAdapter = (ISnapshotAdapter)adapter;
                    _captureSnapshot = iAdapter.Capture;
                    _calcSnapshotForces = iAdapter.Calculate;
                    HasSnapshotApi = true;
                }

                IsFarInstalled = HasSnapshotApi || _calcLiveForces != null;
            }
            catch (Exception ex)
            {
                Debug.LogWarning("[VectorTrajectories] FAR integration fallback: " + ex.Message);
                IsFarInstalled = false;
            }
        }

        public bool IsVesselReady(Vessel v)
        {
            if (!IsFarInstalled || v == null || v.packed) return false;
            try { return _hasValidVoxel == null || _hasValidVoxel(v); }
            catch { return false; }
        }

        public long GetSnapshotVersion(Vessel v)
        {
            if (!HasVersionApi || v == null) return 0;
            try { return _getSnapshotVersion(v); }
            catch { return 0; }
        }

        public bool IsSnapshotCurrent(object snap)
        {
            if (snap == null || _pSnapIsCurrent == null) return false;
            try { return (bool)_pSnapIsCurrent.GetValue(snap); }
            catch { return false; }
        }

        public bool IsSnapshotOffMainThread(object snap)
        {
            if (snap == null || _pSnapOffMainThread == null) return false;
            try { return (bool)_pSnapOffMainThread.GetValue(snap); }
            catch { return false; }
        }

        public object CaptureSnapshot(Vessel v)
        {
            if (!HasSnapshotApi || v == null) return null;
            try { return _captureSnapshot(v); }
            catch (Exception ex)
            {
                Debug.LogWarning("[VectorTrajectories] CaptureVesselSnapshot warning: " + ex.Message);
                return null;
            }
        }

        public void ClearCache(long snapshotVersion, int bodyIndex, double atmoDepth)
        {
            _cacheSnapshotVersion = snapshotVersion;
            _cacheBodyIndex = bodyIndex;
            _cacheAtmoDepth = Math.Max(1.0, atmoDepth);
            for (int i = 0; i < _cache.Length; i++)
                _cache[i] = new Vector2d(double.NaN, double.NaN);
        }

        /// <summary>
        /// Worker-thread-safe FAR aerodynamic force evaluation at a predicted trajectory point.
        /// Uses either the lazy 24x19x20 worker cache (normalized by rho*v^2) or direct exact FARVesselSnapshot!
        /// Supports full 3-DOF banked lift modulation: vertical (liftCosScale) AND lateral (liftSinScale)
        /// with ZERO extra FAR snapshot calls or cache dimensions!
        /// Returns force in kN in the predicted point's world frame.
        /// </summary>
        public Vector3d EvaluateForceWorker(
            SolveRequest req,
            in OrbitalPatchSeed patch,
            Vector3d relPos,
            Vector3d airVel,
            double altitude,
            double angleOfAttack,
            double ut,
            StockAeroData atmoTable,
            double liftCosScale = 1.0,
            double liftSinScale = 0.0,
            double dragBias = 1.0,
            double liftBias = 1.0)
        {
            if (altitude >= patch.AtmoDepth || !patch.HasAtmosphere)
                return Vector3d.zero;

            double speedSq = airVel.sqrMagnitude;
            if (speedSq < 1e-4)
                return Vector3d.zero;

            double speed = Math.Sqrt(speedSq);

            if (!req.UseCache)
            {
                // EXACT mode: compute real lat/lon/alt at UT and evaluate FARVesselSnapshot directly!
                Vector3d latLonAlt = ComputeBodyLatLonAlt(in patch, relPos, ut, req.CaptureUT, altitude);
                Vector3d fExact = EvaluateExactVesselAxes(req, airVel, speed, relPos, angleOfAttack, latLonAlt, ut);
                if (Math.Abs(liftCosScale - 1.0) <= 1e-4 && Math.Abs(liftSinScale) <= 1e-4 &&
                    Math.Abs(dragBias - 1.0) <= 1e-4 && Math.Abs(liftBias - 1.0) <= 1e-4)
                    return fExact;

                Vector3d vd = airVel / speed;
                double fDrag = Vector3d.Dot(fExact, vd) * dragBias;
                Vector3d sd = Vector3d.Cross(vd, relPos); // LEFT of velocity vector
                double sdSq = sd.sqrMagnitude;
                if (sdSq < 1e-12) return vd * fDrag;
                sd /= Math.Sqrt(sdSq);
                Vector3d lu = Vector3d.Cross(sd, vd).normalized;
                double fLift = Vector3d.Dot(fExact, lu) * liftBias;
                return vd * fDrag + lu * (fLift * liftCosScale) - sd * (fLift * liftSinScale);
            }

            if (_cacheSnapshotVersion != req.FarSnapshotVersion || _cacheBodyIndex != patch.BodyIndex)
                ClearCache(req.FarSnapshotVersion, patch.BodyIndex, patch.AtmoDepth);

            double density = atmoTable != null ? atmoTable.SampleDensity(altitude) : 0.0;
            if (density < 1e-10)
                return Vector3d.zero;

            // Trilinear lookup in (sqrt(v), AoA, alt^(2/3)) normalized by (rho * v^2):
            // Quadratic velocity & power-1.5 altitude spacing packs high resolution into transonic & dense reentry altitudes!
            double vNorm = Math.Sqrt(Math.Min(1.0, speed / MaxCacheVel));
            double fv = Math.Max(0.0, Math.Min(VelRes - 1.0001, vNorm * (VelRes - 1)));
            int iv = (int)fv;
            double tv = fv - iv;

            double fa = Math.Max(0.0, Math.Min(AoaRes - 1.0001, (angleOfAttack / Math.PI * 0.5 + 0.5) * (AoaRes - 1)));
            int ia = (int)fa;
            double ta = fa - ia;

            double hNorm = Math.Pow(Math.Max(0.0, Math.Min(1.0, altitude / _cacheAtmoDepth)), 2.0 / 3.0);
            double fh = Math.Max(0.0, Math.Min(AltRes - 1.0001, hNorm * (AltRes - 1)));
            int ih = (int)fh;
            double th = fh - ih;

            Vector2d p000 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia,     ih);
            Vector2d p100 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia,     ih);
            Vector2d p010 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia + 1, ih);
            Vector2d p110 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia + 1, ih);

            Vector2d p001 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia,     ih + 1);
            Vector2d p101 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia,     ih + 1);
            Vector2d p011 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia + 1, ih + 1);
            Vector2d p111 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia + 1, ih + 1);

            Vector2d c00 = p000 * (1.0 - tv) + p100 * tv;
            Vector2d c10 = p010 * (1.0 - tv) + p110 * tv;
            Vector2d c01 = p001 * (1.0 - tv) + p101 * tv;
            Vector2d c11 = p011 * (1.0 - tv) + p111 * tv;

            Vector2d c0 = c00 * (1.0 - ta) + c10 * ta;
            Vector2d c1 = c01 * (1.0 - ta) + c11 * ta;
            Vector2d packed = c0 * (1.0 - th) + c1 * th;

            double qScale = density * speedSq;
            double fDragAxis = packed.x * qScale * dragBias;        // along airVelDir (negative = drag)
            double fLiftMag  = packed.y * qScale * liftBias;        // perpendicular lift magnitude (signed)

            Vector3d velDir = airVel / speed;
            Vector3d side = Vector3d.Cross(velDir, relPos);         // LEFT of velocity vector
            double sideSq = side.sqrMagnitude;
            if (sideSq < 1e-12)
                return velDir * fDragAxis;
            side /= Math.Sqrt(sideSq);
            Vector3d liftUp = Vector3d.Cross(side, velDir).normalized;
            // +bank tilts lift RIGHT (-side) in Unity left-handed coords!
            return velDir * fDragAxis + liftUp * (fLiftMag * liftCosScale) - side * (fLiftMag * liftSinScale);
        }

        /// <summary>
        /// Fast canonical worker-thread evaluation returning (fAlongVel kN, fLiftUp kN) at (speed, alt, aoa).
        /// Shares the lazy 3D cache -> used by AeroPolarSolver at near-zero cost!
        /// </summary>
        public void EvaluateCanonicalDragLiftWorker(
            SolveRequest req,
            in OrbitalPatchSeed patch,
            StockAeroData atmoTable,
            double speed,
            double altitude,
            double angleOfAttack,
            out double fAlongVelKN,
            out double fLiftUpKN)
        {
            fAlongVelKN = 0.0;
            fLiftUpKN = 0.0;
            if (altitude >= patch.AtmoDepth || !patch.HasAtmosphere || speed < 1.0)
                return;

            double density = atmoTable != null ? atmoTable.SampleDensity(altitude) : 0.0;
            if (density < 1e-10) return;

            if (_cacheSnapshotVersion != req.FarSnapshotVersion || _cacheBodyIndex != patch.BodyIndex)
                ClearCache(req.FarSnapshotVersion, patch.BodyIndex, patch.AtmoDepth);

            double vNorm = Math.Sqrt(Math.Min(1.0, speed / MaxCacheVel));
            double fv = Math.Max(0.0, Math.Min(VelRes - 1.0001, vNorm * (VelRes - 1)));
            int iv = (int)fv;
            double tv = fv - iv;

            double fa = Math.Max(0.0, Math.Min(AoaRes - 1.0001, (angleOfAttack / Math.PI * 0.5 + 0.5) * (AoaRes - 1)));
            int ia = (int)fa;
            double ta = fa - ia;

            double hNorm = Math.Pow(Math.Max(0.0, Math.Min(1.0, altitude / _cacheAtmoDepth)), 2.0 / 3.0);
            double fh = Math.Max(0.0, Math.Min(AltRes - 1.0001, hNorm * (AltRes - 1)));
            int ih = (int)fh;
            double th = fh - ih;

            Vector2d p000 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia,     ih);
            Vector2d p100 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia,     ih);
            Vector2d p010 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia + 1, ih);
            Vector2d p110 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia + 1, ih);
            Vector2d p001 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia,     ih + 1);
            Vector2d p101 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia,     ih + 1);
            Vector2d p011 = GetOrComputeCell(req, in patch, atmoTable, iv,     ia + 1, ih + 1);
            Vector2d p111 = GetOrComputeCell(req, in patch, atmoTable, iv + 1, ia + 1, ih + 1);

            Vector2d c00 = p000 * (1.0 - tv) + p100 * tv;
            Vector2d c10 = p010 * (1.0 - tv) + p110 * tv;
            Vector2d c01 = p001 * (1.0 - tv) + p101 * tv;
            Vector2d c11 = p011 * (1.0 - tv) + p111 * tv;

            Vector2d c0 = c00 * (1.0 - ta) + c10 * ta;
            Vector2d c1 = c01 * (1.0 - ta) + c11 * ta;
            Vector2d packed = c0 * (1.0 - th) + c1 * th;

            double qScale = density * speed * speed;
            fAlongVelKN = packed.x * qScale;
            fLiftUpKN = packed.y * qScale;
        }

        private Vector2d GetOrComputeCell(SolveRequest req, in OrbitalPatchSeed patch, StockAeroData atmoTable, int iv, int ia, int ih)
        {
            int idx = (iv * AoaRes + ia) * AltRes + ih;
            Vector2d cached = _cache[idx];
            if (!double.IsNaN(cached.x))
                return cached;

            double vFrac = iv / (VelRes - 1.0);
            double speed = Math.Max(1.0, MaxCacheVel * vFrac * vFrac);
            double aoa = Math.PI * (ia / (AoaRes - 1.0) * 2.0 - 1.0);
            double hFrac = ih / (AltRes - 1.0);
            double alt = _cacheAtmoDepth * hFrac * Math.Sqrt(hFrac);
            double density = atmoTable != null ? atmoTable.SampleDensity(alt) : 0.0;
            if (density < 1e-10)
            {
                _cache[idx] = Vector2d.zero;
                return Vector2d.zero;
            }

            // Evaluate at canonical (vel = +X, up = +Y) so force.x = along-velocity, force.y = lift-up
            Vector3d forceCanon = EvaluateExactVesselAxes(
                req,
                new Vector3d(speed, 0.0, 0.0),
                speed,
                new Vector3d(0.0, 1.0, 0.0),
                aoa,
                new Vector3d(0.0, 0.0, alt),
                req.CaptureUT);

            double invQ = 1.0 / (density * speed * speed);
            Vector2d packed = new Vector2d(forceCanon.x * invQ, forceCanon.y * invQ);
            if (double.IsNaN(packed.x) || double.IsNaN(packed.y) || double.IsInfinity(packed.x) || double.IsInfinity(packed.y))
                packed = Vector2d.zero;

            _cache[idx] = packed;
            return packed;
        }

        private Vector3d EvaluateExactVesselAxes(
            SolveRequest req,
            Vector3d airVel,
            double speed,
            Vector3d vup,
            double aoa,
            Vector3d latLonAlt,
            double ut)
        {
            if (req.FarSnapshot == null || _calcSnapshotForces == null)
                return Vector3d.zero;

            // Construct air velocity in vessel's captured world frame at desired AoA
            double cosM = Math.Cos(-aoa);
            double sinM = Math.Sin(-aoa);
            Vector3d capVelD = (req.CapRefNose * cosM + req.CapRefDorsal * sinM) * speed;
            Vector3 capVel = new Vector3((float)capVelD.x, (float)capVelD.y, (float)capVelD.z);

            if (!_calcSnapshotForces(req.FarSnapshot, out Vector3 fCap, out _, capVel, latLonAlt, ut))
                return Vector3d.zero;

            if (float.IsNaN(fCap.x) || float.IsNaN(fCap.y) || float.IsNaN(fCap.z))
                return Vector3d.zero;

            Vector3d fCapD = new Vector3d(fCap.x, fCap.y, fCap.z);
            Vector3d capBack = -req.CapRefNose;
            double fSide = Vector3d.Dot(req.CapRefRight, fCapD);
            double fNorm = Vector3d.Dot(req.CapRefDorsal, fCapD);
            double fBack = Vector3d.Dot(capBack, fCapD);

            // Reconstruct force in predicted trajectory world frame
            Vector3d velDir = airVel / speed;
            Vector3d velBack = -velDir;
            Vector3d velSide = Vector3d.Cross(vup, velBack);
            if (velSide.sqrMagnitude < 1e-6)
            {
                velSide = Vector3d.Cross(req.CapRefDorsal, velBack);
                if (velSide.sqrMagnitude < 1e-6)
                    velSide = Vector3d.Cross(capBack, velBack);
            }
            velSide.Normalize();
            Vector3d velUp = Vector3d.Cross(velBack, velSide).normalized;

            Vector3d predNose = velDir * Math.Cos(aoa) + velUp * Math.Sin(aoa);
            Vector3d predBack = -predNose;
            Vector3d predDorsal = Vector3d.Cross(predBack, velSide).normalized;

            Vector3d worldForce = velSide * fSide + predDorsal * fNorm + predBack * fBack;
            if (double.IsNaN(worldForce.x) || double.IsNaN(worldForce.y) || double.IsNaN(worldForce.z))
                return Vector3d.zero;
            return worldForce;
        }

        private static Vector3d ComputeBodyLatLonAlt(in OrbitalPatchSeed patch, Vector3d inertialRelPos, double ut, double captureUT, double alt)
        {
            double omegaMag = patch.BodyAngularVel.magnitude;
            Vector3d fixedAtCap = inertialRelPos;
            if (omegaMag > 1e-12)
            {
                double angle = -(ut - captureUT) * omegaMag;
                fixedAtCap = QuatD.Rotate(QuatD.AngleAxis(angle, patch.BodyAngularVel / omegaMag), inertialRelPos);
            }
            Vector3d local = QuatD.Rotate(QuatD.Inverse(patch.BodyRotAtCapture), fixedAtCap);
            double r = local.magnitude;
            if (r < 1e-3) return new Vector3d(0.0, 0.0, alt);
            double lat = Math.Asin(Math.Max(-1.0, Math.Min(1.0, local.y / r))) * (180.0 / Math.PI);
            double lon = Math.Atan2(local.z, local.x) * (180.0 / Math.PI);
            return new Vector3d(lat, lon, alt);
        }

        private interface ISnapshotAdapter
        {
            object Capture(Vessel v);
            bool Calculate(object snap, out Vector3 force, out Vector3 torque, Vector3 vel, Vector3d latLonAlt, double ut);
        }

        private sealed class SnapshotAdapter<TSnap> : ISnapshotAdapter where TSnap : class
        {
            private delegate bool TypedCalc(TSnap snap, out Vector3 force, out Vector3 torque, Vector3 vel, Vector3d latLonAlt, double ut);
            private readonly Func<Vessel, TSnap> _cap;
            private readonly TypedCalc _calc;

            public SnapshotAdapter(MethodInfo mCap, MethodInfo mCalc)
            {
                _cap = (Func<Vessel, TSnap>)Delegate.CreateDelegate(typeof(Func<Vessel, TSnap>), mCap);
                _calc = (TypedCalc)Delegate.CreateDelegate(typeof(TypedCalc), mCalc);
            }

            public object Capture(Vessel v) => _cap(v);

            public bool Calculate(object snap, out Vector3 force, out Vector3 torque, Vector3 vel, Vector3d latLonAlt, double ut)
            {
                if (snap is TSnap typed)
                    return _calc(typed, out force, out torque, vel, latLonAlt, ut);
                force = torque = Vector3.zero;
                return false;
            }
        }
    }
}
