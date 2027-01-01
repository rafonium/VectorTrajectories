using System;
using UnityEngine;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// Zero-GC main-thread inertial aerodynamic acceleration sensor.
    /// Measures actual non-gravitational drag & lift accelerations via d(obt_velocity)/dt - grav
    /// during unpowered atmospheric flight (q >= 0.25 kPa) and hands the raw scalar sample to the
    /// background worker thread (preserving strict single-threaded ownership of FAR's lazy cache!).
    /// </summary>
    public sealed class OnlineAeroEstimator
    {
        public bool HasFreshSample { get; private set; }
        public double MeasuredDragAcc { get; private set; }
        public double MeasuredLiftAcc { get; private set; }
        public double MeasuredAirSpeed { get; private set; }
        public double MeasuredAltitude { get; private set; }
        public double MeasuredAoARad { get; private set; }
        public bool ResetRequested { get; private set; }

        private Guid _vesselId;
        private int _bodyIdx = -1;
        private int _partCount = -1;
        private double _prevUT = -1.0;
        private Vector3d _prevObtVel;
        private bool _hasPrev;

        public void RequestReset()
        {
            HasFreshSample = false;
            ResetRequested = true;
            _hasPrev = false;
            _prevUT = -1.0;
        }

        public void ConsumeResetFlag()
        {
            ResetRequested = false;
        }

        public void CaptureSample(Vessel v, bool enabled)
        {
            HasFreshSample = false;
            if (!enabled || v == null || v.mainBody == null || v.packed || v.LandedOrSplashed)
            {
                _hasPrev = false;
                return;
            }

            CelestialBody body = v.mainBody;
            int pCount = v.Parts != null ? v.Parts.Count : 0;
            if (v.id != _vesselId || body.flightGlobalsIndex != _bodyIdx || pCount != _partCount)
            {
                _vesselId = v.id;
                _bodyIdx = body.flightGlobalsIndex;
                _partCount = pCount;
                RequestReset();
                return;
            }

            bool inAtmo = body.atmosphere && v.altitude < body.atmosphereDepth && v.dynamicPressurekPa >= 0.25 && v.mach >= 0.35;
            bool thrusting = FlightInputHandler.state != null && FlightInputHandler.state.mainThrottle > 0.005f;
            bool rcsTranslating = v.ActionGroups[KSPActionGroup.RCS] && FlightInputHandler.state != null &&
                (Mathf.Abs(FlightInputHandler.state.X) > 0.05f || Mathf.Abs(FlightInputHandler.state.Y) > 0.05f || Mathf.Abs(FlightInputHandler.state.Z) > 0.05f);
            bool railWarp = TimeWarp.fetch != null && TimeWarp.WarpMode == TimeWarp.Modes.HIGH && TimeWarp.CurrentRate > 1.01f;

            if (!inAtmo || thrusting || rcsTranslating || railWarp)
            {
                _hasPrev = false;
                if (!body.atmosphere || v.altitude >= body.atmosphereDepth)
                    ResetRequested = true;
                return;
            }

            double nowUT = Planetarium.GetUniversalTime();
            Vector3d obtVel = v.obt_velocity;
            if (!_hasPrev)
            {
                _prevUT = nowUT;
                _prevObtVel = obtVel;
                _hasPrev = true;
                return;
            }

            double dt = nowUT - _prevUT;
            if (dt < 0.18)
                return;

            _prevUT = nowUT;
            Vector3d dVel = obtVel - _prevObtVel;
            _prevObtVel = obtVel;

            if (dt > 0.75)
                return;

            Vector3d relPos = v.GetWorldPos3D() - body.position;
            double rSq = relPos.sqrMagnitude;
            if (rSq < 1e4) return;
            double r = Math.Sqrt(rSq);
            Vector3d grav = relPos * (-body.gravParameter / (rSq * r));
            Vector3d actualAeroAcc = (dVel / dt) - grav;

            Vector3d airVel = obtVel - body.getRFrmVel(body.position + relPos);
            double airSpdSq = airVel.sqrMagnitude;
            if (airSpdSq < 100.0) return;
            double airSpd = Math.Sqrt(airSpdSq);
            Vector3d velDir = airVel / airSpd;

            double actualDragAcc = -Vector3d.Dot(actualAeroAcc, velDir);
            Vector3d actualPerp = actualAeroAcc - velDir * Vector3d.Dot(actualAeroAcc, velDir);
            double actualLiftAcc = actualPerp.magnitude;

            if (actualDragAcc < 0.25 || actualDragAcc > 180.0 || actualLiftAcc > 180.0)
                return;

            Transform rt = v.ReferenceTransform;
            Vector3d nose = rt != null ? (Vector3d)rt.up.normalized : velDir;
            Vector3d dorsal = rt != null ? (Vector3d)(-rt.forward.normalized) : relPos.normalized;
            Vector3d right = rt != null ? (Vector3d)rt.right.normalized : Vector3d.Cross(dorsal, nose).normalized;
            double sideDot = Math.Abs(Vector3d.Dot(velDir, right));
            if (sideDot > 0.14) // Skip noisy calibration sample during > 8 deg sideslip / rapid roll reversals
                return;

            double cosA = Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(velDir, nose)));
            double sinA = -Vector3d.Dot(velDir, dorsal);

            MeasuredDragAcc = actualDragAcc;
            MeasuredLiftAcc = actualLiftAcc;
            MeasuredAirSpeed = airSpd;
            MeasuredAltitude = r - body.Radius;
            MeasuredAoARad = Math.Atan2(sinA, cosA);
            HasFreshSample = true;
        }
    }
}
