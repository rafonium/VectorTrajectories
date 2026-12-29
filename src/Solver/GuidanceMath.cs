using System;
using UnityEngine;
using VectorTrajectories.Core;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// Computes NavBall planned & corrected entry guidance directions and spherical great-circle target errors.
    /// Zero GC allocations.
    /// </summary>
    public static class GuidanceMath
    {
        /// <summary>
        /// Computes planned entry attitude from the 4-band DescentProfile (ALWAYS valid whenever moving,
        /// even without a landing target or predicted impact!) and adds proportional downrange/crossrange
        /// steering toward targetWorldRelPos when a landing target + atmospheric impact are both active.
        /// </summary>
        public static void ComputeNavGuidance(
            Vessel vessel,
            bool hasTarget,
            CelestialBody targetBody,
            Vector3d targetWorldRelPos,
            TrajectoryBuffer traj,
            DescentProfileState profile,
            out Vector3 plannedWorldDir,
            out Vector3 correctedWorldDir,
            out bool valid)
        {
            plannedWorldDir = Vector3.zero;
            correctedWorldDir = Vector3.zero;
            valid = false;

            if (vessel == null || vessel.mainBody == null || profile == null)
                return;

            CelestialBody body = vessel.mainBody;
            Vector3d pos = vessel.GetWorldPos3D() - body.position;
            Vector3d airVel = vessel.obt_velocity - body.getRFrmVel(body.position + pos);
            if (airVel.sqrMagnitude < 1.0) return;

            Vector3d up = pos.normalized;
            Vector3d velLeft = Vector3d.Cross(airVel, up);
            if (velLeft.sqrMagnitude < 1e-10) return;
            velLeft.Normalize();

            double alt = pos.magnitude - body.Radius;
            double atmoD = body.atmosphere ? body.atmosphereDepth : 1.0;
            DescentBandSnapshot e = profile.Entry.Snapshot();
            DescentBandSnapshot h = profile.High.Snapshot();
            DescentBandSnapshot l = profile.Low.Snapshot();
            DescentBandSnapshot f = profile.Final.Snapshot();
            double aoa = DescentProfileState.EvaluateAoA(alt, atmoD, pos, airVel, in e, in h, in l, in f);

            Vector3d velNorm = airVel.normalized;
            // In Unity's left-handed coords: Cross(Cross(vel, up), vel) points zenith-ward perpendicular to velocity.
            Vector3d velUp = Vector3d.Cross(velLeft, velNorm).normalized;
            Vector3d refDir = (velNorm * Math.Cos(aoa) + velUp * Math.Sin(aoa)).normalized;

            plannedWorldDir = new Vector3((float)refDir.x, (float)refDir.y, (float)refDir.z);
            correctedWorldDir = plannedWorldDir;
            valid = true;

            if (!hasTarget || targetBody == null || targetBody != body ||
                traj == null || !traj.HasImpact || !traj.IsAtmosphericImpact ||
                traj.BodyIndex != body.flightGlobalsIndex)
                return;

            // Compute proportional downrange + crossrange steering toward targetWorldRelPos
            Vector3d impactRel = body.transform.TransformDirection(traj.ImpactBodyLocalPos);
            Vector3d crossBasis = Vector3d.Cross(traj.ImpactOrbitalVel, impactRel);
            if (crossBasis.sqrMagnitude < 1e-10)
                return;

            crossBasis.Normalize();
            Vector3d downBasis = Vector3d.Cross(crossBasis, impactRel).normalized;
            Vector3d err = targetWorldRelPos - impactRel;

            double cx = Vector3d.Dot(crossBasis, err) * 5e-5;
            double cy = Vector3d.Dot(downBasis, err) * 5e-5;
            if (Math.Abs(aoa) < Math.PI * 0.5)
                cy = -cy;

            cx = Math.Max(-1.0, Math.Min(1.0, cx));
            cy = Math.Max(-1.0, Math.Min(1.0, cy));

            Vector3d refUp = Vector3d.Cross(velLeft, refDir).normalized;
            Vector3d corr = (refDir + refUp * cy + velLeft * cx).normalized;
            correctedWorldDir = new Vector3((float)corr.x, (float)corr.y, (float)corr.z);
        }

        public static void ComputeTargetError(
            CelestialBody body,
            double impLatDeg, double impLonDeg, double impAlt,
            double tgtLatDeg, double tgtLonDeg,
            out double distMeters, out double northMeters, out double eastMeters)
        {
            double r = body != null ? (body.Radius + Math.Max(0.0, impAlt)) : 600000.0;
            distMeters = GreatCircleDistance(r, impLatDeg, impLonDeg, tgtLatDeg, tgtLonDeg);

            double dLat = tgtLatDeg - impLatDeg;
            double dLon = NormalizeLonDelta(tgtLonDeg - impLonDeg);
            northMeters = GreatCircleDistance(r, impLatDeg, tgtLonDeg, tgtLatDeg, tgtLonDeg) * (dLat >= 0.0 ? 1.0 : -1.0);
            eastMeters = GreatCircleDistance(r, tgtLatDeg, impLonDeg, tgtLatDeg, tgtLonDeg) * (dLon >= 0.0 ? 1.0 : -1.0);
        }

        public static double GreatCircleDistance(double radius, double lat1Deg, double lon1Deg, double lat2Deg, double lon2Deg)
        {
            double p1 = lat1Deg * (Math.PI / 180.0);
            double p2 = lat2Deg * (Math.PI / 180.0);
            double dp = (lat2Deg - lat1Deg) * (Math.PI / 180.0);
            double dl = NormalizeLonDelta(lon2Deg - lon1Deg) * (Math.PI / 180.0);
            double sdp = Math.Sin(dp * 0.5);
            double sdl = Math.Sin(dl * 0.5);
            double a = sdp * sdp + Math.Cos(p1) * Math.Cos(p2) * sdl * sdl;
            return 2.0 * radius * Math.Atan2(Math.Sqrt(Math.Max(0.0, a)), Math.Sqrt(Math.Max(0.0, 1.0 - a)));
        }

        private static double NormalizeLonDelta(double d)
        {
            while (d > 180.0) d -= 360.0;
            while (d < -180.0) d += 360.0;
            return d;
        }
    }
}
