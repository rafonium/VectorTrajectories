using System;
using UnityEngine;
using VectorTrajectories.Solver;

namespace VectorTrajectories.Core
{
    /// <summary>
    /// Stores the active landing target in body-local coordinates (rotates automatically with the planet).
    /// </summary>
    public sealed class TargetProfileState
    {
        public CelestialBody Body { get; private set; }
        public Vector3d? LocalPos { get; private set; }
        public double Latitude { get; private set; }
        public double Longitude { get; private set; }
        public double Altitude { get; private set; }
        public string ManualText { get; set; } = string.Empty;

        public bool HasTarget => Body != null && LocalPos.HasValue;

        public Vector3d? WorldRelPos
        {
            get
            {
                if (Body == null || !LocalPos.HasValue || Body.transform == null) return null;
                return Body.transform.TransformDirection(LocalPos.Value);
            }
        }

        public void Clear()
        {
            Body = null;
            LocalPos = null;
            Latitude = 0.0;
            Longitude = 0.0;
            Altitude = 0.0;
        }

        public void SetFromWorldRelPos(CelestialBody body, Vector3d worldRelPos)
        {
            if (body == null) { Clear(); return; }
            Body = body;
            LocalPos = body.transform.InverseTransformDirection(worldRelPos);
            body.GetLatLonAlt(worldRelPos + body.position, out double lat, out double lon, out double alt);
            Latitude = lat;
            Longitude = lon;
            Altitude = alt;
        }

        public void SetFromLatLonAlt(CelestialBody body, double latDeg, double lonDeg, double? altOpt = null)
        {
            if (body == null) { Clear(); return; }
            Body = body;
            double alt = altOpt ?? QueryGroundAlt(body, latDeg, lonDeg);
            Vector3d local = body.GetRelSurfacePosition(latDeg, lonDeg, alt);
            LocalPos = local;
            Latitude = latDeg;
            Longitude = lonDeg;
            Altitude = alt;
        }

        public void SetFromLocalPos(CelestialBody body, Vector3d localPos)
        {
            if (body == null) { Clear(); return; }
            Body = body;
            LocalPos = localPos;
            Vector3d worldPt = body.transform.TransformDirection(localPos) + body.position;
            body.GetLatLonAlt(worldPt, out double lat, out double lon, out double alt);
            Latitude = lat;
            Longitude = lon;
            Altitude = alt;
        }

        private static double QueryGroundAlt(CelestialBody body, double latDeg, double lonDeg)
        {
            Vector3d rel = body.GetWorldSurfacePosition(latDeg, lonDeg, 2.0) - body.position;
            return TrajectorySolver.QuerySurfaceRadius(body, rel) - body.Radius;
        }
    }
}
