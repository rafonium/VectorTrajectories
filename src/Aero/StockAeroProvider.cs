using System;
using UnityEngine;
using VectorTrajectories.Core;

namespace VectorTrajectories.Aero
{
    /// <summary>
    /// Captures an immutable, thread-safe Stock KSP drag-cube + atmosphere density snapshot on the main thread
    /// so non-FAR vessels ALSO run 100% off the main thread at 0.00 ms main-thread RK4 cost!
    /// </summary>
    public static class StockAeroProvider
    {
        public static StockAeroData Capture(Vessel vessel, CelestialBody body)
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

            // Approximate vessel projected drag areas from part DragCubes (used only when FAR is absent;
            // atmoTable above is ALWAYS used by FarAeroProvider's fast cache normalization too!)
            double cdAPro = 0.0;
            double cdARet = 0.0;
            double cdABroad = 0.0;
            double liftA = 0.0;

            Transform vRef = vessel.ReferenceTransform;
            Vector3 noseW = vRef != null ? vRef.up : vessel.transform.up;
            Vector3 dorsalW = vRef != null ? -vRef.forward : -vessel.transform.forward;

            for (int i = 0; i < vessel.Parts.Count; i++)
            {
                Part p = vessel.Parts[i];
                if (p == null || p.ShieldedFromAirstream || p.DragCubes == null || p.DragCubes.None) continue;

                Transform pt = p.transform;
                Vector3 pNose = pt.InverseTransformDirection(noseW);
                Vector3 pDorsal = pt.InverseTransformDirection(dorsalW);

                cdAPro += EstimateCubeDragArea(p.DragCubes, pNose);
                cdARet += EstimateCubeDragArea(p.DragCubes, -pNose);
                cdABroad += EstimateCubeDragArea(p.DragCubes, pDorsal);

                var liftMods = p.Modules;
                for (int j = 0; j < liftMods.Count; j++)
                {
                    if (liftMods[j] is ModuleLiftingSurface mls)
                        liftA += mls.deflectionLiftCoeff * 3.52; // Stock KSP lift factor
                }
            }

            double globalMult = PhysicsGlobals.DragMultiplier * PhysicsGlobals.DragCubeMultiplier;
            if (globalMult <= 0.0001) globalMult = 0.8;

            data.DragAreaPrograde = Math.Max(0.05, cdAPro * globalMult);
            data.DragAreaRetrograde = Math.Max(0.05, cdARet * globalMult);
            data.DragAreaBroadside = Math.Max(0.05, cdABroad * globalMult);
            data.LiftArea = liftA;
            return data;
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

        /// <summary>
        /// Worker-thread stock aerodynamic force evaluation (kN in world frame).
        /// </summary>
        public static Vector3d EvaluateForceWorker(StockAeroData data, Vector3d relPos, Vector3d airVel, double altitude, double aoa)
        {
            if (data == null || altitude >= data.AtmoDepth) return Vector3d.zero;
            double rho = data.SampleDensity(altitude);
            if (rho < 1e-10) return Vector3d.zero;

            double v2 = airVel.sqrMagnitude;
            if (v2 < 1e-4) return Vector3d.zero;
            double speed = Math.Sqrt(v2);
            double sos = data.SampleSpeedOfSound(altitude);
            double mach = speed / Math.Max(50.0, sos);

            // Stock-like transonic drag rise curve (Mach 0.85 -> 1.2 peak -> hypersonic plateau)
            double machMult = 1.0;
            if (mach > 0.8)
            {
                if (mach < 1.15)
                    machMult = 1.0 + 1.15 * ((mach - 0.8) / 0.35);
                else if (mach < 5.0)
                    machMult = 2.15 - 0.85 * ((mach - 1.15) / 3.85);
                else
                    machMult = 1.30;
            }

            double cosA = Math.Cos(aoa);
            double sinA = Math.Sin(aoa);
            double axialArea = cosA >= 0.0 ? data.DragAreaPrograde : data.DragAreaRetrograde;
            double cdA = (axialArea * cosA * cosA + data.DragAreaBroadside * sinA * sinA) * machMult;

            // Dynamic pressure in kPa: 0.0005 * rho * v^2 -> force in kN = q_kPa * CdA
            double qKpa = 0.0005 * rho * v2;
            Vector3d velDir = airVel / speed;
            Vector3d dragForce = -velDir * (qKpa * cdA);

            // Body + wing lift proportional to sin(2*aoa)
            double liftCoeff = data.LiftArea * Math.Sin(2.0 * aoa) * 0.5 + data.DragAreaBroadside * 0.12 * Math.Sin(2.0 * aoa);
            if (Math.Abs(liftCoeff) > 1e-5)
            {
                Vector3d side = Vector3d.Cross(velDir, relPos);
                if (side.sqrMagnitude > 1e-12)
                {
                    side.Normalize();
                    Vector3d liftUp = Vector3d.Cross(side, velDir).normalized;
                    return dragForce + liftUp * (qKpa * liftCoeff);
                }
            }

            return dragForce;
        }
    }
}
