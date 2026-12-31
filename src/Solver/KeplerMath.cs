using System;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// Thread-safe, zero-allocation double-precision two-body Kepler propagator (elliptical & hyperbolic)
    /// using Universal Variables (Stumpff C/S functions). Runs 100% off the Unity main thread!
    /// </summary>
    public static class KeplerMath
    {
        public struct Elements
        {
            public Vector3d R0;
            public Vector3d V0;
            public double T0;
            public double Mu;
            public double R0Mag;
            public double Alpha;    // 1 / a = 2/r0 - v0^2/mu
            public double Vr0;      // dot(r0, v0) / r0
            public double SemiMajorAxis;
            public double Eccentricity;
            public double PeriapsisRadius;
            public double ApoapsisRadius;
            public double Period;
            public double TimeToPeriapsis;
            public bool Valid;
        }

        public static Elements ComputeElements(Vector3d r0, Vector3d v0, double t0, double mu)
        {
            var e = new Elements { R0 = r0, V0 = v0, T0 = t0, Mu = mu };
            double rMag = r0.magnitude;
            if (rMag < 1.0 || mu <= 0.0) return e;

            double vSq = v0.sqrMagnitude;
            double alpha = 2.0 / rMag - vSq / mu;
            double rDotV = Vector3d.Dot(r0, v0);

            Vector3d h = Vector3d.Cross(r0, v0);
            Vector3d eccVec = Vector3d.Cross(v0, h) / mu - r0 / rMag;
            double ecc = eccVec.magnitude;

            double sma = Math.Abs(alpha) > 1e-14 ? (1.0 / alpha) : 1e18;
            double peR = sma > 0.0 ? sma * (1.0 - ecc) : -Math.Abs(sma) * (ecc - 1.0);
            if (Math.Abs(alpha) <= 1e-14)
                peR = h.sqrMagnitude / (mu * (1.0 + ecc));
            else if (ecc >= 1.0)
                peR = Math.Abs(sma) * (ecc - 1.0);

            double apR = ecc < 1.0 ? sma * (1.0 + ecc) : double.PositiveInfinity;
            double period = (ecc < 1.0 && sma > 0.0) ? 2.0 * Math.PI * Math.Sqrt(sma * sma * sma / mu) : double.PositiveInfinity;

            // Compute time to periapsis analytically
            double timeToPe = 0.0;
            if (ecc > 1e-8)
            {
                double cosNu = Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(eccVec, r0) / (ecc * rMag)));
                double nu = Math.Acos(cosNu);
                if (rDotV < 0.0) nu = -nu;

                if (ecc < 1.0 && sma > 0.0)
                {
                    double sinE = Math.Sqrt(Math.Max(0.0, 1.0 - ecc * ecc)) * Math.Sin(nu) / (1.0 + ecc * Math.Cos(nu));
                    double cosE = (ecc + Math.Cos(nu)) / (1.0 + ecc * Math.Cos(nu));
                    double E = Math.Atan2(sinE, cosE);
                    double M = E - ecc * Math.Sin(E);
                    if (M < 0.0) M += 2.0 * Math.PI;
                    double n = Math.Sqrt(mu / (sma * sma * sma));
                    timeToPe = (2.0 * Math.PI - M) / n;
                }
                else if (ecc > 1.0 && sma < 0.0)
                {
                    if (rDotV < 0.0)
                    {
                        double absA = -sma;
                        double coshH = (ecc + Math.Cos(nu)) / (1.0 + ecc * Math.Cos(nu));
                        double H = Math.Log(Math.Max(1.0, coshH) + Math.Sqrt(Math.Max(0.0, coshH * coshH - 1.0)));
                        double Mh = ecc * Math.Sinh(H) - H;
                        double n = Math.Sqrt(mu / (absA * absA * absA));
                        timeToPe = Mh / n;
                    }
                    else
                    {
                        timeToPe = -1.0; // already passed periapsis on escape trajectory
                    }
                }
            }

            e.R0Mag = rMag;
            e.Alpha = alpha;
            e.Vr0 = rDotV / rMag;
            e.SemiMajorAxis = sma;
            e.Eccentricity = ecc;
            e.PeriapsisRadius = Math.Max(0.0, peR);
            e.ApoapsisRadius = apR;
            e.Period = period;
            e.TimeToPeriapsis = timeToPe;
            e.Valid = true;
            return e;
        }

        /// <summary>
        /// Propagates (R0, V0) by dt seconds using Universal Variables (Newton-Raphson, ~4 iterations).
        /// </summary>
        public static bool Propagate(in Elements e, double dt, out Vector3d r, out Vector3d v)
        {
            if (!e.Valid || Math.Abs(dt) < 1e-9)
            {
                r = e.R0;
                v = e.V0;
                return e.Valid;
            }

            double sqrtMu = Math.Sqrt(e.Mu);
            double r0 = e.R0Mag;
            double vr0 = e.Vr0;
            double alpha = e.Alpha;

            // Initial universal anomaly guess
            double chi;
            if (alpha > 1e-12)
                chi = sqrtMu * dt * alpha;
            else if (alpha < -1e-12)
            {
                double a = 1.0 / alpha;
                double sign = dt >= 0.0 ? 1.0 : -1.0;
                double logArg = Math.Max(1.0, -2.0 * e.Mu * alpha * dt / (Vector3d.Dot(e.R0, e.V0) + sign * Math.Sqrt(-e.Mu * a) * (1.0 - r0 * alpha)));
                chi = sign * Math.Sqrt(-a) * Math.Log(logArg);
            }
            else
                chi = sqrtMu * dt / r0;

            double rDotVOverSqrtMu = (r0 * vr0) / sqrtMu;
            double c = 0.5, s = 1.0 / 6.0;

            for (int iter = 0; iter < 16; iter++)
            {
                double chi2 = chi * chi;
                double z = alpha * chi2;
                Stumpff(z, out c, out s);

                double f = rDotVOverSqrtMu * chi2 * c + (1.0 - alpha * r0) * chi2 * chi * s + r0 * chi - sqrtMu * dt;
                double df = rDotVOverSqrtMu * chi * (1.0 - z * s) + (1.0 - alpha * r0) * chi2 * c + r0;
                if (Math.Abs(df) < 1e-12) break;
                double step = f / df;
                chi -= step;
                if (Math.Abs(step) < 1e-8) break;
            }

            double chiSq = chi * chi;
            double zf = alpha * chiSq;
            Stumpff(zf, out c, out s);

            double fCoeff = 1.0 - (chiSq / r0) * c;
            double gCoeff = dt - (chiSq * chi / sqrtMu) * s;

            r = e.R0 * fCoeff + e.V0 * gCoeff;
            double rMag = r.magnitude;
            if (rMag < 1e-3 || double.IsNaN(rMag) || double.IsInfinity(rMag))
            {
                r = e.R0;
                v = e.V0;
                return false;
            }
            if (e.Eccentricity < 0.999 && e.ApoapsisRadius > 0.0 && !double.IsInfinity(e.ApoapsisRadius) && rMag > e.ApoapsisRadius * 2.5)
            {
                r = e.R0;
                v = e.V0;
                return false;
            }

            double fDot = (sqrtMu / (rMag * r0)) * (zf * s - 1.0) * chi;
            double gDot = 1.0 - (chiSq / rMag) * c;
            v = e.R0 * fDot + e.V0 * gDot;
            return !double.IsNaN(v.x) && !double.IsInfinity(v.x);
        }

        /// <summary>
        /// Finds the first UT in [tStart, tEnd] where orbital radius drops below targetRadius via bisection.
        /// </summary>
        public static bool FindRadiusCrossingDown(in Elements e, double tStart, double tEnd, double targetRadius, out double crossUT)
        {
            crossUT = tStart;
            if (!e.Valid || tEnd <= tStart) return false;

            // Coarse scan (32 samples) to bracket first downward crossing safely even on multi-apogee paths
            const int coarse = 32;
            double dt = (tEnd - tStart) / coarse;
            double lo = tStart;
            double hi = tStart;
            bool found = false;

            Propagate(in e, tStart - e.T0, out Vector3d prevR, out _);
            double prevMag = prevR.magnitude;
            if (prevMag <= targetRadius)
            {
                crossUT = tStart;
                return true;
            }

            for (int i = 1; i <= coarse; i++)
            {
                double t = tStart + dt * i;
                if (!Propagate(in e, t - e.T0, out Vector3d curR, out _)) break;
                double curMag = curR.magnitude;
                if (curMag <= targetRadius)
                {
                    lo = t - dt;
                    hi = t;
                    found = true;
                    break;
                }
            }

            if (!found) return false;

            // 24 iterations of bisection -> sub-millisecond accuracy on RSS orbits
            for (int i = 0; i < 24; i++)
            {
                double mid = (lo + hi) * 0.5;
                if (!Propagate(in e, mid - e.T0, out Vector3d midR, out _)) break;
                if (midR.magnitude <= targetRadius) hi = mid;
                else lo = mid;
                if (hi - lo < 0.05) break;
            }

            crossUT = hi;
            return true;
        }

        private static void Stumpff(double z, out double c, out double s)
        {
            if (z > 1e-6)
            {
                double sz = Math.Sqrt(z);
                c = (1.0 - Math.Cos(sz)) / z;
                s = (sz - Math.Sin(sz)) / (sz * z);
            }
            else if (z < -1e-6)
            {
                double sz = Math.Sqrt(-z);
                c = (Math.Cosh(sz) - 1.0) / (-z);
                s = (Math.Sinh(sz) - sz) / (sz * (-z));
            }
            else
            {
                c = 0.5 - z / 24.0 + z * z / 720.0;
                s = 1.0 / 6.0 - z / 120.0 + z * z / 5040.0;
            }
        }
    }
}
