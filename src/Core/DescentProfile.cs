using System;

namespace VectorTrajectories.Core
{
    public sealed class DescentBand
    {
        private double _angleRad;
        private bool _retrograde;
        public bool Horizon;

        public double AngleRad
        {
            get => _angleRad;
            set
            {
                _angleRad = ClampAngleRad(value);
                _retrograde = Math.Abs(_angleRad) > Math.PI * 0.5;
            }
        }

        public double AngleDeg
        {
            get => _angleRad * (180.0 / Math.PI);
            set => AngleRad = value * (Math.PI / 180.0);
        }

        /// <summary>
        /// Effective display angle in [-90, +90] relative to prograde (if !Retrograde) or retrograde (if Retrograde).
        /// </summary>
        public double DisplayAngleDeg
        {
            get
            {
                double a = _angleRad;
                if (Math.Abs(a) > Math.PI * 0.5)
                    a = a < 0.0 ? (-Math.PI - a) : (Math.PI - a);
                return a * (180.0 / Math.PI);
            }
            set
            {
                double clamped = Math.Max(-90.0, Math.Min(90.0, value));
                double rad = clamped * (Math.PI / 180.0);
                if (_retrograde)
                    _angleRad = rad < 0.0 ? (-Math.PI - rad) : (Math.PI - rad);
                else
                    _angleRad = rad;
            }
        }

        public bool Retrograde
        {
            get => _retrograde;
            set
            {
                if (_retrograde == value) return;
                _retrograde = value;
                if ((_retrograde && Math.Abs(_angleRad) < Math.PI * 0.5) ||
                    (!_retrograde && Math.Abs(_angleRad) > Math.PI * 0.5))
                {
                    _angleRad = _angleRad < 0.0 ? (-Math.PI - _angleRad) : (Math.PI - _angleRad);
                }
            }
        }

        public DescentBandSnapshot Snapshot() => new DescentBandSnapshot
        {
            AngleRad = _angleRad,
            Horizon = Horizon,
            Retrograde = _retrograde
        };

        public static double EvaluateBandAoA(in DescentBandSnapshot b, Vector3d relPos, Vector3d airVel)
        {
            if (!b.Horizon)
                return b.AngleRad;
            double pm = relPos.magnitude;
            double vm = airVel.magnitude;
            if (pm < 1e-6 || vm < 1e-6) return b.AngleRad;
            double cos = Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(relPos, airVel) / (pm * vm)));
            return Math.Acos(cos) - Math.PI * 0.5 + b.AngleRad;
        }

        private static double ClampAngleRad(double r)
        {
            if (double.IsNaN(r) || double.IsInfinity(r)) return Math.PI;
            while (r > Math.PI) r -= Math.PI * 2.0;
            while (r < -Math.PI) r += Math.PI * 2.0;
            return r;
        }
    }

    /// <summary>
    /// 4-band atmospheric descent attitude profile (Entry >50%, High 25-50%, Low 5-25%, Final <5%).
    /// Thread-safe evaluation from immutable DescentBandSnapshot values.
    /// </summary>
    public sealed class DescentProfileState
    {
        public readonly DescentBand Entry = new DescentBand();
        public readonly DescentBand High = new DescentBand();
        public readonly DescentBand Low = new DescentBand();
        public readonly DescentBand Final = new DescentBand();

        public DescentProfileState(bool defaultRetrograde = true)
        {
            Reset(defaultRetrograde ? Math.PI : 0.0);
        }

        public bool IsAllPrograde => !Entry.Retrograde && !High.Retrograde && !Low.Retrograde && !Final.Retrograde;
        public bool IsAllRetrograde => Entry.Retrograde && High.Retrograde && Low.Retrograde && Final.Retrograde;

        public DescentBand GetBand(int index)
        {
            switch (index)
            {
                case 0: return Entry;
                case 1: return High;
                case 2: return Low;
                default: return Final;
            }
        }

        public void Reset(double angleRad = Math.PI)
        {
            bool retro = Math.Abs(angleRad) > Math.PI * 0.5;
            for (int i = 0; i < 4; i++)
            {
                var b = GetBand(i);
                b.Horizon = false;
                b.Retrograde = retro;
                b.AngleRad = angleRad;
            }
        }

        public void CopyToRequest(SolveRequest req)
        {
            req.Entry = Entry.Snapshot();
            req.High = High.Snapshot();
            req.Low = Low.Snapshot();
            req.Final = Final.Snapshot();
        }

        public static double EvaluateAoA(
            double altitude, double atmoDepth,
            Vector3d relPos, Vector3d airVel,
            in DescentBandSnapshot entry, in DescentBandSnapshot high,
            in DescentBandSnapshot low, in DescentBandSnapshot final)
        {
            double frac = atmoDepth > 1.0 ? Math.Max(0.0, Math.Min(1.0, altitude / atmoDepth)) : 0.0;
            if (frac > 0.5)
            {
                double t = Math.Min(1.0, (frac - 0.5) * 2.0);
                double a0 = DescentBand.EvaluateBandAoA(in high, relPos, airVel);
                double a1 = DescentBand.EvaluateBandAoA(in entry, relPos, airVel);
                return LerpAngleRad(a0, a1, t);
            }
            if (frac > 0.25)
            {
                double t = frac * 4.0 - 1.0;
                double a0 = DescentBand.EvaluateBandAoA(in low, relPos, airVel);
                double a1 = DescentBand.EvaluateBandAoA(in high, relPos, airVel);
                return LerpAngleRad(a0, a1, t);
            }
            if (frac > 0.05)
            {
                double t = (frac - 0.05) * 5.0;
                double a0 = DescentBand.EvaluateBandAoA(in final, relPos, airVel);
                double a1 = DescentBand.EvaluateBandAoA(in low, relPos, airVel);
                return LerpAngleRad(a0, a1, t);
            }
            return DescentBand.EvaluateBandAoA(in final, relPos, airVel);
        }

        private static double LerpAngleRad(double a0, double a1, double t)
        {
            double diff = a1 - a0;
            while (diff > Math.PI) diff -= Math.PI * 2.0;
            while (diff < -Math.PI) diff += Math.PI * 2.0;
            return a0 + diff * t;
        }
    }
}
