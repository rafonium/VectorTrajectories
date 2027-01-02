using System;
using VectorTrajectories.Aero;
using VectorTrajectories.Core;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// Cached background-thread aerodynamic polar characterizer + shared NASA Energy Management
    /// physics laws (Mach/Energy AoA scheduling, Sutton-Graves thermal flux proxy, Equilibrium Glide
    /// & Thermal corridor bounds, and Shuttle-style phugoid + G/heat bank guards).
    /// Zero GC allocations; recomputes polar ONLY when vessel/aero snapshot/MaxAoA/class changes!
    /// </summary>
    public sealed class AeroPolarSolver
    {
        private const double Deg2Rad = Math.PI / 180.0;
        private const double Rad2Deg = 180.0 / Math.PI;

        // Cached polar key -> 0.000 ms on steady solves!
        private long _cachedFarVer = -999;
        private int _cachedStockSig = -999;
        private int _cachedBodyIdx = -1;
        private bool _cachedUseFar;
        private double _cachedMass = -1.0;
        private double _cachedMaxAoA = -1.0;
        private EntryVehicleClass _cachedClass = (EntryVehicleClass)(-1);
        private AeroPolarSummary _cachedPolar;

        public AeroPolarSummary GetOrCharacterize(
            FarAeroProvider far,
            SolveRequest req,
            in OrbitalPatchSeed patch,
            double massTonnes,
            EntryVehicleClass vehicleClass,
            double maxAoADeg)
        {
            double clampedMax = Math.Max(4.0, Math.Min(85.0, maxAoADeg));
            bool useFar = req.UseFar && req.FarOffMainThread && req.FarSnapshot != null;
            if (_cachedPolar.Valid &&
                _cachedFarVer == req.FarSnapshotVersion &&
                _cachedStockSig == req.StockAeroSignature &&
                _cachedBodyIdx == patch.BodyIndex &&
                _cachedUseFar == useFar &&
                Math.Abs(_cachedMass - massTonnes) < Math.Max(0.05, massTonnes * 0.02) &&
                Math.Abs(_cachedMaxAoA - clampedMax) < 0.25 &&
                _cachedClass == vehicleClass)
            {
                return _cachedPolar;
            }

            AeroPolarSummary polar = CharacterizeUncached(far, req, in patch, massTonnes, vehicleClass, clampedMax);
            _cachedFarVer = req.FarSnapshotVersion;
            _cachedStockSig = req.StockAeroSignature;
            _cachedBodyIdx = patch.BodyIndex;
            _cachedUseFar = useFar;
            _cachedMass = massTonnes;
            _cachedMaxAoA = clampedMax;
            _cachedClass = vehicleClass;
            _cachedPolar = polar;
            return polar;
        }

        public static AeroPolarSummary CharacterizeUncached(
            FarAeroProvider far,
            SolveRequest req,
            in OrbitalPatchSeed patch,
            double massTonnes,
            EntryVehicleClass vehicleClass,
            double maxAoADeg)
        {
            bool isStarship = vehicleClass == EntryVehicleClass.Starship;
            double clampedAoA = Math.Max(4.0, Math.Min(85.0, maxAoADeg));
            var summary = new AeroPolarSummary
            {
                Valid = false,
                MaxAoADeg = clampedAoA,
                BestLdAoADeg = vehicleClass == EntryVehicleClass.Spaceplane
                    ? Math.Min(clampedAoA, 15.0)
                    : clampedAoA,
                HypersonicLD = vehicleClass == EntryVehicleClass.Spaceplane ? 0.9 : (isStarship ? 0.35 : 0.20),
                SupersonicLD = vehicleClass == EntryVehicleClass.Spaceplane ? 1.8 : (isStarship ? 0.45 : 0.22),
                BallisticCoeffKgM2 = 400.0,
                EstMaxCrossrangeKm = patch.BodyRadius * 0.0001 * (vehicleClass == EntryVehicleClass.Spaceplane ? 1.5 : 0.4),
                HypersonicLiftAreaM2 = 10.0,
                HypersonicDragAreaM2 = 12.0,
                NaturalLiftSign = 1
            };

            StockAeroData atmo = req.StockData;
            if (!patch.HasAtmosphere || atmo == null || patch.AtmoDepth < 100.0 || massTonnes <= 1e-5)
                return summary;
            atmo.EnsureExactTableBaked();

            double vOrb = Math.Sqrt(patch.GravParam / Math.Max(1000.0, patch.BodyRadius));
            double altHyper = patch.AtmoDepth * 0.45;
            double altSuper = patch.AtmoDepth * 0.22;
            double rhoHyper = atmo.SampleDensity(altHyper);
            double rhoSuper = atmo.SampleDensity(altSuper);
            if (rhoHyper < 1e-9) { altHyper = patch.AtmoDepth * 0.30; rhoHyper = atmo.SampleDensity(altHyper); }
            if (rhoSuper < 1e-9) { altSuper = patch.AtmoDepth * 0.12; rhoSuper = atmo.SampleDensity(altSuper); }
            if (rhoHyper < 1e-9 || rhoSuper < 1e-9)
                return summary;

            double vHyper = Math.Max(1200.0, Math.Min(9500.0, vOrb * 0.82));
            double sosSuper = Math.Max(180.0, atmo.SampleSpeedOfSound(altSuper));
            double vSuper = Math.Min(vHyper * 0.7, sosSuper * 4.0);
            bool retro = vehicleClass == EntryVehicleClass.Capsule;

            // 1. Evaluate hypersonic point at user's AoA bound (MaxAoA for Plane/Capsule, MinAoA cruise for Starship)
            double aoaHyperRad = ToAoARad(clampedAoA, retro);
            EvaluateCanonicalTotal(far, req, in patch, atmo, vHyper, altHyper, aoaHyperRad, out double fVelH, out double fLiftH);

            double dragH = Math.Max(1e-6, -fVelH);
            double liftSign = fLiftH >= 0.0 ? 1.0 : -1.0;
            double qHyperKpa = 0.0005 * rhoHyper * vHyper * vHyper;
            double cdAH = dragH / Math.Max(1e-8, qHyperKpa);
            double clAH = Math.Abs(fLiftH) / Math.Max(1e-8, qHyperKpa);

            // For capsules (retrograde heatshield), check opposite sign if +displayDeg produces negative lift
            if (retro && fLiftH < -1e-5)
            {
                summary.NaturalLiftSign = -1;
            }
            else
            {
                summary.NaturalLiftSign = liftSign >= 0.0 ? 1 : -1;
            }

            summary.HypersonicDragAreaM2 = Math.Max(0.05, cdAH);
            summary.HypersonicLiftAreaM2 = Math.Max(0.0, clAH);
            summary.HypersonicLD = Math.Min(6.0, clAH / Math.Max(0.05, cdAH));
            summary.BallisticCoeffKgM2 = (massTonnes * 1000.0) / Math.Max(0.05, cdAH);

            // 2. Sweep supersonic polar inside the class's safe AoA band to auto-discover actual Best L/D AoA!
            //    - Spaceplane / Capsule: [2.5 deg .. MaxAoA]
            //    - Starship:             [MinAoA .. 85.0 deg] (NEVER dips below user's MinAoA safety floor!)
            double sweepMin = isStarship ? clampedAoA : 2.5;
            double sweepMax = isStarship ? 85.0 : Math.Max(4.5, clampedAoA);
            double bestAoADeg = isStarship
                ? clampedAoA
                : Math.Min(clampedAoA, vehicleClass == EntryVehicleClass.Spaceplane ? 12.0 : clampedAoA);
            double bestLD = -1.0;
            int steps = (sweepMax - sweepMin) > 0.5 ? 16 : 0;
            for (int i = 0; i <= steps; i++)
            {
                double aDeg = steps > 0 ? (sweepMin + (sweepMax - sweepMin) * (i / (double)steps)) : sweepMin;
                double aRad = ToAoARad(aDeg, retro);
                EvaluateCanonicalTotal(far, req, in patch, atmo, vSuper, altSuper, aRad, out double fVelS, out double fLiftS);
                double dS = Math.Max(1e-6, -fVelS);
                double ld = Math.Abs(fLiftS) / dS;
                if (ld > bestLD)
                {
                    bestLD = ld;
                    bestAoADeg = aDeg;
                }
            }

            summary.BestLdAoADeg = isStarship
                ? Math.Max(clampedAoA, Math.Min(85.0, bestAoADeg))
                : Math.Max(2.5, Math.Min(clampedAoA, bestAoADeg));
            summary.SupersonicLD = Math.Min(12.0, Math.Max(0.0, bestLD));

            // Loh / Sanger physics-based crossrange estimate (scales automatically from Kerbin to RSS Earth/Mars!)
            double ldEff = 0.65 * summary.HypersonicLD + 0.35 * Math.Min(summary.SupersonicLD, summary.HypersonicLD * 1.8 + 0.2);
            double crRad = (Math.PI * Math.PI / 48.0) * ldEff * ldEff;
            // Clamp to realistic half-hemisphere cap and add small lower floor for very low L/D trim
            crRad = Math.Max(0.004, Math.Min(0.65, crRad));
            summary.EstMaxCrossrangeKm = (crRad * patch.BodyRadius) * 0.001;
            summary.Valid = true;
            return summary;
        }

        private static void EvaluateCanonicalTotal(
            FarAeroProvider far,
            SolveRequest req,
            in OrbitalPatchSeed patch,
            StockAeroData atmo,
            double speed,
            double alt,
            double aoaRad,
            out double fAlongVelKN,
            out double fLiftUpKN)
        {
            if (req.UseFar && req.FarOffMainThread && req.FarSnapshot != null && far != null)
            {
                far.EvaluateCanonicalDragLiftWorker(req, in patch, atmo, speed, alt, aoaRad, out fAlongVelKN, out fLiftUpKN);
                if (atmo.HasFlapWings)
                {
                    StockAeroProvider.EvaluateCanonicalStockWorker(atmo, speed, alt, aoaRad, flapsOnly: true, out double fv, out double fl);
                    fAlongVelKN += fv;
                    fLiftUpKN += fl;
                }
            }
            else
            {
                StockAeroProvider.EvaluateCanonicalStockWorker(atmo, speed, alt, aoaRad, flapsOnly: false, out fAlongVelKN, out fLiftUpKN);
            }
        }

        private static double ToAoARad(double displayDeg, bool retro)
        {
            double rad = Math.Max(-89.0, Math.Min(89.0, displayDeg)) * Deg2Rad;
            if (!retro) return rad;
            // For retrograde capsule, negative display offset tilts heatshield so lift points UP (positive velUp)
            return rad >= 0.0 ? (-Math.PI + rad) : (Math.PI + rad);
        }

        /// <summary>
        /// Evaluates smooth C1 NASA Mach/Energy-scheduled Angle of Attack (radians).
        /// Shared identically by TrajectorySolver, DeorbitPlanner, and ReentryBankController!
        /// </summary>
        public static double EvaluateScheduledAoARad(
            EntryVehicleClass vehicleClass,
            double mach,
            double maxAoADeg,
            double bestLdAoADeg,
            double aoaTrimDeg)
        {
            double maxA = Math.Max(4.0, Math.Min(85.0, maxAoADeg));
            double glideA = Math.Max(4.0, Math.Min(maxA, bestLdAoADeg));
            double deg;

            switch (vehicleClass)
            {
                case EntryVehicleClass.Spaceplane:
                {
                    // Classic Space Shuttle / Lifting Body energy schedule:
                    // M >= 12: hold MaxAoA (peak heating thermal shield protection)
                    // M 12 -> 3.0: smooth C1 cosine transition to optimal L/D glide AoA
                    // M < 3.0: hold bestLdAoA for crisp supersonic/TAEM glide
                    if (mach >= 12.0)
                        deg = maxA;
                    else if (mach <= 3.0)
                        deg = glideA;
                    else
                    {
                        double t = (mach - 3.0) / 9.0;
                        double s = 0.5 * (1.0 - Math.Cos(t * Math.PI));
                        deg = glideA + (maxA - glideA) * s;
                    }
                    deg = Math.Max(4.0, Math.Min(maxA, deg + aoaTrimDeg));
                    return deg * Deg2Rad;
                }

                case EntryVehicleClass.Starship:
                {
                    // Starship MIN AoA profile (safe operating band [minA .. 85 deg]):
                    // - Hypersonic (Mach >= 4.0): cruise at MinAoA for max safe L/D glide & crossrange authority!
                    // - Supersonic transition (Mach 4.0 -> 1.5): smooth C1 cosine pitch-up to 82 deg belly-flop
                    //   BEFORE transonic shockwaves so flaps stay rock-solid into SkydiverGlide -> Flip -> Landing.
                    // - AoA Energy Modulation (aoaTrimDeg > 0): pitches UP toward 85 deg to bleed overshoot energy,
                    //   while strictly respecting MinAoA as an inviolable lower safety floor!
                    double minA = maxA;
                    double terminalDeg = Math.Max(minA, 82.0);
                    double baseDeg;
                    if (mach >= 4.0)
                        baseDeg = minA;
                    else if (mach <= 1.5)
                        baseDeg = terminalDeg;
                    else
                    {
                        double t = (4.0 - mach) / 2.5;
                        double s = 0.5 * (1.0 - Math.Cos(t * Math.PI));
                        baseDeg = minA + (terminalDeg - minA) * s;
                    }
                    deg = Math.Max(minA, Math.Min(85.0, baseDeg + aoaTrimDeg));
                    return deg * Deg2Rad;
                }

                default: // EntryVehicleClass.Capsule
                {
                    // Retrograde lifting entry: hold trimmed MaxAoA above Mach 2.5, smoothly zero AoA for chute deploy!
                    if (mach >= 2.5)
                        deg = maxA;
                    else if (mach <= 1.2)
                        deg = 0.0;
                    else
                    {
                        double t = (mach - 1.2) / 1.3;
                        deg = maxA * (0.5 * (1.0 - Math.Cos(t * Math.PI)));
                    }
                    deg = Math.Max(0.0, Math.Min(maxA, deg + aoaTrimDeg * 0.5));
                    // Retrograde nose attitude producing POSITIVE lift-up when banked at 0 deg!
                    return (-Math.PI + deg * Deg2Rad);
                }
            }
        }

        /// <summary>
        /// Body-velocity-adaptive convective heat flux ceiling (kW/m^2 at ~1m effective nose radius).
        /// RSS Earth Spaceplane TPS (~2400K radiative limit) = 1350 kW/m^2; Starship = 1820 kW/m^2; Capsule = 2565 kW/m^2.
        /// Scales cleanly across Kerbin, Mars, Earth, and Titan!
        /// </summary>
        public static double ComputeThermalLimitKwM2(double bodyRadius, double gravParam, EntryVehicleClass vehicleClass)
        {
            double vOrb = Math.Sqrt(gravParam / Math.Max(1000.0, bodyRadius));
            double vRatio = Math.Max(0.25, vOrb / 7905.0);
            double classMult = vehicleClass == EntryVehicleClass.Spaceplane ? 1.0
                : (vehicleClass == EntryVehicleClass.Starship ? 1.35 : 1.90);
            return Math.Max(25.0, 1350.0 * classMult * Math.Pow(vRatio, 2.05));
        }

        /// <summary>
        /// Physically scaled Sutton-Graves convective heating proxy normalized to vehicle thermal ceiling (1.0 = design limit).
        /// </summary>
        public static double ComputeConvectiveHeatNorm(
            double rho,
            double airSpeed,
            double bodyRadius,
            double gravParam,
            EntryVehicleClass vehicleClass)
        {
            if (rho <= 1e-10 || airSpeed < 200.0) return 0.0;
            // Sutton-Graves stagnation flux proxy (kW/m^2 for ~1m effective nose radius)
            double qDotKwM2 = 1.7415e-7 * Math.Sqrt(rho) * airSpeed * airSpeed * airSpeed;
            double limitKwM2 = ComputeThermalLimitKwM2(bodyRadius, gravParam, vehicleClass);
            return qDotKwM2 / limitKwM2;
        }

        /// <summary>
        /// Evaluates Space Shuttle / NASA FNPEG Path-Constraint Guard (Peak-G + Thermal ceiling) AND
        /// hypersonic Phugoid Altitude-Rate damping on cos(bank).
        /// Identical function used by BOTH the RK4 background predictor and live ReentryBankController!
        /// </summary>
        public static double ApplyCorridorAndPhugoidGuard(
            double baseCosBank,
            double minCosBank,
            double airSpeed,
            double vertSpeed,
            double aeroG,
            double heatNorm,
            double maxGLimit,
            double vOrb,
            double qKpa,
            out bool pathConstrained)
        {
            pathConstrained = false;
            double effCos = baseCosBank;

            // 1. Hypersonic Phugoid (altitude bounce / skip) damping:
            //    When bouncing UP (vertSpeed > +12 m/s), bank slightly deeper to arrest skip oscillation.
            //    When plunging steeply (vertSpeed < -160 m/s), loft slightly to smooth into equilibrium glide.
            if (qKpa >= 0.15 && airSpeed > vOrb * 0.28)
            {
                double vScale = Math.Max(100.0, vOrb * 0.032); // ~250 m/s on Earth, ~75 m/s on Kerbin
                double hDotBias = 0.0;
                if (vertSpeed > 12.0)
                {
                    hDotBias = -Math.Min(0.32, ((vertSpeed - 12.0) / vScale) * 0.45);
                }
                else if (vertSpeed < -150.0)
                {
                    hDotBias = Math.Min(0.28, ((-vertSpeed - 150.0) / vScale) * 0.35);
                }
                effCos += hDotBias;
            }

            // 2. Thermal / Peak-G Corridor Lower-Wall Guard (loft toward lift-up cos=1 when approaching limits!)
            double gLim = Math.Max(1.8, maxGLimit);
            double gRatio = aeroG / gLim;
            double pressure = 0.0;
            if (gRatio > 0.78)
                pressure = Math.Max(pressure, (gRatio - 0.78) / 0.22);
            if (heatNorm > 0.80)
                pressure = Math.Max(pressure, (heatNorm - 0.80) / 0.20);

            if (pressure > 0.0 && vertSpeed < 25.0)
            {
                double loft = Math.Min(1.0, pressure * 0.90);
                effCos = effCos + (1.0 - effCos) * loft;
                pathConstrained = true;
            }

            return Math.Max(minCosBank, Math.Min(1.0, effCos));
        }

        /// <summary>
        /// Computes approximate NASA Entry Corridor upper (Equilibrium Glide / Skip) and lower
        /// (Thermal + Peak-G) boundary altitudes at a given airspeed for visualization on the Energy Corridor chart.
        /// O(log N) binary search over the precomputed 256-point StockAeroData density table (0 B GC!).
        /// </summary>
        public static void ComputeCorridorBoundsAlt(
            StockAeroData atmo,
            in AeroPolarSummary polar,
            double massTonnes,
            double airSpeed,
            double bodyRadius,
            double gravParam,
            EntryVehicleClass vehicleClass,
            double maxGLimit,
            out float equilGlideAlt,
            out float thermalFloorAlt)
        {
            equilGlideAlt = 0f;
            thermalFloorAlt = 0f;
            if (atmo == null || atmo.AtmoDepth < 100.0 || airSpeed < 100.0 || massTonnes <= 1e-5)
                return;

            double v2 = airSpeed * airSpeed;
            double g0 = gravParam / (bodyRadius * bodyRadius);
            double vOrbSq = gravParam / bodyRadius;

            // Upper wall: Equilibrium Glide where Full Lift-Up balances net gravity (1 - v^2/vOrb^2) * m * g
            // F_kN = qKpa * ClA = 0.0005 * rho * v^2 * ClA  =>  rho = 2000 * F_kN / (ClA * v^2)
            double netGravKN = massTonnes * g0 * Math.Max(0.03, 1.0 - (v2 / Math.Max(1.0, vOrbSq)));
            double liftArea = Math.Max(0.25, polar.HypersonicLiftAreaM2);
            double rhoEquil = (2000.0 * netGravKN) / Math.Max(1.0, liftArea * v2);
            equilGlideAlt = (float)FindAltForDensity(atmo, rhoEquil);

            // Lower wall: tighter of Thermal ceiling (HeatNorm = 1.0) and G-load ceiling (aeroG = maxGLimit)
            double limitKwM2 = ComputeThermalLimitKwM2(bodyRadius, gravParam, vehicleClass);
            double sqrtRhoTherm = limitKwM2 / Math.Max(1e-6, 1.7415e-7 * v2 * airSpeed);
            double rhoTherm = sqrtRhoTherm * sqrtRhoTherm;

            double totalArea = Math.Max(0.25, Math.Sqrt(polar.HypersonicDragAreaM2 * polar.HypersonicDragAreaM2 + liftArea * liftArea));
            double maxForceKN = massTonnes * Math.Max(1.8, maxGLimit) * 9.80665;
            double rhoG = (2000.0 * maxForceKN) / Math.Max(1.0, totalArea * v2);

            double rhoFloor = Math.Min(rhoTherm, rhoG);
            thermalFloorAlt = (float)FindAltForDensity(atmo, rhoFloor);
            if (equilGlideAlt < thermalFloorAlt)
                equilGlideAlt = Math.Min((float)atmo.AtmoDepth, thermalFloorAlt + (float)(atmo.AtmoDepth * 0.06));
        }

        private static double FindAltForDensity(StockAeroData atmo, double targetRho)
        {
            if (targetRho <= atmo.DensityTable[StockAeroData.AltSamples - 1])
                return atmo.AtmoDepth;
            if (targetRho >= atmo.DensityTable[0])
                return 0.0;

            int lo = 0;
            int hi = StockAeroData.AltSamples - 1;
            while (hi - lo > 1)
            {
                int mid = (lo + hi) >> 1;
                if (atmo.DensityTable[mid] > targetRho) lo = mid;
                else hi = mid;
            }
            double r0 = atmo.DensityTable[lo];
            double r1 = atmo.DensityTable[hi];
            double frac = (r0 - targetRho) / Math.Max(1e-12, r0 - r1);
            frac = Math.Max(0.0, Math.Min(1.0, frac));
            return ((lo + frac) / (StockAeroData.AltSamples - 1.0)) * atmo.AtmoDepth;
        }
    }
}
