using System;
using VectorTrajectories.Aero;
using VectorTrajectories.Core;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// Shared zero-allocation 3-DOF NASA FNPEG Lifting Entry Propagator used identically by both
    /// live TrajectorySolver and on-demand Multi-Orbit DeorbitPlanner.
    /// Features:
    /// - Linear energy-scheduled bank magnitude |sigma(e)| = sigma0 + s*(sigmaF - sigma0)
    /// - Full 3-DOF vertical (cos) AND lateral (sin) aerodynamic lift
    /// - Embedded rate-limited S-turn roll reversal logic (recording R1..R8 reversal waypoints!)
    /// - Mach/Energy-scheduled AoA (or legacy 4-band DescentProfile) + optional secondary AoA trim
    /// - Space Shuttle / FNPEG Path-Constraint Guard (Thermal + Peak-G) & Phugoid (hDot) damping
    /// - TAEM Energy Gate downrange evaluation (Spaceplane standoff / Starship belly-flop / Capsule impact)
    /// - Online (dragBias, liftBias) calibration support
    /// </summary>
    public static class EntryPropagator
    {
        public struct TrialResult
        {
            public bool Impacted;
            public bool SkippedOut;
            public bool HitTaemGate;
            public double DownrangeErrMeters;
            public double CrossrangeErrMeters;
            public double TotalMissMeters;
            public double PeakG;
            public double PeakHeatNorm;
            public bool PathConstrained;
            public double EndUT;
            public double EndAlt;
            public double EndAirSpeed;
            public Vector3d EndLocalPos;
            public Vector3d ExitPos;
            public Vector3d ExitVel;
            public int ReversalCount;
        }

        public struct FnpegSolution
        {
            public double Sigma0Rad;
            public double SigmaFRad;
            public double AoATrimDeg;
            public double CorridorMarginPct;
            public double MinRangeErrMeters;
            public double MaxRangeErrMeters;
            public bool SaturatedShort;
            public bool SaturatedLong;
        }

        private const double Deg2Rad = Math.PI / 180.0;
        private const double Rad2Deg = 180.0 / Math.PI;
        private const double MinQForBankKpa = 0.12;
        private const double ReversalCooldownSec = 14.0;

        /// <summary>
        /// Resolves the target safe altitude (m AGL) for Spaceplane 3D Imaginary-Line Sky Gate targeting:
        /// 10.0 km AGL on RSS Earth (140 km atmo), auto-scaled to 5.0 km AGL on Stock Kerbin (70 km atmo).
        /// Returns 0 for Starship (Mach-gated) and Capsule (surface impact).
        /// </summary>
        public static double ResolveSkyGateAltMeters(in OrbitalPatchSeed patch, in EnergyGuidanceConfig energy)
        {
            if (!energy.Enabled || energy.VehicleClass != EntryVehicleClass.Spaceplane || !patch.HasAtmosphere || patch.AtmoDepth < 1000.0)
                return 0.0;
            if (energy.SkyGateAltMeters > 100.0)
                return Math.Min(patch.AtmoDepth * 0.35, energy.SkyGateAltMeters);
            return Math.Max(4200.0, Math.Min(10000.0, patch.AtmoDepth * 0.0715));
        }

        /// <summary>
        /// Computes normalized specific energy progress s in [0, 1] from entry state (e0) to TAEM/Sky Gate target energy (eF).
        /// </summary>
        public static double ComputeEnergyBounds(
            in OrbitalPatchSeed patch,
            Vector3d entryPos,
            Vector3d entryVel,
            StockAeroData atmo,
            double taemCutoffMach,
            double skyGateAltMeters,
            out double e0,
            out double eF)
        {
            double r0 = Math.Max(patch.BodyRadius, entryPos.magnitude);
            Vector3d air0 = entryVel - Vector3d.Cross(patch.BodyAngularVel, entryPos);
            e0 = 0.5 * air0.sqrMagnitude - patch.GravParam / r0;

            double taemAlt;
            double vTaem;
            if (skyGateAltMeters > 100.0)
            {
                taemAlt = skyGateAltMeters;
                double sosGate = atmo != null ? Math.Max(180.0, atmo.SampleSpeedOfSound(taemAlt)) : 298.0;
                double gateMach = Math.Max(0.85, Math.Min(1.35, taemCutoffMach > 0.25 ? taemCutoffMach * 0.65 : 1.15));
                vTaem = gateMach * sosGate;
            }
            else
            {
                taemAlt = taemCutoffMach > 0.25 ? Math.Min(patch.AtmoDepth * 0.20, Math.Max(3000.0, patch.AtmoDepth * 0.14)) : 0.0;
                double sosTaem = atmo != null ? Math.Max(180.0, atmo.SampleSpeedOfSound(taemAlt)) : 295.0;
                vTaem = Math.Max(60.0, taemCutoffMach * sosTaem);
            }
            eF = 0.5 * vTaem * vTaem - patch.GravParam / (patch.BodyRadius + taemAlt);

            double span = e0 - eF;
            return span > 1e4 ? span : 1e4;
        }

        public static double ComputeTerminalBankRad(double maxBankRad)
        {
            // Moderate terminal bank magnitude at TAEM so vessel approaches gate calm & upright with reserve authority!
            return Math.Min(maxBankRad * 0.42, 26.0 * Deg2Rad);
        }

        /// <summary>
        /// Warm-started 1D NASA FNPEG predictor-corrector solving sigma0 in [0..MaxBank] (plus optional
        /// secondary AoA trim on low-L/D craft when bank saturates) so the 3-DOF S-turn trajectory hits
        /// the TAEM Energy Gate cleanly. Max 5 lightweight scalar trials (~1-2 in steady state!).
        /// </summary>
        public static FnpegSolution SolveFnpeg(
            FarAeroProvider far,
            SolveRequest req,
            in OrbitalPatchSeed patch,
            in AeroPolarSummary polar,
            Vector3d entryPos,
            Vector3d entryVel,
            double entryUT,
            double maxEndUT,
            double invMass,
            QuatD invBodyRot,
            Vector3d refLocalPos,
            Vector3d refLocalVel,
            double dragBias,
            double liftBias,
            ref double warmSigma0Rad)
        {
            double maxBank = Math.Max(0.0, Math.Min(Math.PI * 0.97, req.Energy.MaxBankRad));
            double sigmaF = ComputeTerminalBankRad(maxBank);
            var sol = new FnpegSolution
            {
                Sigma0Rad = Math.Max(0.0, Math.Min(maxBank, warmSigma0Rad)),
                SigmaFRad = sigmaF,
                AoATrimDeg = 0.0,
                CorridorMarginPct = 50.0
            };

            if (maxBank < 0.02)
                return sol;

            double s0 = sol.Sigma0Rad;
            TrialResult t0 = SimulateTrial(
                far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                invBodyRot, refLocalPos, refLocalVel, s0, sigmaF, 0.0,
                enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                dragBias: dragBias, liftBias: liftBias,
                outBuf: null, previewPts: null, previewCap: 0, out _);

            double e0 = t0.DownrangeErrMeters;
            double tol = Math.Max(350.0, patch.BodyRadius * 0.00018); // ~1.1 km on RSS Earth, ~350 m on Kerbin

            double bestS = s0;
            double bestAbsE = Math.Abs(e0);
            double bestE = e0;

            if (bestAbsE > tol)
            {
                // Direction: e0 > 0 (overshoot / too much energy) -> INCREASE bank magnitude s
                //            e0 < 0 (undershoot / too little energy) -> DECREASE bank magnitude s
                double step = Math.Min(0.45, maxBank * 0.35);
                double s1 = e0 > 0.0 ? Math.Min(maxBank, s0 + step) : Math.Max(0.0, s0 - step);
                if (Math.Abs(s1 - s0) < 0.01)
                    s1 = s0 > maxBank * 0.5 ? Math.Max(0.0, s0 - step) : Math.Min(maxBank, s0 + step);

                TrialResult t1 = SimulateTrial(
                    far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                    invBodyRot, refLocalPos, refLocalVel, s1, sigmaF, 0.0,
                    enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                    dragBias: dragBias, liftBias: liftBias,
                    outBuf: null, previewPts: null, previewCap: 0, out _);
                double e1 = t1.DownrangeErrMeters;

                if (Math.Abs(e1) < bestAbsE) { bestAbsE = Math.Abs(e1); bestS = s1; bestE = e1; }

                double loS = 0.0, loE = 0.0, hiS = 0.0, hiE = 0.0;
                bool bracketed = false;

                if (e0 * e1 <= 0.0)
                {
                    bracketed = true;
                    if (s0 < s1) { loS = s0; loE = e0; hiS = s1; hiE = e1; }
                    else { loS = s1; loE = e1; hiS = s0; hiE = e0; }
                }
                else if (bestAbsE > tol)
                {
                    // Probe the appropriate extreme boundary (0 deg or MaxBank) as trial 3
                    bool improvedTowardS1 = Math.Abs(e1) < Math.Abs(e0);
                    double boundS = improvedTowardS1
                        ? (s1 > s0 ? maxBank : 0.0)
                        : (s1 > s0 ? 0.0 : maxBank);

                    if (Math.Abs(boundS - s0) > 0.01 && Math.Abs(boundS - s1) > 0.01)
                    {
                        TrialResult tB = SimulateTrial(
                            far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                            invBodyRot, refLocalPos, refLocalVel, boundS, sigmaF, 0.0,
                            enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                            dragBias: dragBias, liftBias: liftBias,
                            outBuf: null, previewPts: null, previewCap: 0, out _);
                        double eB = tB.DownrangeErrMeters;
                        if (Math.Abs(eB) < bestAbsE) { bestAbsE = Math.Abs(eB); bestS = boundS; bestE = eB; }

                        if (eB * e1 <= 0.0)
                        {
                            bracketed = true;
                            if (boundS < s1) { loS = boundS; loE = eB; hiS = s1; hiE = e1; }
                            else { loS = s1; loE = e1; hiS = boundS; hiE = eB; }
                        }
                    }
                }

                // Up to 4 safeguarded secant/bisection refinements inside [loS, hiS] for sub-km TAEM precision!
                if (bracketed && bestAbsE > tol)
                {
                    for (int iter = 0; iter < 4; iter++)
                    {
                        double span = hiS - loS;
                        if (span < 0.004) break;
                        double denom = hiE - loE;
                        double frac = Math.Abs(denom) > 1.0 ? (-loE / denom) : 0.5;
                        if (double.IsNaN(frac) || frac < 0.16 || frac > 0.84) frac = 0.5;
                        double midS = loS + span * frac;

                        TrialResult tM = SimulateTrial(
                            far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                            invBodyRot, refLocalPos, refLocalVel, midS, sigmaF, 0.0,
                            enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                            dragBias: dragBias, liftBias: liftBias,
                            outBuf: null, previewPts: null, previewCap: 0, out _);
                        double midE = tM.DownrangeErrMeters;

                        if (Math.Abs(midE) < bestAbsE) { bestAbsE = Math.Abs(midE); bestS = midS; bestE = midE; }
                        if (bestAbsE <= tol) break;

                        if (loE * midE <= 0.0) { hiS = midS; hiE = midE; }
                        else { loS = midS; loE = midE; }
                    }
                }
            }

            // Secondary AoA Energy Modulation (crucial for Starship [MinAoA..85] drag-braking or saturated spaceplanes!):
            // - Spaceplane / Capsule: +/-6 deg trim when bank saturates against 0 deg or MaxBank.
            // - Starship: MinAoA is a hard lower floor! On overshoot (satLong), bracketed upward pitch-up toward 85 deg
            //   acts as a massive aerodynamic speedbrake; on undershoot (satShort), never dips below MinAoA (only pitches
            //   slightly up toward BestLdAoA if MinAoA was set below actual peak-L/D!).
            double bestAoATrim = 0.0;
            bool satShort = bestS <= 0.02 && bestE < -tol * 1.5;
            bool satLong = bestS >= maxBank - 0.02 && bestE > tol * 1.5;
            bool isStarship = req.Energy.VehicleClass == EntryVehicleClass.Starship;
            double starshipMinAoA = Math.Max(4.0, Math.Min(85.0, req.Energy.MaxAoADeg));
            double starshipMaxUpTrim = isStarship ? Math.Max(0.0, 85.0 - starshipMinAoA) : 0.0;

            if (req.Energy.EnableAoAModulation && req.Energy.UseAutoAoASchedule && (satShort || satLong))
            {
                if (isStarship)
                {
                    if (satLong && starshipMaxUpTrim > 1.0)
                    {
                        double trimBestErr = bestE;
                        double trimBestAbs = bestAbsE;
                        double probe1 = Math.Min(starshipMaxUpTrim, Math.Max(10.0, starshipMaxUpTrim * 0.58));

                        TrialResult t1 = SimulateTrial(
                            far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                            invBodyRot, refLocalPos, refLocalVel, bestS, sigmaF, probe1,
                            enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                            dragBias: dragBias, liftBias: liftBias,
                            outBuf: null, previewPts: null, previewCap: 0, out _);
                        double e1 = t1.DownrangeErrMeters;
                        if (Math.Abs(e1) < trimBestAbs) { trimBestAbs = Math.Abs(e1); trimBestErr = e1; bestAoATrim = probe1; }

                        double loT = 0.0, loTE = bestE, hiT = probe1, hiTE = e1;
                        bool brk = bestE * e1 <= 0.0;

                        if (!brk && e1 > tol && probe1 < starshipMaxUpTrim - 1.0)
                        {
                            TrialResult t2 = SimulateTrial(
                                far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                                invBodyRot, refLocalPos, refLocalVel, bestS, sigmaF, starshipMaxUpTrim,
                                enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                                dragBias: dragBias, liftBias: liftBias,
                                outBuf: null, previewPts: null, previewCap: 0, out _);
                            double e2 = t2.DownrangeErrMeters;
                            if (Math.Abs(e2) < trimBestAbs) { trimBestAbs = Math.Abs(e2); trimBestErr = e2; bestAoATrim = starshipMaxUpTrim; }
                            if (e1 * e2 <= 0.0)
                            {
                                loT = probe1; loTE = e1; hiT = starshipMaxUpTrim; hiTE = e2;
                                brk = true;
                            }
                        }

                        if (brk && trimBestAbs > tol)
                        {
                            for (int it = 0; it < 2; it++)
                            {
                                double dTE = hiTE - loTE;
                                double frac = Math.Abs(dTE) > 1.0 ? (-loTE / dTE) : 0.5;
                                if (double.IsNaN(frac) || frac < 0.15 || frac > 0.85) frac = 0.5;
                                double midT = loT + (hiT - loT) * frac;
                                TrialResult tM = SimulateTrial(
                                    far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                                    invBodyRot, refLocalPos, refLocalVel, bestS, sigmaF, midT,
                                    enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                                    dragBias: dragBias, liftBias: liftBias,
                                    outBuf: null, previewPts: null, previewCap: 0, out _);
                                double eM = tM.DownrangeErrMeters;
                                if (Math.Abs(eM) < trimBestAbs) { trimBestAbs = Math.Abs(eM); trimBestErr = eM; bestAoATrim = midT; }
                                if (trimBestAbs <= tol) break;
                                if (loTE * eM <= 0.0) { hiT = midT; hiTE = eM; }
                                else { loT = midT; loTE = eM; }
                            }
                        }

                        bestE = trimBestErr;
                        bestAbsE = trimBestAbs;
                    }
                    else if (satShort && polar.Valid && polar.BestLdAoADeg > starshipMinAoA + 1.5)
                    {
                        // Rare case: user set MinAoA below actual peak-L/D angle -> gently pitch UP toward BestLdAoA
                        // (strictly respecting MinAoA floor!)
                        double candTrim = Math.Min(starshipMaxUpTrim, Math.Min(15.0, polar.BestLdAoADeg - starshipMinAoA));
                        TrialResult tA = SimulateTrial(
                            far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                            invBodyRot, refLocalPos, refLocalVel, bestS, sigmaF, candTrim,
                            enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                            dragBias: dragBias, liftBias: liftBias,
                            outBuf: null, previewPts: null, previewCap: 0, out _);
                        if (Math.Abs(tA.DownrangeErrMeters) < bestAbsE)
                        {
                            if (bestE * tA.DownrangeErrMeters <= 0.0)
                            {
                                double frac = Math.Max(0.1, Math.Min(0.95, Math.Abs(bestE) / Math.Max(1.0, Math.Abs(bestE - tA.DownrangeErrMeters))));
                                bestAoATrim = candTrim * frac;
                            }
                            else
                            {
                                bestAoATrim = candTrim;
                            }
                        }
                    }
                }
                else
                {
                    double maxTrim = 6.0;
                    double candTrim = satLong ? maxTrim : -maxTrim;
                    TrialResult tA = SimulateTrial(
                        far, req, in patch, in polar, entryPos, entryVel, entryUT, maxEndUT, invMass,
                        invBodyRot, refLocalPos, refLocalVel, bestS, sigmaF, candTrim,
                        enableSTurns: true, forcedSign: req.Energy.InitialBankSign,
                        dragBias: dragBias, liftBias: liftBias,
                        outBuf: null, previewPts: null, previewCap: 0, out _);

                    if (Math.Abs(tA.DownrangeErrMeters) < bestAbsE)
                    {
                        if (bestE * tA.DownrangeErrMeters <= 0.0)
                        {
                            double frac = Math.Max(0.1, Math.Min(0.95, Math.Abs(bestE) / Math.Max(1.0, Math.Abs(bestE - tA.DownrangeErrMeters))));
                            bestAoATrim = candTrim * frac;
                        }
                        else
                        {
                            bestAoATrim = candTrim;
                        }
                    }
                }
            }

            warmSigma0Rad = bestS;
            sol.Sigma0Rad = bestS;
            sol.SigmaFRad = sigmaF;
            sol.AoATrimDeg = bestAoATrim;
            sol.SaturatedShort = satShort;
            sol.SaturatedLong = isStarship && req.Energy.EnableAoAModulation && req.Energy.UseAutoAoASchedule && starshipMaxUpTrim > 1.0
                ? (satLong && bestAoATrim >= starshipMaxUpTrim - 0.5 && bestE > tol * 1.5)
                : satLong;

            // Corridor headroom percentage: 0% = pinned at 0 deg (zero short margin), 50% = dead-center, 100% = pinned at max drag
            double cMax = 1.0;
            double cMin = Math.Cos(maxBank);
            double cSol = Math.Cos(bestS);
            double bankFrac = (cMax - cMin) > 1e-4
                ? Math.Max(0.0, Math.Min(1.0, (cMax - cSol) / (cMax - cMin)))
                : 0.5;
            if (isStarship && req.Energy.EnableAoAModulation && req.Energy.UseAutoAoASchedule && starshipMaxUpTrim > 1.0)
            {
                // Preserve low-bank short-range margin [0..50%] verbatim; map upper half [50..100%] cleanly across
                // high bank + upward AoA drag-braking [MinAoA..85 deg] so active AoA braking isn't falsely flagged TIGHT CORR!
                double wAoA = Math.Min(0.30, (starshipMaxUpTrim / 45.0) * 0.30);
                double aoaFrac = Math.Max(0.0, Math.Min(1.0, bestAoATrim / starshipMaxUpTrim));
                double bankShare = bankFrac <= 0.5
                    ? bankFrac
                    : (0.5 + (bankFrac - 0.5) * 2.0 * (0.5 - wAoA));
                sol.CorridorMarginPct = Math.Max(0.0, Math.Min(100.0, (bankShare + aoaFrac * wAoA) * 100.0));
            }
            else
            {
                sol.CorridorMarginPct = bankFrac * 100.0;
            }
            return sol;
        }

        /// <summary>
        /// Zero-allocation 3-DOF adaptive RK4 atmospheric entry integrator supporting both:
        /// - Fast lightweight scalar trials (outBuf == null && previewPts == null), and
        /// - Full high-resolution recording into TrajectoryBuffer (with TerrainTail, Reversals[0..7],
        ///   CorridorSamples[0..63], and TAEM Gate capture!).
        /// </summary>
        public static TrialResult SimulateTrial(
            FarAeroProvider far,
            SolveRequest req,
            in OrbitalPatchSeed patch,
            in AeroPolarSummary polar,
            Vector3d pos,
            Vector3d vel,
            double ut,
            double maxEndUT,
            double invMass,
            QuatD invBodyRot,
            Vector3d refLocalPos,
            Vector3d refLocalVel,
            double sigma0Rad,
            double sigmaFRad,
            double aoaTrimDeg,
            bool enableSTurns,
            int forcedSign,
            double dragBias,
            double liftBias,
            TrajectoryBuffer outBuf,
            TrajectorySample[] previewPts,
            int previewCap,
            out int previewCount,
            ReversalEvent[] extraReversals = null,
            int extraRevCap = 0,
            bool zeroLateralLift = false)
        {
            previewCount = 0;
            bool recordBuf = outBuf != null;
            bool recordPreview = previewPts != null && previewCap > 0;
            bool isFull = recordBuf || recordPreview;

            // Use consistent step size across FNPEG trials and full integration so S-turn reversal timing matches 1:1!
            double baseDt = Math.Max(0.4, Math.Min(3.0, req.IntegrationStepSize));

            double maxSimDuration = 7200.0; // 2h cap (handles high-L/D shallow RSS gliding entries cleanly!)
            double simEndUT = Math.Min(maxEndUT, ut + maxSimDuration);
            double terrainCeiling = Math.Max(500.0, patch.MaxTerrainAlt + 500.0);
            double storeInterval = recordPreview ? 18.0 : 9.0;
            double lastStoreUT = -1e18;

            double vOrb = Math.Sqrt(patch.GravParam / Math.Max(1000.0, patch.BodyRadius));
            double taemCutMach = req.Energy.Enabled ? Math.Max(0.0, req.Energy.TaemCutoffMach) : 0.0;
            double taemDistM = req.Energy.Enabled ? Math.Max(0.0, req.Energy.TaemDistanceMeters) : 0.0;
            double skyGateAlt = ResolveSkyGateAltMeters(in patch, in req.Energy);
            bool useSkyGate = skyGateAlt > 100.0;
            bool hasTarget = req.HasTargetOnBody && req.TargetBodyIndex == patch.BodyIndex;
            bool useExplicitSkyGatePos = useSkyGate && req.Energy.HasSkyGatePos && req.Energy.SkyGateBodyLocalPos.sqrMagnitude > 1.0;
            Vector3d activeTargetLocalPos = useExplicitSkyGatePos ? req.Energy.SkyGateBodyLocalPos : req.TargetBodyLocalPos;
            double activeStandoffM = useExplicitSkyGatePos ? 0.0 : taemDistM;
            double maxBankRad = Math.Max(0.0, Math.Min(Math.PI * 0.97, req.Energy.MaxBankRad));
            double minCosBank = Math.Cos(maxBankRad);
            double rollRateRad = Math.Max(2.0 * Deg2Rad, Math.Min(35.0 * Deg2Rad, req.Energy.RollRateRadSec));
            double baseCorrDeg = Math.Max(1.5, Math.Min(25.0, req.Energy.CorridorDeg));

            // Specific energy normalization span [e0 -> eF]
            double eSpan = ComputeEnergyBounds(in patch, pos, vel, req.StockData, taemCutMach, skyGateAlt, out double e0, out double eF);

            // Lift polarity multiplier (auto-aligns natural lift sign, flipped by user's InvertLift toggle!)
            int liftPolarity = (polar.Valid && polar.NaturalLiftSign < 0 ? -1 : 1) * (req.Energy.InvertLift ? -1 : 1);

            // 3-DOF embedded S-turn roll reversal state
            int bankSign = forcedSign < 0 ? -1 : 1;
            if (enableSTurns && hasTarget)
            {
                // Initialize turn direction toward Sky Gate / target azimuth if unforced!
                double initAzm = ComputeTargetAzimuthDeg(in patch, invBodyRot, pos, vel, ut, req.CaptureUT, activeTargetLocalPos);
                if (forcedSign == 0)
                    bankSign = initAzm >= 0.0 ? 1 : -1;
            }
            double curBankRad = bankSign * sigma0Rad;
            double lastRevUT = -1e9;
            int revCount = 0;

            float maxG = 0f;
            float lastStepG = 0f;
            double peakHeat = 0.0;
            bool anyConstrained = false;
            bool capturedTaem = false;
            Vector3d taemLocalPos = Vector3d.zero;
            double taemUT = ut;
            double taemAlt = 0.0;
            double taemSpeed = 0.0;

            // Energy corridor sampling evenly spaced by velocity drop (~64 samples -> 0 B GC, works even at low speed!)
            double nextCorrVel = Math.Sqrt((vel - Vector3d.Cross(patch.BodyAngularVel, pos)).sqrMagnitude);
            double corrVelStep = Math.Max(6.0, nextCorrVel / (TrajectoryBuffer.MaxCorridorSamples - 4));

            if (recordBuf)
            {
                AppendBufPoint(outBuf, in patch, pos, vel, ut, req.CaptureUT, 0f, true);
                lastStoreUT = ut;
            }
            else if (recordPreview)
            {
                AppendPreviewPoint(previewPts, previewCap, ref previewCount, in patch, pos, vel, ut, req.CaptureUT, 0f, true);
                lastStoreUT = ut;
            }

            int steps = 0;
            int maxSteps = isFull ? 5500 : 3200;

            while (steps < maxSteps && ut < simEndUT)
            {
                steps++;
                double rMag = pos.magnitude;
                double alt = rMag - patch.BodyRadius;

                if (double.IsNaN(rMag) || double.IsInfinity(rMag) || rMag < 100.0)
                    break;

                if (alt <= 0.0)
                {
                    if (recordBuf)
                    {
                        RecordImpactFromState(in patch, pos, vel, ut, req.CaptureUT, maxG, true, outBuf);
                        outBuf.NeedsTerrainRefine = outBuf.TerrainTailCount >= 2;
                    }
                    break;
                }

                if (steps > 2 && alt >= patch.AtmoDepth)
                {
                    if (recordBuf)
                        AppendBufPoint(outBuf, in patch, pos, vel, ut, req.CaptureUT, 0f, true);
                    else if (recordPreview)
                        AppendPreviewPoint(previewPts, previewCap, ref previewCount, in patch, pos, vel, ut, req.CaptureUT, 0f, true);

                    return new TrialResult
                    {
                        Impacted = false,
                        SkippedOut = true,
                        DownrangeErrMeters = 2.5e6,
                        CrossrangeErrMeters = 0.0,
                        TotalMissMeters = 2.5e6,
                        PeakG = maxG,
                        PeakHeatNorm = peakHeat,
                        PathConstrained = anyConstrained,
                        EndUT = ut,
                        EndAlt = alt,
                        ExitPos = pos,
                        ExitVel = vel,
                        ReversalCount = revCount
                    };
                }

                // Evaluate current atmospheric & energy state for FNPEG bank + S-turn update (once per step!)
                Vector3d airVel = vel - Vector3d.Cross(patch.BodyAngularVel, pos);
                double airSpdSq = airVel.sqrMagnitude;
                double airSpd = Math.Sqrt(Math.Max(1.0, airSpdSq));
                double rho = req.StockData != null ? req.StockData.SampleDensity(alt) : 0.0;
                double sos = req.StockData != null ? Math.Max(50.0, req.StockData.SampleSpeedOfSound(alt)) : 300.0;
                double mach = airSpd / sos;
                double qKpa = 0.0005 * rho * airSpdSq;

                double dt = baseDt;
                if (isFull && alt < terrainCeiling)
                    dt = Math.Min(baseDt, 0.55);
                else if (alt < patch.AtmoDepth * 0.25)
                    dt = Math.Min(baseDt, Math.Max(0.6, baseDt * 0.65));

                // Explicit RK4 numerical stability clamp: keep (a_aero / v) * dt <= 0.35 so thick low-altitude wing lift NEVER explodes!
                if (lastStepG > 0.5f && airSpd > 25.0)
                {
                    double stabDt = (0.35 * airSpd) / (lastStepG * 9.80665);
                    if (stabDt < dt)
                        dt = Math.Max(0.12, stabDt);
                }

                // Check TAEM / 3D Sky Gate crossing:
                // - Spaceplane: Safe-altitude Sky Gate on Imaginary Runway Line (10 km AGL RSS / 5 km Kerbin, or Mach <= 0.55 failsafe)
                // - Starship / others: Mach-gated overhead belly-flop crossing (Mach <= taemCutMach)
                bool gateCrossedNow = false;
                if (!capturedTaem && qKpa >= MinQForBankKpa)
                {
                    if (useSkyGate)
                        gateCrossedNow = alt <= skyGateAlt || (mach <= 0.55 && alt <= skyGateAlt * 1.6);
                    else if (taemCutMach > 0.25)
                        gateCrossedNow = mach <= taemCutMach;
                }

                if (gateCrossedNow)
                {
                    capturedTaem = true;
                    taemLocalPos = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, pos, ut, req.CaptureUT));
                    taemUT = ut;
                    taemAlt = alt;
                    taemSpeed = airSpd;
                    if (recordBuf)
                    {
                        outBuf.HasTaemGate = true;
                        outBuf.TaemGateBodyLocalPos = taemLocalPos;
                    }
                    // Fast trial shortcut: stop immediately at 10 km Sky Gate (Spaceplane) or TAEM gate (Starship)!
                    if (!isFull && (useSkyGate || activeStandoffM > 500.0))
                    {
                        double gDr = 0.0, gCr = 0.0, gMiss = 0.0;
                        if (hasTarget)
                        {
                            ComputeGateErrors(patch.BodyRadius, refLocalPos, refLocalVel, taemLocalPos, activeTargetLocalPos,
                                activeStandoffM, out gDr, out gCr, out gMiss);
                        }
                        return new TrialResult
                        {
                            Impacted = true,
                            HitTaemGate = true,
                            DownrangeErrMeters = gDr,
                            CrossrangeErrMeters = gCr,
                            TotalMissMeters = gMiss,
                            PeakG = maxG,
                            PeakHeatNorm = peakHeat,
                            PathConstrained = anyConstrained,
                            EndUT = taemUT,
                            EndAlt = taemAlt,
                            EndAirSpeed = taemSpeed,
                            EndLocalPos = taemLocalPos,
                            ReversalCount = revCount
                        };
                    }
                }

                // In full visual/verification runs for winged spaceplanes: once past Sky Gate / TAEM and slowed to subsonic
                // approach (or > 3 min past Sky Gate), terminate cleanly instead of gliding indefinitely!
                double postGateLimitSec = useSkyGate ? 180.0 : 420.0;
                if (isFull && capturedTaem && (useSkyGate || activeStandoffM > 500.0) && (mach <= 0.65 || (ut - taemUT) > postGateLimitSec))
                {
                    if (recordBuf)
                    {
                        AppendBufPoint(outBuf, in patch, pos, vel, ut, req.CaptureUT, lastStepG, true);
                        RecordImpactFromState(in patch, pos, vel, ut, req.CaptureUT, maxG, true, outBuf);
                    }
                    else if (recordPreview)
                    {
                        AppendPreviewPoint(previewPts, previewCap, ref previewCount, in patch, pos, vel, ut, req.CaptureUT, lastStepG, true);
                    }

                    Vector3d handoffLocal = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, pos, ut, req.CaptureUT));
                    double drH = 0.0, crH = 0.0, missH = 0.0;
                    if (hasTarget)
                    {
                        ComputeGateErrors(patch.BodyRadius, refLocalPos, refLocalVel, taemLocalPos, activeTargetLocalPos,
                            activeStandoffM, out drH, out crH, out missH);
                    }
                    return new TrialResult
                    {
                        Impacted = true,
                        HitTaemGate = true,
                        DownrangeErrMeters = drH,
                        CrossrangeErrMeters = crH,
                        TotalMissMeters = missH,
                        PeakG = maxG,
                        PeakHeatNorm = peakHeat,
                        PathConstrained = anyConstrained,
                        EndUT = ut,
                        EndAlt = alt,
                        EndAirSpeed = airSpd,
                        EndLocalPos = useSkyGate ? taemLocalPos : handoffLocal,
                        ExitPos = pos,
                        ExitVel = vel,
                        ReversalCount = revCount
                    };
                }

                // Compute FNPEG linear energy-scheduled bank magnitude |sigma(s)|
                double eCur = 0.5 * airSpdSq - patch.GravParam / rMag;
                double sProg = Math.Max(0.0, Math.Min(1.0, (e0 - eCur) / eSpan));
                double cmdSigmaMag = sigma0Rad + sProg * (sigmaFRad - sigma0Rad);

                // Smooth wings-level fade below gate cutoff:
                // - Spaceplane Sky Gate: keep full bank authority all the way down to skyGateAlt, fading only once crossed!
                // - Starship / others: fade smoothly below TAEM cutoff Mach
                if (req.Energy.Enabled)
                {
                    if (useSkyGate)
                    {
                        if (capturedTaem)
                            cmdSigmaMag = 0.0;
                    }
                    else if (taemCutMach > 0.1 && mach < taemCutMach)
                    {
                        double lowM = taemCutMach * 0.65;
                        double tFade = mach <= lowM ? 0.0 : (mach - lowM) / Math.Max(0.05, taemCutMach - lowM);
                        cmdSigmaMag *= tFade;
                    }
                }

                // Compute heat flux & vertical speed for Path-Constraint + Phugoid Guard
                double heatNorm = AeroPolarSolver.ComputeConvectiveHeatNorm(rho, airSpd, patch.BodyRadius, patch.GravParam, req.Energy.VehicleClass);
                if (heatNorm > peakHeat) peakHeat = heatNorm;
                double vertSpd = Vector3d.Dot(airVel, pos / rMag);

                double baseCos = Math.Cos(cmdSigmaMag);
                // Instantaneous aero-G from previous RK4 step for Thermal/G corridor guard
                double guardedCos = req.Energy.Enabled
                    ? AeroPolarSolver.ApplyCorridorAndPhugoidGuard(
                        baseCos, minCosBank, airSpd, vertSpd, lastStepG, heatNorm,
                        req.Energy.MaxGForceLimit, vOrb, qKpa, out bool pConst)
                    : baseCos;
                if (req.Energy.Enabled && guardedCos > baseCos + 0.02)
                    anyConstrained = true;

                double effSigmaMag = Math.Acos(Math.Max(-1.0, Math.Min(1.0, guardedCos)));

                // Embedded 3-DOF S-Turn Roll Reversal state machine!
                double stepCos, stepSin;
                if (!req.Energy.Enabled)
                {
                    stepCos = 1.0 * liftPolarity;
                    stepSin = 0.0;
                }
                else if (zeroLateralLift)
                {
                    // Pure symmetric centerline (balanced S-turn equivalent: exact vertical lift cos(sigma), zero lateral sin):
                    // Produces C-infinity smooth DR(BurnUT) and CR(NormalDv) for rock-solid Stage-A targeting & calibration!
                    double targetCos = qKpa < MinQForBankKpa ? 1.0 : guardedCos;
                    stepCos = targetCos * liftPolarity;
                    stepSin = 0.0;
                }
                else if (qKpa < MinQForBankKpa)
                {
                    // Pre-entry / thin upper atmo: hold wings-level, pre-align bankSign toward Sky Gate / target
                    if (enableSTurns && hasTarget)
                    {
                        double azm = ComputeTargetAzimuthDeg(in patch, invBodyRot, pos, vel, ut, req.CaptureUT, activeTargetLocalPos);
                        if (Math.Abs(azm) > 1.0) bankSign = azm >= 0.0 ? 1 : -1;
                    }
                    curBankRad = MoveAngleSafe(curBankRad, 0.0, rollRateRad * dt);
                    stepCos = Math.Cos(curBankRad) * liftPolarity;
                    stepSin = Math.Sin(curBankRad) * liftPolarity;
                }
                else
                {
                    if (enableSTurns && hasTarget && effSigmaMag >= 0.12 && (!capturedTaem || (!useSkyGate && taemCutMach <= 0.25)))
                    {
                        // 3-regime NASA Space Shuttle S-turn corridor scaled by vehicle L/D:
                        // - High hypersonic (Mach >= 8): wide deadband (~11 deg) + 45s cooldown -> 1-2 sweeping S-turns (zero chatter!)
                        // - Mid entry (Mach 8 -> 3.5): tapers 11 -> 3.2 deg + 24s cooldown -> 1-2 clean mid-course reversals
                        // - Pre-Sky-Gate alignment (Mach < 3.5): tapers 3.2 -> 0.9 deg + 12s cooldown -> nails Sky Gate ±1 km!
                        double ldScale = polar.Valid ? Math.Max(0.14, Math.Min(1.0, polar.HypersonicLD / 0.85)) : 1.0;
                        double scaledBaseCorr = Math.Max(0.85, baseCorrDeg * ldScale);
                        double lowM = useSkyGate ? 1.0 : Math.Max(0.5, taemCutMach);
                        double activeCorr;
                        double effCooldown;
                        if (ldScale > 0.60)
                        {
                            double hiCorr = Math.Min(18.0, scaledBaseCorr * 1.35);
                            double midCorr = Math.Max(2.2, scaledBaseCorr * 0.42);
                            double preTaemCorr = Math.Max(0.85, scaledBaseCorr * 0.15);
                            if (mach >= 8.0)
                            {
                                activeCorr = hiCorr;
                                effCooldown = 45.0;
                            }
                            else if (mach >= 3.5)
                            {
                                double t = (mach - 3.5) / 4.5;
                                activeCorr = midCorr + (hiCorr - midCorr) * t;
                                effCooldown = 24.0 + 18.0 * t;
                            }
                            else
                            {
                                double t = Math.Max(0.0, Math.Min(1.0, (mach - lowM) / Math.Max(0.5, 3.5 - lowM)));
                                activeCorr = preTaemCorr + (midCorr - preTaemCorr) * t;
                                effCooldown = 12.0 + 10.0 * t;
                            }
                        }
                        else
                        {
                            double machFrac = Math.Max(0.0, Math.Min(1.0, (mach - lowM) / Math.Max(2.0, 14.0 - lowM)));
                            double minCorr = Math.Min(scaledBaseCorr * 0.30, 1.8 * ldScale);
                            activeCorr = Math.Max(0.25, minCorr + (scaledBaseCorr - minCorr) * machFrac);
                            effCooldown = mach < lowM + 2.5 ? 10.0 : ReversalCooldownSec;
                        }

                        double azm = ComputeTargetAzimuthDeg(in patch, invBodyRot, pos, vel, ut, req.CaptureUT, activeTargetLocalPos);

                        // Suppress flips only once practically inside the Sky Gate / TAEM standoff itself
                        Vector3d curLocal = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, pos, ut, req.CaptureUT));
                        double remAng = Math.Acos(Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(curLocal.normalized, activeTargetLocalPos.normalized))));
                        double remDistM = remAng * patch.BodyRadius;
                        double noFlipDistM = useSkyGate
                            ? Math.Max(activeStandoffM * 1.15, patch.BodyRadius * 0.0018)
                            : Math.Max(activeStandoffM * 1.15, patch.BodyRadius * 0.004);

                        bool cooled = (ut - lastRevUT) >= effCooldown;
                        bool revLeft = bankSign > 0 && azm < -activeCorr;
                        bool revRight = bankSign < 0 && azm > activeCorr;
                        if (remDistM > noFlipDistM && cooled && (revLeft || revRight))
                        {
                            bankSign = revLeft ? -1 : 1;
                            lastRevUT = ut;
                            revCount++;

                            var ev = new ReversalEvent
                            {
                                UT = ut,
                                Mach = mach,
                                Altitude = alt,
                                NewBankSign = bankSign,
                                BodyLocalPos = curLocal
                            };
                            if (recordBuf && outBuf.ReversalCount < TrajectoryBuffer.MaxReversals)
                                outBuf.Reversals[outBuf.ReversalCount++] = ev;
                            if (extraReversals != null && revCount - 1 < extraRevCap)
                                extraReversals[revCount - 1] = ev;
                        }
                    }

                    double desiredSigned = bankSign * effSigmaMag;
                    // Smooth final heading alignment below TAEM/Sky Gate (or when very low bank is required)
                    if (enableSTurns && hasTarget && (capturedTaem || effSigmaMag < 0.14))
                    {
                        double azmFin = ComputeTargetAzimuthDeg(in patch, invBodyRot, pos, vel, ut, req.CaptureUT, activeTargetLocalPos);
                        double alignRad = Math.Max(-0.38, Math.Min(0.38, (azmFin * 1.4) * Deg2Rad));
                        if (capturedTaem)
                            desiredSigned = alignRad;
                        else if (Math.Abs(alignRad) > effSigmaMag)
                            desiredSigned = alignRad;
                    }

                    curBankRad = MoveAngleSafe(curBankRad, desiredSigned, rollRateRad * dt);
                    stepCos = Math.Cos(curBankRad) * liftPolarity;
                    stepSin = Math.Sin(curBankRad) * liftPolarity;
                }

                // 4th-order Runge-Kutta step with 3-DOF banked lift!
                Vector3d a1 = EvalAccel(far, req, in patch, in polar, pos, vel, ut, invMass, stepCos, stepSin, aoaTrimDeg, dragBias, liftBias, out float g1, out double aoa1Rad);
                Vector3d p2 = pos + vel * (0.5 * dt);
                Vector3d v2 = vel + a1 * (0.5 * dt);
                Vector3d a2 = EvalAccel(far, req, in patch, in polar, p2, v2, ut + 0.5 * dt, invMass, stepCos, stepSin, aoaTrimDeg, dragBias, liftBias, out _, out _);

                Vector3d p3 = pos + v2 * (0.5 * dt);
                Vector3d v3 = vel + a2 * (0.5 * dt);
                Vector3d a3 = EvalAccel(far, req, in patch, in polar, p3, v3, ut + 0.5 * dt, invMass, stepCos, stepSin, aoaTrimDeg, dragBias, liftBias, out _, out _);

                Vector3d p4 = pos + v3 * dt;
                Vector3d v4 = vel + a3 * dt;
                Vector3d a4 = EvalAccel(far, req, in patch, in polar, p4, v4, ut + dt, invMass, stepCos, stepSin, aoaTrimDeg, dragBias, liftBias, out _, out _);

                Vector3d nextPos = pos + (vel + 2.0 * v2 + 2.0 * v3 + v4) * (dt / 6.0);
                Vector3d nextVel = vel + (a1 + 2.0 * a2 + 2.0 * a3 + a4) * (dt / 6.0);
                double nextUT = ut + dt;

                lastStepG = g1;
                if (g1 > maxG) maxG = g1;

                // Record Energy Corridor profile samples (0 B GC, ~64 points across velocity range!)
                if (recordBuf && outBuf.CorridorSampleCount < TrajectoryBuffer.MaxCorridorSamples &&
                    (outBuf.CorridorSampleCount == 0 || airSpd <= nextCorrVel))
                {
                    AeroPolarSolver.ComputeCorridorBoundsAlt(
                        req.StockData, in polar, 1.0 / invMass, airSpd,
                        patch.BodyRadius, patch.GravParam, req.Energy.VehicleClass,
                        req.Energy.MaxGForceLimit, out float eqAlt, out float thAlt);
                    outBuf.CorridorSamples[outBuf.CorridorSampleCount++] = new EnergyCorridorSample
                    {
                        Velocity = (float)airSpd,
                        Altitude = (float)alt,
                        DragAccelG = g1,
                        HeatRateNorm = (float)heatNorm,
                        BankMagDeg = (float)(Math.Abs(curBankRad) * Rad2Deg),
                        AoADeg = (float)(aoa1Rad * Rad2Deg),
                        EquilGlideAlt = eqAlt,
                        ThermalFloorAlt = thAlt
                    };
                    nextCorrVel = airSpd - corrVelStep;
                }

                double nextR = nextPos.magnitude;
                double nextV = nextVel.magnitude;
                if (double.IsNaN(nextR) || double.IsInfinity(nextR) || double.IsNaN(nextV) || nextV > vOrb * 3.5)
                    break;

                double nextAlt = nextR - patch.BodyRadius;

                // Exact linear sub-step interpolation when descending through Spaceplane Sky Gate (10 km RSS / 5 km Kerbin)
                // -> eliminates dt altitude quantization jitter so FNPEG & DeorbitPlanner secant solvers are C-infinity smooth!
                if (useSkyGate && !capturedTaem && qKpa >= MinQForBankKpa && alt > skyGateAlt && nextAlt <= skyGateAlt)
                {
                    double gFrac = Math.Max(0.0, Math.Min(1.0, (alt - skyGateAlt) / Math.Max(1e-6, alt - nextAlt)));
                    Vector3d gPos = pos + (nextPos - pos) * gFrac;
                    Vector3d gVel = vel + (nextVel - vel) * gFrac;
                    double gUT = ut + dt * gFrac;
                    capturedTaem = true;
                    taemLocalPos = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, gPos, gUT, req.CaptureUT));
                    taemUT = gUT;
                    taemAlt = skyGateAlt;
                    taemSpeed = (gVel - Vector3d.Cross(patch.BodyAngularVel, gPos)).magnitude;
                    if (recordBuf)
                    {
                        outBuf.HasTaemGate = true;
                        outBuf.TaemGateBodyLocalPos = taemLocalPos;
                    }
                    if (!isFull)
                    {
                        double gDr = 0.0, gCr = 0.0, gMiss = 0.0;
                        if (hasTarget)
                        {
                            ComputeGateErrors(patch.BodyRadius, refLocalPos, refLocalVel, taemLocalPos, activeTargetLocalPos,
                                activeStandoffM, out gDr, out gCr, out gMiss);
                        }
                        return new TrialResult
                        {
                            Impacted = true,
                            HitTaemGate = true,
                            DownrangeErrMeters = gDr,
                            CrossrangeErrMeters = gCr,
                            TotalMissMeters = gMiss,
                            PeakG = maxG,
                            PeakHeatNorm = peakHeat,
                            PathConstrained = anyConstrained,
                            EndUT = taemUT,
                            EndAlt = taemAlt,
                            EndAirSpeed = taemSpeed,
                            EndLocalPos = taemLocalPos,
                            ReversalCount = revCount
                        };
                    }
                }

                if (recordBuf && (alt <= terrainCeiling || nextAlt <= terrainCeiling))
                {
                    if (outBuf.TerrainTailCount == 0)
                        AppendTerrainTail(outBuf, in patch, pos, vel, ut, req.CaptureUT, g1, true);
                    AppendTerrainTail(outBuf, in patch, nextPos, nextVel, nextUT, req.CaptureUT, g1, true);
                }

                if (nextAlt <= 0.0)
                {
                    double frac = Math.Max(0.0, Math.Min(1.0, alt / Math.Max(1e-6, alt - nextAlt)));
                    Vector3d impPos = pos + (nextPos - pos) * frac;
                    Vector3d impVel = vel + (nextVel - vel) * frac;
                    double impUT = ut + dt * frac;

                    if (recordBuf)
                    {
                        if (outBuf.CorridorSampleCount < TrajectoryBuffer.MaxCorridorSamples)
                        {
                            AeroPolarSolver.ComputeCorridorBoundsAlt(
                                req.StockData, in polar, 1.0 / invMass, airSpd,
                                patch.BodyRadius, patch.GravParam, req.Energy.VehicleClass,
                                req.Energy.MaxGForceLimit, out float eqAltF, out float thAltF);
                            outBuf.CorridorSamples[outBuf.CorridorSampleCount++] = new EnergyCorridorSample
                            {
                                Velocity = (float)airSpd,
                                Altitude = 0f,
                                DragAccelG = g1,
                                HeatRateNorm = (float)heatNorm,
                                BankMagDeg = (float)(Math.Abs(curBankRad) * Rad2Deg),
                                AoADeg = (float)(aoa1Rad * Rad2Deg),
                                EquilGlideAlt = eqAltF,
                                ThermalFloorAlt = thAltF
                            };
                        }
                        AppendBufPoint(outBuf, in patch, impPos, impVel, impUT, req.CaptureUT, g1, true);
                        RecordImpactFromState(in patch, impPos, impVel, impUT, req.CaptureUT, maxG, true, outBuf);
                        outBuf.NeedsTerrainRefine = outBuf.TerrainTailCount >= 2;
                    }
                    else if (recordPreview)
                    {
                        AppendPreviewPoint(previewPts, previewCap, ref previewCount, in patch, impPos, impVel, impUT, req.CaptureUT, g1, true);
                    }

                    Vector3d impLocal = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, impPos, impUT, req.CaptureUT));
                    bool useGatePos = capturedTaem && (useSkyGate || activeStandoffM > 500.0);
                    Vector3d evalLocal = useGatePos ? taemLocalPos : impLocal;
                    double evalStandoff = useGatePos ? activeStandoffM : 0.0;

                    double dr = 0.0, cr = 0.0, miss = 0.0;
                    if (hasTarget)
                    {
                        ComputeGateErrors(patch.BodyRadius, refLocalPos, refLocalVel, evalLocal, activeTargetLocalPos,
                            evalStandoff, out dr, out cr, out miss);
                    }

                    return new TrialResult
                    {
                        Impacted = true,
                        HitTaemGate = capturedTaem,
                        DownrangeErrMeters = dr,
                        CrossrangeErrMeters = cr,
                        TotalMissMeters = miss,
                        PeakG = maxG,
                        PeakHeatNorm = peakHeat,
                        PathConstrained = anyConstrained,
                        EndUT = useGatePos ? taemUT : impUT,
                        EndAlt = useGatePos ? taemAlt : 0.0,
                        EndAirSpeed = useGatePos ? taemSpeed : airSpd,
                        EndLocalPos = useGatePos ? taemLocalPos : impLocal,
                        ExitPos = impPos,
                        ExitVel = impVel,
                        ReversalCount = revCount
                    };
                }

                double stepInt = alt < 15000.0 ? Math.Min(storeInterval, 2.5) : storeInterval;
                if (nextUT >= lastStoreUT + stepInt)
                {
                    if (recordBuf)
                        AppendBufPoint(outBuf, in patch, nextPos, nextVel, nextUT, req.CaptureUT, g1, true);
                    else if (recordPreview)
                        AppendPreviewPoint(previewPts, previewCap, ref previewCount, in patch, nextPos, nextVel, nextUT, req.CaptureUT, g1, true);
                    lastStoreUT = nextUT;
                }

                pos = nextPos;
                vel = nextVel;
                ut = nextUT;
            }

            if (recordBuf) outBuf.MaxGForce = maxG;
            Vector3d lastLocal = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, pos, ut, req.CaptureUT));

            // If vessel already crossed the TAEM Energy Gate cleanly (or descended deeply into lower atmosphere),
            // NEVER report a fake 2.00 Mm timeout error or hand it to Kepler post-aerobrake!
            if (capturedTaem)
            {
                if (recordBuf)
                {
                    AppendBufPoint(outBuf, in patch, pos, vel, ut, req.CaptureUT, lastStepG, true);
                    RecordImpactFromState(in patch, pos, vel, ut, req.CaptureUT, maxG, true, outBuf);
                }
                else if (recordPreview)
                {
                    AppendPreviewPoint(previewPts, previewCap, ref previewCount, in patch, pos, vel, ut, req.CaptureUT, lastStepG, true);
                }

                double drT = 0.0, crT = 0.0, missT = 0.0;
                if (hasTarget)
                {
                    bool useGatePosT = useSkyGate || activeStandoffM > 500.0;
                    Vector3d evalPos = useGatePosT ? taemLocalPos : lastLocal;
                    double evalOff = useGatePosT ? activeStandoffM : 0.0;
                    ComputeGateErrors(patch.BodyRadius, refLocalPos, refLocalVel, evalPos, activeTargetLocalPos,
                        evalOff, out drT, out crT, out missT);
                }

                return new TrialResult
                {
                    Impacted = true,
                    HitTaemGate = true,
                    DownrangeErrMeters = drT,
                    CrossrangeErrMeters = crT,
                    TotalMissMeters = missT,
                    PeakG = maxG,
                    PeakHeatNorm = peakHeat,
                    PathConstrained = anyConstrained,
                    EndUT = taemUT,
                    EndAlt = taemAlt,
                    EndLocalPos = useSkyGate ? taemLocalPos : lastLocal,
                    ExitPos = pos,
                    ExitVel = vel,
                    ReversalCount = revCount
                };
            }

            return new TrialResult
            {
                Impacted = false,
                SkippedOut = false,
                DownrangeErrMeters = 2.0e6,
                CrossrangeErrMeters = 0.0,
                TotalMissMeters = 2.0e6,
                PeakG = maxG,
                PeakHeatNorm = peakHeat,
                PathConstrained = anyConstrained,
                EndUT = ut,
                EndAlt = pos.magnitude - patch.BodyRadius,
                EndLocalPos = lastLocal,
                ExitPos = pos,
                ExitVel = vel,
                ReversalCount = revCount
            };
        }

        private static Vector3d EvalAccel(
            FarAeroProvider far,
            SolveRequest req,
            in OrbitalPatchSeed patch,
            in AeroPolarSummary polar,
            Vector3d relPos,
            Vector3d orbVel,
            double ut,
            double invMass,
            double effCos,
            double effSin,
            double aoaTrimDeg,
            double dragBias,
            double liftBias,
            out float aeroG,
            out double aoaRad)
        {
            double rSq = relPos.sqrMagnitude;
            double r = Math.Sqrt(rSq);
            Vector3d grav = relPos * (-patch.GravParam / (rSq * r));

            double alt = r - patch.BodyRadius;
            if (alt >= patch.AtmoDepth)
            {
                aeroG = 0f;
                aoaRad = 0.0;
                return grav;
            }

            Vector3d airVel = orbVel - Vector3d.Cross(patch.BodyAngularVel, relPos);
            double airSpd = Math.Sqrt(Math.Max(1.0, airVel.sqrMagnitude));

            if (req.Energy.UseAutoAoASchedule)
            {
                double sos = req.StockData != null ? Math.Max(50.0, req.StockData.SampleSpeedOfSound(alt)) : 300.0;
                double mach = airSpd / sos;
                double bestLd = polar.Valid
                    ? polar.BestLdAoADeg
                    : (req.Energy.VehicleClass == EntryVehicleClass.Starship ? req.Energy.MaxAoADeg : Math.Min(req.Energy.MaxAoADeg, 15.0));
                aoaRad = AeroPolarSolver.EvaluateScheduledAoARad(req.Energy.VehicleClass, mach, req.Energy.MaxAoADeg, bestLd, aoaTrimDeg);
            }
            else
            {
                aoaRad = DescentProfileState.EvaluateAoA(
                    alt, patch.AtmoDepth, relPos, airVel,
                    in req.Entry, in req.High, in req.Low, in req.Final);
            }

            Vector3d aeroForce;
            if (req.UseFar && req.FarOffMainThread && req.FarSnapshot != null && far != null)
            {
                aeroForce = far.EvaluateForceWorker(req, in patch, relPos, airVel, alt, aoaRad, ut, req.StockData, effCos, effSin, dragBias, liftBias);
                if (req.StockData != null && req.StockData.HasFlapWings)
                {
                    aeroForce += StockAeroProvider.EvaluateFlapWingsWorker(req.StockData, relPos, airVel, alt, aoaRad, effCos, effSin, dragBias, liftBias);
                }
            }
            else
            {
                aeroForce = StockAeroProvider.EvaluateForceWorker(req.StockData, relPos, airVel, alt, aoaRad, effCos, effSin, dragBias, liftBias);
            }

            Vector3d aeroAcc = aeroForce * invMass;
            aeroG = (float)(aeroAcc.magnitude / 9.80665);
            return grav + aeroAcc;
        }

        public static double ComputeTargetAzimuthDeg(
            in OrbitalPatchSeed patch,
            QuatD invBodyRot,
            Vector3d inertialRelPos,
            Vector3d inertialOrbVel,
            double ut,
            double captureUT,
            Vector3d tgtLocalPos)
        {
            Vector3d curLocal = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, inertialRelPos, ut, captureUT));
            Vector3d airVel = inertialOrbVel - Vector3d.Cross(patch.BodyAngularVel, inertialRelPos);
            Vector3d velLocal = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, airVel, ut, captureUT));

            double r = curLocal.magnitude;
            if (r < 1.0) return 0.0;
            Vector3d up = curLocal / r;
            Vector3d hVel = velLocal - up * Vector3d.Dot(velLocal, up);
            if (hVel.sqrMagnitude < 1.0) return 0.0;
            Vector3d hFwd = hVel.normalized;
            // Unity left-handed: Cross(up, fwd) = RIGHT!
            Vector3d hRight = Vector3d.Cross(up, hFwd);
            if (hRight.sqrMagnitude < 1e-10) return 0.0;
            hRight.Normalize();

            Vector3d toTgt = tgtLocalPos - curLocal;
            Vector3d hTgt = toTgt - up * Vector3d.Dot(toTgt, up);
            if (hTgt.sqrMagnitude < 1.0) return 0.0;
            return Math.Atan2(Vector3d.Dot(hTgt, hRight), Vector3d.Dot(hTgt, hFwd)) * Rad2Deg;
        }

        /// <summary>
        /// Computes downrange error relative to the TAEM Standoff Gate (thetaGate = thetaTgt - standoff/R),
        /// signed crossrange error (+Left, -Right), and total spherical miss distance to the gate.
        /// </summary>
        public static void ComputeGateErrors(
            double bodyRadius,
            Vector3d refLocalPos,
            Vector3d refLocalVel,
            Vector3d evalLocalPos,
            Vector3d tgtLocalPos,
            double standoffMeters,
            out double downrangeErrMeters,
            out double crossrangeErrMeters,
            out double gateMissMeters)
        {
            TrajectorySolver.ComputeSphericalDownCross(
                bodyRadius, refLocalPos, refLocalVel, evalLocalPos, tgtLocalPos,
                out double rawDr, out double rawCr);

            // Shifting target uprange by standoffMeters means arriving closer to target than standoffMeters is positive overshoot!
            downrangeErrMeters = rawDr + standoffMeters;
            crossrangeErrMeters = rawCr;
            gateMissMeters = Math.Sqrt(downrangeErrMeters * downrangeErrMeters + crossrangeErrMeters * crossrangeErrMeters);
        }

        private static double MoveAngleSafe(double currentRad, double targetRad, double maxStepRad)
        {
            double delta = targetRad - currentRad;
            if (Math.Abs(delta) <= maxStepRad) return targetRad;
            return currentRad + Math.Sign(delta) * maxStepRad;
        }

        private static void AppendBufPoint(
            TrajectoryBuffer buf, in OrbitalPatchSeed patch,
            Vector3d relPos, Vector3d orbVel, double ut, double captureUT, float gLoad, bool isAtmo)
        {
            if (buf.PointCount >= TrajectoryBuffer.MaxPoints) return;
            buf.Points[buf.PointCount++] = new TrajectorySample
            {
                InertialRelPos = relPos,
                BodyFixedRelPos = TrajectorySolver.RotateToBodyFixed(in patch, relPos, ut, captureUT),
                OrbitalVelocity = orbVel,
                UT = ut,
                GLoad = gLoad,
                IsAtmospheric = isAtmo
            };
        }

        private static void AppendPreviewPoint(
            TrajectorySample[] pts, int cap, ref int count, in OrbitalPatchSeed patch,
            Vector3d relPos, Vector3d orbVel, double ut, double captureUT, float gLoad, bool isAtmo)
        {
            if (count >= cap) return;
            pts[count++] = new TrajectorySample
            {
                InertialRelPos = relPos,
                BodyFixedRelPos = TrajectorySolver.RotateToBodyFixed(in patch, relPos, ut, captureUT),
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
                Array.Copy(buf.TerrainTail, 1, buf.TerrainTail, 0, TrajectoryBuffer.MaxTerrainBracketPoints - 1);
                buf.TerrainTailCount = TrajectoryBuffer.MaxTerrainBracketPoints - 1;
            }
            buf.TerrainTail[buf.TerrainTailCount++] = new TrajectorySample
            {
                InertialRelPos = relPos,
                BodyFixedRelPos = TrajectorySolver.RotateToBodyFixed(in patch, relPos, ut, captureUT),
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
            Vector3d bodyFixed = TrajectorySolver.RotateToBodyFixed(in patch, rawRelPos, ut, captureUT);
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
                outBuf.ImpactLat = Math.Asin(Math.Max(-1.0, Math.Min(1.0, bodyLocal.y / r))) * Rad2Deg;
                outBuf.ImpactLon = Math.Atan2(bodyLocal.z, bodyLocal.x) * Rad2Deg;
            }

            Vector3d surfVel = orbVel - Vector3d.Cross(patch.BodyAngularVel, rawRelPos);
            Vector3d up = rawRelPos.normalized;
            double vDot = Vector3d.Dot(surfVel, up);
            outBuf.ImpactVertSpeed = -vDot;
            outBuf.ImpactHorizSpeed = (surfVel - up * vDot).magnitude;
        }
    }
}
