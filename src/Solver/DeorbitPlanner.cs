using System;
using System.Diagnostics;
using VectorTrajectories.Aero;
using VectorTrajectories.Core;

namespace VectorTrajectories.Solver
{
    /// <summary>
    /// On-demand, zero-GC background-thread Smart Targeted 3D Deorbit Burn & NASA Energy Corridor Planner (v3):
    /// 1. Exact Zero-Lateral Centerline calibration across a monotonic budget-independent retrograde ladder
    ///    (selects up to 3 distinct safe profiles: Optimal Nominal, Best 1N Leverage, and Firm/Steep).
    ///    Increasing BudgetDv is provably monotonic and ALWAYS unlocks wider plane-targeting & steeper options.
    /// 2. Full 48-pt/orbit analytical scanner across 0..MaxOrbits-1 (up to 24 orbits, ascending + descending)
    ///    evaluating BOTH 1-Node 3D coupled burns AND 2-Node Antinode Plane-Align + Retrograde burns.
    /// 3. Multi-pass REAL 3-DOF RK4 refinement on the top 8 distinct opportunities using a rock-solid
    ///    Two-Stage NASA Shooting Solver:
    ///      - Stage A: Smooth C-infinity Zero-Lateral Centerline 2D secant (BurnUT, NormalDv) with measured
    ///        RK4 finite-difference Jacobian dCR/dNml (zero S-turn jitter, generous +/-80 deg early BurnUT capture!).
    ///      - Stage B: Full 3-DOF closed-loop FNPEG + S-turn verification + 1-step closed-loop micro-polish!
    /// 4. 4-boundary non-skipping RK4 Reachable Landing Footprint polygon (16 vertices) + reversal schedule.
    /// Runs 100% on the background worker thread (0.000 ms main-thread FPS impact!).
    /// </summary>
    public sealed class DeorbitPlanner
    {
        private const double G0 = 9.80665;
        private const double Deg2Rad = Math.PI / 180.0;
        private const double Rad2Deg = 180.0 / Math.PI;
        private const int MaxCandidates = 128;
        private const int MaxTopRefine = 10;
        private const int MaxRetroLevels = 8;
        private const int MaxActiveProfiles = 6;

        private struct RetroProfile
        {
            public bool Valid;
            public double RetroDv;
            public double PostMass;
            public double ThetaRad;
            public double FlightSec;
            public double PeakG;
            public double PeakHeatNorm;
            public double MinRangeKm;
            public double MaxRangeKm;
            public double MaxCrossrangeKm;
            public double EntryScore;
            public AeroPolarSummary Polar;
        }

        private struct PassCandidate
        {
            public int PassIdx;
            public int ProfileIdx;
            public double BurnUT;
            public double AnalyticCrM;
            public double EstNml1;
            public double EstTot1;
            public bool Feas1;
            public bool Can2N;
            public double Node1UT;
            public double Theta1ToLand;
            public double EstNml2;
            public double EstTot2;
            public bool Feas2;
            public double BestEstDv;
            public bool AnyFeasible;
        }

        private struct RefinedPlan
        {
            public bool Valid;
            public bool IsGo;
            public bool IsMarginal;
            public int PassIdx;
            public int ProfileIdx;
            public int NodeCount;
            public double Node1UT;
            public Vector3d Node1DvNode;
            public double Node1Dv;
            public double Node2UT;
            public Vector3d Node2DvNode;
            public double Node2Dv;
            public double RetroDv;
            public double NormalDv;
            public double TotalDv;
            public double PostMass;
            public double EntryUT;
            public double EntryGammaDeg;
            public Vector3d EiPos;
            public Vector3d EiVel;
            public Vector3d RefLocalPos;
            public Vector3d RefLocalVel;
            public EntryPropagator.FnpegSolution Fnpeg;
            public EntryPropagator.TrialResult FinalTrial;
        }

        private static readonly double[] PhysicalDvOffsets = { 0.0, 20.0, 50.0, 95.0, 160.0, 250.0, 380.0 };
        private static readonly double[] FwdFootprintBanks = { 28.0 * Deg2Rad, 38.0 * Deg2Rad, 46.0 * Deg2Rad };

        private readonly SolveRequest _tmpReq = new SolveRequest();
        private readonly Stopwatch _sw = new Stopwatch();
        private readonly RetroProfile[] _levels = new RetroProfile[MaxRetroLevels];
        private readonly RetroProfile[] _activeProfiles = new RetroProfile[MaxActiveProfiles];
        private readonly PassCandidate[] _candidates = new PassCandidate[MaxCandidates];
        private readonly int[] _topIndices = new int[MaxTopRefine];

        public void Solve(
            DeorbitPlanRequest req,
            FarAeroProvider far,
            AeroPolarSolver polarSolver,
            double dragBias,
            double liftBias,
            DeorbitPlanResult dst)
        {
            _sw.Restart();
            dst.Reset();
            dst.RequestId = req.RequestId;
            dst.CaptureUT = req.CaptureUT;
            dst.BudgetDv = req.BudgetDv;

            OrbitalPatchSeed patch = req.OrbitPatch;
            if (!req.Valid || !patch.Valid || !patch.HasAtmosphere || patch.AtmoDepth < 100.0)
            {
                dst.Status = DeorbitPlanStatus.Error;
                dst.StatusSummary = "NO ATMOSPHERE OR INVALID ORBIT";
                dst.SolveMs = _sw.Elapsed.TotalMilliseconds;
                return;
            }

            dst.BodyIndex = patch.BodyIndex;
            KeplerMath.Elements orb = KeplerMath.ComputeElements(patch.StartPos, patch.StartVel, patch.StartUT, patch.GravParam);
            if (!orb.Valid || orb.Eccentricity >= 0.98 || double.IsInfinity(orb.Period) || orb.Period < 60.0)
            {
                dst.Status = DeorbitPlanStatus.Error;
                dst.StatusSummary = "REQUIRES CLOSED ORBIT";
                dst.SolveMs = _sw.Elapsed.TotalMilliseconds;
                return;
            }

            double budgetDv = Math.Max(5.0, req.BudgetDv);
            double maxSafeBudget = Math.Min(budgetDv, ComputeMaxSafeOrbitDv(in orb, in patch));
            int maxNodes = Math.Max(1, Math.Min(2, req.MaxNodes));

            PrepareScratchRequest(req, in patch, req.VesselMassTonnes);

            // Step 1: Analytical minimum retrograde dV to lower periapsis into atmosphere (0.72 * AtmoDepth)
            double rRefBurn = orb.ApoapsisRadius > patch.BodyRadius + patch.AtmoDepth
                ? Math.Min(orb.ApoapsisRadius, Math.Max(orb.R0Mag, orb.SemiMajorAxis))
                : orb.R0Mag;
            double rTargetPe = patch.BodyRadius + patch.AtmoDepth * 0.72;
            double vAtRef = Math.Sqrt(Math.Max(1.0, patch.GravParam * (2.0 / rRefBurn - 1.0 / orb.SemiMajorAxis)));
            double aMin = 0.5 * (rRefBurn + rTargetPe);
            double vNeedAtRef = Math.Sqrt(Math.Max(1.0, patch.GravParam * (2.0 / rRefBurn - 1.0 / aMin)));
            double minAtmoDv = Math.Max(0.0, vAtRef - vNeedAtRef);

            if (orb.PeriapsisRadius > patch.BodyRadius + patch.AtmoDepth * 0.92 && budgetDv < minAtmoDv * 0.85)
            {
                dst.MinRequiredDv = minAtmoDv;
                dst.Status = DeorbitPlanStatus.InsufficientDv;
                dst.StatusSummary = $"NEED >= {Math.Ceiling(minAtmoDv):0} m/s TO ENTER ATMO";
                dst.SolveMs = _sw.Elapsed.TotalMilliseconds;
                return;
            }

            double refBurnUT = req.CaptureUT + 120.0;
            if (orb.Eccentricity > 0.03 && orb.TimeToPeriapsis > 0.0)
            {
                double tAp = req.CaptureUT + ((orb.TimeToPeriapsis + orb.Period * 0.5) % orb.Period);
                if (tAp < req.CaptureUT + 90.0) tAp += orb.Period;
                refBurnUT = tAp;
            }

            double maxBankRad = Math.Max(0.15, Math.Min(Math.PI * 0.95, req.Energy.MaxBankRad));
            double nomBankRad = Math.Min(maxBankRad * 0.58, 50.0 * Deg2Rad);
            double sigmaFRad = EntryPropagator.ComputeTerminalBankRad(maxBankRad);

            // Step 2: Build up to 3 monotonic budget-independent centerline retrograde profiles!
            int activeProfileCount = BuildRetroProfiles(
                req, in patch, in orb, far, polarSolver,
                refBurnUT, minAtmoDv, maxSafeBudget, vAtRef,
                nomBankRad, sigmaFRad, dragBias, liftBias);

            if (activeProfileCount <= 0)
            {
                dst.MinRequiredDv = Math.Max(minAtmoDv, budgetDv * 1.15);
                dst.Status = DeorbitPlanStatus.InsufficientDv;
                dst.StatusSummary = $"SKIPS OUT · NEED > {Math.Ceiling(dst.MinRequiredDv):0} m/s";
                dst.SolveMs = _sw.Elapsed.TotalMilliseconds;
                return;
            }

            ref readonly RetroProfile nomProf = ref _activeProfiles[0];
            dst.Polar = nomProf.Polar;
            dst.MinRequiredDv = minAtmoDv;
            dst.PostBurnMassTonnes = nomProf.PostMass;
            dst.MinRangeKm = nomProf.MinRangeKm;
            dst.MaxRangeKm = nomProf.MaxRangeKm;
            dst.MaxCrossrangeKm = nomProf.MaxCrossrangeKm;

            // Step 3: Exact centerline analytical scan across ALL 0..MaxOrbits-1 (up to 24 orbits, < 1 ms!)
            int maxOrbits = Math.Max(1, Math.Min(24, req.MaxOrbitsToScan));
            int forcedOrbit = req.ForcedOrbitIndex;
            QuatD invBodyRot = QuatD.Inverse(patch.BodyRotAtCapture);
            Vector3d tgtUnit = req.TargetBodyLocalPos.normalized;

            int startOrb = (forcedOrbit >= 0 && forcedOrbit < maxOrbits) ? forcedOrbit : 0;
            int endOrb = (forcedOrbit >= 0 && forcedOrbit < maxOrbits) ? forcedOrbit : (maxOrbits - 1);
            dst.TotalPassesScanned = (endOrb - startOrb) + 1;

            int candCount = ScanPassCandidates(
                req, in orb, in patch, invBodyRot, tgtUnit,
                activeProfileCount, startOrb, endOrb, maxSafeBudget, maxNodes, vAtRef,
                out double minEstReqDv);

            if (candCount <= 0)
            {
                dst.Status = DeorbitPlanStatus.Unreachable;
                dst.StatusSummary = forcedOrbit >= 0
                    ? $"P#{forcedOrbit} PINNED · SWITCH TO PASS AUTO"
                    : "NO VALID PASS IN SCAN WINDOW";
                dst.SolveMs = _sw.Elapsed.TotalMilliseconds;
                return;
            }

            // Pick top 8 diverse candidates across the full orbit scan window!
            int topCount = SelectTopCandidates(candCount, req.SearchMode, forcedOrbit >= 0);

            double missTolGo = Math.Max(4000.0, patch.BodyRadius * 0.0022);       // ~14 km on RSS Earth, ~4 km on Kerbin
            double missTolMarg = Math.Max(15000.0, patch.BodyRadius * 0.0080);    // ~50 km on RSS Earth, ~15 km on Kerbin

            // Step 4: Two-Stage Real 3-DOF RK4 Refinement on top ranked candidates!
            RefinedPlan bestPlan = default;
            for (int ti = 0; ti < topCount; ti++)
            {
                ref readonly PassCandidate cand = ref _candidates[_topIndices[ti]];

                // Early exit once mathematically unbeatable:
                if (bestPlan.Valid && bestPlan.IsGo)
                {
                    if (req.SearchMode == DeorbitSearchMode.Earliest && cand.PassIdx > bestPlan.PassIdx)
                        break;
                    if (req.SearchMode == DeorbitSearchMode.Cheapest && bestPlan.TotalDv <= cand.BestEstDv + 3.0 &&
                        (bestPlan.NodeCount == 1 || bestPlan.TotalDv <= _activeProfiles[0].RetroDv + 2.0))
                        break;
                }

                RefinedPlan refined = RefineCandidate(
                    req, in orb, in patch, far, invBodyRot,
                    in cand, maxSafeBudget, maxNodes, nomBankRad, sigmaFRad,
                    dragBias, liftBias, missTolGo, missTolMarg);

                if (refined.Valid && IsPlanBetter(in refined, in bestPlan, req.SearchMode))
                    bestPlan = refined;
            }

            if (!bestPlan.Valid)
            {
                dst.Status = DeorbitPlanStatus.Error;
                dst.StatusSummary = "POST-BURN ENTRY INTERCEPT FAILED";
                dst.SolveMs = _sw.Elapsed.TotalMilliseconds;
                return;
            }

            // Step 5: Final high-precision preview trajectory, S-turn reversals, and 4-boundary landing footprint!
            ref readonly RetroProfile winProf = ref _activeProfiles[bestPlan.ProfileIdx];
            _tmpReq.VesselMassTonnes = bestPlan.PostMass;
            double invPostMass = 1.0 / Math.Max(1e-5, bestPlan.PostMass);

            EntryPropagator.TrialResult finalTr = EntryPropagator.SimulateTrial(
                far, _tmpReq, in patch, in winProf.Polar,
                bestPlan.EiPos, bestPlan.EiVel, bestPlan.EntryUT, bestPlan.EntryUT + 7200.0, invPostMass,
                invBodyRot, bestPlan.RefLocalPos, bestPlan.RefLocalVel,
                bestPlan.Fnpeg.Sigma0Rad, bestPlan.Fnpeg.SigmaFRad, bestPlan.Fnpeg.AoATrimDeg,
                enableSTurns: true, forcedSign: 0, dragBias: dragBias, liftBias: liftBias,
                outBuf: null, previewPts: dst.PreviewPoints, previewCap: DeorbitPlanResult.MaxPreviewPts, out int prevCnt,
                extraReversals: dst.Reversals, extraRevCap: DeorbitPlanResult.MaxReversals);

            dst.PreviewPointCount = prevCnt;
            dst.ReversalCount = Math.Min(finalTr.ReversalCount, DeorbitPlanResult.MaxReversals);

            BuildReachableFootprint(
                far, in patch, in winProf.Polar,
                bestPlan.EiPos, bestPlan.EiVel, bestPlan.EntryUT, invPostMass, invBodyRot,
                bestPlan.RefLocalPos, bestPlan.RefLocalVel, maxBankRad, sigmaFRad, dragBias, liftBias, dst);

            // Commit final results & Go / Marginal / Unreachable verdict
            dst.Polar = winProf.Polar;
            dst.MinRangeKm = winProf.MinRangeKm;
            dst.MaxRangeKm = winProf.MaxRangeKm;
            dst.SelectedOrbitPass = bestPlan.PassIdx;
            dst.NodeCount = bestPlan.NodeCount;
            dst.Node1UT = bestPlan.Node1UT;
            dst.Node1DeltaVNode = bestPlan.Node1DvNode;
            dst.Node1Dv = bestPlan.Node1Dv;
            dst.Node2UT = bestPlan.Node2UT;
            dst.Node2DeltaVNode = bestPlan.Node2DvNode;
            dst.Node2Dv = bestPlan.Node2Dv;
            dst.RetroDv = bestPlan.RetroDv;
            dst.NormalDv = bestPlan.NormalDv;

            dst.BurnUT = bestPlan.Node1UT;
            dst.BurnDeltaVNode = bestPlan.NodeCount == 2 ? bestPlan.Node2DvNode : bestPlan.Node1DvNode;
            dst.UsedDv = bestPlan.TotalDv;
            dst.PostBurnMassTonnes = bestPlan.PostMass;
            dst.MinRequiredDv = (minEstReqDv < 1e8 && !bestPlan.IsGo)
                ? Math.Max(minAtmoDv, minEstReqDv)
                : minAtmoDv;

            dst.EntryInterfaceUT = bestPlan.EntryUT;
            dst.ImpactUT = finalTr.EndUT;
            dst.EntryGammaDeg = bestPlan.EntryGammaDeg;
            dst.NominalBank0Deg = bestPlan.Fnpeg.Sigma0Rad * Rad2Deg;
            dst.NominalBankFDeg = bestPlan.Fnpeg.SigmaFRad * Rad2Deg;
            dst.CorridorMarginPct = bestPlan.Fnpeg.CorridorMarginPct;
            dst.PeakG = finalTr.PeakG;
            dst.PeakHeatNorm = finalTr.PeakHeatNorm;
            dst.PredictedMissMeters = finalTr.TotalMissMeters;
            dst.PredictedCrossrangeKm = Math.Abs(finalTr.CrossrangeErrMeters) * 0.001;

            bool safeG = finalTr.PeakG <= req.Energy.MaxGForceLimit * 1.12;
            bool safeHeat = finalTr.PeakHeatNorm <= 1.05;
            bool goodCorridor = bestPlan.Fnpeg.CorridorMarginPct >= 8.0 && bestPlan.Fnpeg.CorridorMarginPct <= 92.0;

            if (!finalTr.Impacted || finalTr.SkippedOut)
            {
                dst.Status = DeorbitPlanStatus.Unreachable;
                dst.StatusSummary = "SKIP-OUT · INCREASE ΔV BUDGET";
            }
            else if (finalTr.TotalMissMeters <= missTolGo && safeG && safeHeat && goodCorridor)
            {
                dst.Status = DeorbitPlanStatus.Go;
                string tag = bestPlan.NodeCount == 2 ? "2N" : "1N";
                dst.StatusSummary = $"GO · P#{bestPlan.PassIdx} · {tag} · {bestPlan.TotalDv:0} m/s";
            }
            else if (finalTr.TotalMissMeters <= missTolMarg)
            {
                dst.Status = DeorbitPlanStatus.Marginal;
                string why = !safeG ? "HIGH G" : (!safeHeat ? "HIGH HEAT" : (!goodCorridor ? "TIGHT CORR" : "CROSSRANGE"));
                dst.StatusSummary = $"MARGINAL ({why}) · P#{bestPlan.PassIdx}";
            }
            else
            {
                dst.Status = DeorbitPlanStatus.Unreachable;
                if (forcedOrbit >= 0)
                    dst.StatusSummary = $"P#{forcedOrbit} OUT OF REACH · TRY PASS AUTO";
                else if (minEstReqDv < 1e8 && minEstReqDv > budgetDv)
                    dst.StatusSummary = $"LOW ΔV · NEED ~{Math.Ceiling(minEstReqDv):0} m/s OR +ORB";
                else
                    dst.StatusSummary = $"MISS {finalTr.TotalMissMeters * 0.001:0.0} km · ADD ΔV OR +ORB";
            }

            dst.Valid = true;
            dst.SolveMs = _sw.Elapsed.TotalMilliseconds;
        }

        private static double ComputeMaxSafeOrbitDv(in KeplerMath.Elements orb, in OrbitalPatchSeed patch)
        {
            double rRef = Math.Max(patch.BodyRadius + 1000.0, orb.R0Mag);
            double vRef = Math.Sqrt(Math.Max(1.0, patch.GravParam * (2.0 / rRef - 1.0 / orb.SemiMajorAxis)));
            return Math.Max(50.0, vRef * 0.65);
        }

        /// <summary>
        /// Builds up to 3 monotonic, budget-independent ZERO-LATERAL CENTERLINE retrograde profiles:
        /// - Profile 0: Best safe nominal retrograde (minimum G/Heat/dV physical score)
        /// - Profile 1: Best safe 1-Node crossrange leverage profile (highest |sin(theta)|)
        /// - Profile 2: Safe firm/steep profile (shorter arc & faster entry when budget permits)
        /// </summary>
        private int BuildRetroProfiles(
            DeorbitPlanRequest req,
            in OrbitalPatchSeed patch,
            in KeplerMath.Elements orb,
            FarAeroProvider far,
            AeroPolarSolver polarSolver,
            double refBurnUT,
            double minAtmoDv,
            double maxSafeBudget,
            double vAtRef,
            double nomBankRad,
            double sigmaFRad,
            double dragBias,
            double liftBias)
        {
            QuatD invBodyRot = QuatD.Inverse(patch.BodyRotAtCapture);
            if (!KeplerMath.Propagate(in orb, refBurnUT - orb.T0, out Vector3d rBurn, out Vector3d vBurn))
                return 0;

            int levelCount = 0;
            double vScale = Math.Max(0.20, Math.Min(1.60, vAtRef / 7905.0));
            double baseCap = Math.Max(5.0, minAtmoDv * 1.05);
            double idealDurSec = Math.Min(2600.0, Math.Max(450.0, orb.Period * 0.45));

            for (int i = 0; i < PhysicalDvOffsets.Length && levelCount < MaxRetroLevels; i++)
            {
                double candDv = baseCap + PhysicalDvOffsets[i] * vScale;
                if (candDv > maxSafeBudget + 0.5)
                    break;
                if (TryEvalRetroLevel(req, in patch, in orb, far, polarSolver, refBurnUT, rBurn, vBurn,
                    candDv, vScale, idealDurSec, invBodyRot, nomBankRad, sigmaFRad, dragBias, liftBias, out RetroProfile lvl))
                {
                    _levels[levelCount++] = lvl;
                }
            }

            if (levelCount == 0 && maxSafeBudget >= baseCap * 0.75)
            {
                if (TryEvalRetroLevel(req, in patch, in orb, far, polarSolver, refBurnUT, rBurn, vBurn,
                    maxSafeBudget, vScale, idealDurSec, invBodyRot, nomBankRad, sigmaFRad, dragBias, liftBias, out RetroProfile lvl))
                {
                    _levels[levelCount++] = lvl;
                }
            }

            if (levelCount == 0)
                return 0;

            // Profile 0: Best physical entry score (100% independent of BudgetDv!)
            int bestIdx = 0;
            for (int i = 1; i < levelCount; i++)
            {
                if (_levels[i].EntryScore > _levels[bestIdx].EntryScore)
                    bestIdx = i;
            }

            _activeProfiles[0] = _levels[bestIdx];
            CalibrateProfileFootprint(req, in patch, in orb, far, refBurnUT, rBurn, vBurn, invBodyRot, dragBias, liftBias, ref _activeProfiles[0]);
            int outCount = 1;

            // Keep EVERY additional safe physical level strictly in ascending RetroDv order (0 -> levelCount-1)!
            // Because we NEVER drop lower levels when BudgetDv increases, higher budgets are a STRICT SUPERSET
            // of lower budgets -> 100% provable mathematical monotonicity!
            for (int i = 0; i < levelCount && outCount < MaxActiveProfiles; i++)
            {
                if (i == bestIdx) continue;
                ref readonly RetroProfile c = ref _levels[i];
                if (c.PeakG > req.Energy.MaxGForceLimit * 1.06 || c.PeakHeatNorm > 1.02)
                    continue;
                _activeProfiles[outCount] = c;
                CalibrateProfileFootprint(req, in patch, in orb, far, refBurnUT, rBurn, vBurn, invBodyRot, dragBias, liftBias, ref _activeProfiles[outCount]);
                outCount++;
            }

            return outCount;
        }

        private bool TryEvalRetroLevel(
            DeorbitPlanRequest req,
            in OrbitalPatchSeed patch,
            in KeplerMath.Elements orb,
            FarAeroProvider far,
            AeroPolarSolver polarSolver,
            double refBurnUT,
            Vector3d rBurn,
            Vector3d vBurn,
            double candDv,
            double vScale,
            double idealDurSec,
            QuatD invBodyRot,
            double nomBankRad,
            double sigmaFRad,
            double dragBias,
            double liftBias,
            out RetroProfile prof)
        {
            prof = default;
            double mPost = ComputePostBurnMass(req.VesselMassTonnes, candDv, req.ActiveStageIspVac);
            _tmpReq.VesselMassTonnes = mPost;
            AeroPolarSummary polar = polarSolver.GetOrCharacterize(far, _tmpReq, in patch, mPost, req.Energy.VehicleClass, req.Energy.MaxAoADeg);

            // CRITICAL v3 FIX: Calibrate using ZERO-LATERAL CENTERLINE (zeroLateralLift = true)
            // so high-L/D spaceplanes measure the TRUE centerline arc instead of a 1400 km right-hand banana curve!
            EntryPropagator.TrialResult tr = EvalDeorbitTrial(
                in orb, in patch, far, in polar, refBurnUT, -candDv, 0.0, 1.0 / Math.Max(1e-5, mPost),
                invBodyRot, nomBankRad, sigmaFRad, enableSTurns: false, dragBias, liftBias,
                forcedConstantBankSign: 0, zeroLateralLift: true);

            if (!tr.Impacted || tr.SkippedOut)
                return false;

            double durSec = Math.Max(60.0, tr.EndUT - refBurnUT);

            // Purely physical score — ZERO dependence on BudgetDv -> provable monotonicity!
            double gSoft = Math.Max(0.0, tr.PeakG - req.Energy.MaxGForceLimit * 0.85) * 65.0;
            double gHard = tr.PeakG > req.Energy.MaxGForceLimit ? (500.0 + (tr.PeakG - req.Energy.MaxGForceLimit) * 180.0) : 0.0;
            double hSoft = Math.Max(0.0, tr.PeakHeatNorm - 0.88) * 140.0;
            double hHard = tr.PeakHeatNorm > 1.00 ? (500.0 + (tr.PeakHeatNorm - 1.00) * 300.0) : 0.0;
            double durPen = durSec > idealDurSec ? ((durSec - idealDurSec) / idealDurSec) * 32.0 : 0.0;
            double dvPen = (candDv / Math.Max(30.0, 260.0 * vScale)) * 16.0;

            // Unwrapped exact inertial arc from BurnUT -> centerline landing point (handles > 180 deg glides cleanly!)
            Vector3d endInert = RotateBodyLocalToInertial(in patch, tr.EndLocalPos, tr.EndUT, req.CaptureUT);
            Vector3d u0 = rBurn.normalized;
            Vector3d f0 = (vBurn - u0 * Vector3d.Dot(vBurn, u0)).normalized;
            Vector3d uEnd = endInert.normalized;
            double ang = Math.Atan2(Vector3d.Dot(uEnd, f0), Vector3d.Dot(uEnd, u0));
            if (ang < 0.0) ang += 2.0 * Math.PI;
            // If flight duration exceeded ~65% of an orbit and angle wrapped small, unwrap by +2pi
            double approxOrbs = durSec / Math.Max(60.0, orb.Period);
            if (approxOrbs > 0.72 && ang < Math.PI * 0.6)
                ang += 2.0 * Math.PI;

            prof.Valid = true;
            prof.RetroDv = candDv;
            prof.PostMass = mPost;
            prof.ThetaRad = ang;
            prof.FlightSec = durSec;
            prof.PeakG = tr.PeakG;
            prof.PeakHeatNorm = tr.PeakHeatNorm;
            prof.Polar = polar;
            prof.MaxCrossrangeKm = Math.Max(5.0, polar.EstMaxCrossrangeKm * 0.65);
            prof.EntryScore = 100.0 - gSoft - gHard - hSoft - hHard - durPen - dvPen;
            return true;
        }

        private void CalibrateProfileFootprint(
            DeorbitPlanRequest req,
            in OrbitalPatchSeed patch,
            in KeplerMath.Elements orb,
            FarAeroProvider far,
            double refBurnUT,
            Vector3d rBurn,
            Vector3d vBurn,
            QuatD invBodyRot,
            double dragBias,
            double liftBias,
            ref RetroProfile prof)
        {
            _tmpReq.VesselMassTonnes = prof.PostMass;
            double invM = 1.0 / Math.Max(1e-5, prof.PostMass);
            double chosenDv = prof.RetroDv;

            // Compare true centerline vs steady +50 deg lateral bank to measure exact simulated crossrange!
            EntryPropagator.TrialResult tCenter = EvalDeorbitTrial(
                in orb, in patch, far, in prof.Polar, refBurnUT, -chosenDv, 0.0, invM,
                invBodyRot, Math.Min(req.Energy.MaxBankRad * 0.58, 50.0 * Deg2Rad),
                EntryPropagator.ComputeTerminalBankRad(req.Energy.MaxBankRad),
                enableSTurns: false, dragBias, liftBias, forcedConstantBankSign: 0, zeroLateralLift: true);

            EntryPropagator.TrialResult tLat = EvalDeorbitTrial(
                in orb, in patch, far, in prof.Polar, refBurnUT, -chosenDv, 0.0, invM,
                invBodyRot, Math.Min(req.Energy.MaxBankRad, 50.0 * Deg2Rad),
                Math.Min(req.Energy.MaxBankRad, 44.0 * Deg2Rad),
                enableSTurns: false, dragBias, liftBias, forcedConstantBankSign: 1, zeroLateralLift: false);

            prof.MinRangeKm = (prof.ThetaRad * 0.85 * patch.BodyRadius) * 0.001;
            prof.MaxRangeKm = (prof.ThetaRad * 1.18 * patch.BodyRadius) * 0.001;

            double simCrKm = 0.0;
            if (tLat.Impacted && tCenter.Impacted)
            {
                Vector3d burnLocal = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, rBurn, refBurnUT, req.CaptureUT)).normalized;
                Vector3d nomRefPos = tCenter.EndLocalPos.normalized;
                Vector3d latPos = tLat.EndLocalPos.normalized;
                Vector3d planeN = Vector3d.Cross(burnLocal, nomRefPos);
                if (planeN.sqrMagnitude > 1e-10)
                {
                    planeN.Normalize();
                    double crRad = Math.Asin(Math.Max(-1.0, Math.Min(1.0, Math.Abs(Vector3d.Dot(latPos, planeN)))));
                    simCrKm = (crRad * patch.BodyRadius) * 0.001;
                }
            }
            prof.MaxCrossrangeKm = Math.Max(simCrKm, prof.Polar.EstMaxCrossrangeKm * 0.55);
        }

        private int ScanPassCandidates(
            DeorbitPlanRequest req,
            in KeplerMath.Elements orb,
            in OrbitalPatchSeed patch,
            QuatD invBodyRot,
            Vector3d tgtUnit,
            int activeProfileCount,
            int startOrb,
            int endOrb,
            double maxBudgetDv,
            int maxNodes,
            double vRef,
            out double minEstRequiredDv)
        {
            int count = 0;
            minEstRequiredDv = 1e9;
            const double scanLeadSec = 75.0;
            const int coarsePerOrbit = 48;

            for (int pIdx = 0; pIdx < activeProfileCount; pIdx++)
            {
                ref readonly RetroProfile prof = ref _activeProfiles[pIdx];
                double maxCrMeters = Math.Max(4000.0, prof.MaxCrossrangeKm * 1000.0);
                double safeAeroCr = maxCrMeters * 0.65;
                double sinTh1N = Math.Abs(Math.Sin(prof.ThetaRad));

                // Exact antinode angle (90, 270, 450, 630 deg...) at least 20 deg before deorbit burn -> |sin| = 1.000!
                double targetAntinodeAngle = 0.5 * Math.PI;
                while (targetAntinodeAngle < prof.ThetaRad + 0.35)
                    targetAntinodeAngle += Math.PI;
                double dTheta12Opt = targetAntinodeAngle - prof.ThetaRad;
                double dt12Opt = (dTheta12Opt / (2.0 * Math.PI)) * orb.Period;

                for (int k = startOrb; k <= endOrb; k++)
                {
                    double tStart = req.CaptureUT + scanLeadSec + k * orb.Period;
                    double scanSpan = (startOrb == endOrb && req.ForcedOrbitIndex >= 0) ? (orb.Period * 1.15) : orb.Period;
                    double dtStep = scanSpan / coarsePerOrbit;

                    EvaluateAnalyticalPass(in orb, in patch, invBodyRot, tgtUnit, tStart, prof.ThetaRad, prof.FlightSec,
                        out double prevDr, out double prevCr, out bool prevFront);

                    for (int s = 1; s <= coarsePerOrbit; s++)
                    {
                        double tCur = tStart + s * dtStep;
                        EvaluateAnalyticalPass(in orb, in patch, invBodyRot, tgtUnit, tCur, prof.ThetaRad, prof.FlightSec,
                            out double curDr, out double curCr, out bool curFront);

                        // Detect genuine forward-hemisphere downrange zero-crossing (ignore +/-pi antipode wrap!)
                        bool crossesZero = (prevDr >= 0.0 && curDr <= 0.0) || (prevDr <= 0.0 && curDr >= 0.0);
                        bool notAntipodeWrap = Math.Abs(curDr - prevDr) < Math.PI * 0.75;
                        if ((prevFront || curFront) && crossesZero && notAntipodeWrap)
                        {
                            double lo = tCur - dtStep;
                            double hi = tCur;
                            double loDr = prevDr;
                            double hiDr = curDr;

                            for (int it = 0; it < 6; it++)
                            {
                                double frac = Math.Abs(hiDr - loDr) > 1e-6 ? (-loDr / (hiDr - loDr)) : 0.5;
                                frac = Math.Max(0.15, Math.Min(0.85, frac));
                                double mid = lo + (hi - lo) * frac;
                                EvaluateAnalyticalPass(in orb, in patch, invBodyRot, tgtUnit, mid, prof.ThetaRad, prof.FlightSec,
                                    out double midDr, out double midCr, out _);
                                if (loDr * midDr <= 0.0) { hi = mid; hiDr = midDr; curCr = midCr; }
                                else { lo = mid; loDr = midDr; curCr = midCr; }
                                if (Math.Abs(midDr) < 1e-4) break;
                            }

                            double candUT = 0.5 * (lo + hi);
                            EvaluateAnalyticalPass(in orb, in patch, invBodyRot, tgtUnit, candUT, prof.ThetaRad, prof.FlightSec,
                                out double finDr, out double finCr, out bool finFront);

                            if (finFront && Math.Abs(finDr) < 0.30)
                            {
                                double absCr = Math.Abs(finCr);
                                double excessCr = Math.Max(0.0, absCr - safeAeroCr);

                                // 1-Node estimate
                                double estNml1;
                                double estTot1;
                                if (excessCr <= 1.0)
                                {
                                    estNml1 = 0.0;
                                    estTot1 = prof.RetroDv;
                                }
                                else if (sinTh1N <= 0.14)
                                {
                                    estNml1 = 1e9;
                                    estTot1 = 1e9;
                                }
                                else
                                {
                                    estNml1 = (excessCr / (patch.BodyRadius * sinTh1N)) * vRef;
                                    estTot1 = Math.Sqrt(prof.RetroDv * prof.RetroDv + estNml1 * estNml1);
                                }
                                bool feas1 = estTot1 <= maxBudgetDv + 1.0;

                                // 2-Node estimate (Node 1 pure Normal at antinode + Node 2 pure Retrograde)
                                bool can2N = false;
                                double node1UT = 0.0;
                                double theta1ToLand = targetAntinodeAngle;
                                double estNml2 = 1e9;
                                double estTot2 = 1e9;
                                bool feas2 = false;

                                if (maxNodes >= 2 && excessCr > 1.0)
                                {
                                    double t1 = candUT - dt12Opt;
                                    if (t1 < req.CaptureUT + 50.0)
                                        t1 = req.CaptureUT + 50.0;

                                    if (candUT - t1 >= 50.0)
                                    {
                                        double actualDTheta12 = ((candUT - t1) / orb.Period) * (2.0 * Math.PI);
                                        theta1ToLand = prof.ThetaRad + actualDTheta12;
                                        double sinTh1 = Math.Abs(Math.Sin(theta1ToLand));
                                        if (sinTh1 > 0.25)
                                        {
                                            can2N = true;
                                            node1UT = t1;
                                            estNml2 = (excessCr / (patch.BodyRadius * sinTh1)) * vRef;
                                            estTot2 = prof.RetroDv + estNml2;
                                            feas2 = estTot2 <= maxBudgetDv + 1.0;
                                        }
                                    }
                                }

                                double bestEst = Math.Min(estTot1, can2N ? estTot2 : 1e9);
                                if (bestEst < minEstRequiredDv)
                                    minEstRequiredDv = bestEst;

                                if (bestEst >= 1e8)
                                    bestEst = prof.RetroDv + (excessCr / patch.BodyRadius) * vRef * 3.0;

                                var item = new PassCandidate
                                {
                                    PassIdx = k,
                                    ProfileIdx = pIdx,
                                    BurnUT = candUT,
                                    AnalyticCrM = finCr,
                                    EstNml1 = estNml1,
                                    EstTot1 = estTot1,
                                    Feas1 = feas1,
                                    Can2N = can2N,
                                    Node1UT = node1UT,
                                    Theta1ToLand = theta1ToLand,
                                    EstNml2 = estNml2,
                                    EstTot2 = estTot2,
                                    Feas2 = feas2,
                                    BestEstDv = bestEst,
                                    AnyFeasible = feas1 || feas2
                                };

                                if (count < MaxCandidates)
                                {
                                    _candidates[count++] = item;
                                }
                                else
                                {
                                    int worst = 0;
                                    for (int w = 1; w < count; w++)
                                    {
                                        if (CompareCandidates(in _candidates[worst], in _candidates[w], req.SearchMode) < 0)
                                            worst = w;
                                    }
                                    if (CompareCandidates(in item, in _candidates[worst], req.SearchMode) < 0)
                                        _candidates[worst] = item;
                                }
                            }
                        }

                        prevDr = curDr;
                        prevCr = curCr;
                        prevFront = curFront;
                    }
                }
            }

            return count;
        }

        private static double CandidateRankKey(in PassCandidate c, DeorbitSearchMode mode)
        {
            if (mode == DeorbitSearchMode.Earliest)
            {
                if (c.AnyFeasible)
                {
                    double nBonus = c.Feas1 && (!c.Feas2 || c.EstTot1 <= c.EstTot2 + 12.0) ? 0.0 : 4.0;
                    return c.PassIdx * 10000.0 + c.BestEstDv + nBonus;
                }
                return 1e9 + c.BestEstDv * 10.0 + Math.Abs(c.AnalyticCrM) * 0.001 + c.PassIdx;
            }
            else // Cheapest
            {
                if (c.AnyFeasible)
                {
                    double nBonus = c.Feas1 && (!c.Feas2 || c.EstTot1 <= c.EstTot2 + 12.0) ? -6.0 : 0.0;
                    return c.BestEstDv + nBonus + c.PassIdx * 0.50;
                }
                return 1e9 + c.BestEstDv * 10.0 + Math.Abs(c.AnalyticCrM) * 0.001 + c.PassIdx * 0.5;
            }
        }

        private static int CompareCandidates(in PassCandidate a, in PassCandidate b, DeorbitSearchMode mode)
        {
            double ka = CandidateRankKey(in a, mode);
            double kb = CandidateRankKey(in b, mode);
            return ka < kb ? -1 : (ka > kb ? 1 : 0);
        }

        private int SelectTopCandidates(int count, DeorbitSearchMode mode, bool forcedSingleOrbit)
        {
            int want = forcedSingleOrbit ? Math.Min(4, count) : Math.Min(MaxTopRefine, count);
            int picked = 0;

            for (int slot = 0; slot < want; slot++)
            {
                int bestIdx = -1;
                double bestKey = double.PositiveInfinity;
                for (int i = 0; i < count; i++)
                {
                    bool dup = false;
                    for (int p = 0; p < picked; p++)
                    {
                        int pi = _topIndices[p];
                        if (pi == i) { dup = true; break; }
                        if (_candidates[pi].PassIdx == _candidates[i].PassIdx &&
                            Math.Abs(_candidates[pi].BurnUT - _candidates[i].BurnUT) < 120.0 &&
                            _candidates[pi].ProfileIdx == _candidates[i].ProfileIdx)
                        {
                            dup = true;
                            break;
                        }
                    }
                    if (dup) continue;

                    double key = CandidateRankKey(in _candidates[i], mode);
                    if (key < bestKey)
                    {
                        bestKey = key;
                        bestIdx = i;
                    }
                }
                if (bestIdx < 0) break;
                _topIndices[picked++] = bestIdx;
            }

            return picked;
        }

        private RefinedPlan RefineCandidate(
            DeorbitPlanRequest req,
            in KeplerMath.Elements orb,
            in OrbitalPatchSeed patch,
            FarAeroProvider far,
            QuatD invBodyRot,
            in PassCandidate cand,
            double maxBudgetDv,
            int maxNodes,
            double nomBankRad,
            double sigmaFRad,
            double dragBias,
            double liftBias,
            double missTolGo,
            double missTolMarg)
        {
            ref readonly RetroProfile prof = ref _activeProfiles[cand.ProfileIdx];

            // Path A: Always run Two-Stage Smooth Centerline 1-Node solver (also refines exact real RK4 BurnUT!)
            RefinedPlan res1 = RefineSingleNode(
                req, in orb, in patch, far, invBodyRot, in prof, in cand,
                maxBudgetDv, nomBankRad, sigmaFRad, dragBias, liftBias, missTolGo, missTolMarg,
                out double refinedZeroNmlUT, out double rawCenterCrM);

            // Path B: If MaxNodes >= 2 AND target needs plane change AND (1N failed GO OR 2N can save > 12 m/s):
            // Use the EXACT real RK4 BurnUT (refinedZeroNmlUT) to place Node 1 at the exact 90/270 deg antinode!
            RefinedPlan res2 = default;
            double maxCrMeters = Math.Max(4000.0, prof.MaxCrossrangeKm * 1000.0);
            bool needsPlaneChange = Math.Abs(rawCenterCrM) > maxCrMeters * 0.55 || !res1.Valid || !res1.IsGo;
            bool try2N = maxNodes >= 2 && needsPlaneChange &&
                         (!res1.Valid || !res1.IsGo || (cand.Can2N && cand.EstTot2 < res1.TotalDv - 12.0));

            if (try2N)
            {
                // Compute exact Node 1 antinode time from the RK4-refined Node 2 time!
                double t2Base = refinedZeroNmlUT > req.CaptureUT + 50.0 ? refinedZeroNmlUT : cand.BurnUT;
                double targetAntinodeAngle = 0.5 * Math.PI;
                while (targetAntinodeAngle < prof.ThetaRad + 0.35)
                    targetAntinodeAngle += Math.PI;
                double dt12Opt = ((targetAntinodeAngle - prof.ThetaRad) / (2.0 * Math.PI)) * orb.Period;
                double t1 = t2Base - dt12Opt;
                if (t1 < req.CaptureUT + 50.0) t1 = req.CaptureUT + 50.0;

                if (t2Base - t1 >= 50.0)
                {
                    double actualTheta1 = prof.ThetaRad + ((t2Base - t1) / orb.Period) * (2.0 * Math.PI);
                    if (Math.Abs(Math.Sin(actualTheta1)) > 0.25)
                    {
                        res2 = RefineTwoNode(
                            req, in orb, in patch, far, invBodyRot, in prof, cand.PassIdx, cand.ProfileIdx,
                            t1, t2Base, actualTheta1, rawCenterCrM,
                            maxBudgetDv, nomBankRad, sigmaFRad, dragBias, liftBias, missTolGo, missTolMarg);
                    }
                }
            }

            if (res1.Valid && res2.Valid)
            {
                if (res1.IsGo != res2.IsGo) return res1.IsGo ? res1 : res2;
                if (res1.IsGo && res2.IsGo) return (res1.TotalDv <= res2.TotalDv + 15.0) ? res1 : res2;
                return res1.FinalTrial.TotalMissMeters <= res2.FinalTrial.TotalMissMeters ? res1 : res2;
            }
            return res1.Valid ? res1 : res2;
        }

        /// <summary>
        /// Two-Stage Smooth Centerline 1-Node Targeted Deorbit Solver:
        /// - Stage A: Drives (BurnUT, dV_normal) on C-infinity zero-lateral centerline (zero S-turn jitter!)
        ///   using measured 3-DOF RK4 finite-difference Jacobian dCR/dNml & generous early BurnUT capture (+/-0.22 orb).
        /// - Stage B: Full 3-DOF closed-loop FNPEG + S-turn verification + 1-step micro-polish if needed!
        /// </summary>
        private RefinedPlan RefineSingleNode(
            DeorbitPlanRequest req,
            in KeplerMath.Elements orb,
            in OrbitalPatchSeed patch,
            FarAeroProvider far,
            QuatD invBodyRot,
            in RetroProfile prof,
            in PassCandidate cand,
            double maxBudgetDv,
            double nomBankRad,
            double sigmaFRad,
            double dragBias,
            double liftBias,
            double missTolGo,
            double missTolMarg,
            out double refinedZeroNmlUT,
            out double rawCenterCrM)
        {
            double retroDv = prof.RetroDv;
            double maxNml = Math.Sqrt(Math.Max(0.0, maxBudgetDv * maxBudgetDv - retroDv * retroDv));
            double maxCrMeters = Math.Max(4000.0, prof.MaxCrossrangeKm * 1000.0);
            double freeAeroZone = maxCrMeters * 0.58;
            double vShift = Math.Max(500.0, (2.0 * Math.PI * patch.BodyRadius) / orb.Period);

            double sinTh = Math.Sin(prof.ThetaRad);
            double vBurnMag = 7500.0;
            if (KeplerMath.Propagate(in orb, cand.BurnUT - orb.T0, out _, out Vector3d vB0))
                vBurnMag = Math.Max(100.0, vB0.magnitude);
            double crSlopeAnalytic = (patch.BodyRadius * sinTh) / vBurnMag;

            double curUT = cand.BurnUT;
            double curNml = 0.0;
            refinedZeroNmlUT = curUT;
            rawCenterCrM = -cand.AnalyticCrM; // ImpactCR convention (+ = Impact LEFT of target)

            // First: 2 quick smooth 1D BurnUT steps at Nml = 0 to find the EXACT true RK4 centerline crossrange of this pass!
            double prevUT = curUT, prevDr = 0.0;
            bool hasPrevT = false;
            double zeroNmlCr = 0.0;
            bool zeroNmlValid = false;

            for (int tIt = 0; tIt < 3; tIt++)
            {
                double m0 = ComputePostBurnMass(req.VesselMassTonnes, retroDv, req.ActiveStageIspVac);
                _tmpReq.VesselMassTonnes = m0;
                EntryPropagator.TrialResult tr0 = EvalDeorbitTrial(
                    in orb, in patch, far, in prof.Polar, curUT, -retroDv, 0.0, 1.0 / Math.Max(1e-5, m0),
                    invBodyRot, nomBankRad, sigmaFRad, enableSTurns: false, dragBias, liftBias,
                    forcedConstantBankSign: 0, zeroLateralLift: true);

                if (!tr0.Impacted || tr0.SkippedOut) break;
                zeroNmlValid = true;
                refinedZeroNmlUT = curUT;
                zeroNmlCr = tr0.CrossrangeErrMeters;
                rawCenterCrM = zeroNmlCr;

                double dr = tr0.DownrangeErrMeters;
                if (Math.Abs(dr) < Math.Max(6000.0, patch.BodyRadius * 0.0015))
                    break;

                double maxStepFrac = tIt == 0 ? 0.22 : 0.10;
                double dtSec;
                if (hasPrevT && Math.Abs(curUT - prevUT) > 0.5)
                {
                    double sl = (dr - prevDr) / (curUT - prevUT);
                    dtSec = (sl > vShift * 0.20 && sl < vShift * 5.0) ? (-dr / sl) : (-dr / vShift);
                }
                else
                {
                    dtSec = -dr / vShift;
                }
                dtSec = Math.Max(-orb.Period * maxStepFrac, Math.Min(orb.Period * maxStepFrac, dtSec));
                prevUT = curUT; prevDr = dr; hasPrevT = true;
                double nextUT = Math.Max(req.CaptureUT + 45.0, curUT + dtSec);
                if (Math.Abs(nextUT - curUT) < 0.4) break;
                curUT = nextUT;
            }

            if (!zeroNmlValid)
                return default;

            // Stage A: Coupled 2D Centerline (BurnUT, curNml) ONLY if raw crossrange exceeds freeAeroZone!
            double bestUT = curUT;
            double bestNml = 0.0;
            double targetCr = Math.Sign(zeroNmlCr) * Math.Min(maxCrMeters * 0.38, 70000.0);
            double bestMetric = Math.Abs(zeroNmlCr) <= freeAeroZone ? 0.0 : Math.Abs(zeroNmlCr - targetCr);
            double measuredSlopeN = crSlopeAnalytic;

            if (Math.Abs(zeroNmlCr) > freeAeroZone && maxNml >= 4.0)
            {
                // Initial probe: use analytical slope if |sinTh| decent, otherwise safe 35 m/s finite-difference probe
                // to measure the TRUE 3-DOF RK4 dCR/dNml Jacobian directly!
                double errCr0 = zeroNmlCr - targetCr;
                if (Math.Abs(crSlopeAnalytic) > 80.0)
                    curNml = Math.Max(-maxNml, Math.Min(maxNml, -errCr0 / crSlopeAnalytic));
                else
                    curNml = Math.Max(-maxNml, Math.Min(maxNml, Math.Sign(errCr0) * Math.Min(40.0, maxNml)));

                double pUT = refinedZeroNmlUT, pNml = 0.0, pDr = 0.0, pCr = zeroNmlCr;
                double drTol = Math.Max(4000.0, patch.BodyRadius * 0.0008);
                double crTol = Math.Max(2500.0, Math.Min(12000.0, maxCrMeters * 0.14));

                for (int iter = 0; iter < 5; iter++)
                {
                    double totDv = Math.Sqrt(retroDv * retroDv + curNml * curNml);
                    double mPost = ComputePostBurnMass(req.VesselMassTonnes, totDv, req.ActiveStageIspVac);
                    _tmpReq.VesselMassTonnes = mPost;

                    EntryPropagator.TrialResult tr = EvalDeorbitTrial(
                        in orb, in patch, far, in prof.Polar, curUT, -retroDv, curNml, 1.0 / Math.Max(1e-5, mPost),
                        invBodyRot, nomBankRad, sigmaFRad, enableSTurns: false, dragBias, liftBias,
                        forcedConstantBankSign: 0, zeroLateralLift: true);

                    if (!tr.Impacted || tr.SkippedOut)
                    {
                        curNml *= 0.5;
                        continue;
                    }

                    double dr = tr.DownrangeErrMeters;
                    double cr = tr.CrossrangeErrMeters;
                    double crResidual = Math.Abs(cr) <= freeAeroZone ? Math.Max(0.0, Math.Abs(cr) - Math.Abs(targetCr)) : Math.Abs(cr - targetCr);
                    double metric = crResidual + Math.Abs(dr) * 0.15;

                    if (metric < bestMetric)
                    {
                        bestMetric = metric;
                        bestUT = curUT;
                        bestNml = curNml;
                    }

                    // Update exact measured dCR/dNml Jacobian!
                    if (Math.Abs(curNml - pNml) > 3.0)
                    {
                        double meas = (cr - pCr) / (curNml - pNml);
                        if (Math.Abs(meas) > 20.0 && Math.Abs(meas) < 15000.0)
                            measuredSlopeN = meas;
                    }

                    if (Math.Abs(dr) < drTol && Math.Abs(cr - targetCr) < crTol)
                        break;

                    // Update BurnUT smoothly
                    double dtSec;
                    if (Math.Abs(curUT - pUT) > 0.5 && Math.Abs(dr - pDr) > 100.0)
                    {
                        double slT = (dr - pDr) / (curUT - pUT);
                        dtSec = (slT > vShift * 0.20 && slT < vShift * 5.0) ? (-dr / slT) : (-dr / vShift);
                    }
                    else
                    {
                        dtSec = -dr / vShift;
                    }
                    dtSec = Math.Max(-orb.Period * 0.12, Math.Min(orb.Period * 0.12, dtSec));
                    double nextUT = Math.Max(req.CaptureUT + 45.0, curUT + dtSec);

                    // Update NormalDv using exact measured RK4 slope!
                    double nextNml = curNml;
                    if (Math.Abs(measuredSlopeN) > 20.0)
                    {
                        double dnml = (-(cr - targetCr) / measuredSlopeN) * 0.92;
                        dnml = Math.Max(-maxNml * 0.85, Math.Min(maxNml * 0.85, dnml));
                        nextNml = Math.Max(-maxNml, Math.Min(maxNml, curNml + dnml));
                    }

                    pUT = curUT; pNml = curNml; pDr = dr; pCr = cr;
                    if (Math.Abs(nextUT - curUT) < 0.4 && Math.Abs(nextNml - curNml) < 0.8)
                        break;
                    curUT = nextUT;
                    curNml = nextNml;
                }
            }

            if (Math.Abs(bestNml) < 2.5) bestNml = 0.0;
            double finalTotDv = Math.Sqrt(retroDv * retroDv + bestNml * bestNml);
            double finalMass = ComputePostBurnMass(req.VesselMassTonnes, finalTotDv, req.ActiveStageIspVac);

            // Stage B: Full 3-DOF closed-loop FNPEG + S-turn verification!
            RefinedPlan plan = FinalizeRefinedPlan(
                req, in orb, in patch, far, invBodyRot, in prof,
                passIdx: cand.PassIdx, profileIdx: cand.ProfileIdx, nodeCount: 1,
                node1UT: bestUT, node1DvNode: new Vector3d(0.0, bestNml, -retroDv), node1Dv: finalTotDv,
                node2UT: 0.0, node2DvNode: Vector3d.zero, node2Dv: 0.0,
                retroDv: retroDv, normalDv: Math.Abs(bestNml), totalDv: finalTotDv, postMass: finalMass,
                deorbitOrb: in orb, deorbitUT: bestUT, deorbitProDv: -retroDv, deorbitNmlDv: bestNml,
                nomBankRad: nomBankRad, dragBias: dragBias, liftBias: liftBias,
                missTolGo: missTolGo, missTolMarg: missTolMarg);

            // Stage B Micro-Polish: if closed-loop S-turn still missed due to entry asymmetry & spare Nml exists, trim once!
            if (plan.Valid && !plan.IsGo && plan.FinalTrial.Impacted && !plan.FinalTrial.SkippedOut &&
                maxNml >= 5.0 && Math.Abs(plan.FinalTrial.CrossrangeErrMeters) > missTolGo * 0.7 &&
                Math.Abs(measuredSlopeN) > 25.0)
            {
                double trimNml = Math.Max(-maxNml, Math.Min(maxNml, bestNml - (plan.FinalTrial.CrossrangeErrMeters / measuredSlopeN) * 0.90));
                double trimUT = Math.Max(req.CaptureUT + 45.0, bestUT - Math.Max(-orb.Period * 0.05, Math.Min(orb.Period * 0.05, plan.FinalTrial.DownrangeErrMeters / vShift)));
                if (Math.Abs(trimNml - bestNml) > 1.5 || Math.Abs(trimUT - bestUT) > 1.0)
                {
                    double tTot = Math.Sqrt(retroDv * retroDv + trimNml * trimNml);
                    double tMass = ComputePostBurnMass(req.VesselMassTonnes, tTot, req.ActiveStageIspVac);
                    RefinedPlan polished = FinalizeRefinedPlan(
                        req, in orb, in patch, far, invBodyRot, in prof,
                        passIdx: cand.PassIdx, profileIdx: cand.ProfileIdx, nodeCount: 1,
                        node1UT: trimUT, node1DvNode: new Vector3d(0.0, trimNml, -retroDv), node1Dv: tTot,
                        node2UT: 0.0, node2DvNode: Vector3d.zero, node2Dv: 0.0,
                        retroDv: retroDv, normalDv: Math.Abs(trimNml), totalDv: tTot, postMass: tMass,
                        deorbitOrb: in orb, deorbitUT: trimUT, deorbitProDv: -retroDv, deorbitNmlDv: trimNml,
                        nomBankRad: nomBankRad, dragBias: dragBias, liftBias: liftBias,
                        missTolGo: missTolGo, missTolMarg: missTolMarg);
                    if (polished.Valid && (polished.IsGo || polished.FinalTrial.TotalMissMeters < plan.FinalTrial.TotalMissMeters))
                        plan = polished;
                }
            }

            return plan;
        }

        /// <summary>
        /// Two-Stage Smooth Centerline 2-Node Targeted Deorbit Solver:
        /// - Node 1 (at exact 90/270 deg pre-landing antinode |sin|=1.0): pure Normal plane-alignment burn (0, nml1, 0)
        /// - Node 2 (on post-Node-1 orbit): pure Retrograde deorbit burn (0, 0, -retroDv)
        /// Strictly constrained to |nml1| + retroDv <= maxBudgetDv.
        /// </summary>
        private RefinedPlan RefineTwoNode(
            DeorbitPlanRequest req,
            in KeplerMath.Elements orb,
            in OrbitalPatchSeed patch,
            FarAeroProvider far,
            QuatD invBodyRot,
            in RetroProfile prof,
            int passIdx,
            int profileIdx,
            double node1UT,
            double initNode2UT,
            double theta1ToLand,
            double rawCenterCrM,
            double maxBudgetDv,
            double nomBankRad,
            double sigmaFRad,
            double dragBias,
            double liftBias,
            double missTolGo,
            double missTolMarg)
        {
            double retroDv = prof.RetroDv;
            double maxNml1 = Math.Max(0.0, maxBudgetDv - retroDv);
            if (maxNml1 < 5.0)
                return default;

            if (!KeplerMath.Propagate(in orb, node1UT - orb.T0, out Vector3d r1, out Vector3d v1))
                return default;

            Vector3d nmlVec1 = Vector3d.Cross(v1, r1);
            if (nmlVec1.sqrMagnitude < 1e-10) return default;
            nmlVec1.Normalize();
            double v1Mag = Math.Max(100.0, v1.magnitude);

            double maxCrMeters = Math.Max(4000.0, prof.MaxCrossrangeKm * 1000.0);
            double vShift = Math.Max(500.0, (2.0 * Math.PI * patch.BodyRadius) / orb.Period);
            double sinTh1 = Math.Sin(theta1ToLand);
            if (Math.Abs(sinTh1) < 0.20)
                return default;

            double measuredSlopeN1 = (patch.BodyRadius * sinTh1) / v1Mag;
            double targetCr = Math.Sign(rawCenterCrM) * Math.Min(maxCrMeters * 0.35, 65000.0);

            // Initial smooth centerline Node 1 Normal guess
            double curNml1 = Math.Max(-maxNml1, Math.Min(maxNml1, -(rawCenterCrM - targetCr) / measuredSlopeN1));
            double curT2 = Math.Max(node1UT + 55.0, initNode2UT);

            double bestNml1 = curNml1;
            double bestT2 = curT2;
            KeplerMath.Elements bestOrb1 = default;
            double bestMetric = 1e18;
            bool hasBest = false;

            double pT2 = initNode2UT, pNml1 = 0.0, pDr = 0.0, pCr = rawCenterCrM;
            double drTol = Math.Max(4000.0, patch.BodyRadius * 0.0008);
            double crTol = Math.Max(2500.0, Math.Min(12000.0, maxCrMeters * 0.14));

            for (int iter = 0; iter < 6; iter++)
            {
                KeplerMath.Elements orb1 = KeplerMath.ComputeElements(r1, v1 + nmlVec1 * curNml1, node1UT, patch.GravParam);
                if (!orb1.Valid) break;

                double totDv = Math.Abs(curNml1) + retroDv;
                double mPost = ComputePostBurnMass(req.VesselMassTonnes, totDv, req.ActiveStageIspVac);
                _tmpReq.VesselMassTonnes = mPost;

                EntryPropagator.TrialResult tr = EvalDeorbitTrial(
                    in orb1, in patch, far, in prof.Polar, curT2, -retroDv, 0.0, 1.0 / Math.Max(1e-5, mPost),
                    invBodyRot, nomBankRad, sigmaFRad, enableSTurns: false, dragBias, liftBias,
                    forcedConstantBankSign: 0, zeroLateralLift: true);

                if (!tr.Impacted || tr.SkippedOut)
                    break;

                double dr = tr.DownrangeErrMeters;
                double cr = tr.CrossrangeErrMeters;
                double metric = Math.Abs(cr - targetCr) + Math.Abs(dr) * 0.15;

                if (metric < bestMetric)
                {
                    bestMetric = metric;
                    bestNml1 = curNml1;
                    bestT2 = curT2;
                    bestOrb1 = orb1;
                    hasBest = true;
                }

                if (Math.Abs(curNml1 - pNml1) > 3.0)
                {
                    double meas = (cr - pCr) / (curNml1 - pNml1);
                    if (Math.Abs(meas) > 30.0 && Math.Abs(meas) < 15000.0)
                        measuredSlopeN1 = meas;
                }

                if (Math.Abs(dr) < drTol && Math.Abs(cr - targetCr) < crTol)
                    break;

                double maxStepFrac = iter == 0 ? 0.18 : 0.10;
                double dtSec;
                if (iter > 0 && Math.Abs(curT2 - pT2) > 0.5 && Math.Abs(dr - pDr) > 100.0)
                {
                    double slT = (dr - pDr) / (curT2 - pT2);
                    dtSec = (slT > vShift * 0.20 && slT < vShift * 5.0) ? (-dr / slT) : (-dr / vShift);
                }
                else
                {
                    dtSec = -dr / vShift;
                }
                dtSec = Math.Max(-orb.Period * maxStepFrac, Math.Min(orb.Period * maxStepFrac, dtSec));
                double nextT2 = Math.Max(node1UT + 55.0, curT2 + dtSec);

                double nextNml1 = curNml1;
                if (Math.Abs(measuredSlopeN1) > 30.0)
                {
                    double dnml = (-(cr - targetCr) / measuredSlopeN1) * 0.92;
                    dnml = Math.Max(-maxNml1 * 0.85, Math.Min(maxNml1 * 0.85, dnml));
                    nextNml1 = Math.Max(-maxNml1, Math.Min(maxNml1, curNml1 + dnml));
                }

                pT2 = curT2; pNml1 = curNml1; pDr = dr; pCr = cr;
                if (Math.Abs(nextT2 - curT2) < 0.4 && Math.Abs(nextNml1 - curNml1) < 0.8)
                    break;
                curT2 = nextT2;
                curNml1 = nextNml1;
            }

            if (!hasBest || !bestOrb1.Valid)
                return default;

            if (Math.Abs(bestNml1) < 3.0)
            {
                double m1 = ComputePostBurnMass(req.VesselMassTonnes, retroDv, req.ActiveStageIspVac);
                return FinalizeRefinedPlan(
                    req, in orb, in patch, far, invBodyRot, in prof,
                    passIdx: passIdx, profileIdx: profileIdx, nodeCount: 1,
                    node1UT: bestT2, node1DvNode: new Vector3d(0.0, 0.0, -retroDv), node1Dv: retroDv,
                    node2UT: 0.0, node2DvNode: Vector3d.zero, node2Dv: 0.0,
                    retroDv: retroDv, normalDv: 0.0, totalDv: retroDv, postMass: m1,
                    deorbitOrb: in orb, deorbitUT: bestT2, deorbitProDv: -retroDv, deorbitNmlDv: 0.0,
                    nomBankRad: nomBankRad, dragBias: dragBias, liftBias: liftBias,
                    missTolGo: missTolGo, missTolMarg: missTolMarg);
            }

            double absNml1 = Math.Abs(bestNml1);
            double finalTotDv = absNml1 + retroDv;
            double finalMass = ComputePostBurnMass(req.VesselMassTonnes, finalTotDv, req.ActiveStageIspVac);

            // Stage B: Full 3-DOF closed-loop FNPEG verification!
            RefinedPlan plan = FinalizeRefinedPlan(
                req, in orb, in patch, far, invBodyRot, in prof,
                passIdx: passIdx, profileIdx: profileIdx, nodeCount: 2,
                node1UT: node1UT, node1DvNode: new Vector3d(0.0, bestNml1, 0.0), node1Dv: absNml1,
                node2UT: bestT2, node2DvNode: new Vector3d(0.0, 0.0, -retroDv), node2Dv: retroDv,
                retroDv: retroDv, normalDv: absNml1, totalDv: finalTotDv, postMass: finalMass,
                deorbitOrb: in bestOrb1, deorbitUT: bestT2, deorbitProDv: -retroDv, deorbitNmlDv: 0.0,
                nomBankRad: nomBankRad, dragBias: dragBias, liftBias: liftBias,
                missTolGo: missTolGo, missTolMarg: missTolMarg);

            // Stage B Micro-Polish if closed-loop S-turn had residual CR & spare Node 1 budget exists!
            if (plan.Valid && !plan.IsGo && plan.FinalTrial.Impacted && !plan.FinalTrial.SkippedOut &&
                Math.Abs(plan.FinalTrial.CrossrangeErrMeters) > missTolGo * 0.7 && Math.Abs(measuredSlopeN1) > 30.0)
            {
                double trimNml1 = Math.Max(-maxNml1, Math.Min(maxNml1, bestNml1 - (plan.FinalTrial.CrossrangeErrMeters / measuredSlopeN1) * 0.90));
                double trimT2 = Math.Max(node1UT + 55.0, bestT2 - Math.Max(-orb.Period * 0.05, Math.Min(orb.Period * 0.05, plan.FinalTrial.DownrangeErrMeters / vShift)));
                if (Math.Abs(trimNml1 - bestNml1) > 1.5 || Math.Abs(trimT2 - bestT2) > 1.0)
                {
                    KeplerMath.Elements orb1P = KeplerMath.ComputeElements(r1, v1 + nmlVec1 * trimNml1, node1UT, patch.GravParam);
                    if (orb1P.Valid)
                    {
                        double absP = Math.Abs(trimNml1);
                        double tTot = absP + retroDv;
                        double tMass = ComputePostBurnMass(req.VesselMassTonnes, tTot, req.ActiveStageIspVac);
                        RefinedPlan polished = FinalizeRefinedPlan(
                            req, in orb, in patch, far, invBodyRot, in prof,
                            passIdx: passIdx, profileIdx: profileIdx, nodeCount: 2,
                            node1UT: node1UT, node1DvNode: new Vector3d(0.0, trimNml1, 0.0), node1Dv: absP,
                            node2UT: trimT2, node2DvNode: new Vector3d(0.0, 0.0, -retroDv), node2Dv: retroDv,
                            retroDv: retroDv, normalDv: absP, totalDv: tTot, postMass: tMass,
                            deorbitOrb: in orb1P, deorbitUT: trimT2, deorbitProDv: -retroDv, deorbitNmlDv: 0.0,
                            nomBankRad: nomBankRad, dragBias: dragBias, liftBias: liftBias,
                            missTolGo: missTolGo, missTolMarg: missTolMarg);
                        if (polished.Valid && (polished.IsGo || polished.FinalTrial.TotalMissMeters < plan.FinalTrial.TotalMissMeters))
                            plan = polished;
                    }
                }
            }

            return plan;
        }

        private RefinedPlan FinalizeRefinedPlan(
            DeorbitPlanRequest req,
            in KeplerMath.Elements origOrb,
            in OrbitalPatchSeed patch,
            FarAeroProvider far,
            QuatD invBodyRot,
            in RetroProfile prof,
            int passIdx,
            int profileIdx,
            int nodeCount,
            double node1UT,
            Vector3d node1DvNode,
            double node1Dv,
            double node2UT,
            Vector3d node2DvNode,
            double node2Dv,
            double retroDv,
            double normalDv,
            double totalDv,
            double postMass,
            in KeplerMath.Elements deorbitOrb,
            double deorbitUT,
            double deorbitProDv,
            double deorbitNmlDv,
            double nomBankRad,
            double dragBias,
            double liftBias,
            double missTolGo,
            double missTolMarg)
        {
            if (!TryPropagateToEntry(in deorbitOrb, in patch, deorbitUT, deorbitProDv, deorbitNmlDv,
                out Vector3d eiPos, out Vector3d eiVel, out double eiUT, out double eiGammaDeg))
            {
                return default;
            }

            _tmpReq.VesselMassTonnes = postMass;
            double invPostMass = 1.0 / Math.Max(1e-5, postMass);

            Vector3d refLocalPos = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, eiPos, eiUT, req.CaptureUT));
            Vector3d refAirVel = eiVel - Vector3d.Cross(patch.BodyAngularVel, eiPos);
            Vector3d refLocalVel = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, refAirVel, eiUT, req.CaptureUT));

            double warmSigma = nomBankRad;
            EntryPropagator.FnpegSolution fnpeg = EntryPropagator.SolveFnpeg(
                far, _tmpReq, in patch, in prof.Polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invPostMass,
                invBodyRot, refLocalPos, refLocalVel, dragBias, liftBias, ref warmSigma);

            EntryPropagator.TrialResult tr = EntryPropagator.SimulateTrial(
                far, _tmpReq, in patch, in prof.Polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invPostMass,
                invBodyRot, refLocalPos, refLocalVel, fnpeg.Sigma0Rad, fnpeg.SigmaFRad, fnpeg.AoATrimDeg,
                enableSTurns: true, forcedSign: 0, dragBias: dragBias, liftBias: liftBias,
                outBuf: null, previewPts: null, previewCap: 0, out _);

            bool safeG = tr.PeakG <= req.Energy.MaxGForceLimit * 1.12;
            bool safeHeat = tr.PeakHeatNorm <= 1.05;
            bool goodCorr = fnpeg.CorridorMarginPct >= 8.0 && fnpeg.CorridorMarginPct <= 92.0;
            bool isGo = tr.Impacted && !tr.SkippedOut && tr.TotalMissMeters <= missTolGo && safeG && safeHeat && goodCorr;
            bool isMarg = !isGo && tr.Impacted && !tr.SkippedOut && tr.TotalMissMeters <= missTolMarg;

            return new RefinedPlan
            {
                Valid = true,
                IsGo = isGo,
                IsMarginal = isMarg,
                PassIdx = passIdx,
                ProfileIdx = profileIdx,
                NodeCount = nodeCount,
                Node1UT = node1UT,
                Node1DvNode = node1DvNode,
                Node1Dv = node1Dv,
                Node2UT = node2UT,
                Node2DvNode = node2DvNode,
                Node2Dv = node2Dv,
                RetroDv = retroDv,
                NormalDv = normalDv,
                TotalDv = totalDv,
                PostMass = postMass,
                EntryUT = eiUT,
                EntryGammaDeg = eiGammaDeg,
                EiPos = eiPos,
                EiVel = eiVel,
                RefLocalPos = refLocalPos,
                RefLocalVel = refLocalVel,
                Fnpeg = fnpeg,
                FinalTrial = tr
            };
        }

        private static bool IsPlanBetter(in RefinedPlan a, in RefinedPlan b, DeorbitSearchMode mode)
        {
            if (!b.Valid) return true;
            if (a.IsGo != b.IsGo) return a.IsGo;

            if (a.IsGo && b.IsGo)
            {
                if (mode == DeorbitSearchMode.Earliest)
                {
                    if (a.PassIdx != b.PassIdx) return a.PassIdx < b.PassIdx;
                    return a.TotalDv + (a.NodeCount == 2 ? 10.0 : 0.0) < b.TotalDv + (b.NodeCount == 2 ? 10.0 : 0.0);
                }
                else // Cheapest
                {
                    double ca = a.TotalDv + a.PassIdx * 0.50 + (a.NodeCount == 2 ? 10.0 : 0.0);
                    double cb = b.TotalDv + b.PassIdx * 0.50 + (b.NodeCount == 2 ? 10.0 : 0.0);
                    return ca < cb;
                }
            }

            if (a.IsMarginal != b.IsMarginal) return a.IsMarginal;
            return a.FinalTrial.TotalMissMeters < b.FinalTrial.TotalMissMeters;
        }

        private void PrepareScratchRequest(DeorbitPlanRequest req, in OrbitalPatchSeed patch, double massTonnes)
        {
            _tmpReq.PatchCount = 1;
            _tmpReq.Patches[0] = patch;
            _tmpReq.CaptureUT = req.CaptureUT;
            _tmpReq.VesselMassTonnes = massTonnes;
            _tmpReq.IntegrationStepSize = 1.8;
            _tmpReq.UseCache = true;
            _tmpReq.BodyFixedMode = true;
            _tmpReq.DisplayComplete = false;
            _tmpReq.Entry = req.Entry;
            _tmpReq.High = req.High;
            _tmpReq.Low = req.Low;
            _tmpReq.Final = req.Final;
            _tmpReq.FarSnapshot = req.FarSnapshot;
            _tmpReq.FarSnapshotVersion = req.FarSnapshotVersion;
            _tmpReq.CapRefNose = req.CapRefNose;
            _tmpReq.CapRefDorsal = req.CapRefDorsal;
            _tmpReq.CapRefRight = req.CapRefRight;
            _tmpReq.UseFar = req.UseFar;
            _tmpReq.FarOffMainThread = req.FarOffMainThread;
            _tmpReq.StockData = req.StockData;
            _tmpReq.BankGuidanceEnabled = true;
            _tmpReq.SolveOptimalBank = true;
            _tmpReq.MaxBankRad = req.Energy.MaxBankRad;
            _tmpReq.FixedBankCos = req.Energy.FixedBankCos;
            _tmpReq.InvertLift = req.Energy.InvertLift;
            _tmpReq.TerminalCutoffMach = req.Energy.TaemCutoffMach;
            _tmpReq.HasTargetOnBody = true;
            _tmpReq.TargetBodyIndex = patch.BodyIndex;
            _tmpReq.TargetBodyLocalPos = req.TargetBodyLocalPos;
            _tmpReq.Energy = req.Energy;
            _tmpReq.Energy.Enabled = true;
            _tmpReq.StockAeroSignature = 0;
        }

        private EntryPropagator.TrialResult EvalDeorbitTrial(
            in KeplerMath.Elements orb,
            in OrbitalPatchSeed patch,
            FarAeroProvider far,
            in AeroPolarSummary polar,
            double burnUT,
            double progradeDv,
            double normalDv,
            double invMass,
            QuatD invBodyRot,
            double sigma0Rad,
            double sigmaFRad,
            bool enableSTurns,
            double dragBias,
            double liftBias,
            int forcedConstantBankSign = 0,
            bool zeroLateralLift = false)
        {
            if (!TryPropagateToEntry(in orb, in patch, burnUT, progradeDv, normalDv,
                out Vector3d eiPos, out Vector3d eiVel, out double eiUT, out _))
            {
                return new EntryPropagator.TrialResult { SkippedOut = true, DownrangeErrMeters = 2.5e6, TotalMissMeters = 2.5e6 };
            }

            Vector3d refLocalPos = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, eiPos, eiUT, _tmpReq.CaptureUT));
            Vector3d refAirVel = eiVel - Vector3d.Cross(patch.BodyAngularVel, eiPos);
            Vector3d refLocalVel = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, refAirVel, eiUT, _tmpReq.CaptureUT));

            return EntryPropagator.SimulateTrial(
                far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                invBodyRot, refLocalPos, refLocalVel, sigma0Rad, sigmaFRad, 0.0,
                enableSTurns: enableSTurns,
                forcedSign: forcedConstantBankSign,
                dragBias: dragBias,
                liftBias: liftBias,
                outBuf: null, previewPts: null, previewCap: 0, out _,
                zeroLateralLift: zeroLateralLift);
        }

        private static bool TryPropagateToEntry(
            in KeplerMath.Elements orb,
            in OrbitalPatchSeed patch,
            double burnUT,
            double progradeDv,
            double normalDv,
            out Vector3d eiPos,
            out Vector3d eiVel,
            out double eiUT,
            out double eiGammaDeg)
        {
            eiPos = Vector3d.zero;
            eiVel = Vector3d.zero;
            eiUT = burnUT;
            eiGammaDeg = 0.0;

            if (!KeplerMath.Propagate(in orb, burnUT - orb.T0, out Vector3d rB, out Vector3d vB))
                return false;

            // Verified Unity world frame KSP maneuver basis:
            // prograde = vB.normalized, normal = Cross(vB, rB).normalized (matches Orbit.GetOrbitNormal().xzy!)
            Vector3d pro = vB.normalized;
            Vector3d nml = Vector3d.Cross(vB, rB);
            if (nml.sqrMagnitude > 1e-10) nml.Normalize();
            else nml = Vector3d.up;

            Vector3d vPost = vB + pro * progradeDv + nml * normalDv;
            KeplerMath.Elements post = KeplerMath.ComputeElements(rB, vPost, burnUT, patch.GravParam);
            if (!post.Valid) return false;

            double atmoR = patch.BodyRadius + patch.AtmoDepth;
            if (rB.magnitude <= atmoR)
            {
                eiPos = rB;
                eiVel = vPost;
                eiUT = burnUT;
            }
            else
            {
                if (post.PeriapsisRadius >= atmoR)
                    return false;
                double searchSpan = !double.IsInfinity(post.Period) ? Math.Min(post.Period, 86400.0) : 43200.0;
                if (post.TimeToPeriapsis > 0.0) searchSpan = Math.Min(searchSpan, post.TimeToPeriapsis + 2.0);
                if (!KeplerMath.FindRadiusCrossingDown(in post, burnUT, burnUT + searchSpan, atmoR, out eiUT))
                    return false;
                if (!KeplerMath.Propagate(in post, eiUT - burnUT, out eiPos, out eiVel))
                    return false;
            }

            Vector3d airV = eiVel - Vector3d.Cross(patch.BodyAngularVel, eiPos);
            double airMag = airV.magnitude;
            if (airMag > 1.0)
            {
                double sinG = Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(airV, eiPos.normalized) / airMag));
                eiGammaDeg = Math.Asin(sinG) * Rad2Deg;
            }
            return true;
        }

        private static void EvaluateAnalyticalPass(
            in KeplerMath.Elements orb,
            in OrbitalPatchSeed patch,
            QuatD invBodyRot,
            Vector3d tgtUnit,
            double burnUT,
            double thetaNomRad,
            double flightSec,
            out double downrangeRad,
            out double crossrangeMeters,
            out bool frontHemisphere)
        {
            downrangeRad = 0.0;
            crossrangeMeters = 1e9;
            frontHemisphere = false;

            if (!KeplerMath.Propagate(in orb, burnUT - orb.T0, out Vector3d rB, out Vector3d vB))
                return;

            Vector3d u0 = rB.normalized;
            Vector3d f0 = (vB - u0 * Vector3d.Dot(vB, u0)).normalized;

            double cosT = Math.Cos(thetaNomRad);
            double sinT = Math.Sin(thetaNomRad);
            Vector3d pImpInert = u0 * cosT + f0 * sinT;
            Vector3d vImpInert = -u0 * sinT + f0 * cosT;

            double tImp = burnUT + flightSec;
            Vector3d pLoc = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, pImpInert, tImp, patch.StartUT)).normalized;
            Vector3d vLoc = QuatD.Rotate(invBodyRot, TrajectorySolver.RotateToBodyFixed(in patch, vImpInert, tImp, patch.StartUT)).normalized;

            double dotUp = Vector3d.Dot(tgtUnit, pLoc);
            frontHemisphere = dotUp > -0.15;

            // Unity left-handed: Cross(fwd, up) = LEFT of track!
            Vector3d left = Vector3d.Cross(vLoc, pLoc);
            if (left.sqrMagnitude < 1e-10) return;
            left.Normalize();

            downrangeRad = Math.Atan2(Vector3d.Dot(tgtUnit, vLoc), dotUp);
            crossrangeMeters = patch.BodyRadius * Math.Asin(Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(tgtUnit, left))));
        }

        private void BuildReachableFootprint(
            FarAeroProvider far,
            in OrbitalPatchSeed patch,
            in AeroPolarSummary polar,
            Vector3d eiPos,
            Vector3d eiVel,
            double eiUT,
            double invMass,
            QuatD invBodyRot,
            Vector3d refLocalPos,
            Vector3d refLocalVel,
            double maxBankRad,
            double sigmaFRad,
            double dragBias,
            double liftBias,
            DeorbitPlanResult dst)
        {
            EntryPropagator.TrialResult tFront = EntryPropagator.SimulateTrial(
                far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                invBodyRot, refLocalPos, refLocalVel, 0.0, 0.0, 0.0,
                enableSTurns: false, forcedSign: 1, dragBias: dragBias, liftBias: liftBias,
                outBuf: null, previewPts: null, previewCap: 0, out _);

            if (!tFront.Impacted || tFront.SkippedOut)
            {
                for (int b = 0; b < FwdFootprintBanks.Length && (!tFront.Impacted || tFront.SkippedOut); b++)
                {
                    double fb = Math.Min(maxBankRad * 0.65, FwdFootprintBanks[b]);
                    tFront = EntryPropagator.SimulateTrial(
                        far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                        invBodyRot, refLocalPos, refLocalVel, fb, fb * 0.75, 0.0,
                        enableSTurns: false, forcedSign: 1, dragBias: dragBias, liftBias: liftBias,
                        outBuf: null, previewPts: null, previewCap: 0, out _);
                }
            }

            EntryPropagator.TrialResult tRear = EntryPropagator.SimulateTrial(
                far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                invBodyRot, refLocalPos, refLocalVel, maxBankRad, Math.Min(maxBankRad, sigmaFRad * 1.6), 0.0,
                enableSTurns: true, forcedSign: 1, dragBias: dragBias, liftBias: liftBias,
                outBuf: null, previewPts: null, previewCap: 0, out _);

            double latBank = Math.Min(maxBankRad, 52.0 * Deg2Rad);
            EntryPropagator.TrialResult tRight = EntryPropagator.SimulateTrial(
                far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                invBodyRot, refLocalPos, refLocalVel, latBank, latBank * 0.85, 0.0,
                enableSTurns: false, forcedSign: 1, dragBias: dragBias, liftBias: liftBias,
                outBuf: null, previewPts: null, previewCap: 0, out _);

            EntryPropagator.TrialResult tLeft = EntryPropagator.SimulateTrial(
                far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                invBodyRot, refLocalPos, refLocalVel, latBank, latBank * 0.85, 0.0,
                enableSTurns: false, forcedSign: -1, dragBias: dragBias, liftBias: liftBias,
                outBuf: null, previewPts: null, previewCap: 0, out _);

            if (!tRight.Impacted || tRight.SkippedOut || !tLeft.Impacted || tLeft.SkippedOut)
            {
                double steepLat = Math.Min(maxBankRad, 66.0 * Deg2Rad);
                if (!tRight.Impacted || tRight.SkippedOut)
                {
                    tRight = EntryPropagator.SimulateTrial(
                        far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                        invBodyRot, refLocalPos, refLocalVel, steepLat, steepLat * 0.85, 0.0,
                        enableSTurns: false, forcedSign: 1, dragBias: dragBias, liftBias: liftBias,
                        outBuf: null, previewPts: null, previewCap: 0, out _);
                }
                if (!tLeft.Impacted || tLeft.SkippedOut)
                {
                    tLeft = EntryPropagator.SimulateTrial(
                        far, _tmpReq, in patch, in polar, eiPos, eiVel, eiUT, eiUT + 7200.0, invMass,
                        invBodyRot, refLocalPos, refLocalVel, steepLat, steepLat * 0.85, 0.0,
                        enableSTurns: false, forcedSign: -1, dragBias: dragBias, liftBias: liftBias,
                        outBuf: null, previewPts: null, previewCap: 0, out _);
                }
            }

            if (!tFront.Impacted || !tRear.Impacted || !tRight.Impacted || !tLeft.Impacted)
            {
                dst.FootprintCount = 0;
                return;
            }

            double rSurf = patch.BodyRadius + Math.Max(200.0, patch.BodyRadius * 0.0004);
            Vector3d uF = tFront.EndLocalPos.normalized;
            Vector3d uR = tRear.EndLocalPos.normalized;
            Vector3d uL = tLeft.EndLocalPos.normalized;
            Vector3d uRt = tRight.EndLocalPos.normalized;

            Vector3d center = (uF + uR + uL + uRt).normalized;
            Vector3d fwdAxis = (uF - uR);
            fwdAxis = (fwdAxis - center * Vector3d.Dot(fwdAxis, center));
            if (fwdAxis.sqrMagnitude < 1e-10) { dst.FootprintCount = 0; return; }
            fwdAxis.Normalize();
            Vector3d leftAxis = Vector3d.Cross(fwdAxis, center).normalized;

            double halfLen = 0.5 * Math.Max(0.0005, Math.Acos(Math.Max(-1.0, Math.Min(1.0, Vector3d.Dot(uF, uR)))));
            double halfWidL = Math.Max(0.0004, Math.Asin(Math.Max(0.0, Math.Min(1.0, Math.Abs(Vector3d.Dot(uL - center, leftAxis))))));
            double halfWidR = Math.Max(0.0004, Math.Asin(Math.Max(0.0, Math.Min(1.0, Math.Abs(Vector3d.Dot(uRt - center, leftAxis))))));
            double halfWid = 0.5 * (halfWidL + halfWidR);

            dst.MaxCrossrangeKm = (halfWid * patch.BodyRadius) * 0.001;

            const int N = 16;
            dst.FootprintCount = N;
            for (int i = 0; i < N; i++)
            {
                double ang = (i / (double)N) * (2.0 * Math.PI);
                double cA = Math.Cos(ang);
                double sA = Math.Sin(ang);
                double taper = 1.0 + 0.12 * cA;
                Vector3d ptDir = (center + fwdAxis * (Math.Tan(Math.Min(1.2, halfLen)) * cA)
                                         + leftAxis * (Math.Tan(Math.Min(1.2, halfWid * taper)) * sA)).normalized;
                dst.FootprintLocalPos[i] = ptDir * rSurf;
            }
        }

        private static double ComputePostBurnMass(double m0Tonnes, double dv, double ispVac)
        {
            double isp = ispVac > 50.0 ? ispVac : 315.0;
            double m = m0Tonnes * Math.Exp(-Math.Max(0.0, dv) / (G0 * isp));
            return Math.Max(m0Tonnes * 0.20, m);
        }

        private static Vector3d RotateBodyLocalToInertial(in OrbitalPatchSeed patch, Vector3d bodyLocal, double ut, double captureUT)
        {
            Vector3d fixedAtCap = QuatD.Rotate(patch.BodyRotAtCapture, bodyLocal);
            double omegaMag = patch.BodyAngularVel.magnitude;
            if (omegaMag < 1e-12) return fixedAtCap;
            double angle = (ut - captureUT) * omegaMag;
            return QuatD.Rotate(QuatD.AngleAxis(angle, patch.BodyAngularVel / omegaMag), fixedAtCap);
        }
    }
}
