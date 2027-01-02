using System;
using UnityEngine;
using VectorTrajectories.Core;

namespace VectorTrajectories
{
    /// <summary>
    /// Clean, zero-allocation public static API for VectorHUD and third-party mods.
    /// </summary>
    public static class TrajectoriesAPI
    {
        public static string Version => "0.2.0";
        public static bool IsActive => VectorTrajectoriesController.Instance != null && VectorTrajectoriesController.Instance.IsEngineActive;
        public static bool IsYieldingToLegacy => VectorTrajectoriesController.Instance != null && VectorTrajectoriesController.Instance.IsYieldingToLegacy;

        // Global overlay & solver settings
        public static bool DisplayTrajectories
        {
            get => TrajectoriesSettings.Instance != null && TrajectoriesSettings.Instance.DisplayTrajectories;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.DisplayTrajectories = value; TrajectoriesSettings.Instance.Save(); VectorTrajectoriesController.Instance?.MarkSolveDirty(); } }
        }

        public static bool DisplayInFlight
        {
            get => TrajectoriesSettings.Instance != null && TrajectoriesSettings.Instance.DisplayInFlight;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.DisplayInFlight = value; TrajectoriesSettings.Instance.Save(); } }
        }

        public static bool BodyFixedMode
        {
            get => TrajectoriesSettings.Instance != null && TrajectoriesSettings.Instance.BodyFixedMode;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.BodyFixedMode = value; TrajectoriesSettings.Instance.Save(); VectorTrajectoriesController.Instance?.MarkSolveDirty(); } }
        }

        public static bool DisplayComplete
        {
            get => TrajectoriesSettings.Instance != null && TrajectoriesSettings.Instance.DisplayComplete;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.DisplayComplete = value; TrajectoriesSettings.Instance.Save(); VectorTrajectoriesController.Instance?.MarkSolveDirty(); } }
        }

        public static bool UseCache
        {
            get => TrajectoriesSettings.Instance == null || TrajectoriesSettings.Instance.UseCache;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.UseCache = value; TrajectoriesSettings.Instance.Save(); VectorTrajectoriesController.Instance?.MarkSolveDirty(); } }
        }

        public static bool AutoUpdateAero
        {
            get => TrajectoriesSettings.Instance == null || TrajectoriesSettings.Instance.AutoUpdateAero;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.AutoUpdateAero = value; TrajectoriesSettings.Instance.Save(); } }
        }

        public static bool DefaultRetrograde
        {
            get => TrajectoriesSettings.Instance == null || TrajectoriesSettings.Instance.DefaultRetrograde;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.DefaultRetrograde = value; TrajectoriesSettings.Instance.Save(); } }
        }

        public static double IntegrationStepSize
        {
            get => TrajectoriesSettings.Instance != null ? TrajectoriesSettings.Instance.IntegrationStepSize : 1.5;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.IntegrationStepSize = Math.Max(0.25, Math.Min(5.0, value)); TrajectoriesSettings.Instance.Save(); VectorTrajectoriesController.Instance?.MarkSolveDirty(); } }
        }

        public static int MaxPatchCount
        {
            get => TrajectoriesSettings.Instance != null ? TrajectoriesSettings.Instance.MaxPatchCount : 4;
            set { if (TrajectoriesSettings.Instance != null) { TrajectoriesSettings.Instance.MaxPatchCount = Math.Max(1, Math.Min(4, value)); TrajectoriesSettings.Instance.Save(); VectorTrajectoriesController.Instance?.MarkSolveDirty(); } }
        }

        /// <summary>
        /// Zero-allocation single-call snapshot of all live trajectory telemetry, target errors, and NavBall guidance vectors.
        /// </summary>
        public static bool TryGetTelemetry(
            out bool hasImpact,
            out bool isAtmoImpact,
            out double timeTillImpact,
            out double impactLat,
            out double impactLon,
            out double impactVertSpd,
            out double impactHorizSpd,
            out float maxGForce,
            out bool hasTarget,
            out double targetLat,
            out double targetLon,
            out double targetDistMeters,
            out double targetNorthMeters,
            out double targetEastMeters,
            out bool hasNavGuidance,
            out Vector3 plannedDir,
            out Vector3 correctedDir,
            out string aeroModelName,
            out double solveMs,
            out int errorCount)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl == null || !ctrl.IsEngineActive)
            {
                hasImpact = isAtmoImpact = hasTarget = hasNavGuidance = false;
                timeTillImpact = impactLat = impactLon = impactVertSpd = impactHorizSpd = 0.0;
                targetLat = targetLon = targetDistMeters = targetNorthMeters = targetEastMeters = 0.0;
                maxGForce = 0f;
                plannedDir = correctedDir = Vector3.zero;
                aeroModelName = "OFF";
                solveMs = 0.0;
                errorCount = 0;
                return false;
            }

            ctrl.FillTelemetry(
                out hasImpact, out isAtmoImpact, out timeTillImpact,
                out impactLat, out impactLon, out impactVertSpd, out impactHorizSpd, out maxGForce,
                out hasTarget, out targetLat, out targetLon,
                out targetDistMeters, out targetNorthMeters, out targetEastMeters,
                out hasNavGuidance, out plannedDir, out correctedDir,
                out aeroModelName, out solveMs, out errorCount);
            return true;
        }

        public static bool TryGetAtmoEntryUT(out double entryUT)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
                return ctrl.TryGetAtmoEntryUT(out entryUT);
            entryUT = 0.0;
            return false;
        }

        /// <summary>
        /// Zero-GC atmospheric handoff snapshot for unified orbit renderers (e.g. MoarConics VectorOrbitRenderer):
        /// allows vacuum orbital conics to clip cleanly at <paramref name="atmoEntryUT"/> with zero double lines
        /// and harmonize inertial opacity when Body-Fixed mode is enabled.
        /// </summary>
        public static bool TryGetHandoffInfo(
            out bool active,
            out int bodyIndex,
            out bool hasAtmoEntry,
            out double atmoEntryUT,
            out bool hasImpact,
            out bool bodyFixed,
            out bool displayComplete,
            out int solveSeq)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
            {
                return ctrl.TryGetHandoffInfo(
                    out active, out bodyIndex, out hasAtmoEntry, out atmoEntryUT,
                    out hasImpact, out bodyFixed, out displayComplete, out solveSeq);
            }
            active = hasAtmoEntry = hasImpact = bodyFixed = displayComplete = false;
            bodyIndex = solveSeq = -1;
            atmoEntryUT = 0.0;
            return false;
        }

        public static void SetSharedRibbonWidthScale(float widthScale)
        {
            VectorTrajectoriesController.Instance?.SetSharedRibbonWidthScale(widthScale);
        }

        public static void SetBankGuidanceConfig(bool enabled, double maxBankDeg, double fixedBankDeg, bool invertLift, double terminalCutoffMach)
        {
            VectorTrajectoriesController.Instance?.SetBankGuidanceConfig(enabled, maxBankDeg, fixedBankDeg, invertLift, terminalCutoffMach);
        }

        public static void SetEnergyGuidanceConfig(
            bool enabled,
            bool useAutoAoASchedule,
            int vehicleClass,
            double maxAoADeg,
            double maxBankDeg,
            double fixedBankDeg,
            double corridorDeg,
            double rollRateDegSec,
            double maxGLimit,
            double taemDistMeters,
            double taemCutoffMach,
            bool invertLift,
            bool enableOnlineBias,
            bool enableAoAMod,
            bool showFootprint,
            int initialBankSign)
        {
            VectorTrajectoriesController.Instance?.SetEnergyGuidanceConfig(
                enabled, useAutoAoASchedule, vehicleClass, maxAoADeg, maxBankDeg, fixedBankDeg,
                corridorDeg, rollRateDegSec, maxGLimit, taemDistMeters, taemCutoffMach,
                invertLift, enableOnlineBias, enableAoAMod, showFootprint, initialBankSign);
        }

        public static void ResetOnlineAeroBias() => VectorTrajectoriesController.Instance?.ResetOnlineAeroBias();

        public static void SetTerminalOverlay(
            bool active, int bodyIndex,
            double rwyStartLat, double rwyStartLon, double rwyStartAlt,
            double rwyEndLat, double rwyEndLon, double rwyEndAlt,
            double hacCenterLat, double hacCenterLon, double hacRadiusMeters,
            double fafLat, double fafLon, double fafAlt,
            double wp1Lat, double wp1Lon, double wp1Alt,
            double glideslopeDeg, bool activeEndB)
        {
            VectorTrajectoriesController.Instance?.SetTerminalOverlay(
                active, bodyIndex,
                rwyStartLat, rwyStartLon, rwyStartAlt,
                rwyEndLat, rwyEndLon, rwyEndAlt,
                hacCenterLat, hacCenterLon, hacRadiusMeters,
                fafLat, fafLon, fafAlt,
                wp1Lat, wp1Lon, wp1Alt,
                glideslopeDeg, activeEndB);
        }

        public static bool RequestDeorbitPlan(double budgetDv, int dvMode, int maxOrbits, int forcedOrbitIndex, double activeStageIspVac, double availableDv)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            return ctrl != null && ctrl.IsEngineActive && ctrl.RequestDeorbitPlan(budgetDv, dvMode, maxOrbits, forcedOrbitIndex, activeStageIspVac, availableDv);
        }

        public static bool RequestDeorbitPlanSmart(
            double budgetDv,
            int dvMode,
            int searchMode,
            int maxOrbits,
            int forcedOrbitIndex,
            int maxNodes,
            double activeStageIspVac,
            double availableDv)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            return ctrl != null && ctrl.IsEngineActive &&
                   ctrl.RequestDeorbitPlanSmart(budgetDv, dvMode, searchMode, maxOrbits, forcedOrbitIndex, maxNodes, activeStageIspVac, availableDv);
        }

        public static void ClearDeorbitPlan() => VectorTrajectoriesController.Instance?.ClearDeorbitPlan();

        public static bool PlotDeorbitPlanNode(bool clearExistingNodes)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            return ctrl != null && ctrl.IsEngineActive && ctrl.PlotDeorbitPlanNode(clearExistingNodes);
        }

        public static bool TryGetEnergyTelemetry(
            out bool hasSolvedBank,
            out double solvedBank0Deg,
            out double solvedBankFDeg,
            out double solvedAoATrimDeg,
            out double commandedAoADeg,
            out double downrangeErrMeters,
            out double crossrangeErrMeters,
            out double peakHeatNorm,
            out double corridorMarginPct,
            out bool pathConstraintActive,
            out double aeroDragBias,
            out double aeroLiftBias,
            out bool hasPolar,
            out double bestLdAoADeg,
            out double hypersonicLD,
            out double supersonicLD,
            out double ballisticCoeff,
            out double estMaxCrossrangeKm,
            out int naturalLiftSign,
            out int reversalCount,
            out double nextReversalUT,
            out double nextReversalMach,
            out int corridorSampleCount)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
            {
                return ctrl.FillEnergyTelemetry(
                    out hasSolvedBank, out solvedBank0Deg, out solvedBankFDeg, out solvedAoATrimDeg, out commandedAoADeg,
                    out downrangeErrMeters, out crossrangeErrMeters, out peakHeatNorm, out corridorMarginPct, out pathConstraintActive,
                    out aeroDragBias, out aeroLiftBias, out hasPolar, out bestLdAoADeg, out hypersonicLD, out supersonicLD,
                    out ballisticCoeff, out estMaxCrossrangeKm, out naturalLiftSign, out reversalCount, out nextReversalUT,
                    out nextReversalMach, out corridorSampleCount);
            }
            hasSolvedBank = pathConstraintActive = hasPolar = false;
            solvedBank0Deg = solvedBankFDeg = solvedAoATrimDeg = commandedAoADeg = 0.0;
            downrangeErrMeters = crossrangeErrMeters = peakHeatNorm = 0.0;
            corridorMarginPct = 50.0; aeroDragBias = aeroLiftBias = 1.0;
            bestLdAoADeg = 15.0; hypersonicLD = supersonicLD = ballisticCoeff = estMaxCrossrangeKm = 0.0;
            naturalLiftSign = 1; reversalCount = corridorSampleCount = 0; nextReversalUT = nextReversalMach = 0.0;
            return false;
        }

        public static bool TryGetCorridorSample(
            int index,
            out float velocity,
            out float altitude,
            out float dragG,
            out float heatNorm,
            out float bankDeg,
            out float aoaDeg,
            out float equilAlt,
            out float thermalFloorAlt)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
                return ctrl.TryGetCorridorSample(index, out velocity, out altitude, out dragG, out heatNorm, out bankDeg, out aoaDeg, out equilAlt, out thermalFloorAlt);
            velocity = altitude = dragG = heatNorm = bankDeg = aoaDeg = equilAlt = thermalFloorAlt = 0f;
            return false;
        }

        public static bool TryGetReversalEvent(int index, out double ut, out double mach, out double alt, out int newSign)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
                return ctrl.TryGetReversalEvent(index, out ut, out mach, out alt, out newSign);
            ut = mach = alt = 0.0; newSign = 1;
            return false;
        }

        public static bool TryGetDeorbitPlanSummary(
            out bool isComputing,
            out bool valid,
            out int statusCode,
            out string statusSummary,
            out int selectedPass,
            out int totalPasses,
            out double burnUT,
            out Vector3d burnDvNode,
            out double usedDv,
            out double minReqDv,
            out double postBurnMass,
            out double entryUT,
            out double impactUT,
            out double entryGammaDeg,
            out double nomBank0Deg,
            out double nomBankFDeg,
            out double corridorMarginPct,
            out double peakG,
            out double peakHeatNorm,
            out double missMeters,
            out double maxCrossrangeKm,
            out int reversalCount,
            out double solveMs)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
            {
                return ctrl.FillDeorbitPlanSummary(
                    out isComputing, out valid, out statusCode, out statusSummary,
                    out selectedPass, out totalPasses, out burnUT, out burnDvNode,
                    out usedDv, out minReqDv, out postBurnMass, out entryUT, out impactUT,
                    out entryGammaDeg, out nomBank0Deg, out nomBankFDeg, out corridorMarginPct,
                    out peakG, out peakHeatNorm, out missMeters, out maxCrossrangeKm,
                    out reversalCount, out solveMs);
            }
            isComputing = valid = false;
            statusCode = selectedPass = totalPasses = reversalCount = 0;
            statusSummary = "OFF";
            burnUT = usedDv = minReqDv = postBurnMass = entryUT = impactUT = entryGammaDeg = 0.0;
            burnDvNode = Vector3d.zero;
            nomBank0Deg = nomBankFDeg = corridorMarginPct = peakG = peakHeatNorm = missMeters = maxCrossrangeKm = solveMs = 0.0;
            return false;
        }

        public static bool TryGetDeorbitPlanNodes(
            out int nodeCount,
            out double node1UT,
            out Vector3d node1Dv,
            out double node2UT,
            out Vector3d node2Dv,
            out double retroDv,
            out double normalDv)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
                return ctrl.FillDeorbitPlanNodes(out nodeCount, out node1UT, out node1Dv, out node2UT, out node2Dv, out retroDv, out normalDv);
            nodeCount = 0;
            node1UT = node2UT = retroDv = normalDv = 0.0;
            node1Dv = node2Dv = Vector3d.zero;
            return false;
        }

        public static bool TryGetPlanReversal(int index, out double ut, out double mach, out double alt, out int newSign)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
                return ctrl.TryGetPlanReversal(index, out ut, out mach, out alt, out newSign);
            ut = mach = alt = 0.0; newSign = 1;
            return false;
        }

        public static bool TryEvaluateScheduledAoARad(Vessel v, out double aoaRad)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
                return ctrl.TryEvaluateScheduledAoARad(v, out aoaRad);
            aoaRad = Math.PI;
            return false;
        }

        public static bool TryGetBankTelemetry(
            out bool hasSolvedBank,
            out double solvedBankDeg,
            out double downrangeErrMeters,
            out double crossrangeErrMeters)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl != null && ctrl.IsEngineActive)
                return ctrl.FillBankTelemetry(out hasSolvedBank, out solvedBankDeg, out downrangeErrMeters, out crossrangeErrMeters);
            hasSolvedBank = false;
            solvedBankDeg = downrangeErrMeters = crossrangeErrMeters = 0.0;
            return false;
        }

        public static bool GetDescentBand(int index, out double displayDeg, out bool horizon, out bool retrograde)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl == null) { displayDeg = 0.0; horizon = false; retrograde = true; return false; }
            var b = ctrl.DescentProfile.GetBand(index);
            displayDeg = b.DisplayAngleDeg;
            horizon = b.Horizon;
            retrograde = b.Retrograde;
            return true;
        }

        public static void SetDescentBand(int index, double displayDeg, bool horizon, bool retrograde)
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl == null) return;
            var b = ctrl.DescentProfile.GetBand(index);
            b.Horizon = horizon;
            b.Retrograde = retrograde;
            b.DisplayAngleDeg = displayDeg;
            ctrl.MarkProfileDirty();
        }

        public static void SetProgradeEntry()
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl == null) return;
            ctrl.DescentProfile.Reset(0.0);
            ctrl.MarkProfileDirty();
        }

        public static void SetRetrogradeEntry()
        {
            var ctrl = VectorTrajectoriesController.Instance;
            if (ctrl == null) return;
            ctrl.DescentProfile.Reset(Math.PI);
            ctrl.MarkProfileDirty();
        }

        public static bool IsProgradeEntry => VectorTrajectoriesController.Instance != null && VectorTrajectoriesController.Instance.DescentProfile.IsAllPrograde;
        public static bool IsRetrogradeEntry => VectorTrajectoriesController.Instance != null && VectorTrajectoriesController.Instance.DescentProfile.IsAllRetrograde;

        public static void SetTargetKSC() => VectorTrajectoriesController.Instance?.SetTargetKSC();
        public static void SetTargetImpact() => VectorTrajectoriesController.Instance?.SetTargetImpact();
        public static void SetTargetVessel() => VectorTrajectoriesController.Instance?.SetTargetVessel();
        public static void SetTargetWaypoint() => VectorTrajectoriesController.Instance?.SetTargetWaypoint();
        public static void SetTargetLatLon(double lat, double lon) => VectorTrajectoriesController.Instance?.SetTargetLatLon(lat, lon);
        public static void ClearTarget() => VectorTrajectoriesController.Instance?.ClearTarget();
        public static void ForceRecalculateAero() => VectorTrajectoriesController.Instance?.ForceRecalculateAero();
        public static string GetTargetBodyName() => VectorTrajectoriesController.Instance?.TargetProfile?.Body?.bodyName ?? string.Empty;
    }
}
