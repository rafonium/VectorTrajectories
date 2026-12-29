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
        public static string Version => "0.1.0";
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

        public static void SetBankGuidanceConfig(bool enabled, double maxBankDeg, double fixedBankDeg, bool invertLift, double terminalCutoffMach)
        {
            VectorTrajectoriesController.Instance?.SetBankGuidanceConfig(enabled, maxBankDeg, fixedBankDeg, invertLift, terminalCutoffMach);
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
