using System;
using UnityEngine;

namespace VectorTrajectories.Core
{
    /// <summary>
    /// Single preallocated sample point along a predicted trajectory (0 B GC).
    /// </summary>
    public struct TrajectorySample
    {
        public Vector3d InertialRelPos;
        public Vector3d BodyFixedRelPos;
        public Vector3d OrbitalVelocity;
        public double UT;
        public float GLoad;
        public bool IsAtmospheric;
    }

    /// <summary>
    /// Immutable orbital patch seed captured on the main thread from vessel.orbit / flightPlan / maneuverNodes.
    /// </summary>
    public struct OrbitalPatchSeed
    {
        public bool Valid;
        public int BodyIndex;
        public double StartUT;
        public double EndUT;
        public Vector3d StartPos;       // body-relative world frame (Y-up)
        public Vector3d StartVel;       // body-relative orbital velocity world frame
        public Vector3d ManeuverDeltaV; // optional burn applied at StartUT
        public double BodyRadius;
        public double GravParam;
        public double AtmoDepth;
        public double MaxTerrainAlt;
        public bool HasAtmosphere;
        public bool HasOcean;
        public Vector3d BodyAngularVel;
        public QuatD BodyRotAtCapture;
        public Vector3d BodyPosAtCapture;
    }

    /// <summary>
    /// Double-precision quaternion helper (Unity's Quaternion is float32; double precision keeps RSS 6371 km orbits crisp).
    /// </summary>
    public struct QuatD
    {
        public double x, y, z, w;

        public QuatD(double x, double y, double z, double w)
        {
            this.x = x; this.y = y; this.z = z; this.w = w;
        }

        public static QuatD FromUnity(Quaternion q) => new QuatD(q.x, q.y, q.z, q.w);

        public static QuatD AngleAxis(double angleRad, Vector3d axis)
        {
            double half = angleRad * 0.5;
            double s = Math.Sin(half);
            Vector3d a = axis.normalized;
            return new QuatD(a.x * s, a.y * s, a.z * s, Math.Cos(half));
        }

        public static QuatD Inverse(QuatD q)
        {
            double invSq = 1.0 / (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            return new QuatD(-q.x * invSq, -q.y * invSq, -q.z * invSq, q.w * invSq);
        }

        public static Vector3d Rotate(QuatD q, Vector3d v)
        {
            double tx = 2.0 * (q.y * v.z - q.z * v.y);
            double ty = 2.0 * (q.z * v.x - q.x * v.z);
            double tz = 2.0 * (q.x * v.y - q.y * v.x);
            return new Vector3d(
                v.x + q.w * tx + (q.y * tz - q.z * ty),
                v.y + q.w * ty + (q.z * tx - q.x * tz),
                v.z + q.w * tz + (q.x * ty - q.y * tx));
        }
    }

    /// <summary>
    /// Preallocated reusable trajectory output buffer (double-buffered between worker & main thread: 0 B GC!).
    /// </summary>
    public sealed class TrajectoryBuffer
    {
        public const int MaxPoints = 1024;
        public const int MaxTerrainBracketPoints = 32;

        public readonly TrajectorySample[] Points = new TrajectorySample[MaxPoints];
        public int PointCount;

        // Final low-altitude segment handed to the main thread for exact 8-step PQS terrain bisection
        public readonly TrajectorySample[] TerrainTail = new TrajectorySample[MaxTerrainBracketPoints];
        public int TerrainTailCount;
        public bool NeedsTerrainRefine;
        public bool TerrainRefined;

        public int SolveSeq;
        public int BodyIndex = -1;
        public double CaptureUT;
        public bool HasAtmoEntry;
        public double AtmoEntryUT;
        public bool HasImpact;
        public bool IsAtmosphericImpact;
        public double ImpactUT;
        public Vector3d RawImpactRelPos;       // inertial relative to body at ImpactUT
        public Vector3d ImpactBodyFixedRelPos; // rotated to current frame (BodyFixed at CaptureUT)
        public Vector3d ImpactBodyLocalPos;    // body-local fixed vector (invariant as planet rotates!)
        public Vector3d ImpactOrbitalVel;
        public double ImpactLat;
        public double ImpactLon;
        public double ImpactAlt;
        public double ImpactVertSpeed;
        public double ImpactHorizSpeed;
        public float MaxGForce;
        public double SolveMs;
        public int ErrorCount;
        public string AeroModelName = "Stock";
        public bool IsFarBurst;

        // Bank-angle / FNPEG-lite reentry guidance outputs (0 B GC)
        public bool HasSolvedBank;
        public double SolvedBankDeg;
        public double DownrangeErrMeters;
        public double CrossrangeErrMeters;

        public void Reset()
        {
            PointCount = 0;
            TerrainTailCount = 0;
            NeedsTerrainRefine = false;
            TerrainRefined = false;
            BodyIndex = -1;
            HasAtmoEntry = false;
            AtmoEntryUT = 0.0;
            HasImpact = false;
            IsAtmosphericImpact = false;
            ImpactUT = 0.0;
            RawImpactRelPos = Vector3d.zero;
            ImpactBodyFixedRelPos = Vector3d.zero;
            ImpactBodyLocalPos = Vector3d.zero;
            ImpactOrbitalVel = Vector3d.zero;
            ImpactLat = 0.0;
            ImpactLon = 0.0;
            ImpactAlt = 0.0;
            ImpactVertSpeed = 0.0;
            ImpactHorizSpeed = 0.0;
            MaxGForce = 0f;
            SolveMs = 0.0;
            HasSolvedBank = false;
            SolvedBankDeg = 0.0;
            DownrangeErrMeters = 0.0;
            CrossrangeErrMeters = 0.0;
        }
    }

    /// <summary>
    /// Snapshot of all inputs needed by the background worker for one complete trajectory solve.
    /// Reused in-place (zero allocation per solve).
    /// </summary>
    public sealed class SolveRequest
    {
        public const int MaxPatches = 4;

        public readonly OrbitalPatchSeed[] Patches = new OrbitalPatchSeed[MaxPatches];
        public int PatchCount;
        public double CaptureUT;
        public double VesselMassTonnes;
        public double IntegrationStepSize = 1.5;
        public bool UseCache = true;
        public bool BodyFixedMode;
        public bool DisplayComplete;

        // Descent profile snapshot (4 altitude bands)
        public DescentBandSnapshot Entry;
        public DescentBandSnapshot High;
        public DescentBandSnapshot Low;
        public DescentBandSnapshot Final;

        // Reference body aerodynamic provider reference
        public object FarSnapshot;
        public long FarSnapshotVersion;
        public Vector3d CapRefNose;
        public Vector3d CapRefDorsal;
        public Vector3d CapRefRight;
        public bool UseFar;
        public bool FarOffMainThread;

        // Stock fallback snapshot
        public StockAeroData StockData;

        // Bank-angle / Roll Reversal FNPEG-lite configuration (0 B GC)
        public bool BankGuidanceEnabled;
        public bool SolveOptimalBank;
        public double MaxBankRad;
        public double FixedBankCos = 1.0;
        public bool InvertLift;
        public double TerminalCutoffMach = 2.0;
        public bool HasTargetOnBody;
        public int TargetBodyIndex = -1;
        public Vector3d TargetBodyLocalPos;
    }

    public struct DescentBandSnapshot
    {
        public double AngleRad;
        public bool Horizon;
        public bool Retrograde;
    }

    /// <summary>
    /// Immutable thread-safe stock drag-cube + atmosphere lookup snapshot for non-FAR vessels.
    /// </summary>
    public sealed class StockAeroData
    {
        public const int AltSamples = 256;
        public double AtmoDepth;
        public double BodyRadius;
        public double DragAreaPrograde;   // Cd*A m^2 (approx sum from part drag cubes)
        public double DragAreaRetrograde; // Cd*A m^2
        public double DragAreaBroadside;  // Cd*A m^2
        public double LiftArea;           // Cl*A m^2
        public readonly double[] DensityTable = new double[AltSamples];
        public readonly double[] SpeedOfSoundTable = new double[AltSamples];

        public double SampleDensity(double alt)
        {
            if (AtmoDepth <= 1.0 || alt >= AtmoDepth) return 0.0;
            if (alt <= 0.0) return DensityTable[0];
            double t = (alt / AtmoDepth) * (AltSamples - 1);
            int idx = (int)t;
            if (idx >= AltSamples - 1) return DensityTable[AltSamples - 1];
            double frac = t - idx;
            return DensityTable[idx] * (1.0 - frac) + DensityTable[idx + 1] * frac;
        }

        public double SampleSpeedOfSound(double alt)
        {
            if (AtmoDepth <= 1.0) return 340.0;
            if (alt <= 0.0) return SpeedOfSoundTable[0];
            if (alt >= AtmoDepth) return SpeedOfSoundTable[AltSamples - 1];
            double t = (alt / AtmoDepth) * (AltSamples - 1);
            int idx = (int)t;
            if (idx >= AltSamples - 1) return SpeedOfSoundTable[AltSamples - 1];
            double frac = t - idx;
            return SpeedOfSoundTable[idx] * (1.0 - frac) + SpeedOfSoundTable[idx + 1] * frac;
        }
    }
}
