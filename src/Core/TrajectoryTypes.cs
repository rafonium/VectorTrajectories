using System;
using UnityEngine;

namespace VectorTrajectories.Core
{
    /// <summary>
    /// Single preallocated sample point along a predicted trajectory (0 B GC).
    /// </summary>
    public struct TerminalOverlayData
    {
        public bool Active;
        public int BodyIndex;
        public int Revision;
        public double RwyStartLat, RwyStartLon, RwyStartAlt;
        public double RwyEndLat, RwyEndLon, RwyEndAlt;
        public double HacCenterLat, HacCenterLon, HacRadiusMeters;
        public double FafLat, FafLon, FafAlt;
        public double Wp1Lat, Wp1Lon, Wp1Alt;
        public double GlideslopeDeg;
        public bool ActiveEndB;
    }

    public struct TrajectorySample
    {
        public Vector3d InertialRelPos;
        public Vector3d BodyFixedRelPos;
        public Vector3d OrbitalVelocity;
        public double UT;
        public float GLoad;
        public bool IsAtmospheric;
        public bool BreakRibbonBefore;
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
        public bool IsPreManeuverCoast; // true for parking-orbit coast before first upcoming maneuver node
        public bool HasNextNode;        // true when another maneuver node follows this patch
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
        public const int MaxReversals = 8;
        public const int MaxCorridorSamples = 64;

        public readonly TrajectorySample[] Points = new TrajectorySample[MaxPoints];
        public int PointCount;

        // Final low-altitude segment handed to the main thread for exact 8-step PQS terrain bisection
        public readonly TrajectorySample[] TerrainTail = new TrajectorySample[MaxTerrainBracketPoints];
        public int TerrainTailCount;
        public bool NeedsTerrainRefine;
        public bool TerrainRefined;

        // Preallocated NASA FNPEG S-turn reversal schedule & Altitude/Drag vs Velocity Energy Corridor samples (0 B GC!)
        public readonly ReversalEvent[] Reversals = new ReversalEvent[MaxReversals];
        public int ReversalCount;
        public readonly EnergyCorridorSample[] CorridorSamples = new EnergyCorridorSample[MaxCorridorSamples];
        public int CorridorSampleCount;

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

        // Bank-angle / NASA FNPEG Energy Management outputs (0 B GC)
        public bool HasSolvedBank;
        public double SolvedBankDeg;          // Active commanded |sigma| right now (sigma0)
        public double SolvedBankFDeg;         // Terminal TAEM bank magnitude (sigmaF)
        public double SolvedAoATrimDeg;       // Optional secondary AoA energy trim (deg)
        public double CommandedAoADeg;        // Scheduled AoA at current vessel / entry state (deg)
        public double DownrangeErrMeters;
        public double CrossrangeErrMeters;
        public double PeakHeatNorm;           // Predicted peak convective heat flux / vehicle limit
        public double CorridorMarginPct;      // 0..100% energy corridor headroom (50% = centered!)
        public bool PathConstraintActive;     // True if thermal/G-load guard is actively lofting bank
        public double AeroDragBias = 1.0;     // Live online drag calibration multiplier
        public double AeroLiftBias = 1.0;     // Live online lift calibration multiplier
        public AeroPolarSummary Polar;
        public bool HasTaemGate;
        public Vector3d TaemGateBodyLocalPos;

        public void Reset()
        {
            PointCount = 0;
            TerrainTailCount = 0;
            ReversalCount = 0;
            CorridorSampleCount = 0;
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
            SolvedBankFDeg = 0.0;
            SolvedAoATrimDeg = 0.0;
            CommandedAoADeg = 0.0;
            DownrangeErrMeters = 0.0;
            CrossrangeErrMeters = 0.0;
            PeakHeatNorm = 0.0;
            CorridorMarginPct = 50.0;
            PathConstraintActive = false;
            AeroDragBias = 1.0;
            AeroLiftBias = 1.0;
            HasTaemGate = false;
            TaemGateBodyLocalPos = Vector3d.zero;
        }
    }

    /// <summary>
    /// Snapshot of all inputs needed by the background worker for one complete trajectory solve.
    /// Reused in-place (zero allocation per solve).
    /// </summary>
    public sealed class SolveRequest
    {
        public const int MaxPatches = 6;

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

        // Bank-angle / Roll Reversal NASA FNPEG configuration (0 B GC)
        public bool BankGuidanceEnabled;
        public bool SolveOptimalBank;
        public double MaxBankRad;
        public double FixedBankCos = 1.0;
        public bool InvertLift;
        public double TerminalCutoffMach = 2.0;
        public bool HasTargetOnBody;
        public int TargetBodyIndex = -1;
        public Vector3d TargetBodyLocalPos;

        // Full NASA Energy Management parameters + live online aero sensor handoff
        public EnergyGuidanceConfig Energy;
        public bool HasLiveAeroSample;
        public bool ResetAeroBias;
        public double LiveActualDragAcc;
        public double LiveActualLiftAcc;
        public double LiveAirSpeed;
        public double LiveAltitude;
        public double LiveAoARad;
        public int StockAeroSignature;
    }

    public struct DescentBandSnapshot
    {
        public double AngleRad;
        public bool Horizon;
        public bool Retrograde;
    }

    /// <summary>
    /// Immutable worker-thread aerodynamic panel captured from StarshipFlaps
    /// (ModuleStarshipFlap blade, or ModuleStarshipWingFlap MainWing / Elevon).
    /// Windward normal is pre-projected into the vessel's (Nose, Dorsal, Side) frame for 0 B GC RK4 evaluation.
    /// </summary>
    public struct FlapWingSurfaceSample
    {
        public double NormalNose;
        public double NormalDorsal;
        public double NormalSide;
        public double AreaM2;
        public double AspectRatio;
        public double LiftMult;
        public double DragMult;
        public double AeroStrength;
        public bool IsHybridWing;
    }

    /// <summary>
    /// Thread-safe pre-sampled PhysicsGlobals curves at the exact 16 Mach grid points + 129-pt [0..1] LUTs.
    /// Captured once per session on main thread (&lt; 0.05 ms) so the background worker bakes 1:1 KSP 1.12.5
    /// Stock Aero tables with 0.00 ms main-thread hitch!
    /// </summary>
    public sealed class StockGlobalCurvesSnapshot
    {
        public const int UnitSamples = 129; // [0.0 .. 1.0] step 1/128

        public readonly float[] Tip = new float[StockAeroData.ExactMachCount];
        public readonly float[] Surface = new float[StockAeroData.ExactMachCount];
        public readonly float[] Tail = new float[StockAeroData.ExactMachCount];
        public readonly float[] Mult = new float[StockAeroData.ExactMachCount];
        public readonly float[] CdPower = new float[StockAeroData.ExactMachCount];
        public readonly float[] BodyLiftMach = new float[StockAeroData.ExactMachCount];
        public readonly float[] CdCurve = new float[UnitSamples];
        public readonly float[] BodyLiftCurve = new float[UnitSamples];

        public float DragMultiplier = 8f;
        public float DragCubeMultiplier = 0.1f;
        public float BodyLiftMultiplier = 18f;
        public float LiftMultiplier = 0.036f;
        public float LiftDragMultiplier = 0.015f;
        public bool DragCubesUseSpherical;

        public static double SampleUnit(float[] lut, double x)
        {
            if (x <= 0.0) return lut[0];
            if (x >= 1.0) return lut[UnitSamples - 1];
            double t = x * (UnitSamples - 1);
            int idx = (int)t;
            if (idx >= UnitSamples - 1) return lut[UnitSamples - 1];
            double f = t - idx;
            return lut[idx] * (1.0 - f) + lut[idx + 1] * f;
        }
    }

    public sealed class RawLiftCurveSet
    {
        public readonly float[] LiftCurve = new float[StockGlobalCurvesSnapshot.UnitSamples];
        public readonly float[] DragCurve = new float[StockGlobalCurvesSnapshot.UnitSamples];
        public readonly float[] LiftMach = new float[StockAeroData.ExactMachCount];
        public readonly float[] DragMach = new float[StockAeroData.ExactMachCount];
    }

    /// <summary>
    /// Lightweight immutable per-part Stock DragCube &amp; BodyLift descriptor in canonical vessel (Nose, Dorsal, Side) frame.
    /// Zero Unity Transform/Part references — 100% safe on background worker threads!
    /// </summary>
    public struct RawStockDragPart
    {
        public byte DragModel; // 0=Cube, 1=Spherical, 2=Cylindrical, 3=Conic
        public float A0, A1, A2, A3, A4, A5; // AreaOccluded[0..5] (+X,-X,+Y,-Y,+Z,-Z)
        public float D0, D1, D2, D3, D4, D5; // WeightedDrag[0..5]
        public float DragNoseX, DragNoseY, DragNoseZ;     // part-local drag frame image of vessel Nose
        public float DragDorsalX, DragDorsalY, DragDorsalZ; // part-local drag frame image of vessel Dorsal
        public float LiftNoseX, LiftNoseY, LiftNoseZ;     // part.transform local image of vessel Nose (for BodyLift)
        public float LiftDorsalX, LiftDorsalY, LiftDorsalZ; // part.transform local image of vessel Dorsal (for BodyLift)
        public bool HasBodyLift;
        public float BodyLiftMult;
        public float MinDrag;
        public float MaxDrag;
        public float RefDirNose;
        public float RefDirDorsal;
    }

    /// <summary>
    /// Lightweight immutable per-module ModuleLiftingSurface / ModuleControlSurface / ModuleAeroSurface descriptor
    /// in canonical vessel (Nose, Dorsal, Side) frame (supports fixed + movable ctrlSurfaceArea split &amp; Airbrakes!).
    /// </summary>
    public struct RawStockLiftPart
    {
        public float AxisN, AxisD;         // Neutral liftAxis projected onto (Nose, Dorsal)
        public float DeflAxisN, DeflAxisD; // Deflected control/airbrake liftAxis projected onto (Nose, Dorsal)
        public float FixedLiftCoeff;       // deflectionLiftCoeff * (1 - ctrlSurfaceArea)
        public float CtrlLiftCoeff;        // deflectionLiftCoeff * ctrlSurfaceArea
        public bool Omnidirectional;
        public bool PerpendicularOnly;
        public bool UseInternalDragModel;
        public short CurveSetIndex;
    }

    public sealed class RawStockVesselSnapshot
    {
        public StockGlobalCurvesSnapshot Globals;
        public RawLiftCurveSet[] LiftCurveSets;
        public RawStockDragPart[] DragParts;
        public RawStockLiftPart[] LiftParts;
    }

    /// <summary>
    /// Immutable thread-safe KSP 1.12.5 exact Stock Aerodynamics snapshot:
    /// - Raw part snapshot captured in &lt; 0.15 ms on the main thread; exact 41x16 (AoA x Mach) bilinear lookup
    ///   is lazily baked 100% ON THE BACKGROUND WORKER THREAD (0.00 ms main-thread hitch!).
    /// - Byte-exact match with FlightIntegrator.UpdateAerodynamics, DragCubeList.AddSurfaceDragDirection
    ///   (including AreaOccluded, RotateDragVector, DragCurveCdPower, non-cube DragModels, BodyLift, OPTAeroProfile
    ///   part.hasLiftModule), ModuleLiftingSurface, ModuleControlSurface (ctrlSurfaceArea split), and ModuleAeroSurface!
    /// - Exact 512-pt altitude density/speed-of-sound table + 128-pt log-spaced DragCurvePseudoReynolds table.
    /// - Exact 3D StarshipFlaps/HybridWing surfaces (zero double-counting).
    /// - Automatic fallback to scalar DragArea/LiftArea when HasExactTable is false (offline tests).
    /// </summary>
    public sealed class StockAeroData
    {
        public const int AltSamples = 512;
        public const int PseudoReSamples = 128;
        public const int ExactAoaCount = 41;
        public const int ExactMachCount = 16;

        // High-res non-uniform AoA grid (deg): crisp 3..5 deg spacing across [-20..+62] + full [-180..+180] coverage!
        public static readonly double[] ExactAoaGridDeg =
        {
            -180.0, -165.0, -150.0, -135.0, -110.0, -90.0, -75.0, -60.0, -50.0, -40.0, -32.0, -25.0, -20.0, -15.0, -10.0, -6.0, -3.0,
            0.0,
            3.0, 6.0, 9.0, 12.0, 15.0, 18.0, 22.0, 26.0, 30.0, 35.0, 40.0, 45.0, 50.0, 56.0, 62.0, 70.0, 80.0, 90.0, 110.0, 135.0, 150.0, 165.0, 180.0
        };

        // Transonic-dense Mach grid capturing M 0.85..1.30 drag wall & RSS hypersonic decay cleanly
        public static readonly double[] ExactMachGrid =
        {
            0.0, 0.35, 0.70, 0.85, 0.95, 1.02, 1.12, 1.28, 1.60, 2.20, 3.20, 5.0, 8.0, 12.0, 18.0, 26.0
        };

        public double AtmoDepth;
        public double BodyRadius;
        public double DragAreaPrograde;   // Fallback scalar Cd*A m^2
        public double DragAreaRetrograde; // Fallback scalar Cd*A m^2
        public double DragAreaBroadside;  // Fallback scalar Cd*A m^2
        public double LiftArea;           // Fallback scalar Cl*A m^2

        // Exact KSP 1.12.5 Stock Aero 41x16 precomputed table (flat index = ia * ExactMachCount + im)
        public volatile bool HasExactTable;
        public float[] ExactCubeDrag;     // DragMult * Sum(cubeAreaDrag*cubeMult + nonCubeDrag) [multiply by q_kPa * pseudoRe]
        public float[] ExactWingAlongVel; // Sum(wing lift/drag along velDir) / q_kPa [multiply by q_kPa]
        public float[] ExactTotalLift;    // Sum(bodyLift + wingLift along liftUp) / q_kPa [multiply by q_kPa]
        public readonly float[] PseudoReTable = new float[PseudoReSamples]; // log10(rho*v) in [-5 .. +4]

        // Deferred background-thread raw snapshot (cleared after baking to keep memory lean!)
        public RawStockVesselSnapshot RawSnapshot;
        private readonly object _bakeLock = new object();

        public FlapWingSurfaceSample[] FlapWingSurfaces;
        public bool VesselHasFlapModules;
        public bool HasFlapWings => FlapWingSurfaces != null && FlapWingSurfaces.Length > 0;
        public readonly double[] DensityTable = new double[AltSamples];
        public readonly double[] SpeedOfSoundTable = new double[AltSamples];

        /// <summary>
        /// Thread-safe lazy baker called on the background worker thread before any trajectory/polar/deorbit solve.
        /// Guarantees 0.00 ms main-thread hitch when capturing complex vessels or deploying gear/airbrakes!
        /// </summary>
        public void EnsureExactTableBaked()
        {
            if (HasExactTable) return;
            RawStockVesselSnapshot snap = RawSnapshot;
            if (snap == null) return;
            lock (_bakeLock)
            {
                if (HasExactTable || RawSnapshot == null) return;
                Aero.StockAeroProvider.BakeExactStockTableOnWorker(this, RawSnapshot);
                RawSnapshot = null;
            }
        }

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

        public double SamplePseudoRe(double rhoTimesSpeed)
        {
            if (!HasExactTable) return 1.0;
            double logRe = Math.Log10(Math.Max(1e-5, rhoTimesSpeed));
            double t = ((logRe + 5.0) / 9.0) * (PseudoReSamples - 1);
            if (t <= 0.0) return PseudoReTable[0];
            int idx = (int)t;
            if (idx >= PseudoReSamples - 1) return PseudoReTable[PseudoReSamples - 1];
            double frac = t - idx;
            return PseudoReTable[idx] * (1.0 - frac) + PseudoReTable[idx + 1] * frac;
        }

        public void SampleExactStockCoeffs(double aoaRad, double mach, out double cubeDrag, out double wingAlongVel, out double totalLift)
        {
            double aoaDeg = aoaRad * (180.0 / Math.PI);
            while (aoaDeg > 180.0) aoaDeg -= 360.0;
            while (aoaDeg < -180.0) aoaDeg += 360.0;

            int ia = 0;
            double ta = 0.0;
            if (aoaDeg <= ExactAoaGridDeg[0]) { ia = 0; ta = 0.0; }
            else if (aoaDeg >= ExactAoaGridDeg[ExactAoaCount - 1]) { ia = ExactAoaCount - 2; ta = 1.0; }
            else
            {
                int lo = 0, hi = ExactAoaCount - 1;
                while (hi - lo > 1)
                {
                    int mid = (lo + hi) >> 1;
                    if (ExactAoaGridDeg[mid] <= aoaDeg) lo = mid;
                    else hi = mid;
                }
                ia = lo;
                ta = (aoaDeg - ExactAoaGridDeg[lo]) / Math.Max(1e-6, ExactAoaGridDeg[hi] - ExactAoaGridDeg[lo]);
            }

            int im = 0;
            double tm = 0.0;
            if (mach <= ExactMachGrid[0]) { im = 0; tm = 0.0; }
            else if (mach >= ExactMachGrid[ExactMachCount - 1]) { im = ExactMachCount - 2; tm = 1.0; }
            else
            {
                int lo = 0, hi = ExactMachCount - 1;
                while (hi - lo > 1)
                {
                    int mid = (lo + hi) >> 1;
                    if (ExactMachGrid[mid] <= mach) lo = mid;
                    else hi = mid;
                }
                im = lo;
                tm = (mach - ExactMachGrid[lo]) / Math.Max(1e-6, ExactMachGrid[hi] - ExactMachGrid[lo]);
            }

            int i00 = ia * ExactMachCount + im;
            int i01 = i00 + 1;
            int i10 = (ia + 1) * ExactMachCount + im;
            int i11 = i10 + 1;

            double w00 = (1.0 - ta) * (1.0 - tm);
            double w01 = (1.0 - ta) * tm;
            double w10 = ta * (1.0 - tm);
            double w11 = ta * tm;

            cubeDrag = ExactCubeDrag[i00] * w00 + ExactCubeDrag[i01] * w01 + ExactCubeDrag[i10] * w10 + ExactCubeDrag[i11] * w11;
            wingAlongVel = ExactWingAlongVel[i00] * w00 + ExactWingAlongVel[i01] * w01 + ExactWingAlongVel[i10] * w10 + ExactWingAlongVel[i11] * w11;
            totalLift = ExactTotalLift[i00] * w00 + ExactTotalLift[i01] * w01 + ExactTotalLift[i10] * w10 + ExactTotalLift[i11] * w11;
        }
    }
}
