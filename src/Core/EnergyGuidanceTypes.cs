using System;

namespace VectorTrajectories.Core
{
    public enum EntryVehicleClass
    {
        Spaceplane = 0,
        Starship = 1,
        Capsule = 2
    }

    public enum DeorbitDvMode
    {
        CorridorOptimal = 0,
        ExactBudget = 1
    }

    public enum DeorbitSearchMode
    {
        Cheapest = 0,
        Earliest = 1
    }

    public enum DeorbitPlanStatus
    {
        Idle = 0,
        Go = 1,
        Marginal = 2,
        Unreachable = 3,
        InsufficientDv = 4,
        Error = 5
    }

    /// <summary>
    /// Auto-characterized aerodynamic polar metrics computed once per vessel/config change on the worker thread.
    /// Zero steady-state CPU or GC cost.
    /// </summary>
    public struct AeroPolarSummary
    {
        public bool Valid;
        public double MaxAoADeg;
        public double BestLdAoADeg;
        public double HypersonicLD;
        public double SupersonicLD;
        public double BallisticCoeffKgM2;
        public double EstMaxCrossrangeKm;
        public double HypersonicLiftAreaM2; // Cl*A at Mach 18, MaxAoA
        public double HypersonicDragAreaM2; // Cd*A at Mach 18, MaxAoA
        public int NaturalLiftSign;         // +1 if +AoA gives lift-up, -1 if inverted (e.g. retro capsule)
    }

    /// <summary>
    /// Predicted S-turn roll reversal event along the planned atmospheric entry trajectory.
    /// </summary>
    public struct ReversalEvent
    {
        public double UT;
        public double Mach;
        public double Altitude;
        public int NewBankSign; // +1 = Right, -1 = Left
        public Vector3d BodyLocalPos;
    }

    /// <summary>
    /// Compact sample for the pure-vector Altitude/Drag vs Velocity NASA Energy Corridor chart.
    /// </summary>
    public struct EnergyCorridorSample
    {
        public float Velocity;        // m/s airspeed
        public float Altitude;        // m ASL
        public float DragAccelG;      // aerodynamic deceleration (G)
        public float HeatRateNorm;    // convective heat flux / vehicle thermal limit (0..1.5)
        public float BankMagDeg;      // planned |bank| (deg)
        public float AoADeg;          // planned AoA (deg)
        public float EquilGlideAlt;   // upper skip/equilibrium glide boundary altitude (m)
        public float ThermalFloorAlt; // lower thermal/G-load corridor floor altitude (m)
    }

    /// <summary>
    /// Full NASA-class FNPEG / Energy Management configuration passed into SolveRequest (0 B GC).
    /// </summary>
    public struct EnergyGuidanceConfig
    {
        public bool Enabled;                 // True when FNPEG / S-turn energy guidance is active
        public bool UseAutoAoASchedule;      // True = Mach/Energy scheduled AoA from MaxAoA + polar; False = legacy 4-band DescentProfile
        public EntryVehicleClass VehicleClass;
        public double MaxAoADeg;             // User AoA limit: MAX AoA for Spaceplane (40)/Capsule (18); MIN AoA floor [MinAoA..85] for Starship (60)
        public double MaxBankRad;            // Max bank magnitude in radians
        public double FixedBankCos;          // Used when no landing target is set
        public double CorridorDeg;           // Crossrange azimuth deadband half-width at hypersonic Mach
        public double RollRateRadSec;        // Rate-limited bank maneuver speed in rad/s
        public double MaxGForceLimit;        // Structural G-load guard threshold
        public double TaemDistanceMeters;    // Optimal standoff distance uprange of target at TAEM handoff
        public double TaemCutoffMach;        // Terminal Mach handoff threshold (e.g. 2.0 plane, 0.85 starship)
        public double SkyGateAltMeters;      // Safe target altitude (m AGL) at Imaginary Line Sky Gate (0 = auto: 10 km RSS / 5 km Kerbin)
        public bool HasSkyGatePos;           // True when exact Runway Imaginary Line Sky Gate position is locked
        public Vector3d SkyGateBodyLocalPos; // Exact body-local position of Runway Imaginary Line Sky Gate (FAF)
        public bool InvertLift;              // User lift polarity invert toggle
        public bool EnableOnlineAeroBias;    // Feed live (kD, kL) aero estimator into predictor
        public bool EnableAoAModulation;     // Secondary AoA energy trim (Spaceplane [min..MaxAoA], Starship upward drag-brake [MinAoA..85]) when bank saturates
        public bool ShowFootprint;           // Render reachable landing footprint + reversal markers on Map View
        public int InitialBankSign;          // Current vessel/controller bank sign (+1 R, -1 L) for smooth reversal continuity
    }

    /// <summary>
    /// On-demand asynchronous Multi-Orbit Deorbit Burn Planner request (reused preallocated instance, 0 B GC).
    /// </summary>
    public sealed class DeorbitPlanRequest
    {
        public bool Valid;
        public int RequestId;
        public OrbitalPatchSeed OrbitPatch;
        public double CaptureUT;
        public double VesselMassTonnes;
        public double ActiveStageIspVac;
        public double AvailableDv;
        public double BudgetDv;
        public DeorbitDvMode DvMode;
        public DeorbitSearchMode SearchMode;
        public int MaxOrbitsToScan;
        public int ForcedOrbitIndex; // -1 = Auto Best Pass, 0..23 = specific pass
        public int MaxNodes = 2;     // 1 = single coupled 3D deorbit burn, 2 = allow Node1 plane-align + Node2 deorbit
        public EnergyGuidanceConfig Energy;
        public DescentBandSnapshot Entry;
        public DescentBandSnapshot High;
        public DescentBandSnapshot Low;
        public DescentBandSnapshot Final;

        public Vector3d TargetBodyLocalPos;
        public double TargetLatDeg;
        public double TargetLonDeg;

        public object FarSnapshot;
        public long FarSnapshotVersion;
        public Vector3d CapRefNose;
        public Vector3d CapRefDorsal;
        public Vector3d CapRefRight;
        public bool UseFar;
        public bool FarOffMainThread;
        public StockAeroData StockData;
        public int StockAeroSignature;
    }

    /// <summary>
    /// Double-buffered result of the Multi-Orbit Deorbit Burn Planner (preallocated buffers, 0 B steady-state GC).
    /// </summary>
    public sealed class DeorbitPlanResult
    {
        public const int MaxReversals = 8;
        public const int MaxFootprintPts = 24;
        public const int MaxPreviewPts = 256;

        public bool Valid;
        public int RequestId;
        public int BodyIndex = -1;
        public double CaptureUT;
        public DeorbitPlanStatus Status = DeorbitPlanStatus.Idle;
        public string StatusSummary = "IDLE";

        public int SelectedOrbitPass;
        public int TotalPassesScanned;
        public int NodeCount;                 // 1 = single 3D burn, 2 = Node1 Plane-Align + Node2 Deorbit
        public double Node1UT;
        public Vector3d Node1DeltaVNode;      // KSP ManeuverNode.DeltaV: (RadialOut, Normal, Prograde)
        public double Node1Dv;
        public double Node2UT;
        public Vector3d Node2DeltaVNode;      // Used when NodeCount == 2 (pure retrograde deorbit burn)
        public double Node2Dv;
        public double RetroDv;                // Total retrograde component (m/s)
        public double NormalDv;               // Total |normal| plane-targeting component (m/s)

        public double BurnUT;                 // First upcoming burn UT (Node1UT) for countdown
        public Vector3d BurnDeltaVNode;       // Primary deorbit burn vector (Node1 for 1N, Node2 for 2N)
        public double UsedDv;                 // Total mission deorbit dV (Node1Dv + Node2Dv)
        public double BudgetDv;
        public double MinRequiredDv;
        public double PostBurnMassTonnes;

        public double EntryInterfaceUT;
        public double ImpactUT;
        public double EntryGammaDeg;
        public double NominalBank0Deg;
        public double NominalBankFDeg;
        public double CorridorMarginPct;      // 50% = ideal center between 0 deg and MaxBank!
        public double PeakG;
        public double PeakHeatNorm;
        public double PredictedMissMeters;
        public double PredictedCrossrangeKm;
        public double MinRangeKm;
        public double MaxRangeKm;
        public double MaxCrossrangeKm;
        public double SolveMs;

        public AeroPolarSummary Polar;

        public readonly ReversalEvent[] Reversals = new ReversalEvent[MaxReversals];
        public int ReversalCount;

        public readonly Vector3d[] FootprintLocalPos = new Vector3d[MaxFootprintPts];
        public int FootprintCount;

        public readonly TrajectorySample[] PreviewPoints = new TrajectorySample[MaxPreviewPts];
        public int PreviewPointCount;

        public void Reset()
        {
            Valid = false;
            BodyIndex = -1;
            CaptureUT = 0.0;
            Status = DeorbitPlanStatus.Idle;
            StatusSummary = "IDLE";
            SelectedOrbitPass = 0;
            TotalPassesScanned = 0;
            NodeCount = 0;
            Node1UT = 0.0;
            Node1DeltaVNode = Vector3d.zero;
            Node1Dv = 0.0;
            Node2UT = 0.0;
            Node2DeltaVNode = Vector3d.zero;
            Node2Dv = 0.0;
            RetroDv = 0.0;
            NormalDv = 0.0;
            BurnUT = 0.0;
            BurnDeltaVNode = Vector3d.zero;
            UsedDv = 0.0;
            BudgetDv = 0.0;
            MinRequiredDv = 0.0;
            PostBurnMassTonnes = 0.0;
            EntryInterfaceUT = 0.0;
            ImpactUT = 0.0;
            EntryGammaDeg = 0.0;
            NominalBank0Deg = 0.0;
            NominalBankFDeg = 0.0;
            CorridorMarginPct = 0.0;
            PeakG = 0.0;
            PeakHeatNorm = 0.0;
            PredictedMissMeters = 0.0;
            PredictedCrossrangeKm = 0.0;
            MinRangeKm = 0.0;
            MaxRangeKm = 0.0;
            MaxCrossrangeKm = 0.0;
            SolveMs = 0.0;
            Polar = default;
            ReversalCount = 0;
            FootprintCount = 0;
            PreviewPointCount = 0;
        }
    }
}
