using System;
using System.Collections.Generic;
using UnityEngine;
using VectorTrajectories.Core;

namespace VectorTrajectories.Rendering
{
    /// <summary>
    /// Zero-GC Map View trajectory & surface crosshair renderer attached to PlanetariumCamera.Camera.
    /// Reuses a single dynamic Mesh + preallocated List buffers (0 B/frame GC!) using KSP's native
    /// MapView.fetch.orbitLinesMaterial across both 3D (layer 24) and 2D (layer 31) orbit line modes.
    /// </summary>
    public sealed class MapTrajectoryOverlay : MonoBehaviour
    {
        private const float RibbonWidth = 2.8f;

        private GameObject _meshGo;
        private Mesh _mesh;
        private MeshRenderer _renderer;
        private Material _material;

        // Reused preallocated lists -> 0 B/frame GC via Unity 2019.4 Mesh.SetVertices(List<T>)!
        private readonly List<Vector3> _verts = new List<Vector3>(2048);
        private readonly List<Vector2> _uvs = new List<Vector2>(2048);
        private readonly List<Color32> _colors = new List<Color32>(2048);
        private readonly List<int> _tris = new List<int>(6144);

        private TrajectoryBuffer _buf;
        private DeorbitPlanResult _plan;
        private TerminalOverlayData _termOverlay;
        private bool _showFootprint = true;
        private TargetProfileState _target;
        private TrajectoriesSettings _cfg;
        private Vessel _vessel;

        // Dirty-check state -> 0.00 ms/frame when camera & trajectory are steady!
        private int _lastSeq = -1;
        private int _lastPlanId = -1;
        private int _lastTermRev = -1;
        private bool _lastTermActive;
        private bool _lastShowFootprint = true;
        private int _lastPointCount = -1;
        private int _lastBodyIdx = -1;
        private bool _lastBodyFixed;
        private bool _lastComplete;
        private bool _lastDraw3D;
        private bool _lastHasTarget;
        private Vector3d _lastTgtLocal;
        private Vector3 _lastCamPos;
        private Vector3 _lastCamFwd;
        private float _lastCamFov;
        private int _lastScreenH;
        private float _lastRebuildTime = -10f;

        // Per-rebuild cached camera basis for zero-projection 3D billboard ribbon
        private Vector3 _camPos;
        private Vector3 _camFwd;
        private Vector3 _camUp;
        private float _pixelScale;

        public void Bind(TrajectoryBuffer buf, TargetProfileState target, TrajectoriesSettings cfg, Vessel vessel,
            DeorbitPlanResult plan = null, bool showFootprint = true, in TerminalOverlayData termOverlay = default)
        {
            _buf = buf;
            _plan = plan;
            _termOverlay = termOverlay;
            _showFootprint = showFootprint;
            _target = target;
            _cfg = cfg;
            _vessel = vessel;
        }

        private void Awake()
        {
            _material = MapView.fetch != null ? MapView.fetch.orbitLinesMaterial : null;
            _meshGo = new GameObject("VectorTrajectories_MapMesh");
            _meshGo.layer = MapView.Draw3DLines ? 24 : 31;
            var mf = _meshGo.AddComponent<MeshFilter>();
            _mesh = new Mesh { name = "VectorTrajectoriesRibbon" };
            _mesh.MarkDynamic();
            mf.sharedMesh = _mesh;

            _renderer = _meshGo.AddComponent<MeshRenderer>();
            _renderer.receiveShadows = false;
            _renderer.shadowCastingMode = UnityEngine.Rendering.ShadowCastingMode.Off;
            _renderer.sharedMaterial = _material;
            _renderer.enabled = false;
        }

        private void OnDestroy()
        {
            if (_mesh != null) Destroy(_mesh);
            if (_meshGo != null) Destroy(_meshGo);
            _mesh = null;
            _meshGo = null;
            _renderer = null;
        }

        private void OnPreRender()
        {
            if (_renderer == null || _mesh == null) return;

            bool hasPlanOverlay = _showFootprint && _plan != null && _plan.Valid && _vessel != null &&
                                  _vessel.mainBody != null && _plan.BodyIndex == _vessel.mainBody.flightGlobalsIndex &&
                                  (_plan.FootprintCount >= 3 || _plan.PreviewPointCount >= 2);
            bool hasTermOverlay = _termOverlay.Active && _vessel != null && _vessel.mainBody != null &&
                                  _termOverlay.BodyIndex == _vessel.mainBody.flightGlobalsIndex &&
                                  _termOverlay.HacRadiusMeters > 100.0;
            bool show = MapView.MapIsEnabled && _cfg != null && (_cfg.DisplayTrajectories || hasPlanOverlay || hasTermOverlay) &&
                        _vessel != null && ((_buf != null && _buf.PointCount >= 2) || hasPlanOverlay || hasTermOverlay);
            if (!show)
            {
                if (_renderer.enabled) _renderer.enabled = false;
                _lastSeq = -1;
                return;
            }

            Camera cam = PlanetariumCamera.Camera;
            CelestialBody body = _vessel.mainBody;
            if (cam == null || body == null || ((_buf == null || _buf.BodyIndex != body.flightGlobalsIndex) && !hasPlanOverlay && !hasTermOverlay))
            {
                if (_renderer.enabled) _renderer.enabled = false;
                _lastSeq = -1;
                return;
            }

            if (_material == null && MapView.fetch != null)
            {
                _material = MapView.fetch.orbitLinesMaterial;
                _renderer.sharedMaterial = _material;
            }

            bool draw3D = MapView.Draw3DLines;
            int desiredLayer = draw3D ? 24 : 31;
            if (_meshGo.layer != desiredLayer) _meshGo.layer = desiredLayer;

            Transform ct = cam.transform;
            Vector3 cPos = ct.position;
            Vector3 cFwd = ct.forward;
            float fov = cam.fieldOfView;
            int sh = Math.Max(1, cam.pixelHeight);
            bool hasTgt = _target != null && _target.HasTarget && _target.Body == body;
            Vector3d tgtLoc = hasTgt && _target.LocalPos.HasValue ? _target.LocalPos.Value : Vector3d.zero;
            float now = Time.unscaledTime;

            int planId = (_plan != null && _plan.Valid) ? _plan.RequestId : -1;
            int bufSeq = _buf != null ? _buf.SolveSeq : -1;
            int bufCnt = _buf != null ? _buf.PointCount : 0;
            bool dirty = !_renderer.enabled
                || bufSeq != _lastSeq
                || planId != _lastPlanId
                || _termOverlay.Revision != _lastTermRev
                || hasTermOverlay != _lastTermActive
                || _showFootprint != _lastShowFootprint
                || bufCnt != _lastPointCount
                || body.flightGlobalsIndex != _lastBodyIdx
                || _cfg.BodyFixedMode != _lastBodyFixed
                || _cfg.DisplayComplete != _lastComplete
                || draw3D != _lastDraw3D
                || hasTgt != _lastHasTarget
                || (hasTgt && (tgtLoc - _lastTgtLocal).sqrMagnitude > 1.0)
                || (cPos - _lastCamPos).sqrMagnitude > 1e-6f
                || (cFwd - _lastCamFwd).sqrMagnitude > 1e-6f
                || Mathf.Abs(fov - _lastCamFov) > 0.01f
                || sh != _lastScreenH
                || ((_cfg.BodyFixedMode || hasPlanOverlay || hasTermOverlay) && now - _lastRebuildTime >= 0.06f);

            if (!dirty) return;

            _lastSeq = bufSeq;
            _lastPlanId = planId;
            _lastTermRev = _termOverlay.Revision;
            _lastTermActive = hasTermOverlay;
            _lastShowFootprint = _showFootprint;
            _lastPointCount = bufCnt;
            _lastBodyIdx = body.flightGlobalsIndex;
            _lastBodyFixed = _cfg.BodyFixedMode;
            _lastComplete = _cfg.DisplayComplete;
            _lastDraw3D = draw3D;
            _lastHasTarget = hasTgt;
            _lastTgtLocal = tgtLoc;
            _lastCamPos = cPos;
            _lastCamFwd = cFwd;
            _lastCamFov = fov;
            _lastScreenH = sh;
            _lastRebuildTime = now;

            _camPos = cPos;
            _camFwd = cFwd;
            _camUp = ct.up;
            _pixelScale = 2f * Mathf.Tan(fov * 0.5f * Mathf.Deg2Rad) / sh;

            RebuildMesh(cam, body, draw3D);
            _renderer.enabled = _tris.Count >= 3;
        }

        private void RebuildMesh(Camera cam, CelestialBody body, bool draw3D)
        {
            _verts.Clear();
            _uvs.Clear();
            _colors.Clear();
            _tris.Clear();

            double now = Planetarium.GetUniversalTime();
            Vector3d bodyPos = body.position;
            bool bodyFixed = _cfg.BodyFixedMode;
            bool showTraj = _cfg.DisplayTrajectories && _buf != null && _buf.BodyIndex == body.flightGlobalsIndex;
            bool showVac = bodyFixed || _cfg.DisplayComplete;
            double maxAtmoDrawR = body.Radius + Math.Max(body.atmosphereDepth * 3.0, body.Radius * 0.5);

            // Keep body-fixed curve synchronized with continuous planet rotation between background solves
            double omegaMag = body.angularVelocity.magnitude;
            Vector3d omegaAxis = omegaMag > 1e-12 ? (body.angularVelocity / omegaMag) : Vector3d.down;
            double dtSinceCap = _buf != null ? (now - _buf.CaptureUT) : 0.0;
            QuatD rotDelta = omegaMag > 1e-12
                ? QuatD.AngleAxis(dtSinceCap * omegaMag, omegaAxis)
                : new QuatD(0, 0, 0, 1);

            if (showTraj)
            {
                int count = _buf.PointCount;
                int runStartVert = -1;
                Vector3 prevScaled = Vector3.zero;
                bool hasPrev = false;

                for (int i = 0; i < count; i++)
                {
                    TrajectorySample s = _buf.Points[i];
                    if (!showVac && !s.IsAtmospheric)
                    {
                        hasPrev = false;
                        runStartVert = -1;
                        continue;
                    }
                    if (s.BreakRibbonBefore)
                    {
                        hasPrev = false;
                        runStartVert = -1;
                    }

                    Vector3d rel = bodyFixed ? QuatD.Rotate(rotDelta, s.BodyFixedRelPos) : s.InertialRelPos;
                    double relMag = rel.magnitude;
                    if (double.IsNaN(relMag) || double.IsInfinity(relMag) || (s.IsAtmospheric && relMag > maxAtmoDrawR))
                    {
                        hasPrev = false;
                        runStartVert = -1;
                        continue;
                    }

                    Vector3 curScaled = (Vector3)ScaledSpace.LocalToScaledSpace(bodyPos + rel);
                    Color32 col = SampleColor32(in s);

                    if (!hasPrev)
                    {
                        Vector3 nextScaled = curScaled;
                        if (i + 1 < count)
                        {
                            TrajectorySample sn = _buf.Points[i + 1];
                            Vector3d relN = bodyFixed ? QuatD.Rotate(rotDelta, sn.BodyFixedRelPos) : sn.InertialRelPos;
                            double rNMag = relN.magnitude;
                            if (!double.IsNaN(rNMag) && !double.IsInfinity(rNMag) && (!sn.IsAtmospheric || rNMag <= maxAtmoDrawR))
                                nextScaled = (Vector3)ScaledSpace.LocalToScaledSpace(bodyPos + relN);
                        }
                        Vector3 syntheticPrev = curScaled - (nextScaled - curScaled);
                        runStartVert = _verts.Count;
                        PushRibbonEdgeScaled(cam, draw3D, syntheticPrev, curScaled, RibbonWidth, col);
                        prevScaled = curScaled;
                        hasPrev = true;
                        continue;
                    }

                    int vIdx = _verts.Count;
                    PushRibbonEdgeScaled(cam, draw3D, prevScaled, curScaled, RibbonWidth, col);

                    if (vIdx - runStartVert >= 2)
                    {
                        int p0 = vIdx - 2;
                        int p1 = vIdx - 1;
                        _tris.Add(p0); _tris.Add(p1); _tris.Add(vIdx + 1);
                        _tris.Add(p0); _tris.Add(vIdx + 1); _tris.Add(vIdx);
                    }
                    prevScaled = curScaled;
                }

                // Impact crosshair (crisp red X pinned to exact planet surface)
                if (_buf.HasImpact)
                {
                    Vector3d impRel = body.transform.TransformDirection(_buf.ImpactBodyLocalPos);
                    AddSurfaceCrosshair(cam, draw3D, body, impRel, new Color32(239, 68, 68, 255));
                }
            }

            // Target crosshair (crisp emerald green X pinned to exact planet surface)
            if (_target != null && _target.HasTarget && _target.Body == body && _target.WorldRelPos.HasValue)
            {
                AddSurfaceCrosshair(cam, draw3D, body, _target.WorldRelPos.Value, new Color32(34, 197, 94, 255));
            }

            // NASA Entry Overlays (zero extra GameObjects/draw calls — batched into the same dynamic Mesh!)
            if (_showFootprint)
            {
                bool liveImpactShown = showTraj && _buf.HasImpact;

                // 1. Live predicted S-turn roll reversal diamonds (amber) + TAEM Energy Gate diamond (cyan)
                if (liveImpactShown)
                {
                    for (int r = 0; r < _buf.ReversalCount; r++)
                    {
                        Vector3d revRel = body.transform.TransformDirection(_buf.Reversals[r].BodyLocalPos);
                        AddSurfaceDiamond(cam, draw3D, body, revRel, 0.72f, new Color32(245, 158, 11, 255));
                    }
                    if (_buf.HasTaemGate)
                    {
                        Vector3d gateRel = body.transform.TransformDirection(_buf.TaemGateBodyLocalPos);
                        AddSurfaceDiamond(cam, draw3D, body, gateRel, 0.85f, new Color32(56, 189, 248, 255));
                    }
                }

                // 2. Deorbit Plan Reachable Landing Footprint Polygon & Preview S-Turn Ribbon!
                if (_plan != null && _plan.Valid && _plan.BodyIndex == body.flightGlobalsIndex)
                {
                    if (_plan.FootprintCount >= 3)
                    {
                        Color32 fpCol = _plan.Status == DeorbitPlanStatus.Go
                            ? new Color32(56, 189, 248, 210)
                            : (_plan.Status == DeorbitPlanStatus.Marginal
                                ? new Color32(245, 158, 11, 210)
                                : new Color32(239, 68, 68, 195));

                        int fpN = _plan.FootprintCount;
                        for (int i = 0; i < fpN; i++)
                        {
                            Vector3d a = bodyPos + body.transform.TransformDirection(_plan.FootprintLocalPos[i]);
                            Vector3d b = bodyPos + body.transform.TransformDirection(_plan.FootprintLocalPos[(i + 1) % fpN]);
                            AddRibbonSegment(cam, draw3D, a, b, 2.2f, fpCol);
                        }
                    }

                    // Show preview S-turn ribbon & reversal diamonds ONLY when live trajectory impact isn't already displayed!
                    if (!liveImpactShown && _plan.PreviewPointCount >= 2)
                    {
                        double dtPlan = now - (_plan.CaptureUT > 1.0 ? _plan.CaptureUT : (_buf != null ? _buf.CaptureUT : now));
                        QuatD planRotDelta = omegaMag > 1e-12
                            ? QuatD.AngleAxis(dtPlan * omegaMag, omegaAxis)
                            : new QuatD(0, 0, 0, 1);

                        Color32 prevCol = new Color32(56, 189, 248, 195);
                        int pCnt = _plan.PreviewPointCount;
                        for (int i = 0; i < pCnt - 1; i++)
                        {
                            Vector3d rA = bodyFixed ? QuatD.Rotate(planRotDelta, _plan.PreviewPoints[i].BodyFixedRelPos) : _plan.PreviewPoints[i].InertialRelPos;
                            Vector3d rB = bodyFixed ? QuatD.Rotate(planRotDelta, _plan.PreviewPoints[i + 1].BodyFixedRelPos) : _plan.PreviewPoints[i + 1].InertialRelPos;
                            double mA = rA.magnitude, mB = rB.magnitude;
                            if (double.IsNaN(mA) || double.IsNaN(mB) || mA > maxAtmoDrawR || mB > maxAtmoDrawR)
                                continue;
                            AddRibbonSegment(cam, draw3D, bodyPos + rA, bodyPos + rB, 2.2f, prevCol);
                        }
                        for (int r = 0; r < _plan.ReversalCount; r++)
                        {
                            Vector3d revRel = body.transform.TransformDirection(_plan.Reversals[r].BodyLocalPos);
                            AddSurfaceDiamond(cam, draw3D, body, revRel, 0.72f, new Color32(245, 158, 11, 235));
                        }
                    }
                }
            }

            // 3. NASA TAEM HAC Cylinder + Extended Centerline + Runway Strip (batched in the same zero-GC Mesh!)
            if (_termOverlay.Active && _termOverlay.BodyIndex == body.flightGlobalsIndex && _termOverlay.HacRadiusMeters > 100.0)
            {
                AddTerminalHacMapOverlay(cam, draw3D, body);
            }

            _mesh.Clear(false);
            if (_tris.Count >= 3)
            {
                _mesh.SetVertices(_verts);
                _mesh.SetUVs(0, _uvs);
                _mesh.SetColors(_colors);
                _mesh.SetTriangles(_tris, 0, true);
            }
        }

        private void PushRibbonEdgeScaled(Camera cam, bool draw3D, Vector3 p0, Vector3 p1, float width, Color32 col)
        {
            Vector3 vA, vB;
            if (draw3D)
            {
                // Fast pure-ScaledSpace billboard: 0 WorldToScreenPoint / ScreenToWorldPoint native calls!
                Vector3 toCam = p1 - _camPos;
                float depth = Vector3.Dot(toCam, _camFwd);
                if (depth <= 0.05f)
                {
                    vA = vB = p1;
                }
                else
                {
                    Vector3 side = Vector3.Cross(p1 - p0, toCam);
                    float sMag = side.magnitude;
                    float halfW = depth * _pixelScale * (width * 0.5f);
                    Vector3 off = sMag > 1e-6f ? (side * (halfW / sMag)) : (_camUp * halfW);
                    vA = p1 + off;
                    vB = p1 - off;
                }
            }
            else
            {
                Vector3 s0 = cam.WorldToScreenPoint(p0);
                Vector3 s1 = cam.WorldToScreenPoint(p1);
                Vector2 dir = new Vector2(s1.y - s0.y, s0.x - s1.x);
                float mag = dir.magnitude;
                Vector3 off = mag > 1e-4f
                    ? new Vector3(dir.x / mag * (width * 0.5f), dir.y / mag * (width * 0.5f), 0f)
                    : new Vector3(0f, width * 0.5f, 0f);

                float zPlane = Screen.height * 0.5f + 0.01f;
                s0.z = s0.z >= 0.15f ? zPlane : -zPlane;
                s1.z = s1.z >= 0.15f ? zPlane : -zPlane;

                vA = s1 + off;
                vB = s1 - off;
                if ((s0.z > 0f) != (s1.z > 0f))
                    vA = vB;
            }

            _verts.Add(vA);
            _verts.Add(vB);
            _uvs.Add(new Vector2(0.8f, 0f));
            _uvs.Add(new Vector2(0.8f, 1f));
            _colors.Add(col);
            _colors.Add(col);
        }

        private void AddSurfaceCrosshair(Camera cam, bool draw3D, CelestialBody body, Vector3d bodyRelPos, Color32 col)
        {
            Vector3d worldCenter = body.position + bodyRelPos;
            Vector3 scaledCenter = (Vector3)ScaledSpace.LocalToScaledSpace(worldCenter);
            float camDist = Vector3.Distance(_camPos, scaledCenter);
            double armWorld = Mathf.Clamp(camDist * 0.014f * ScaledSpace.ScaleFactor, (float)(body.Radius * 0.008), (float)(body.Radius * 0.075));

            Vector3d up = bodyRelPos.normalized;
            Vector3d t1 = Vector3d.Cross(up, Math.Abs(up.y) < 0.9 ? Vector3d.up : Vector3d.right).normalized * armWorld;
            Vector3d t2 = Vector3d.Cross(up, t1).normalized * armWorld;
            Vector3d lift = worldCenter + up * (armWorld * 0.08);

            AddRibbonSegment(cam, draw3D, lift - t1 - t2, lift + t1 + t2, 3.2f, col);
            AddRibbonSegment(cam, draw3D, lift - t1 + t2, lift + t1 - t2, 3.2f, col);
        }

        private void AddSurfaceDiamond(Camera cam, bool draw3D, CelestialBody body, Vector3d bodyRelPos, float sizeScale, Color32 col)
        {
            Vector3d worldCenter = body.position + bodyRelPos;
            Vector3 scaledCenter = (Vector3)ScaledSpace.LocalToScaledSpace(worldCenter);
            float camDist = Vector3.Distance(_camPos, scaledCenter);
            double armWorld = Mathf.Clamp(camDist * 0.011f * sizeScale * ScaledSpace.ScaleFactor, (float)(body.Radius * 0.006 * sizeScale), (float)(body.Radius * 0.055 * sizeScale));

            Vector3d up = bodyRelPos.normalized;
            Vector3d t1 = Vector3d.Cross(up, Math.Abs(up.y) < 0.9 ? Vector3d.up : Vector3d.right).normalized * armWorld;
            Vector3d t2 = Vector3d.Cross(up, t1).normalized * armWorld;
            Vector3d lift = worldCenter + up * (armWorld * 0.10);

            Vector3d n = lift + t1;
            Vector3d e = lift + t2;
            Vector3d s = lift - t1;
            Vector3d w = lift - t2;

            AddRibbonSegment(cam, draw3D, n, e, 2.4f, col);
            AddRibbonSegment(cam, draw3D, e, s, 2.4f, col);
            AddRibbonSegment(cam, draw3D, s, w, 2.4f, col);
            AddRibbonSegment(cam, draw3D, w, n, 2.4f, col);
        }

        private void AddTerminalHacMapOverlay(Camera cam, bool draw3D, CelestialBody body)
        {
            Vector3d rwyA = body.GetWorldSurfacePosition(_termOverlay.RwyStartLat, _termOverlay.RwyStartLon, _termOverlay.RwyStartAlt + 15.0);
            Vector3d rwyB = body.GetWorldSurfacePosition(_termOverlay.RwyEndLat, _termOverlay.RwyEndLon, _termOverlay.RwyEndAlt + 15.0);
            Vector3d activeThr = _termOverlay.ActiveEndB ? rwyB : rwyA;
            Vector3d farEnd = _termOverlay.ActiveEndB ? rwyA : rwyB;
            Vector3d fafPos = body.GetWorldSurfacePosition(_termOverlay.FafLat, _termOverlay.FafLon, _termOverlay.FafAlt);

            double skyGateAlt = body.atmosphere ? Math.Max(4200.0, Math.Min(10000.0, body.atmosphereDepth * 0.0715)) : 5000.0;
            double thrAlt = _termOverlay.ActiveEndB ? _termOverlay.RwyEndAlt : _termOverlay.RwyStartAlt;
            Vector3d skyGatePos = body.GetWorldSurfacePosition(_termOverlay.FafLat, _termOverlay.FafLon, thrAlt + skyGateAlt);

            // Bright emerald runway bar + cyan extended Imaginary Runway Line & +/-1 km Sky Gate bracket at 10 km AGL
            AddRibbonSegment(cam, draw3D, rwyA, rwyB, 3.8f, new Color32(34, 197, 94, 255));
            AddRibbonSegment(cam, draw3D, activeThr, fafPos, 2.4f, new Color32(56, 189, 248, 235));
            AddRibbonSegment(cam, draw3D, fafPos, skyGatePos, 1.8f, new Color32(56, 189, 248, 175));

            Vector3d rwyVec = farEnd - activeThr;
            if (rwyVec.sqrMagnitude > 100.0)
            {
                Vector3d rwyFwd = rwyVec.normalized;
                Vector3d gUp = (skyGatePos - body.position).normalized;
                Vector3d gRight = Vector3d.Cross(gUp, rwyFwd).normalized;
                Color32 gateCol = new Color32(56, 189, 248, 240);
                AddRibbonSegment(cam, draw3D, skyGatePos, skyGatePos - rwyFwd * 16000.0, 1.9f, new Color32(56, 189, 248, 155));
                AddRibbonSegment(cam, draw3D, skyGatePos - gRight * 1000.0, skyGatePos + gRight * 1000.0, 2.8f, gateCol);
            }

            // 32-segment amber Alignment Cone ring at FAF altitude
            Vector3d hacCtr = body.GetWorldSurfacePosition(_termOverlay.HacCenterLat, _termOverlay.HacCenterLon, _termOverlay.FafAlt);
            Vector3d up = (hacCtr - body.position).normalized;
            Vector3d bUp = body.transform.up;
            Vector3d n = bUp - up * Vector3d.Dot(bUp, up);
            if (n.sqrMagnitude < 1e-8) n = Vector3d.forward;
            n.Normalize();
            Vector3d e = Vector3d.Cross(up, n).normalized;

            const int segs = 32;
            double r = _termOverlay.HacRadiusMeters;
            Color32 hacCol = new Color32(245, 158, 11, 225);
            Vector3d prevPt = hacCtr + n * r;
            for (int i = 1; i <= segs; i++)
            {
                double ang = (2.0 * Math.PI * i) / segs;
                Vector3d curPt = hacCtr + (n * Math.Cos(ang) + e * Math.Sin(ang)) * r;
                AddRibbonSegment(cam, draw3D, prevPt, curPt, 2.0f, hacCol);
                prevPt = curPt;
            }

            // Sky Gate diamond marker at 10 km AGL on Imaginary Runway Line
            AddSurfaceDiamond(cam, draw3D, body, skyGatePos - body.position, 0.55f, new Color32(56, 189, 248, 240));
        }

        private void AddRibbonSegment(Camera cam, bool draw3D, Vector3d a, Vector3d b, float width, Color32 col)
        {
            Vector3 sa = (Vector3)ScaledSpace.LocalToScaledSpace(a);
            Vector3 sb = (Vector3)ScaledSpace.LocalToScaledSpace(b);
            int idx = _verts.Count;
            PushRibbonEdgeScaled(cam, draw3D, sa - (sb - sa), sa, width, col);
            PushRibbonEdgeScaled(cam, draw3D, sa, sb, width, col);
            _tris.Add(idx); _tris.Add(idx + 1); _tris.Add(idx + 3);
            _tris.Add(idx); _tris.Add(idx + 3); _tris.Add(idx + 2);
        }

        private static Color32 SampleColor32(in TrajectorySample s)
        {
            if (!s.IsAtmospheric)
                return new Color32(56, 189, 248, 220); // VectorHUD Cyan (#38BDF8)
            float t = Mathf.Clamp01(s.GLoad / 6f);
            byte r = (byte)Mathf.RoundToInt(Mathf.Lerp(245f, 239f, t));
            byte g = (byte)Mathf.RoundToInt(Mathf.Lerp(158f, 68f, t));
            byte b = (byte)Mathf.RoundToInt(Mathf.Lerp(11f, 68f, t));
            return new Color32(r, g, b, 245);
        }
    }
}
