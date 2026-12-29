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
        private TargetProfileState _target;
        private TrajectoriesSettings _cfg;
        private Vessel _vessel;

        // Dirty-check state -> 0.00 ms/frame when camera & trajectory are steady!
        private int _lastSeq = -1;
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

        public void Bind(TrajectoryBuffer buf, TargetProfileState target, TrajectoriesSettings cfg, Vessel vessel)
        {
            _buf = buf;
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

            bool show = MapView.MapIsEnabled && _cfg != null && _cfg.DisplayTrajectories &&
                        _vessel != null && _buf != null && _buf.PointCount >= 2;
            if (!show)
            {
                if (_renderer.enabled) _renderer.enabled = false;
                _lastSeq = -1;
                return;
            }

            Camera cam = PlanetariumCamera.Camera;
            CelestialBody body = _vessel.mainBody;
            if (cam == null || body == null || _buf.BodyIndex != body.flightGlobalsIndex)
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

            bool dirty = !_renderer.enabled
                || _buf.SolveSeq != _lastSeq
                || _buf.PointCount != _lastPointCount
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
                || (_cfg.BodyFixedMode && now - _lastRebuildTime >= 0.06f);

            if (!dirty) return;

            _lastSeq = _buf.SolveSeq;
            _lastPointCount = _buf.PointCount;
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
            bool showVac = bodyFixed || _cfg.DisplayComplete;

            // Keep body-fixed curve synchronized with continuous planet rotation between background solves
            double dtSinceCap = now - _buf.CaptureUT;
            double omegaMag = body.angularVelocity.magnitude;
            QuatD rotDelta = omegaMag > 1e-12
                ? QuatD.AngleAxis(dtSinceCap * omegaMag, body.angularVelocity / omegaMag)
                : new QuatD(0, 0, 0, 1);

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

                Vector3d rel = bodyFixed ? QuatD.Rotate(rotDelta, s.BodyFixedRelPos) : s.InertialRelPos;
                Vector3 curScaled = (Vector3)ScaledSpace.LocalToScaledSpace(bodyPos + rel);
                Color32 col = SampleColor32(in s);

                if (!hasPrev)
                {
                    Vector3 nextScaled = curScaled;
                    if (i + 1 < count)
                    {
                        TrajectorySample sn = _buf.Points[i + 1];
                        Vector3d relN = bodyFixed ? QuatD.Rotate(rotDelta, sn.BodyFixedRelPos) : sn.InertialRelPos;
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

            // Target crosshair (crisp emerald green X pinned to exact planet surface)
            if (_target != null && _target.HasTarget && _target.Body == body && _target.WorldRelPos.HasValue)
            {
                AddSurfaceCrosshair(cam, draw3D, body, _target.WorldRelPos.Value, new Color32(34, 197, 94, 255));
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
