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
                return;
            }

            Camera cam = PlanetariumCamera.Camera;
            CelestialBody body = _vessel.mainBody;
            if (cam == null || body == null || _buf.BodyIndex != body.flightGlobalsIndex)
            {
                if (_renderer.enabled) _renderer.enabled = false;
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
            Vector3d prevWorld = Vector3d.zero;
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
                Vector3d worldPt = bodyPos + rel;
                Color32 col = SampleColor32(in s);

                if (!hasPrev)
                {
                    // Peek next valid point to derive initial tangent cleanly
                    Vector3d nextWorld = worldPt;
                    if (i + 1 < count)
                    {
                        TrajectorySample sn = _buf.Points[i + 1];
                        Vector3d relN = bodyFixed ? QuatD.Rotate(rotDelta, sn.BodyFixedRelPos) : sn.InertialRelPos;
                        nextWorld = bodyPos + relN;
                    }
                    Vector3d syntheticPrev = worldPt - (nextWorld - worldPt);
                    runStartVert = _verts.Count;
                    PushRibbonEdge(cam, draw3D, syntheticPrev, worldPt, RibbonWidth, col);
                    prevWorld = worldPt;
                    hasPrev = true;
                    continue;
                }

                int vIdx = _verts.Count;
                PushRibbonEdge(cam, draw3D, prevWorld, worldPt, RibbonWidth, col);

                if (vIdx - runStartVert >= 2)
                {
                    int p0 = vIdx - 2;
                    int p1 = vIdx - 1;
                    _tris.Add(p0); _tris.Add(p1); _tris.Add(vIdx + 1);
                    _tris.Add(p0); _tris.Add(vIdx + 1); _tris.Add(vIdx);
                }
                prevWorld = worldPt;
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

        private void PushRibbonEdge(Camera cam, bool draw3D, Vector3d prevPos, Vector3d curPos, float width, Color32 col)
        {
            Vector3 s0 = cam.WorldToScreenPoint((Vector3)ScaledSpace.LocalToScaledSpace(prevPos));
            Vector3 s1 = cam.WorldToScreenPoint((Vector3)ScaledSpace.LocalToScaledSpace(curPos));

            Vector2 dir = new Vector2(s1.y - s0.y, s0.x - s1.x);
            float mag = dir.magnitude;
            Vector3 off = mag > 1e-4f
                ? new Vector3(dir.x / mag * (width * 0.5f), dir.y / mag * (width * 0.5f), 0f)
                : new Vector3(0f, width * 0.5f, 0f);

            if (!draw3D)
            {
                float zPlane = Screen.height * 0.5f + 0.01f;
                s0.z = s0.z >= 0.15f ? zPlane : -zPlane;
                s1.z = s1.z >= 0.15f ? zPlane : -zPlane;
            }

            Vector3 vA = s1 + off;
            Vector3 vB = s1 - off;
            if (draw3D)
            {
                if (s0.z <= 0.15f || s1.z <= 0.15f)
                {
                    vA = vB = cam.transform.position;
                }
                else
                {
                    vA = cam.ScreenToWorldPoint(vA);
                    vB = cam.ScreenToWorldPoint(vB);
                }
            }
            else if ((s0.z > 0f) != (s1.z > 0f))
            {
                vA = vB; // collapse near-plane crossing cleanly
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
            float camDist = Vector3.Distance(cam.transform.position, scaledCenter);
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
            int idx = _verts.Count;
            PushRibbonEdge(cam, draw3D, a - (b - a), a, width, col);
            PushRibbonEdge(cam, draw3D, a, b, width, col);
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
