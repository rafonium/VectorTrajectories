using UnityEngine;
using VectorTrajectories.Core;

namespace VectorTrajectories.Rendering
{
    /// <summary>
    /// Zero-GC live 3D Flight View trajectory line and terrain-normal Impact / Target crosshairs
    /// rendered via Unity GL in OnPostRender on FlightCamera.fetch.mainCamera.
    /// Compatible with zzz_Deferred, Scatterer, RSSVE, and TUFX (no GrabPass or custom RenderTextures).
    /// </summary>
    public sealed class FlightTrajectoryOverlay : MonoBehaviour
    {
        private static Material _glMat;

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

        private static void EnsureMaterial()
        {
            if (_glMat != null) return;
            Shader sh = Shader.Find("Hidden/Internal-Colored");
            if (sh == null) sh = Shader.Find("Sprites/Default");
            if (sh == null) return;
            _glMat = new Material(sh) { hideFlags = HideFlags.HideAndDontSave };
            _glMat.SetInt("_SrcBlend", (int)UnityEngine.Rendering.BlendMode.SrcAlpha);
            _glMat.SetInt("_DstBlend", (int)UnityEngine.Rendering.BlendMode.OneMinusSrcAlpha);
            _glMat.SetInt("_Cull", (int)UnityEngine.Rendering.CullMode.Off);
            _glMat.SetInt("_ZWrite", 0);
            _glMat.SetInt("_ZTest", (int)UnityEngine.Rendering.CompareFunction.LessEqual);
        }

        private void OnPostRender()
        {
            if (_cfg == null || !_cfg.DisplayTrajectories || !_cfg.DisplayInFlight) return;
            if (MapView.MapIsEnabled || _vessel == null || _buf == null || _buf.PointCount < 2) return;

            CelestialBody body = _vessel.mainBody;
            if (body == null || _buf.BodyIndex != body.flightGlobalsIndex) return;

            EnsureMaterial();
            if (_glMat == null) return;

            double now = Planetarium.GetUniversalTime();
            Vector3d bodyPos = body.position;
            bool bodyFixed = _cfg.BodyFixedMode;

            // Body rotation correction since buffer capture so body-fixed curve stays pinned to terrain!
            double dtSinceCap = now - _buf.CaptureUT;
            double omegaMag = body.angularVelocity.magnitude;
            QuatD rotDelta = omegaMag > 1e-12
                ? QuatD.AngleAxis(dtSinceCap * omegaMag, body.angularVelocity / omegaMag)
                : new QuatD(0, 0, 0, 1);

            GL.PushMatrix();
            _glMat.SetPass(0);
            GL.Begin(GL.LINES);

            bool hasPrev = false;
            Vector3 prev = _vessel.CoM;
            int count = _buf.PointCount;

            for (int i = 0; i < count; i++)
            {
                TrajectorySample s = _buf.Points[i];
                if (s.UT < now) continue;

                Vector3d rel = bodyFixed ? QuatD.Rotate(rotDelta, s.BodyFixedRelPos) : s.InertialRelPos;
                Vector3 cur = (Vector3)(bodyPos + rel);

                Color col = SampleColor(s);
                if (!hasPrev)
                {
                    GL.Color(col);
                    GL.Vertex(prev);
                    GL.Vertex(cur);
                    hasPrev = true;
                }
                else
                {
                    GL.Color(col);
                    GL.Vertex(prev);
                    GL.Vertex(cur);
                }
                prev = cur;
            }

            // Impact surface crosshair (red/amber)
            if (_buf.HasImpact)
            {
                Vector3d impRel = body.transform.TransformDirection(_buf.ImpactBodyLocalPos);
                DrawCrosshair(bodyPos + impRel, impRel.normalized, new Color(0.937f, 0.267f, 0.267f, 0.95f));
            }

            // Target surface crosshair (emerald green)
            if (_target != null && _target.HasTarget && _target.Body == body && _target.WorldRelPos.HasValue)
            {
                Vector3d tgtRel = _target.WorldRelPos.Value;
                DrawCrosshair(bodyPos + tgtRel, tgtRel.normalized, new Color(0.133f, 0.773f, 0.369f, 0.95f));
            }

            GL.End();
            GL.PopMatrix();
        }

        private void DrawCrosshair(Vector3d worldPos, Vector3d up, Color col)
        {
            Camera cam = FlightCamera.fetch != null ? FlightCamera.fetch.mainCamera : null;
            if (cam == null) return;

            Vector3 p = (Vector3)worldPos;
            float dist = Vector3.Distance(cam.transform.position, p);
            float arm = Mathf.Clamp(dist * 0.035f, 3f, 5000f);

            Vector3 u = (Vector3)up;
            Vector3 t1 = Vector3.Cross(u, Mathf.Abs(u.y) < 0.9f ? Vector3.up : Vector3.right).normalized * arm;
            Vector3 t2 = Vector3.Cross(u, t1).normalized * arm;
            Vector3 lift = p + u * (arm * 0.06f);

            GL.Color(col);
            GL.Vertex(lift - t1 - t2); GL.Vertex(lift + t1 + t2);
            GL.Vertex(lift - t1 + t2); GL.Vertex(lift + t1 - t2);
        }

        private static Color SampleColor(in TrajectorySample s)
        {
            if (!s.IsAtmospheric)
                return new Color(0.220f, 0.741f, 0.973f, 0.85f); // VectorHUD Cyan (#38BDF8)
            float t = Mathf.Clamp01(s.GLoad / 6f);
            return Color.Lerp(
                new Color(0.961f, 0.620f, 0.043f, 0.92f),  // Amber (#F59E0B)
                new Color(0.937f, 0.267f, 0.267f, 0.98f),  // Danger Red (#EF4444)
                t);
        }
    }
}
