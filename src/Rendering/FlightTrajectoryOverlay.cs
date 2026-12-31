using System;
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
        private TerminalOverlayData _termOverlay;
        private TargetProfileState _target;
        private TrajectoriesSettings _cfg;
        private Vessel _vessel;

        public void Bind(TrajectoryBuffer buf, TargetProfileState target, TrajectoriesSettings cfg, Vessel vessel,
            in TerminalOverlayData termOverlay = default)
        {
            _buf = buf;
            _termOverlay = termOverlay;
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
            if (_cfg == null || MapView.MapIsEnabled || _vessel == null) return;
            CelestialBody body = _vessel.mainBody;
            if (body == null) return;

            bool drawTraj = _cfg.DisplayTrajectories && _cfg.DisplayInFlight && _buf != null &&
                            _buf.PointCount >= 2 && _buf.BodyIndex == body.flightGlobalsIndex;
            bool drawTerm = _termOverlay.Active && _termOverlay.BodyIndex == body.flightGlobalsIndex &&
                            _termOverlay.HacRadiusMeters > 100.0 && (_cfg.DisplayInFlight || _cfg.DisplayTrajectories);
            if (!drawTraj && !drawTerm) return;

            EnsureMaterial();
            if (_glMat == null) return;

            double now = Planetarium.GetUniversalTime();
            Vector3d bodyPos = body.position;
            bool bodyFixed = _cfg.BodyFixedMode;

            GL.PushMatrix();
            _glMat.SetPass(0);
            GL.Begin(GL.LINES);

            if (drawTraj)
            {
                // Body rotation correction since buffer capture so body-fixed curve stays pinned to terrain!
                double dtSinceCap = now - _buf.CaptureUT;
                double omegaMag = body.angularVelocity.magnitude;
                QuatD rotDelta = omegaMag > 1e-12
                    ? QuatD.AngleAxis(dtSinceCap * omegaMag, body.angularVelocity / omegaMag)
                    : new QuatD(0, 0, 0, 1);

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
            }

            if (drawTerm)
            {
                DrawTerminalHacFlightOverlay(body);
            }

            GL.End();
            GL.PopMatrix();
        }

        private void DrawTerminalHacFlightOverlay(CelestialBody body)
        {
            Vector3d rwyA = body.GetWorldSurfacePosition(_termOverlay.RwyStartLat, _termOverlay.RwyStartLon, _termOverlay.RwyStartAlt + 3.0);
            Vector3d rwyB = body.GetWorldSurfacePosition(_termOverlay.RwyEndLat, _termOverlay.RwyEndLon, _termOverlay.RwyEndAlt + 3.0);
            Vector3d activeThr = _termOverlay.ActiveEndB ? rwyB : rwyA;
            Vector3d farEnd = _termOverlay.ActiveEndB ? rwyA : rwyB;

            // Skip drawing in Flight camera if > 65 km away (keeps view crisp in orbit)
            if ((_vessel.GetWorldPos3D() - activeThr).sqrMagnitude > 65000.0 * 65000.0) return;

            Vector3d up = (activeThr - body.position).normalized;
            Vector3d rwyVec = farEnd - activeThr;
            double rwyLen = rwyVec.magnitude;
            if (rwyLen < 50.0) return;
            Vector3d rwyFwd = rwyVec / rwyLen;
            Vector3d rwyRight = Vector3d.Cross(up, rwyFwd).normalized;

            // 1. 3D Runway Outline Box (emerald green, 60 m wide) + Aiming Point crossbar (+120 m)
            Vector3d halfW = rwyRight * 30.0;
            Vector3d aimPt = activeThr + rwyFwd * Math.Min(120.0, rwyLen * 0.25);
            Color rwyCol = new Color(0.133f, 0.773f, 0.369f, 0.95f);
            GL.Color(rwyCol);
            EmitLine(activeThr - halfW, farEnd - halfW);
            EmitLine(activeThr + halfW, farEnd + halfW);
            EmitLine(activeThr - halfW, activeThr + halfW);
            EmitLine(farEnd - halfW, farEnd + halfW);
            EmitLine(aimPt - halfW * 1.4, aimPt + halfW * 1.4);

            // 2. 3D ILS Glideslope Centerline + Distance Gate Chevrons from Aim Point to FAF (cyan)
            Vector3d fafPos = body.GetWorldSurfacePosition(_termOverlay.FafLat, _termOverlay.FafLon, _termOverlay.FafAlt);
            Color gsCol = new Color(0.220f, 0.741f, 0.973f, 0.92f);
            GL.Color(gsCol);
            EmitLine(aimPt, fafPos);

            Vector3d gsVec = fafPos - aimPt;
            double gsLen = gsVec.magnitude;
            int gates = Math.Max(2, Math.Min(7, (int)(gsLen / 1500.0)));
            for (int g = 1; g <= gates; g++)
            {
                double t = (double)g / gates;
                Vector3d gp = aimPt + gsVec * t;
                double halfSpan = 35.0 + t * 140.0;
                double vTick = 12.0 + t * 45.0;
                Vector3d rOff = rwyRight * halfSpan;
                Vector3d uOff = up * vTick;
                EmitLine(gp - rOff, gp + rOff);
                EmitLine(gp - rOff, gp - rOff + uOff);
                EmitLine(gp + rOff, gp + rOff + uOff);
            }

            // 3. 3D HAC Cylinder Ring at FAF altitude (amber, 36 segments) + WP1 entry vertical guide
            Vector3d hacCtr = body.GetWorldSurfacePosition(_termOverlay.HacCenterLat, _termOverlay.HacCenterLon, _termOverlay.FafAlt);
            Vector3d hUp = (hacCtr - body.position).normalized;
            Vector3d bUp = body.transform.up;
            Vector3d hN = bUp - hUp * Vector3d.Dot(bUp, hUp);
            if (hN.sqrMagnitude < 1e-8) hN = Vector3d.forward;
            hN.Normalize();
            Vector3d hE = Vector3d.Cross(hUp, hN).normalized;

            const int segs = 36;
            double r = _termOverlay.HacRadiusMeters;
            GL.Color(new Color(0.961f, 0.620f, 0.043f, 0.85f));
            Vector3d prevPt = hacCtr + hN * r;
            for (int i = 1; i <= segs; i++)
            {
                double ang = (2.0 * Math.PI * i) / segs;
                Vector3d curPt = hacCtr + (hN * Math.Cos(ang) + hE * Math.Sin(ang)) * r;
                EmitLine(prevPt, curPt);
                prevPt = curPt;
            }

            Vector3d wp1Pos = body.GetWorldSurfacePosition(_termOverlay.Wp1Lat, _termOverlay.Wp1Lon, _termOverlay.Wp1Alt);
            GL.Color(gsCol);
            EmitLine(wp1Pos - hUp * 250.0, wp1Pos + hUp * 250.0);
        }

        private static void EmitLine(Vector3d a, Vector3d b)
        {
            GL.Vertex((Vector3)a);
            GL.Vertex((Vector3)b);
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
