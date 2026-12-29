// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-offset/src/offset/offset_executive/spline_seams.rs and
// the closed offset in p2.rs for an axial blind bore in a cubic extrusion.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellPeriodicBore(double wall, double reach, CancellationToken cancellationToken)
    {
        if (_faces.Length != 6 || _loops.Length != 6 || _edges.Length is not (11 or 12) ||
            _vertices.Length != _edges.Length - 4 || !(Tolerance > 0 && reach >= Tolerance) ||
            _faces.Any(f => f.Loops.Length != 1 || f.MassAttribute is not null || f.ProceduralBlend is not null ||
                f.DraftedSurface is not null || f.ProceduralSweep is not null || f.ScrewSweepDefinition is not null ||
                f.NativeScrewProvenance is not null || f.Tolerance > reach) ||
            _edges.Any(e => e.MassAttribute is not null || e.StartVertex is null || e.EndVertex is null) ||
            _vertices.Any(v => v.MassAttribute is not null) || GetMaterialCensus() != (1, 0))
            return null;

        var planes = _faces.Where(f => f.Plane is not null).OrderBy(f => f.Plane!.Origin.Z).ToArray();
        var bores = _faces.Where(f => f.SurfaceLabel is CylinderFaceLabel).ToArray();
        var skins = _faces.Where(f => f.Plane is null && f.SurfaceLabel is null).ToArray();
        if (planes.Length != 3 || bores.Length != 2 || skins.Length != 1 ||
            planes.Any(f => Math.Abs(f.Plane!.AxisU.Z) > 1e-13 || Math.Abs(f.Plane.AxisV.Z) > 1e-13) ||
            skins[0].NurbsForm is not { DegreeU: 3, DegreeV: 1, ControlPointCountV: 2,
                ControlPointCountU: >= 7 and <= 97 } skin || !skin.Weights.IsEmpty && skin.Weights.ToArray().Any(w => w != 1))
            return null;

        var bottom = planes[0].Plane!.Origin.Z;
        var floor = planes[1].Plane!.Origin.Z;
        var top = planes[2].Plane!.Origin.Z;
        var cylinder = (CylinderFaceLabel)bores[0].SurfaceLabel!;
        var center = cylinder.Frame.Origin with { Z = bottom + wall };
        var radius = cylinder.Radius;
        var fit = Tolerance / 32;
        if (!(floor - bottom > 2 * wall + 8 * reach && top - floor > 8 * reach && radius > 8 * reach) ||
            bores.Any(f => f.SurfaceLabel is not CylinderFaceLabel c || c.Frame.CheckAxes() != FrameAxisIssues.None ||
                Math.Abs(c.Frame.ZAxis.Z) < 1 - 1e-14 || double.Hypot(c.Frame.ZAxis.X, c.Frame.ZAxis.Y) > 1e-13 ||
                double.Hypot(c.Frame.Origin.X - center.X, c.Frame.Origin.Y - center.Y) > fit ||
                Math.Abs(c.Radius - radius) > fit || !f.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(c.Frame, c.Radius))))
            return null;

        // Check the entire U control polygon at both stations. A closed ruling
        // alone does not identify an extrusion, nor do cylinder labels prove a cut.
        var poles = skin.ControlPoints;
        for (var i = 0; i < poles.Length; i += 2)
        {
            var p = poles[i];
            var q = poles[i + 1];
            if (p.X != q.X || p.Y != q.Y || Math.Abs(p.Z - bottom) > fit || Math.Abs(q.Z - top) > fit ||
                Math.Max(p.MaximumMagnitude, q.MaximumMagnitude) * CertifiedGeometry.Gamma(4096) >= fit / 8)
                return null;
        }
        var section = skin.CreateIsoCurveAtV(skin.ActiveSurfaceBounds.V.Min);
        if (!section.IsClamped || section.ControlPoints[0] != section.ControlPoints[^1] ||
            !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !HasValidShellOrientation(allowCurvedProof: true, cancellationToken))
            return null;

        // An identical adjacency graph can describe an external boss. A blind
        // cut has an upward floor and inward radial normals on both pieces.
        for (var i = 0; i < planes.Length; i++)
        {
            var f = planes[i];
            if (!TryGetFaceNormalAtUv(ReadOutwardFaceUse(new(Array.IndexOf(_faces, f))),
                    f.Surface.ActiveSurfaceBounds.Midpoint, out var normal) ||
                (i == 0 ? -1 : 1) * normal.Direction.Z <= normal.ErrorBound)
                return null;
        }
        foreach (var f in bores)
        {
            var uv = f.Surface.ActiveSurfaceBounds.Midpoint;
            var point = f.Surface.Evaluate(uv.X, uv.Y);
            var radial = new Vector3d(point.X - center.X, point.Y - center.Y, 0);
            if (!TryGetFaceNormalAtUv(ReadOutwardFaceUse(new(Array.IndexOf(_faces, f))), uv, out var normal) ||
                normal.Direction.Dot(radial) >= -normal.ErrorBound * radial.Length)
                return null;
        }

        BrepEdgeUse[] LoopOf(BrepFace face) => GetLoop(face.Loops[0]).Edges.ToArray();
        var side = LoopOf(skins[0]);
        var baseLoop = LoopOf(planes[0]);
        var lip = LoopOf(planes[1]);
        var cap = LoopOf(planes[2]);
        var shared = bores.Select(LoopOf).ToArray();
        int Common(BrepEdgeUse[] a, BrepEdgeUse[] b) => a.Select(u => u.Edge).Intersect(b.Select(u => u.Edge)).Count();
        if (side.Length != _edges.Length - 4 || side.Select(u => u.Edge).Distinct().Count() != side.Length - 1 ||
            baseLoop.Length != 1 || Common(side, baseLoop) != 1 || lip.Length != 3 || cap.Length != side.Length - 4 ||
            Common(side, lip) != 1 || Common(side, cap) != cap.Length - 2 || Common(shared[0], shared[1]) != 1 ||
            shared.Any(a => a.Length != 4 || Common(a, side) != 1 || Common(a, lip) != 1 || Common(a, cap) != 1))
            return null;
        foreach (var a in shared)
        {
            var ruling = GetEdge(a.Single(u => side.Any(v => u.Edge == v.Edge)).Edge);
            var p = GetVertex(ruling.StartVertex!.Value).Point;
            var q = GetVertex(ruling.EndVertex!.Value).Point;
            if (Math.Abs(Math.Min(p.Z, q.Z) - floor) > reach || Math.Abs(Math.Max(p.Z, q.Z) - top) > reach ||
                double.Hypot(p.X - q.X, p.Y - q.Y) > reach || Math.Abs(double.Hypot(p.X - center.X, p.Y - center.Y) - radius) > reach)
                return null;
        }

        if (InsetBoreSection(section, center, radius, wall, fit, cancellationToken) is not { } inset ||
            CutBoreSection(inset, center, radius + wall, fit, cancellationToken) is not { } cut)
            return null;
        var cavity = BrepPrimitives.CreatePeriodicBoreCavity(cut.Retained, cut.Opening, center, radius + wall,
            floor - wall, top - wall, reach, cancellationToken);

        var exterior = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToArray();
        return InstallFootprintCavities(exterior, [(cavity, null)], reach, cancellationToken, lineage: null);
    }

    // Each accepted cubic has a bounded normal displacement and transverse
    // residual over the whole span. The two dot products are Bernstein
    // polynomials. No sampling grid can certify a narrow return of the offset.
    private static BSplineCurve? InsetBoreSection(BSplineCurve section, Point3d bore, double radius, double wall,
        double fit, CancellationToken cancellationToken)
    {
        var spans = section.Knots.ToArray().Distinct().ToArray();
        var controls = new List<Point3d>();
        var breaks = new List<double> { section.DomainStart };
        var origin = new Point3d(section.ControlPoints.ToArray().Average(p => p.X),
            section.ControlPoints.ToArray().Average(p => p.Y), bore.Z);
        var sweep = 0d;
        var clear = 0d;
        var run = 0d;
        var seam = double.NaN;
        var axis = new Vector3d(0, 0, 1);
        for (var i = 1; i < spans.Length; i++)
        {
            var segment = section.Extract(new(spans[i - 1], spans[i]));
            var poles = segment.ControlPoints.ToArray();
            if (poles.Length != 4 || !Adapt(poles, spans[i - 1], spans[i], 0))
                return null;

            // Find the widest run of complete source cells whose projected
            // hull clears both the enlarged circle and the inward wall.
            var dx = Math.Max(0, Math.Max(poles.Min(p => p.X) - bore.X, bore.X - poles.Max(p => p.X)));
            var dy = Math.Max(0, Math.Max(poles.Min(p => p.Y) - bore.Y, bore.Y - poles.Max(p => p.Y)));
            run = double.Hypot(dx, dy) > radius + 2 * wall + 32 * fit ? run + spans[i] - spans[i - 1] : 0;
            if (run > clear)
            {
                clear = run;
                seam = spans[i] - clear / 2;
            }
        }
        if (!(Math.Abs(sweep - Math.Tau) < 1e-8 && clear > 0 && controls[0] == controls[^1]))
            return null;
        var knots = new List<double> { breaks[0] };
        foreach (var t in breaks)
            knots.AddRange([t, t, t]);
        knots.Add(breaks[^1]);
        var profile = new BSplineCurve(3, [.. controls], [.. knots]);
        if (double.Hypot(controls[0].X - bore.X, controls[0].Y - bore.Y) > radius + wall + 32 * fit)
            return profile;
        var (left, right) = profile.Split(seam);
        return BSplineCurve.Join([new(right), new(left)]);

        bool Adapt(Point3d[] p, double lo, double hi, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (depth > 12 || breaks.Count > 512)
                return false;

            var first = p[1].OffsetFrom(p[0]);
            var last = p[3].OffsetFrom(p[2]);
            if (!axis.Cross(first).TryNormalizeDirection(out var n0) || !axis.Cross(last).TryNormalizeDirection(out var n1) ||
                !section.TryEvaluatePlanarOffsetDerivatives(lo, wall, axis, out var d0, out _) ||
                !section.TryEvaluatePlanarOffsetDerivatives(hi, wall, axis, out var d1, out _, SplineKnotSide.Left) ||
                d0.Dot(first) <= 0 || d1.Dot(last) <= 0)
                return false;
            var a = p[0].Along(n0, wall) with { Z = bore.Z };
            var b = p[3].Along(n1, wall) with { Z = bore.Z };
            if (controls.Count > 0)
                a = controls[^1];
            if (hi == section.DomainEnd && controls.Count > 0)
                b = controls[0];
            Point3d[] q = [a, a.Along(d0, (hi - lo) / 3), b.Along(d1, (lo - hi) / 3), b];
            if (IsBoreParallel(p, q, origin, wall, fit))
            {
                var from = a.OffsetFrom(origin);
                var to = b.OffsetFrom(origin);
                sweep += Math.Atan2(from.Cross(to).Z, from.Dot(to));
                if (controls.Count == 0)
                    controls.Add(a);
                controls.AddRange(q.AsSpan(1));
                breaks.Add(hi);
                return true;
            }
            var ab = p[0].Midpoint(p[1]);
            var bc = p[1].Midpoint(p[2]);
            var cd = p[2].Midpoint(p[3]);
            var abc = ab.Midpoint(bc);
            var bcd = bc.Midpoint(cd);
            var mid = abc.Midpoint(bcd);
            var u = double.Lerp(lo, hi, .5);
            return Adapt([p[0], ab, abc, mid], lo, u, depth + 1) && Adapt([mid, bcd, cd, p[3]], u, hi, depth + 1);
        }
    }

    private static bool IsBoreParallel(Point3d[] p, Point3d[] q, Point3d origin, double wall, double fit)
    {
        // Positive angular speed for the whole homotopy between the sections
        // rules out folds. The offset lies to the left of the source tangent.
        var speed = double.PositiveInfinity;
        for (var i = 0; i < 3; i++)
        {
            var u = p[i + 1].OffsetFrom(p[i]);
            var v = q[i + 1].OffsetFrom(q[i]);
            speed = Math.Min(speed, u.Dot(p[1].OffsetFrom(p[0])) / p[1].OffsetFrom(p[0]).Length);
            for (var j = 0; j < 4; j++)
            {
                var a = p[j].OffsetFrom(origin);
                var b = q[j].OffsetFrom(origin);
                var d = q[j].OffsetFrom(p[j]);
                if (!(a.Cross(u).Z > 0 && b.Cross(v).Z > 0 && a.Cross(v).Z > 0 && b.Cross(u).Z > 0 &&
                      u.Cross(d).Z > 0 && v.Cross(d).Z > 0))
                    return false;
            }
        }
        if (!(speed > 0))
            return false;
        var dx = new RoundedInterval[4];
        var dy = new RoundedInterval[4];
        var ux = new RoundedInterval[3];
        var uy = new RoundedInterval[3];
        for (var i = 0; i < 4; i++)
        {
            dx[i] = (RoundedInterval)q[i].X - p[i].X;
            dy[i] = (RoundedInterval)q[i].Y - p[i].Y;
            if (i == 3)
                continue;
            ux[i] = (RoundedInterval)p[i + 1].X - p[i].X;
            uy[i] = (RoundedInterval)p[i + 1].Y - p[i].Y;
        }
        var xx = RoundedBernstein.Product(dx, dx);
        var yy = RoundedBernstein.Product(dy, dy);
        var tx = RoundedBernstein.Product(dx, ux);
        var ty = RoundedBernstein.Product(dy, uy);
        for (var i = 0; i < xx.Length; i++)
            if ((xx[i] + yy[i] - ((RoundedInterval)wall).Square()).Magnitude > wall * fit / 2)
                return false;
        for (var i = 0; i < tx.Length; i++)
            if ((tx[i] + ty[i]).Magnitude > speed * fit / 2)
                return false;
        return true;
    }

    private static (BSplineCurve Retained, BSplineCurve Opening)? CutBoreSection(BSplineCurve profile,
        Point3d center, double radius, double fit, CancellationToken cancellationToken)
    {
        // With the seam clear, the first crossing enters the circle and
        // the second one leaves it. Count variations of the degree-six
        // squared distance before refining either parameter.
        var roots = new List<double>();
        var poles = profile.ControlPoints.ToArray();
        var knots = profile.Knots.ToArray();
        for (var i = 0; i < poles.Length - 1; i += 3)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var span = poles.AsSpan(i, 4).ToArray();
            var x = Array.ConvertAll(span, p => (RoundedInterval)p.X - center.X);
            var y = Array.ConvertAll(span, p => (RoundedInterval)p.Y - center.Y);
            var xx = RoundedBernstein.Product(x, x);
            var yy = RoundedBernstein.Product(y, y);
            var sign = 0;
            var variations = 0;
            for (var j = 0; j < xx.Length; j++)
            {
                var value = xx[j] + yy[j] - ((RoundedInterval)radius).Square();
                var current = value.Low > 0 ? 1 : value.High < 0 ? -1 : 0;
                if (current == 0)
                    return null;
                if (sign != 0 && sign != current)
                    variations++;
                sign = current;
            }
            if (variations == 0)
                continue;
            if (variations > 1 || roots.Count == 2 || sign != (roots.Count == 0 ? -1 : 1))
                return null;
            var lo = knots[i + 3];
            var hi = knots[i + 4];
            for (var j = 0; j < 64; j++)
            {
                var mid = double.Lerp(lo, hi, .5);
                if (mid == lo || mid == hi)
                    break;
                if ((profile.Evaluate(mid).OffsetFrom(center).Length > radius) == (sign > 0))
                    hi = mid;
                else
                    lo = mid;
            }
            var root = double.Lerp(lo, hi, .5);
            var (point, tangent) = profile.EvaluateWithDerivative(root);
            var radial = point.OffsetFrom(center);
            if (Math.Abs(radial.Length - radius) > fit || Math.Abs(tangent.Dot(radial)) < .01 * radius * tangent.Length)
                return null;
            roots.Add(root);
        }
        if (roots.Count != 2)
            return null;
        var opening = profile.Extract(new(roots[0], roots[1]));
        var retained = BSplineCurve.Join([new(profile.Extract(new(roots[1], profile.DomainEnd))),
            new(profile.Extract(new(profile.DomainStart, roots[0])))]);
        return retained is null ? null : (retained, opening);
    }
}
