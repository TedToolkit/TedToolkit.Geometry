// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Assembles the retained revolved boundary and its meridian offset for SolidCore #4567.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record InsetRevolvedChart(RevolvedShellMeridian Meridian, BSplineSurface Form);

    private Brep? TryShellOpenRevolvedMeridians(BrepFaceId opening, double wall, double tolerance, CancellationToken cancellationToken)
    {
        if (!TryPrepareRevolvedShellMeridians(opening, wall, tolerance, cancellationToken, out var plan))
            return null;
        try
        {
            var cap = GetFace(opening);
            if (cap is not { Plane: { } plane, Loops: [var capLoop], MassAttribute: null } ||
                GetEdge(plan.Mouth).CurveLabel is not Circle3d circle ||
                _shells is not [var first, var second] || first.Faces.Length != _faces.Length ||
                second.Faces.Length != _faces.Length || !first.WireEdges.IsEmpty || !second.WireEdges.IsEmpty)
                return null;
            var height = circle.Frame.Origin.OffsetFrom(plan.Frame.Origin).Dot(plan.Frame.ZAxis);
            var local = Array.ConvertAll(plan.Meridians, meridian => meridian.Inset);
            if (!TryHoldInsetEnd(local[0], radial: true, 0, true, tolerance / 8, out var beginning) ||
                !TryHoldInsetEnd(local[^1], radial: false, height, false, tolerance / 8, out var ending))
                return null;
            local[0] = beginning;
            local[^1] = ending;
            for (var profile = 0; profile < local.Length; profile++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var controls = local[profile].ControlPoints;
                for (var i = 0; i < controls.Length; i++)
                    if (!(profile == 0 && i == 0 ? controls[i].X == 0 : controls[i].X > 0) ||
                        (i > 0 && !(controls[i].Y > controls[i - 1].Y)))
                        return null;
            }

            // A shared axis and ordered axial clocks reduce clearance to radial separation at each height.
            if (!ProvesRevolvedInsetClearance(plan.Meridians, local, tolerance, cancellationToken))
                return null;
            var charts = new InsetRevolvedChart[local.Length];
            for (var i = 0; i < local.Length; i++)
                charts[i] = new(plan.Meridians[i], CreateInsetRevolvedChart(plan, local[i]));
            return AssembleOpenRevolvedMeridians(opening, capLoop, plane, plan, charts, tolerance, cancellationToken);
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }
    }

    private static bool TryHoldInsetEnd(BSplineCurve curve, bool radial, double boundary, bool beginning, double reach,
        [NotNullWhen(true)] out BSplineCurve? held)
    {
        held = null;
        if (radial)
            for (var i = 1; i < curve.ControlPoints.Length; i++)
                if (!(curve.ControlPoints[i].X > curve.ControlPoints[i - 1].X))
                    return false;
        var min = curve.DomainStart;
        var max = curve.DomainEnd;
        if (!(Value(curve.Evaluate(min)) < boundary && Value(curve.Evaluate(max, SplineKnotSide.Left)) > boundary))
            return false;
        var lo = min;
        var hi = max;
        for (var i = 0; i < 56; i++)
        {
            var mid = (lo + hi) * .5;
            if (!(lo < mid && mid < hi))
                break;
            if (Value(curve.Evaluate(mid)) < boundary)
                lo = mid;
            else
                hi = mid;
        }
        var station = (lo + hi) * .5;
        if (!(min < station && station < max))
            return false;

        var form = curve.Extract(beginning ? new(station, max) : new(min, station));
        var controls = form.ControlPoints.ToArray();
        var index = beginning ? 0 : controls.Length - 1;
        var contact = controls[index];
        var exact = radial ? new Point3d(boundary, contact.Y, 0) : new Point3d(contact.X, boundary, 0);
        if (!CurveGapQueries.TryBoundPointDistance(contact, exact, out var displacement) || displacement > reach)
            return false;
        controls[index] = exact;
        held = new(form.Degree, controls, form.Knots, form.Weights);
        return true;

        double Value(Point3d p) => radial ? p.X : p.Y;
    }

    private static BSplineSurface CreateInsetRevolvedChart(RevolvedShellMeridianPlan plan, BSplineCurve profile)
    {
        var controls = profile.ControlPoints;
        var net = new Point3d[controls.Length * 9];
        var weights = new double[net.Length];
        var frame = plan.Frame;
        var direction = plan.Clockwise ? -1 : 1;
        ReadOnlySpan<int> x = [1, 1, 0, -1, -1, -1, 0, 1, 1];
        ReadOnlySpan<int> y = [0, 1, 1, 1, 0, -1, -1, -1, 0];
        for (var row = 0; row < controls.Length; row++)
        {
            var point = controls[row];
            var center = frame.Origin.Along(frame.ZAxis, point.Y);
            for (var orbit = 0; orbit < 9; orbit++)
            {
                net[row * 9 + orbit] = center.Along(frame.XAxis, point.X * x[orbit])
                    .Along(frame.YAxis, direction * point.X * y[orbit]);
                weights[row * 9 + orbit] = (orbit & 1) == 0 ? 1 : Math.Sqrt(.5);
            }
        }
        return new(profile.Degree, 2, net, profile.Knots, [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], weights);
    }

    private Brep? AssembleOpenRevolvedMeridians(BrepFaceId opening, BrepLoopId outerLoop, PlanarSurface3d plane,
        RevolvedShellMeridianPlan plan, InsetRevolvedChart[] charts, double tolerance, CancellationToken cancellationToken)
    {
        var vertices = new List<BrepVertex>(_vertices);
        var edges = new List<BrepEdge>(_edges);
        var loops = new List<BrepLoop>(_loops);
        var faces = new List<BrepFace>(_faces);
        var owner = new Dictionary<BrepFaceId, BrepFaceId>();
        var start = AddVertex(charts[0].Form.ControlPoints[0]);
        BrepEdgeId? lower = null;
        foreach (var chart in charts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var u = chart.Form.ActiveSurfaceBounds.U;
            var v = chart.Form.ActiveSurfaceBounds.V;
            var orbit = chart.Form.CreateIsoCurveAtU(u.Max);
            var previous = GetEdge(chart.Meridian.UpperRim);
            if (previous.Interval != v)
                orbit = orbit.Reparameterize(previous.Interval);
            var finish = AddVertex(orbit.ControlPoints[0]);
            var upper = AddEdge(orbit, finish, finish);
            var seam = AddEdge(chart.Form.CreateIsoCurveAtV(v.Min), start, finish);
            if (!SameRevolvedInsetBoundary(edges[seam.Index], chart.Form.CreateIsoCurveAtV(v.Max), tolerance / 8))
                return null;
            var a = new Point3d(u.Min, v.Min, 0);
            var b = new Point3d(u.Max, v.Min, 0);
            var c = new Point3d(u.Max, v.Max, 0);
            var d = new Point3d(u.Min, v.Max, 0);
            if (lower is { } preceding)
            {
                var next = chart.Form.CreateIsoCurveAtU(u.Min);
                var held = edges[preceding.Index];
                if (!SameRevolvedInsetBoundary(held, next, tolerance / 8))
                    return null;
            }
            var loop = new BrepLoopId(loops.Count);
            loops.Add(new(new BrepTrim[]
            {
                Trim(seam, false, a, b),
                Trim(upper, false, b, c),
                Trim(seam, true, d, c),
                lower is { } ring ? Trim(ring, true, a, d) :
                    new(null, start, true, BrepPrimitives.RingIsoTrim(a, d, v)),
            }));
            owner.Add(chart.Meridian.Face, new(faces.Count));
            var old = GetFace(chart.Meridian.Face);
            faces.Add(new(chart.Form, [loop], !old.FirstSideIsReversed));
            start = finish;
            lower = upper;
        }

        if (lower is not { } mouth || edges[mouth.Index].Curve is not BSplineCurve curve)
            return null;
        var projected = new HomogeneousPoint2d[curve.ControlPoints.Length];
        var bounds = faces[opening.Index].Surface.ActiveSurfaceBounds;
        for (var i = 0; i < projected.Length; i++)
        {
            var uv = plane.GetParameters(curve.ControlPoints[i]);
            if (!bounds.Contains(uv) || !(curve.Weights[i] > 0))
                return null;
            var weight = curve.Weights[i];
            projected[i] = new(new Vector2d(uv.X * weight, uv.Y * weight), weight);
        }

        var removed = GetLoop(outerLoop).GetTrim(0);
        var newLoop = new BrepLoopId(loops.Count);
        var oldRim = GetEdge(plan.Mouth);
        var oldStart = oldRim.Curve.Evaluate(oldRim.Interval.Min);
        var oldQuarter = oldRim.Curve.Evaluate(oldRim.Interval.Evaluate(.25));
        var normal = oldStart.OffsetFrom(plan.Frame.Origin).Cross(oldQuarter.OffsetFrom(oldStart)).Dot(plan.Frame.ZAxis);
        var radialSign = plan.Clockwise ? -1 : 1;
        var sameDirection = Math.Sign(normal) == radialSign;
        loops.Add(new(new BrepTrim[]
        {
            new(mouth, null, sameDirection != removed.IsReversed,
                new HomogeneousBSplineCurve2d(curve.Degree, projected, curve.Knots)),
        }));
        faces[opening.Index] = faces[opening.Index].WithLoops([outerLoop, newLoop]);

        var shells = Array.ConvertAll(_shells, shell => new BrepShell(shell.Region,
            [.. shell.Faces, .. shell.Faces.ToArray().Where(use => owner.ContainsKey(use.Face))
                .Select(use => new BrepFaceUse(owner[use.Face], !use.IsReversed))]));
        var radials = new BrepEdgeUseReference[]?[edges.Count];
        for (var i = 0; i < _edges.Length; i++)
            radials[i] = GetAuthoredRadialUses(i);
        var result = new Brep(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, _regions,
            radials, tolerance: Tolerance);
        if (!result.IsManifoldSolid || !result.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
            !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
            return null;
        var liftTolerance = Math.Min(Tolerance, tolerance);
        for (var i = _edges.Length; i < edges.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = new BrepEdgeId(i);
            if (result.GetRadialEdgeUses(id) is [var a, var b] && a.Face == b.Face)
            {
                if (!result.ProvesGeneratedRevolvedSeam(id, a, b, liftTolerance))
                    return null;
            }
            else if (!result.TryBoundEdgeTrimGap(id, liftTolerance, out _, cancellationToken))
                return null;
        }
        return result;

        BrepVertexId AddVertex(Point3d point)
        {
            var id = new BrepVertexId(vertices.Count);
            vertices.Add(new(point) { Tolerance = Math.Min(Tolerance, tolerance) });
            return id;
        }

        BrepEdgeId AddEdge(BSplineCurve form, BrepVertexId a, BrepVertexId b)
        {
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(form, new(form.DomainStart, form.DomainEnd), a, b) { Tolerance = Math.Min(Tolerance, tolerance) });
            return id;
        }

        BrepTrim Trim(BrepEdgeId id, bool reverse, Point3d a, Point3d b)
        {
            var edge = edges[id.Index];
            if (a.Y != b.Y || !edge.Interval.HasSameBounds(a.X, b.X) || edge.Curve is not BSplineCurve meridian)
                return new(id, null, reverse, BrepPrimitives.RingIsoTrim(a, b, edge.Interval));

            // Subdivide the affine UV clock at the held meridian spans. Each lift can then stay on one tensor cell.
            var stations = meridian.Knots.ToArray().Distinct().ToArray();
            var controls = Array.ConvertAll(stations, station => new Point2d(station, a.Y));
            return new(id, null, reverse, new BSplineCurve2d(1, controls, [stations[0], .. stations, stations[^1]]));
        }
    }

    private bool ProvesGeneratedRevolvedSeam(BrepEdgeId id, BrepEdgeUseReference first, BrepEdgeUseReference second,
        double tolerance)
    {
        // The whole-clock proof is local to the emitted tensor face. Its two affine boundary
        // pcurves select the exact periodic isocurves, so no UV composition or subdivision is needed.
        var face = GetFace(first.Face);
        var surface = face.Surface;
        var domain = surface.ActiveSurfaceBounds;
        var edge = GetEdge(id);
        if (first.Face != second.Face || first.LoopIndex != 0 || second.LoopIndex != 0 ||
            face.Loops.Length != 1 || edge.Interval != domain.U || first.TrimIndex == second.TrimIndex ||
            face is not { Plane: null, ProceduralBlend: null, ProceduralSweep: null, DraftedSurface: null })
            return false;
        var loop = GetLoop(face.Loops[0]);
        var a = loop.GetTrim(first.TrimIndex);
        var b = loop.GetTrim(second.TrimIndex);
        if (a.Edge != id || b.Edge != id || a.IsReversed == b.IsReversed)
            return false;
        return (IsIso(a, domain.V.Min) && IsIso(b, domain.V.Max) ||
                IsIso(b, domain.V.Min) && IsIso(a, domain.V.Max)) &&
            SameRevolvedInsetBoundary(edge, surface.CreateIsoCurveAtV(domain.V.Min), tolerance) &&
            SameRevolvedInsetBoundary(edge, surface.CreateIsoCurveAtV(domain.V.Max), tolerance);

        bool IsIso(BrepTrim trim, double v)
        {
            if (!domain.U.HasSameBounds(trim.ParameterCurve.DomainStart, trim.ParameterCurve.DomainEnd) ||
                BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, domain.U) is not { Degree: 1 } affine)
                return false;
            var weight = affine.Weights.IsEmpty ? 1 : affine.Weights[0];
            if (!(weight > 0))
                return false;
            for (var i = 0; i < affine.ControlPoints.Length; i++)
                if (affine.ControlPoints[i] != new Point3d(affine.Knots[i + 1], v, 0) ||
                    !affine.Weights.IsEmpty && affine.Weights[i] != weight)
                    return false;
            return true;
        }
    }

    private static bool SameRevolvedInsetBoundary(BrepEdge held, BSplineCurve next, double tolerance)
    {
        if (held.Curve is not BSplineCurve spline)
            return false;
        if (!held.Interval.HasSameBounds(next.DomainStart, next.DomainEnd))
            next = next.Reparameterize(held.Interval);
        if (spline.Degree != next.Degree || !spline.Knots.SequenceEqual(next.Knots) ||
            !spline.Weights.SequenceEqual(next.Weights) || spline.ControlPoints.Length != next.ControlPoints.Length)
            return false;
        // Equal weights and knots give the same positive rational basis on the entire clock.
        for (var i = 0; i < spline.ControlPoints.Length; i++)
            if (!CurveGapQueries.TryBoundPointDistance(spline.ControlPoints[i], next.ControlPoints[i], out var gap) ||
                gap > tolerance)
                return false;
        return true;
    }

    private static bool ProvesRevolvedInsetClearance(RevolvedShellMeridian[] outer, BSplineCurve[] inner,
        double clearance, CancellationToken cancellationToken)
    {
        const int budget = 1 << 17;
        var work = 0;
        var outerSpans = Array.ConvertAll(outer, m => RevolvedRadialHull.Read(m.Source.ControlPoints));
        foreach (var curve in inner)
        {
            // The fitted charts are clamped cubics with one held endpoint at every triple knot.
            var controls = curve.ControlPoints;
            if ((controls.Length - 1) % 3 != 0 || !curve.Weights.IsEmpty || !curve.IsClamped ||
                !HasTripleInteriorKnots(curve.Knots))
                return false;
            for (var i = 0; i + 3 < controls.Length; i += 3)
            {
                var inset = RevolvedRadialHull.Read(controls.Slice(i, 4));
                foreach (var wall in outerSpans)
                    if (!Separate(wall, inset, 0))
                        return false;
            }
        }
        return true;

        bool Separate(RevolvedRadialHull wall, RevolvedRadialHull inset, int depth)
        {
            if (++work > budget)
                return false;
            if ((work & 255) == 0)
                cancellationToken.ThrowIfCancellationRequested();
            var outerHeight = wall.Height;
            var innerHeight = inset.Height;
            if (outerHeight.High < innerHeight.Low || innerHeight.High < outerHeight.Low ||
                (wall.Radius - inset.Radius).Low > clearance)
                return true;
            if (depth == 28)
                return false;
            if (outerHeight.High - outerHeight.Low > innerHeight.High - innerHeight.Low)
            {
                var (a, b) = wall.Split();
                return Separate(a, inset, depth + 1) && Separate(b, inset, depth + 1);
            }
            var (c, d) = inset.Split();
            return Separate(wall, c, depth + 1) && Separate(wall, d, depth + 1);
        }
    }

    private static bool HasTripleInteriorKnots(ReadOnlySpan<double> knots)
    {
        for (var i = 4; i < knots.Length - 4; i += 3)
            if (!(knots[i - 1] < knots[i]) || knots[i] != knots[i + 1] || knots[i] != knots[i + 2])
                return false;
        return true;
    }

    private readonly record struct RevolvedRadialPoint(RoundedInterval R, RoundedInterval Y)
    {
        internal static RevolvedRadialPoint Of(Point3d p) => new(p.X, p.Y);
        internal RevolvedRadialPoint Mid(RevolvedRadialPoint p) => new((R + p.R) * .5, (Y + p.Y) * .5);
    }

    private readonly record struct RevolvedRadialHull(RevolvedRadialPoint A, RevolvedRadialPoint B,
        RevolvedRadialPoint C, RevolvedRadialPoint D)
    {
        internal static RevolvedRadialHull Read(ReadOnlySpan<Point3d> points) =>
            new(RevolvedRadialPoint.Of(points[0]), RevolvedRadialPoint.Of(points[1]),
                RevolvedRadialPoint.Of(points[2]), RevolvedRadialPoint.Of(points[3]));

        internal RoundedInterval Radius => A.R.Hull(B.R).Hull(C.R).Hull(D.R);
        internal RoundedInterval Height => A.Y.Hull(B.Y).Hull(C.Y).Hull(D.Y);

        internal (RevolvedRadialHull, RevolvedRadialHull) Split()
        {
            var ab = A.Mid(B);
            var bc = B.Mid(C);
            var cd = C.Mid(D);
            var left = ab.Mid(bc);
            var right = bc.Mid(cd);
            var common = left.Mid(right);
            return (new(A, ab, left, common), new(common, right, cd, D));
        }
    }
}
