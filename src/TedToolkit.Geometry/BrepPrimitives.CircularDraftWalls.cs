// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the line and circle section crossings and wall seams in solidcore/src/primitive/primitive_creation/p2/taper_walls.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private static Brep? TryCreateCircularDraftWalls(ReadOnlySpan<ICurve3d> profile, BSplineCurve[] curves,
        Vector3d normal, Vector3d axis, double height, ExtrusionDraft draft, bool capEnds, double tolerance)
    {
        if (profile.Length != curves.Length || normal.Cross(axis).Length > 1e-10)
            return null;

        var original = new CircularDraftWall[curves.Length];
        var arcIndex = -1;
        var circularArc = default(CircularArc3d);
        for (var i = 0; i < curves.Length; i++)
        {
            var curve = curves[i];
            var start = curve.ControlPoints[0];
            var end = curve.ControlPoints[^1];
            if (profile[i] is CircularArc3d arc)
            {
                if (arcIndex >= 0 || arc.Circle.Frame.ZAxis.Dot(normal) <= 1 - 1e-10 || arc.SweepAngle >= Math.Tau)
                    return null;
                (arcIndex, circularArc) = (i, arc);
                original[i] = new(start, end, default, curve, IsArc: true);
            }
            else
            {
                if (!IsStraightDraftWall(curve, tolerance) || !end.OffsetFrom(start).TryNormalizeDirection(out var line))
                    return null;
                original[i] = new(start, end, line, curve, IsArc: false);
            }
        }
        if (arcIndex < 0)
            return null;

        var circle = circularArc.Circle;
        var angle = double.DegreesToRadians(draft.AngleDegrees);
        if (Math.Abs(angle) < 1e-12)
            return null;
        var offset = Math.Abs(height) * Math.Tan(angle);
        if (!double.IsFinite(offset))
            throw new ArithmeticException("The draft offset exceeds the finite coordinate range.");
        var radius = circle.Radius - offset;
        if (radius <= tolerance)
            throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses,
                circle.Evaluate(circularArc.StartAngleRadians + circularArc.SweepAngle / 2));
        if (!(Math.Abs(height) > tolerance))
            throw new ArgumentException("The draft height must exceed the model tolerance.", nameof(height));

        var walls = new List<CircularDraftWall>(original.Length + 2);
        for (var i = 0; i < original.Length; i++)
        {
            var a = original[(i + original.Length - 1) % original.Length];
            var b = original[i];
            if (a.End.OffsetFrom(b.Start).Length > tolerance)
                return null;

            var ta = DraftTangent(a, b.Start, circle.Center, normal);
            var tb = DraftTangent(b, b.Start, circle.Center, normal);
            var turn = Math.Atan2(normal.Dot(ta.Cross(tb)), ta.Dot(tb));
            if (turn < -1e-6 || turn >= Math.PI - 1e-6)
                return null;
            if (offset < 0 && turn > 1e-6 && draft.Corner == CurveOffsetCorner.LinearExtension)
            {
                if (a.IsArc)
                    walls.Add(new(b.Start, b.Start, ta, null, IsArc: false));
                if (b.IsArc)
                    walls.Add(new(b.Start, b.Start, tb, null, IsArc: false));
            }
            walls.Add(b);
        }

        var apex = FindCircularDraftApex(walls, circularArc, normal, offset, height, tolerance);
        if (apex is { } closure)
        {
            height *= closure.Inset / offset;
            offset = closure.Inset;
            radius = circle.Radius - offset;
        }
        var movement = axis.Scale(height);
        var upperCenter = circle.Center.Along(movement, 1);
        var stations = new Point3d[walls.Count];
        var coneGenerators = new bool[walls.Count];
        arcIndex = -1;
        for (var i = 0; i < walls.Count; i++)
        {
            var a = walls[(i + walls.Count - 1) % walls.Count];
            var b = walls[i];
            if (b.IsArc)
                arcIndex = i;
            if (apex is { } terminal)
            {
                stations[i] = terminal.Point.Along(movement, 1);
                continue;
            }
            if (a.IsArc || b.IsArc)
            {
                var line = a.IsArc ? b : a;
                var tangent = DraftTangent(a.IsArc ? a : b, b.Start, circle.Center, normal);
                var smooth = tangent.Dot(line.Direction) > 1 - 1e-12;
                var radial = b.Start.OffsetFrom(circle.Center);
                var point = smooth ? upperCenter.Along(radial, radius / circle.Radius) :
                    DraftLineCircleEnd(TopAnchor(line), line.Direction, upperCenter, radius, radial);
                stations[i] = point ?? throw new ExtrusionCornerException(ExtrusionCornerRefusal.Apart, b.Start);
                coneGenerators[i] = smooth;
            }
            else
            {
                var denominator = a.Direction.Cross(b.Direction).Dot(normal);
                if (Math.Abs(denominator) <= 1e-12 && a.Direction.Dot(b.Direction) < 0)
                    return null;
                var first = TopAnchor(a);
                var second = TopAnchor(b);
                stations[i] = Math.Abs(denominator) <= 1e-12 ? second :
                    first.Along(a.Direction, second.OffsetFrom(first).Cross(b.Direction).Dot(normal) / denominator);
            }
        }

        var arcWall = walls[arcIndex];
        var afterArc = (arcIndex + 1) % walls.Count;
        if (!Frame3d.TryCreateFromStep(circle.Center, normal, arcWall.Start.OffsetFrom(circle.Center), out var angularFrame))
            return null;
        var sweep = circularArc.SweepAngle;
        var startAngle = StartRelativeAngle(stations[arcIndex], apex.HasValue ? sweep / 2 : 0);
        var endAngle = apex.HasValue ? startAngle : StartRelativeAngle(stations[afterArc], sweep);
        if (!apex.HasValue && !(endAngle - startAngle > tolerance / radius))
            throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses, arcWall.Start);
        const double angularMargin = 2e-12;
        // A contracting half-turn already contains both curved seams. Start its
        // support on the rim so the last rim and seam spans end on the quarter grid.
        var exactHalfTurn = !apex.HasValue && sweep == Math.PI &&
            angularMargin < startAngle && endAngle < sweep - angularMargin;
        var low = exactHalfTurn ? 0 : Math.Min(0, startAngle) - angularMargin;
        var high = exactHalfTurn ? sweep : Math.Max(sweep, endAngle) + angularMargin;
        if (high - low >= Math.Tau)
            return null;
        var ray = angularFrame.XAxis.Scale(Math.Cos(low)).Add(angularFrame.YAxis.Scale(Math.Sin(low)));
        if (!Frame3d.TryCreateFromStep(circle.Center, normal, ray, out var coneFrame))
            return null;
        var coneAngle = Math.Atan2(-offset, Math.Abs(height)) * Math.Sign(height);
        var label = new ConeFaceLabel(coneFrame, circle.Radius, coneAngle);
        var cone = new ConeSurface3d(coneFrame, circle.Radius, coneAngle);
        var coneDomain = new Bounds2d(0, Math.Min(0, height), high - low, Math.Max(0, height));
        var chart = SurfaceSplineForm.Create(label, coneDomain);
        var sectionDomain = coneDomain;
        if (apex.HasValue)
        {
            // Find the supporting conic beyond both stations, then cut it at the exact
            // angular parameters. The terminal station can be tangent to the conic.
            var padding = Math.Min(Math.Abs(height) * 1e-7, radius / (4 * Math.Abs(cone.Slope)));
            sectionDomain = coneDomain.WithV(new(coneDomain.Min.Y - padding, coneDomain.Max.Y + padding));
        }

        var planes = new Frame3d?[walls.Count];
        var clippingReach = Math.Max(circle.Radius, radius) + Math.Abs(height);
        for (var i = 0; i < walls.Count; i++)
        {
            var wall = walls[i];
            clippingReach = Math.Max(clippingReach, wall.Start.OffsetFrom(circle.Center).Length + stations[i].OffsetFrom(upperCenter).Length);
            if (wall.IsArc)
                continue;
            var step = TopAnchor(wall).OffsetFrom(wall.Start);
            var outward = wall.Direction.Cross(step).Scale(Math.Sign(height));
            planes[i] = Frame3d.FromPlane(outward, 0).Translate(wall.Start.OffsetFrom(default));
            var next = (i + 1) % walls.Count;
            if (!apex.HasValue && !(stations[next].OffsetFrom(stations[i]).Dot(wall.Direction) > tolerance))
                throw new ExtrusionCornerException(ExtrusionCornerRefusal.WallCloses, wall.Start);
        }
        if (!DraftArcInsidePlanes(angularFrame, circle.Radius, 0, sweep, planes, tolerance) ||
            !DraftArcInsidePlanes(angularFrame.Translate(movement), radius, startAngle, endAngle, planes, tolerance))
            return null;

        var boundary = new SolidBoundary();
        var lowerVertices = new BrepVertexId[walls.Count];
        var upperVertices = new BrepVertexId[walls.Count];
        var apexVertex = apex.HasValue ? boundary.AddVertex(stations[0]) : (BrepVertexId?)null;
        for (var i = 0; i < walls.Count; i++)
        {
            // A tangent-plane filler and its successor share the same authored corner.
            lowerVertices[i] = i > 0 && walls[i - 1].Profile is null
                ? lowerVertices[i - 1] : boundary.AddVertex(walls[i].Start);
            upperVertices[i] = apexVertex ?? boundary.AddVertex(stations[i]);
        }

        var seams = new BrepEdgeId[walls.Count];
        var lowerEdges = new BrepEdgeId?[walls.Count];
        var upperEdges = new BrepEdgeId?[walls.Count];
        BSplineCurve?[] coneTrims = new BSplineCurve?[walls.Count];
        for (var i = 0; i < walls.Count; i++)
        {
            var wall = walls[i];
            var next = (i + 1) % walls.Count;
            if (wall.IsArc)
                continue;
            if (wall.Profile is { } source)
                lowerEdges[i] = boundary.AddSplineEdge(source, lowerVertices[i], lowerVertices[next]);
            if (!apex.HasValue)
                upperEdges[i] = boundary.AddSplineEdge(ProfileLine(stations[i], stations[next]), upperVertices[i], upperVertices[next]);
        }
        var bottomArc = IsoArc(0, 0, sweep);
        lowerEdges[arcIndex] = boundary.AddSplineEdge(bottomArc.Curve, lowerVertices[arcIndex], lowerVertices[afterArc]);
        BSplineCurve2d? topTrim = null;
        if (!apex.HasValue)
        {
            var topArc = IsoArc(height, startAngle, endAngle);
            upperEdges[arcIndex] = boundary.AddSplineEdge(topArc.Curve, upperVertices[arcIndex], upperVertices[afterArc]);
            topTrim = topArc.Trim;
        }

        for (var i = 0; i < walls.Count; i++)
        {
            BSplineCurve seam;
            if (i == arcIndex || i == afterArc)
            {
                var plane = (i == arcIndex ? planes[(i + walls.Count - 1) % walls.Count] : planes[i])!.Value;
                var end = i == arcIndex ? startAngle : endAngle;
                var start = i == arcIndex ? 0 : sweep;
                if (coneGenerators[i] || Math.Abs(start - end) < angularMargin)
                {
                    var u = chart.ToSplineParameters(new(start - low, 0)).X;
                    var generator = chart.CreateIsoTrimAtU(u);
                    (seam, coneTrims[i]) = (generator.Curve, generator.Trim.EmbeddedCurve.ToFiniteCartesianSpline());
                    if (height < 0)
                        (seam, coneTrims[i]) = (seam.Reverse(), coneTrims[i]!.Reverse());
                }
                else
                {
                    var reach = 4 * clippingReach;
                    var support = new PlanarSurface3d(plane.Origin, plane.XAxis, plane.YAxis);
                    var cut = SurfaceIntersections.IntersectConePlane(cone, sectionDomain, support,
                        new(-reach, -reach, reach, reach), tolerance / 16);
                    var startU = chart.ToSplineParameters(new(start - low, 0)).X;
                    var endU = chart.ToSplineParameters(new(end - low, height)).X;
                    var selected = FindDraftSeam(cut.Curves, walls[i].Start, stations[i], tolerance / 8,
                        apex.HasValue ? (startU, endU) : null);
                    seam = selected.Seam;
                    // The section solver clips by solving for angular roots. Use the same
                    // endpoint UV as the incident rim so neither lift goes past the chart.
                    var trim = selected.Trim;
                    var controls = trim.ControlPoints.ToArray();
                    controls[0] = new(startU, 0, 0);
                    controls[^1] = new(endU, height, 0);
                    coneTrims[i] = new(trim.Degree, controls, trim.Knots, trim.Weights);
                }
            }
            else
                seam = ProfileLine(walls[i].Start, stations[i]);
            if (!DraftSeamInsidePlanes(seam, planes, tolerance))
                return null;
            seams[i] = boundary.AddSplineEdge(seam, lowerVertices[i], upperVertices[i]);
        }

        for (var i = 0; i < walls.Count; i++)
        {
            var next = (i + 1) % walls.Count;
            if (i == arcIndex)
            {
                BrepEdgeUse[] loop =
                [
                    new(lowerEdges[i]!.Value, false, bottomArc.Trim),
                    new(seams[next], false, coneTrims[next]!),
                    .. upperEdges[i] is { } rim ? new BrepEdgeUse[] { new(rim, true, topTrim!) } : [],
                    new(seams[i], true, coneTrims[i]!),
                ];
                if (height < 0)
                    ReverseLoop(loop);
                boundary.AddLabeledFace(chart.Spline, label, loop);
                continue;
            }
            var edges = new List<(BrepEdgeId Id, bool Reversed)>(4);
            if (lowerEdges[i] is { } baseEdge)
                edges.Add((baseEdge, false));
            edges.Add((seams[next], false));
            if (upperEdges[i] is { } farEdge)
                edges.Add((farEdge, true));
            edges.Add((seams[i], true));
            AddDraftPlane(edges, planes[i]!.Value, reverse: height < 0);
        }

        if (capEnds)
        {
            var frame = Frame3d.FromPlane(normal.Scale(Math.Sign(height)), 0).Translate(circle.Center.OffsetFrom(default));
            var bottom = Frame3d.FromPlane(frame.ZAxis.Scale(-1), 0).Translate(circle.Center.OffsetFrom(default));
            AddDraftPlane(lowerEdges.Where(edge => edge.HasValue).Select(edge => (edge!.Value, false)),
                bottom, reverse: height > 0);
            if (!apex.HasValue)
                AddDraftPlane(upperEdges.Select(edge => (edge!.Value, false)), frame.Translate(movement), reverse: height < 0);
        }
        var result = boundary.BuildSweep();
        if (exactHalfTurn)
        {
            // The exact conics and the shared pcurves retain their source controls.
            // Cover only certified differences between independently evaluated endpoints.
            var span = Math.Max(Math.Max(circle.Radius, radius), Math.Abs(height));
            var roundoff = ((RoundedInterval)span).TightMultiply(CertifiedGeometry.Gamma(512)).Low;
            var limit = Math.Min(Math.Min(tolerance, result.Tolerance) / 4, roundoff);
            result = BindExactTrimEndpoints(result, limit, CancellationToken.None) ?? result;
        }
        if (capEnds && !result.IsManifoldSolid)
            throw new ArithmeticException("The circular draft walls do not form a closed solid.");
        return result;

        Point3d TopAnchor(CircularDraftWall line) => line.Start.Along(movement, 1).Along(normal.Cross(line.Direction), offset);

        double StartRelativeAngle(Point3d point, double near)
        {
            var delta = point.OffsetFrom(upperCenter);
            var raw = Math.Atan2(delta.Dot(angularFrame.YAxis), delta.Dot(angularFrame.XAxis));
            return near + Math.IEEERemainder(raw - near, Math.Tau);
        }

        (BSplineCurve Curve, BSplineCurve2d Trim) IsoArc(double station, double first, double last)
        {
            var a = chart.ToSplineParameters(new(first - low, station)).X;
            var b = chart.ToSplineParameters(new(last - low, station)).X;
            return chart.CreateIsoTrimAtV(station, new(a, b));
        }

        void AddDraftPlane(IEnumerable<(BrepEdgeId Id, bool Reversed)> edges, Frame3d frame, bool reverse)
        {
            var bounds = Bounds2d.Empty;
            var loop = new List<BrepEdgeUse>(4);
            foreach (var (id, reversed) in edges)
            {
                var trim = ProjectCurve(boundary.GetSplineEdge(id), frame);
                foreach (var point in trim.ControlPoints)
                    bounds = bounds.Include(new Point2d(point.X, point.Y));
                loop.Add(new(id, reversed, trim));
            }
            var ordered = loop.ToArray();
            if (reverse)
                ReverseLoop(ordered);
            boundary.AddPlanarFace(new(frame.Origin, frame.XAxis, frame.YAxis), bounds, [ordered]);
        }
    }

    private readonly record struct CircularDraftWall(Point3d Start, Point3d End, Vector3d Direction,
        BSplineCurve? Profile, bool IsArc);

    private static Vector3d DraftTangent(CircularDraftWall wall, Point3d at, Point3d center, Vector3d normal)
    {
        if (!wall.IsArc)
            return wall.Direction;
        if (!normal.Cross(at.OffsetFrom(center)).TryNormalizeDirection(out var tangent))
            throw new ArithmeticException("The draft arc has no tangent at the corner.");
        return tangent;
    }

    private static Point3d? DraftLineCircleEnd(Point3d anchor, Vector3d direction, Point3d center, double radius, Vector3d baseRadial)
    {
        var delta = anchor.OffsetFrom(center);
        var along = -delta.Dot(direction);
        var distance = delta.Add(direction.Scale(along)).Length;
        var band = CertifiedGeometry.Gamma(16) * (delta.Length + distance + radius);
        if (!(distance - radius <= band))
            return null;
        var root = Math.Sqrt(Math.Max(0, (radius - distance) * (radius + distance)));
        return anchor.Along(direction, along + Math.CopySign(root, baseRadial.Dot(direction)));
    }

    private static (BSplineCurve Seam, BSplineCurve Trim) FindDraftSeam(ReadOnlySpan<ConePlaneIntersectionCurve> cuts,
        Point3d start, Point3d end, double tolerance, (double Start, double End)? angularInterval)
    {
        foreach (var cut in cuts)
        {
            var curve = cut.Curve;
            var trim = cut.ConeParameters;
            if (angularInterval is { } window)
            {
                var bounds = new ParameterInterval(Math.Min(window.Start, window.End), Math.Max(window.Start, window.End));
                if (bounds.Min < curve.DomainStart || bounds.Max > curve.DomainEnd)
                    continue;
                curve = curve.Extract(bounds);
                trim = trim.Extract(bounds);
            }
            var a = curve.ControlPoints[0];
            var b = curve.ControlPoints[^1];
            if (a.OffsetFrom(start).Length <= tolerance && b.OffsetFrom(end).Length <= tolerance)
                return (curve, trim);
            if (a.OffsetFrom(end).Length <= tolerance && b.OffsetFrom(start).Length <= tolerance)
                return (curve.Reverse(), trim.Reverse());
        }
        throw new ExtrusionCornerException(ExtrusionCornerRefusal.NotExact, start);
    }

    private static bool DraftSeamInsidePlanes(BSplineCurve seam, Frame3d?[] planes, double tolerance)
    {
        foreach (var support in planes)
        {
            if (support is not { } plane)
                continue;
            var normal = plane.ZAxis;
            foreach (var control in seam.ControlPoints)
                if (control.OffsetFrom(plane.Origin).Dot(normal) > tolerance)
                    return false;
        }
        return true;
    }

    private static bool DraftArcInsidePlanes(Frame3d frame, double radius, double start, double end, Frame3d?[] planes,
        double tolerance)
    {
        var middle = start + (end - start) / 2;
        foreach (var support in planes)
        {
            if (support is not { } plane)
                continue;
            var normal = plane.ZAxis;
            var x = normal.Dot(frame.XAxis);
            var y = normal.Dot(frame.YAxis);
            var angle = middle + Math.IEEERemainder(Math.Atan2(y, x) - middle, Math.Tau);
            // The edges already cover the endpoints. Check the interior maximum where it lies on the arc.
            if (start < angle && angle < end &&
                frame.Origin.OffsetFrom(plane.Origin).Dot(normal) + radius * double.Hypot(x, y) > tolerance)
                return false;
        }
        return true;
    }
}
