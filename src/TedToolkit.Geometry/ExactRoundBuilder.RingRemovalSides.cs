using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryMakePlanarRingSide(Brep body, BrepFace face, RingRail rail, BrepEdge sharp, bool reversed,
        double tolerance, [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        if (!AffineSurfaceChart.TryCreate(face.Surface, out var chart))
            return false;
        var curve = (BSplineCurve)sharp.Curve;
        var points = new Point3d[curve.ControlPoints.Length];
        var domain = face.Surface.ActiveSurfaceBounds;
        for (var i = 0; i < points.Length; i++)
        {
            var point = curve.ControlPoints[i];
            var uv = chart.ParametersOf(point);
            if (Math.Abs(chart.Frame.ToLocal(point).Z) > tolerance)
                return false;
            domain = domain.Include(uv);
            points[i] = new(uv.X, uv.Y, 0);
        }
        var trim = new BSplineCurve(curve.Degree, points, curve.Knots, curve.Weights);
        var support = domain == face.Surface.ActiveSurfaceBounds ? face :
            new BrepFace(ReadSurface(face, chart), domain, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute);
        return TryRewriteRingSide(body, support, rail, null, sharp, default, reversed, trim, null, tolerance, out edit);
    }

    private static bool TryMakeRevolvedRingSide(Brep body, RingSide side, RingRail rail, BrepEdge sharp,
        Point3d point, bool reversed, double tolerance,
        [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        var face = side.Face;
        var label = face.SurfaceLabel!;
        var boundary = new List<IReadOnlyList<SurfaceBoundaryEdge>>(face.Loops.Length);
        foreach (var id in face.Loops)
        {
            var loop = body.GetLoop(id);
            if (loop.Edges.IsEmpty)
                continue;
            var edges = new SurfaceBoundaryEdge[loop.Edges.Length];
            for (var i = 0; i < edges.Length; i++)
            {
                var use = loop.Edges[i];
                var edge = body.GetEdge(use.Edge);
                edges[i] = new(edge.Curve, edge.Interval, use.IsReversed);
            }
            boundary.Add(edges);
        }
        if (!SurfaceBoundaryExtent.TryMeasure(label, boundary, tolerance, out var analytic))
            return false;
        var oldStart = AtFraction(side.Rim.ParameterCurve, 0);
        var oldEnd = AtFraction(side.Rim.ParameterCurve, 1);
        var swapped = Math.Abs(oldStart.Y - oldEnd.Y) > Math.Abs(oldStart.X - oldEnd.X);
        var old = swapped ? face.Surface.SwapUV() : face.Surface;
        var (lo, hi) = old.DomainU;
        var u = new ParameterInterval(lo, hi);
        var originalV = swapped ? oldStart.X : oldStart.Y;
        var oldRim = body.GetVertex(rail.Vertex).Point;
        var oldAngle = ReadMeridianParameter(label, oldRim, analytic.V.Evaluate(.5));
        var newAngle = ReadMeridianParameter(label, point, oldAngle);
        var form = SurfaceSplineForm.Create(label, new(analytic.U, analytic.V.Include(newAngle)), tolerance);
        var mappedOldV = form.ToSplineParameters(new(analytic.U.Min, oldAngle)).Y;
        var mappedV = form.ToSplineParameters(new(analytic.U.Min, newAngle)).Y;
        var shift = originalV - mappedOldV;
        var range = form.ModeledDomain;
        var v = new ParameterInterval(range.V.Min + shift, range.V.Max + shift);
        var surface = form.Spline.Extract(range).Reparameterize(new(u, v));
        var oldQuarter = old.Evaluate(u.Evaluate(.25), new ParameterInterval(old.DomainV.Start, old.DomainV.End).Clamp(originalV));
        if (surface.Evaluate(u.Evaluate(.25), v.Clamp(originalV)).OffsetFrom(oldQuarter).Length > tolerance)
            surface = surface.ReverseU();
        if (surface.Evaluate(u.Evaluate(.25), v.Clamp(originalV)).OffsetFrom(oldQuarter).Length > tolerance)
            return false;

        var sharpV = v.Clamp(mappedV + shift);
        var startU = u.Clamp(swapped ? oldStart.Y : oldStart.X);
        var endU = u.Clamp(swapped ? oldEnd.Y : oldEnd.X);
        if (reversed)
            (startU, endU) = (endU, startU);
        var trim = new LineSegment3d(RingParameters(startU, sharpV, swapped), RingParameters(endU, sharpV, swapped));
        return TryContinueRingSide(body, side, rail, sharp, reversed, surface, swapped, sharpV, trim, tolerance, out edit);
    }

    private static bool TryContinueRingSide(Brep body, RingSide side, RingRail rail, BrepEdge sharp,
        bool reversed, BSplineSurface surface, bool swapped, double sharpV, ICurve3d sharpTrim, double tolerance,
        [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        var face = side.Face;
        var u = surface.ActiveSurfaceBounds.U;
        var v = surface.ActiveSurfaceBounds.V;
        var seam = side.Seam;
        var replacement = default(BrepEdge);
        if (seam is { } id)
        {
            var current = body.GetEdge(id);
            var uses = face.Loops.ToArray().SelectMany(loop => body.GetLoop(loop).Edges.ToArray())
                .Where(item => item.Edge == id).ToArray();
            foreach (var occurrence in uses)
            {
                var meridianU = Along(AtFraction(occurrence.ParameterCurve, 0));
                foreach (var fraction in RingSamples)
                    if (Math.Abs(Along(AtFraction(occurrence.ParameterCurve, fraction)) - meridianU) > 1e-12 * u.Length)
                        return false;
            }
            var start = AtFraction(uses[0].ParameterCurve, 0);
            var end = AtFraction(uses[0].ParameterCurve, 1);
            var fixedU = u.Clamp(Along(start));
            var atStart = current.StartVertex == rail.Vertex;
            var startV = atStart ? sharpV : v.Clamp(Across(start));
            var endV = atStart ? v.Clamp(Across(end)) : sharpV;
            if ((endV - startV) * (Across(end) - Across(start)) <= 0)
                return false;
            var seamCurve = surface.CreateIsoCurveAtU(fixedU, new(Math.Min(startV, endV), Math.Max(startV, endV)));
            if (startV > endV)
                seamCurve = seamCurve.Reverse();
            replacement = current with { Curve = seamCurve.Reparameterize(new(0, 1)), Interval = new(0, 1) };
        }
        var modeled = swapped ? surface.SwapUV() : surface;
        var support = new BrepFace(modeled, face.Loops.ToArray(), face.FirstSideIsReversed, face.MassAttribute,
            modeled.ActiveSurfaceBounds, face.SurfaceLabel);
        return TryRewriteRingSide(body, support, rail, seam, sharp, replacement, reversed, sharpTrim, ContinueTrim, tolerance, out edit);

        double Along(Point3d uv) => swapped ? uv.Y : uv.X;
        double Across(Point3d uv) => swapped ? uv.X : uv.Y;

        ICurve3d ContinueTrim(BrepTrim original)
        {
            var start = AtFraction(original.ParameterCurve, 0);
            var end = AtFraction(original.ParameterCurve, 1);
            var atStart = replacement.StartVertex == rail.Vertex;
            return new LineSegment3d(RingParameters(u.Clamp(Along(start)), atStart ? sharpV : v.Clamp(Across(start)), swapped),
                RingParameters(u.Clamp(Along(end)), atStart ? v.Clamp(Across(end)) : sharpV, swapped));
        }
    }

    private static Point3d RingParameters(double along, double across, bool swapped) =>
        swapped ? new(across, along, 0) : new(along, across, 0);

    private static double ReadMeridianParameter(IBrepFaceLabel label, Point3d point, double near)
    {
        if (!SurfaceChartAlignment.TryGetFrame(label, out var frame))
            throw new ArgumentException("The face does not supply a meridian frame.", nameof(label));
        var local = frame.ToLocal(point);
        var radius = double.Hypot(local.X, local.Y);
        if (label is SphereFaceLabel)
            return Math.Atan2(local.Z, radius);
        if (label is not TorusFaceLabel torus)
            return local.Z;
        var angle = Math.Atan2(local.Z, radius - torus.MajorRadius) - torus.TubeStartRadians;
        return angle + Math.Round((near - angle) / Math.Tau) * Math.Tau;
    }

    private static bool TryRewriteRingSide(Brep body, BrepFace support, RingRail rail, BrepEdgeId? seam,
        BrepEdge sharp, BrepEdge replacement, bool reversed, ICurve3d sharpTrim, Func<BrepTrim, ICurve3d>? continueTrim,
        double tolerance, [NotNullWhen(true)] out RingSideEdit? edit)
    {
        edit = null;
        var loops = new Dictionary<BrepLoopId, BrepTrim[]>();
        foreach (var id in support.Loops)
        {
            var old = body.GetLoop(id);
            var trims = new BrepTrim[old.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = old.GetTrim(i);
                if (trim.Edge == rail.Use.Edge)
                    trim = trim with { ParameterCurve = sharpTrim, IsReversed = trim.IsReversed ^ reversed };
                else if (seam.HasValue && trim.Edge == seam)
                    trim = trim with { ParameterCurve = continueTrim!(trim) };
                if (trim.Edge is { } edge)
                {
                    var spatial = edge == rail.Use.Edge ? sharp : seam == edge ? replacement : body.GetEdge(edge);
                    if (!LiftMatches(support.Surface, trim.ParameterCurve, spatial, tolerance))
                        return false;
                }
                else if (trim.SingularVertex is { } vertex)
                {
                    if (vertex == rail.Vertex)
                        return false;
                    var point = body.GetVertex(vertex).Point;
                    var collapsed = new BrepEdge(new LineSegment3d(point, point), new(0, 1), vertex, vertex);
                    if (!LiftMatches(support.Surface, trim.ParameterCurve, collapsed, tolerance))
                        return false;
                }
                trims[i] = trim;
            }
            loops.Add(id, trims);
        }
        edit = new(support, loops, seam, replacement);
        return true;
    }

    private static bool LiftMatches(BSplineSurface surface, ICurve3d trim, BrepEdge edge, double tolerance)
    {
        var domain = surface.ActiveSurfaceBounds;
        foreach (var fraction in RingSamples)
        {
            var uv = AtFraction(trim, fraction);
            var clamped = domain.Clamp(new Point2d(uv.X, uv.Y));
            var expected = edge.Curve.Evaluate(edge.Interval.Evaluate(fraction));
            if (Math.Abs(clamped.X - uv.X) > 1e-13 * Math.Max(1, Math.Abs(uv.X)) ||
                Math.Abs(clamped.Y - uv.Y) > 1e-13 * Math.Max(1, Math.Abs(uv.Y)) ||
                surface.Evaluate(clamped.X, clamped.Y).OffsetFrom(expected).Length > tolerance)
                return false;
        }
        return true;
    }
}
