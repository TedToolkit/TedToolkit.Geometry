namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static Brep CreateSplineStripSheet(BSplineSurface surface, IBrepFaceLabel? label)
    {
        var (u0, u1) = surface.DomainU;
        var (v0, v1) = surface.DomainV;
        var closed = SplineClosure.GetClosedAxes(surface).U;
        var startTip = IsTip(u0, SplineKnotSide.Right);
        var endTip = IsTip(u1, SplineKnotSide.Left);
        if (!closed && !startTip && !endTip)
            return CreateRectangularSplineSheet(surface, label);

        var boundary = new SolidBoundary();
        var a = boundary.AddVertex(surface.Evaluate(u0, v0));
        var d = startTip ? a : boundary.AddVertex(surface.Evaluate(u0, v1));
        var b = closed ? a : boundary.AddVertex(surface.Evaluate(u1, v0));
        var c = closed ? d : endTip ? b : boundary.AddVertex(surface.Evaluate(u1, v1));
        var firstRail = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v0), a, b);
        var secondRail = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(v1), d, c);
        var firstEnd = startTip ? (BrepEdgeId?)null : boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u0), a, d);
        var secondEnd = closed ? firstEnd : endTip ? (BrepEdgeId?)null : boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u1), b, c);

        Point3d uvA = new(u0, v0, 0), uvB = new(u1, v0, 0), uvC = new(u1, v1, 0), uvD = new(u0, v1, 0);
        var start = firstEnd is { } left ? Use(left, uvA, uvD, true) : Singularity(a, uvD, uvA);
        var end = secondEnd is { } right ? Use(right, uvB, uvC, false) : Singularity(b, uvB, uvC);
        boundary.AddTrimmedFace(surface, [Use(firstRail, uvA, uvB, false), end, Use(secondRail, uvD, uvC, true), start], label);
        return boundary.Build(closed: false);

        bool IsTip(double u, SplineKnotSide side) =>
            surface.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, u, out var collapsed, fixedSide: side) && collapsed;

        BrepTrim Use(BrepEdgeId edge, Point3d from, Point3d to, bool reversed) =>
            new(edge, null, reversed, new LineSegment3d(from, to).ToBSplineCurve().Reparameterize(boundary.GetEdge(edge).Interval));

        static BrepTrim Singularity(BrepVertexId vertex, Point3d from, Point3d to) =>
            new(null, vertex, false, new LineSegment3d(from, to));
    }
}
