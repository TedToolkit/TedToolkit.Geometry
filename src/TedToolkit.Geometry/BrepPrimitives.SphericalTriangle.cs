namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private static bool TryReadSphericalTriangleOrientation(BSplineSurface surface, Point3d center, out bool inward)
    {
        inward = false;
        var (point, du, dv) = surface.EvaluateWithDerivatives(.5, .5);
        if (!du.TryNormalizeDirection(out var tangentU) || !dv.TryNormalizeDirection(out var tangentV) ||
            !point.OffsetFrom(center).TryNormalizeDirection(out var radial))
            return false;
        var direction = tangentU.Cross(tangentV).Dot(radial);
        inward = direction < 0;
        return direction != 0;
    }

    internal static Brep CreateSphericalTriangleSheet(BSplineSurface surface, BallPatchLabel label, bool poleAtEnd)
    {
        var boundary = new SolidBoundary();
        var railV = poleAtEnd ? 0d : 1d;
        var poleV = 1 - railV;
        var pole = boundary.AddVertex(surface.Evaluate(0, poleV));
        var start = boundary.AddVertex(surface.Evaluate(0, railV));
        var end = boundary.AddVertex(surface.Evaluate(1, railV));
        AddSphericalTriangleFace(boundary, surface, label, pole, start, end, poleAtEnd);
        return boundary.Build(closed: false);
    }

    private static (BrepEdgeId First, BrepEdgeId Last, BrepEdgeId Opposite) AddSphericalTriangleFace(
        SolidBoundary boundary, BSplineSurface surface, BallPatchLabel label,
        BrepVertexId pole, BrepVertexId start, BrepVertexId end, bool poleAtEnd,
        Dictionary<BrepVertexId, BrepEdgeId>? radialEdges = null)
    {
        var railV = poleAtEnd ? 0d : 1d;
        var firstSection = Section(0, start);
        var lastSection = Section(1, end);
        var contact = boundary.AddSplineEdge(surface.CreateIsoCurveAtV(railV), start, end);
        Point3d a = new(0, 0, 0), b = new(1, 0, 0), c = new(1, 1, 0), d = new(0, 1, 0);
        var bottom = poleAtEnd ? new BrepTrim(contact, null, false, new LineSegment3d(a, b))
            : new(null, pole, false, new LineSegment3d(a, b));
        var top = poleAtEnd ? new BrepTrim(null, pole, false, new LineSegment3d(c, d))
            : new(contact, null, true, new LineSegment3d(d, c));
        boundary.AddTrimmedFace(surface,
            [bottom, new(lastSection, null, false, new LineSegment3d(b, c)), top, new(firstSection, null, true, new LineSegment3d(a, d))],
            label);
        return (firstSection, lastSection, contact);

        BrepEdgeId Section(double u, BrepVertexId contactVertex)
        {
            if (radialEdges is not null && radialEdges.TryGetValue(contactVertex, out var shared))
                return shared;
            var section = boundary.AddSplineEdge(surface.CreateIsoCurveAtU(u), poleAtEnd ? contactVertex : pole,
                poleAtEnd ? pole : contactVertex);
            radialEdges?.Add(contactVertex, section);
            return section;
        }
    }
}
