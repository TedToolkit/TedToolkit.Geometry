// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts loft_to_point in solidcore-ops/src/sweep.rs and the certified tests in curve/path.rs.

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    /// <summary>Builds a pyramid with a planar polygon base and one triangular face per base segment.</summary>
    /// <param name="section">The straight segments of the base in traversal order.</param>
    /// <param name="apex">The finite point above or below the base plane.</param>
    /// <returns>A manifold solid with shared base and side edges.</returns>
    /// <remarks>Joins must agree within 1e-6 model units. The start of each segment supplies the corresponding corner.</remarks>
    /// <exception cref="ArgumentException">The section is not a closed planar polygon, or the apex is not proved outside its plane slab.</exception>
    /// <exception cref="ArithmeticException">A face cannot be represented at the available precision.</exception>
    public static Brep CreateLoftToPoint(ReadOnlySpan<LineSegment3d> section, Point3d apex)
    {
        const double joinTolerance = 1e-6;
        if (section.Length is < 3 or > 16_384)
            throw new ArgumentOutOfRangeException(nameof(section));
        if (!IsPortableLoftPoint(apex))
            throw new ArgumentOutOfRangeException(nameof(apex));

        var curves = new ICurve3d[section.Length];
        var points = new Point3d[section.Length];
        var origin = section[0].Start;
        for (var i = 0; i < section.Length; i++)
        {
            var segment = section[i];
            if (!IsPortableLoftPoint(segment.Start) || !IsPortableLoftPoint(segment.End) ||
                CertifiedGeometry.Distance(segment.Start, segment.End).Above(1e-9) != ToleranceVerdict.Yes)
                throw new ArgumentException("The base segments must be bounded and nondegenerate.", nameof(section));
            curves[i] = segment;
            points[i] = segment.Start;
        }
        if (SweepPathQueries.CompareClosedLoop(curves, joinTolerance) != ToleranceVerdict.Yes)
            throw new ArgumentException("The base must be one ordered closed loop.", nameof(section));
        if (!CurvePlanarity.TryGetPlane(curves, joinTolerance, out var certificate))
            throw new ArgumentException("The base must span one plane.", nameof(section));

        var normal = certificate.Plane.Normal;
        var height = apex.OffsetFrom(origin).Dot(normal);
        if (Math.Abs(height) <= certificate.MaximumDeviation ||
            CurvePlanarity.ComparePointOutsideProfileSlab(curves, apex, relativeTolerance: 1e-9) != ToleranceVerdict.Yes)
            throw new ArgumentException("The apex must be proved outside the base plane slab.", nameof(apex));

        var basePlane = LoftPolygonPlane(origin, height > 0 ? normal.Scale(-1) : normal);
        var uv = Array.ConvertAll(points, basePlane.GetParameters);
        var loop = new PlanarProfileLoop([.. Enumerable.Range(0, points.Length)
            .Select(i => new ProfileLine(uv[i], uv[(i + 1) % uv.Length]))]);
        var signedArea = loop.GetSignedArea();
        if (Math.Abs(signedArea.Value) <= signedArea.ErrorBound || !IsSimpleLoftPolygon(uv))
            throw new ArgumentException("The base must enclose a simple polygon.", nameof(section));
        if (signedArea.Value < 0)
            Array.Reverse(points);

        return BuildPolygonalPyramid(points, basePlane, apex);
    }

    private static Brep BuildPolygonalPyramid(Point3d[] points, PlanarSurface3d basePlane, Point3d apex)
    {
        var boundary = new SolidBoundary();
        var corners = Array.ConvertAll(points, point => boundary.AddVertex(point));
        var tip = boundary.AddVertex(apex);
        AddLoftPolygonFace(boundary, basePlane, points, corners);
        for (var i = 0; i < corners.Length; i++)
        {
            var j = (i + 1) % corners.Length;
            var side = points[i].OffsetFrom(points[j]).Cross(apex.OffsetFrom(points[j]));
            if (!side.TryNormalizeDirection(out var sideNormal))
                throw new ArithmeticException("A triangular loft face is degenerate.");
            AddLoftPolygonFace(boundary, LoftPolygonPlane(points[j], sideNormal), [points[j], points[i], apex], [corners[j], corners[i], tip]);
        }
        return boundary.Build();
    }

    private static bool IsPortableLoftPoint(Point3d point) =>
        Math.Abs(point.X) <= 1e9 && Math.Abs(point.Y) <= 1e9 && Math.Abs(point.Z) <= 1e9;

    private static PlanarSurface3d LoftPolygonPlane(Point3d origin, Vector3d normal)
    {
        var axes = Frame3d.FromPlane(normal, 0);
        return new(origin, axes.XAxis, axes.YAxis);
    }

    private static void AddLoftPolygonFace(SolidBoundary boundary, PlanarSurface3d plane, Point3d[] points, BrepVertexId[] vertices)
    {
        var uv = Array.ConvertAll(points, plane.GetParameters);
        var domain = Bounds2d.Empty;
        var edges = new BrepEdgeUse[vertices.Length];
        for (var i = 0; i < uv.Length; i++)
        {
            var j = (i + 1) % uv.Length;
            domain = domain.Include(uv[i]);
            edges[i] = boundary.LineUse(vertices[i], vertices[j], new(uv[i].X, uv[i].Y, 0), new(uv[j].X, uv[j].Y, 0));
        }
        boundary.AddPlanarFace(plane, domain, [edges]);
    }

    private static bool IsSimpleLoftPolygon(Point2d[] points)
    {
        if (points.Distinct().Count() != points.Length)
            return false;
        var edges = points.Select((point, i) => (Start: point, End: points[(i + 1) % points.Length], Index: i))
            .Select(edge => (edge.Start, edge.End, edge.Index, Bounds: Bounds2d.Empty.Include(edge.Start).Include(edge.End)))
            .OrderBy(edge => edge.Bounds.Min.X).ToArray();
        for (var i = 0; i < edges.Length; i++)
        {
            var a = edges[i];
            for (var j = i + 1; j < edges.Length && edges[j].Bounds.Min.X <= a.Bounds.Max.X; j++)
            {
                var b = edges[j];
                var gap = Math.Abs(a.Index - b.Index);
                if (gap is 1 || gap == points.Length - 1 || b.Bounds.Min.Y > a.Bounds.Max.Y || a.Bounds.Min.Y > b.Bounds.Max.Y)
                    continue;
                if (OppositeSides(a.Start, a.End, b.Start, b.End) && OppositeSides(b.Start, b.End, a.Start, a.End))
                    return false;
            }
        }
        return true;

        static bool OppositeSides(Point2d start, Point2d end, Point2d first, Point2d second)
        {
            var edge = end.OffsetFrom(start);
            var a = edge.Cross(first.OffsetFrom(start));
            var b = edge.Cross(second.OffsetFrom(start));
            return a <= 0 && b >= 0 || a >= 0 && b <= 0;
        }
    }
}
