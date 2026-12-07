// Adapts the law-radius rail meeting in SolidCore's WR-300 variable round regression. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A linear radius law on an edge of a B-rep snapshot.</summary>
/// <param name="Edge">The edge ID in the input snapshot.</param>
/// <param name="StartRadius">The finite nonnegative radius at the edge's start vertex.</param>
/// <param name="EndRadius">The finite nonnegative radius at the edge's end vertex.</param>
public readonly record struct LinearRadiusEdge(BrepEdgeId Edge, double StartRadius, double EndRadius);

public static partial class ExactRoundBuilder
{
    /// <summary>Rounds straight edges using linear radius laws.</summary>
    /// <param name="body">A convex solid with two planar polygonal caps connected by planar quadrilaterals, or a box with one cylindrical corner round.</param>
    /// <param name="laws">Distinct source edges with endpoint radii in their own start-to-end order.</param>
    /// <param name="rounded">The closed solid with the shared junction curves, on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for the source planes, junctions, and trims.</param>
    /// <returns>False when the selection or its adjacent geometry is unsupported, or the rounds do not fit within tolerance.</returns>
    /// <remarks>Select edges of the same cap on a planar solid. A zero endpoint closes the round at the original vertex.
    /// On a pre-rounded box, select one straight edge ending at the cylindrical round and perpendicular to its axis,
    /// with positive endpoint radii. The law extends along the edge direction up to the new trim.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    /// <exception cref="ArgumentException">The selection is empty or duplicated, or a radius, edge ID, or tolerance is invalid.</exception>
    public static bool TryRoundEdgesWithLinearRadius(Brep body, ReadOnlySpan<LinearRadiusEdge> laws,
        [NotNullWhen(true)] out Brep? rounded, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(body);
        ValidateSplineRadiusTolerance(tolerance);
        if (laws.IsEmpty)
            throw new ArgumentException("Select at least one edge.", nameof(laws));
        var selected = new HashSet<BrepEdgeId>();
        var hasClearance = true;
        foreach (var law in laws)
        {
            if ((uint)law.Edge.Index >= (uint)body.Edges.Length || !selected.Add(law.Edge))
                throw new ArgumentException("Every edge must belong to the input snapshot and occur once.", nameof(laws));
            var low = Math.Min(law.StartRadius, law.EndRadius);
            var high = Math.Max(law.StartRadius, law.EndRadius);
            if (!(low >= 0 && double.IsFinite(high)))
                throw new ArgumentOutOfRangeException(nameof(laws), "Endpoint radii must be finite and nonnegative.");
            hasClearance &= high > tolerance && (low == 0 || low > tolerance);
        }
        rounded = null;
        if (!hasClearance)
            return false;
        try
        {
            if (!TryReadPerimeter(body, laws, selected, tolerance, out var perimeter))
                return laws.Length == 1 && laws[0].StartRadius > 0 && laws[0].EndRadius > 0 &&
                    TryRoundAtCylinder(body, laws[0], tolerance, out rounded);
            var result = BrepPrimitives.CreateLinearRoundPerimeter(perimeter);
            if (!result.IsManifoldSolid || result.Faces.Length != body.Faces.Length + laws.Length)
                return false;
            var firstPlanar = result.Faces.Length - perimeter.Planes.Length;
            for (var i = 0; i < perimeter.Planes.Length; i++)
                if (body.GetFace(perimeter.Planes[i].Id).MassAttribute is { } attribute)
                    result = result.WithFaceMassAttribute(new(firstPlanar + i), attribute);
            rounded = CopyRoundEdgeAndVertexMassAttributes(body, result, tolerance);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }

    private static bool TryReadPerimeter(Brep body, ReadOnlySpan<LinearRadiusEdge> laws, HashSet<BrepEdgeId> selection, double tolerance,
        [NotNullWhen(true)] out LinearRoundPerimeter? perimeter)
    {
        perimeter = null;
        if (!TryReadPerimeterPlanes(body, selection, tolerance, out var planes, out var top, out var lower, out var edges))
            return false;
        var corners = Array.ConvertAll(top, id => body.GetVertex(id).Point);
        var bottom = Array.ConvertAll(lower, id => body.GetVertex(id).Point);
        var count = corners.Length;
        var directions = new Vector3d[count];
        var widths = new double[count];
        for (var i = 0; i < directions.Length; i++)
        {
            var vector = corners[(i + 1) % count].OffsetFrom(corners[i]);
            widths[i] = vector.Length;
            directions[i] = vector.Divide(widths[i]);
        }
        var inward = planes[count].Inward;
        var rounds = new PerimeterEdgeRound?[count];
        foreach (var law in laws)
        {
            var edge = body.GetEdge(law.Edge);
            var index = Array.IndexOf(edges, law.Edge);
            var forward = edge.StartVertex == top[index];
            var start = forward ? law.StartRadius : law.EndRadius;
            var end = forward ? law.EndRadius : law.StartRadius;
            if (!TryCreatePerimeterBand(corners[index], corners[(index + 1) % count], directions[index], planes[index].Inward,
                    inward, planes[(index + count - 1) % count].Inward, planes[(index + 1) % count].Inward,
                    widths[index], start, end, tolerance, out var round))
                return false;
            foreach (var point in round.Band.Surface.ControlPoints)
                if (planes.Any(plane => plane.Distance(point) < -tolerance))
                    return false;
            rounds[index] = round;
        }
        for (var i = 0; i < count - 2; i++)
        for (var j = i + 2; j < count; j++)
            if ((j + 1) % count != i && rounds[i] is { } one && rounds[j] is { } two &&
                !RoundHullsAreSeparated(one.Band.Surface.ControlPoints, two.Band.Surface.ControlPoints, tolerance))
                return false;
        var joins = new PerimeterRoundJoin?[count];
        var scale = Math.Max(corners.Max(point => point.MaximumMagnitude), bottom.Max(point => point.MaximumMagnitude));
        var fitTolerance = tolerance - 256 * (Math.BitIncrement(1) - 1) * scale;
        if (!(fitTolerance > 0))
            return false;
        for (var i = 0; i < count; i++)
        {
            var previous = (i + count - 1) % count;
            if (rounds[previous] is not { } before || rounds[i] is not { } after)
                continue;
            var corn = corners[i];
            if (!new LinearRadiusJunctionFit(before, after, corn, fitTolerance).TryBuild(out var join))
                return false;
            joins[i] = join;
        }

        for (var i = 0; i < rounds.Length; i++)
        {
            if (rounds[i] is not { } round)
                continue;
            var start = joins[i]?.AfterTrim;
            var end = joins[(i + 1) % count]?.BeforeTrim;
            if (!HasPerimeterRun(round.Length, start, end, tolerance))
                return false;
        }
        perimeter = new(corners, bottom, planes, rounds, joins);
        return true;
    }

    private static bool HasPerimeterRun(double length, BSplineCurve? start, BSplineCurve? end, double tolerance)
    {
        var from = 0d;
        var to = 1d;
        if (start is not null)
            foreach (var point in start.ControlPoints)
                from = Math.Max(from, point.Y);
        if (end is not null)
            foreach (var point in end.ControlPoints)
                to = Math.Min(to, point.Y);
        return (to - from) * length > tolerance;
    }

    private static bool RoundHullsAreSeparated(ReadOnlySpan<Point3d> first, ReadOnlySpan<Point3d> second, double tolerance)
    {
        // Each removed strip lies inside the positive-weight control hull, which also
        // contains both sharp-edge endpoints. Test face normals and edge cross products.
        if (HasSeparatingFace(first, second, tolerance) || HasSeparatingFace(second, first, tolerance))
            return true;
        for (var i = 0; i < first.Length; i++)
        for (var j = i + 1; j < first.Length; j++)
        {
            var edge = first[j].OffsetFrom(first[i]);
            for (var k = 0; k < second.Length; k++)
            for (var l = k + 1; l < second.Length; l++)
                if (Separates(edge.Cross(second[l].OffsetFrom(second[k])), first, second, tolerance))
                    return true;
        }
        return false;

        static bool HasSeparatingFace(ReadOnlySpan<Point3d> a, ReadOnlySpan<Point3d> b, double gap)
        {
            for (var i = 0; i < a.Length; i++)
            for (var j = i + 1; j < a.Length; j++)
            for (var k = j + 1; k < a.Length; k++)
                if (Separates(a[j].OffsetFrom(a[i]).Cross(a[k].OffsetFrom(a[i])), a, b, gap))
                    return true;
            return false;
        }

        static bool Separates(Vector3d normal, ReadOnlySpan<Point3d> a, ReadOnlySpan<Point3d> b, double gap)
        {
            if (!normal.TryNormalizeDirection(out var direction))
                return false;
            var origin = a[0];
            var (aMin, aMax) = Range(a, origin, direction);
            var (bMin, bMax) = Range(b, origin, direction);
            return Math.Max(aMin - bMax, bMin - aMax) > gap;
        }

        static (double Min, double Max) Range(ReadOnlySpan<Point3d> points, Point3d origin, Vector3d normal)
        {
            var min = double.PositiveInfinity;
            var max = double.NegativeInfinity;
            foreach (var point in points)
            {
                var value = point.OffsetFrom(origin).Dot(normal);
                min = Math.Min(min, value);
                max = Math.Max(max, value);
            }
            return (min, max);
        }
    }
}

internal readonly record struct PerimeterEdgeRound(RoundBand Band, Point3d Origin, Vector3d Axis, Vector3d SideNormal, Vector3d TopNormal,
    double Length, double StartRadius, double EndRadius)
{
    public double StartSlope => (EndRadius - StartRadius) / Length;
    public double Cosine => SideNormal.Dot(TopNormal);
    public double Shape => (1 - Cosine) / (1 + Cosine);
}

internal readonly record struct PerimeterRoundJoin(BSplineCurve Edge, BSplineCurve BeforeTrim, BSplineCurve AfterTrim, int Wider);

internal readonly record struct PerimeterPlane(BrepFaceId Id, Frame3d Chart, Bounds2d Bounds)
{
    public Vector3d Inward => Chart.ZAxis.Scale(-1);
    public double Distance(Point3d point) => point.OffsetFrom(Chart.Origin).Dot(Inward);
}

internal sealed record LinearRoundPerimeter(Point3d[] Corners, Point3d[] Bottom, PerimeterPlane[] Planes,
    PerimeterEdgeRound?[] Rounds, PerimeterRoundJoin?[] Joins);
