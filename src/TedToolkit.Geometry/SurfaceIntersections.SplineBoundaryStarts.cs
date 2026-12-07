// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the boundary start ranking and common-side tests in intersect/surface_intersector/p1.rs.

namespace TedToolkit.Geometry;

internal enum SplineBoundaryStartKind { Crossing, TangentCurve, Coincidence }

internal readonly record struct SplineBoundaryStart(SurfaceIntersectionSample Sample, SplineBoundaryStartKind Kind, double Deviation);

public static partial class SurfaceIntersections
{
    internal static SplineBoundaryStart[] ClusterSplineBoundaryStarts(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second,
        Bounds2d secondDomain, ReadOnlySpan<SplineBoundaryStart> candidates, double tolerance, CancellationToken cancellationToken = default)
    {
        var selected = new List<SplineBoundaryStart>();
        foreach (var candidate in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (candidate.Kind == SplineBoundaryStartKind.Crossing)
            {
                selected.Add(candidate);
                continue;
            }
            var match = selected.FindIndex(start => start.Kind != SplineBoundaryStartKind.Crossing &&
                SameBoundaryCluster(first, firstDomain, second, secondDomain, start.Sample, candidate.Sample, tolerance));
            if (match < 0)
                selected.Add(candidate);
            else if (Rank(candidate) < Rank(selected[match]))
                selected[match] = candidate;
        }
        return selected.ToArray();
    }

    internal static bool IsTracedBoundaryStartConsumed(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second,
        Bounds2d secondDomain, SplineBoundaryStart candidate, IReadOnlyList<SurfaceIntersectionSample> tracedEnds, double tolerance)
    {
        if (candidate.Kind == SplineBoundaryStartKind.Crossing)
            return false;
        foreach (var end in tracedEnds)
            if (SameBoundaryCluster(first, firstDomain, second, secondDomain, end, candidate.Sample, tolerance))
                return true;
        return false;
    }

    private static bool SameBoundaryCluster(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second,
        Bounds2d secondDomain, SurfaceIntersectionSample a, SurfaceIntersectionSample b, double tolerance)
    {
        if (!CommonBoundarySide(firstDomain, a.FirstParameters, b.FirstParameters) ||
            !CommonBoundarySide(secondDomain, a.SecondParameters, b.SecondParameters))
            return false;
        if (a.FirstParameters == b.FirstParameters && a.SecondParameters == b.SecondParameters)
            return b.Point.OffsetFrom(a.Point).Length <= tolerance;
        var radius = 10 * Math.Sqrt(tolerance * (1 + Math.Max(a.Point.MaximumMagnitude, b.Point.MaximumMagnitude)));
        if (!b.Point.OffsetFrom(a.Point).TryGetLengthAndDirection(out var length, out var direction) ||
            !(length > AngularRoundoff * Math.Max(a.Point.MaximumMagnitude, b.Point.MaximumMagnitude) && length <= radius))
            return false;

        try
        {
            // Preserve different visits to the same point on a folded boundary. The interpolation
            // must follow the local paired charts and advance along the chord of this contact.
            var last = 0d;
            for (var i = 1; i < 4; i++)
            {
                var t = i / 4d;
                var p = first.Evaluate(double.Lerp(a.FirstParameters.X, b.FirstParameters.X, t),
                    double.Lerp(a.FirstParameters.Y, b.FirstParameters.Y, t));
                var q = second.Evaluate(double.Lerp(a.SecondParameters.X, b.SecondParameters.X, t),
                    double.Lerp(a.SecondParameters.Y, b.SecondParameters.Y, t));
                var offset = p.OffsetFrom(a.Point);
                var along = offset.Dot(direction);
                if (!(p.OffsetFrom(q).Length <= tolerance && offset.Length <= radius && last < along && along < length))
                    return false;
                last = along;
            }
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static double Rank(SplineBoundaryStart start) =>
        (start.Kind == SplineBoundaryStartKind.TangentCurve ? 0 : 1) + Math.Min(start.Deviation, .5);

    private static bool CommonBoundarySide(Bounds2d domain, Point2d a, Point2d b) =>
        CommonEnd(domain.U, a.X, b.X) || CommonEnd(domain.V, a.Y, b.Y);

    private static bool CommonEnd(ParameterInterval range, double a, double b)
    {
        var margin = AngularRoundoff * Math.Max(range.Length, range.MaximumMagnitude);
        return Math.Abs(a - range.Min) <= margin && Math.Abs(b - range.Min) <= margin ||
            Math.Abs(a - range.Max) <= margin && Math.Abs(b - range.Max) <= margin;
    }
}
