// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the plane properties of SmCurve::GlobalPropertyAnalysis and SmCurve::CutWithPlane in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Identifies a curve region relative to an oriented plane.</summary>
public enum CurvePlaneSide
{
    /// <summary>The region lies on the side opposite the plane normal.</summary>
    Negative = -1,

    /// <summary>The region lies on the plane within the coplanarity tolerance.</summary>
    Coplanar = 0,

    /// <summary>The region lies on the side of the plane normal.</summary>
    Positive = 1,
}

/// <summary>A spline point or parameter range in contact with a plane.</summary>
/// <param name="Parameters">The source parameter or closed coplanar interval.</param>
/// <param name="Point">The spatial position at the first parameter.</param>
/// <param name="Side">The evaluation side at the first parameter.</param>
public readonly record struct CurvePlaneIntersection(ParameterInterval Parameters, Point3d Point, SplineKnotSide Side)
{
    /// <summary>Gets whether the intersection describes a coplanar interval.</summary>
    public bool IsRange => Parameters.Length > 0;
}

/// <summary>A portion of the spline classified relative to an oriented plane.</summary>
/// <param name="Parameters">The source parameter interval, with boundary contacts included.</param>
/// <param name="Side">The side occupied by the region's interior.</param>
public readonly record struct CurvePlaneRegion(ParameterInterval Parameters, CurvePlaneSide Side);

public sealed partial class BSplineCurve
{
    /// <summary>Finds crossings, isolated contacts, and coplanar intervals with a plane.</summary>
    /// <param name="plane">The finite plane. Its nonzero normal is normalized before use.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the entire domain.</param>
    /// <param name="coplanarTolerance">A nonnegative model-space tolerance for accepting a whole Bézier span as coplanar.</param>
    /// <returns>Contacts in parameter order, preserving distinct spatial limits at a knot.</returns>
    /// <remarks>A singleton search uses the right limit at an interior knot and the in-domain limit at a natural endpoint.</remarks>
    /// <exception cref="ArgumentException">The plane origin or normal is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The plane heights or spline refinement exceed the available precision.</exception>
    public CurvePlaneIntersection[] IntersectPlane(Plane3d plane, ParameterInterval? interval = null, double coplanarTolerance = 0) =>
        AnalyzePlane(plane, interval, coplanarTolerance).Intersections.ToArray();

    /// <summary>Partitions the spline into negative, coplanar, and positive regions of a plane.</summary>
    /// <param name="plane">The finite plane. Its nonzero normal is normalized before use.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the entire domain.</param>
    /// <param name="coplanarTolerance">A nonnegative model-space tolerance for accepting a whole Bézier span as coplanar.</param>
    /// <returns>Regions ordered by parameter. Consecutive regions can share a boundary contact.</returns>
    /// <remarks>Isolated contacts and spatial breaks separate adjacent regions. An atomic domain uses the active one-sided position.</remarks>
    /// <exception cref="ArgumentException">The plane origin or normal is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The plane heights or spline refinement exceed the available precision.</exception>
    public CurvePlaneRegion[] ClassifyAgainstPlane(Plane3d plane, ParameterInterval? interval = null, double coplanarTolerance = 0) =>
        AnalyzePlane(plane, interval, coplanarTolerance).Regions.ToArray();

    /// <summary>Extracts spline pieces whose interiors lie on the positive side of the plane.</summary>
    /// <param name="plane">The finite plane. Its nonzero normal is normalized before use.</param>
    /// <param name="interval">A closed subinterval of the active spline domain, or null for the entire domain.</param>
    /// <param name="coplanarTolerance">A nonnegative model-space tolerance for accepting a whole Bézier span as coplanar.</param>
    /// <returns>Positive-length pieces in source parameter order with their boundary contacts retained.</returns>
    /// <exception cref="ArgumentException">The plane origin or normal is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The interval or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The plane heights or spline refinement exceed the available precision.</exception>
    public BSplineCurve[] CutWithPlane(Plane3d plane, ParameterInterval? interval = null, double coplanarTolerance = 0) =>
        AnalyzePlane(plane, interval, coplanarTolerance).Regions
            .Where(region => region.Side == CurvePlaneSide.Positive && region.Parameters.Length > 0)
            .Select(region => Extract(region.Parameters)).ToArray();

    internal (List<CurvePlaneIntersection> Intersections, List<CurvePlaneRegion> Regions) AnalyzePlane(
        Plane3d plane, ParameterInterval? interval, double coplanarTolerance, bool useSweepRailEndTolerance = false)
    {
        if (!plane.Origin.IsFinite || !plane.Normal.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite plane origin and nonzero normal are required.", nameof(plane));
        if (!(coplanarTolerance >= 0 && double.IsFinite(coplanarTolerance)))
            throw new ArgumentOutOfRangeException(nameof(coplanarTolerance));
        plane = new(plane.Origin, unit);
        var domain = AnalyticCurvePointQueries.ValidateSearch(this, plane.Origin, default, interval);
        var hits = new List<CurvePlaneIntersection>();
        var regions = new List<CurvePlaneRegion>();
        if (domain.Length == 0)
        {
            var side = domain.Min == DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            var position = Evaluate(domain.Min, side);
            var height = PlaneHeight(position, plane);
            var region = Math.Abs(height) <= coplanarTolerance ? CurvePlaneSide.Coplanar : (CurvePlaneSide)Math.Sign(height);
            if (region == CurvePlaneSide.Coplanar)
                hits.Add(new(domain, position, side));
            regions.Add(new(domain, region));
            return (hits, regions);
        }

        var source = RefinePointQuerySpans(domain);
        var coefficients = new double[Degree + 1];
        var work = new double[coefficients.Length];
        for (var i = Degree; i < source._controlPoints.Length; i++)
        {
            var min = source._knots[i];
            var max = source._knots[i + 1];
            if (min == max)
                continue;
            var first = i - Degree;
            var controls = source._controlPoints.AsSpan(first, Degree + 1);
            for (var j = 0; j < controls.Length; j++)
            {
                var atRailEnd = j == 0 && min == DomainStart || j == Degree && max == DomainEnd;
                coefficients[j] = useSweepRailEndTolerance ? SweepRailHeight(controls[j], plane, atRailEnd) : PlaneHeight(controls[j], plane);
            }
            var heightScale = MaximumControlMagnitude(coefficients);
            if (heightScale <= coplanarTolerance)
            {
                AppendPlaneContact(min, max, SplineKnotSide.Right, hits);
                AppendPlaneRegion(min, max, CurvePlaneSide.Coplanar, startsAtContact: true, regions);
                continue;
            }

            ReadOnlySpan<double> weights = source._weights.Length == 0 ? [] : source._weights.AsSpan(first, Degree + 1);
            var scaledWeights = ScaleDirectedWeights(weights, controls.Length);
            var atStart = coefficients[0] == 0;
            var atEnd = coefficients[^1] == 0;
            for (var j = 0; j < coefficients.Length; j++)
                coefficients[j] = coefficients[j] / heightScale * scaledWeights[j];
            var zero = 8 * PointQueryRoundoff * MaximumControlMagnitude(coefficients);
            if (atStart)
                AppendPlaneContact(min, min, SplineKnotSide.Right, hits);
            var previous = min;
            var left = 0d;
            foreach (var root in IsolateBernsteinRoots(coefficients, zero, exactBoundaryZeros: true))
            {
                var parameter = min + root * (max - min);
                if (!(previous < parameter && parameter < max))
                    continue;

                AppendPlaneRegion(previous, parameter, SideBetween(left, root), previous != min || atStart, regions);
                AppendPlaneContact(parameter, parameter, SplineKnotSide.Right, hits);
                (previous, left) = (parameter, root);
            }
            AppendPlaneRegion(previous, max, SideBetween(left, 1), previous != min || atStart, regions);
            if (atEnd)
                AppendPlaneContact(max, max, SplineKnotSide.Left, hits);
        }
        return (hits, regions);

        CurvePlaneSide SideBetween(double left, double right)
        {
            var height = EvaluateBernstein(coefficients, left + (right - left) * .5, work);
            if (height == 0)
                height = EvaluateBernstein(coefficients, left + (right - left) * .25, work);
            return (CurvePlaneSide)Math.Sign(height);
        }
    }

    // A guide that ends on the plane to construction tolerance reaches this station.
    // The adjustment precedes root isolation so an endpoint cannot be counted twice.
    internal CurvePlaneIntersection FindSweepRailCrossing(Plane3d plane)
    {
        var contacts = AnalyzePlane(plane, null, 0, useSweepRailEndTolerance: true).Intersections;
        if (contacts.Count == 0 || contacts.Any(contact => contact.IsRange))
            throw new ArgumentException("A rail must cross the station plane at one isolated point.");
        var first = contacts[0];
        foreach (var contact in contacts)
            if (contact.Parameters.Min != first.Parameters.Min || contact.Point != first.Point)
                throw new ArgumentException("A rail crosses the station plane more than once.");
        if (DomainStart < first.Parameters.Min && first.Parameters.Min < DomainEnd)
        {
            var start = SweepRailHeight(Evaluate(DomainStart), plane, atEnd: true);
            var end = SweepRailHeight(Evaluate(DomainEnd, SplineKnotSide.Left), plane, atEnd: true);
            if (start != 0 && end != 0 && Math.Sign(start) == Math.Sign(end))
                throw new ArgumentException("A rail touches the station plane without crossing it.");
        }
        return first;
    }

    private static double SweepRailHeight(Point3d point, Plane3d plane, bool atEnd)
    {
        var height = PlaneHeight(point, plane);
        var origin = plane.Origin;
        var normal = plane.Normal;
        var magnitude = (Math.Abs(point.X) + Math.Abs(origin.X)) * Math.Abs(normal.X) +
            (Math.Abs(point.Y) + Math.Abs(origin.Y)) * Math.Abs(normal.Y) +
            (Math.Abs(point.Z) + Math.Abs(origin.Z)) * Math.Abs(normal.Z);
        var rounding = 6 * PointQueryRoundoff * magnitude;
        if (Math.Abs(height) <= rounding || atEnd && Math.Abs(height) <= 1e-9 * (1 + point.OffsetFrom(default).Length))
            return 0;
        return height;
    }

    internal CurvePlaneIntersection[] FindPlaneNearContacts(Plane3d plane, ParameterInterval range, double tolerance, double roundoff)
    {
        var refined = RefinePointQuerySpans(range);
        var contacts = new List<CurvePlaneIntersection>();
        for (var i = Degree; i < refined.ControlPoints.Length; i++)
        {
            var min = refined.Knots[i];
            var max = refined.Knots[i + 1];
            if (min == max)
                continue;
            var span = refined.ControlPoints.Slice(i - Degree, Degree + 1);
            ReadOnlySpan<double> weights = refined.Weights.IsEmpty ? [] : refined.Weights.Slice(i - Degree, Degree + 1);
            var projectiveWeights = ScaleDirectedWeights(weights, span.Length);
            var heights = new double[span.Length];
            for (var j = 0; j < heights.Length; j++)
                heights[j] = PlaneHeight(span[j], plane);
            if (heights.Min() > tolerance || heights.Max() < -tolerance)
                continue;
            var scale = MaximumControlMagnitude(heights);
            if (scale <= tolerance)
                continue;
            for (var j = 0; j < heights.Length; j++)
                heights[j] = heights[j] / scale * projectiveWeights[j];
            var sites = DirectedStationaryParameters(min, max, heights, projectiveWeights, weights.IsEmpty).ToArray();
            for (var j = 0; j < sites.Length; j++)
            {
                var t = sites[j];
                var side = t == max ? SplineKnotSide.Left : SplineKnotSide.Right;
                var point = Evaluate(t, side);
                var height = PlaneHeight(point, plane);
                var distance = Math.Abs(height);
                if (distance <= roundoff || distance > tolerance)
                    continue;
                if ((j > 0 && Math.Abs(PlaneHeight(Evaluate(double.Lerp(t, sites[j - 1], .01)), plane)) < distance) ||
                    (j + 1 < sites.Length && Math.Abs(PlaneHeight(Evaluate(double.Lerp(t, sites[j + 1], .01)), plane)) < distance))
                    continue;
                if ((t == min && t != range.Min && !HasPointQueryBreak(t) && IsDescendingAcross(t, height, SplineKnotSide.Left, false)) ||
                    (t == max && t != range.Max && !HasPointQueryBreak(t) && IsDescendingAcross(t, height, SplineKnotSide.Right, true)))
                    continue;
                contacts.Add(new(new(t), point, side));
            }
        }
        return contacts.ToArray();

        bool IsDescendingAcross(double parameter, double height, SplineKnotSide side, bool increasing)
        {
            var (_, derivative) = EvaluateWithDerivative(parameter, side);
            if (!derivative.TryNormalizeDirection(out var direction))
                return false;
            return direction.Dot(plane.Normal) * Math.Sign(height) * (increasing ? 1 : -1) < -1e-12;
        }
    }

    private static double PlaneHeight(Point3d point, Plane3d plane)
    {
        var x = PlaneComponent(point.X, plane.Origin.X, plane.Normal.X);
        var y = PlaneComponent(point.Y, plane.Origin.Y, plane.Normal.Y);
        var z = PlaneComponent(point.Z, plane.Origin.Z, plane.Normal.Z);
        var max = Math.Max(Math.Abs(x), Math.Max(Math.Abs(y), Math.Abs(z)));
        if (!double.IsFinite(max))
            throw new ArithmeticException("The plane height exceeds the finite coordinate range.");
        if (x == -y)
            return z;
        if (x == -z)
            return y;
        if (y == -z)
            return x;

        // Keep a small height after cancellation between components of a large tangential displacement.
        var shift = max > double.MaxValue / 4 ? -2 : 0;
        x = Math.ScaleB(x, shift);
        y = Math.ScaleB(y, shift);
        z = Math.ScaleB(z, shift);
        var partial = x + y;
        var roundedY = partial - x;
        var remainder = (x - (partial - roundedY)) + (y - roundedY);
        var height = Math.ScaleB((partial + z) + remainder, -shift);
        if (!double.IsFinite(height))
            throw new ArithmeticException("The plane height exceeds the finite coordinate range.");
        return height;
    }

    private static double PlaneComponent(double coordinate, double origin, double normal)
    {
        if (normal == 0)
            return 0;
        var gap = coordinate - origin;
        return double.IsFinite(gap) ? gap * normal : coordinate * normal - origin * normal;
    }

    private void AppendPlaneContact(double start, double end, SplineKnotSide side, List<CurvePlaneIntersection> hits)
    {
        var contact = new CurvePlaneIntersection(new(start, end), Evaluate(start, side), side);
        if (hits.Count > 0 && hits[^1].Parameters.Max == start && !HasPointQueryBreak(start))
        {
            var previous = hits[^1];
            hits[^1] = previous.IsRange ? previous with { Parameters = new(previous.Parameters.Min, end) } : contact;
            return;
        }
        hits.Add(contact);
    }

    private void AppendPlaneRegion(double start, double end, CurvePlaneSide side, bool startsAtContact, List<CurvePlaneRegion> regions)
    {
        if (regions.Count > 0 && regions[^1] is var previous && previous.Side == side &&
            previous.Parameters.Max == start && (!startsAtContact || side == CurvePlaneSide.Coplanar) && !HasPointQueryBreak(start))
        {
            regions[^1] = previous with { Parameters = new(previous.Parameters.Min, end) };
            return;
        }
        regions.Add(new(new(start, end), side));
    }
}
