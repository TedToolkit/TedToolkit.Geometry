// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts move_contacts_to_curve_ends and crosses_a_range in curve/curve/p8.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal SplineCurveIntersection[] MoveContactsToCurveEnds(BSplineCurve other, ParameterInterval firstDomain,
        ParameterInterval secondDomain, SplineCurveIntersection[] points, ReadOnlySpan<SplineCurveOverlap> ranges, double tolerance,
        List<SplineCurveOverlap>? clippedTangencyRanges = null)
    {
        // A private output array is supplied by the intersection search. Keep its sorted order
        // until all exact duplicate checks have seen the original or already moved hits.
        HashSet<int>? duplicates = null;
        var moved = false;
        for (var i = 0; i < points.Length; i++)
        {
            var hit = points[i];
            // A short tolerance corridor can lead from a genuine interior crossing to
            // a nearby endpoint, especially at a closed seam. Keep the transverse event.
            if (hit.Contact.Kind == CurveIntersectionContactKind.Crossing && !hit.Contact.IsTolerant &&
                CrossesInterior(this, firstDomain, hit.FirstParameter) && CrossesInterior(other, secondDomain, hit.SecondParameter))
                continue;
            if (!TryMoveContact(this, firstDomain, other, secondDomain, hit, ranges, tolerance, swapped: false, out var atEnd) &&
                !TryMoveContact(other, secondDomain, this, firstDomain, hit, ranges, tolerance, swapped: true, out atEnd))
                continue;

            if (clippedTangencyRanges is not null && TryReadClippedTangencyRange(other, hit, atEnd, tolerance, out var clippedRange))
            {
                if (!clippedTangencyRanges.Contains(clippedRange))
                    clippedTangencyRanges.Add(clippedRange);
                (duplicates ??= []).Add(i);
            }
            else if (AlreadyNamed(atEnd, points, i, ranges, duplicates))
                (duplicates ??= []).Add(i);
            else
                points[i] = atEnd;
            moved = true;
        }

        return moved
            ? points.Where((_, index) => duplicates?.Contains(index) != true)
                .OrderBy(hit => hit.FirstParameter).ThenBy(hit => hit.SecondParameter).ToArray()
            : points;
    }

    private bool TryReadClippedTangencyRange(BSplineCurve other, SplineCurveIntersection touch,
        SplineCurveIntersection endpoint, double tolerance, out SplineCurveOverlap range)
    {
        range = default;
        // The endpoint is within tolerance and the interior tangent is an exact
        // meeting. A certified path between them is the one-sided tolerance range.
        if (touch.Contact.Kind is not (CurveIntersectionContactKind.Tangent or CurveIntersectionContactKind.OsculatingCoincidence) ||
            touch.Contact.IsTolerant || !endpoint.Contact.IsTolerant ||
            endpoint.FirstParameter == touch.FirstParameter || endpoint.SecondParameter == touch.SecondParameter)
            return false;
        var first = new ParameterInterval(endpoint.FirstParameter, touch.FirstParameter);
        var second = new ParameterInterval(endpoint.SecondParameter, touch.SecondParameter);
        if (!this.CanCertifyIsolatedTouch(first, other, second, (touch.FirstParameter, touch.SecondParameter), tolerance))
            return false;
        var increasing = endpoint.FirstParameter < touch.FirstParameter;
        range = new(first, increasing ? endpoint.SecondParameter : touch.SecondParameter,
            increasing ? touch.SecondParameter : endpoint.SecondParameter, tolerance);
        return true;
    }

    private static bool CrossesInterior(BSplineCurve curve, ParameterInterval domain, double parameter) =>
        domain.Min < parameter && parameter < domain.Max &&
        SplineBasis.ReadKnotMultiplicity(curve.Knots, parameter) < curve.Degree;

    private static bool TryMoveContact(BSplineCurve endCurve, ParameterInterval endDomain,
        BSplineCurve dropCurve, ParameterInterval dropDomain, SplineCurveIntersection hit,
        ReadOnlySpan<SplineCurveOverlap> ranges, double tolerance, bool swapped, out SplineCurveIntersection moved)
    {
        moved = default;
        var currentEnd = swapped ? hit.SecondParameter : hit.FirstParameter;
        var currentDrop = swapped ? hit.FirstParameter : hit.SecondParameter;
        Span<double> ends = [endDomain.Min, endDomain.Max];
        for (var i = 0; i < ends.Length; i++)
        {
            var end = ends[i];
            if (end == currentEnd)
                continue;
            var endSide = i == 0 ? SplineKnotSide.Right : SplineKnotSide.Left;
            try
            {
                var endPoint = endCurve.Evaluate(end, endSide);
                var drop = dropCurve.DropPoint(endPoint, new(InitialParameter: currentDrop), dropDomain).Solution;
                if (drop is not { } foot || !(foot.Distance <= tolerance))
                    continue;
                var dropParameter = foot.Parameters.Min;
                if (CrossesOverlap(ranges, currentEnd, end, currentDrop, dropParameter, swapped) ||
                    !endCurve.CanCertifyPairedPath((currentEnd, end), dropCurve, (currentDrop, dropParameter), tolerance))
                    continue;

                var dropSide = dropParameter == dropDomain.Max ? SplineKnotSide.Left : foot.Side;
                var a = endCurve.EvaluateJet(end, endSide);
                var b = dropCurve.EvaluateJet(dropParameter, dropSide);
                var distance = a.Position.OffsetFrom(b.Position).Length;
                if (!(distance <= tolerance) ||
                    !CurveIntersectionContact.TryClassify(swapped ? b : a, swapped ? a : b, tolerance, out var contact))
                    continue;
                moved = swapped
                    ? new(dropParameter, end, dropSide, endSide, b.Position, a.Position, distance, contact)
                    : new(end, dropParameter, endSide, dropSide, a.Position, b.Position, distance, contact);
                return true;
            }
            catch (ArithmeticException)
            {
                // This pass refines an existing contact. An unresolved endpoint leaves it in place.
            }
        }
        return false;
    }

    private static bool AlreadyNamed(SplineCurveIntersection hit, ReadOnlySpan<SplineCurveIntersection> points, int current,
        ReadOnlySpan<SplineCurveOverlap> ranges, HashSet<int>? duplicates)
    {
        for (var i = 0; i < points.Length; i++)
        {
            if (i != current && duplicates?.Contains(i) != true &&
                points[i].FirstParameter == hit.FirstParameter && points[i].SecondParameter == hit.SecondParameter)
                return true;
        }
        foreach (var range in ranges)
        {
            if (range.FirstParameters.Min == hit.FirstParameter && range.SecondStartParameter == hit.SecondParameter ||
                range.FirstParameters.Max == hit.FirstParameter && range.SecondEndParameter == hit.SecondParameter)
                return true;
        }
        return false;
    }

    private static bool CrossesOverlap(ReadOnlySpan<SplineCurveOverlap> ranges, double fromEnd, double toEnd,
        double fromDrop, double toDrop, bool swapped)
    {
        foreach (var range in ranges)
        {
            var first = range.FirstParameters;
            var second = new ParameterInterval(range.SecondStartParameter, range.SecondEndParameter);
            if (MeetsInterior(fromEnd, toEnd, swapped ? second : first) ||
                MeetsInterior(fromDrop, toDrop, swapped ? first : second))
                return true;
        }
        return false;

        static bool MeetsInterior(double start, double end, ParameterInterval interval)
        {
            var padding = Line3d.EffectiveZero * (1 + Math.Max(Math.Abs(start), Math.Abs(end)));
            return !(interval.Max <= Math.Min(start, end) + padding || interval.Min >= Math.Max(start, end) - padding);
        }
    }
}
