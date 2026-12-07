// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts candidate selection in SolidCore's blend/fillet_geom/p2.rs::srf_srf_intersection.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Specifies which path to retain from a surface intersection.</summary>
/// <param name="Start">An optional spatial start contact.</param>
/// <param name="End">An optional spatial end contact.</param>
/// <param name="StartDirection">An optional leaving tangent at the start contact.</param>
/// <param name="ReferencePoint">An optional spatial pick used when neither contact is supplied.</param>
/// <param name="DirectionToleranceRadians">The permitted tangent angle. Null uses 0.1 radians.</param>
public readonly record struct SurfaceSectionSelection(Point3d? Start = null, Point3d? End = null,
    Vector3d? StartDirection = null, Point3d? ReferencePoint = null, double? DirectionToleranceRadians = null);

/// <summary>An oriented path extracted from a bounded surface intersection.</summary>
public sealed class SplineSurfaceIntersectionPath
{
    private readonly SplineSurfaceIntersectionCurve[] _pieces;

    internal SplineSurfaceIntersectionPath(SplineSurfaceIntersectionCurve[] pieces, double length)
    {
        _pieces = pieces;
        Length = length;
    }

    /// <summary>Gets the section pieces in travel order, each with two synchronized UV curves.</summary>
    /// <remarks>A path crossing the closure of a section can have two pieces. Each retains its
    /// own parameter interval, including its original chart coordinates on either side of a seam.</remarks>
    public ReadOnlySpan<SplineSurfaceIntersectionCurve> Pieces => _pieces;

    /// <summary>Gets the model-space length of the selected path.</summary>
    public double Length { get; }
}

public sealed partial class SplineSurfaceIntersection
{
    /// <summary>Selects a positive-length path from the intersection curves and trims it to the supplied contacts.</summary>
    /// <param name="selection">The spatial contacts, optional true leaving tangent, or independent reference point.</param>
    /// <param name="path">The selected oriented section and its two UV traces on success.</param>
    /// <param name="tolerance">The finite positive model-space contact and closure tolerance.</param>
    /// <param name="cancellationToken">Cancels between candidate searches.</param>
    /// <returns>True when a section meets the supplied constraints. The longest eligible path is selected
    /// unless a reference point is supplied, in which case the nearest eligible section is selected.</returns>
    /// <remarks>Overlapping region boundaries are excluded. At a closed section the leaving direction can select the
    /// path through the closure. A start contact alone selects a whole section, or trims it to that start when a
    /// direction is supplied. An end contact alone retains the path from the section's original start.
    /// Contacts and the reference point are measured in model space.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or direction angle is invalid.</exception>
    /// <exception cref="ArgumentException">A point, direction, or combination of selection inputs is invalid.</exception>
    /// <exception cref="ArithmeticException">The curve drop, extraction, or length cannot be resolved.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TrySelectPath(SurfaceSectionSelection selection, [NotNullWhen(true)] out SplineSurfaceIntersectionPath? path,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var angle = selection.DirectionToleranceRadians ?? .1;
        if (!(angle > 0 && angle < Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(selection));
        var (start, end, direction, reference, _) = selection;
        if (start is { IsFinite: false } || end is { IsFinite: false } || reference is { IsFinite: false } ||
            reference.HasValue && (start.HasValue || end.HasValue))
            throw new ArgumentException("Use finite contacts or a separate finite reference point.", nameof(selection));
        var heading = default(Vector3d);
        if (direction is { } tangent && (!start.HasValue || !tangent.TryNormalizeDirection(out heading)))
            throw new ArgumentException("A leaving direction requires a start contact and a finite nonzero vector.", nameof(selection));

        cancellationToken.ThrowIfCancellationRequested();
        path = null;
        var bestLength = 0d;
        var bestDistance = double.PositiveInfinity;
        SplineSurfaceIntersectionCurve? best = null;
        SectionWindow window = default;
        var cosine = Math.Cos(angle);
        foreach (var item in _curves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (item.Kind == SplineSectionKind.CoincidentBoundary ||
                !TrySelectWindow(item.Curve, start, end, heading, cosine, tolerance, out var candidate))
                continue;
            var length = item.Curve.GetArcLength(candidate.First);
            if (candidate.Second is { } continuation)
                length += item.Curve.GetArcLength(continuation);
            var distance = reference is { } pick
                ? item.Curve.DropPoint(pick).Solution?.Distance ?? double.PositiveInfinity
                : double.PositiveInfinity;
            if (!double.IsFinite(length) || !(length > 0) ||
                distance > bestDistance || distance == bestDistance && length <= bestLength)
                continue;
            (best, window, bestLength, bestDistance) = (item, candidate, length, distance);
        }
        if (best is null)
            return false;
        var piece = SliceSection(best, window.First, window.Reverse);
        path = new(window.Second is { } tail ? [piece, SliceSection(best, tail, window.Reverse)] : [piece], bestLength);
        return true;
    }

    private readonly record struct SectionWindow(ParameterInterval First, bool Reverse, ParameterInterval? Second = null);

    private static bool TrySelectWindow(BSplineCurve curve, Point3d? start, Point3d? end, Vector3d heading,
        double cosine, double tolerance, out SectionWindow window)
    {
        window = default;
        var domain = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var first = curve.Evaluate(domain.Min);
        var last = curve.Evaluate(domain.Max);
        if (!TryLocate(start, domain.Min, out var from) || !TryLocate(end, domain.Max, out var to))
            return false;

        if (start.HasValue && !end.HasValue && heading == default)
        {
            window = new(domain, false);
            return true;
        }
        if (TrySpan(from, to, out window))
            return true;
        if (heading == default)
            return false;

        var closed = first.OffsetFrom(last).Length <= tolerance;
        var altStart = closed && (from == domain.Min || from == domain.Max) ? OtherEnd(from) : from;
        if (!end.HasValue)
            return TrySpan(from, domain.Min, out window) || TrySpan(altStart, domain.Max, out window) ||
                TrySpan(altStart, domain.Min, out window);
        if (!closed)
            return false;
        var altEnd = to == domain.Min || to == domain.Max ? OtherEnd(to) : to;
        if (TrySpan(altStart, to, out window) || TrySpan(from, altEnd, out window) || TrySpan(altStart, altEnd, out window))
            return true;
        if (from == domain.Min || from == domain.Max || to == domain.Min || to == domain.Max || from == to)
            return false;
        var reverse = from < to;
        if (!LeavesAlong(from, reverse))
            return false;
        window = reverse
            ? new(new(domain.Min, from), true, new(to, domain.Max))
            : new(new(from, domain.Max), false, new(domain.Min, to));
        return true;

        double OtherEnd(double parameter) => parameter == domain.Min ? domain.Max : domain.Min;

        bool TryLocate(Point3d? point, double fallback, out double parameter)
        {
            parameter = fallback;
            if (point is not { } p)
                return true;
            if (first.OffsetFrom(p).Length <= tolerance)
            {
                parameter = domain.Min;
                return true;
            }
            if (last.OffsetFrom(p).Length <= tolerance)
            {
                parameter = domain.Max;
                return true;
            }
            var dropped = curve.DropPoint(p, new(CurvePointQuery.Intersect, tolerance), domain).Solution;
            if (dropped is not { } hit || hit.Distance > tolerance)
                return false;
            parameter = hit.Parameters.Min;
            return true;
        }

        bool TrySpan(double a, double b, out SectionWindow span)
        {
            span = new(new(a, b), a > b);
            return a != b && LeavesAlong(a, span.Reverse);
        }

        bool LeavesAlong(double at, bool reversed)
        {
            if (heading == default)
                return true;
            var derivative = curve.EvaluateWithDerivative(at, reversed ? SplineKnotSide.Left : SplineKnotSide.Right).Derivative;
            return derivative.TryNormalizeDirection(out var unit) && unit.Dot(heading) * (reversed ? -1 : 1) >= cosine;
        }
    }

    internal static SplineSurfaceIntersectionCurve SliceSection(SplineSurfaceIntersectionCurve source, ParameterInterval interval, bool reverse)
    {
        return source with
        {
            Curve = Cut(source.Curve),
            FirstParameters = Cut(source.FirstParameters),
            SecondParameters = Cut(source.SecondParameters),
        };

        BSplineCurve Cut(BSplineCurve spline)
        {
            var piece = interval.Min == spline.DomainStart && interval.Max == spline.DomainEnd ? spline : spline.Extract(interval);
            return reverse ? piece.Reverse() : piece;
        }
    }
}
