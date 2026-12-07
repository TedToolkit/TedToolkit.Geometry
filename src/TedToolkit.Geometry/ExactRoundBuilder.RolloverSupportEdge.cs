// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts compute_support_edge in SolidCore's blend/fillet_solver/p1/rails.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The rebuilt rollover edge on two transition surfaces and its contact with a third.</summary>
/// <param name="Section">The oriented spatial edge and the two synchronized support trims.</param>
/// <param name="Interval">The modeled interval on the section, which can be a single parameter.</param>
/// <param name="EndParameters">The ending contact in the terminating surface's original chart.</param>
public sealed record RolloverSupportEdge(SplineSurfaceIntersectionCurve Section, ParameterInterval Interval, Point2d EndParameters);

public static partial class ExactRoundBuilder
{
    /// <summary>Rebuilds a support edge along two transition surfaces, from a known point to a terminating surface.</summary>
    /// <param name="first">The first transition surface over its active chart.</param>
    /// <param name="second">The second transition surface over its active chart.</param>
    /// <param name="terminatingSurface">The third surface on which the edge must end.</param>
    /// <param name="start">The processed start point in model space.</param>
    /// <param name="edge">The directed section and its terminating contact on success.</param>
    /// <param name="tolerance">The finite positive model-space allowance for intersection and projection.</param>
    /// <param name="cancellationToken">Cancels section selection and curve/surface contact solving.</param>
    /// <returns>True when a selected section reaches the terminating surface.</returns>
    /// <remarks>
    /// The longest section containing the start is selected. Its first contact in parameter order on the third
    /// surface determines the end. A continuous overlap contributes its low parameter. Affine supports order
    /// the section along the cross product of the second and first chart normals. The retained interval is
    /// oriented from the start to the selected end, with both support trims cut to that interval.
    /// A contact at the starting parameter uses a point interval on constant supporting curves.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">The start point is nonfinite.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryCreateRolloverSupportEdge(BSplineSurface first, BSplineSurface second, BSplineSurface terminatingSurface,
        Point3d start, [NotNullWhen(true)] out RolloverSupportEdge? edge, double tolerance = 1e-6,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(terminatingSurface);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!start.IsFinite)
            throw new ArgumentException("The start point must be finite.", nameof(start));

        edge = null;
        cancellationToken.ThrowIfCancellationRequested();
        try
        {
            var section = ReadSection();
            if (section is null)
                return false;

            var curve = section.Curve;
            var drop = curve.DropPoint(start, new(CurvePointQuery.Intersect, tolerance)).Solution;
            if (drop is not { } anchor || anchor.IsRange || anchor.Distance > tolerance)
                return false;

            if (!TryGetFirstRolloverContact(terminatingSurface, curve, range: null, tolerance, cancellationToken, out var contact))
                return false;
            var from = anchor.Parameters.Min;
            var end = contact.Parameter;
            var interval = new ParameterInterval(from, end);
            var retained = interval.Length == 0
                ? section with
                {
                    Curve = ConstantAt(curve, from),
                    FirstParameters = ConstantAt(section.FirstParameters, from),
                    SecondParameters = ConstantAt(section.SecondParameters, from),
                }
                : SplineSurfaceIntersection.SliceSection(section, interval, from > end);
            edge = new(retained, interval, contact.Parameters);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }

        SplineSurfaceIntersectionCurve? ReadSection()
        {
            var firstDomain = first.ActiveSurfaceBounds;
            var secondDomain = second.ActiveSurfaceBounds;
            if (SurfaceParameterCurves.TryReadAffinePatch(first, relativeTolerance: 0) is { } a &&
                SurfaceParameterCurves.TryReadAffinePatch(second, relativeTolerance: 0) is { } b)
            {
                var intersection = SurfaceIntersections.IntersectPlanes(b, secondDomain, a, firstDomain, tolerance);
                if (intersection.SupportingPlanesCoincident || intersection.Segment is not { } line)
                    return null;
                var lo = intersection.Vertices[0];
                var hi = intersection.Vertices[1];
                var gap = intersection.LiftDeviationBound;
                return new(line.ToBSplineCurve(), UvLine(lo.SecondParameters, hi.SecondParameters),
                    UvLine(lo.FirstParameters, hi.FirstParameters), gap, gap, SplineSectionKind.Crossing);
            }

            var candidates = SurfaceIntersections.IntersectSplines(first, firstDomain, second, secondDomain, tolerance);
            return candidates.TrySelectPath(new(Start: start), out var path, tolerance, cancellationToken) ? path.Pieces[0] : null;
        }

        static BSplineCurve UvLine(Point2d a, Point2d b) =>
            new(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [0, 0, 1, 1]);

        static BSplineCurve ConstantAt(BSplineCurve spline, double t)
        {
            var value = spline.Evaluate(t);
            return new(1, [value, value], [spline.DomainStart, spline.DomainStart, spline.DomainEnd, spline.DomainEnd]);
        }
    }

    internal static bool TryGetFirstRolloverContact(BSplineSurface surface, ICurve3d curve, ParameterInterval? range,
        double tolerance, CancellationToken cancellationToken, out (double Parameter, Point3d Point, Point2d Parameters) contact)
    {
        var contacts = surface.FindCurveContacts(curve, tolerance, range, surfaceDomain: null, includePoints: true, cancellationToken);
        contact = (double.PositiveInfinity, default, default);
        foreach (var hit in contacts.Points)
            if (hit.Distance <= tolerance)
            {
                contact = (hit.CurveParameter, hit.CurvePoint, hit.SurfaceParameters);
                break;
            }
        foreach (var overlap in contacts.Overlaps)
        {
            var t = overlap.CurveParameters.Min;
            if (t >= contact.Parameter)
                break;
            var point = curve.Evaluate(t, t == curve.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (overlap.Trace.Evaluate(t).OffsetFrom(point).Length <= tolerance)
                contact = (t, point, overlap.Trace.EvaluateUv(t));
        }
        return double.IsFinite(contact.Parameter);
    }
}
