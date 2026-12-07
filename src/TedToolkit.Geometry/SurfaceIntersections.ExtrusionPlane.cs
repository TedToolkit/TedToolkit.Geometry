// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts surface/surf_of_extrusion/p2.rs::intersect_with_plane_on.

namespace TedToolkit.Geometry;

/// <summary>The geometric role of an extrusion-plane section curve.</summary>
public enum ExtrusionPlaneSectionKind
{
    /// <summary>The plane crosses the extrusion.</summary>
    Crossing,
    /// <summary>The profile touches the plane along a ruling.</summary>
    Tangent,
    /// <summary>The curve bounds an overlapping part of the extrusion and the plane.</summary>
    CoincidentBoundary,
}

/// <summary>A bounded section and its parameter curves on a shared interval.</summary>
/// <param name="Curve">The spatial section.</param>
/// <param name="ExtrusionParameters">The parameter curve in the returned spline chart.</param>
/// <param name="PlaneParameters">The parameter curve in the affine plane chart.</param>
/// <param name="PlaneLiftDeviationBound">The enclosed model-space error of the plane lift.</param>
/// <param name="Kind">The geometric role of this curve.</param>
/// <param name="ExtrusionFitDeviationBound">The model-space fit error bound for an approximated extrusion lift.</param>
public sealed record ExtrusionPlaneIntersectionCurve(BSplineCurve Curve, BSplineCurve ExtrusionParameters,
    BSplineCurve PlaneParameters, double PlaneLiftDeviationBound, ExtrusionPlaneSectionKind Kind,
    double ExtrusionFitDeviationBound = 0);

/// <summary>The intersection of a bounded linear extrusion and an affine plane rectangle.</summary>
public sealed class ExtrusionPlaneIntersection
{
    private readonly ExtrusionPlaneIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;
    private readonly Bounds2d[] _coincident;

    internal ExtrusionPlaneIntersection(LinearExtrusionSplineForm extrusion, ExtrusionPlaneIntersectionCurve[] curves,
        SurfaceIntersectionSample[] points, Bounds2d[] coincident)
    {
        Extrusion = extrusion;
        _curves = curves;
        _points = points;
        _coincident = coincident;
    }

    /// <summary>The spline chart and its correspondence to the authored extrusion.</summary>
    public LinearExtrusionSplineForm Extrusion { get; }

    /// <summary>The section curves clipped to both inputs.</summary>
    public ReadOnlySpan<ExtrusionPlaneIntersectionCurve> Curves => _curves;

    /// <summary>The isolated contacts in the extrusion spline and affine plane charts.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;

    /// <summary>The coincident cells in the extrusion spline chart before the plane rectangle clips their boundaries.</summary>
    public ReadOnlySpan<Bounds2d> CoincidentExtrusionCells => _coincident;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects an exact bounded linear extrusion with a bounded affine plane.</summary>
    /// <param name="extrusion">An extrusion with a supported exact mapped spline form.</param>
    /// <param name="extrusionDomain">The rectangle in the original profile and sweep coordinates.</param>
    /// <param name="plane">The affine plane.</param>
    /// <param name="planeDomain">The rectangle in the plane's original coordinates.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <param name="cancellationToken">Cancels between section intervals.</param>
    /// <returns>Sections, isolated contacts, and coincident cells with the extrusion chart.</returns>
    /// <remarks>Transverse sections solve the plane height along each ruling. Parallel sections isolate profile
    /// contacts and clip their rulings. Coincident regions use exact cap curves and window sides when
    /// a monotone generator or covered band certifies the boundary.</remarks>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The profile has no supported exact form.</exception>
    /// <exception cref="ArithmeticException">The intersection or its chart cannot be represented within tolerance.</exception>
    /// <exception cref="OperationCanceledException">The section was canceled.</exception>
    public static ExtrusionPlaneIntersection IntersectExtrusionPlane(LinearExtrusionSurface3d extrusion, Bounds2d extrusionDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(extrusion);
        ArgumentNullException.ThrowIfNull(plane);
        ValidateSectionTolerance(tolerance);
        if (!(planeDomain.Width > 0 && double.IsFinite(planeDomain.Width) &&
              planeDomain.Height > 0 && double.IsFinite(planeDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(planeDomain));
        cancellationToken.ThrowIfCancellationRequested();
        var form = extrusion.ToMappedSplineForm(extrusionDomain);
        var normal = plane.Normal;
        var translation = extrusion.TranslationPerUnit;
        var speed = translation.Dot(normal);
        var heights = form.SplineDomain.V;
        var profile = form.Spline.CreateIsoCurveAtV(heights.Min);
        var profileDomain = form.SplineDomain.U;
        var curves = new List<ExtrusionPlaneIntersectionCurve>();
        var contacts = new List<SurfaceIntersectionSample>();
        var coincident = new List<Bounds2d>();
        var maxPlaneDeviation = Math.Abs(speed) * heights.Length;
        if (!double.IsFinite(maxPlaneDeviation))
            throw new ArithmeticException("The sweep against the plane exceeds double precision.");

        if (Math.Abs(speed) <= 1e-8 * translation.Length && maxPlaneDeviation <= Math.Min(1e-6, tolerance / 4))
            AddParallel();
        else
            AddTransverse();
        contacts.RemoveAll(contact => curves.Any(section =>
            contact.Point.OffsetFrom(section.Curve.Evaluate(section.Curve.DomainStart)).Length <= tolerance ||
            contact.Point.OffsetFrom(section.Curve.Evaluate(section.Curve.DomainEnd)).Length <= tolerance));
        return new(form, curves.ToArray(), contacts.ToArray(), coincident.ToArray());

        void AddTransverse()
        {
            var terminalPlane = plane.Origin.Along(translation, -heights.Length);
            if (!terminalPlane.IsFinite)
                throw new ArithmeticException("The height cut exceeds double precision.");
            var cuts = new SortedSet<double> { profileDomain.Min, profileDomain.Max };
            foreach (var origin in new[] { plane.Origin, terminalPlane })
                foreach (var hit in ReadProfileContacts(new(origin, normal), 0, tolerance))
                {
                    cuts.Add(hit.Parameters.Min);
                    cuts.Add(hit.Parameters.Max);
                }

            var intervals = new List<ParameterInterval>();
            var left = profileDomain.Min;
            foreach (var right in cuts)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (left < right && SectionContains(heights, HeightAt(double.Lerp(left, right, .5))))
                {
                    if (intervals.Count != 0 && intervals[^1].Max == left)
                        intervals[^1] = new(intervals[^1].Min, right);
                    else
                        intervals.Add(new(left, right));
                }
                left = right;
            }
            foreach (var interval in intervals)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var part = profile.Extract(interval);
                var (spatial, trim) = BuildLinearRulingSection(part, heights.Min, translation, plane.Origin, normal, speed);
                ClipSection(spatial, trim, ExtrusionPlaneSectionKind.Crossing);
            }
            foreach (var parameter in cuts)
            {
                if (intervals.Any(i => i.Contains(parameter)))
                    continue;
                var v = HeightAt(parameter);
                if (SectionContains(heights, v))
                    AddPoint(new(parameter, heights.Clamp(v)));
            }
        }

        double HeightAt(double u) => heights.Min + plane.Origin.OffsetFrom(profile.Evaluate(u)).Dot(normal) / speed;

        void AddParallel()
        {
            var planeTolerance = Math.Min(1e-6, tolerance / 4);
            var remaining = planeTolerance - maxPlaneDeviation;
            var hits = ReadProfileContacts(new(plane.Origin, normal), remaining, remaining);
            var ranges = hits.Where(hit => hit.IsRange).Select(hit => hit.Parameters).ToArray();
            var slabs = ranges.Length > 0 && translation.Subtract(normal.Scale(speed)).TryNormalizeDirection(out var along)
                ? new ExtrusionPlaneCoincidence(profile, form.Spline, translation, along, plane, planeDomain,
                    tolerance, cancellationToken).Append(hits, curves, coincident)
                : [];
            Point3d? startPoint = null;
            foreach (var hit in hits)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (hit.IsRange)
                {
                    if (slabs.Contains(hit.Parameters))
                        continue;
                    var section = IntersectSplinePlane(form.Spline, new(hit.Parameters, heights), plane, planeDomain, tolerance);
                    foreach (var part in section.Curves)
                        curves.Add(new(part.Curve, part.SurfaceParameters, part.PlaneParameters, part.PlaneLiftDeviationBound,
                            ExtrusionPlaneSectionKind.CoincidentBoundary, part.SurfaceLiftDeviationBound));
                    foreach (var point in section.Points)
                        contacts.Add(point);
                    foreach (var cell in section.CoincidentSurfaceCells)
                        coincident.Add(cell);
                    continue;
                }
                var u = hit.Parameters.Min;
                if (ranges.Any(range => range.Contains(u)))
                    continue;
                if (u == profileDomain.Min)
                    startPoint = hit.Point;
                if (u == profileDomain.Max && startPoint is { } start && start.OffsetFrom(hit.Point).Length <= planeTolerance)
                    continue;
                var spatial = form.Spline.CreateIsoCurveAtU(u);
                var trim = new BSplineCurve(1, [new(u, heights.Min, 0), new(u, heights.Max, 0)],
                    [heights.Min, heights.Min, heights.Max, heights.Max]);
                var tangent = profile.EvaluateWithDerivative(u, hit.Side).Derivative;
                var kind = !tangent.TryNormalizeDirection(out var direction) ||
                    Math.Abs(direction.Dot(normal)) <= Math.Sin(Math.PI / 90)
                    ? ExtrusionPlaneSectionKind.Tangent : ExtrusionPlaneSectionKind.Crossing;
                ClipSection(spatial, trim, kind);
            }
        }

        CurvePlaneIntersection[] ReadProfileContacts(Plane3d cut, double coplanarTolerance, double pointTolerance)
        {
            var hits = profile.IntersectPlane(cut, coplanarTolerance: coplanarTolerance).ToList();
            var parameterResolution = AngularRoundoff * Math.Max(1, profileDomain.MaximumMagnitude);
            var previous = double.NaN;
            foreach (var knot in profile.Knots)
            {
                if (knot == previous || !profileDomain.Contains(knot))
                    continue;
                previous = knot;
                if (hits.Any(hit => hit.Parameters.Contains(knot, parameterResolution)))
                    continue;
                // A root within rounding distance of a knot may round to the span boundary.
                var point = profile.Evaluate(knot);
                var resolution = Math.Min(pointTolerance, AngularRoundoff *
                    Math.Max(1, Math.Max(point.MaximumMagnitude, cut.Origin.MaximumMagnitude)));
                if (Math.Abs(point.OffsetFrom(cut.Origin).Dot(cut.Normal)) <= resolution)
                    hits.Add(new(new(knot), point, knot == profileDomain.Max ? SplineKnotSide.Left : SplineKnotSide.Right));
            }
            return hits.OrderBy(hit => hit.Parameters.Min).ToArray();
        }

        void ClipSection(BSplineCurve spatial, BSplineCurve trim, ExtrusionPlaneSectionKind kind)
        {
            var (planeTrim, bound) = ProjectSectionToPlane(plane, spatial, tolerance);
            var (ranges, sites, _) = BSplineSurface.ClipUvCurveToRectangle(planeTrim, planeDomain);
            foreach (var range in ranges)
            {
                var piece = spatial.Extract(range);
                if (piece.GetEdgeControlBounds(range).Size.Length <= tolerance)
                    AddTrimPoint(range.Midpoint);
                else
                    curves.Add(new(piece, trim.Extract(range), planeTrim.Extract(range), bound, kind));
            }
            foreach (var site in sites)
                if (!ranges.Any(range => range.Contains(site)))
                    AddTrimPoint(site);

            void AddTrimPoint(double parameter)
            {
                var uv = trim.Evaluate(parameter);
                AddPoint(form.SplineDomain.Clamp(new(uv.X, uv.Y)));
            }
        }

        void AddPoint(Point2d coordinates)
        {
            var point = form.Spline.Evaluate(coordinates.X, coordinates.Y);
            var uv = ProjectToPlane(plane, point);
            if (!SectionContains(planeDomain.U, uv.X) || !SectionContains(planeDomain.V, uv.Y))
                return;
            uv = planeDomain.Clamp(uv);
            if (!(BoundPlaneLift(plane, uv, point) <= tolerance))
                return;
            if (contacts.Any(contact => contact.FirstParameters == coordinates && contact.Point.OffsetFrom(point).Length <= tolerance))
                return;
            contacts.Add(new(point, coordinates, uv));
        }
    }
}
