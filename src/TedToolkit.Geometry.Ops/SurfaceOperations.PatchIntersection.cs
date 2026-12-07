// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/surface_intersection.rs. See NOTICE.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <summary>Creates an exact bounded chart for intersection from a portable surface definition.</summary>
    /// <param name="surface">A plane, cylinder, cone, sphere, torus, or positive-weight spline.</param>
    /// <param name="domain">An increasing, finite rectangle in the definition's coordinates, using radians for angles.</param>
    /// <returns>The spline chart with active knots spanning only the modeled window.</returns>
    /// <remarks>For planes and splines the chart preserves the input parameters. For analytic radial definitions,
    /// it uses rational spline parameters. Evaluate returned UV curves directly on the returned chart.</remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">The surface or domain is invalid.</exception>
    /// <exception cref="NotSupportedException">The surface type requires a separately authored spline form.</exception>
    /// <exception cref="ArithmeticException">The chart cannot be represented within double precision.</exception>
    public static SplineSurfaceRecord CreateIntersectionPatch(SurfaceRecord surface, FaceDomainRecord domain)
    {
        var window = new Bounds2d(domain.UStart, domain.VStart, domain.UEnd, domain.VEnd);
        if (surface is PlanarSurfaceRecord)
        {
            var plane = (PlanarSurface3d)SurfaceConverter.ToKernel(surface);
            return (SplineSurfaceRecord)SurfaceConverter.ToRecord(plane.CreatePatch(window));
        }

        var form = SurfaceConverter.ToKernelForm(surface, window);
        return (SplineSurfaceRecord)SurfaceConverter.ToRecord(form.Spline.Extract(form.SplineDomain));
    }

    /// <summary>Intersects two portable spline charts over their active knot domains.</summary>
    /// <param name="first">The first bounded chart.</param>
    /// <param name="second">The second bounded chart.</param>
    /// <param name="tolerance">The finite positive model-space bound for either lift.</param>
    /// <returns>Spatial spline sections and paired UV curves, isolated contacts with their constant splines,
    /// junctions, and common regions.</returns>
    /// <exception cref="ArgumentNullException">Either chart is null.</exception>
    /// <exception cref="ArgumentException">A chart has invalid spline data or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The section or either lift cannot be resolved at the supplied precision.</exception>
    public static SurfaceIntersectionRecord IntersectPatches(SplineSurfaceRecord first, SplineSurfaceRecord second,
        double tolerance = 1e-6)
    {
        var a = (BSplineSurface)SurfaceConverter.ToKernel(first);
        var b = (BSplineSurface)SurfaceConverter.ToKernel(second);
        var intersection = SurfaceIntersections.IntersectSplines(a, a.ActiveSurfaceBounds, b, b.ActiveSurfaceBounds, tolerance);
        var sections = ImmutableArray.CreateBuilder<SurfaceSectionRecord>(intersection.Curves.Length);
        foreach (var section in intersection.Curves)
        {
            var kind = section.Kind switch
            {
                SplineSectionKind.Crossing => SurfaceIntersectionCurveKind.Crossing,
                SplineSectionKind.Tangent => SurfaceIntersectionCurveKind.Tangent,
                SplineSectionKind.CoincidentBoundary => SurfaceIntersectionCurveKind.CoincidentBoundary,
                SplineSectionKind.NearTangent => SurfaceIntersectionCurveKind.NearTangent,
                _ => throw new ArgumentOutOfRangeException(nameof(section.Kind)),
            };
            sections.Add(new((SplineCurveRecord)CurveConverter.ToRecord(section.Curve), WriteUv(section.FirstParameters),
                WriteUv(section.SecondParameters), section.FirstLiftDeviationBound, section.SecondLiftDeviationBound, kind));
        }

        var overlaps = ImmutableArray.CreateBuilder<SurfaceIntersectionOverlapRecord>(intersection.Overlaps.Length);
        foreach (var common in intersection.Overlaps)
            overlaps.Add(new(WriteDomain(common.FirstDomain), WriteDomain(common.SecondDomain)));

        var polygons = ImmutableArray.CreateBuilder<ImmutableArray<SurfaceIntersectionSampleRecord>>(intersection.OverlapPolygons.Length);
        foreach (var polygon in intersection.OverlapPolygons)
            polygons.Add(WriteSamples(polygon.Vertices));

        var points = WriteSamples(intersection.Points);
        return new(sections.MoveToImmutable(), points, WriteSamples(intersection.Junctions),
            overlaps.MoveToImmutable(), polygons.MoveToImmutable())
        {
            TouchingCurves = WriteTouchingCurves(points),
        };
    }

    private static ImmutableArray<SurfaceTouchingCurveRecord> WriteTouchingCurves(
        ImmutableArray<SurfaceIntersectionSampleRecord> points)
    {
        if (points.IsEmpty)
            return default;

        var interval = new TrimIntervalRecord(0, 1);
        ImmutableArray<double> knots = [interval.Start, interval.Start, interval.End, interval.End];
        var curves = ImmutableArray.CreateBuilder<SurfaceTouchingCurveRecord>(points.Length);
        foreach (var point in points)
            curves.Add(new(new(1, [point.Point, point.Point], knots, []),
                new(1, [point.FirstParameters, point.FirstParameters], knots),
                new(1, [point.SecondParameters, point.SecondParameters], knots), interval));

        return curves.MoveToImmutable();
    }

    private static UvCurveRecord WriteUv(BSplineCurve curve)
    {
        var points = curve.ControlPoints;
        var weights = curve.Weights;
        if (weights.IsEmpty)
        {
            var controls = ImmutableArray.CreateBuilder<Coordinate2>(points.Length);
            foreach (var point in points)
                controls.Add(new(point.X, point.Y));

            return new SplineCurve2dRecord(curve.Degree, controls.MoveToImmutable(), [.. curve.Knots]);
        }

        var weighted = ImmutableArray.CreateBuilder<HomogeneousCoordinate2>(points.Length);
        for (var i = 0; i < points.Length; i++)
            weighted.Add(new(new(points[i].X * weights[i], points[i].Y * weights[i]), weights[i]));

        return new HomogeneousSplineCurve2dRecord(curve.Degree, weighted.MoveToImmutable(), [.. curve.Knots]);
    }

    private static ImmutableArray<SurfaceIntersectionSampleRecord> WriteSamples(ReadOnlySpan<SurfaceIntersectionSample> samples)
    {
        var result = ImmutableArray.CreateBuilder<SurfaceIntersectionSampleRecord>(samples.Length);
        foreach (var sample in samples)
            result.Add(new(new(sample.Point.X, sample.Point.Y, sample.Point.Z),
                new(sample.FirstParameters.X, sample.FirstParameters.Y), new(sample.SecondParameters.X, sample.SecondParameters.Y)));

        return result.MoveToImmutable();
    }

    private static FaceDomainRecord WriteDomain(Bounds2d domain) => new(domain.Min.X, domain.Min.Y, domain.Max.X, domain.Max.Y);
}
